/*
 * host/minikernel/kernel/console.c -- polled console, printf, panic, exit,
 * and the few C library functions the kernel and GCC need.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <stdarg.h>
#include "mk.h"

#ifdef MK_VIRT
/*
 * These boards have one UART that the kernel can use. A group whose driver
 * needs it sets LOG=pci, and the launcher then puts the log on a pci-serial
 * card in slot 31. The kernel uses it by polling and leaves it out of the PCI
 * scan. Its registers are 16550 ports, below those that virt_pci.c assigns.
 */
#define LOG_CARD	(31U << 3)
#define LOG_PORT	0x400
static int on_card;

int mk_console_on_board(void) { return !on_card; }

static int
card_init(void)
{
	if (mk_pci_read(LOG_CARD, 0, 4) != 0x00021b36)
		return 0;
	mk_pci_write(LOG_CARD, 0x10, 4, LOG_PORT | 1);
	mk_pci_write(LOG_CARD, 4, 2, 0x401);	/* I/O on, INTx off */
	mk_outb(LOG_PORT + 1, 0);
	mk_outb(LOG_PORT + 3, 0x03);		/* 8N1 */
	mk_outb(LOG_PORT + 2, 0x07);		/* FIFO */
	return on_card = 1;
}
#endif

#ifdef __aarch64__
/* PL011 at 24 MHz. No interrupts or flow control on the test console. */
#define UART_DR   REG32(VIRT_UART)
#define UART_FR   REG32(VIRT_UART + 0x18)
#define UART_CR   REG32(VIRT_UART + 0x30)
#define UART_BUSY (1U << 3)
#define UART_RXFE (1U << 4)
#define UART_TXFF (1U << 5)

void
mk_console_init(void)
{
	if (card_init())
		return;
	UART_CR = 0;
	REG32(VIRT_UART + 0x38) = 0;    /* mask interrupts */
	REG32(VIRT_UART + 0x24) = 13;   /* 115200 baud */
	REG32(VIRT_UART + 0x28) = 1;
	REG32(VIRT_UART + 0x2c) = 0x60; /* 8N1 */
	UART_CR = 0x301;                /* UARTEN | TXE | RXE */
}

static int board_getc(void) { return UART_FR & UART_RXFE ? -1 : (int)(UART_DR & 0xff); }

static void
board_putc(char c)
{
	while (UART_FR & UART_TXFF)
		;
	UART_DR = (mk_u8)c;
}
#elif defined(__riscv)
void
mk_console_init(void)
{
	if (!card_init())
		REG8(VIRT_UART + 1) = 0;
}

static int board_getc(void) { return REG8(VIRT_UART + 5) & 1 ? REG8(VIRT_UART) : -1; }

static void
board_putc(char c)
{
	while (!(REG8(VIRT_UART + 5) & 0x20))
		;
	REG8(VIRT_UART) = c;
}
#else
#define COM1	0x3F8

void
mk_console_init(void)
{
	mk_outb(COM1 + 1, 0x00);	/* no interrupts: polled output */
	mk_outb(COM1 + 3, 0x80);	/* DLAB */
	mk_outb(COM1 + 0, 0x01);	/* 115200 */
	mk_outb(COM1 + 1, 0x00);
	mk_outb(COM1 + 3, 0x03);	/* 8N1 */
	mk_outb(COM1 + 2, 0xC7);	/* FIFO */
	mk_outb(COM1 + 4, 0x03);
}

int mk_getc(void) { return mk_inb(COM1 + 5) & 1 ? mk_inb(COM1) : -1; }

static void
putc_raw(char c)
{
	static int absent;
	unsigned long n = 0;

	if (absent)
		return;
	while (!(mk_inb(COM1 + 5) & 0x20))
		if (mk_standalone && ++n == 1000000) {	/* about a second */
			absent = 1;
			return;
		}
	mk_outb(COM1, (mk_u8)c);
}

#endif

#ifdef MK_VIRT
int
mk_getc(void)
{
	if (!on_card)
		return board_getc();
	return mk_inb(LOG_PORT + 5) & 1 ? mk_inb(LOG_PORT) : -1;
}

static void
putc_raw(char c)
{
	if (!on_card) {
		board_putc(c);
		return;
	}
	while (!(mk_inb(LOG_PORT + 5) & 0x20))
		;
	mk_outb(LOG_PORT, (mk_u8)c);
}
#endif

void (*mk_write_too)(const char *s, unsigned long len);

void
mk_write(const char *s, unsigned long len)
{
	unsigned long i;

	if (mk_write_too)
		mk_write_too(s, len);
	for (i = 0; i < len; i++) {
		if (s[i] == '\n')
			putc_raw('\r');
		putc_raw(s[i]);
	}
}

/* ------------------------------------------------------------ printf */

struct out { char *b; unsigned long n, len; };

static void
emit(struct out *o, char c)
{
	if (o->len + 1 < o->n)
		o->b[o->len] = c;
	o->len++;
}

int
mk_vsnprintf(char *buf, unsigned long n, const char *fmt, va_list ap)
{
	struct out o;
	const char *p;

	o.b = buf; o.n = n; o.len = 0;
	for (p = fmt; *p; p++) {
		char tmp[24], pad = ' ';
		int width = 0, lng = 0, base = 10, neg = 0, i = 0, left = 0;
		unsigned long v;
		const char *s;

		if (*p != '%') {
			emit(&o, *p);
			continue;
		}
		p++;
		if (*p == '-') { left = 1; p++; }
		if (*p == '0') { pad = '0'; p++; }
		while (*p >= '0' && *p <= '9')
			width = width * 10 + (*p++ - '0');
		while (*p == 'l' || *p == 'z') { lng = 1; p++; }
		switch (*p) {
		case 's':
			s = va_arg(ap, const char *);
			if (s == 0)
				s = "(null)";
			for (i = 0; s[i]; i++)
				;
			if (!left)
				for (; width > i; width--)
					emit(&o, ' ');
			while (*s)
				emit(&o, *s++);
			for (; width > i; width--)
				emit(&o, ' ');
			continue;
		case 'c':
			emit(&o, (char)va_arg(ap, int));
			continue;
		case 'p':
			v = (unsigned long)va_arg(ap, void *);
			base = 16;
			emit(&o, '0'); emit(&o, 'x');
			goto number;
		case 'x': case 'X':
			base = 16;
			/* FALLTHROUGH */
		case 'u':
			v = lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int);
			goto number;
		case 'd': case 'i': {
			long sv = lng ? va_arg(ap, long) : va_arg(ap, int);

			if (sv < 0) { neg = 1; v = (unsigned long)-sv; }
			else v = (unsigned long)sv;
			goto number;
		}
		case '%':
			emit(&o, '%');
			continue;
		default:
			emit(&o, '%');
			emit(&o, *p);
			continue;
		}
number:
		do {
			int d = (int)(v % (unsigned)base);

			tmp[i++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
			v /= (unsigned)base;
		} while (v);
		if (neg)
			tmp[i++] = '-';
		if (!left)
			for (; width > i; width--)
				emit(&o, pad);
		while (i)
			emit(&o, tmp[--i]);
		for (; width > 0 && left; width--)
			emit(&o, ' ');
	}
	if (n)
		buf[o.len < n ? o.len : n - 1] = 0;
	return (int)o.len;
}

int
mk_printf(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = mk_vsnprintf(buf, sizeof buf, fmt, ap);
	va_end(ap);
	mk_write(buf, n < (int)sizeof buf ? (unsigned long)n : sizeof buf - 1);
	return n;
}

void
mk_exit(int code)
{
#ifdef __aarch64__
	/* PSCI SYSTEM_OFF has no status argument. Report the guest result
	 * on the serial console before asking QEMU to power down. */
	__asm__ __volatile__("msr daifset, #0xf" ::: "memory");
	mk_printf("MK EXIT: %d\n", code);
	while (on_card ? !(mk_inb(LOG_PORT + 5) & 0x40) : UART_FR & UART_BUSY)
		;
	if (mk_arm64_secure) {		/* where QEMU has no PSCI */
		REG32(VIRT_SECURE_GPIO + 0x400) = 1;	/* GPIODIR */
		REG32(VIRT_SECURE_GPIO + (1 << 2)) = 0;	/* GPIODATA of pin 0 */
		REG32(VIRT_SECURE_GPIO + (1 << 2)) = 1;
		for (;;)
			mk_idle();
	}
	__asm__ __volatile__("mov x0, #8\n\tmovk x0, #0x8400, lsl #16\n\thvc #0"
			     ::: "x0", "x1", "x2", "x3", "memory");
	for (;;)
		mk_idle();
#elif defined(__riscv)
	mk_io_fence();
	REG32(VIRT_TEST) = code ? ((mk_u32)code << 16) | 0x3333U : 0x5555U;
	for (;;)
		mk_idle();
#else
	/* QEMU -device isa-debug-exit,iobase=0xf4: exits with 2*code+1 */
	if (!mk_standalone)
		mk_outb(0xF4, (mk_u8)code);
	for (;;)
		__asm__ __volatile__("cli; hlt");
#endif
}

void
mk_panic(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	int n;

#ifdef __aarch64__
	__asm__ __volatile__("msr daifset, #0xf" ::: "memory");
#elif defined(__riscv)
	__asm__ __volatile__("csrci mstatus, 8" ::: "memory");
#else
	__asm__ __volatile__("cli");
#endif
	va_start(ap, fmt);
	n = mk_vsnprintf(buf, sizeof buf, fmt, ap);
	va_end(ap);
	mk_write("\nPANIC: ", 8);
	mk_write(buf, n < (int)sizeof buf ? (unsigned long)n : sizeof buf - 1);
	mk_write("\n", 1);
	mk_exit(0x7F);
}

/* ------------------------------------------------------------ libc */

void *
memset(void *d, int c, unsigned long n)
{
	unsigned char *p = d;

	while (n--)
		*p++ = (unsigned char)c;
	return d;
}

void *
memcpy(void *d, const void *s, unsigned long n)
{
	unsigned char *dp = d;
	const unsigned char *sp = s;

	while (n--)
		*dp++ = *sp++;
	return d;
}

void *
memmove(void *d, const void *s, unsigned long n)
{
	unsigned char *dp = d;
	const unsigned char *sp = s;

	if (dp < sp)
		while (n--)
			*dp++ = *sp++;
	else
		while (n--)
			dp[n] = sp[n];
	return d;
}

int
memcmp(const void *a, const void *b, unsigned long n)
{
	const unsigned char *x = a, *y = b;

	for (; n; n--, x++, y++)
		if (*x != *y)
			return *x - *y;
	return 0;
}

unsigned long
strlen(const char *s)
{
	unsigned long n = 0;

	while (s[n])
		n++;
	return n;
}
