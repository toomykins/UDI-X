/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A PD's log, see pd.h. */
#include <stdarg.h>
#include "pd.h"

struct pd_log {				/* the region. run.py knows this layout */
	unsigned int size;	/* bytes of text so far */
	unsigned int dropped;		/* bytes that had no room */
	char text[];
};

/* Microkit's tool sets these from the system description. */
struct pd_log *pd_log_region;
unsigned long pd_log_size;

void
pd_log(const char *text, unsigned long size)
{
	struct pd_log *log = pd_log_region;
	unsigned long room = pd_log_size - sizeof *log - log->size, i;

	if (size > room) {
		log->dropped += (unsigned)(size - room);
		size = room;
	}
	for (i = 0; i < size; i++)
		log->text[log->size + i] = text[i];
	/* The host may read at any time. It must not see the size before the text. */
	__atomic_store_n(&log->size, log->size + (unsigned)size, __ATOMIC_RELEASE);
}

static void
number(unsigned long v, unsigned base)
{
	char digits[20];
	unsigned n = sizeof digits;

	do
		digits[--n] = "0123456789abcdef"[v % base];
	while ((v /= base) != 0);
	pd_log(digits + n, sizeof digits - n);
}

static void
say(const char *format, va_list ap)
{
	const char *from, *s;
	unsigned long v, n;
	int wide;

	for (;;) {
		for (from = format; *format && *format != '%'; format++)
			;
		pd_log(from, (unsigned long)(format - from));
		if (!*format++)
			return;
		wide = *format == 'l';
		format += wide;
		switch (*format++) {
		case 'u':
		case 'x':
			v = wide ? va_arg(ap, unsigned long) : va_arg(ap, unsigned);
			number(v, format[-1] == 'u' ? 10 : 16);
			break;
		case 's':
			s = va_arg(ap, const char *);
			for (n = 0; s[n]; n++)
				;
			pd_log(s, n);
			break;
		case '%':
			pd_log("%", 1);
			break;
		default:
			pd_log("(bad format)\n", 13);
			return;
		}
	}
}

void
pd_say(const char *format, ...)
{
	va_list ap;

	va_start(ap, format);
	say(format, ap);
	va_end(ap);
}

void
pd_panic(const char *format, ...)
{
	va_list ap;

	pd_say("PANIC: ");
	va_start(ap, format);
	say(format, ap);
	va_end(ap);
	pd_say("\n");
	__builtin_trap();
}
