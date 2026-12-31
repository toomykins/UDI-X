/*
 * host/minikernel/kernel/mk.h -- the minikernel's services, as the UDI
 * osdep (../osdep) and the tests (test.c) see them.  Everything is a
 * direct function call in one address space: no IPC, no system calls.
 *
 * Execution model: one CPU, one thread.  Hardware interrupts are short:
 * the timer bumps mk_ticks; a line claimed with mk_irq_claim() is
 * held by the interrupt controller and flagged, and the owner runs its handlers later
 * from the main loop (mk_irq_take) and unmasks the line again.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef MK_H
#define MK_H

typedef unsigned char		mk_u8;
typedef unsigned short		mk_u16;
typedef unsigned int		mk_u32;
typedef unsigned long		mk_u64;	/* LP64 */
typedef unsigned long		mk_uptr;

#define MK_PAGE		4096UL

/* ---- serial console and exit --------------------------------------- */
void	mk_write(const char *s, unsigned long len);
int	mk_getc(void);				/* -1: no input */
int	mk_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int	mk_vsnprintf(char *buf, unsigned long n, const char *fmt,
		     __builtin_va_list ap);
void	mk_panic(const char *fmt, ...) __attribute__((noreturn));
void	mk_exit(int code) __attribute__((noreturn));	/* emulator exit */

/* 0, or another place for all output, such as a screen */
extern void (*mk_write_too)(const char *s, unsigned long len);

/* Nonzero if the group's name came on the command line (group=NAME, x86-64). Then
 * this may be a real PC and not QEMU. The kernel leaves PCI and QEMU's own devices
 * alone, does without a serial port, and stops in mk_exit(). */
extern int mk_standalone;
int	mk_boot_word(const char *name, char *buf, unsigned long size);

/* ---- physical memory: identity mapped, so VA == PA == bus address --- */
void	*mk_pages_alloc(unsigned long npages);	/* contiguous, zeroed, or 0 */
void	mk_pages_free(void *p, unsigned long npages);
unsigned long mk_pages_free_count(void);
/* Keep a range (len > 0) out of the allocator for good. Only before the first
 * allocation. 0 if the kernel itself is there. */
int	mk_pages_reserve(mk_u64 pa, mk_u64 len);
/* Make [pa, pa+len) reachable, uncached; returns its VA (== pa). */
void	*mk_mmio_map(mk_u64 pa, mk_u64 len);

#if defined(__riscv) || defined(__aarch64__)
#define MK_VIRT 1
#ifdef __aarch64__
#include "arm64/virt.h"
#else
#include "rv64/virt.h"
#endif
#include "virt.h"
#else
/* ---- port I/O ------------------------------------------------------- */
static __inline__ mk_u8  mk_inb(mk_u16 p) { mk_u8 v; __asm__ __volatile__("inb %1,%0" : "=a"(v) : "Nd"(p)); return v; }
static __inline__ mk_u16 mk_inw(mk_u16 p) { mk_u16 v; __asm__ __volatile__("inw %1,%0" : "=a"(v) : "Nd"(p)); return v; }
static __inline__ mk_u32 mk_inl(mk_u16 p) { mk_u32 v; __asm__ __volatile__("inl %1,%0" : "=a"(v) : "Nd"(p)); return v; }
static __inline__ void mk_outb(mk_u16 p, mk_u8 v)  { __asm__ __volatile__("outb %0,%1" :: "a"(v), "Nd"(p)); }
static __inline__ void mk_outw(mk_u16 p, mk_u16 v) { __asm__ __volatile__("outw %0,%1" :: "a"(v), "Nd"(p)); }
static __inline__ void mk_outl(mk_u16 p, mk_u32 v) { __asm__ __volatile__("outl %0,%1" :: "a"(v), "Nd"(p)); }

#endif

/* ---- PCI ------------------------------------------------------------ */
struct mk_isa_dev;
typedef struct {
	mk_u32	bdf;			/* bus << 8 | dev << 3 | fn */
	mk_u16	vendor, device, svid, sid;
	mk_u8	cls, sub, progif, rev;
	mk_u8	irq;			/* logical interrupt line, 0xFF: none */
	struct {
		mk_u64	base, size;	/* size 0: not implemented */
		mk_u8	io;		/* 1: I/O ports */
	} bar[6];
	const struct mk_isa_dev *isa;	/* 0 for a PCI function */
} mk_pci_dev_t;

/*
 * A device of the PC at fixed addresses. The bridge mapper presents it like
 * a PCI function with these IDs and without a configuration space: reg[n] is
 * register set n, irq[n] interrupt n. A driver that uses ISA DMA gets the
 * 8237 registers as set MK_ISA_DMA_REGS (drivers/common/isadma/isadma.h).
 * If the port reg[0] takes its arguments in the CPU's registers, as VMware's
 * backdoor does, regcall gives the driver those registers as set
 * MK_ISA_CALL_REGS (drivers/common/regcall/regcall.h).
 */
#define MK_ISA_IRQS	4
typedef struct mk_isa_dev {
	mk_u16	vendor, device, svid, sid;
	mk_u8	cls, sub, progif, rev;
	struct {
		mk_u32	base, size;	/* size 0: not implemented */
		mk_u8	mem;		/* 1: memory, 0: I/O ports */
	} reg[6];
	mk_u8	irq[MK_ISA_IRQS];	/* edge triggered lines, 0: none */
	mk_u8	dma;			/* a bit for each 8237 channel */
	mk_u8	regcall;		/* 1: there is a set MK_ISA_CALL_REGS */
} mk_isa_dev_t;
#define MK_ISA_VENDOR	0x5043		/* "PC", with a PnP number as device */
#define MK_ISA_DMA_REGS	6
#define MK_ISA_CALL_REGS 7
/* These are bridge children too, with bdf MK_ISA_BASE and up. */
#define MK_ISA_BASE 0x10000U
#ifdef __x86_64__
void mk_isa_add(const mk_isa_dev_t *isa);	/* before UDI starts */
void mk_pc_devices(void);
int mk_pc_tests(void);
#endif
mk_u32	mk_pci_read(mk_u32 bdf, mk_u32 off, mk_u32 width);
void	mk_pci_write(mk_u32 bdf, mk_u32 off, mk_u32 width, mk_u32 val);
int	mk_pci_count(void);
const mk_pci_dev_t *mk_pci_dev(int i);
const mk_pci_dev_t *mk_pci_find(mk_u32 bdf);

/* ---- devices of the platform bus: plat.c -------------------------------
 * On the virt boards the nodes of the device tree that a group asks for, and on
 * every machine one framebuffer that is set up before UDI starts. */
#define MK_PLAT_REGS	6
#define MK_PLAT_IRQS	4
typedef struct {
	const char *name;		/* the node, such as virtio_mmio@a003e00 */
	const char *compatible;		/* the string that the group asked for */
	const void *tree;		/* the device tree with the node, or 0 */
	int	node;
	mk_u32	bdf;			/* MK_PLAT_BASE and up */
	mk_u32	virtio;			/* device ID behind virtio,mmio, else 0 */
	struct {
		mk_u64	base, size;	/* size 0: not there */
	} reg[MK_PLAT_REGS];
	mk_u8	irq[MK_PLAT_IRQS];	/* lines for mk_irq_count(), 0: none */
	mk_u8	edge;			/* a bit for each irq */
	mk_u8	gone;			/* 1: the bus does not have it any more */
} mk_plat_dev_t;
#define MK_PLAT_BASE 0x20000U
mk_plat_dev_t *mk_plat_new(void);	/* for the kernel: the next one, empty */
const mk_plat_dev_t *mk_plat_dev(int i);
const mk_plat_dev_t *mk_plat_find(mk_u32 bdf);
/* The nth device that the group got for this string, or 0. */
const mk_plat_dev_t *mk_plat_by_compatible(const char *compatible, int n);
#ifdef MK_VIRT
void	mk_plat_init(mk_uptr dtb, const char *wanted);
int	mk_console_on_board(void);	/* 0: LOG=pci, the board's UART is free */
#endif

/* ---- a framebuffer that is set up already ------------------------------- */
typedef struct {
	mk_u64	base;			/* of the first pixel */
	mk_u64	size;			/* of the memory from there on */
	mk_u32	width, height;		/* pixels */
	mk_u32	stride;			/* bytes */
	mk_u32	bpp;			/* bits */
	mk_u32	red, green, blue;	/* masks */
	mk_u32	leave_out;		/* for tests: a bit for each of the attributes of
					 * plat_fb_picture() that the node must lack */
} mk_fb_t;
/* What the boot loader handed over, or 0. */
const mk_fb_t *mk_boot_fb(void);
/* Describe a framebuffer on the platform bus, as it is and without a check: fb,
 * or the first simple-framebuffer node of a device tree. It replaces the
 * one before. With neither, the bus has no framebuffer any more. Call it from
 * setup. Later the bus notices when plat_map is loaded again. Returns the
 * device, or 0. */
const mk_plat_dev_t *mk_plat_fb(const mk_fb_t *fb, const void *tree);
const mk_fb_t *mk_plat_fb_of(const mk_plat_dev_t *d);	/* 0: not described by fb */

/* ---- interrupts and time -------------------------------------------- */
extern volatile mk_u64 mk_ticks;		/* 1 kHz */
/* Timer interrupts taken. On the virt boards mk_ticks follows the host's clock
 * and jumps when QEMU has not run for a while. This count does not. So use it
 * to give somebody time to work, or to measure how long they need. On the PC
 * the two are the same. */
extern volatile mk_u64 mk_ticks_run;
#define MK_HZ	1000
#ifdef MK_VIRT
#define MK_IRQ_LINES	32
/* The line for an interrupt of the board, numbered as at the GIC or PLIC.
 * 0: no such interrupt, no line left, or in use with another trigger. */
int	mk_irq_route(mk_u32 id, int edge);
#else
#define MK_IRQ_LINES	16
#endif
void	mk_udelay(mk_u32 us);			/* busy wait */
void	mk_irq_claim(int line, int level);			/* defer + unmask this line */
void	mk_irq_release(int line);		/* mask it again */
mk_u32	mk_irq_take(void);			/* pending lines (masked), cleared */
void	mk_irq_unmask(int line);
mk_u64	mk_irq_count(int line);			/* interrupts taken */
void	mk_idle(void);				/* sleep until any interrupt */

/* ---- drop-in test groups (group.h) ----------------------------------- */
const struct mk_group *mk_group(void);		/* 0 in every boot below */

/* ---- USB test boot --------------------------------------------------- */
int mk_usb_tests(unsigned irq);
int mk_usb_disk(unsigned unit, unsigned tag);

/* ---- virtio test boots ----------------------------------------------- */
#define MK_VIRTIO_VENDOR	0x1af4
#define MK_VIRTIO_INPUT		0x1052
int mk_input_tests(void);
int mk_rng_tests(unsigned irq);
int mk_vioscsi_tests(unsigned irq);
int mk_vioserial_tests(unsigned irq);

/* ---- PCI serial card test boot --------------------------------------- */
int mk_uart_tests(const mk_pci_dev_t *card);

/* ---- NVMe test boot-------------------------------------------------- */
int mk_nvme_tests(unsigned irq);
int mk_nvme_disk(unsigned unit);		/* the namespace's tag, 0: failed */

/* ---- SD card test boot ----------------------------------------------- */
int mk_sdcard_tests(void);
int mk_ramdisk_boot(void);
int mk_ramdisk_tests(void);

/* ---- display test boot ----------------------------------------------- */
int mk_display_boot(void);
int mk_display_tests(void);
int mk_bochs_boot(void);

/* ---- HD Audio test boot ---------------------------------------------- */
int mk_hda_tests(unsigned irq);

/* ---- partition test boot --------------------------------------------- */
int mk_partition_boot(void);
int mk_partition_tests(void);

/* ---- ATA test boot --------------------------------------------------- */
int mk_ata_boot(void);
int mk_ata_tests(void);

/* ---- tiny libc (also what GCC may call) ------------------------------ */
void	*memset(void *d, int c, unsigned long n);
void	*memcpy(void *d, const void *s, unsigned long n);
void	*memmove(void *d, const void *s, unsigned long n);
int	memcmp(const void *a, const void *b, unsigned long n);
unsigned long strlen(const char *s);

#endif /* MK_H */
