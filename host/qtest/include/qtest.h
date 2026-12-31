/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What a test in tests/qtest/ uses: the description of a board, its devices
 * and the test cases, and the calls that run the UDI environment, reach the
 * emulated hardware directly and check results. host/qtest/README.md is the
 * guide.
 */
#ifndef QTEST_H
#define QTEST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* A list of strings, or of pointers to devices. */
#define QT_LIST(...)	((const char *const[]){ __VA_ARGS__, NULL })
#define QT_DEVICES(...)	((const struct qt_device *const[]){ __VA_ARGS__, NULL })

/* ---- the description ----------------------------------------------------- */

/* The order of the bytes of a register at increasing addresses. */
enum qt_order { QT_LITTLE, QT_BIG };

/* One register set. The driver sees offsets from base. */
struct qt_range {
	uint64_t base;
	uint32_t size;
	unsigned widths;	/* sum of the access sizes the device takes (1, 2, 4, 8); 0: 1, 2 or 4 */
	bool swapped;		/* the bus reverses the bytes within each access */
	/* For a part of the hardware that the model lacks: called for each
	 * access of the drivers, with the bytes at increasing addresses. A
	 * write still has to reach the device, a read has and may be changed. */
	void (*extra)(uint32_t offset, uint8_t *bytes, unsigned width, bool write);
};

/* An interrupt: how the host learns that the device asserts it. */
enum qt_irq_kind {
	QT_IRQ_NONE,
	QT_IRQ_LINE,		/* a line of the intercepted device */
	QT_IRQ_REGISTER,	/* any of the mask bits set in a 32-bit register */
	QT_IRQ_FUNCTION		/* the test decides */
};
struct qt_irq {
	enum qt_irq_kind kind;
	unsigned line;
	bool edge;		/* LINE: each rising edge counts, not the level */
	uint64_t reg;
	uint32_t mask;
	enum qt_order order;
	bool (*asserted)(void);
};
#define QT_LINE(n)		{ .kind = QT_IRQ_LINE, .line = (n) }
#define QT_EDGE(n)		{ .kind = QT_IRQ_LINE, .line = (n), .edge = true }
#define QT_PENDING(addr, bits)	{ .kind = QT_IRQ_REGISTER, .reg = (addr), .mask = (bits) }
#define QT_ASSERTED(function)	{ .kind = QT_IRQ_FUNCTION, .asserted = (function) }

/* An enumeration attribute beyond those the host derives. */
enum qt_attr_type { QT_ATTR_STRING, QT_ATTR_U32, QT_ATTR_BOOL, QT_ATTR_BYTES };
struct qt_attr {
	const char *name;
	enum qt_attr_type type;
	uint32_t value;
	const void *data;
	size_t size;
};
#define QT_STRING(n, s)		{ .name = (n), .type = QT_ATTR_STRING, .data = (s), .size = sizeof(s) }
#define QT_U32(n, v)		{ .name = (n), .type = QT_ATTR_U32, .value = (v) }
#define QT_BOOL(n, v)		{ .name = (n), .type = QT_ATTR_BOOL, .value = (v) }
#define QT_BYTES(n, ...)	{ .name = (n), .type = QT_ATTR_BYTES, .data = (const uint8_t[]){ __VA_ARGS__ }, \
				  .size = sizeof((const uint8_t[]){ __VA_ARGS__ }) }

#define QT_MAX_REGS	16
#define QT_MAX_PORTS	2
#define QT_MAX_IRQS	8
#define QT_MAX_ATTRS	16

/* A device on the platform bus. Register set N is regs[N], register set
 * 16 + N is ports[N] (x86 I/O ports), interrupt N is irqs[N]. */
struct qt_device {
	const char *name;			/* unique; also the locator attributes */
	const char *compatible[8];
	struct qt_range regs[QT_MAX_REGS];
	struct qt_range ports[QT_MAX_PORTS];
	struct qt_irq irqs[QT_MAX_IRQS];
	struct qt_attr attrs[QT_MAX_ATTRS];
};

/* The QEMU device whose lines are intercepted. QEMU allows one per process:
 * its inputs, or with output set its outputs of that name ("sysbus-irq" for
 * the interrupts of any one sysbus device, "unnamed-gpio-out" for outputs
 * without a name). */
struct qt_intercept {
	const char *path;
	const char *output;
};

/* A window from PCI bus addresses to CPU addresses. */
struct qt_window {
	uint64_t cpu, bus, size;
};

struct qt_pci_host {
	const char *name;
	/* Configuration space: width is 1, 2 or 4, the value in host order.
	 * bus.c has readers for ECAM, linear and address/data pairs. */
	uint32_t (*read)(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width);
	void (*write)(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v);
	uint64_t config, data;			/* for these functions */
	struct qt_window mem, io;		/* BARs are assigned from these */
	bool io_ports;				/* io.cpu counts x86 ports */
	int64_t dma_offset;			/* bus address - RAM address */
	/* The intercepted line of an interrupt pin (1-4), on the root bus after
	 * swizzling. NULL: poll the interrupt bit of the PCI status register,
	 * which works for INTx behind any host bridge. */
	int (*line)(unsigned slot, unsigned pin);
};
uint32_t qt_ecam_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width);
void qt_ecam_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v);
/* bdf << 8 | off, at .config: sabre and other linear windows. */
uint32_t qt_linear_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width);
void qt_linear_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v);
/* CONFIG_ADDRESS at .config and CONFIG_DATA at .data, little-endian. */
uint32_t qt_pair_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width);
void qt_pair_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v);
/* The same as x86 ports. */
uint32_t qt_port_pair_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width);
void qt_port_pair_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v);

struct qt_board {
	const char *name;
	const char *qemu;			/* "arm" runs qemu-system-arm */
	const char *machine;			/* the -machine argument */
	const char *const *args;
	uint64_t ram_base, ram_size;		/* shared with this process; size 0: no DMA */
	bool private_ram;			/* the machine ignores memory-backend=: lay the
						 * shared RAM over its own */
	const char *ram_region;			/* private_ram: the QOM path of its own, if a device
						 * reaches that past the CPU's address space */
	uint64_t dma_base, dma_size;		/* DMA memory in it; 0: 16 MiB at 16 MiB */
	int64_t dma_offset;			/* bus address - RAM address */
	struct qt_intercept intercept;
	const struct qt_pci_host *pci;
	void (*setup)(void);			/* what firmware would have done */
};

#define QT_MAX_LINKS	4

/* One run of QEMU. In args, {dir} is the run's own directory and {link:NAME}
 * the file descriptor of a stream socket whose far end qt_send and qt_receive
 * use. */
struct qt_case {
	const char *name;
	const struct qt_board *board;
	const char *const *args;
	const struct qt_device *const *devices;
	const char *links[QT_MAX_LINKS];
	struct qt_intercept intercept;		/* instead of the board's */
	void (*prepare)(void);			/* before QEMU starts, such as disk images */
	void (*run)(void);
	const char *guest_errors;		/* why the model may complain, else it must not */
	unsigned max_step_us;			/* the largest idle step of the clock; 0: 1000 */
};
extern const struct qt_case qt_cases[];		/* each test defines it, ended by {0} */
extern const struct qt_case *qt_case;		/* the one that runs */

/* ---- running ------------------------------------------------------------- */

uint64_t qt_now(void);				/* virtual time in ns */
int qt_poll(void);				/* one pass without time; 1 if it did work */
void qt_idle(uint64_t until);			/* let QEMU finish, then let time pass */
void qt_run(uint64_t us);			/* the main loop for so long */
/* Run until the condition holds or so many virtual milliseconds passed.
 * The value is the condition. */
#define QT_WAIT(condition, ms) __extension__ ({				\
	uint64_t qt_end = qt_now() + (uint64_t)(ms) * 1000000;		\
	bool qt_ok;							\
	while (!(qt_ok = !!(condition)) && qt_now() < qt_end)		\
		if (!qt_poll())						\
			qt_idle(qt_end);				\
	qt_ok; })

/* Call a function from the main loop after so many virtual microseconds, for
 * what has to happen while a client call such as mk_block_read waits. */
void qt_after(uint64_t us, void (*function)(void));

/* Devices bound to a driver, by its shortname. */
unsigned qt_bound(const char *driver);
/* Start to unbind each of them, with everything bound above. */
void qt_unbind_start(const char *driver);
bool qt_unbound(void);
/* Start, wait, and check that the driver left no interrupt handler, DMA
 * memory or register mapping behind. */
void qt_unbind(const char *driver);
/* Remove the buses with all their devices and enumerate them again. */
void qt_rescan(void);
/* Start to suspend or resume each device bound to a driver. The devices above
 * and below are not told. qt_powered is true when all have answered, and at
 * that time every answer must be UDI_OK. */
void qt_power_start(const char *driver, bool resume);
bool qt_powered(void);

/* ---- checks ---------------------------------------------------------------- */

/* Print PASS or FAIL. A failed check makes the run fail and does not stop it.
 * The condition is evaluated before the arguments of the message. */
#define qt_check(condition, ...) __extension__ ({ bool qt_ok_ = (condition); qt_report(qt_ok_, __VA_ARGS__); })
bool qt_report(bool ok, const char *format, ...) __attribute__((format(printf, 2, 3)));
void qt_log(const char *format, ...) __attribute__((format(printf, 1, 2)));
void qt_fatal(const char *format, ...) __attribute__((format(printf, 1, 2), noreturn));
/* Whether this is the fault to demonstrate. test.conf lists the names. The
 * host itself has one: no-interrupts delivers none. */
bool qt_fault(const char *name);

/* Interrupts delivered to the driver so far, for one device or all (NULL). */
unsigned long qt_interrupts(const char *device);
/* Times that a line was asserted and every handler on it said "not mine",
 * since the last call. At the end of the run it must be 0. */
unsigned long qt_unclaimed(void);
/* Keep interrupts from the drivers, or let them through again. */
void qt_hold_interrupts(bool hold);
/* The next count driver reads at this offset of a register set return value.
 * They still reach the device. qt_inject ends earlier injections, qt_inject_also
 * adds to them, up to 8. Those for the same register are returned in order. */
void qt_inject(const char *device, unsigned regset, uint32_t offset, uint32_t value, unsigned count);
void qt_inject_also(const char *device, unsigned regset, uint32_t offset, uint32_t value, unsigned count);
unsigned qt_injections_left(void);
/* After qt_inject or qt_inject_also: let so many of its reads through first. */
void qt_inject_skip(unsigned reads);
/* Record what the driver writes at this offset of a register set, the lowest 8
 * bits of each write: for what a data register sends and QEMU does not check.
 * qt_recorded ends it and returns the number of writes, which may be above size.
 * Then the rest was not stored. */
void qt_record(const char *device, unsigned regset, uint32_t offset, uint8_t *bytes, size_t size);
size_t qt_recorded(void);
unsigned long qt_dma_in_use(void);

/* ---- the hardware, past the driver ------------------------------------------- */

/* Registers. width is 1, 2, 4 or 8; the value is in host order. */
uint64_t qt_read(uint64_t address, unsigned width, enum qt_order order);
void qt_write(uint64_t address, unsigned width, enum qt_order order, uint64_t value);
uint32_t qt_in(unsigned port, unsigned width);
void qt_out(unsigned port, unsigned width, uint32_t value);
uint32_t qt_pci_read(unsigned bdf, unsigned off, unsigned width);
void qt_pci_write(unsigned bdf, unsigned off, unsigned width, uint32_t value);
void *qt_ram(uint64_t address, size_t size);	/* shared guest RAM */

/* Drive a named input line of a device (NULL: its unnamed ones). */
void qt_set_line(const char *path, const char *gpio, unsigned line, bool level);
/* The level of a line of the intercepted device, low until it first changes. */
bool qt_line_level(unsigned line);

/* The far ends of the links. A receive runs the main loop until enough has
 * arrived or the virtual time is up, and returns the bytes taken. */
void qt_send(const char *link, const void *data, size_t size);
size_t qt_receive(const char *link, void *data, size_t size, unsigned ms);
size_t qt_available(const char *link);
/* Ethernet frames over -netdev socket: a 4-byte length before each. */
void qt_send_frame(const char *link, const void *frame, size_t size);
size_t qt_receive_frame(const char *link, void *frame, size_t size, unsigned ms);

/* Wait until QEMU has completed what it has in flight, such as writes to an
 * image. The main loop does this whenever it is idle. */
void qt_qemu_finish(void);

/* QMP. qt_qmp returns the reply line, valid until the next call, and fails
 * the run on an error reply. */
const char *qt_qmp(const char *format, ...) __attribute__((format(printf, 1, 2)));
/* The oldest event of that name not yet returned, as its JSON line, or NULL.
 * The line is valid until the next call. */
const char *qt_qmp_event(const char *name);

/* A file in the run's directory. */
const char *qt_path(const char *name);
void qt_save(const char *name, const void *data, size_t size);
/* A file of size bytes, extended with zeroes. */
void qt_save_sparse(const char *name, const void *data, size_t size, uint64_t length);
/* Change size bytes at offset in a file that exists. */
void qt_patch(const char *name, uint64_t offset, const void *data, size_t size);
/* Read exactly size bytes at offset, or fail the run. */
void qt_load(const char *name, uint64_t offset, void *data, size_t size);
/* Bytes that differ between offsets and seeds. */
void qt_pattern(void *data, size_t size, uint32_t seed);

#endif
