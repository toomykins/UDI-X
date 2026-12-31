/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The scripted device: clock, registers, script and log. The program with the
 * original driver and the one with the UDI driver both contain device.c and the
 * bus on top of it, so both drivers get the same answers and leave the same log.
 * README.md describes the script and the log.
 *
 * Only fixed-width types here: the originals see no libc headers.
 */
#ifndef PC_DEVICE_H
#define PC_DEVICE_H
#include <stddef.h>
#include <stdint.h>

extern uint64_t pc_clock;		/* virtual ns, moved by the sides only */

/* An event of the log, with the calls that led to it. */
void pc_log(const char *format, ...) __attribute__((format(__printf__, 1, 2)));
void pc_log_bytes(const char *what, const uint8_t *bytes, size_t n, const char *end);
/* A driver has chosen to wait. The clock moves. */
void pc_delay(uint64_t ns);
void pc_fatal(const char *format, ...) __attribute__((format(__printf__, 1, 2), __noreturn__));

/* The calls that led to the next event, if this is not the driver's own stack. */
#define PC_FRAMES 16
struct pc_trace {
	unsigned n;
	uintptr_t pc[PC_FRAMES];
	const void *data;		/* the entry of a table of operations */
};
void pc_trace_take(struct pc_trace *t);
extern const struct pc_trace *pc_trace;

/* Registers: named spaces of bytes. enabled has a bit per byte. A quiet access
 * is not an event of its own, such as setting the window for the next one. */
#define PC_SPACE_SIZE 0x10000
int pc_space(const char *name);
const char *pc_space_name(int space);
void pc_read(int space, uint32_t address, uint8_t *bytes, unsigned n, int quiet);
void pc_write(int space, uint32_t address, const uint8_t *bytes, unsigned n, uint64_t enabled, int quiet);
uint8_t *pc_bytes(int space);		/* the contents, without an event */
/* A device that does more than the rules of the script can say defines this. It
 * may change the bytes, and may call pc_read and pc_write for what lies behind
 * the register. */
enum pc_when { PC_BEFORE_READ, PC_AFTER_READ, PC_AFTER_WRITE };
void pc_device_access(int space, uint32_t address, unsigned n, enum pc_when when) __attribute__((weak));

/* What differs between the two programs and between classes of device. */
struct pc_side {
	/* attach, up, down and the other operations of the class. 0: unknown. */
	int (*operation)(int argc, char **argv);
	void (*run)(uint64_t ns);	/* the main loop for so long */
	void (*state)(void);		/* log what the driver tells its user, if new */
};
/* The bus takes its operations from the script here. 0: unknown. */
int pc_bus_operation(int argc, char **argv);

void pc_open(const char *script, const char *log);
void pc_run(const struct pc_side *side);
unsigned pc_hex(const char *text, uint8_t *bytes, unsigned room);

#endif
