/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the files of the qtest host share. Tests use ../include/qtest.h. */
#ifndef QT_HOST_H
#define QT_HOST_H
#include "qtest.h"

#define BOARD (qt_case->board)

/* qemu.c: the process, its clock and its interrupt lines */
#define QT_LINES 1024
void qt_qemu_start(void);
void qt_qemu_stop(void);
void qt_clock_step(uint64_t ns);
bool qt_line_edge(unsigned line);		/* and forget it */
void qt_line_check(unsigned line, const char *user);	/* that QEMU has it */
extern int qt_fatal_status;			/* see main.c */

/* An access on the bus. bytes are in the order of increasing addresses. */
void qt_bus_access(uint64_t address, bool port, uint8_t *bytes, unsigned width, bool write);

/* bus.c: register sets, as the PIO code sees them */
struct qt_pci_function {
	unsigned bdf;
	uint16_t vendor, device, subvendor, subdevice;
	uint8_t class, subclass, interface, revision, pin;
	struct { uint64_t base, size; bool io; } bar[6];
	struct qt_irq irq;
};
struct qt_child {				/* what a UDI node stands for */
	const struct qt_device *device;
	const struct qt_pci_function *function;
};
struct qt_mapping {
	struct qt_mapping *next;
	struct qt_range range;
	bool port, config;
	const struct qt_child *child;
	unsigned regset;
};
void qt_bus_start(void);
const struct qt_child *qt_child(unsigned index);	/* NULL after the last */
const char *qt_child_name(const struct qt_child *c);
/* 0, or -1 if there is no such register set. */
int qt_map(const struct qt_child *c, unsigned regset, struct qt_mapping *m);
void qt_mapped_access(const struct qt_mapping *m, uint32_t offset, uint8_t *bytes, unsigned width, bool write);
bool qt_injected(const struct qt_mapping *m, uint32_t offset, uint32_t *value);
void qt_written(const struct qt_mapping *m, uint32_t offset, uint8_t low);
const struct qt_irq *qt_child_irq(const struct qt_child *c, unsigned index);
bool qt_irq_asserted(const struct qt_child *c, const struct qt_irq *irq);
int64_t qt_child_dma_offset(const struct qt_child *c);
void qt_count_interrupt(const struct qt_child *c);

/* osdep.c, physio.c: the UDI side */
struct _udi_dev_node;
void qt_udi_start(void);
void qt_udi_stop(void);
const struct qt_child *qt_node_child(struct _udi_dev_node *node);	/* NULL: not on a bus */
void qt_child_holds(const struct qt_child *c, unsigned *maps, unsigned *isrs, unsigned long *dma);
void qt_dma_start(void);
void qt_dma_check(const char *when);
int qt_run_isrs(void);
extern volatile unsigned long mk_ticks;		/* ms, for the class clients */

#endif
