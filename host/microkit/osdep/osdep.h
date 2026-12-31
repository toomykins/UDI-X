/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The UDI environment in a driver's PD, as its program (pd_main) sees it. */
#ifndef OSDEP_H
#define OSDEP_H

/* What this PD was given. tools/gen_microkit.py writes the tables. */
struct pd_registers {
	unsigned long physical, size, address;	/* address: where the PD sees them */
};
struct pd_interrupt {
	unsigned number;		/* at the interrupt controller */
	unsigned channel;
};
extern const struct pd_registers pd_registers[];
extern const unsigned pd_nregisters;
extern const struct pd_interrupt pd_interrupts[];
extern const unsigned pd_ninterrupts;

void osdep_start(void);			/* load every module and bind */
int osdep_poll(void);			/* 1 if there was something to do */
void osdep_idle(void);			/* wait for a notification or a timer */

/* Unload a driver, which unbinds it from its devices, and load it again. Both
 * wait until it is done. osdep_load() returns a udi_status_t. */
void osdep_unload(const char *driver);
unsigned osdep_load(const char *driver);
unsigned osdep_bound(const char *driver);	/* to how many devices */

unsigned osdep_interrupts(void);	/* delivered to this PD */
unsigned osdep_unclaimed(void);		/* those that no driver wanted */
unsigned osdep_blocked(void);		/* waits of env/common that left the CPU */
unsigned long osdep_heap_used(void);

/* osdep.c, physio.c and dma.c */
int osdep_run_isrs(void);
void osdep_dma_init(void);

#endif
