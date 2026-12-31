/*
 * host/minikernel/osdep/mk_udi.h -- what the kernel calls in its UDI
 * environment (and what the osdep's two files share).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef MK_UDI_H
#define MK_UDI_H

int	mk_udi_start(void);		/* load + bind every linked module */
int	mk_udi_poll(void);		/* one main-loop pass; 1 if it did work */
void	mk_udi_run(unsigned long ms);	/* run the loop for ms milliseconds */
void	mk_udi_work(unsigned long ms);	/* the same in mk_ticks_run's time */
void	mk_udi_report(void);		/* print driver/node bindings */
unsigned long mk_udi_heap_used(void);

/* osdep internals shared between mk_osdep.c and mk_physio.c */
int	mk_udi_run_isrs(void);
struct _udi_dev_node;
int	mk_udi_node_bdf(struct _udi_dev_node *node);	/* its place on a bus, or -1 */
int	mk_plat_place(const char *path);	/* the same, by physical_locator */
void	*mk_heap_alloc(unsigned long size, unsigned long align);
/* The same, but the block ends at or below limit. 0: anywhere. */
void	*mk_heap_alloc_below(unsigned long size, unsigned long align, unsigned long limit);
int	mk_heap_reaches(unsigned long limit);	/* is any of it below limit? */
void	mk_heap_free(void *p);

#endif
