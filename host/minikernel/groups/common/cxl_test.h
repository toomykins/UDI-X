/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the groups cxlmem, cxlmem-window and cxlmem-faults have in common. */
#ifndef CXL_TEST_H
#define CXL_TEST_H

#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "cxlmem_gio.h"

#define MS		10000UL
#define BLOCK		(256UL << 20)	/* what capacities are multiples of */

/* ---- requests ------------------------------------------------------------- */

mk_u64	cxl_get(const mk_u8 *p, int bytes);
void	cxl_put(mk_u8 *p, mk_u64 v, int bytes);
void	cxl_fill(mk_u8 *p, mk_u32 seed, unsigned long len);
int	cxl_variant(const char *name);

/* The unit with this serial number, or -1 */
int	cxl_unit(mk_u64 serial);
/* A request without data */
unsigned cxl_do(int unit, unsigned op, unsigned long offset);
/* A request whose answer may be shorter than the buffer: its length, or -1
 * after reporting a failure */
long	cxl_ask(int unit, unsigned op, unsigned long offset, void *buf,
		unsigned long len);
/* Wait until there are more events than before. 1: the last one has this code */
int	cxl_event(int unit, unsigned before, unsigned code, unsigned long ms);

typedef struct { mk_u64 base, bytes, dpa; mk_u32 ways, granularity; } cxl_map_t;
unsigned cxl_map(int unit, const cxl_map_t *m);
/* DECODER answers with exactly this. NULL: not in use */
int	cxl_decoder(int unit, unsigned n, const cxl_map_t *m);

/* ---- behind the driver's back --------------------------------------------- */

/* A capability in component registers at this address: 2 RAS, 5 decoders */
volatile mk_u32 *cxl_component(mk_u64 base, unsigned id);
/* Where its CXL control register is in configuration space. Bit 2: CXL.mem on.
 * The lock register is 8 bytes further. */
mk_u32	cxl_control(const mk_pci_dev_t *dev);
/* The device was left as QEMU resets it: errors masked, nothing decoded */
int	cxl_is_quiet(const mk_pci_dev_t *dev);

/* Unload the driver. Load it and find so many units. Both */
int	cxl_unload(void);
int	cxl_load(int units);
int	cxl_reload(int units);
/* Replace the clients of all units. The driver stays, the numbers of the units
 * can change. */
int	cxl_new_clients(int units);

#endif
