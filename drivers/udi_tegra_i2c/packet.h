/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef TEGRA_PACKET_H
#define TEGRA_PACKET_H
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

#define TI_SCRATCH 20
struct ti_bus;
typedef void ti_done(struct ti_bus *, udi_status_t);
struct ti_bus {
	udi_cb_t *work;
	udi_pio_handle_t map;
	ti_done *done;
	void *owner;
	unsigned fifo, id, phase, busy, fault, left, count, pos;
	udi_ubit32_t header, addr, reg;
	udi_ubit8_t data[8];
};
/* Work CB is dedicated for the lifetime of the mapping. The caller
 * owns the clocks, reset, pin state and exclusion of other masters. */
void ti_open(struct ti_bus *, udi_cb_t *, unsigned id, void *, ti_done *);
udi_status_t ti_read(struct ti_bus *, unsigned addr, unsigned reg, unsigned n, ti_done *);
void ti_close(struct ti_bus *);
#endif
