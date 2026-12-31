/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the parts of this test share. */
#ifndef PPC_H
#define PPC_H
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "mk_gio.h"
#include "qtest.h"

extern const struct qt_board ppce500, mpc8544ds, ref405ep, sam460ex;

static inline unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 200);
}

static inline void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static inline uint32_t get32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static inline bool bound(const char *when)
{
	return qt_check(qt_bound("ppc_soc") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* gpio.c */
extern const struct qt_device gpio, gpio_pins, gpio_no_irq, gpio_short, gpio_arm;
void pins(void), edges(void), power_pin(void), gpio_inflight(void), gpio_no_interrupt(void), gpio_refused(void);

/* iic.c */
extern const struct qt_device iic_405, iic_460_0, iic_460_1, iic_no_clock, iic_slow;
void iic_images(void), iic_transfers(void), iic_board_slaves(void), iic_errors(void), iic_inflight(void),
     iic_refused(void);

/* gpt.c */
extern const struct qt_device gpt_model, gpt_stand_in;
void gpt_refused(void), timers(void), timers_late(void), timers_inflight(void);

/* boards.c */
extern const struct qt_device fpga, guts_8544, guts_e500, guts_short;
void fpga_registers(void), guts(void);

#endif
