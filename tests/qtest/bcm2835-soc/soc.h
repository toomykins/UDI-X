/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef SOC_H
#define SOC_H
#include <udi.h>
#include "qtest.h"

/* The peripherals of the BCM2835, and of the BCM2836 and BCM2837. */
#define OLD		0x20000000
#define NEW		0x3f000000
#define SYSTIMER	0x003000
#define MPHI		0x006000
#define DMA		0x007000
#define CPRMAN		0x101000
#define THERMAL		0x212000

#define PERIPHERAL(name)	{ .path = "/machine/soc/peripherals/" name, .output = "sysbus-irq" }
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, v)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, (v))
#define ONES		0xffffffffu

/* A 32-bit little-endian word of a udi_gio buffer */
static inline uint32_t word(const uint8_t *b, unsigned i)
{
	return b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 | (uint32_t)b[4 * i + 3] << 24;
}
static inline void set_word(uint8_t *b, unsigned i, uint32_t v)
{
	b[4 * i] = (uint8_t)v;
	b[4 * i + 1] = (uint8_t)(v >> 8);
	b[4 * i + 2] = (uint8_t)(v >> 16);
	b[4 * i + 3] = (uint8_t)(v >> 24);
}

extern const struct qt_device systimer_old, systimer_new, systimer_short, systimer_deaf, systimer_fast;
void systimer_run(void);
void systimer_errors(void);
void systimer_wrap(void);
void systimer_choice(void);

extern const struct qt_device thermal_2835, thermal_2836, thermal_2837, thermal_short, thermal_2711;
void thermal_run(void);
void thermal_errors(void);
void thermal_choice(void);

extern const struct qt_device mphi_old, mphi_new, mphi_short, mphi_deaf;
void mphi_run(void);
void mphi_errors(void);
void mphi_choice(void);

extern const struct qt_device dma_old, dma_new, dma_two, dma_none, dma_short, dma_deaf, dma_blind, dma_odd, dma_long;
void dma_copy(void);
void dma_peripheral(void);
void dma_errors(void);
void dma_dead(void);
void dma_choice(void);

extern const struct qt_device cprman_old, cprman_new, cprman_short, cprman_slow;
void cprman_rates(void);
void cprman_control(void);
void cprman_refused(void);
void cprman_choice(void);

#endif
