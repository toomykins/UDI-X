/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef XILINX_TEST_H
#define XILINX_TEST_H
#include <string.h>
#include "qtest.h"

/* Addresses and interrupt numbers are those of the boards' device trees. */
#define INTC		0x81800000u	/* on all three */
#define INTC_ISR	(INTC + 0x00)
#define INTC_IER	(INTC + 0x08)
#define INTC_IAR	(INTC + 0x0c)
#define INTC_MER	(INTC + 0x1c)
#define TIMER		0x83c00000u	/* likewise */

#define S3A_ETHLITE	0x81000000u
#define S3A_UARTLITE	0x84000000u
#define S3A_TIMER_IRQ	0
#define S3A_ETHLITE_IRQ	1
#define S3A_UARTLITE_IRQ 3

#define ML605_ETH	0x82780000u
#define ML605_DMA	0x84600000u
#define ML605_SPI	0x40a00000u
#define ML605_DMA_RX_IRQ 0
#define ML605_DMA_TX_IRQ 1
#define ML605_TIMER_IRQ	2
#define ML605_ETH_IRQ	3
#define ML605_SPI_IRQ	4

#define ML507_TIMER_IRQ	3

/* The first device of the case, and one of its registers. QEMU's devices have
 * the byte order of the target: qemu-system-microblazeel is little-endian, the
 * other two are not. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	reg_at(DEVICE->regs[0].base + (offset))
#define POKE(offset, value)	poke_at(DEVICE->regs[0].base + (offset), value)

static inline enum qt_order order(void)
{
	return strcmp(qt_case->board->qemu, "microblazeel") ? QT_BIG : QT_LITTLE;
}

static inline uint32_t reg_at(uint64_t address)
{
	return (uint32_t)qt_read(address, 4, order());
}

static inline void poke_at(uint64_t address, uint32_t value)
{
	qt_write(address, 4, order(), value);
}

/* Two of the cores send pulses. The board's interrupt controller catches them, as
 * it would for an OS, which acknowledges an edge before it calls a handler. */
void intc_setup(void);
bool intc_edge(unsigned irq);

/* uartlite.c */
void uart_run(void), uart_polled(void), uart_choice(void);
extern const struct qt_device uartlite_be, uartlite_le, uart_bare, uart_swapped, uart_rateless, uart_cut, uart_seven;

/* timer.c */
void timer_firmware(void), timer_run(void), timer_long(void), timer_choice(void);
extern const struct qt_device timer_s3a_be, timer_s3a_le, timer_ml605_be, timer_ml605_le, timer_ml507;
extern struct qt_device timer_fickle;

/* spi.c */
void spi_images(void), spi_flash(void), spi_polled(void), spi_refused(void), spi_errors(void), spi_probe(void);
void spi_unbind(void);
extern const struct qt_device spi_be, spi_le, spi_lines, spi_bare;
extern struct qt_device spi_probed;

/* emaclite.c */
void emaclite_run(void), emaclite_pairs(void), emaclite_requests(void), emaclite_errors(void), emaclite_link(void);
void emaclite_refused(void), emaclite_busy(void);
extern const struct qt_device emaclite_be, emaclite_le, emaclite_two, emaclite_two_le, emaclite_phy;
extern struct qt_device emaclite_odd;

/* axienet.c */
void axienet_run(void), axienet_filter(void), axienet_link(void), axienet_damage(void), axienet_recovery(void);
void axienet_refused(void), axienet_gigabit(void);
extern const struct qt_device axienet, axienet_giga, axienet_shared;
extern struct qt_device axienet_odd;
#endif
