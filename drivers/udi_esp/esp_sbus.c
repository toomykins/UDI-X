/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_esp/esp_sbus.c -- the SCSI port of Sun's sun4m machines: a 53C9x
 * core behind the "DMA2" engine (LSI 64854, also in the STP2000 and NCR 89C100)
 * as a front end for drivers/common/esp.
 *
 * Register set 0 is the chip, register set 1 the engine. The engine also gates
 * the chip's interrupt. Its addresses are those of the SBus, which the
 * machine's IOMMU translates.
 *
 * Other versions of the engine need other steps. They are refused.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/esp/esp.h"

/* The chip's registers are bytes at the start of 32-bit words. */
#define ESP_REG(n)	((n) * 4)
#define ESP_MHZ		40		/* the fastest; a slower one only waits longer */
#define REG_LEN		0x40

#define DMA_CSR		0x0
#define  CSR_ERROR	0x0002
#define  CSR_DRAINING	0x000C
#define  CSR_INT_EN	0x0010
#define  CSR_INVALIDATE	0x0020
#define  CSR_SLAVE_ERR	0x0040		/* a write clears it */
#define  CSR_RESET	0x0080		/* the reset line of the chip */
#define  CSR_WRITE	0x0100		/* to memory */
#define  CSR_ENABLE	0x0200
#define  CSR_BURST	0x000C0000UL	/* set by the firmware */
#define  CSR_3CLKS	0x00400000UL	/* 3 clocks per transfer, not 4 */
#define  CSR_ID_SHIFT	28
#define  CSR_ID_DMA2	0xA
#define DMA_ADDR	0x4		/* counts up, perhaps in the lower 24 bits only */
#define DMA_LEN		0x10

#define DRAIN_USEC	200		/* for the last 32 bytes */

#define ESP_ENGINE_LIST
#define FE_CHIP_INIT	P_SET(ESP_CFG3, 0)
#include "../common/esp/esp_pio.h"

#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define P_IN4(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }
#define P_OUT4(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }
/* a 32-bit constant, lower half first */
#define P_IMM4(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_4BYTE, (udi_ubit16_t)((v) & 0xFFFF) }, \
			{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_4BYTE, (udi_ubit16_t)((v) >> 16) }
/* R1: what stays in the CSR while nothing goes on */
#define P_CSR_KEEP(bits) \
	P_IN4(R1, DMA_CSR), P_IMM4(R0, CSR_BURST | (bits)), \
	{ UDI_PIO_AND + R1, UDI_PIO_4BYTE, R0 }

static udi_pio_trans_t engine[] = {
	/* ESP_E_RESET */
	P_IN4(R1, DMA_CSR),
	{ UDI_PIO_SHIFT_RIGHT + R1, UDI_PIO_4BYTE, CSR_ID_SHIFT },
	{ UDI_PIO_ADD_IMM + R1, UDI_PIO_4BYTE, 0x10000L - CSR_ID_DMA2 },
	P_SKIPZ(R1), P_BR(40),
	P_CSR_KEEP(0), P_IMM4(R0, CSR_3CLKS), P_ORR(R1, R0),
	P_OR(R1, CSR_RESET), P_OUT4(DMA_CSR, R1), P_USEC(10),
	P_CSR_KEEP(CSR_3CLKS), P_OUT4(DMA_CSR, R1), P_USEC(10),
	P_OR(R1, CSR_INVALIDATE | CSR_SLAVE_ERR), P_OUT4(DMA_CSR, R1),
	P_CSR_KEEP(CSR_3CLKS), P_OR(R1, CSR_INT_EN), P_OUT4(DMA_CSR, R1),
	P_END(0),
	P_LABEL(40),
	P_END(1),

	P_LABEL(ESP_E_START),
	P_CSR_KEEP(CSR_3CLKS | CSR_INT_EN),
	P_OR(R1, CSR_INVALIDATE), P_OUT4(DMA_CSR, R1),
	P_CSR_KEEP(CSR_3CLKS | CSR_INT_EN), P_OUT4(DMA_CSR, R1),
	P_LOAD(R0, ESP_M_ADDR), P_OUT4(DMA_ADDR, R0),
	P_LOAD(R0, ESP_M_IN), P_SKIPZ(R0), P_OR(R1, CSR_WRITE),
	P_OR(R1, CSR_ENABLE), P_OUT4(DMA_CSR, R1),
	P_END(0),

	/* The bytes that the engine moved are those that its address went on.
	 * Going out it reads ahead. Coming in it may be rounded up. The core
	 * compares with the chip's own count. After a window that ends at a
	 * multiple of 16 MiB the upper 8 bits need not have followed, so only
	 * the lower 24 count: they go to the top for the sign, and back. */
	P_LABEL(ESP_E_END),
	P_IMM(R5, DRAIN_USEC),
	P_LABEL(41),
	P_IN4(R1, DMA_CSR), P_IMM(R0, 0), P_ORR(R0, R1), P_AND(R0, CSR_DRAINING),
	P_SKIPNZ(R0), P_BR(42),
	P_USEC(1), P_DEC(R5), P_SKIPZ(R5), P_BR(41),
	P_LABEL(42),
	P_AND(R1, CSR_ERROR | CSR_DRAINING | CSR_SLAVE_ERR), P_STORE(ESP_M_DMA, R1),
	P_LOAD(R2, ESP_M_COUNT), P_LOAD(R0, ESP_M_ADDR),
	{ UDI_PIO_ADD + R2, UDI_PIO_4BYTE, R0 },
	P_IN4(R3, DMA_ADDR), { UDI_PIO_SUB + R2, UDI_PIO_4BYTE, R3 },
	P_SHL(R2, 8),
	{ UDI_PIO_CSKIP + R2, UDI_PIO_4BYTE, UDI_PIO_NNEG }, P_IMM(R2, 0),
	{ UDI_PIO_SHIFT_RIGHT + R2, UDI_PIO_4BYTE, 8 },
	P_STORE(ESP_M_LEFT, R2),
	P_CSR_KEEP(CSR_3CLKS | CSR_INT_EN), P_OUT4(DMA_CSR, R1),
	P_END(0),

	P_LABEL(ESP_E_OFF),
	P_CSR_KEEP(CSR_3CLKS), P_OUT4(DMA_CSR, R1),
	P_END(0)
};

static udi_pio_trans_t regs[] = { ESP_PIO_REGS };
static udi_pio_trans_t intr[] = { ESP_PIO_INTR };

static const udi_dma_constraints_attr_spec_t dma[] = {
	{ UDI_DMA_ADDRESSABLE_BITS, 32 },
	{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, ESP_WINDOW_BITS },
	{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
	{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

const esp_front_t esp_front = {
	"SBus ESP",
	regs, NELEM(regs), intr, NELEM(intr),
	0, REG_LEN, UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER,
	dma, NELEM(dma), ESP_WINDOW,
	engine, NELEM(engine), 1, DMA_LEN,
	UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER
};
