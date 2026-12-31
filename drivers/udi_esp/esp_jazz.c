/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_esp/esp_jazz.c -- the SCSI port of MIPS Jazz machines (Magnum
 * 4000, Olivetti M700, Acer PICA-61) in little-endian mode: a 53C9x core on a
 * DMA channel of the R4030, as a front end for drivers/common/esp.
 *
 * Register set 0 is the chip, register set 1 the channel. Its addresses go
 * through the R4030's translation table, which belongs to the platform.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/esp/esp.h"

#define ESP_REG(n)	(n)
#define ESP_MHZ		40
#define REG_LEN		0x10

/* 32-bit registers, 8 bytes apart */
#define CH_MODE		0x00
#define  MODE_80NS	0x01
#define  MODE_16BIT	0x10
#define CH_ENABLE	0x08
#define  EN_ON		0x0001
#define  EN_TO_DEVICE	0x0002
#define  EN_DONE	0x0100		/* these three: write 1 to clear */
#define  EN_MEM_ERR	0x0200
#define  EN_ADDR_ERR	0x0400
#define CH_COUNT	0x10		/* counts down */
#define CH_ADDR		0x18
#define CH_LEN		0x20

#define ESP_ENGINE_LIST
#define FE_CHIP_INIT	P_SET(ESP_CFG3, 0)
#include "../common/esp/esp_pio.h"

#define R0	UDI_PIO_R0
#define P_IN4(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }
#define P_OUT4(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }
#define P_SET4(reg, v)	P_IMM(R0, (v)), P_OUT4(reg, R0)

static udi_pio_trans_t engine[] = {
	/* ESP_E_RESET */
	P_SET4(CH_ENABLE, 0),
	P_SET4(CH_MODE, 0),
	P_END(0),

	P_LABEL(ESP_E_START),
	P_SET4(CH_ENABLE, EN_DONE | EN_MEM_ERR | EN_ADDR_ERR),
	P_SET4(CH_MODE, MODE_80NS | MODE_16BIT),
	P_LOAD(R0, ESP_M_ADDR), P_OUT4(CH_ADDR, R0),
	P_LOAD(R0, ESP_M_COUNT), P_OUT4(CH_COUNT, R0),
	P_LOAD(R0, ESP_M_IN), P_SKIPNZ(R0), P_BR(40),
	P_SET4(CH_ENABLE, EN_ON),
	P_END(0),
	P_LABEL(40),
	P_SET4(CH_ENABLE, EN_ON | EN_TO_DEVICE),
	P_END(0),

	P_LABEL(ESP_E_END),
	P_IN4(R0, CH_ENABLE), P_AND(R0, EN_MEM_ERR | EN_ADDR_ERR),
	P_STORE(ESP_M_DMA, R0),
	P_IN4(R0, CH_COUNT), P_STORE(ESP_M_LEFT, R0),
	P_SET4(CH_ENABLE, 0),
	P_END(0),

	P_LABEL(ESP_E_OFF),
	P_SET4(CH_ENABLE, 0),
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
	"Jazz ESP",
	regs, NELEM(regs), intr, NELEM(intr),
	0, REG_LEN, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
	dma, NELEM(dma), ESP_WINDOW,
	engine, NELEM(engine), 1, CH_LEN,
	UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER
};
