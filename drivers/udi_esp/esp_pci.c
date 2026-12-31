/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_esp/esp_pci.c -- the AMD Am53C974 "PCscsi": a 53C9x core with a
 * PCI bus master, as a front end for drivers/common/esp. Also on the Tekram
 * DC-390, whose settings EEPROM is not read.
 *
 * The DMA engine moves one contiguous range. Its other mode, a list of pages,
 * is not used. Only the chip's own interrupts are enabled: they tell all
 * that the engine's could.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/esp/esp.h"

/* The chip's registers are bytes, 4 apart, at the start of the I/O BAR. */
#define ESP_REG(n)	((n) * 4)
#define ESP_MHZ		40

/* The DMA engine's are 32 bits wide. */
#define DMA_CMD		0x40
#define  CMD_IDLE	0x00
#define  CMD_BLAST	0x01		/* write out what is in the DMA FIFO */
#define  CMD_START	0x03
#define  CMD_IN_SHIFT	7		/* bit 7: to memory */
#define DMA_COUNT	0x44
#define DMA_ADDR	0x48
#define DMA_LEFT	0x4C		/* working byte counter */
#define DMA_STAT	0x54
#define  STAT_ERROR	0x02
#define  STAT_ABORTED	0x04
#define  STAT_DONE	0x08
#define  STAT_BLASTED	0x20
#define  STAT_PCI_ABORT	0x40
#define  STAT_BAD	(STAT_ERROR | STAT_ABORTED | STAT_PCI_ABORT)
#define REG_LEN		0x80

/* This chip's own bits, see Am53C974 Control Registers Three and Four */
#define CFG3_FAST_CLOCK	0x08		/* above 25 MHz */
#define CFG4_NEGATION	0x04		/* active negation of REQ, ACK and data */

#define FLUSH_USEC	200		/* for 96 bytes over PCI */

#define R0	UDI_PIO_R0
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define P_IN4(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }
#define P_OUT4(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), UDI_PIO_4BYTE, (reg) }

#define FE_CHIP_INIT \
	P_SET(ESP_CFG3, CFG3_FAST_CLOCK), \
	P_SET(ESP_CFG4, CFG4_NEGATION)

/* IDLE stops a running transfer too. */
#define FE_DMA_STOP \
	P_IMM(R0, CMD_IDLE), P_OUT4(DMA_CMD, R0)

/* R4: the direction bit, which goes with every command */
#define FE_DMA_DIR \
	P_LOAD(R4, ESP_M_IN), P_SHL(R4, CMD_IN_SHIFT)

#define FE_DMA_SETUP \
	FE_DMA_DIR, P_OUT4(DMA_CMD, R4), \
	P_LOAD(R0, ESP_M_COUNT), P_OUT4(DMA_COUNT, R0), \
	P_LOAD(R0, ESP_M_ADDR), P_OUT4(DMA_ADDR, R0)

#define FE_DMA_GO \
	P_OR(R4, CMD_START), P_OUT4(DMA_CMD, R4)

/*
 * To memory, the chip's interrupt can come before the last bytes are there:
 *  - the chip's counter (R2) is 0: the engine finishes by itself. Wait for it;
 *  - else, or if it does not finish, the target sent less. The engine does not
 *    know that this is the end and has to be told, once the chip has passed on
 *    all it can.
 * Reading DMA_STAT clears it, so R5 collects the bits.
 */
#define FE_DMA_END \
	FE_DMA_DIR, \
	P_IMM(R5, 0), P_IMM(R3, FLUSH_USEC), \
	P_SKIPNZ(R4), P_BR(39), \
	P_SKIPZ(UDI_PIO_R2), P_BR(34), \
	\
	P_LABEL(32), \
	P_IN4(R0, DMA_STAT), P_ORR(R5, R0), \
	P_AND(R0, STAT_DONE | STAT_BAD), P_SKIPZ(R0), P_BR(39), \
	P_USEC(1), P_DEC(R3), P_SKIPZ(R3), P_BR(32), \
	P_IMM(R3, FLUSH_USEC), \
	\
	P_LABEL(34), \
	P_IN(R0, ESP_FFLAGS), P_AND(R0, 0x1E), P_SKIPNZ(R0), P_BR(35), \
	P_USEC(1), P_DEC(R3), P_SKIPZ(R3), P_BR(34), \
	P_LABEL(35), \
	P_IMM(R3, FLUSH_USEC), \
	P_IMM(R0, CMD_BLAST), P_ORR(R0, R4), P_OUT4(DMA_CMD, R0), \
	P_LABEL(36), \
	P_IN4(R0, DMA_STAT), P_ORR(R5, R0), \
	P_AND(R0, STAT_BLASTED | STAT_BAD), P_SKIPZ(R0), P_BR(39), \
	P_USEC(1), P_DEC(R3), P_SKIPZ(R3), P_BR(36), \
	\
	P_LABEL(39), \
	P_IN4(R0, DMA_LEFT), P_STORE(ESP_M_LEFT, R0), \
	P_IN4(R0, DMA_STAT), P_ORR(R5, R0), P_AND(R5, STAT_BAD), \
	P_STORE(ESP_M_DMA, R5), \
	P_OUT4(DMA_CMD, R4)		/* idle */

#include "../common/esp/esp_pio.h"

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
	"Am53C974",
	regs, NELEM(regs), intr, NELEM(intr),
	UDI_PCI_BAR_0, REG_LEN, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
	dma, NELEM(dma), ESP_WINDOW,
	NULL, 0, 0, 0, 0
};
