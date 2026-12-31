/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_qspi/gqspi.c -- the generic Quad-SPI controller of the
 * ZynqMP.
 *
 * It executes a FIFO of 32 instructions: select a chip, send a byte that is
 * in the instruction, send or receive so many bytes, or just clock. Data to
 * send comes from a FIFO of 64 words. Received data goes through another to a
 * DMA engine that writes whole words, or is read from a register.
 *
 * The FIFO is empty when the last instruction has begun, so the driver ends
 * each run with one that has no data: idle time with or without a chip select.
 */
#include "zynq_spi.h"

#define R_CONFIG	0x100
#define  CONFIG_DMA	0x80000000UL
#define  CONFIG_MANUAL	0x20000000UL	/* instructions wait for a start */
#define  CONFIG_START	0x10000000UL
#define  CONFIG_WP_HOLD	0x00080000UL	/* drive these pins high */
#define  CONFIG_DIV	3		/* the clock / 2^(this + 1) */
#define  CONFIG_CPHA	0x04
#define  CONFIG_CPOL	0x02
#define R_ISR		0x104
#define  INT_TX_EMPTY	0x0100
#define  INT_IDLE	0x0080		/* no more instructions */
#define  INT_POLL	0x0002		/* the only one to clear */
#define  INT_ALL	0x0FBE
#define R_IER		0x108
#define R_IDR		0x10C
#define R_IMR		0x110		/* 1: the interrupt is off */
#define R_ENABLE	0x114
#define R_TXD		0x11C
#define R_RXD		0x120
#define R_TX_THRESHOLD	0x128
#define R_RX_THRESHOLD	0x12C
#define R_DO		0x140		/* the instructions */
#define  DO_BYTES	0x00000100UL	/* a number of them, not one byte */
#define  DO_POWER	0x00000200UL	/* 2 to the power of the number */
#define  DO_ONE_LINE	0x00000400UL
#define  DO_CS_LOWER	0x00001000UL
#define  DO_CS_UPPER	0x00002000UL
#define  DO_BUS_LOWER	0x00004000UL
#define  DO_BUS_UPPER	0x00008000UL
#define  DO_SEND	0x00010000UL
#define  DO_RECEIVE	0x00020000UL
#define R_SELECT	0x144		/* this controller, or the older one */
#define R_FIFO_CTRL	0x14C
#define  FIFO_RESET	0x07
#define R_THRESHOLD	0x150
#define R_ID		0x1FC
#define R_DMA		0x800
#define  DMA_CTRL_RESET	0x803FFA00UL
#define REG_SIZE	0x830

#define CS_SETUP	5		/* clocks */
#define CS_HOLD		4
#define FIFO_BYTES	252

static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	/* pending and not off. If all reads as ones, that is nothing. */
	IMM(R4, 0xFFFF),
	IN(R0, R_IMR), XOR(R0, R4), IN(R1, R_ISR), AND(R0, R1), ANDI(R0, INT_ALL),
	IN(R2, R_DMA + DMA_INT_MASK), XOR(R2, R4),
	IN(R3, R_DMA + DMA_INT), AND(R2, R3), ANDI(R2, DMA_INT_ALL),
	OR(R0, R2), SKIPNZ(R0), BR(9),
	IMM(R1, INT_ALL), OUT(R1, R_IDR),
	IMM(R1, DMA_INT_ALL), OUT(R1, R_DMA + DMA_INT_DIS),
	ENDI(1),
	INTR_END
};

static const udi_ubit16_t saved[] = { R_SELECT };

/* ---- reset ------------------------------------------------------------------- */

static void
reset_idle(rdata_t *rd)
{
	zq_script(rd);
	WRITE(rd, R_ENABLE, 0);
	if (rd->final)
		WRITE(rd, R_SELECT, rd->saved[0]);
	zq_run(rd, rd->after_reset);
}

static void
reset_wait(rdata_t *rd)
{
	zq_delay(rd, 10, reset_idle);
}

static void
reset(rdata_t *rd)
{
	udi_ubit32_t config = CONFIG_MANUAL | CONFIG_WP_HOLD;

	rd->selected = FALSE;
	zq_script(rd);
	WRITE(rd, R_SELECT, 1);
	WRITE(rd, R_IDR, INT_ALL);
	WRITE(rd, R_DMA + DMA_INT_DIS, DMA_INT_ALL);
	WRITE(rd, R_ENABLE, 0);
	WRITE(rd, R_CONFIG, config);
	WRITE(rd, R_FIFO_CTRL, FIFO_RESET);
	WRITE(rd, R_ISR, INT_POLL);
	WRITE(rd, R_DMA + DMA_INT, DMA_INT_ALL);
	WRITE(rd, R_DMA + DMA_CTRL, DMA_CTRL_RESET);
	WRITE(rd, R_TX_THRESHOLD, 1);
	WRITE(rd, R_RX_THRESHOLD, 1);
	WRITE(rd, R_THRESHOLD, 16);
	/* The chip select follows the last instruction. */
	WRITE(rd, R_ENABLE, 1);
	WRITE(rd, R_DO, DO_ONE_LINE | CS_HOLD);
	WRITE(rd, R_CONFIG, config | CONFIG_START);
	zq_run(rd, reset_wait);
}

/* ---- a transfer ---------------------------------------------------------------- */

static void next_part(rdata_t *rd);

static void
ended(rdata_t *rd)
{
	if (rd->done < rd->len)
		next_part(rd);
	else
		zq_finish(rd);
}

static void
synced(rdata_t *rd)
{
	zq_store(rd, rd->dma_mem, rd->part, ended);
}

static void
received(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->part; i++)
		rd->bytes[i] = (udi_ubit8_t)(rd->mem[M_DATA] >> 8 * i);
	zq_store(rd, rd->bytes, rd->part, ended);
}

static void
looked(rdata_t *rd)
{
	udi_ubit32_t status = GOT(rd, 0), dma = GOT(rd, 1);
	udi_ubit32_t want = INT_IDLE | INT_TX_EMPTY;

	if (status == ALL_ONES) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	if (rd->by_dma && (dma & DMA_INT_ERRORS)) {
		zq_fail(rd, UDI_STAT_HW_PROBLEM, "DMA error");
		return;
	}
	if ((status & want) != want || (rd->by_dma && !(dma & DMA_INT_DONE))) {
		zq_look_again(rd);
		return;
	}
	if (rd->by_dma) {
		rd->dma_runs = FALSE;
		zq_sync(rd, synced);
	} else if (rd->receive && rd->part != 0) {
		zq_script(rd);
		zq_do(rd, DO_FIFO_IN | R_RXD, 1);
		zq_run(rd, received);
	} else {
		rd->done += rd->part;
		ended(rd);
	}
}

static void
look(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_ISR);
	READ(rd, R_DMA + DMA_INT);
	zq_run(rd, looked);
}

static void
started(rdata_t *rd)
{
	zq_wait(rd, rd->part + 16, look);
}

/* The whole read command: the controller sends bytes that are in the
 * instructions. */
static void
flash_command(rdata_t *rd, udi_ubit32_t chip)
{
	udi_ubit32_t dummies = SPI_FLASH_DUMMIES(rd->flash_how);
	int shift = rd->flash_how & SPI_FLASH_ADDR4 ? 24 : 16;

	WRITE(rd, R_DO, chip | DO_SEND | SPI_FLASH_COMMAND(rd->flash_how));
	for (; shift >= 0; shift -= 8)
		WRITE(rd, R_DO, chip | DO_SEND | (rd->flash_at >> shift & 0xFF));
	if (dummies != 0)
		WRITE(rd, R_DO, chip | DO_BYTES | dummies * 8);		/* clocks */
}

/* Up to 17 instructions and 9 other registers. */
static void
next_part(rdata_t *rd)
{
	udi_ubit32_t left = rd->len - rd->done, chip, bit, config = rd->config;

	chip = DO_ONE_LINE | (rd->cur_cs & 1 ? DO_CS_UPPER : DO_CS_LOWER) |
	       (rd->cur_cs & 2 ? DO_BUS_UPPER : DO_BUS_LOWER);
	rd->by_dma = FALSE;
	rd->part = left;
	if (rd->send && left != 0) {
		if (rd->part > FIFO_BYTES)
			rd->part = FIFO_BYTES;
		zq_fetch(rd, rd->part);
	} else if (rd->receive && left >= 4) {
		rd->part -= left % 4;
		if (rd->part > DMA_SIZE)
			rd->part = DMA_SIZE;
		rd->by_dma = TRUE;
	}
	zq_script(rd);
	if (!rd->selected) {
		WRITE(rd, R_DO, chip | CS_SETUP);
		rd->selected = TRUE;
	}
	if (rd->op == SPI_GIO_OP_READ_FLASH && !rd->flash_sent) {
		flash_command(rd, chip);
		rd->flash_sent = TRUE;
	}
	if (rd->by_dma) {
		config |= CONFIG_DMA;
		WRITE(rd, R_DMA + DMA_INT, DMA_INT_ALL);
		WRITE(rd, R_DMA + DMA_ADDR, rd->dma_address);
		WRITE(rd, R_DMA + DMA_ADDR_HIGH, 0);
		WRITE(rd, R_CONFIG, config);
		WRITE(rd, R_DMA + DMA_SIZE_REG, rd->part);
		for (bit = 14; bit >= 8; bit--)
			if (rd->part >> bit & 1)
				WRITE(rd, R_DO, chip | DO_RECEIVE | DO_BYTES | DO_POWER | bit);
		if (rd->part & 0xFF)
			WRITE(rd, R_DO, chip | DO_RECEIVE | DO_BYTES | (rd->part & 0xFF));
	} else if (rd->part != 0) {
		if (rd->send)
			zq_do(rd, DO_FIFO_OUT | R_TXD, (rd->part + 3) / 4);
		WRITE(rd, R_DO, chip | (rd->send ? DO_SEND : DO_RECEIVE) | DO_BYTES | rd->part);
	}
	if (rd->part == left && !rd->keep) {
		WRITE(rd, R_DO, DO_ONE_LINE | CS_HOLD);
		rd->selected = FALSE;
	} else
		WRITE(rd, R_DO, chip | 1);
	WRITE(rd, R_CONFIG, config | CONFIG_START);
	if (rd->by_dma)
		WRITE(rd, R_DMA + DMA_INT_EN, DMA_INT_DONE | DMA_INT_ERRORS);
	else
		WRITE(rd, R_IER, INT_IDLE);
	rd->dma_runs = rd->by_dma;
	zq_run(rd, started);
}

static void
start(rdata_t *rd)
{
	udi_ubit32_t shift = 0;

	rd->flash_sent = FALSE;
	if (rd->was_held) {
		next_part(rd);
		return;
	}
	while (2UL << shift < rd->div)
		shift++;
	rd->config = CONFIG_MANUAL | CONFIG_WP_HOLD | shift << CONFIG_DIV |
		     (rd->mode & SPI_GIO_CPHA ? CONFIG_CPHA : 0) |
		     (rd->mode & SPI_GIO_CPOL ? CONFIG_CPOL : 0);
	zq_script(rd);
	WRITE(rd, R_ENABLE, 0);
	WRITE(rd, R_CONFIG, rd->config);
	WRITE(rd, R_ENABLE, 1);
	zq_run(rd, next_part);
}

/* Above 40 MHz the controller needs delays that this driver does not set. */
const kind_t zq_gqspi = {
	"xlnx,zynqmp-qspi-1.0", K_FLASH_OPS | K_DMA, 0,
	SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_HOLD | SPI_LIM_F_HALF,
	4, REG_SIZE, 2, 256, 40000000UL, R_ID, 0xFFFF0000UL, 0x010A0000UL, saved, NELEM(saved),
	intr_list, NELEM(intr_list), NULL, start, reset
};
