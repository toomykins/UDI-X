/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_qspi/spips.c -- the SPI controller of the Zynq-7000 and
 * ZynqMP, which is Cadence's, and the Zynq-7000's Quad-SPI controller, which
 * has the same registers and a few more.
 *
 * Both are two FIFOs with a shift register between them. A byte comes back for
 * every byte that goes out, so the driver fills the transmit FIFO once and sets
 * the threshold of the receive FIFO to the same number. The interrupt then
 * means that all are back, and nothing can overflow.
 *
 * An entry of the FIFOs is a byte in the first controller and 4 bytes in the
 * second. That one has three more registers for 1, 2 and 3 bytes. They must
 * not be mixed with others in the FIFO, and what comes back for them is in the
 * highest bytes of the word.
 */
#include "zynq_spi.h"

#define R_CR		0x00
#define  CR_FLASH	0x80000000UL	/* Quad-SPI: IO mode for flash */
#define  CR_HOLD_PIN	0x00080000UL	/* Quad-SPI: drive HOLD and WP */
#define  CR_MANUAL_CS	0x00004000UL
#define  CR_CS_SHIFT	10		/* active low */
#define  CR_CS_NONE	0x00003C00UL
#define  CR_WORDS	0x000000C0UL	/* Quad-SPI: 32-bit FIFO entries */
#define  CR_DIV_SHIFT	3		/* the clock / 2^(this + 1) */
#define  CR_CPHA	0x04
#define  CR_CPOL	0x02
#define  CR_MASTER	0x01
#define R_ISR		0x04
#define  INT_OVERFLOW	0x01
#define  INT_MODE_FAIL	0x02		/* not in the Quad-SPI controller */
#define  INT_RX		0x10		/* the receive FIFO's threshold */
#define  INT_ALL	0x7F
#define R_IER		0x08
#define R_IDR		0x0C
#define R_IMR		0x10		/* 1: the interrupt is on */
#define R_ER		0x14
#define R_TXD		0x1C
#define R_RXD		0x20
#define R_TX_THRESHOLD	0x28
#define R_RX_THRESHOLD	0x2C
#define R_TXD1		0x80		/* then for 2 and 3 bytes */
#define R_LINEAR	0xA0		/* Quad-SPI */
#define  LINEAR_ON	0x80000000UL
#define  LINEAR_DUMMY	8
#define R_ID		0xFC
#define REG_SIZE	0x100

#define FIFO_SPI	128
#define FIFO_QSPI	63
#define LINEAR_SIZE	0x1000000UL	/* 3 address bytes */

static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	IN(R0, R_ISR),
	/* a controller that is gone reads as ones */
	MOV(R1, R0), SHR(R1, 16), SKIPZ(R1), BR(9),
	IN(R1, R_IMR), AND(R0, R1), SKIPNZ(R0), BR(9),
	IMM(R1, INT_ALL), OUT(R1, R_IDR),
	{ UDI_PIO_END, B2, R0 },
	INTR_END
};

static const udi_ubit16_t saved[] = { R_CR, R_LINEAR };

static udi_ubit32_t
cs_idle(rdata_t *rd)
{
	return rd->config | CR_CS_NONE;
}

/* ---- reset ------------------------------------------------------------------- */

static void
reset_stopped(rdata_t *rd)
{
	zq_script(rd);
	WRITE(rd, R_ER, 0);
	WRITE(rd, R_RX_THRESHOLD, 1);
	zq_do(rd, DO_DRAIN, FIFO_SPI);
	WRITE(rd, R_ISR, INT_ALL);
	if (rd->kind == &zq_qspi)
		WRITE(rd, R_LINEAR, rd->final ? rd->saved[1] : 0);
	if (rd->final)
		WRITE(rd, R_CR, rd->saved[0] | CR_CS_NONE);
	zq_run(rd, rd->after_reset);
}

/* There is no way to discard what is in the transmit FIFO. After a failure let
 * it go out to nobody. */
static void
reset_flush(rdata_t *rd)
{
	zq_delay(rd, FIFO_QSPI * 4 * 8000 / (rd->hz / 1000 + 1) + 10, reset_stopped);
}

static void
reset(rdata_t *rd)
{
	udi_boolean_t flush = rd->config != 0;

	if (!flush)
		rd->config = CR_MANUAL_CS | CR_MASTER;
	zq_script(rd);
	WRITE(rd, R_IDR, INT_ALL);
	WRITE(rd, R_CR, cs_idle(rd));
	zq_run(rd, flush && !rd->final ? reset_flush : reset_stopped);
}

/* ---- a transfer ---------------------------------------------------------------- */

static void next_part(rdata_t *rd);

static void
received(rdata_t *rd)
{
	udi_ubit32_t *data = rd->mem + M_DATA, i, shift = 0;

	if (GOT(rd, 1) & INT_OVERFLOW) {
		zq_fail(rd, UDI_STAT_HW_PROBLEM, "receive overflow");
		return;
	}
	if (rd->kind == &zq_spi) {
		for (i = 0; i < rd->part; i++)
			rd->bytes[i] = (udi_ubit8_t)data[i];
	} else {
		if (rd->part < 4)
			shift = 8 * (4 - rd->part);
		for (i = 0; i < rd->part; i++)
			rd->bytes[i] = (udi_ubit8_t)(data[i / 4] >> (shift + 8 * (i % 4)));
	}
	zq_store(rd, rd->bytes, rd->part, next_part);
}

static void
looked(rdata_t *rd)
{
	udi_ubit32_t status = GOT(rd, 0);

	if (status >> 16 != 0) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	status |= rd->event_bits & INT_ALL & ~INT_RX;
	if (status & (INT_OVERFLOW | (rd->kind == &zq_spi ? INT_MODE_FAIL : 0))) {
		zq_fail(rd, UDI_STAT_HW_PROBLEM, "overflow, or another master");
		return;
	}
	if (!(status & INT_RX)) {
		zq_look_again(rd);
		return;
	}
	zq_script(rd);
	zq_do(rd, DO_FIFO_IN | R_RXD, rd->words);
	READ(rd, R_ISR);
	zq_run(rd, received);
}

static void
look(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_ISR);
	zq_run(rd, looked);
}

static void
filled(rdata_t *rd)
{
	zq_wait(rd, rd->part, look);
}

static void
next_part(rdata_t *rd)
{
	udi_ubit32_t left = rd->len - rd->done, to = R_TXD, i;

	if (left == 0) {
		if (rd->keep) {
			zq_finish(rd);
			return;
		}
		zq_script(rd);
		WRITE(rd, R_CR, cs_idle(rd));
		WRITE(rd, R_ER, 0);
		zq_run(rd, zq_finish);
		return;
	}
	if (rd->kind == &zq_spi) {
		rd->words = left < FIFO_SPI ? left : FIFO_SPI;
		zq_fetch(rd, rd->words);
		for (i = 0; i < rd->words; i++)
			rd->mem[M_DATA + i] = rd->bytes[i];
	} else if (left >= 4) {
		rd->words = left / 4 < FIFO_QSPI ? left / 4 : FIFO_QSPI;
		zq_fetch(rd, rd->words * 4);
	} else {
		rd->words = 1;
		to = R_TXD1 + 4 * (left - 1);
		zq_fetch(rd, left);
	}
	zq_script(rd);
	WRITE(rd, R_RX_THRESHOLD, rd->words);
	WRITE(rd, R_ISR, INT_ALL);
	zq_do(rd, DO_FIFO_OUT | to, rd->words);
	WRITE(rd, R_IER, INT_RX | INT_OVERFLOW |
			 (rd->kind == &zq_spi ? INT_MODE_FAIL : 0));
	zq_run(rd, filled);
}

/* ---- the Quad-SPI controller's window -------------------------------------------- */

static void linear_part(rdata_t *rd);

static void
linear_got(rdata_t *rd)
{
	udi_ubit32_t skip = (rd->flash_at + rd->done) % 4, i;

	for (i = 0; i < rd->part; i++)
		rd->bytes[i] = (udi_ubit8_t)(rd->mem[M_DATA + (skip + i) / 4] >>
					     8 * ((skip + i) % 4));
	zq_store(rd, rd->bytes, rd->part, linear_part);
}

static void
linear_part(rdata_t *rd)
{
	udi_ubit32_t at = rd->flash_at + rd->done, left = rd->len - rd->done;

	if (left == 0) {
		zq_script(rd);
		WRITE(rd, R_ER, 0);
		WRITE(rd, R_LINEAR, 0);
		WRITE(rd, R_CR, cs_idle(rd));
		zq_run(rd, zq_finish);
		return;
	}
	rd->part = DATA_WORDS * 4 - at % 4;
	if (rd->part > left)
		rd->part = left;
	rd->mem[M_OFFSET] = at - at % 4;
	rd->mem[M_WORDS] = (at % 4 + rd->part + 3) / 4;
	zq_window_in(rd, linear_got);
}

static udi_status_t
check(rdata_t *rd)
{
	udi_ubit32_t command = SPI_FLASH_COMMAND(rd->flash_how);

	if (rd->op != SPI_GIO_OP_READ_FLASH)
		return UDI_OK;
	/* The controller knows the dummy bytes of the commands that it takes. */
	if (!rd->has_window || (rd->flash_how & SPI_FLASH_ADDR4) ||
	    (command != 0x03 && command != 0x0B) ||
	    SPI_FLASH_DUMMIES(rd->flash_how) != (command == 0x0B))
		return UDI_STAT_NOT_SUPPORTED;
	return UDI_OK;
}

static void
start(rdata_t *rd)
{
	udi_ubit32_t shift = 0;

	if (rd->was_held) {
		next_part(rd);
		return;
	}
	while (2UL << shift < rd->div)
		shift++;
	rd->config = CR_MANUAL_CS | CR_MASTER | shift << CR_DIV_SHIFT |
		     (rd->mode & SPI_GIO_CPHA ? CR_CPHA : 0) |
		     (rd->mode & SPI_GIO_CPOL ? CR_CPOL : 0);
	if (rd->kind == &zq_qspi)
		rd->config |= CR_FLASH | CR_WORDS | CR_HOLD_PIN;
	zq_script(rd);
	WRITE(rd, R_ER, 0);
	WRITE(rd, R_RX_THRESHOLD, 1);
	zq_do(rd, DO_DRAIN, FIFO_SPI);
	WRITE(rd, R_CR, cs_idle(rd));
	if (rd->op == SPI_GIO_OP_READ_FLASH) {
		/* The controller moves the chip select. */
		WRITE(rd, R_CR, (cs_idle(rd) & ~CR_MANUAL_CS) ^ 1UL << CR_CS_SHIFT);
		WRITE(rd, R_LINEAR, LINEAR_ON | SPI_FLASH_COMMAND(rd->flash_how) |
				    SPI_FLASH_DUMMIES(rd->flash_how) << LINEAR_DUMMY);
		WRITE(rd, R_ER, 1);
		zq_run(rd, linear_part);
		return;
	}
	WRITE(rd, R_TX_THRESHOLD, 1);
	WRITE(rd, R_ER, 1);
	/* The clock has its idle level before anybody is selected. */
	if (!rd->no_cs)
		WRITE(rd, R_CR, cs_idle(rd) ^ 1UL << (CR_CS_SHIFT + rd->cur_cs));
	zq_run(rd, next_part);
}

#define MODES	(SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_HOLD | SPI_GIO_NO_CS)

const kind_t zq_spi = {
	"xlnx,zynq-spi-r1p6", 0, 0, MODES,
	4, REG_SIZE, 4, 256, 50000000UL, R_ID, 0x00FF0000UL, 0x00090000UL, saved, 1,
	intr_list, NELEM(intr_list), NULL, start, reset
};
/* A faster clock needs the feedback clock pin, which boards may not have. */
const kind_t zq_qspi = {
	"xlnx,zynq-qspi-1.0", K_FLASH_OPS | K_WINDOW | K_NO_WINDOW, LINEAR_SIZE, MODES,
	1, REG_SIZE, 2, 256, 40000000UL, R_ID, 0x00FF0000UL, 0x00090000UL, saved, 2,
	intr_list, NELEM(intr_list), check, start, reset
};
