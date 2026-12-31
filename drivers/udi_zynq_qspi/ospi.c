/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_qspi/ospi.c -- the Octal-SPI flash controller of the
 * Versal, which is Cadence's with two of AMD's DMA engines.
 *
 * It has no FIFO that a driver could fill with any bytes. It makes whole
 * commands, in three ways:
 *
 *   by registers (Cadence says STIG): an opcode, up to 4 address bytes and up
 *     to 8 bytes of data. For reading there is also a memory of 512 bytes
 *   indirect write: an opcode, 3 or 4 address bytes and data that the
 *     processor writes to the memory window
 *   indirect read: the same, plus dummy clocks. The source DMA engine takes
 *     the data from the window and passes it to the destination engine, or the
 *     processor takes it
 *
 * So bytes under a hold are collected, and the end of the hold chooses a way
 * that gives the same bytes on the bus.
 */
#include "zynq_spi.h"

#define R_CONFIG	0x00
#define  CONFIG_IDLE	0x80000000UL
#define  CONFIG_DIV	19		/* the clock / (2 * this + 2) */
#define  CONFIG_DMA	0x00008000UL
#define  CONFIG_CS	10		/* active low */
#define  CONFIG_CS_NONE	0x00003C00UL
#define  CONFIG_CPHA	0x04
#define  CONFIG_CPOL	0x02
#define  CONFIG_ENABLE	0x01
#define R_READ		0x04		/* opcode */
#define  READ_DUMMY	24		/* clocks */
#define R_WRITE		0x08		/* opcode */
#define  WRITE_NO_WREN	0x100		/* the client sends write enable */
#define R_DELAY		0x0C		/* 4 times 8 bits, in reference clocks */
#define R_CAPTURE	0x10
#define  CAPTURE_PLAIN	0x01		/* no delay, no loopback clock */
#define R_SIZE		0x14
#define  SIZE_ADDRESS	0x0F		/* address bytes - 1 */
#define  SIZE_PAGE	4		/* bytes */
#define  SIZE_BLOCK	0x001F0000UL
#define R_TRIGGER	0x1C
#define R_DMA_PERIPH	0x20
#define  DMA_BURSTS	0x602		/* of 4 and 64 bytes */
#define R_REMAP		0x24
#define R_FILL		0x2C		/* 15:0: what waits to be read, in words */
#define R_IRQ		0x40		/* write 1 to clear */
#define  IRQ_UNDERFLOW	0x0002
#define  IRQ_INDIRECT	0x0004
#define  IRQ_REJECTED	0x0008
#define  IRQ_ILLEGAL	0x0020
#define  IRQ_WATERMARK	0x0040
#define  IRQ_FULL	0x1000
#define  IRQ_COMMAND	0x4000
#define  IRQ_ALL	0x000F7FFFUL
#define R_IRQ_MASK	0x44		/* 1: the interrupt is on */
#define R_IN		0x60		/* indirect read */
#define  DO_START	0x01
#define  DO_CANCEL	0x02
#define  DO_DONE	0x20		/* write 1 to clear */
#define R_IN_WATERMARK	0x64		/* bytes */
#define  IN_WATERMARK	256
#define R_IN_FROM	0x68
#define R_IN_BYTES	0x6C
#define R_OUT		0x70		/* indirect write */
#define R_OUT_WATERMARK	0x74
#define R_OUT_TO	0x78
#define R_OUT_BYTES	0x7C
#define R_RANGE		0x80		/* of the trigger address, log2 */
#define  RANGE		6
#define R_BANK		0x8C
#define  BANK_REQUEST	0x01
#define  BANK_SIZE	16		/* 2 to the power of (this + 4) bytes */
#define R_COMMAND	0x90
#define  COMMAND_GO	0x01
#define  COMMAND_BUSY	0x02
#define  COMMAND_BANK	0x04
#define  COMMAND_OUT	0x00008000UL
#define  COMMAND_N_OUT	12
#define  COMMAND_ADDR	0x00080000UL
#define  COMMAND_N_ADDR	16
#define  COMMAND_IN	0x00800000UL
#define  COMMAND_N_IN	20
#define  COMMAND_CODE	24
#define R_COMMAND_ADDR	0x94
#define R_DATA_IN	0xA0		/* 2 registers */
#define R_DATA_OUT	0xA8		/* 2 registers */
#define R_ID		0xFC
#define R_DMA_SRC	0x1000
#define R_DMA_DST	0x1800
#define  DMA_CTRL_RESET	0xF43FFA00UL
#define REG_SIZE	0x1830

/* The multiplexer that gives the window to the DMA engine or to processors. It
 * is not in the controller but in the PMC's IOU_SLCR, OSPI_QSPI_IOU_AXI_MUX_SEL. */
#define MUX_LINEAR	0x02

#define PAGE		256

enum { WAY_COLLECT, WAY_NOTHING, WAY_COMMAND, WAY_BANK, WAY_WRITE, WAY_READ };

static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	IN(R0, R_IRQ),
	/* a controller that is gone reads as ones */
	MOV(R1, R0), SHR(R1, 20), SKIPZ(R1), BR(9),
	IN(R1, R_IRQ_MASK), AND(R0, R1),
	IMM(R4, 0xFFFF),
	IN(R2, R_DMA_DST + DMA_INT_MASK), XOR(R2, R4),
	IN(R3, R_DMA_DST + DMA_INT), AND(R2, R3), ANDI(R2, DMA_INT_ALL),
	OR(R0, R2), SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, R_IRQ_MASK),
	IMM(R1, DMA_INT_ALL), OUT(R1, R_DMA_DST + DMA_INT_DIS),
	ENDI(1),
	INTR_END
};

static const udi_ubit16_t saved[] = {
	/* the first is written last */
	R_CONFIG, R_READ, R_WRITE, R_DELAY, R_CAPTURE, R_SIZE, R_TRIGGER,
	R_DMA_PERIPH, R_REMAP, R_IN_WATERMARK, R_OUT_WATERMARK, R_RANGE
};

static udi_ubit32_t
size_register(rdata_t *rd, udi_ubit32_t address_bytes)
{
	return (address_bytes - 1) | (udi_ubit32_t)PAGE << SIZE_PAGE |
	       (rd->saved[5] & SIZE_BLOCK);
}

/* ---- reset ------------------------------------------------------------------- */

static void
reset(rdata_t *rd)
{
	udi_ubit32_t i;

	rd->command_len = 0;
	zq_script(rd);
	WRITE(rd, R_IRQ_MASK, 0);
	WRITE(rd, R_DMA_DST + DMA_INT_DIS, DMA_INT_ALL);
	WRITE(rd, R_IN, DO_CANCEL);
	WRITE(rd, R_OUT, DO_CANCEL);
	WRITE(rd, R_IN, DO_DONE);
	WRITE(rd, R_OUT, DO_DONE);
	WRITE(rd, R_CONFIG, CONFIG_CS_NONE);
	WRITE(rd, R_IRQ, IRQ_ALL);
	WRITE(rd, R_DMA_DST + DMA_INT, DMA_INT_ALL);
	if (rd->final)
		for (i = NELEM(saved); i-- > 0; )
			WRITE(rd, saved[i], rd->saved[i]);
	zq_run(rd, rd->after_reset);
}

/* ---- what to do ------------------------------------------------------------------ */

/* Whether the controller can write the collected bytes with so many address
 * bytes. It must not see the end of a page: it would begin another command
 * there, and the chip expects the same one to go on at the page's start. */
static udi_boolean_t
fits(rdata_t *rd, udi_ubit32_t total, udi_ubit32_t n_address)
{
	udi_ubit32_t n = total - 1 - n_address;

	rd->n_address = n_address;
	return n > 0 && rd->command[n_address] + n <= PAGE;
}

static udi_status_t
check(rdata_t *rd)
{
	udi_ubit32_t total = rd->was_held ? rd->command_len : 0, first;

	if (rd->op == SPI_GIO_OP_READ_FLASH) {
		rd->way = WAY_READ;
		return SPI_FLASH_DUMMIES(rd->flash_how) * 8 > 31 ? UDI_STAT_NOT_SUPPORTED
								 : UDI_OK;
	}
	if (rd->send && rd->len != 0) {
		if (rd->len > COMMAND_MAX - total)
			return UDI_STAT_NOT_SUPPORTED;
		/* These do not count before start(). */
		udi_buf_read(rd->cur->data_buf, 0, rd->len, rd->command + total);
		total += rd->len;
	} else if (rd->len != 0) {
		if (rd->keep || total == 0 || total > 5 || rd->len > DATA_WORDS)
			return UDI_STAT_NOT_SUPPORTED;
		rd->way = rd->len <= 8 ? WAY_COMMAND : WAY_BANK;
		return UDI_OK;
	}
	if (rd->keep)
		rd->way = WAY_COLLECT;
	else if (total == 0)
		rd->way = WAY_NOTHING;
	else if (total <= 1 + 4 + 8)
		rd->way = WAY_COMMAND;
	else {
		rd->way = WAY_WRITE;
		/* The bytes on the bus are the same either way. Prefer what the
		 * usual program commands mean. */
		switch (rd->command[0]) {
		case 0x12: case 0x34: case 0x3E: case 0x84: case 0x8E:
			first = 4;
			break;
		default:
			first = 3;
			break;
		}
		if (!fits(rd, total, first) && !fits(rd, total, 7 - first))
			return UDI_STAT_NOT_SUPPORTED;
	}
	return UDI_OK;
}

/* ---- commands by registers ---------------------------------------------------------- */

static void
from_registers(rdata_t *rd)
{
	udi_ubit32_t i;

	if (rd->way == WAY_BANK)
		for (i = 0; i < rd->len; i++)
			rd->bytes[i] = (udi_ubit8_t)rd->mem[M_DATA + i];
	else
		for (i = 0; i < rd->len; i++)
			rd->bytes[i] = (udi_ubit8_t)(GOT(rd, i / 4) >> 8 * (i % 4));
	zq_store(rd, rd->bytes, rd->len, zq_finish);
}

static udi_ubit32_t
bank_size(rdata_t *rd)
{
	udi_ubit32_t code = 0;

	while (16UL << code < rd->len)
		code++;
	return code << BANK_SIZE;
}

static void
command_looked(rdata_t *rd)
{
	udi_ubit32_t v = GOT(rd, 0);

	if (v == ALL_ONES) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	if (v & (COMMAND_BUSY | COMMAND_GO)) {
		zq_look_again(rd);
		return;
	}
	if (rd->send || rd->len == 0) {
		zq_finish(rd);
		return;
	}
	zq_script(rd);
	if (rd->way == WAY_BANK) {
		rd->mem[M_OFFSET] = bank_size(rd) | BANK_REQUEST;
		zq_do(rd, DO_BANK | R_BANK, rd->len);
	} else {
		READ(rd, R_DATA_IN);
		READ(rd, R_DATA_IN + 4);
	}
	zq_run(rd, from_registers);
}

static void
command_look(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_COMMAND);
	zq_run(rd, command_looked);
}

static void
command_started(rdata_t *rd)
{
	zq_wait(rd, 16 + rd->len, command_look);
}

static udi_ubit32_t
get32(udi_ubit8_t *b)
{
	return b[0] | (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[2] << 16 |
	       (udi_ubit32_t)b[3] << 24;
}

static void
command(rdata_t *rd)
{
	udi_ubit32_t n = rd->command_len, address = 0, n_address, i, go;
	udi_ubit8_t data[8];

	n_address = n - 1 < 4 ? n - 1 : 4;
	go = (udi_ubit32_t)rd->command[0] << COMMAND_CODE | COMMAND_GO;
	for (i = 1; i <= n_address; i++)
		address = address << 8 | rd->command[i];
	if (n_address != 0)
		go |= COMMAND_ADDR | (n_address - 1) << COMMAND_N_ADDR;
	udi_memset(data, 0, sizeof data);
	if (n > 5) {
		udi_memcpy(data, rd->command + 5, n - 5);
		go |= COMMAND_OUT | (n - 6) << COMMAND_N_OUT;
	}
	WRITE(rd, R_COMMAND_ADDR, address);
	WRITE(rd, R_DATA_OUT, get32(data));
	WRITE(rd, R_DATA_OUT + 4, get32(data + 4));
	if (!rd->send && rd->len != 0) {
		go |= COMMAND_IN;
		if (rd->way == WAY_BANK) {
			go |= COMMAND_BANK;
			WRITE(rd, R_BANK, bank_size(rd));
		} else
			go |= (rd->len - 1) << COMMAND_N_IN;
	}
	WRITE(rd, R_IRQ_MASK, IRQ_COMMAND | IRQ_ILLEGAL);
	WRITE(rd, R_COMMAND, go & ~(udi_ubit32_t)COMMAND_GO);
	WRITE(rd, R_COMMAND, go);
	zq_run(rd, command_started);
}

/* ---- indirect write ------------------------------------------------------------------- */

static void
written(rdata_t *rd)
{
	udi_ubit32_t v = GOT(rd, 0);

	if (v == ALL_ONES) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	if (!(v & DO_DONE)) {
		zq_look_again(rd);
		return;
	}
	zq_script(rd);
	WRITE(rd, R_OUT, DO_DONE);
	WRITE(rd, R_IRQ_MASK, 0);
	zq_run(rd, zq_finish);
}

static void
write_look(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_OUT);
	zq_run(rd, written);
}

static void
write_filled(rdata_t *rd)
{
	zq_wait(rd, rd->command_len, write_look);
}

/* All of it fits into the controller's memory, so it does not have to wait for
 * us in the middle of a page. */
static void
write_started(rdata_t *rd)
{
	udi_ubit8_t *b = rd->command + 1 + rd->n_address, last[4];
	udi_ubit32_t n = rd->command_len - 1 - rd->n_address, i;

	for (i = 0; i < n / 4; i++)
		rd->mem[M_DATA + i] = get32(b + 4 * i);
	if (n % 4 != 0) {
		udi_memset(last, 0xFF, sizeof last);
		udi_memcpy(last, b + 4 * i, n % 4);
		rd->mem[M_DATA + i++] = get32(last);
	}
	rd->mem[M_OFFSET] = 0;
	rd->mem[M_WORDS] = i;
	zq_window_out(rd, write_filled);
}

static void
write(rdata_t *rd)
{
	udi_ubit32_t to = 0, i;

	for (i = 1; i <= rd->n_address; i++)
		to = to << 8 | rd->command[i];
	WRITE(rd, R_CONFIG, rd->config);
	WRITE(rd, R_WRITE, rd->command[0] | WRITE_NO_WREN);
	WRITE(rd, R_SIZE, size_register(rd, rd->n_address));
	WRITE(rd, R_CONFIG, rd->config | CONFIG_ENABLE);
	WRITE(rd, R_OUT_WATERMARK, 0);
	WRITE(rd, R_OUT_TO, to);
	WRITE(rd, R_OUT_BYTES, rd->command_len - 1 - rd->n_address);
	WRITE(rd, R_IRQ_MASK, IRQ_INDIRECT | IRQ_REJECTED);
	WRITE(rd, R_OUT, DO_START);
	zq_run(rd, write_started);
}

/* ---- indirect read --------------------------------------------------------------------- */

static void read_part(rdata_t *rd);
static void give_window(rdata_t *rd, udi_boolean_t to_dma, step_t *then);

/* The next piece of whole words, from a word's address on. */
static void
prepare_read(rdata_t *rd)
{
	udi_ubit32_t at = rd->flash_at + rd->done, left = rd->len - rd->done;
	udi_ubit32_t how = rd->flash_how;

	rd->skip = at % 4;
	rd->part = left < DMA_SIZE ? left : DMA_SIZE;
	rd->words = (rd->skip + rd->part + 3) / 4;
	zq_script(rd);
	WRITE(rd, R_CONFIG, rd->config);
	WRITE(rd, R_READ, SPI_FLASH_COMMAND(how) |
			  (SPI_FLASH_DUMMIES(how) * 8) << READ_DUMMY);
	WRITE(rd, R_SIZE, size_register(rd, how & SPI_FLASH_ADDR4 ? 4 : 3));
	WRITE(rd, R_IN_FROM, at - rd->skip);
	WRITE(rd, R_IN_BYTES, rd->words * 4);
	WRITE(rd, R_IRQ, IRQ_ALL);
}

/* By the processor */

static void drain(rdata_t *rd);

static void
piece_ended(rdata_t *rd)
{
	/* Nobody else takes data out, so this is a window that is not ours. */
	if ((GOT(rd, 0) & 0xFFFF) != 0) {
		zq_fail(rd, UDI_STAT_HW_PROBLEM, "the window does not work");
		return;
	}
	read_part(rd);
}

static void
stored(rdata_t *rd)
{
	if (rd->words != 0) {
		drain(rd);
		return;
	}
	zq_script(rd);
	READ(rd, R_FILL);
	WRITE(rd, R_IN, DO_DONE);
	WRITE(rd, R_IRQ_MASK, 0);
	zq_run(rd, piece_ended);
}

static void
drained(rdata_t *rd)
{
	udi_ubit32_t n = rd->mem[M_WORDS], i, bytes, left = rd->len - rd->done;
	udi_ubit32_t skip = rd->skip;

	for (i = 0; i < 4 * n; i++)
		rd->bytes[i] = (udi_ubit8_t)(rd->mem[M_DATA + i / 4] >> 8 * (i % 4));
	rd->words -= n;
	rd->skip = 0;
	bytes = 4 * n - skip;
	zq_store(rd, rd->bytes + skip, bytes < left ? bytes : left, stored);
}

static void
drain_waits(rdata_t *rd)
{
	zq_wait(rd, IN_WATERMARK, drain);
}

static void
filled(rdata_t *rd)
{
	udi_ubit32_t v = GOT(rd, 0), n = v & 0xFFFF;

	if (v == ALL_ONES) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	if (n == 0) {
		if (rd->waited) {
			zq_look_again(rd);
			return;
		}
		rd->waited = TRUE;
		zq_script(rd);
		WRITE(rd, R_IRQ, IRQ_ALL);
		WRITE(rd, R_IRQ_MASK, IRQ_INDIRECT | IRQ_REJECTED | IRQ_WATERMARK |
				      IRQ_FULL);
		zq_run(rd, drain_waits);
		return;
	}
	rd->waited = FALSE;
	if (n > rd->words)
		n = rd->words;
	if (n > DATA_WORDS)
		n = DATA_WORDS;
	rd->mem[M_OFFSET] = 0;
	rd->mem[M_WORDS] = n;
	zq_window_fifo(rd, drained);
}

static void
drain(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_FILL);
	zq_run(rd, filled);
}

static void
read_by_processor(rdata_t *rd)
{
	prepare_read(rd);
	WRITE(rd, R_CONFIG, rd->config | CONFIG_ENABLE);
	WRITE(rd, R_IN_WATERMARK, IN_WATERMARK);
	WRITE(rd, R_IN, DO_START);
	rd->waited = FALSE;
	zq_run(rd, drain);
}

/* By DMA */

static void
without_dma(rdata_t *rd)
{
	give_window(rd, FALSE, read_part);
}

static void
give_up_dma(rdata_t *rd)
{
	udi_debug_printf("zynqspi: no DMA from now on, a transfer failed\n");
	rd->no_dma = TRUE;
	zq_script(rd);
	WRITE(rd, R_DMA_DST + DMA_INT_DIS, DMA_INT_ALL);
	WRITE(rd, R_IRQ_MASK, 0);
	WRITE(rd, R_IN, DO_CANCEL);
	WRITE(rd, R_IN, DO_DONE);
	WRITE(rd, R_CONFIG, rd->config);
	WRITE(rd, R_DMA_DST + DMA_INT, DMA_INT_ALL);
	WRITE(rd, R_DMA_SRC + DMA_INT, DMA_INT_ALL);
	zq_run(rd, without_dma);
}

static void
read_synced(rdata_t *rd)
{
	zq_store(rd, rd->dma_mem + rd->skip, rd->part, read_part);
}

static void
read_ended(rdata_t *rd)
{
	zq_sync(rd, read_synced);
}

static void
read_looked(rdata_t *rd)
{
	udi_ubit32_t v = GOT(rd, 0), to = GOT(rd, 1), from = GOT(rd, 2);

	if (v == ALL_ONES) {
		zq_fail(rd, UDI_STAT_NOT_RESPONDING, "the registers are gone");
		return;
	}
	if ((from | to) & DMA_INT_ERRORS) {
		give_up_dma(rd);
		return;
	}
	if (!(v & DO_DONE) || !(to & DMA_INT_DONE)) {
		if (rd->strikes + 1 >= STRIKES)
			give_up_dma(rd);
		else
			zq_look_again(rd);
		return;
	}
	zq_script(rd);
	WRITE(rd, R_IN, DO_DONE);
	WRITE(rd, R_IRQ_MASK, 0);
	WRITE(rd, R_DMA_DST + DMA_INT_DIS, DMA_INT_ALL);
	WRITE(rd, R_CONFIG, rd->config);
	zq_run(rd, read_ended);
}

static void
read_look(rdata_t *rd)
{
	zq_script(rd);
	READ(rd, R_IN);
	READ(rd, R_DMA_DST + DMA_INT);
	READ(rd, R_DMA_SRC + DMA_INT);
	zq_run(rd, read_looked);
}

static void
read_started(rdata_t *rd)
{
	zq_wait(rd, rd->part + 16, read_look);
}

static void
read_by_dma(rdata_t *rd)
{
	prepare_read(rd);
	WRITE(rd, R_CONFIG, rd->config | CONFIG_DMA | CONFIG_ENABLE);
	WRITE(rd, R_DMA_PERIPH, DMA_BURSTS);
	WRITE(rd, R_IN_WATERMARK, 0);
	WRITE(rd, R_DMA_SRC + DMA_INT, DMA_INT_ALL);
	WRITE(rd, R_DMA_SRC + DMA_ADDR, rd->trigger);
	WRITE(rd, R_DMA_SRC + DMA_ADDR_HIGH, 0);
	WRITE(rd, R_DMA_DST + DMA_INT, DMA_INT_ALL);
	WRITE(rd, R_DMA_DST + DMA_ADDR, rd->dma_address);
	WRITE(rd, R_DMA_DST + DMA_ADDR_HIGH, 0);
	WRITE(rd, R_DMA_DST + DMA_SIZE_REG, rd->words * 4);
	WRITE(rd, R_DMA_DST + DMA_CTRL, DMA_CTRL_RESET);
	WRITE(rd, R_IRQ_MASK, IRQ_REJECTED);
	WRITE(rd, R_DMA_DST + DMA_INT_EN, DMA_INT_DONE | DMA_INT_ERRORS);
	WRITE(rd, R_IN, DO_START);
	zq_run(rd, read_started);
}

static void
read_part(rdata_t *rd)
{
	if (rd->done == rd->len)
		zq_finish(rd);
	else if (rd->no_dma)
		read_by_processor(rd);
	else
		read_by_dma(rd);
}

/* ---- start -------------------------------------------------------------------------------- */

static void
begin(rdata_t *rd)
{
	udi_ubit32_t ticks = rd->clock / 20000000UL + 1;	/* 50 ns */

	if (ticks > 255)
		ticks = 255;
	if (rd->way == WAY_READ) {
		zq_script(rd);
		WRITE(rd, R_TRIGGER, rd->trigger);
		WRITE(rd, R_RANGE, RANGE);
		WRITE(rd, R_CAPTURE, CAPTURE_PLAIN);
		WRITE(rd, R_DELAY, ticks * 0x01010101UL);
		zq_run(rd, read_part);
		return;
	}
	zq_script(rd);
	WRITE(rd, R_CONFIG, rd->config);
	WRITE(rd, R_CAPTURE, CAPTURE_PLAIN);
	WRITE(rd, R_DELAY, ticks * 0x01010101UL);
	WRITE(rd, R_TRIGGER, rd->trigger);
	WRITE(rd, R_RANGE, RANGE);
	WRITE(rd, R_IRQ, IRQ_ALL);
	if (rd->way == WAY_WRITE)
		write(rd);
	else {
		WRITE(rd, R_CONFIG, rd->config | CONFIG_ENABLE);
		command(rd);
	}
}

/* For what goes through the window */
static void
give_window(rdata_t *rd, udi_boolean_t to_dma, step_t *then)
{
	if (!rd->has_mux) {
		then(rd);
		return;
	}
	zq_script(rd);
	WRITE(rd, 0, to_dma ? rd->saved_mux & ~(udi_ubit32_t)MUX_LINEAR
			    : rd->saved_mux | MUX_LINEAR);
	zq_run_mux(rd, then);
}

static void
start(rdata_t *rd)
{
	if (!rd->was_held)
		rd->command_len = 0;
	if (rd->send)
		rd->command_len += rd->len;
	if (rd->way == WAY_COLLECT || rd->way == WAY_NOTHING) {
		zq_finish(rd);
		return;
	}
	rd->config = (rd->div / 2 - 1) << CONFIG_DIV |
		     (CONFIG_CS_NONE ^ 1UL << (CONFIG_CS + rd->cur_cs)) |
		     (rd->mode & SPI_GIO_CPHA ? CONFIG_CPHA : 0) |
		     (rd->mode & SPI_GIO_CPOL ? CONFIG_CPOL : 0);
	if (rd->way == WAY_COMMAND || rd->way == WAY_BANK)
		begin(rd);
	else
		give_window(rd, rd->way == WAY_READ && !rd->no_dma, begin);
}

/* The ID register's value differs between chips, so only ones count. Faster
 * clocks need a delay that has to be found by experiment. */
const kind_t zq_ospi = {
	"xlnx,versal-ospi-1.0", K_FLASH_OPS | K_DMA | K_WINDOW | K_LINEAR_DIV | K_MUX, 4,
	SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_HOLD | SPI_LIM_F_HALF | SPI_LIM_F_COMMAND,
	4, REG_SIZE, 4, 32, 25000000UL, R_ID, 0, 0, saved, NELEM(saved),
	intr_list, NELEM(intr_list), check, start, reset
};
