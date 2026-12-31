/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The scripted RT3070: how its requests name registers, and what lies behind
 * some of them. From run_read_region_1, run_write_region_1, run_write_2,
 * run_bbp_*, run_rt3070_rf_*, run_efuse_read_2 and run_mcu_cmd of OpenBSD's
 * if_run.c, and from the driver's own notes on 1718.
 *
 * Spaces: REG the registers, BBP and RF the two chips behind 101c and 0500,
 * ROM the contents of the fuses. AIR is no part of the chip. The script sets
 * there what becomes of sent frames:
 *   0  0 acknowledged, 1 never acknowledged, 2 acknowledged one rate lower,
 *      3 acknowledged but not reported in 1718
 *   1  the filter calibration never answers
 */
#include <string.h>
#include "usb.h"

enum { BUSY = 1 << 17, FIFO = 16 };
static uint32_t reports[FIFO];
static unsigned n_reports;
static char fates[64];
static unsigned fates_in, fates_out;

static uint32_t get(int space, unsigned at)
{
	const uint8_t *p = pc_bytes(space) + at;

	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put(int space, unsigned at, uint32_t v)
{
	uint8_t *p = pc_bytes(space) + at;
	unsigned i;

	for (i = 0; i < 4; i++, v >>= 8)
		p[i] = (uint8_t)v;
}

int pc_usb_decode(const uint8_t setup[8], const uint8_t *data, struct pc_usb_register *r)
{
	unsigned value = setup[2] | setup[3] << 8, size = setup[6] | setup[7] << 8, i;

	(void)data;
	r->space = pc_space("REG");
	r->address = setup[4] | setup[5] << 8;
	r->enabled = ~0ull;
	if (setup[0] == 0x40 && setup[1] == 2 && !size) {
		r->size = 2;
		r->value[0] = (uint8_t)value;
		r->value[1] = (uint8_t)(value >> 8);
		r->enabled = 3;
		return 1;
	}
	if (value || !size)
		return 0;
	if (setup[0] == 0x40 && setup[1] == 6 && size <= 64) {
		for (r->enabled = 0, i = 0; i < size; i++)
			r->enabled |= 1ull << i;
		return 1;
	}
	if (setup[0] == 0xc0 && setup[1] == 7)
		return 1;
	if (setup[0] == 0xc0 && setup[1] == 9) {
		r->space = pc_space("ROM");
		return 1;
	}
	return 0;
}

/* A write to 101c or 0500 is an access to the BBP or RF chip. */
static void behind(int reg, unsigned address, uint32_t v)
{
	int bbp = address == 0x101c, space = pc_space(bbp ? "BBP" : "RF");
	unsigned at = v >> 8 & (bbp ? 255 : 63);
	uint8_t byte = (uint8_t)v;

	if (!(v & BUSY))
		return;
	if (bbp ? v & 0x10000 : !(v & 0x10000))
		pc_read(space, at, &byte, 1, 0);
	else
		pc_write(space, at, &byte, 1, 1, 0);
	put(reg, address, (v & ~(BUSY | 0xffu)) | byte);
}

/* run_rt3070_filter_calib() sends a tone and reads what the receive filter
 * leaves of it: BBP 24 is its frequency, RF 24 the filter's width. */
static void tone(void)
{
	int bbp = pc_space("BBP"), rf = pc_space("RF");
	unsigned width = pc_bytes(rf)[24] & 63;

	if (pc_bytes(pc_space("AIR"))[1])
		pc_bytes(bbp)[55] = 0;
	else
		pc_bytes(bbp)[55] = (uint8_t)(pc_bytes(bbp)[24] ? 66 - width : 60);
}

void pc_device_access(int space, uint32_t address, unsigned n, enum pc_when when)
{
	int reg = pc_space("REG"), rom;
	uint32_t v;
	unsigned at, i;

	if (space == pc_space("BBP") && address == 25 && when == PC_AFTER_WRITE)
		tone();
	if (space != reg)
		return;
	if (when == PC_BEFORE_READ && address == 0x1718) {
		put(reg, 0x1718, n_reports ? reports[0] : 0);
		if (n_reports)
			memmove(&reports[0], &reports[1], --n_reports * sizeof reports[0]);
	}
	if (when == PC_AFTER_READ && address >= 0x1700 && address < 0x1718)
		memset(pc_bytes(reg) + address, 0, address + n > 0x1718 ? 0x1718 - address : n);
	if (when != PC_AFTER_WRITE)
		return;
	v = get(reg, address & ~3u);
	switch (address & ~3u) {
	case 0x101c:
	case 0x500:
		if (address + n >= (address & ~3u) + 3)		/* the kick is in the third byte */
			behind(reg, address & ~3u, v);
		break;
	case 0x580:						/* the four words of a block, last first */
		if (!(v & 1u << 30))
			break;
		rom = pc_space("ROM");
		at = (v >> 16 & 0x3ff) & ~15u;
		for (i = 0; i < 4; i++)
			put(reg, 0x59c - 4 * i, get(rom, at + 4 * i));
		put(reg, 0x580, v & ~(1u << 30));
		break;
	case 0x404:
		if (get(reg, 0x7010) >> 24)
			pc_log("MCU %02x %04x", v & 255, get(reg, 0x7010) & 0xffff);
		put(reg, 0x7010, get(reg, 0x7010) & 0xffffff);
		break;
	}
}

unsigned pc_usb_rate(const uint8_t *data, unsigned size)
{
	static const uint8_t cck[] = { 2, 4, 11, 22 }, ofdm[] = { 12, 18, 24, 36, 48, 72, 96, 108 };

	return size < 12 ? 0 : data[11] >> 6 ? ofdm[data[10] & 7] : cck[data[10] & 3];
}

int pc_usb_fate(void) { return fates_out == fates_in ? 0 : fates[fates_out++ % 64]; }

/* A frame goes out: what 1718 and the counters say about it. */
void pc_usb_sent(unsigned endpoint, const uint8_t *data, unsigned size)
{
	int reg = pc_space("REG");
	unsigned fate = pc_bytes(pc_space("AIR"))[0], number, acked;
	uint32_t word;

	(void)endpoint;
	if (size < 20)
		return;
	fates[fates_in++ % 64] = !(data[8] & 1) ? 's' : fate == 1 ? 'f' : fate == 2 && data[6] & 127 ? 'r' : 'a';
	if (!(data[8] & 1))
		return;				/* nobody acknowledges it */
	number = data[11] >> 4;
	acked = fate != 1;
	if (acked)
		put(reg, 0x1710, get(reg, 0x1710) + 1 + (fate == 2 ? 0x10000 : 0));
	else
		put(reg, 0x170c, get(reg, 0x170c) + 1);
	if (!number || fate == 3 || n_reports == FIFO)
		return;
	word = data[6] & 127;			/* the rate that got through */
	if (fate == 2 && word)
		word--;
	reports[n_reports++] = 1u | number << 1 | acked << 5 | (uint32_t)data[9] << 8 | word << 16 |
			       (uint32_t)(data[7] >> 6) << 30;
}
