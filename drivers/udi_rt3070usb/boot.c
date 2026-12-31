/* SPDX-License-Identifier: BSD-3-Clause AND ISC */
/*
 * Copyright (c) 2026 the UDI-X port authors. BSD-3-Clause, see LICENSE.
 *
 * Parts follow OpenBSD sys/dev/usb/if_run.c 1.141, see PROVENANCE.md. They
 * have this notice:
 *
 * Copyright (c) 2008-2010 Damien Bergamini <damien.bergamini@free.fr>
 * Copyright (c) 2013-2014 Kevin Lo
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */
/* RT3070 rev 0201. MAC and DMA stay stopped through filter setup. */
#include "boot.h"

enum {
	STOPPED, BASE, CHIP, MAC, DMA, MODE, FUSE, EEPROM, SELECT_WORD, WAIT_WORD,
	READ_WORD, WAKE, RECHECK, QUIESCE, LOAD, CID, STATUS, START, SETTLE,
	MAILBOX, READY, PAUSE, DISABLED, CONFIRM, AGENT, CLEAR, SOURCE,
	OWNER, COMMAND, SIGNAL, FINAL_DELAY,
	PBF, RESET_MAC, USB_RESET, RELEASE, IDLE, BUSY_WAIT,
	REARM, EMPTY, STABILIZE, BBP_IDLE, BBP_RETRY, BBP_ISSUED,
	BBP_REPLY, BBP_AGAIN, BBP_REPROBE, ADDR_LOW, ADDR_HIGH,
	CHECK_LOW, CHECK_HIGH, CHECK_MAC, CHECK_DMA,
	PORT_IDLE, PORT_ISSUE, PORT_REPLY, PORT_RETRY, PORT_RECHECK, CAL_WAIT,
	TONE_WAIT, VERIFY_LOOP, VERIFY_DMA, TUNE_MAC, TUNE_DMA, TUNE_WAIT, SET_REG, CHECK_REG, PINS_SET, PINS_CHECK, COUNTERS, CYCLES, OPTION, OPTION_SET, CLEAR_TABLES, STOP_CHECK, STOP_AGAIN,
	HALT, HALT_USB, HALT_DMA, HALT_WAIT, HALT_BUSY
};

static unsigned get(const unsigned char *p)
{
	return p[0] | p[1] << 8 | (unsigned)p[2] << 16 | (unsigned)p[3] << 24;
}

/* Reflected CRC-CCITT, initial 0xffff, little-endian trailer. */
static int valid(const unsigned char *p)
{
	unsigned crc = 65535, i, j;
	for (i = 0; i < 4094; i++) {
		crc ^= p[i];
		for (j = 0; j < 8; j++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0x8408u : 0);
	}
	return crc == (unsigned)(p[4094] + p[4095] * 256);
}

static int op(struct rt_boot *b, unsigned phase, unsigned in, unsigned req,
              unsigned value, unsigned index, unsigned length)
{
	b->phase = phase;
	b->input = in;
	b->request = req;
	b->value = value;
	b->index = index;
	b->length = length;
	b->delay_ms = 0;
	return RT_CONTROL;
}

/* A value read back that is not what was written. Linux and OpenBSD do not
 * look at these. The station builds log it and go on; there only time limits
 * and, receiving only, the checks that keep it silent end the start. */
static int differs(struct rt_boot *b, unsigned v, unsigned want)
{
	if (v == want)
		return 0;
	b->want = want;
	b->differs = 1;
#ifdef RT_STATION
	return 0;
#else
	return 1;
#endif
}

static int read_reg(struct rt_boot *b, unsigned phase, unsigned index)
{
	return op(b, phase, 1, 7, 0, index, 4);
}

static int write_reg(struct rt_boot *b, unsigned phase, unsigned index, unsigned v)
{
	unsigned i;
	for (i = 0; i < 4; i++, v >>= 8)
		b->data[i] = v & 255;
	return op(b, phase, 0, 6, 0, index, 4);
}

static int delay(struct rt_boot *b, unsigned phase, unsigned ms)
{
	b->phase = phase;
	b->length = 0;
	b->delay_ms = ms;
	return RT_WAIT;
}

int rt_begin(struct rt_boot *b, const unsigned char *image, unsigned len)
{
	b->phase = STOPPED;
	if (!image || len != 8192 || !valid(image) || !valid(image + 4096))
		return RT_FAILED;
	b->image = image;
	b->autorun = b->fuse = b->offset = b->retries = 0;
	return read_reg(b, BASE, 0x400);
}

#ifdef RT_STATION
/* A restart of the computer does not cut the adapter's power: the MAC may
 * still be running. Stop it, then let what is in the air end. */
static int halt(struct rt_boot *b)
{
	return write_reg(b, HALT, 0x1004, 0);
}
#ifndef RT_LISTEN
/* After a transfer failed: stop and reset the MAC. The firmware stays. */
int rt_restart(struct rt_boot *b)
{
	b->running = b->selected = b->prepared = b->count = b->stats = 0;
	return halt(b);
}
#endif
#endif

static int calibrated(struct rt_boot *b)
{
	unsigned i, any = 0;
	for (i = 4; i < 10; ++i)
		any |= b->eeprom[i];
	/* NIC_CONF0 RF 5, one transmit chain, one receiver. */
	if (!any || (b->eeprom[4] & 1) || (b->eeprom[53] & 15) != 5 ||
	    b->eeprom[52] != 0x11)
		return RT_FAILED;
	return write_reg(b, WAKE, 0x1208, 0);
}

static int load(struct rt_boot *b)
{
	unsigned i;
	if (b->autorun || b->offset == 4096)
		return write_reg(b, CID, 0x7014, 0xffffffffu);
	for (i = 0; i < 64; ++i)
		b->data[i] = b->image[b->offset+i];
	return op(b, LOAD, 0, 6, 0, 0x3000 + b->offset, 64);
}

/* Fixed baseband fields for RF3020, MAC revision 0201. The last
 * EEPROM override wins for a known register. Never interpret a device
 * byte as an arbitrary register destination. */
static const unsigned char baseband[][2] = {
	{65,44}, {66,56}, {69,18}, {70,10}, {73,16},
	{79,19}, {80,5}, {81,51}, {82,98}, {83,106}, {84,153},
	{86,0}, {91,4}, {92,0}, {103,192}, {105,5}, {106,53}
#ifdef RT_STATION
	, {62,55}, {63,55}, {64,55}, {75,80}
#endif
};
#define NBBP (sizeof baseband / sizeof baseband[0])

static unsigned bbp_value(struct rt_boot *b)
{
	unsigned i, value = baseband[b->bbp][1];
	for (i = 240; i < 272; i += 2)
		if (b->eeprom[i+1] == baseband[b->bbp][0])
			value = b->eeprom[i];
#ifdef RT_STATION
	{
		/* Receive gain by the board's amplifiers (if_run.c). */
		unsigned lna = b->eeprom[68], ext = b->eeprom[54] & 4;
		if (lna > 55 || b->eeprom[54] == 255) lna = 0;
		switch (baseband[b->bbp][0]) {
		case 62: case 63: case 64: return 55 - lna;
		case 66: return 28 + 2*lna;
		case 75: return ext ? 0x46 : 0x50;
		case 82: return ext ? 0x62 : 0x84;
		}
	}
#endif
	return value;
}

static int bbp_issue(struct rt_boot *b, unsigned sample)
{
	unsigned reg = b->bbp == NBBP ? 0 : baseband[b->bbp][0];
	unsigned cmd = sample ? 0xb0000u : 0xa0000u | bbp_value(b);
	b->sample = sample;
	b->retries = 20;
	return write_reg(b, BBP_ISSUED, 0x101c, cmd | reg << 8);
}

static unsigned station_high(struct rt_boot *b)
{
	return 0xff0000u | b->eeprom[8] | b->eeprom[9] << 8;
}

#ifdef RT_STATION
/* TRSW, RFTR and both LNA pins. Bits 0-3, the amplifiers, stay clear. */
#define LISTEN_PINS 0x50300
#endif
#ifdef RT_WATCH
static int commit_regs(struct rt_boot *);
#endif
#include "filter.h"
#ifdef RT_STATION
#include "station.h"
#endif

static int next_step(struct rt_boot *b, int ok, unsigned actual)
{
	unsigned i, phase = b->phase, v = 0;
	b->phase = STOPPED;
	b->at = phase;
	b->part = b->step;
	b->seen = b->want = b->differs = 0;
	/* The adapter answers the AUTORUN request with one byte. */
	if (!ok || (actual != b->length && !(phase == MODE && actual == 1)))
		return RT_FAILED;
	if (b->input && actual >= 4)
		v = get(b->data);
	else if (b->input && actual)
		v = b->data[0];
	b->seen = v;
	switch (phase) {
	case BASE: /* only for the log */
		return read_reg(b, CHIP, 0x1000);
	case CHIP:
		if (v != 0x30700201u)
			break;
		return read_reg(b, MAC, 0x1004);
	case MAC:
		/* Bits 0 and 1 hold it in reset, as it is after power on. */
		if (v & 12) {
#ifdef RT_STATION
			if (!b->offset) {
				b->offset = 1;
				return halt(b);
			}
#endif
			break;
		}
		return read_reg(b, DMA, 0x208);
#ifdef RT_STATION
	case HALT:
		return write_reg(b, HALT_USB, 0x2a0, 0);
	case HALT_USB:
		return write_reg(b, HALT_DMA, 0x208, 64);
	case HALT_DMA:
		b->retries = 50;
		/* FALLTHROUGH */
	case HALT_WAIT:
		return read_reg(b, HALT_BUSY, 0x1200);
	case HALT_BUSY:
		if ((v & 3) && --b->retries)
			return delay(b, HALT_WAIT, 1);
		/* The reset that follows ends a MAC that stays busy. */
		return b->image ? read_reg(b, MAC, 0x1004) : read_reg(b, PBF, 0x400);
#endif
	case DMA:
		if (v & 15)
			break;
		return op(b, MODE, 1, 1, 17, 0, 4);
	case MODE:
		if (v == 0xffffffffu)
			break;
		b->autorun = (v & 3) == 2;
		b->offset = 0;
		return read_reg(b, FUSE, 0x580);
	case FUSE:
		if (v & 0x40000000u)
			break;
		b->fuse = b->autorun || (v & 0x80000000u);
		if (!b->fuse)
			return op(b, EEPROM, 1, 9, 0, 0, 512);
		/* Logical read mode 0 only. Address in 16-bit words. */
		b->retries = 64;
		return write_reg(b, SELECT_WORD, 0x580,
		                 (v & ~0x03fe00c0u) | 0x40000000u | (b->offset << 16));
	case EEPROM:
		for (i = 0; i < 512; i++)
			b->eeprom[i] = b->data[i];
		return calibrated(b);
	case SELECT_WORD:
		return read_reg(b, WAIT_WORD, 0x580);
	case WAIT_WORD:
		if (!(v & 0x40000000u))
			return read_reg(b, READ_WORD, 0x59c);
		if (--b->retries)
			return read_reg(b, WAIT_WORD, 0x580);
		break;
	case READ_WORD:
		for (i = 0; i < 4; i++)
			b->eeprom[b->offset++] = b->data[i];
		if (b->offset == 512)
			return calibrated(b);
		if (b->offset % 16)
			return read_reg(b, READ_WORD, 0x59c - b->offset % 16);
		return read_reg(b, FUSE, 0x580);
	case WAKE:
		return read_reg(b, RECHECK, 0x208);
	case RECHECK:
	case DISABLED:
		if (v & 15)
			break;
		return write_reg(b, phase == RECHECK ? QUIESCE : CONFIRM, 0x208, v | 64);
	case QUIESCE:
		b->offset = 0;
		return load(b);
	case LOAD:
		b->offset += 64;
		return load(b);
	case CID:
		return write_reg(b, STATUS, 0x701c, 0xffffffffu);
	case STATUS:
		return op(b, START, 0, 1, 8, 0, 0);
	case START:
		return delay(b, SETTLE, 10);
	case SETTLE:
		return write_reg(b, MAILBOX, 0x7010, 0);
	case MAILBOX:
		b->retries = 100;
		/* FALLTHROUGH */
	case PAUSE:
		return read_reg(b, READY, 0x400);
	case READY:
		if (v == 0xffffffffu)
			break;
		if (v & 128)
			return read_reg(b, DISABLED, 0x208);
		if (--b->retries)
			return delay(b, PAUSE, 1);
		break;
	case CONFIRM:
		return read_reg(b, PBF, 0x400);
	case PBF:
		if (!(v & 128) || v == 0xffffffffu)
			break;
		return write_reg(b, RESET_MAC, 0x400, v & ~0x2000u);
	case RESET_MAC:
		return write_reg(b, USB_RESET, 0x1004, 3);
	case USB_RESET:
		return op(b, RELEASE, 0, 1, 1, 0, 0);
	case RELEASE:
		b->retries = 50;
		return write_reg(b, BUSY_WAIT, 0x1004, 0);
	case BUSY_WAIT:
		return read_reg(b, IDLE, 0x1200);
	case IDLE:
		if (!(v & 3))
			return write_reg(b, AGENT, 0x7028, 0);
		if (v != 0xffffffffu && --b->retries)
			return delay(b, BUSY_WAIT, 1);
		break;
	case AGENT:
		return write_reg(b, CLEAR, 0x7010, 0);
	case CLEAR:
		return write_reg(b, SOURCE, 0x7024, 0);
	case SOURCE:
		return read_reg(b, OWNER, 0x7010);
	case OWNER:
		if (v & 0xff000000u)
			break;
		return write_reg(b, COMMAND, 0x7010, 0x01000000u);
	case COMMAND:
		return write_reg(b, SIGNAL, 0x404, 0x72);
	case SIGNAL:
		return delay(b, FINAL_DELAY, 1);
	case FINAL_DELAY:
		return write_reg(b, REARM, 0x7028, 0);
	case REARM:
		return write_reg(b, EMPTY, 0x7010, 0);
	case EMPTY:
		b->bbp = NBBP;
		b->attempts = 20;
		b->retries = 20;
		return delay(b, STABILIZE, 1);
	case STABILIZE: case BBP_RETRY:
		return read_reg(b, BBP_IDLE, 0x101c);
	case BBP_IDLE:
		if (!(v & 0x20000))
			return bbp_issue(b, 1);
		if (v != 0xffffffffu && --b->retries)
			return delay(b, BBP_RETRY, 1);
		break;
	case BBP_ISSUED: case BBP_AGAIN:
		return read_reg(b, BBP_REPLY, 0x101c);
	case BBP_REPROBE:
		return bbp_issue(b, 1);
	case BBP_REPLY:
		if (v & 0x20000) {
			if (v != 0xffffffffu && --b->retries)
				return delay(b, BBP_AGAIN, 1);
			break;
		}
		if (((v >> 8) & 255) != (b->bbp == NBBP ? 0 : baseband[b->bbp][0]))
			break;
		if (b->bbp == NBBP) {
			if (!(v & 255) || (v & 255) == 255) {
				if (--b->attempts)
					return delay(b, BBP_REPROBE, 1);
				break;
			}
			b->bbp = 0;
		} else if (!b->sample)
			return bbp_issue(b, 1);
		else if (differs(b, v & 255, bbp_value(b)))
			break;
		else if (++b->bbp == NBBP)
			return write_reg(b, ADDR_LOW, 0x1008, get(b->eeprom + 4));
		return bbp_issue(b, 0);
	case ADDR_LOW:
		return write_reg(b, ADDR_HIGH, 0x100c, station_high(b));
	case ADDR_HIGH:
		return read_reg(b, CHECK_LOW, 0x1008);
	case CHECK_LOW:
		/* Log only whether the address matches, never the address. */
		b->seen = v == get(b->eeprom + 4);
		if (differs(b, b->seen, 1))
			break;
		return read_reg(b, CHECK_HIGH, 0x100c);
	case CHECK_HIGH:
		/* Bits 16-23 are a mask that may not read back. */
		b->seen = (v & 0xffff0000u) | ((v & 65535) == (station_high(b) & 65535));
		if (differs(b, b->seen & 1, 1))
			break;
		return read_reg(b, CHECK_MAC, 0x1004);
	case CHECK_MAC:
		if (v & 15)
			break;
		return read_reg(b, CHECK_DMA, 0x208);
	case CHECK_DMA:
		if (!(v & 15))
#ifdef RT_STATION
			/* The power amplifier's pins go off before the first
			 * calibration tone. A receiver never turns them on. */
			return write_reg(b, PINS_SET, 0x1328, LISTEN_PINS);
		break;
	case PINS_SET:
		return read_reg(b, PINS_CHECK, 0x1328);
	case PINS_CHECK:
		if (!(v & 15))
#endif
			return indirect(b, CAL_READ, 0, 30, -1);
		break;
	case PORT_IDLE:
	case PORT_REPLY:
		if (v & 0x20000u) {
			if (v != 0xffffffffu && --b->retries)
				return delay(b, phase == PORT_IDLE ? PORT_RECHECK : PORT_RETRY, 1);
			break;
		}
		if (phase == PORT_IDLE)
			return write_reg(b, PORT_ISSUE, b->indirect, b->command);
		if ((v ^ b->command) & 0xff00u)
			break;
		return filter_step(b, v & 255);
	case PORT_RECHECK:
		return read_reg(b, PORT_IDLE, b->indirect);
	case PORT_ISSUE:
	case PORT_RETRY:
		return read_reg(b, PORT_REPLY, b->indirect);
	case CAL_WAIT:
		return indirect(b, CAL_LOW, 0, 30, b->original);
	case TONE_WAIT:
		return indirect(b, MEASURE, 1, 55, -1);
#ifdef RT_STATION
	case CYCLES:
#ifdef RT_LISTEN
		return listen_regs(b, v);
#else
		return prepare(b, v);
	case OPTION:
		return write_reg(b, OPTION_SET, 0x114, v | 1);
	case OPTION_SET:
		b->offset = 0;
		return clear_tables(b);
	case CLEAR_TABLES:
		b->offset += b->length;
		return clear_tables(b);
#endif
	case COUNTERS:
		b->stat[b->stats++] = v;
		if (b->stats < RT_COUNTERS)
			return read_reg(b, COUNTERS, counters[b->stats]);
#ifdef RT_WATCH
		return indirect(b, LOOK_GAIN, 1, 66, -1);
#else
		return commit_regs(b);
#endif
#endif
	#ifdef RT_STATION
	case SET_REG:
		return read_reg(b, CHECK_REG, b->reg[b->batch]);
	case CHECK_REG:
#ifdef RT_LISTEN
		/* These bits transmit: amplifiers, automatic replies, the
		 * transmitter and its DMA. */
		i = b->reg[b->batch];
		if (v & (i == 0x1328 ? 15u : i == 0x1404 ? 1u : i == 0x1004 ? 4u :
		         i == 0x208 ? 1u : 0u))
			break;
#endif
		if (b->reg[b->batch] == 0x208) v &= ~10u;
		if (b->reg[b->batch] == 0x2a0) v &= 0xffffffu;
		/* On the AC100 0208 always reads 0, also while it receives. */
		if (b->reg[b->batch] == 0x208 && !v)
			v = b->val[b->batch];
		if (differs(b, v, b->val[b->batch])) break;
		if (++b->batch < b->count)
			return write_reg(b, SET_REG, b->reg[b->batch], b->val[b->batch]);
#ifndef RT_LISTEN
		if (b->running == 3)
			return read_reg(b, OPTION, 0x114);
#endif
		if (b->running == 2) {
			b->retries = 30;
			return read_reg(b, STOP_CHECK, 0x208);
		}
		return RT_READY;
	case STOP_AGAIN:
		return read_reg(b, STOP_CHECK, 0x208);
	case STOP_CHECK:
		if (v & 15) {
			if (--b->retries) return delay(b, STOP_AGAIN, 1);
			break;
		}
		b->running = 0;
		return b->selected ? rt_tune(b, b->selected) : RT_READY;
#endif
	case TUNE_MAC:
		if (!(v & 15))
			return read_reg(b, TUNE_DMA, 0x208);
		break;
	case TUNE_DMA:
		if (!(v & 15))
			return indirect(b, TUNE_READ, 0, tuner[0][0], -1);
		break;
	case TUNE_WAIT:
		return indirect(b, TUNE_LOW, 0, 30, b->original);
	case VERIFY_LOOP:
		if (!(v & 15))
			return read_reg(b, VERIFY_DMA, 0x208);
		break;
	case VERIFY_DMA:
		if (!(v & 15)) {
#ifdef RT_STATION
			if (b->selected)
				return start_data(b);
#endif
			return RT_READY;
		}
		break;
	}
	return RT_FAILED;
}

int rt_complete(struct rt_boot *b, int ok, unsigned actual)
{
#ifdef RT_STATION
	unsigned log = b->phase == COUNTERS;
	int result;
#ifdef RT_WATCH
	log = !b->looking && (log || (b->phase >= PORT_IDLE && b->phase <= PORT_RECHECK && b->step >= LOOK_GAIN));
#endif
	result = next_step(b, ok, actual);
	/* What is read for the log must not keep the radio from stopping. */
	return result == RT_FAILED && log ? commit_regs(b) : result;
#else
	return next_step(b, ok, actual);
#endif
}
