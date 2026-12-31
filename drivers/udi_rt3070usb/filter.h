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
/* Indirect CSR sequencer for the RT3070F / RF3020 receive filter.
 * BBP and RF share the busy bit position but not the R/W encoding. */
enum filter_step {
	CAL_READ, CAL_HIGH, CAL_LOW, INIT_RF, WIDTH_READ, WIDTH_SET, CHAIN_READ, CHAIN_SET,
	RX_READ, RX_SET, LOOP_READ, LOOP_SET, LOOP_CHECK, FILTER_SET, TONE_SET,
	TONE_START, MEASURE, RETUNE, SILENCE, LOOP_OFF, FINISH_FILTER, VERIFY_FILTER, CHECK_IDLE,
	TUNE_READ, TUNE_WRITE, TUNE_CHECK, TUNE_PRE, TUNE_HIGH, TUNE_LOW, TUNE_DONE,
	LOOK_GAIN, LOOK_BBP, LOOK_RF
};

static const unsigned char rf_defaults[][2] = {
	{4,64}, {5,3}, {6,2}, {7,96}, {9,15}, {10,65}, {11,33},
	{12,123}, {14,144}, {15,88}, {16,179}, {17,146}, {18,44},
	{19,2}, {20,186}, {21,219}, {24,22}, {25,3}, {29,31}
#ifdef RT_STATION
	, {27,3}
#endif
};

#ifdef RT_STATION
/* RF 17: a long range receive fix without an external LNA, and the board's
 * transmit mixer gain. */
static unsigned mixer(struct rt_boot *b)
{
	unsigned v = 0x92;
	if (!(b->eeprom[54] & 4))
		v |= 0x20;
#ifndef RT_LISTEN
	if (b->eeprom[72] != 255 && (b->eeprom[72] & 7))
		v = (v & ~7u) | (b->eeprom[72] & 7);
#endif
	return v;
}
#endif
#if defined(RT_STATION) && !defined(RT_LISTEN)
/* Baseband bits to clear: the second chains, and two that only cost power. */
static const unsigned char chains[][2] = { {1,0x18}, {3,0x18}, {31,3} };
#endif

static int indirect(struct rt_boot *b, unsigned next, unsigned bbp,
                    unsigned reg, int value)
{
	b->indirect = bbp ? 0x101c : 0x500;
	b->command = (bbp ? (value < 0 ? 0xb0000u : 0xa0000u) :
	                     (value < 0 ? 0x20000u : 0x30000u)) | (reg << 8);
	if (value >= 0)
		b->command |= value & 255;
	b->step = next;
	b->retries = 20;
	return read_reg(b, PORT_IDLE, b->indirect);
}

static int leave_loop(struct rt_boot *b, unsigned failed)
{
	b->filter_failed = failed;
	return indirect(b, SILENCE, 1, 24, 0);
}

/* RF3020 synthesizer and bandwidth only. The transmit chain stays
 * powered down. Preserve the upper bits and verify each stable field. */
static const unsigned char tuner[][2] = {
	{2,255}, {3,15}, {6,3}, {1,252}, {23,127}, {24,127}, {31,127},
#if defined(RT_STATION) && !defined(RT_LISTEN)
	{12,31},
#endif
	{7,1}
};

int rt_tune(struct rt_boot *b, unsigned freq)
{
	if (freq < 2412 || freq > 2472 || (freq - 2412) % 5 ||
	    b->eeprom[58] > 127)
		return RT_FAILED;
	b->freq = freq;
	b->offset = 0;
	return read_reg(b, TUNE_MAC, 0x1004);
}

static unsigned tuning(struct rt_boot *b)
{
	switch (b->offset) {
	case 0: return b->freq / 10;
	case 1: return b->freq % 10;
	case 2: return 2;
	#if defined(RT_STATION) && !defined(RT_LISTEN)
	case 3: return 0xf1;
	case 7: return b->power;
#else
	case 3: return 0xf8;
#endif
	case 4: return b->eeprom[58];
	case 5: case 6: return b->filter;
	default: return 1;
	}
}

static int filter_step(struct rt_boot *b, unsigned v)
{
	unsigned i;
	switch (b->step) {
#ifdef RT_WATCH
	case LOOK_GAIN:
		b->chip[0] = v;
		return indirect(b, LOOK_BBP, 1, 68, -1);
	case LOOK_BBP:
		b->chip[1] = v;
		return indirect(b, LOOK_RF, 0, 7, -1);
	case LOOK_RF:
		b->chip[2] = v;
		b->looked = 1;
		if (!b->looking)
			return commit_regs(b);
		b->looking = 0;
		return RT_READY;
#endif
	case TUNE_READ:
		i = b->offset;
		b->expected = (v & ~tuner[i][1]) | tuning(b);
		return indirect(b, TUNE_WRITE, 0, tuner[i][0], b->expected);
	case TUNE_WRITE:
		if (++b->offset == sizeof tuner / sizeof tuner[0])
			return indirect(b, TUNE_PRE, 0, 30, -1);
		return indirect(b, TUNE_CHECK, 0, tuner[b->offset-1][0], -1);
	case TUNE_CHECK:
#ifdef RT_LISTEN
		/* The transmit chains stay powered down. */
		if (tuner[b->offset-1][0] == 1 && (v & 0xa8) != 0xa8) break;
#endif
		if (differs(b, v, b->expected)) break;
		return indirect(b, TUNE_READ, 0, tuner[b->offset][0], -1);
	case TUNE_PRE:
		if (differs(b, v & 128, 0)) break;
		v &= 127;
		b->original = v;
		return indirect(b, TUNE_HIGH, 0, 30, v | 128);
	case TUNE_HIGH:
		return delay(b, TUNE_WAIT, 1);
	case TUNE_LOW:
		return indirect(b, TUNE_DONE, 0, 30, -1);
	case TUNE_DONE:
		if (!differs(b, v, b->original))
			return read_reg(b, VERIFY_LOOP, 0x1004);
		break;
	case CAL_READ:
		if (differs(b, v & 128, 0)) break;
		v &= 127;
		b->original = v;
		return indirect(b, CAL_HIGH, 0, 30, v | 128);
	case CAL_HIGH:
		return delay(b, CAL_WAIT, 1);
	case CAL_LOW:
		b->offset = 0;
		/* FALLTHROUGH */
	case INIT_RF:
		i = b->offset++;
		if (i < sizeof rf_defaults / sizeof rf_defaults[0])
#ifdef RT_STATION
			return indirect(b, INIT_RF, 0, rf_defaults[i][0],
			                rf_defaults[i][0] == 17 ? mixer(b) : rf_defaults[i][1]);
#else
			return indirect(b, INIT_RF, 0, rf_defaults[i][0], rf_defaults[i][1]);
#endif
		return indirect(b, WIDTH_READ, 1, 4, -1);
	case WIDTH_READ:
		return indirect(b, WIDTH_SET, 1, 4, v & ~24u);
	case WIDTH_SET:
#if defined(RT_STATION) && !defined(RT_LISTEN)
		b->offset = 0;
		return indirect(b, CHAIN_READ, 1, chains[0][0], -1);
	case CHAIN_READ:
		return indirect(b, CHAIN_SET, 1, chains[b->offset][0],
		                v & ~chains[b->offset][1]);
	case CHAIN_SET:
		if (++b->offset < sizeof chains / sizeof chains[0])
			return indirect(b, CHAIN_READ, 1, chains[b->offset][0], -1);
#endif
		return indirect(b, RX_READ, 0, 31, -1);
	case RX_READ:
		return indirect(b, RX_SET, 0, 31, v & ~32u);
	case RX_SET:
		return indirect(b, LOOP_READ, 0, 22, -1);
	case LOOP_READ:
		if (differs(b, v & 1, 0)) break;
		v &= ~1u;
		b->original = v;
		return indirect(b, LOOP_SET, 0, 22, v | 1);
	case LOOP_SET:
		return indirect(b, LOOP_CHECK, 0, 22, -1);
	case LOOP_CHECK:
		if (differs(b, v, b->original | 1))
			return leave_loop(b, 1);
		b->filter = 7;
		b->pass = b->exact = b->attempts = 0;
		return indirect(b, FILTER_SET, 0, 24, b->filter);
	case FILTER_SET:
		return indirect(b, TONE_SET, 1, 24, 0);
	case RETUNE:
	case TONE_SET:
		return indirect(b, TONE_START, 1, 25, 144);
	case TONE_START:
		return delay(b, TONE_WAIT, 1);
	case MEASURE:
		if (!b->pass) {
			if (!v && ++b->attempts < 20)
				return indirect(b, TONE_START, 1, 25, 144);
			if (v <= 22 || v == 255)
				return leave_loop(b, 1);
			b->pass = v;
			return indirect(b, TONE_SET, 1, 24, 6);
		}
		b->stopband = v;
		if (v == 255)
			return leave_loop(b, 1);
		if (v + 22 < b->pass) {
			if (b->exact) --b->filter;
			return leave_loop(b, 0);
		}
		b->exact = v + 22 == b->pass;
		if (b->filter == 63)
			return leave_loop(b, 1);
		return indirect(b, RETUNE, 0, 24, ++b->filter);
	case SILENCE:
		return indirect(b, LOOP_OFF, 0, 22, b->original);
	case LOOP_OFF:
		return indirect(b, FINISH_FILTER, 0, 24, b->filter_failed ? 22 : b->filter);
	case FINISH_FILTER:
		return indirect(b, VERIFY_FILTER, 0, 24, -1);
	case VERIFY_FILTER:
#ifdef RT_STATION
		if (b->filter_failed) {
			/* log the two measurements: stopband, passband */
			b->seen = b->stopband;
			b->want = b->pass;
			b->differs = 1;
			b->filter = 31; /* OpenBSD's value without calibration */
			b->filter_failed = 0;
		} else
#endif
		if (differs(b, v, b->filter))
			b->filter_failed = 1;
		return indirect(b, CHECK_IDLE, 0, 22, -1);
	case CHECK_IDLE:
#ifdef RT_STATION
		if (v & 1) break; /* still looping the tone back */
#endif
		if (differs(b, v, b->original) || b->filter_failed)
			break;
		return read_reg(b, VERIFY_LOOP, 0x1004);
	}
	return RT_FAILED;
}
