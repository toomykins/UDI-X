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
/* Private register batches, only one control operation in flight. */
static void queue_reg(struct rt_boot *b, unsigned addr, unsigned value)
{
	b->reg[b->count] = addr;
	b->val[b->count++] = value;
}

static int commit_regs(struct rt_boot *b)
{
	b->batch = 0;
	return write_reg(b, SET_REG, b->reg[0], b->val[0]);
}

/* Reading 1700 to 1714 clears them. No register here holds an address. */
static const unsigned short counters[RT_COUNTERS] = {
#ifdef RT_LISTEN
	0x1700, 0x1704, 0x1708, 0x438, 0x1130, 0x1134,
	0x2a0, 0x1004, 0x1328, 0x1400, 0x208, 0x400, 0x408, 0x40c, 0x1018, 0x2a4
#else
	0x1700, 0x1704, 0x1708, 0x170c, 0x1710, 0x1714
#ifdef RT_WATCH
	, 0x1200, 0x438, 0x2a0, 0x208, 0x1004, 0x1328, 0x228, 0x1114, 0x111c, 0x1400
#endif
#endif
};
#ifdef RT_WATCH
/* Read only. The client's settings wait for it. */
int rt_look(struct rt_boot *b)
{
	b->looking = 1;
	b->stats = 0;
	return read_reg(b, COUNTERS, counters[0]);
}
#endif

#ifdef RT_LISTEN
/* Receiver only: no automatic reply, amplifier pins off, transmit DMA off,
 * and MAC_TX_EN is never set. 1400 must not drop multicast: on this chip
 * that loses broadcast too, and with it every beacon (seen on the AC100;
 * Linux says the same in rt2x00mac.c). */
static int listen_regs(struct rt_boot *b, unsigned cycles)
{
	queue_reg(b, 0x1404, 0);
	queue_reg(b, 0x1328, LISTEN_PINS);
	queue_reg(b, 0x132c, 4);
	queue_reg(b, 0x1204, 3);
	queue_reg(b, 0x2a4, (cycles & ~255u) | 30);
	queue_reg(b, 0x408, 0xf40002);
	queue_reg(b, 0x40c, 0x1f3fbf9f);
	queue_reg(b, 0x1018, 0xa3f00);
	queue_reg(b, 0x110c, 31);
	queue_reg(b, 0x1400, 0x17f97);
	queue_reg(b, 0x1004, 8);
	queue_reg(b, 0x208, 0x44);
	/* no aggregation, but Linux's timeout and a limit all the same */
	queue_reg(b, 0x2a0, 0x400280);
	return commit_regs(b);
}
#else
/* What run_init of OpenBSD's if_run.c (rev 1.141) writes once, without the
 * parts for 802.11n and for the LEDs. 1328 and 1204 as in listen_regs. */
static const struct { unsigned short reg; unsigned val; } defaults[] = {
	{0x408, 0xf40006}, {0x40c, 0x1f3fbf9f}, {0x1204, 3}, {0x132c, 4},
	{0x1100, 0x33a41010}, {0x1104, 0x209}, {0x1114, 0x640},
	{0x1330, 0x400}, {0x1334, 0x80606}, {0x1338, 0},
	{0x1340, 0x583f}, {0x1344, 0x92b20}, {0x1348, 0xa2090},
	{0x134c, 0x47d01f0f}, {0x1350, 0x1020},
	/* a failed frame goes out again one rate lower */
	{0x135c, 0xedcba988}, {0x1360, 0x2100},
	{0x1364, 0x5740003}, {0x1368, 0x5740003}, {0x136c, 0x1744004},
	{0x1370, 0x3f44084}, {0x1374, 0x1744004}, {0x1378, 0x3f44084},
	{0x1380, 0x2400ca}, {0x1404, 0x13}, {0x1408, 0x13f}, {0x140c, 0x8003},
	/* one kind of traffic: AIFS 3, windows 15 to 1023 */
	{0x1300, 0xa4300}, {0x1304, 0xa4300}, {0x1308, 0xa4300}, {0x130c, 0xa4300},
	/* The same for the scheduler, 4 bits for each queue. Here queue 2, which
	 * sends, has what if_run.c gives to queue 0, its best effort queue, and
	 * no TXOP. The others are as there. */
	{0x214, 0x2373}, {0x218, 0x2444}, {0x21c, 0x3aaa},
	{0x220, 0}, {0x224, 0x300000}
};

/* Rates 0 to 4 of the board's calibrated power table go to 1314 on. */
static int prepare(struct rt_boot *b, unsigned cycles)
{
	unsigned i, v;
	b->running = 3;
	queue_reg(b, 0x2a4, (cycles & ~255u) | 30);
	for (i = 0; i < sizeof defaults / sizeof defaults[0]; ++i)
		queue_reg(b, defaults[i].reg, defaults[i].val);
	for (i = 0; i < 5; ++i) {
		v = get(b->eeprom + 222 + 4*i);
		if (v != 0xffffffffu)
			queue_reg(b, 0x1314 + 4*i, v);
	}
	return commit_regs(b);
}

static int start_data(struct rt_boot *b);

/* The key tables hold noise after power on. With no entry in them the chip
 * decrypts nothing: net80211 does that. 7010 behind them is the mailbox. */
static int clear_tables(struct rt_boot *b)
{
	unsigned i, at = b->offset;
	if (at == 4112) {
		b->prepared = 1;
		return start_data(b);
	}
	for (i = 0; i < 64; ++i)
		b->data[i] = 0;
	i = at < 2048 ? 0x1800 + at : at < 3072 ? 0x6800 + at - 2048 : 0x6c00 + at - 3072;
	return op(b, CLEAR_TABLES, 0, 6, 0, i, at == 4096 ? 16 : 64);
}
#endif

static int start_data(struct rt_boot *b)
{
	b->count = 0;
#ifdef RT_LISTEN
	b->selected = 0;
	b->running = 1;
	return read_reg(b, CYCLES, 0x2a4);
#else
	if (!b->prepared)
		return read_reg(b, CYCLES, 0x2a4);
	b->selected = 0;
	b->running = 1;
	/* the first chain's amplifier for 2.4 GHz */
	queue_reg(b, 0x1328, LISTEN_PINS | 2);
	queue_reg(b, 0x1400, 0x17f97);
	queue_reg(b, 0x1004, 4);
	queue_reg(b, 0x208, 0x45);
	queue_reg(b, 0x2a0, 0xc00280);
	queue_reg(b, 0x1004, 12);
	return commit_regs(b);
#endif
}

/* Internal codes 0 stop, 1 select channel, 2 BSSID, 3 BSS timing. */
int rt_station(struct rt_boot *b, unsigned op, unsigned val,
               unsigned flags, const unsigned char *addr)
{
	unsigned i;
	b->count = 0;
	if (op == 2) {
		queue_reg(b, 0x1010, get(addr));
		queue_reg(b, 0x1014, addr[4] + addr[5]*256u);
	} else if (op == 3) {
		queue_reg(b, 0x1104, (flags & 1) ? 0x209 : 0x214);
		queue_reg(b, 0x1404, (flags & 2) ? 0x13 : 3);
		queue_reg(b, 0x1408, val);
	} else {
		if (op) {
			if (val < 2412 || val > 2472 || (val-2412)%5)
				return RT_FAILED;
#ifndef RT_LISTEN
			/* no calibration for a channel: OpenBSD's low power */
			b->power = b->eeprom[82 + (val-2412)/5];
			if (b->power > 31) b->power = 5;
#endif
		}
		b->selected = op ? val : 0;
		i = b->running == 1;
#ifdef RT_LISTEN
		if (op && !b->running)
			++b->scan;
#endif
		b->running = 2;
		queue_reg(b, 0x1004, 0);
		queue_reg(b, 0x2a0, 0);
		queue_reg(b, 0x208, 64);
		queue_reg(b, 0x1328, LISTEN_PINS);
		b->stats = 0;
#ifdef RT_WATCH
		b->looking = 0;	/* a look that failed has left it set */
#endif
		if (i)
			return read_reg(b, COUNTERS, counters[0]);
	}
	return commit_regs(b);
}
