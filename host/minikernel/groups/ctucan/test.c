/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two of QEMU's CTU CAN FD cards on two buses, through udi_ctucan and the
 * shared GIO client. drive.py looks into one card from outside. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "can_gio.h"
#include "timing.h"

#define MS		5000UL
#define UNITS		4
#define CTL		0		/* slots of the GIO client */
#define TX		1
#define TX_SLOTS	6
#define RX		8
#define RX_SLOTS	4

/* registers of a core, for faults and checks behind the driver's back */
#define CORE		0x4000
#define C_MODE		0x04
#define C_RX_STATUS	0x68
#define C_TX_COMMAND	0x74
#define C_TX_PRIORITY	0x78
#define C_TXT1		0x100

typedef struct {
	mk_u8 b[CAN_FD_FRAME_SIZE];
	unsigned size;
} frame_t;

static const mk_pci_dev_t *card[2];
/* The cards bind in bus order: units 0 and 1 are the cores of card[0], units
 * 2 and 3 those of card[1]. Units u and u ^ 2 share a bus. */
#define PEER(u)	((u) ^ 2)
/* The GIO client's number of a unit. With an SJA1000 it depends on which
 * driver comes first in the image. */
static int client[UNITS] = { 0, 1, 2, 3 };

static mk_u8 in[UNITS][RX_SLOTS][CAN_FD_FRAME_SIZE];
static unsigned posted[UNITS], taken[UNITS];	/* READs */

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static void
put32(mk_u8 *b, mk_u32 v)
{
	int i;

	for (i = 0; i < 4; i++)
		b[i] = (mk_u8)(v >> 8 * i);
}

static volatile mk_u32 *
reg(int unit, unsigned at)
{
	return (volatile mk_u32 *)((mk_u8 *)mk_mmio_map(card[unit / 2]->bar[1].base,
		2 * CORE) + unit % 2 * CORE + at);
}

/* The record of a frame whose data is mk_pattern(seed). */
static const frame_t *
frame(frame_t *f, mk_u32 id, unsigned len, unsigned flags, mk_u32 seed)
{
	unsigned i;

	memset(f, 0, sizeof *f);
	put32(f->b, id);
	f->b[CAN_F_LEN] = (mk_u8)len;
	f->b[CAN_F_FLAGS] = (mk_u8)flags;
	if (!(id & CAN_ID_REMOTE))
		for (i = 0; i < len; i++)
			f->b[CAN_F_DATA + i] = mk_pattern(seed, i);
	f->size = flags & CAN_FLAG_FD ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE;
	return f;
}

static unsigned __attribute__((format(printf, 3, 4)))
print(char *buf, unsigned long size, const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = mk_vsnprintf(buf, size, fmt, ap);
	va_end(ap);
	return (unsigned)n;
}

/* ---- requests ------------------------------------------------------------ */

static unsigned
start(int u, mk_u32 rate, mk_u32 data_rate, mk_u32 mode, mk_u32 id, mk_u32 mask)
{
	mk_u8 b[CAN_START_SIZE];

	put32(b + CAN_S_BITRATE, rate);
	put32(b + CAN_S_DATA_BITRATE, data_rate);
	put32(b + CAN_S_MODE, mode);
	put32(b + CAN_S_FILTER_ID, id);
	put32(b + CAN_S_FILTER_MASK, mask);
	return mk_gio(client[u], CAN_OP_START, 0, b, sizeof b, MS);
}

static unsigned
stop(int u)
{
	return mk_gio(client[u], CAN_OP_STOP, 0, 0, 0, MS);
}

/* One field of the status, or all ones. */
static mk_u32
status(int u, unsigned field)
{
	mk_u8 b[CAN_STATUS_SIZE];

	return mk_gio(client[u], CAN_OP_STATUS, 0, b, sizeof b, MS) == UDI_OK ?
	       le32(b + field) : 0xFFFFFFFF;
}

static unsigned
send(int u, const frame_t *f)
{
	static mk_u8 b[CAN_FD_FRAME_SIZE];

	memcpy(b, f->b, sizeof b);
	return mk_gio(client[u], UDI_GIO_OP_WRITE, 0, b, f->size, MS);
}

static int
wait_slot(int u, int slot, unsigned long ms, unsigned *st, unsigned long *actual)
{
	mk_u64 end = mk_ticks + ms;

	while (!mk_gio_done(client[u], slot, st, actual)) {
		if (mk_ticks >= end)
			return 0;
		mk_udi_run(1);
	}
	return 1;
}

/* Keep one READ posted while waiting for frames, more in stream(). */
static int
post(int u)
{
	unsigned k = posted[u] % RX_SLOTS;

	memset(in[u][k], 0xEE, sizeof in[u][k]);
	if (mk_gio_start(client[u], RX + k, UDI_GIO_OP_READ, 0, in[u][k], CAN_FD_FRAME_SIZE) != 0)
		return 0;
	posted[u]++;
	return 1;
}

static int
same(const char *what, int u, unsigned k, unsigned st, unsigned long actual,
     const frame_t *want)
{
	unsigned i;

	if (st != UDI_OK || actual != want->size)
		return mk_fail("ctucan %s: unit %d: READ status %x, %lu bytes, not %u",
			       what, u, st, actual, want->size);
	for (i = 0; i < CAN_FD_FRAME_SIZE; i++)
		if (in[u][k][i] != (i < want->size ? want->b[i] : 0xEE))
			return mk_fail("ctucan %s: unit %d: frame %x, byte %u is %02x, not %02x",
				       what, u, le32(want->b), i, in[u][k][i], want->b[i]);
	return 1;
}

/* The next frame of a unit is this one. */
static int
expect(const char *what, int u, const frame_t *want)
{
	unsigned st, k;
	unsigned long actual;

	if (posted[u] == taken[u] && !post(u))
		return mk_fail("ctucan %s: READ not sent", what);
	k = taken[u] % RX_SLOTS;
	if (!wait_slot(u, RX + k, 1000, &st, &actual))
		return mk_fail("ctucan %s: unit %d received nothing", what, u);
	taken[u]++;
	return same(what, u, k, st, actual, want);
}

/* A unit has no frame. */
static int
quiet(const char *what, int u)
{
	unsigned st;
	unsigned long actual;

	if (posted[u] == taken[u] && !post(u))
		return mk_fail("ctucan %s: READ not sent", what);
	if (!wait_slot(u, RX + taken[u] % RX_SLOTS, 20, &st, &actual))
		return 1;
	return mk_fail("ctucan %s: unit %d: unexpected answer %x, frame %x", what, u, st,
		       le32(in[u][taken[u]++ % RX_SLOTS]));
}

static int
pass_on(const char *what, int u, mk_u32 id, unsigned len, unsigned flags, mk_u32 seed)
{
	frame_t f;
	unsigned st = send(u, frame(&f, id, len, flags, seed));

	if (st != UDI_OK)
		return mk_fail("ctucan %s: unit %d: WRITE status %x", what, u, st);
	return expect(what, PEER(u), &f);
}

/* ---- the checks, in order ------------------------------------------------ */

/* Decode the register words again and compare rate and sample point. */
static int
timing(void)
{
	static const struct { mk_u32 rate, data; } want[] = {
		{ 10000, 0 }, { 20000, 0 }, { 50000, 0 }, { 100000, 0 }, { 125000, 500000 },
		{ 250000, 1000000 }, { 500000, 2000000 }, { 800000, 4000000 }, { 1000000, 5000000 }
	};
	unsigned i, fd, brp, before, n, sjw, rate;
	mk_u32 w;

	for (i = 0; i < sizeof want / sizeof want[0]; i++)
		for (fd = 0; fd < 2; fd++) {
			rate = fd ? want[i].data : want[i].rate;
			if (rate == 0)
				continue;
			w = fd ? ctucan_btr_fd(rate) : ctucan_btr(rate);
			brp = w >> 19 & 0xFF;
			sjw = w >> 27;
			before = fd ? 1 + (w & 0x3F) + (w >> 7 & 0x1F) :
				 1 + (w & 0x7F) + (w >> 7 & 0x3F);
			n = before + (w >> 13 & (fd ? 0x1F : 0x3F));
			if (brp == 0 || (fd && (w & 0x41000)) ||
			    (mk_u64)rate * brp * n != 100000000 || n < 8 || n - before < 2 ||
			    before * 100 < n * 75 || before * 100 > n * 88 ||
			    sjw < 1 || sjw > n - before)
				return mk_fail("ctucan timing: %u bit/s: %x", rate, w);
		}
	if (ctucan_btr(83333) || ctucan_btr(0) || ctucan_btr(2000000) ||
	    ctucan_btr_fd(7000000) || ctucan_btr_fd(0xFFFFFFFF))
		return mk_fail("ctucan timing: a rate that does not exist");
	/* 2 Mbit/s: 50 clocks, sampled after 40. 500 kbit/s needs no offset. */
	if (ctucan_ssp(ctucan_btr_fd(2000000)) != 40 ||
	    ctucan_ssp(ctucan_btr_fd(500000)) != 0x100)
		return mk_fail("ctucan timing: secondary sample point");
	return mk_pass("ctucan bit timing of 9 nominal and 5 data rates");
}

static int
refusals(void)
{
	static const struct { mk_u32 id; mk_u8 len, flags; mk_u16 size, want; } bad[] = {
		{ 0x123, 8, 0, 15, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 8, 0, 72, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 9, 0, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x800, 8, 0, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0xA0000000, 8, 0, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 8, 2, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 9, 1, 72, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 65, 1, 72, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 8, 1, 16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x40000123, 8, 1, 72, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x123, 8, 9, 72, UDI_STAT_NOT_UNDERSTOOD }
	};
	frame_t f;
	unsigned k, st;
	mk_u8 b[CAN_START_SIZE];

	if (status(0, CAN_T_STATE) != CAN_STATE_STOPPED ||
	    send(0, frame(&f, 1, 0, 0, 0)) != UDI_STAT_INVALID_STATE)
		return mk_fail("ctucan refusals: a WRITE while stopped");
	if (start(0, 83333, 0, 0, 0, 0) != UDI_STAT_NOT_SUPPORTED ||
	    start(0, 0, 0, 0, 0, 0) != UDI_STAT_NOT_SUPPORTED ||
	    start(0, 500000, 250000, 0, 0, 0) != UDI_STAT_NOT_SUPPORTED ||
	    start(0, 500000, 0, 2, 0, 0) != UDI_STAT_NOT_SUPPORTED ||
	    mk_gio(0, CAN_OP_START, 0, b, 19, MS) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("ctucan refusals: START");
	if (stop(0) != UDI_OK || start(0, 500000, 2000000, 0, 0, 0) != UDI_OK ||
	    start(0, 500000, 2000000, 0, 0, 0) != UDI_STAT_INVALID_STATE ||
	    status(0, CAN_T_STATE) != CAN_STATE_ACTIVE)
		return mk_fail("ctucan refusals: START twice");
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		frame(&f, bad[k].id, 0, bad[k].flags, 0);
		f.b[CAN_F_LEN] = bad[k].len;
		f.size = bad[k].size;
		st = send(0, &f);
		if (st != bad[k].want)
			return mk_fail("ctucan refusals: frame %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	if (mk_gio(0, UDI_GIO_OP_READ, 0, f.b, 71, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(0, CAN_OP_STATUS, 0, f.b, 31, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(0, UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, MS) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("ctucan refusals: lengths and operations");
	if (status(0, CAN_T_SENT) != 0)
		return mk_fail("ctucan refusals: something was sent");
	return mk_pass("ctucan refuses 11 malformed frames, bad settings and wrong states");
}

static int
all_start(void)
{
	int u;

	for (u = 1; u < UNITS; u++)
		if (start(u, 500000, 2000000, 0, 0, 0) != UDI_OK)
			return mk_fail("ctucan: unit %d does not start", u);
	return 1;
}

static int
classic(void)
{
	static const mk_u32 ids[] = {
		0, 1, 0x555, 0x7FF, CAN_ID_EXTENDED, CAN_ID_EXTENDED | 0x3FFFF,
		CAN_ID_EXTENDED | 0x1ABCDEF5, CAN_ID_EXTENDED | 0x1FFFFFFF
	};
	unsigned i, len, n = 0;
	int u;

	for (i = 0; i < 8; i++)
		for (u = 0; u < UNITS; u++)
			for (len = 0; len <= 8; len++, n += 2)
				if (!pass_on("classic", u, ids[i], len, 0, n) ||
				    !pass_on("classic", u, ids[i] | CAN_ID_REMOTE, len, 0, 0))
					return 0;
	return mk_pass("ctucan %u classic frames, half of them remote requests", n);
}

static int
fd(void)
{
	static const mk_u8 lens[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
	unsigned i, k, n = 0;
	int u;

	for (i = 0; i < 16; i++)
		for (u = 0; u < UNITS; u++)
			for (k = 0; k < 4; k++, n++)
				if (!pass_on("FD", u, k & 1 ? 0x80000000 | 0x1000001 << i % 5 : 0x700 + i,
					     lens[i], CAN_FLAG_FD | (k & 2 ? CAN_FLAG_BRS : 0),
					     1000 + n))
					return 0;
	return mk_pass("ctucan %u FD frames of all 16 lengths", n);
}

/* What one unit sends reaches its peer only. */
static int
separate(void)
{
	int u;

	for (u = 0; u < UNITS; u++)
		if (!pass_on("buses", u, 0x100 + u, 8, 0, u) || !quiet("buses", 0) ||
		    !quiet("buses", 1) || !quiet("buses", 2) || !quiet("buses", 3))
			return 0;
	return mk_pass("ctucan buses are separate");
}

/* All units, or those on can0 only, send and receive at once, with several
 * requests in flight. */
#define STREAM	300

static const frame_t *
stream_frame(frame_t *f, int u, unsigned k, int classic_only)
{
	static const mk_u8 lens[] = { 64, 8, 0, 48, 5, 12, 64, 1 };
	unsigned len = lens[k % 8];

	if (classic_only)
		return frame(f, k & 4 ? CAN_ID_EXTENDED | (mk_u32)u << 24 | k : (mk_u32)k,
			     k % 9, 0, u * 1000 + k);
	return frame(f, k & 4 ? CAN_ID_EXTENDED | (mk_u32)u << 24 | k : (mk_u32)k,
		     len, len > 8 || k & 1 ? CAN_FLAG_FD | CAN_FLAG_BRS : 0, u * 1000 + k);
}

static int
streams(int units, int step)
{
	static mk_u8 out[UNITS][TX_SLOTS][CAN_FD_FRAME_SIZE];
	unsigned sent[UNITS] = { 0 }, acked[UNITS] = { 0 }, got[UNITS] = { 0 };
	/* The SJA1000 has 64 bytes for received frames, and frames take no time
	 * on this bus. */
	unsigned window = step == 2 ? 2 : TX_SLOTS;
	unsigned st, k, left;
	unsigned long actual;
	mk_u64 end = mk_ticks + 30000, irqs = mk_irq_count(card[0]->irq);
	mk_u32 before[2 * UNITS];
	frame_t f;
	int u;

	for (u = 0; u < units; u += step) {
		before[u] = status(u, CAN_T_SENT);
		before[UNITS + u] = status(u, CAN_T_RECEIVED);
	}
	if (card[1]->irq != card[0]->irq)
		irqs += mk_irq_count(card[1]->irq);
	do {
		for (left = 0, u = 0; u < units; u += step) {
			while (sent[u] < STREAM && sent[u] - acked[u] < window) {
				k = sent[u] % TX_SLOTS;
				stream_frame(&f, u, sent[u], step == 2);
				memcpy(out[u][k], f.b, sizeof f.b);
				if (mk_gio_start(client[u], TX + k, UDI_GIO_OP_WRITE, 0, out[u][k],
						 f.size) != 0)
					return mk_fail("ctucan streams: WRITE not sent");
				sent[u]++;
			}
			while (acked[u] < sent[u] &&
			       mk_gio_done(client[u], TX + acked[u] % TX_SLOTS, &st, &actual)) {
				if (st != UDI_OK)
					return mk_fail("ctucan streams: unit %d: WRITE %u: "
						       "status %x", u, acked[u], st);
				acked[u]++;
			}
			while (posted[u] - taken[u] < RX_SLOTS && got[u] + posted[u] - taken[u] < STREAM)
				if (!post(u))
					return mk_fail("ctucan streams: READ not sent");
			while (taken[u] != posted[u] &&
			       mk_gio_done(client[u], RX + taken[u] % RX_SLOTS, &st, &actual)) {
				if (!same("streams", u, taken[u] % RX_SLOTS, st, actual,
					  stream_frame(&f, PEER(u), got[u],
						       step == 2)))
					return 0;
				taken[u]++;
				got[u]++;
			}
			left += 2 * STREAM - acked[u] - got[u];
		}
		if (mk_ticks > end)
			return mk_fail("ctucan streams: stopped at %u %u %u %u sent, "
				       "%u %u %u %u received", acked[0], acked[1], acked[2],
				       acked[3], got[0], got[1], got[2], got[3]);
		if (left != 0 && !mk_udi_poll())
			mk_idle();
	} while (left != 0);
	irqs = mk_irq_count(card[0]->irq) - irqs;
	if (card[1]->irq != card[0]->irq)
		irqs += mk_irq_count(card[1]->irq);
	for (u = 0; u < units; u += step)
		if (status(u, CAN_T_OVERRUNS) != 0 || status(u, CAN_T_DROPPED) != 0 ||
		    status(u, CAN_T_TIMEOUTS) != 0 ||
		    status(u, CAN_T_SENT) != before[u] + STREAM ||
		    status(u, CAN_T_RECEIVED) != before[UNITS + u] + STREAM)
			return mk_fail("ctucan streams: counters of unit %d", u);
	if (irqs == 0)
		return mk_fail("ctucan streams: no interrupts");
	return mk_pass("ctucan streams of %d frames each way on %d %s, %lu interrupts",
		       STREAM, units / step / 2, step == 1 ? "buses" : "bus", irqs);
}

/* In the model, a register write to one core can hide the pending interrupt of
 * the other. Here the interrupt has to wait while core 0 is stopped. */
static int
hidden(void)
{
	mk_u32 cmd = mk_pci_read(card[0]->bdf, 4, 2);
	frame_t f;

	if (card[0]->irq == card[1]->irq)
		return mk_fail("ctucan: the cards share a line, which hides the fault");
	mk_pci_write(card[0]->bdf, 4, 2, cmd | 0x400);
	if (send(3, frame(&f, 0x300, 8, 0, 1)) != UDI_OK || !quiet("hidden interrupt", 1) ||
	    stop(0) != UDI_OK)
		return mk_fail("ctucan hidden interrupt: status");
	mk_pci_write(card[0]->bdf, 4, 2, cmd);
	return expect("hidden interrupt", 1, &f) &&
	       (start(0, 500000, 2000000, 0, 0, 0) == UDI_OK || mk_fail("ctucan: START")) &&
	       mk_pass("ctucan core 0 does not hide the interrupt of core 1");
}

/* A frame is acknowledged for its own transmission, not for the one before.
 * The interrupt that reports the first frame also finds two received ones. The
 * driver delivers them, and that makes it start the second frame. With TXT
 * buffer priority 0 that one stays in the core. */
static int
own_ack(void)
{
	static mk_u8 b[2][CAN_FRAME_SIZE];
	mk_u32 cmd = mk_pci_read(card[0]->bdf, 4, 2);
	unsigned st[2], k;
	frame_t f[2], g[2];

	while (posted[0] - taken[0] < 2)
		if (!post(0))
			return mk_fail("ctucan own ack: READ not sent");
	mk_pci_write(card[0]->bdf, 4, 2, cmd | 0x400);
	for (k = 0; k < 2; k++) {
		memcpy(b[k], frame(&f[k], 0x310 + k, 8, 0, k)->b, sizeof b[k]);
		if (mk_gio_start(0, TX + k, UDI_GIO_OP_WRITE, 0, b[k], sizeof b[k]) != 0)
			return mk_fail("ctucan own ack: WRITE not sent");
	}
	for (k = 0; k < 2; k++)
		if (send(2, frame(&g[k], 0x320 + k, 8, 0, 4 + k)) != UDI_OK)
			return mk_fail("ctucan own ack: WRITE of the other side");
	*reg(0, C_TX_PRIORITY) = 0;
	mk_pci_write(card[0]->bdf, 4, 2, cmd);
	if (!wait_slot(0, TX, 500, &st[0], 0) || st[0] != UDI_OK ||
	    !expect("own ack", 0, &g[0]) || !expect("own ack", 0, &g[1]) ||
	    !expect("own ack", 2, &f[0]))
		return mk_fail("ctucan own ack: the first frame");
	if (wait_slot(0, TX + 1, 20, &st[1], 0))
		return mk_fail("ctucan own ack: status %x for a frame that is still in the core",
			       st[1]);
	*reg(0, C_TX_PRIORITY) = 1;
	*reg(0, C_TX_COMMAND) = 0x100;		/* no command, but the model sends */
	if (!expect("own ack", 2, &f[1]))
		return 0;
	if (!wait_slot(0, TX + 1, 500, &st[1], 0) || st[1] != UDI_OK)
		return mk_fail("ctucan own ack: the second frame");
	return mk_pass("ctucan acknowledges a frame only when it is sent");
}

static int
restart(int u, mk_u32 data_rate, mk_u32 mode, mk_u32 id, mk_u32 mask)
{
	return (stop(u) == UDI_OK && start(u, 500000, data_rate, mode, id, mask) == UDI_OK) ||
	       mk_fail("ctucan: unit %d does not restart", u);
}

static int
filter(void)
{
	frame_t f, g;

	/* extended data frames xxxx12xx, or 7Ex */
	if (!restart(2, 2000000, 0, CAN_ID_EXTENDED | 0x1200, 0xC000FF00) ||
	    send(0, frame(&f, 0x200, 1, 0, 1)) != UDI_OK ||
	    send(0, frame(&f, CAN_ID_EXTENDED | 0x1301, 1, 0, 1)) != UDI_OK ||
	    send(0, frame(&f, CAN_ID_EXTENDED | CAN_ID_REMOTE | 0x1201, 1, 0, 1)) != UDI_OK ||
	    send(0, frame(&g, CAN_ID_EXTENDED | 0xAB12CD, 3, 0, 2)) != UDI_OK ||
	    !expect("filter", 2, &g) || !quiet("filter", 2))
		return mk_fail("ctucan filter");
	return restart(2, 2000000, 0, 0, 0) &&
	       mk_pass("ctucan filter passes 1 of 4 frames");
}

/* A classic controller sends no FD frames and does not see any. */
static int
no_fd(void)
{
	frame_t f, g;

	if (!restart(2, 0, 0, 0, 0))
		return 0;
	if (send(2, frame(&f, 5, 12, CAN_FLAG_FD, 0)) != UDI_STAT_NOT_SUPPORTED ||
	    send(0, &f) != UDI_OK || send(0, frame(&g, 6, 8, 0, 3)) != UDI_OK)
		return mk_fail("ctucan without FD: status");
	return expect("without FD", 2, &g) && quiet("without FD", 2) &&
	       restart(2, 2000000, 0, 0, 0) &&
	       mk_pass("ctucan without FD ignores FD frames");
}

static int
listen_only(void)
{
	frame_t f;

	if (!restart(2, 2000000, CAN_MODE_LISTEN_ONLY, 0, 0))
		return 0;
	if (send(2, frame(&f, 7, 1, 0, 0)) != UDI_STAT_INVALID_STATE)
		return mk_fail("ctucan listen-only: WRITE accepted");
	if (!(*reg(2, C_MODE) & 2))
		return mk_fail("ctucan listen-only: mode %x", *reg(2, C_MODE));
	return pass_on("listen-only", 0, 7, 1, 0, 9) && restart(2, 2000000, 0, 0, 0) &&
	       mk_pass("ctucan in listen-only mode receives and does not send");
}

/* Without a READ, 32 frames wait in the driver and 102 of 80 bytes in the 8 KiB
 * of the core. The others are lost, and the driver says so. */
#define FLOOD	150
#define HELD	(32 + 8192 / 80)

static int
overrun(void)
{
	mk_u32 before = status(2, CAN_T_OVERRUNS), received = status(2, CAN_T_RECEIVED);
	frame_t f;
	unsigned k;

	/* START again: no READ is posted after this and nothing is queued. */
	while (posted[2] != taken[2])
		if (!pass_on("overrun", 0, 1, 0, 0, 0))
			return 0;
	for (k = 0; k < FLOOD; k++)
		if (send(0, frame(&f, k, 64, CAN_FLAG_FD, k)) != UDI_OK)
			return mk_fail("ctucan overrun: WRITE %u", k);
	if (status(2, CAN_T_OVERRUNS) == before)
		return mk_fail("ctucan overrun: not noticed");
	for (k = 0; k < HELD; k++)
		if (!expect("overrun", 2, frame(&f, k, 64, CAN_FLAG_FD, k)))
			return 0;
	if (!quiet("overrun", 2) || !pass_on("after the overrun", 0, 0x7AB, 8, 0, 5))
		return 0;
	received = status(2, CAN_T_RECEIVED) - received;
	return mk_pass("ctucan keeps %u of %u frames without a READ, then goes on (%u)",
		       HELD, FLOOD, received);
}

/* With TXT buffer priority 0 the model never sends. */
static int
timeout(void)
{
	static mk_u8 b[2][CAN_FRAME_SIZE];
	mk_u64 begin = mk_ticks;
	unsigned st;
	frame_t f;

	*reg(0, C_TX_PRIORITY) = 0;
	st = send(0, frame(&f, 0x10, 8, 0, 1));
	*reg(0, C_TX_PRIORITY) = 1;
	if (st != UDI_STAT_TIMEOUT || mk_ticks - begin < 900 || mk_ticks - begin > 3000 ||
	    status(0, CAN_T_TIMEOUTS) != 1)
		return mk_fail("ctucan timeout: status %x after %lu ms", st, mk_ticks - begin);
	if (!pass_on("after the timeout", 0, 0x11, 8, 0, 2))
		return 0;

	/* A core that is not on the bus yet returns the frame unsent. The
	 * driver notices at the next interrupt and tries again. */
	*reg(0, C_TX_PRIORITY) = 0;
	memcpy(b[0], frame(&f, 0x12, 8, 0, 3)->b, sizeof b[0]);
	if (mk_gio_start(0, TX, UDI_GIO_OP_WRITE, 0, b[0], sizeof b[0]) != 0)
		return mk_fail("ctucan retry: WRITE not sent");
	mk_udi_run(5);
	*reg(0, C_TX_COMMAND) = 0x104;
	*reg(0, C_TX_PRIORITY) = 1;
	return pass_on("retry", 2, 0x13, 1, 0, 0) && expect("retry", 2, &f) &&
	       (wait_slot(0, TX, MS, &st, 0) && st == UDI_OK ? 1 :
		mk_fail("ctucan retry: status %x", st)) &&
	       mk_pass("ctucan gives up a stuck frame after a second and repeats a returned one");
}

/* STOP and START with frames waiting on both sides. */
static int
stopping(void)
{
	static mk_u8 b[3][CAN_FRAME_SIZE];
	unsigned st, k;
	frame_t f;

	/* two frames stay unread in the driver of unit 2 */
	while (posted[2] != taken[2])
		if (!pass_on("stop", 0, 2, 0, 0, 0))
			return 0;
	if (send(0, frame(&f, 0x20, 1, 0, 0)) != UDI_OK || send(0, &f) != UDI_OK)
		return mk_fail("ctucan stop: WRITE");
	*reg(0, C_TX_PRIORITY) = 0;
	for (k = 0; k < 3; k++) {
		memcpy(b[k], frame(&f, 0x21 + k, 1, 0, 0)->b, sizeof b[k]);
		if (mk_gio_start(0, TX + k, UDI_GIO_OP_WRITE, 0, b[k], sizeof b[k]) != 0)
			return mk_fail("ctucan stop: WRITE not sent");
	}
	if (stop(0) != UDI_OK)
		return mk_fail("ctucan stop");
	for (k = 0; k < 3; k++)
		if (!wait_slot(0, TX + k, 0, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("ctucan stop: WRITE %u: status %x", k, st);
	if (status(0, CAN_T_STATE) != CAN_STATE_STOPPED || (*reg(0, C_MODE) & 0x400000))
		return mk_fail("ctucan stop: still on the bus");
	/* off the bus it receives nothing, and a waiting READ stays */
	if (send(2, frame(&f, 0x30, 1, 0, 0)) != UDI_OK || !quiet("stop", 0) ||
	    start(0, 500000, 2000000, 0, 0, 0) != UDI_OK || !quiet("stop", 0) ||
	    !restart(2, 2000000, 0, 0, 0) || !quiet("stop", 2))
		return mk_fail("ctucan stop: old frames");
	return pass_on("after START", 0, 0x31, 8, 0, 1) &&
	       pass_on("after START", 2, 0x32, 8, 0, 2) &&
	       mk_pass("ctucan STOP returns 3 frames, START begins with empty queues");
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(card[0]->bdf, 4, 2);
	mk_u64 begin = mk_ticks;
	frame_t f;
	unsigned st;

	mk_pci_write(card[0]->bdf, 4, 2, cmd | 0x400);
	st = send(0, frame(&f, 0x40, 8, 0, 1));
	begin = mk_ticks - begin;
	mk_pci_write(card[0]->bdf, 4, 2, cmd);	/* the pending one arrives now */
	if (st != UDI_OK || begin < 900 || !expect("without INTx", 2, &f))
		return mk_fail("ctucan without INTx: status %x after %lu ms", st, begin);
	begin = mk_ticks;
	if (!pass_on("INTx back on", 0, 0x41, 8, 0, 1) || mk_ticks - begin > 500)
		return mk_fail("ctucan needed %lu ms with INTx back on", mk_ticks - begin);
	return mk_pass("ctucan finishes without an interrupt, by the timer");
}

/* A card that has fallen off the PCI bus reads as all ones, or as zero in QEMU's PC. */
static int
absent(void)
{
	mk_u32 cmd = mk_pci_read(card[0]->bdf, 4, 2);
	unsigned st, again;
	mk_u32 state;
	frame_t f;

	mk_pci_write(card[0]->bdf, 4, 2, cmd & ~2U);
	st = send(0, frame(&f, 0x50, 8, 0, 1));
	again = send(0, &f);
	state = status(0, CAN_T_STATE);
	mk_pci_write(card[0]->bdf, 4, 2, cmd);
	if (st != UDI_STAT_HW_PROBLEM || again != UDI_STAT_HW_PROBLEM ||
	    state != CAN_STATE_FAULT)
		return mk_fail("ctucan absent: status %x, %x, state %u", st, again, state);
	return restart(0, 2000000, 0, 0, 0) &&
	       pass_on("after the fault", 0, 0x51, 64, CAN_FLAG_FD, 1) &&
	       pass_on("after the fault", 2, 0x52, 64, CAN_FLAG_FD, 2) &&
	       mk_pass("ctucan reports a card that is gone and works again after START");
}

/* Unbind the first card with requests in every state. Its registers are then
 * free for the host's checks. */
static int
unbind(void)
{
	static mk_u8 b[3][CAN_FRAME_SIZE];
	unsigned long heap;
	unsigned st, k, n = 0;
	frame_t f;
	int u;

	*reg(0, C_TX_PRIORITY) = 0;
	for (k = 0; k < 3; k++) {
		memcpy(b[k], frame(&f, 0x60 + k, 8, 0, 0)->b, sizeof b[k]);
		if (mk_gio_start(0, TX + k, UDI_GIO_OP_WRITE, 0, b[k], sizeof b[k]) != 0)
			return mk_fail("ctucan unbind: WRITE not sent");
	}
	for (u = 0; u < 2; u++)
		while (posted[u] - taken[u] < RX_SLOTS)
			if (!post(u))
				return mk_fail("ctucan unbind: READ not sent");
	mk_udi_run(5);
	heap = mk_udi_heap_used();
	if (!mk_unbind("udi_ctucan", MS))
		return mk_fail("ctucan unbind did not finish");
	for (k = 0; k < 3; k++, n++)
		if (!mk_gio_done(0, TX + k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("ctucan unbind: WRITE %u: status %x", k, st);
	for (u = 0; u < 2; u++)
		for (; taken[u] != posted[u]; taken[u]++, n++)
			if (!mk_gio_done(client[u], RX + taken[u] % RX_SLOTS, &st, 0) ||
			    st != UDI_STAT_TERMINATED)
				return mk_fail("ctucan unbind: READ: status %x", st);
	if (mk_bound("udi_ctucan") != 1 || mk_bound("giomap") != 2 ||
	    mk_udi_heap_used() + 2 * 32 * (CAN_FD_FRAME_SIZE + 1) > heap)
		return mk_fail("ctucan unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_ctucan"), heap, mk_udi_heap_used());
	return mk_pass("ctucan unbound with %u requests, all terminated", n);
}

/* drive.py reads frames of the driver out of the free card, then makes some
 * for the driver to receive. */
static int
from_outside(void)
{
	static const struct { mk_u32 id; mk_u8 len, flags; } sent[] = {
		{ 0x123, 8, 0 }, { 0x9ABCDEF0, 3, 0 }, { 0x7FF, 64, 3 }, { 0x80000001, 12, 1 },
		{ 0x40000456, 6, 0 }, { 0xDFFFFFFF, 0, 0 }, { 0, 0, 0 }, { 0x91234567, 48, 3 }
	};
	char line[300], reply[260], *p;
	mk_u32 w[20];
	unsigned k, n, i;
	frame_t f;

	mk_pci_write(card[0]->bdf, 4, 2, mk_pci_read(card[0]->bdf, 4, 2) | 2);
	*reg(0, C_MODE) = 1;			/* reset */
	*reg(0, C_TX_PRIORITY) = 1;
	*reg(0, C_MODE) = 0x400210;		/* on, FD */
	n = print(line, sizeof line, "sent %lx",
				  (unsigned long)card[0]->bar[1].base);
	for (k = 0; k < sizeof sent / sizeof sent[0]; k++) {
		if (send(2, frame(&f, sent[k].id, sent[k].len, sent[k].flags, 600 + k)) != UDI_OK)
			return mk_fail("ctucan outside: WRITE %u", k);
		n += print(line + n, sizeof line - n, " %x:%u:%u:%u", sent[k].id,
					   sent[k].len, sent[k].flags, 600 + k);
	}
	if (!mk_host(line, 0, 0))
		return 0;

	for (;;) {
		if (!mk_host("frame", reply, sizeof reply))
			return 0;
		for (k = 0, p = reply; *p && k < 20; k++) {
			for (w[k] = 0; *p && *p != ' '; p++)
				w[k] = w[k] << 4 | (mk_u32)(*p <= '9' ? *p - '0' : *p - 'a' + 10);
			while (*p == ' ')
				p++;
		}
		if (k == 1)
			break;
		for (i = 0; i < k; i++)
			*reg(0, C_TXT1 + 4 * i) = w[i];
		*reg(0, C_TX_COMMAND) = 0x102;
		if (posted[2] == taken[2] && !post(2))
			return mk_fail("ctucan outside: READ not sent");
		{
			unsigned st, slot = taken[2]++ % RX_SLOTS;
			unsigned long actual = 0;

			if (!wait_slot(2, RX + slot, 1000, &st, &actual) || st != UDI_OK)
				return mk_fail("ctucan outside: nothing received");
			n = print(line, sizeof line, "got ");
			for (i = 0; i < actual; i++)
				n += print(line + n, sizeof line - n, "%02x",
							   in[2][slot][i]);
		}
		if (!mk_host(line, 0, 0))
			return 0;
	}
	return mk_pass("ctucan frames checked from outside in both directions");
}

static int
last_unbind(void)
{
	mk_u32 mode;

	if (posted[3] == taken[3] && !post(3))
		return mk_fail("ctucan: READ not sent");
	if (!mk_unbind("udi_ctucan", MS) || mk_bound("udi_ctucan") != 0 ||
	    mk_bound("giomap") != 0)
		return mk_fail("ctucan: second unbind");
	mk_pci_write(card[1]->bdf, 4, 2, mk_pci_read(card[1]->bdf, 4, 2) | 2);
	mode = *reg(2, C_MODE) | *reg(3, C_MODE);
	if (mode & 0x400000)
		return mk_fail("ctucan: a core is still on the bus: %x", mode);
	return mk_pass("ctucan second card unbound, its cores are off the bus");
}

/* The other CAN controller that QEMU has, with its own driver. It is unit 2,
 * on the bus of unit 0 and on the same interrupt line. */
static int
sja1000(void)
{
	static const mk_u32 ids[] = {
		0, 0x7FF, 0x2A5, CAN_ID_EXTENDED, CAN_ID_EXTENDED | 0x1FFFFFFF,
		CAN_ID_EXTENDED | 0x0ABCDEF5
	};
	unsigned i, len, n = 0;
	frame_t f, g;
	int u;

	if (mk_gio_size(0) == CAN_FRAME_SIZE) {
		client[0] = 1;
		client[1] = 2;
		client[2] = 0;
	}
	if (!card[1] || card[0]->irq != card[1]->irq || mk_gio_units() != 3 ||
	    mk_gio_size(client[0]) != CAN_FD_FRAME_SIZE ||
	    mk_gio_size(client[1]) != CAN_FD_FRAME_SIZE ||
	    mk_gio_size(client[2]) != CAN_FRAME_SIZE)
		return mk_fail("ctucan and SJA1000: %d units", mk_gio_units());
	if (start(0, 500000, 2000000, 0, 0, 0) != UDI_OK ||
	    start(1, 500000, 2000000, 0, 0, 0) != UDI_OK ||
	    start(2, 500000, 0, 0, 0, 0) != UDI_OK)
		return mk_fail("ctucan and SJA1000: START");
	mk_pass("ctucan and SJA1000 on one bus and one interrupt line");
	/* QEMU's SJA1000 loses its place in its receive buffer when a remote
	 * request asks for data. So it only gets requests of length 0. */
	for (i = 0; i < 6; i++)
		for (u = 0; u < 4; u += 2)
			for (len = 0; len <= 8; len++, n += 2)
				if (!pass_on("SJA1000", u, ids[i], len, 0, n) ||
				    !pass_on("SJA1000", u, ids[i] | CAN_ID_REMOTE,
					     u == 0 ? 0 : len, 0, 0))
					return 0;
	if (!quiet("SJA1000", 1))
		return 0;
	mk_pass("ctucan and SJA1000 exchange %u frames", n);
	if (send(2, frame(&f, 1, 8, CAN_FLAG_FD, 0)) != UDI_STAT_NOT_SUPPORTED ||
	    send(0, &f) != UDI_OK || send(0, frame(&g, 2, 8, 0, 0)) != UDI_OK ||
	    !expect("FD to SJA1000", 2, &g) || !quiet("FD to SJA1000", 2))
		return mk_fail("ctucan and SJA1000: an FD frame");
	mk_pass("ctucan FD frames do not reach the SJA1000");
	if (!streams(4, 2))
		return 0;
	/* the other driver on the interrupt line goes on */
	if (!mk_unbind("udi_ctucan", MS) || send(2, frame(&f, 3, 1, 0, 0)) != UDI_OK ||
	    !mk_unbind("udi_sja1000", MS) || mk_bound("giomap") != 0)
		return mk_fail("ctucan and SJA1000: unbind");
	return mk_pass("ctucan and SJA1000 unbound");
}

static void
test(void)
{
	int u;

	mk_udi_report();
	if (memcmp(mk_variant(), "sja1000", 8) == 0) {
		card[0] = mk_pci_by_id(0x1760, 0xff00, 0);
		card[1] = mk_pci_by_id(0x10e8, 0x8406, 0);
		(void)sja1000();
		return;
	}
	card[0] = mk_pci_by_id(0x1760, 0xff00, 0);
	card[1] = mk_pci_by_id(0x1760, 0xff00, 1);
	for (u = 0; u < UNITS && mk_gio_size(u) == CAN_FD_FRAME_SIZE; u++)
		;
	if (!card[0] || !card[1] || mk_gio_units() != UNITS || u != UNITS) {
		mk_fail("ctucan: %d units", mk_gio_units());
		return;
	}
	mk_pass("ctucan: two cards with two controllers each");
	(void)(timing() && refusals() && all_start() && classic() && fd() && separate() &&
	       streams(UNITS, 1) && hidden() && own_ack() && filter() && no_fd() &&
	       listen_only() && overrun() && timeout() && stopping() && no_interrupt() && absent() && unbind() && from_outside() &&
	       last_unbind());
}

MK_GROUP = { .name = "ctucan", .test = test };
