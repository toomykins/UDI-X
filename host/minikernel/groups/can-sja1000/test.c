/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* CAN controllers on two cards through udi_sja1000 and the shared GIO client.
 * QEMU's can-bus objects connect them. Some checks go to a controller's ports
 * behind the driver's back, and drive.py reads one from the host. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "can_gio.h"

#define MS	5000UL
#define EXT	CAN_ID_EXTENDED
#define RTR	CAN_ID_REMOTE
#define QUEUE	8		/* requests of a kind that the driver keeps */
#define RING	32		/* frames it keeps */

/* SJA1000 registers */
#define MOD	0
#define CMR	1
#define SR	2
#define IER	4
#define FRAME	16

typedef struct {
	const mk_pci_dev_t *card;
	unsigned bar, step;	/* of the controller's registers */
	int bus;		/* the CAN bus */
	int kvaser;		/* interrupts go through a PCI bridge chip */
} unit_t;
static unit_t unit[MK_GIO_UNITS];
static int units;

typedef mk_u8 rec_t[CAN_FRAME_SIZE];

/* ---- helpers -------------------------------------------------------------------- */

static mk_u8
peek(int u, unsigned reg)
{
	return mk_inb((mk_u16)(unit[u].card->bar[unit[u].bar].base + reg * unit[u].step));
}

static void
poke(int u, unsigned reg, unsigned v)
{
	mk_outb((mk_u16)(unit[u].card->bar[unit[u].bar].base + reg * unit[u].step), (mk_u8)v);
}

/* Clear and set bits of the PCI command register. */
static void
command(int u, mk_u32 clear, mk_u32 set)
{
	mk_u32 bdf = unit[u].card->bdf;

	mk_pci_write(bdf, 4, 2, (mk_pci_read(bdf, 4, 2) & ~clear) | set);
}
#define INTX_OFF	0x400U
#define IO_ON		0x1U

/* Kvaser's bridge: interrupt control and status */
static mk_u16
intcsr(int u)
{
	return (mk_u16)(unit[u].card->bar[0].base + 0x38);
}
#define INTCSR_ENABLE	0x2000U

/* Stop a card's interrupts where the driver does it too. The driver then takes
 * no interrupt of another card on the same line for its own. */
static void
interrupts(int u, int on)
{
	if (!unit[u].kvaser)
		command(u, INTX_OFF, on ? 0 : INTX_OFF);
	else if (on)
		mk_outl(intcsr(u), mk_inl(intcsr(u)) | INTCSR_ENABLE);
	else
		mk_outl(intcsr(u), mk_inl(intcsr(u)) & ~INTCSR_ENABLE);
}

static void
put32(mk_u8 *b, mk_u32 v)
{
	int i;

	for (i = 0; i < 4; i++)
		b[i] = (mk_u8)(v >> 8 * i);
}

static mk_u32
get32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static void
frame(mk_u8 *rec, unsigned long id, unsigned len, mk_u32 seed)
{
	unsigned i;

	memset(rec, 0, CAN_FRAME_SIZE);
	put32(rec, (mk_u32)id);
	rec[CAN_F_LEN] = (mk_u8)len;
	if (!(id & RTR))
		for (i = 0; i < len; i++)
			rec[CAN_F_DATA + i] = mk_pattern(seed, i);
}

static unsigned
start(int u, unsigned long rate, unsigned mode, unsigned long id, unsigned long mask)
{
	mk_u8 s[CAN_START_SIZE];

	put32(s + CAN_S_BITRATE, (mk_u32)rate);
	put32(s + CAN_S_DATA_BITRATE, 0);
	put32(s + CAN_S_MODE, mode);
	put32(s + CAN_S_FILTER_ID, (mk_u32)id);
	put32(s + CAN_S_FILTER_MASK, (mk_u32)mask);
	return mk_gio(u, CAN_OP_START, 0, s, sizeof s, MS);
}

static unsigned stop(int u) { return mk_gio(u, CAN_OP_STOP, 0, 0, 0, MS); }

static unsigned
write(int u, const mk_u8 *rec)
{
	return mk_gio(u, UDI_GIO_OP_WRITE, 0, (void *)rec, CAN_FRAME_SIZE, MS);
}

/* One field of the status. */
static mk_u32
status(int u, unsigned field)
{
	mk_u8 s[CAN_STATUS_SIZE];
	unsigned st = mk_gio(u, CAN_OP_STATUS, 0, s, sizeof s, MS);

	if (st != UDI_OK) {
		mk_fail("can status of %d: %x", u, st);
		return 0xFFFFFFFF;
	}
	return get32(s + field);
}

/* Every controller on its bus, with nothing received yet. */
static int
fresh(const char *what)
{
	unsigned a, b;
	int u;

	for (u = 0; u < units; u++) {
		a = stop(u);
		b = start(u, 500000, 0, 0, 0);
		if (a != UDI_OK || b != UDI_OK)
			return mk_fail("can %s: stop %d: %x, start: %x", what, u, a, b);
	}
	return 1;
}

/* The next frame that u has received must be rec. */
static int
expect(int u, const mk_u8 *rec, const char *what, int k)
{
	rec_t got;
	unsigned st;

	/* No status() before this: it makes the driver look at the controller
	 * and would hide a lost interrupt. */
	st = mk_gio(u, UDI_GIO_OP_READ, 0, got, sizeof got, 1000);
	if (st == MK_GIO_TIMEOUT)
		return mk_fail("can %s: frame %d did not arrive", what, k);
	if (st != UDI_OK)
		return mk_fail("can %s: frame %d: read status %x", what, k, st);
	if (memcmp(got, rec, sizeof got) != 0)
		return mk_fail("can %s: frame %d: %x len %u data %02x.., not %x len %u data %02x..",
			       what, k, get32(got), got[4], got[8], get32(rec), rec[4], rec[8]);
	return 1;
}

static int
send(int u, const mk_u8 *rec, const char *what, int k)
{
	unsigned st = write(u, rec);

	return st == UDI_OK || mk_fail("can %s: frame %d: write status %x", what, k, st);
}

/* 1 once the request in a slot was answered. */
static int
answered(int u, int slot, unsigned *st)
{
	mk_u64 end = mk_ticks + MS;

	while (!mk_gio_done(u, slot, st, 0)) {
		if (mk_ticks > end)
			return 0;
		mk_udi_run(1);
	}
	return 1;
}

/* A unit on the other card and the same bus as unit 0. */
static int
peer(void)
{
	int u;

	for (u = 1; u < units; u++)
		if (unit[u].card != unit[0].card && unit[u].bus == unit[0].bus)
			return u;
	return 1;
}

/* ---- the checks, in order ---------------------------------------------------------- */

static int
topology(void)
{
	static const struct { mk_u16 vendor, device; mk_u8 n, bar, step; } kind[] = {
		{ 0x10e8, 0x8406, 1, 1, 1 },
		{ 0x13fe, 0xc002, 2, 0, 1 },
		{ 0x13fe, 0xc302, 2, 0, 4 }
	};
	int mixed = udi_strcmp(mk_variant(), "mixed") == 0;
	int k, n, c, u;

	for (k = 0; k < 3; k++)
		for (n = 0; n < 2; n++) {
			const mk_pci_dev_t *d = mk_pci_by_id(kind[k].vendor, kind[k].device, n);

			for (c = 0; d && c < kind[k].n; c++) {
				if (units == MK_GIO_UNITS)
					return mk_fail("can: too many controllers");
				unit[units].card = d;
				unit[units].bar = kind[k].bar + c;
				unit[units].step = kind[k].step;
				unit[units].kvaser = k == 0;
				unit[units++].bus = mixed ? 0 : c;
			}
		}
	if (units < 2 || mk_gio_units() != units)
		return mk_fail("can: %d units of %d controllers", mk_gio_units(), units);

	/* Each unit is the controller that this test takes it for. */
	for (u = 0; u < units; u++) {
		if (mk_gio_size(u) != CAN_FRAME_SIZE || peek(u, MOD) != 1 ||
		    status(u, CAN_T_STATE) != CAN_STATE_STOPPED)
			return mk_fail("can: unit %d: size %lu, mode %02x", u, mk_gio_size(u),
				       peek(u, MOD));
		if (start(u, 500000, 0, 0, 0) != UDI_OK)
			return mk_fail("can: unit %d does not start", u);
		for (c = 0; c < units; c++)
			if (peek(c, MOD) != (c == u ? 8 : 1))
				return mk_fail("can: unit %d started, controller %d in mode %02x",
					       u, c, peek(c, MOD));
		if (status(u, CAN_T_STATE) != CAN_STATE_ACTIVE || stop(u) != UDI_OK ||
		    peek(u, MOD) != 1 || peek(u, IER) != 0)
			return mk_fail("can: unit %d does not stop, mode %02x", u, peek(u, MOD));
	}
	return mk_pass("can: %d controllers start and stop", units);
}

static int
refusals(void)
{
	static const struct {
		mk_u8 op, len, at, value;	/* data_buf[at] = value */
		unsigned want;
	} bad[] = {
		{ UDI_GIO_OP_WRITE, 15, 0, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 17, 0, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, CAN_FD_FRAME_SIZE, 5, CAN_FLAG_FD, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 16, CAN_F_LEN, 9, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 16, CAN_F_FLAGS, CAN_FLAG_FD, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 16, CAN_F_RESERVED, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 16, 1, 0x08, UDI_STAT_NOT_UNDERSTOOD },	/* ID 0x800 */
		{ UDI_GIO_OP_WRITE, 16, 3, 0xA0, UDI_STAT_NOT_UNDERSTOOD },	/* bit 29 */
		{ UDI_GIO_OP_READ, 15, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ CAN_OP_START, 19, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ CAN_OP_START, 20, 0, 0, UDI_STAT_INVALID_STATE },	/* is on */
		{ CAN_OP_STATUS, 31, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_CUSTOM + 3, 0, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	static const mk_u32 rates[] = { 0, 1000001, 2000000, 499999, 300000, 1000, 0x80000000 };
	static mk_u8 buf[CAN_FD_FRAME_SIZE];
	rec_t rec;
	unsigned k, st;

	frame(rec, 1, 1, 1);
	st = write(0, rec);
	if (st != UDI_STAT_INVALID_STATE)
		return mk_fail("can refusals: write while stopped: %x", st);
	for (k = 0; k < sizeof rates / sizeof rates[0]; k++)
		if ((st = start(0, rates[k], 0, 0, 0)) != UDI_STAT_NOT_SUPPORTED)
			return mk_fail("can refusals: %u bit/s: %x", rates[k], st);
	if ((st = start(0, 500000, 2, 0, 0)) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("can refusals: mode 2: %x", st);
	memset(buf, 0, sizeof buf);
	put32(buf, 500000);
	put32(buf + CAN_S_DATA_BITRATE, 2000000);
	st = mk_gio(0, CAN_OP_START, 0, buf, CAN_START_SIZE, MS);
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("can refusals: FD bit rate: %x", st);

	if ((st = start(0, 500000, CAN_MODE_LISTEN_ONLY, 0, 0)) != UDI_OK || peek(0, MOD) != 0x0A)
		return mk_fail("can refusals: listen only: %x, mode %02x", st, peek(0, MOD));
	if ((st = write(0, rec)) != UDI_STAT_INVALID_STATE)
		return mk_fail("can refusals: write in listen-only mode: %x", st);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		if (k == 0 && !fresh("refusals"))
			return 0;
		memset(buf, 0, sizeof buf);
		buf[bad[k].at] = bad[k].value;
		st = mk_gio(0, bad[k].op, 0, buf, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("can refusals: %u: %x, not %x", k, st, bad[k].want);
	}
	if (status(0, CAN_T_SENT) != 0)
		return mk_fail("can refusals: something was sent");
	return mk_pass("can: bad frames, settings and operations refused");
}

/* Every unit sends each kind of frame. All others on its bus receive it, and
 * nobody else does. */
static int
frames(void)
{
	static const struct { mk_u32 id; mk_u8 len; } kind[] = {
		{ 0x000, 0 }, { 0x7FF, 8 }, { 0x001, 1 }, { 0x400, 2 }, { 0x2AA, 3 },
		{ 0x555, 4 }, { 0x123, 5 }, { 0x321, 6 }, { 0x456, 7 },
		{ EXT | 0, 0 }, { EXT | 0x1FFFFFFF, 8 }, { EXT | 1, 1 },
		{ EXT | 0x10000000, 7 }, { EXT | 0x0AAAAAAA, 3 }, { EXT | 0x15555555, 6 },
		{ EXT | 0x7FF, 4 }, { RTR | 0x2AA, 0 }, { RTR | EXT | 0x0AAAAAAA, 0 }
	};
	enum { N = sizeof kind / sizeof kind[0] };
	static char what[] = "frames: 0 to 0";
	mk_u64 before = 0, after = 0;
	mk_u32 n[MK_GIO_UNITS] = { 0 }, got;
	rec_t rec;
	int a, b, k;

	for (b = 0; b < units; b++)
		before += mk_irq_count(unit[b].card->irq);
	for (a = 0; a < units; a++)
		for (k = 0; k < N; k++) {
			frame(rec, kind[k].id, kind[k].len, (mk_u32)(100 * a + k));
			what[8] = (char)('0' + a);
			if (!send(a, rec, what, k))
				return 0;
			for (b = 0; b < units; b++) {
				if (b == a || unit[b].bus != unit[a].bus)
					continue;
				what[13] = (char)('0' + b);
				n[b]++;
				if (!expect(b, rec, what, k))
					return 0;
			}
		}
	for (b = 0; b < units; b++) {
		after += mk_irq_count(unit[b].card->irq);
		got = status(b, CAN_T_RECEIVED);
		if (got != n[b] || status(b, CAN_T_SENT) != N)
			return mk_fail("can frames: unit %d has %u of %u frames", b, got, n[b]);
	}
	if (after == before)
		return mk_fail("can frames: no interrupts");
	return mk_pass("can frames: %d kinds from each of %d controllers, %lu interrupts",
		       N, units, after - before);
}

/* A controller without its driver, against hand-made register contents. */
static int
wire(void)
{
	static const mk_u8 tx[2][13] = {
		{ 0x02, 0xF7, 0x20, 0xCA, 0xFE },			/* 0x7B9 */
		{ 0x83, 0x0F, 0x1E, 0x2D, 0x38, 0x0A, 0x0B, 0x0C }	/* 0x01E3C5A7 */
	};
	static const rec_t want[2] = {
		{ 0xB9, 0x07, 0, 0x00, 2, 0, 0, 0, 0xCA, 0xFE },
		{ 0xA7, 0xC5, 0xE3, 0x81, 3, 0, 0, 0, 0x0A, 0x0B, 0x0C }
	};
	static const rec_t out[2] = {
		{ 0xA5, 0x02, 0, 0x00, 3, 0, 0, 0, 0x11, 0x22, 0x33 },
		{ 0x78, 0x56, 0x34, 0x92, 8, 0, 0, 0,
		  0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF }
	};
	int b = peer(), k;
	unsigned i, port = (unsigned)unit[b].card->bar[unit[b].bar].base;
	char line[64];
	mk_u32 before;

	if (!fresh("wire") || stop(b) != UDI_OK)
		return mk_fail("can wire: cannot stop %d", b);
	before = status(b, CAN_T_RECEIVED);
	poke(b, MOD, 0x08);
	for (k = 0; k < 2; k++) {
		if (!send(0, out[k], "wire", k))
			return 0;
		udi_snprintf(line, sizeof line, "%s frame at port %x step %u",
			    k ? "extended" : "standard", port, unit[b].step);
		if (!mk_host(line, 0, 0))
			return 0;
		if (k == 0)
			poke(b, CMR, 0x04);	/* release it */
	}
	mk_pass("can wire: two frames in the receive buffer as the data sheet has them");
	for (k = 0; k < 2; k++) {
		for (i = 0; i < 13; i++)
			poke(b, FRAME + i, tx[k][i]);
		poke(b, CMR, 0x01);
		if (!expect(0, want[k], "wire in", k))
			return 0;
	}
	poke(b, MOD, 0x01);
	/* The extended frame is still in the FIFO. START has to drop it. */
	if (!(peek(b, SR) & 1) || start(b, 500000, 0, 0, 0) != UDI_OK || (peek(b, SR) & 1) ||
	    status(b, CAN_T_RECEIVED) != before)
		return mk_fail("can wire: the old frame was not dropped");
	return mk_pass("can wire: two hand-made frames received, an old one dropped");
}

/* More frames than the driver keeps. */
static int
burst(void)
{
	int b = peer(), k;
	mk_u32 received, dropped;
	rec_t rec;

	if (!fresh("burst"))
		return 0;
	received = status(b, CAN_T_RECEIVED);
	dropped = status(b, CAN_T_DROPPED);
	for (k = 0; k < RING + 8; k++) {
		frame(rec, EXT | (mk_u32)k, 8, (mk_u32)k);
		if (!send(0, rec, "burst", k))
			return 0;
	}
	received = status(b, CAN_T_RECEIVED) - received;
	dropped = status(b, CAN_T_DROPPED) - dropped;
	if (received != RING || dropped != 8)
		return mk_fail("can burst: %u received, %u dropped", received, dropped);
	for (k = 0; k < RING; k++) {
		frame(rec, EXT | (mk_u32)k, 8, (mk_u32)k);
		if (!expect(b, rec, "burst", k))
			return 0;
	}
	return mk_pass("can burst: %d frames in order, %u more counted as dropped", RING, dropped);
}

/* Without interrupts nothing arrives and the controller's FIFO overflows: 64
 * bytes for frames of 11 bytes. */
static int
overrun(void)
{
	int b = peer(), k;
	mk_u32 before;
	rec_t rec, got;
	unsigned st;

	if (!fresh("overrun"))
		return 0;
	before = status(b, CAN_T_OVERRUNS);
	interrupts(b, 0);
	if (mk_gio_start(b, 1, UDI_GIO_OP_READ, 0, got, sizeof got) != 0)
		return mk_fail("can overrun: read not sent");
	for (k = 0; k < 8; k++) {
		frame(rec, 0x100 + (mk_u32)k, 8, (mk_u32)k);
		if (!send(0, rec, "overrun", k))
			return 0;
	}
	mk_udi_run(100);
	if (mk_gio_done(b, 1, &st, 0))
		return mk_fail("can overrun: a frame arrived without an interrupt");
	if ((peek(b, SR) & 3) != 3)
		return mk_fail("can overrun: status register %02x", peek(b, SR));
	interrupts(b, 1);
	frame(rec, 0x100, 8, 0);
	if (!answered(b, 1, &st) || st != UDI_OK || memcmp(got, rec, sizeof got) != 0)
		return mk_fail("can overrun: first frame: status %x", st);
	for (k = 1; k < 5; k++) {
		frame(rec, 0x100 + (mk_u32)k, 8, (mk_u32)k);
		if (!expect(b, rec, "overrun", k))
			return 0;
	}
	frame(rec, 0x200, 8, 50);
	if (!send(0, rec, "overrun", 8) || !expect(b, rec, "overrun", 8))
		return 0;
	if (status(b, CAN_T_OVERRUNS) != before + 1)
		return mk_fail("can overrun: %u counted", status(b, CAN_T_OVERRUNS) - before);
	return mk_pass("can overrun: 5 of 8 frames survive without interrupts, 1 overrun counted");
}

static int
filter(void)
{
	static const mk_u32 id[] = {
		0x11F, 0x120, 0x130, EXT | 0x120, RTR | 0x125, 0x12F,
		EXT | 0x1ABB0001, EXT | 0x1ABC1234, 0x6BC
	};
	static const struct { mk_u32 id, mask; mk_u8 a, b; } f[] = {
		{ 0x120, EXT | RTR | 0x7F0, 1, 5 },
		{ EXT | 0x1ABC0000, EXT | 0x1FFF0000, 7, 7 }
	};
	int b = peer(), j, k;
	mk_u32 before;
	rec_t rec;

	for (j = 0; j < 2; j++) {
		if (!fresh("filter"))
			return 0;
		if (stop(b) != UDI_OK || start(b, 500000, 0, f[j].id, f[j].mask) != UDI_OK)
			return mk_fail("can filter: %d does not start", b);
		before = status(b, CAN_T_RECEIVED);
		for (k = 0; k < 9; k++) {
			frame(rec, id[k], 0, 0);
			if (!send(0, rec, "filter", k))
				return 0;
		}
		for (k = 0; k < 9; k++) {
			frame(rec, id[k], 0, 0);
			if ((k == f[j].a || k == f[j].b) && !expect(b, rec, "filter", k))
				return 0;
		}
		before = status(b, CAN_T_RECEIVED) - before;
		if (before != (f[j].a == f[j].b ? 1U : 2U))
			return mk_fail("can filter: %u frames passed filter %d", before, j);
	}
	return mk_pass("can filter: only the frames asked for");
}

/* QEMU connects both controllers of a card to its interrupt without an OR
 * gate: stopping one withdraws the other's interrupt. The frame must not be
 * lost for that. */
static int
withdrawn(void)
{
	int b = peer(), s = b;
	rec_t rec;

	while (--s >= 0 && unit[s].card != unit[b].card)
		;
	if (s < 0)
		for (s = b + 1; s < units && unit[s].card != unit[b].card; s++)
			;
	if (s == units)
		return 1;			/* one controller per card */
	if (!fresh("line"))
		return 0;
	frame(rec, 0x99, 8, 9);
	interrupts(b, 0);
	if (!send(0, rec, "line", 0) || stop(s) != UDI_OK)
		return mk_fail("can line: cannot stop %d", s);
	interrupts(b, 1);
	return expect(b, rec, "line", 0) &&
	       mk_pass("can line: a frame whose interrupt controller %d withdrew", s);
}

/* With its interrupts off the first frame waits for the driver's timer. */
static int
no_interrupt(void)
{
	mk_u64 begin = mk_ticks;
	int b = peer();
	rec_t rec;

	if (!fresh("timer"))
		return 0;
	frame(rec, 0x77, 7, 7);
	interrupts(0, 0);
	begin = mk_ticks;
	if (!send(0, rec, "timer", 0))
		return 0;
	begin = mk_ticks - begin;
	interrupts(0, 1);
	if (begin < 400 || begin > 2000)
		return mk_fail("can timer: a frame without its interrupt took %lu ms", begin);
	return expect(b, rec, "timer", 0) &&
	       mk_pass("can timer: a frame is sent without its interrupt");
}

/* The driver keeps QUEUE requests of each kind and one frame in the
 * controller. The next one is refused. */
static int
queue(void)
{
	static rec_t in[QUEUE + 1], out[QUEUE + 2];
	int b = peer(), k;
	unsigned st;

	if (!fresh("queue"))
		return 0;
	for (k = 0; k <= QUEUE; k++)
		if (mk_gio_start(b, k, UDI_GIO_OP_READ, 0, in[k], sizeof in[k]) != 0)
			return mk_fail("can queue: read %d not sent", k);
	interrupts(0, 0);		/* the first frame stays */
	for (k = 0; k < QUEUE + 2; k++) {
		/* Sending takes no time in QEMU, so all nine have to fit into
		 * the receiver's 64 bytes: 7 each. */
		frame(out[k], 0x300 + (mk_u32)k, 4, (mk_u32)k);
		if (mk_gio_start(0, k, UDI_GIO_OP_WRITE, 0, out[k], sizeof out[k]) != 0)
			return mk_fail("can queue: write %d not sent", k);
	}
	mk_udi_run(50);
	interrupts(0, 1);
	for (k = 0; k < QUEUE + 2; k++) {
		if (!answered(0, k, &st))
			return mk_fail("can queue: no answer to write %d", k);
		if (st != (k <= QUEUE ? UDI_OK : UDI_STAT_BUSY))
			return mk_fail("can queue: write %d: %x", k, st);
	}
	for (k = 0; k <= QUEUE; k++) {
		if (!answered(b, k, &st))
			return mk_fail("can queue: no answer to read %d", k);
		if (st != (k < QUEUE ? UDI_OK : UDI_STAT_BUSY))
			return mk_fail("can queue: read %d: %x", k, st);
		if (k < QUEUE && memcmp(in[k], out[k], sizeof in[k]) != 0)
			return mk_fail("can queue: read %d has frame %x", k, get32(in[k]));
	}
	return expect(b, out[QUEUE], "queue", QUEUE) &&
	       mk_pass("can queue: %d frames in order, one more refused", QUEUE + 1);
}

static int
stopped(void)
{
	static const mk_u32 rate[] = { 1000000, 800000, 125000, 10000 };
	int b = peer(), k;
	mk_u32 before;
	rec_t rec, got;
	unsigned st;

	if (!fresh("stop"))
		return 0;
	before = status(b, CAN_T_RECEIVED);
	if (mk_gio_start(b, 1, UDI_GIO_OP_READ, 0, got, sizeof got) != 0 || stop(b) != UDI_OK)
		return mk_fail("can stop: cannot stop %d", b);
	frame(rec, 0x5, 1, 5);
	if (!send(0, rec, "stop", 0))
		return 0;
	if (mk_gio_done(b, 1, &st, 0) || status(b, CAN_T_RECEIVED) != before)
		return mk_fail("can stop: a stopped controller receives");
	/* the bus timing is checked in the log */
	for (k = 0; k < 4; k++)
		if (stop(0) != UDI_OK || start(0, rate[k], 0, 0, 0) != UDI_OK)
			return mk_fail("can stop: no start at %u bit/s", rate[k]);
	if (start(b, 500000, 0, 0, 0) != UDI_OK)
		return mk_fail("can stop: no start");
	frame(rec, 0x6, 2, 6);
	if (!send(0, rec, "stop", 1))
		return 0;
	if (!answered(b, 1, &st) || st != UDI_OK || memcmp(got, rec, sizeof got) != 0)
		return mk_fail("can stop: the waiting read did not get the frame");
	return mk_pass("can stop: deaf while stopped, a waiting read survives");
}

/* The card stops answering, then a controller loses its settings. */
static int
faults(void)
{
	int b = peer();
	rec_t rec;
	unsigned st, st2;
	mk_u32 state;

	if (!fresh("fault"))
		return 0;
	frame(rec, 0x10, 2, 10);
	command(0, IO_ON, 0);
	st = write(0, rec);
	state = status(0, CAN_T_STATE);
	st2 = stop(0);
	command(0, 0, IO_ON);
	if (st != UDI_STAT_HW_PROBLEM || state != CAN_STATE_FAULT || st2 != UDI_STAT_HW_PROBLEM)
		return mk_fail("can fault: dead card: write %x, state %u, stop %x", st, state, st2);
	if ((st = write(0, rec)) != UDI_STAT_HW_PROBLEM)
		return mk_fail("can fault: write before the restart: %x", st);
	if (!fresh("fault") || !send(0, rec, "fault", 0) || !expect(b, rec, "fault", 0))
		return 0;
	mk_pass("can fault: a dead card is noticed and comes back");

	/* This time the card has lost its interrupt enable as well. */
	poke(0, MOD, 0x01);
	interrupts(0, 0);
	st = write(0, rec);
	state = status(0, CAN_T_STATE);
	if (st != UDI_STAT_HW_PROBLEM || state != CAN_STATE_FAULT)
		return mk_fail("can fault: controller in reset: write %x, state %u", st, state);
	if (!fresh("fault") || !send(0, rec, "fault", 1) || !expect(b, rec, "fault", 1) ||
	    !send(b, rec, "fault", 2) || !expect(0, rec, "fault", 2))
		return 0;
	return mk_pass("can fault: a controller off the bus is noticed and comes back");
}

static int
unbind(void)
{
	static rec_t in[3], out[2];
	unsigned long heap;
	unsigned st;
	int quiet;
	int k, b = peer(), left = 0;

	if (!fresh("unbind"))
		return 0;
	heap = mk_udi_heap_used();
	interrupts(0, 0);
	for (k = 0; k < 3; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_READ, 0, in[k], sizeof in[k]) != 0)
			return mk_fail("can unbind: read %d not sent", k);
	for (k = 0; k < 2; k++) {
		frame(out[k], 0x20, 8, 20);
		if (mk_gio_start(0, 3 + k, UDI_GIO_OP_WRITE, 0, out[k], sizeof out[k]) != 0)
			return mk_fail("can unbind: write %d not sent", k);
	}
	mk_udi_run(20);
	if (!mk_unbind("udi_sja1000", MS))
		return mk_fail("can unbind did not finish");
	for (k = 0; k < 5; k++)
		if (!mk_gio_done(0, k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("can unbind: request %d: status %x", k, st);
	for (k = 0; k < units; k++)
		left += unit[k].card != unit[0].card;
	/* the gate as it was before the driver came */
	quiet = unit[0].kvaser ? !(mk_inl(intcsr(0)) & INTCSR_ENABLE) :
		!(mk_pci_read(unit[0].card->bdf, 4, 2) & INTX_OFF);
	if (peek(0, MOD) != 1 || peek(0, IER) != 0 || !quiet ||
	    mk_gio_units() != left || mk_bound("udi_sja1000") != 1 || mk_udi_heap_used() >= heap)
		return mk_fail("can unbind: mode %02x, %d units, heap %lu -> %lu", peek(0, MOD),
			       mk_gio_units(), heap, mk_udi_heap_used());

	/* The other card does not mind. */
	poke(0, MOD, 0x08);
	if (!send(b, out[0], "unbind", 0) || !(peek(0, SR) & 1))
		return mk_fail("can unbind: the other card does not send");
	poke(0, MOD, 0x01);
	if (!mk_unbind("udi_sja1000", MS) || mk_gio_units() != 0 || mk_bound("giomap") != 0 ||
	    peek(b, MOD) != 1)
		return mk_fail("can unbind: the second card: %d units, mode %02x",
			       mk_gio_units(), peek(b, MOD));
	return mk_pass("can unbind: 5 requests terminated, controllers off the bus");
}

static void
test(void)
{
	mk_udi_report();
	(void)(topology() && refusals() && frames() && wire() && burst() && overrun() &&
	       filter() && withdrawn() && no_interrupt() && queue() && stopped() && faults() && unbind());
}

MK_GROUP = { .name = "can-sja1000", .test = test };
