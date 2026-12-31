/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The AdLib card through udi_opl2 and the shared GIO client. wave_check.py
 * compares the sound with the same score. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "opl2_gio.h"

#define MS	2000UL
#define GAP	100		/* ms of silence between the segments */
#define RELEASE	700		/* the time that the slow release takes */

/* Modulator and carrier for 20, 40, 60, 80, E0, then C0. The carrier starts
 * and ends at once and holds its level. The modulator is not heard. */
#define PATCH(level, wave) \
	{ 0x21, 0x21, 0x3F, level, 0x00, 0xF0, 0x0F, 0x0F, 0, wave, 0x01 }
static mk_u8 sine[] = PATCH(0, 0);
static mk_u8 soft[] = PATCH(16, 0);		/* 12 dB less */
static mk_u8 chord[] = PATCH(24, 0);		/* 18 dB less */
static mk_u8 half[] = PATCH(0, 1);		/* the upper half of a sine */
/* The modulator, at twice the pitch, changes the carrier's phase. */
static mk_u8 fm[] = { 0x22, 0x21, 0x18, 0x00, 0xF0, 0xF0, 0x0F, 0x0F, 0, 0, 0x00 };
/* The release takes a while. */
static mk_u8 bell[] = { 0x21, 0x21, 0x3F, 0x00, 0x00, 0xF0, 0x0F, 0x07, 0, 0, 0x01 };

static unsigned
note(unsigned op, unsigned voice, unsigned mhz)
{
	return mk_gio(0, op, mhz | (unsigned long)voice << 32, 0, 0, MS);
}

static unsigned
patch(unsigned voice, mk_u8 *p)
{
	return mk_gio(0, OPL2_OP_PATCH, (unsigned long)voice << 32, p, OPL2_PATCH_SIZE, MS);
}

/* One note with a patch, and silence after it. */
static int
play(unsigned voice, mk_u8 *p, unsigned mhz, unsigned ms)
{
	unsigned a = patch(voice, p), b = note(OPL2_OP_NOTE_ON, voice, mhz), c;

	mk_udi_run(ms);
	c = note(OPL2_OP_NOTE_OFF, voice, 0);
	mk_udi_run(GAP);
	return (a == UDI_OK && b == UDI_OK && c == UDI_OK) ||
	       mk_fail("%u mHz on voice %u: status %x, %x, %x", mhz, voice, a, b, c);
}

static int
ended(int slot, unsigned *status)
{
	mk_u64 end = mk_ticks + MS;

	while (!mk_gio_done(0, slot, status, 0)) {
		if (mk_ticks > end)
			return mk_fail("no answer to request %d", slot);
		mk_udi_run(1);
	}
	return 1;
}

/* ---- the checks, in order ------------------------------------------------------ */

/* Every block, every voice, and both limits. */
static int
pitches(void)
{
	static const unsigned mhz[] = {
		440000, 10000, 27500, 55000, 110000, 261626, 1000000, 3000000, OPL2_FREQ_MAX
	};
	unsigned k;

	for (k = 0; k < OPL2_VOICES; k++)
		if (!play(k, sine, mhz[k], 300))
			return 0;
	return mk_pass("%u notes, one on each voice", k);
}

static int
rest(void)
{
	mk_udi_run(RELEASE);
	return 1;
}

static int
timbres(void)
{
	return play(0, soft, 440000, 200) && play(1, half, 440000, 200) &&
	       play(5, fm, 440000, 200) && play(8, bell, 440000, 200) && rest() &&
	       mk_pass("four other patches");
}

static int
together(void)
{
	static mk_u8 attack[] = { 0x23, 0x21, 0x63, 0xF0, 0x83, 0x0F, 0xC0, 0x01 };
	unsigned k, bad = 0;

	for (k = 0; k < OPL2_VOICES; k++)
		bad += patch(k, chord) != UDI_OK;
	for (k = 0; k < OPL2_VOICES; k++)
		bad += note(OPL2_OP_NOTE_ON, k, 200000 + 100000 * k) != UDI_OK;
	mk_udi_run(300);
	if (bad != 0 || mk_gio(0, OPL2_OP_RESET, 0, 0, 0, MS) != UDI_OK)
		return mk_fail("chord: %u requests failed", bad);
	mk_udi_run(GAP);
	/* The patches are gone: without an attack this must not be heard. */
	if (note(OPL2_OP_NOTE_ON, 0, 440000) != UDI_OK)
		return mk_fail("note after the reset");
	mk_udi_run(50);
	if (note(OPL2_OP_NOTE_OFF, 0, 0) != UDI_OK)
		return mk_fail("note after the reset");
	/* With one it is, but at the lowest level, which the reset has set. */
	if (mk_gio(0, OPL2_OP_REGS, 0, attack, sizeof attack, MS) != UDI_OK ||
	    note(OPL2_OP_NOTE_ON, 0, 440000) != UDI_OK)
		return mk_fail("quiet note after the reset");
	mk_udi_run(200);
	if (note(OPL2_OP_NOTE_OFF, 0, 0) != UDI_OK)
		return mk_fail("quiet note after the reset");
	mk_udi_run(GAP);
	return mk_pass("nine voices at once, ended by a reset");
}

/* The same registers by hand. NOTE_OFF has to keep the pitch that REGS set:
 * the slow release would betray a change. */
static int
registers(void)
{
	static mk_u8 regs[] = {
		0x23, 0x21, 0x43, 0x00, 0x63, 0xF0, 0x83, 0x07, 0xE3, 0x00, 0xC0, 0x01,
		0xA0, 0x44, 0xB0, 0x32		/* block 4, 580: 439.95 Hz */
	};
	static mk_u8 many[2 * OPL2_REGS_MAX];
	unsigned k;

	for (k = 0; k < sizeof many; k += 2) {	/* 64 values for one register */
		many[k] = 0x48;
		many[k + 1] = (mk_u8)(k / 2);
	}
	if (mk_gio(0, OPL2_OP_REGS, 0, many, sizeof many, MS) != UDI_OK ||
	    mk_gio(0, OPL2_OP_REGS, 0, regs, sizeof regs, MS) != UDI_OK)
		return mk_fail("registers refused");
	mk_udi_run(200);
	if (note(OPL2_OP_NOTE_OFF, 0, 0) != UDI_OK)
		return mk_fail("note off after registers");
	return rest() && mk_pass("a note by register values");
}

static int
refusals(void)
{
	static const struct { unsigned op, voice, mhz, len, want; } bad[] = {
		{ OPL2_OP_NOTE_ON, 9, 440000, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_NOTE_ON, 0xFFFFFFFF, 440000, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_NOTE_ON, 0, OPL2_FREQ_MIN - 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_NOTE_ON, 0, OPL2_FREQ_MAX + 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_NOTE_OFF, 9, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_PATCH, 9, 0, OPL2_PATCH_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_PATCH, 0, 0, OPL2_PATCH_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_PATCH, 0, 0, OPL2_PATCH_SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_REGS, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_REGS, 0, 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ OPL2_OP_REGS, 0, 0, 2 * OPL2_REGS_MAX + 2, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	/* the timers, test bits, and holes in the register map */
	static const mk_u8 reg[][2] = {
		{ 0x00, 0 }, { 0x01, 0x21 }, { 0x02, 0 }, { 0x03, 0 }, { 0x04, 0x80 },
		{ 0x05, 0 }, { 0x26, 0 }, { 0x36, 0 }, { 0x5F, 0 }, { 0x96, 0 }, { 0xA9, 0 },
		{ 0xB9, 0 }, { 0xBC, 0 }, { 0xC9, 0 }, { 0xD0, 0 }, { 0xF6, 0 }, { 0xFF, 0 }
	};
	static mk_u8 data[2 * OPL2_REGS_MAX + 2];
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].mhz | (unsigned long)bad[k].voice << 32, data,
			    bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	for (k = 0; k < sizeof reg / sizeof reg[0]; k++) {
		data[0] = 0xB0;			/* the good one must not be used */
		data[1] = 0x32;
		data[2] = reg[k][0];
		data[3] = reg[k][1];
		st = mk_gio(0, OPL2_OP_REGS, 0, data, 4, MS);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("register %02x: status %x", reg[k][0], st);
	}
	mk_udi_run(GAP);
	return mk_pass("bad voices, frequencies, sizes and %u registers refused, silently", k);
}

/* More requests at once than the driver takes. Loading registers takes 1.8 ms. */
static int
queue(void)
{
	static mk_u8 regs[2 * OPL2_REGS_MAX];
	unsigned st, k, ok = 0, busy = 0;

	for (k = 0; k < sizeof regs; k += 2)
		regs[k] = 0x48;
	for (k = 0; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(0, (int)k, OPL2_OP_REGS, 0, regs, sizeof regs) != 0)
			return mk_fail("queue: request %u not sent", k);
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		if (!ended((int)k, &st))
			return 0;
		ok += st == UDI_OK;
		busy += st == UDI_STAT_BUSY;
	}
	if (ok + busy != MK_GIO_SLOTS || ok < 9)	/* one in progress, 8 wait */
		return mk_fail("queue: %u done, %u refused", ok, busy);
	return mk_pass("%u requests at once: %u done, %u refused", k, ok, busy);
}

static int
unbind(void)
{
	static mk_u8 regs[2 * OPL2_REGS_MAX];
	unsigned long heap = mk_udi_heap_used();
	unsigned st, k, cut = 0;

	for (k = 0; k < sizeof regs; k += 2)
		regs[k] = 0x48;
	if (patch(3, sine) != UDI_OK || note(OPL2_OP_NOTE_ON, 3, 660000) != UDI_OK)
		return mk_fail("last note");
	mk_udi_run(200);
	for (k = 0; k < 9; k++)
		if (mk_gio_start(0, (int)k, OPL2_OP_REGS, 0, regs, sizeof regs) != 0)
			return mk_fail("unbind: request %u not sent", k);
	if (!mk_unbind("udi_opl2", MS))
		return mk_fail("unbind did not finish");
	for (k = 0; k < 9; k++) {
		if (!ended((int)k, &st))
			return 0;
		if (st != UDI_OK && st != UDI_STAT_TERMINATED)
			return mk_fail("unbind: request %u: status %x", k, st);
		cut += st == UDI_STAT_TERMINATED;
	}
	mk_udi_run(300);			/* the file has to end with silence */
	if (mk_bound("udi_opl2") || mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("unbind: %d bound, heap %lu -> %lu", mk_bound("udi_opl2"), heap,
			       mk_udi_heap_used());
	mk_printf("adlib: %u of 9 requests terminated\n", cut);
	return mk_pass("unbound with a note sounding");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_bound("udi_opl2") != 1 || mk_gio_units() != 1 || mk_gio_size(0) != 0) {
		mk_fail("%d synthesizers, %d units", mk_bound("udi_opl2"), mk_gio_units());
		return;
	}
	mk_pass("one synthesizer found, and one refused where there is none");
	(void)(pitches() && timbres() && together() && registers() && refusals() && queue() && unbind());
}

/* The usual address, and one with nothing behind it. In the "moved" boot the
 * card's second one, which is 8 above its base, and QEMU's default for that. */
static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0xB005, .reg = { { 0x388, 2, 0 } } },
	{ .vendor = MK_ISA_VENDOR, .device = 0xB005, .reg = { { 0x2E0, 2, 0 } } },
}, moved[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0xB005, .reg = { { 0x248, 2, 0 } } },
	{ .vendor = MK_ISA_VENDOR, .device = 0xB005, .reg = { { 0x228, 2, 0 } } },
};

static void
setup(void)
{
	const mk_isa_dev_t *d = mk_variant()[0] != 0 ? moved : isa;

	mk_isa_add(&d[0]);
	mk_isa_add(&d[1]);
}

MK_GROUP = { .name = "adlib", .test = test, .setup = setup };
