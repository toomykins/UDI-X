/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PC speaker through udi_pcspk and the shared GIO client. wave_check.py
 * compares the sound with the same score. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "pcspk_gio.h"

#define PORT	0x61
#define COUNTER	0x42
#define CONTROL	0x43
#define ON	0x03		/* gate and speaker */
#define OUTPUT	0x20
#define NOWHERE	0x2E0		/* no device answers here */
#define SCRATCH1 0x2FF		/* scratch registers of two serial ports */
#define SCRATCH2 0x3EF
#define OTHERS	0x0C		/* bits of port 0x61 that the driver must keep */

#define MS	2000UL
#define GAP	60		/* ms of silence between the segments */

static unsigned long
tone(unsigned mhz, unsigned ms)
{
	return mhz | (unsigned long)ms << 32;
}

static unsigned
play(unsigned mhz, unsigned ms)
{
	return mk_gio(0, PCSPK_OP_TONE, tone(mhz, ms), 0, 0, ms + MS);
}

static int
ended(int slot, unsigned want)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	while (!mk_gio_done(0, slot, &st, 0)) {
		if (mk_ticks > end)
			return mk_fail("no answer to request %d", slot);
		mk_udi_run(1);
	}
	return st == want || mk_fail("request %d: status %x, not %x", slot, st, want);
}

/* The 8254's status byte: mode, access, output and null count of a channel. */
static unsigned
status(int channel)
{
	mk_outb(CONTROL, (mk_u8)(0xE0 | 2 << channel));
	return mk_inb((mk_u16)(0x40 + channel)) & 0x3F;
}

static int
silent(void)
{
	return (mk_inb(PORT) & ON) == 0;
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
melody(void)
{
	static const struct { unsigned mhz, ms; } note[] = {
		{ 440000, 300 }, { 100000, 400 }, { 1000000, 200 }, { 18207, 500 },
		{ 4000000, 150 }, { 15000000, 100 }
	};
	unsigned k, st;
	mk_u64 start, took;

	for (k = 0; k < sizeof note / sizeof note[0]; k++) {
		start = mk_ticks;
		st = play(note[k].mhz, note[k].ms);
		took = mk_ticks - start;
		if (st != UDI_OK || !silent())
			return mk_fail("%u mHz: status %x, port %02x", note[k].mhz, st,
				       mk_inb(PORT));
		if (took < note[k].ms || took > note[k].ms + 5)
			return mk_fail("%u mHz: %lu ms, not %u", note[k].mhz, took, note[k].ms);
		if (play(0, GAP) != UDI_OK || !silent())
			return mk_fail("rest after %u mHz", note[k].mhz);
	}
	return mk_pass("%u tones and rests, each as long as asked", k);
}

/* A tone without a time. The timer's output shows its frequency. */
static int
steady(void)
{
	unsigned edges = 0;
	mk_u64 end;
	mk_u8 last, now;

	if (play(500000, 0) != UDI_OK)
		return mk_fail("steady tone refused");
	mk_udi_run(20);
	if ((mk_inb(PORT) & ON) != ON || status(2) != 0x36 || status(0) != 0x34)
		return mk_fail("steady: port %02x, channel 2 %02x, channel 0 %02x",
			       mk_inb(PORT), status(2), status(0));
	last = mk_inb(PORT) & OUTPUT;
	for (end = mk_ticks + 200; mk_ticks < end; last = now) {
		now = mk_inb(PORT) & OUTPUT;
		edges += now != last;
	}
	if (edges < 198 || edges > 202)		/* two in each of 100 periods */
		return mk_fail("steady: %u edges in 200 ms, not 200", edges);
	if (play(0, 0) != UDI_OK || !silent())
		return mk_fail("steady: does not stop");
	mk_udi_run(GAP);
	return mk_pass("500 Hz until told otherwise, %u edges in 200 ms at port 61", edges);
}

static int
replaced(void)
{
	if (mk_gio_start(0, 1, PCSPK_OP_TONE, tone(700000, 10000), 0, 0) != 0)
		return mk_fail("long tone not sent");
	mk_udi_run(100);
	if (mk_gio_start(0, 2, PCSPK_OP_TONE, tone(1400000, 100), 0, 0) != 0)
		return mk_fail("second tone not sent");
	if (!ended(1, UDI_STAT_ABORTED) || !ended(2, UDI_OK) || !silent())
		return 0;
	mk_udi_run(GAP);
	if (mk_gio_start(0, 1, PCSPK_OP_TONE, tone(700000, 10000), 0, 0) != 0)
		return mk_fail("long tone not sent");
	mk_udi_run(80);
	if (play(0, 0) != UDI_OK || !ended(1, UDI_STAT_ABORTED) || !silent())
		return mk_fail("a request for silence does not end a tone");
	mk_udi_run(GAP);
	return mk_pass("a new request ends a tone of 10 s");
}

static int
refusals(void)
{
	static mk_u8 data[4];
	static const struct { unsigned op, mhz, len, want; } bad[] = {
		{ PCSPK_OP_TONE, PCSPK_FREQ_MIN - 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ PCSPK_OP_TONE, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ PCSPK_OP_TONE, PCSPK_FREQ_MAX + 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ PCSPK_OP_TONE, 0xFFFFFFFF, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ PCSPK_OP_TONE | UDI_GIO_DIR_WRITE, 440000, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 1, 440000, 0, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_READ, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, 4, UDI_STAT_NOT_SUPPORTED }
	};
	unsigned k, st;

	/* none of them may disturb a tone */
	if (mk_gio_start(0, 1, PCSPK_OP_TONE, tone(880000, 250), 0, 0) != 0)
		return mk_fail("tone not sent");
	mk_udi_run(50);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].mhz, data, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	if ((mk_inb(PORT) & ON) != ON || !ended(1, UDI_OK))
		return mk_fail("a refused request ended a tone");
	mk_udi_run(GAP);
	return mk_pass("%u bad requests refused during a tone", k);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st;
	mk_u64 before;

	if (mk_gio_start(0, 1, PCSPK_OP_TONE, tone(300000, 60000), 0, 0) != 0)
		return mk_fail("last tone not sent");
	mk_udi_run(150);
	if ((mk_inb(PORT) & ON) != ON)
		return mk_fail("last tone does not sound");
	if (!mk_unbind("udi_pcspk", MS))
		return mk_fail("unbind did not finish");
	if (!mk_gio_done(0, 1, &st, 0) || st != UDI_STAT_TERMINATED)
		return mk_fail("unbind: status %x", st);
	before = mk_ticks;
	mk_udi_run(100);
	if (!silent() || mk_bound("udi_pcspk") || mk_udi_heap_used() >= heap ||
	    status(0) != 0x34 || mk_ticks - before < 100)
		return mk_fail("unbind: port %02x, %d bound, heap %lu -> %lu, channel 0 %02x",
			       mk_inb(PORT), mk_bound("udi_pcspk"), heap, mk_udi_heap_used(),
			       status(0));
	return mk_pass("unbound during a tone, which was terminated, speaker off");
}

/* Two devices that keep the bits of the port, one without the rest of the
 * path to channel 2 and one without a timer. */
static void
refused(void)
{
	if (mk_bound("udi_pcspk") != 0 || mk_gio_units() != 0)
		mk_fail("%d speakers, %d units", mk_bound("udi_pcspk"), mk_gio_units());
	else if ((mk_inb(SCRATCH1) | mk_inb(SCRATCH2)) != OTHERS || status(2) != 0x36)
		mk_fail("refused: ports %02x and %02x, channel 2 %02x", mk_inb(SCRATCH1),
			mk_inb(SCRATCH2), status(2));
	else
		mk_pass("no speaker without its timer, gate closed, other bits kept");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_variant()[0] == 'r') {
		refused();
		return;
	}
	if (mk_bound("udi_pcspk") != 1 || mk_gio_units() != 1 || mk_gio_size(0) != 0) {
		mk_fail("%d speakers, %d units", mk_bound("udi_pcspk"), mk_gio_units());
		return;
	}
	if (!silent())
		mk_fail("the speaker is on after the bind");
	else
		mk_pass("one speaker found, silent, and one refused where there is none");
	(void)(melody() && steady() && replaced() && refusals() && unbind());
}

/* There is nothing at the ports of the second. */
static const mk_isa_dev_t speaker[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0800, .reg = { { PORT, 1, 0 }, { COUNTER, 2, 0 } } },
	{ .vendor = MK_ISA_VENDOR, .device = 0x0800,
	  .reg = { { NOWHERE, 1, 0 }, { NOWHERE + 2, 2, 0 } } }
}, bad[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0800,
	  .reg = { { SCRATCH1, 1, 0 }, { COUNTER, 2, 0 } } },
	{ .vendor = MK_ISA_VENDOR, .device = 0x0800,
	  .reg = { { SCRATCH2, 1, 0 }, { NOWHERE + 2, 2, 0 } } }
};

static void
setup(void)
{
	const mk_isa_dev_t *d = mk_variant()[0] == 'r' ? bad : speaker;

	if (d == bad) {
		mk_outb(SCRATCH1, OTHERS | ON);
		mk_outb(SCRATCH2, OTHERS | ON);
	}
	mk_isa_add(&d[0]);
	mk_isa_add(&d[1]);
}

MK_GROUP = { .name = "pcspk", .test = test, .setup = setup };
