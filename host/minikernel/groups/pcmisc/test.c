/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The debug console, the debug exit device and system control port A through
 * udi_pcmisc and the shared GIO client. drive.py looks at QEMU's side. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "pcmisc_gio.h"
#include "syscon_power_gio.h"

#define MS	20000UL
#define LONG	65536UL
#define EXIT_CODE 42

static int console = -1, gate = -1, power[2] = { -1, -1 };
static mk_u8 out[LONG];

static int
variant_is(const char *name)
{
	return memcmp(mk_variant(), name, strlen(name) + 1) == 0;
}

static void
fill(mk_u8 *p, mk_u32 seed, unsigned long len)
{
	unsigned long i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, (unsigned)i);
}

/* Which unit is which: only the gate has a status, and only the console can
 * write. The two that end the machine are in the order of the table below. */
static int
find(void)
{
	mk_u8 b;
	int u, n = 0;

	for (u = 0; u < 4 && mk_gio_units() == 4; u++) {
		if (mk_gio(u, A20_GIO_OP_STATUS, 0, &b, 1, MS) == UDI_OK)
			gate = u;
		else if (mk_gio(u, UDI_GIO_OP_WRITE, 0, 0, 0, MS) == UDI_OK)
			console = u;
		else if (n < 2)
			power[n++] = u;
	}
	return (gate >= 0 && console >= 0 && n == 2) ||
	       mk_fail("pcmisc: %d units, not a console, a gate and two ends", mk_gio_units());
}

/* ---- the plain boot ------------------------------------------------------------ */

static int
writes(void)
{
	static const mk_u16 len[] = { 1, 511, 512, 513, 5000 };
	unsigned long at = 0;
	unsigned k, st, tries;

	/* All five are outstanding at once. Their bytes must not mix. */
	fill(out, 1, LONG);
	for (k = 0; k < 5; k++) {
		if (mk_gio_start(console, (int)k, UDI_GIO_OP_WRITE, 0, out + at, len[k]) != 0)
			return mk_fail("pcmisc: write %u not sent", k);
		at += len[k];
	}
	for (k = 0; k < 5; k++) {
		st = 0xEE;
		for (tries = 0; !mk_gio_done(console, (int)k, &st, 0) && tries < 5000; tries++)
			mk_udi_run(1);
		if (st != UDI_OK)
			return mk_fail("pcmisc: write %u: status %x", k, st);
	}
	return mk_host("console 6537", 0, 0);
}

static int
refusals(void)
{
	const struct { int unit; unsigned op; unsigned long at, len; unsigned want; } bad[] = {
		{ console, UDI_GIO_OP_WRITE, 1, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ console, UDI_GIO_OP_WRITE, 1UL << 32, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ console, UDI_GIO_OP_READ, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ console, POWER_GIO_OP_OFF, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ gate, A20_GIO_OP_ENABLE, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ gate, A20_GIO_OP_STATUS, 0, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ gate, POWER_GIO_OP_RESET, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ power[0], POWER_GIO_OP_RESET, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ power[0], POWER_GIO_OP_OFF, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ power[0], POWER_GIO_OP_FAIL, PCMISC_EXIT_MAX + 1, 0, UDI_STAT_NOT_SUPPORTED },
		{ power[0], POWER_GIO_OP_FAIL, 0x10000, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ power[1], POWER_GIO_OP_OFF, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ power[1], POWER_GIO_OP_FAIL, 1, 0, UDI_STAT_NOT_SUPPORTED },
		{ power[1], POWER_GIO_OP_RESET, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ power[1], POWER_GIO_OP_RESET, 1UL << 32, 0, UDI_STAT_NOT_UNDERSTOOD }
	};
	unsigned k, st;
	mk_u8 b[4] = { 0 };

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(bad[k].unit, bad[k].op, bad[k].at, b, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pcmisc refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return 1;
}

/* This "exit device" lets the machine go on. */
static int
no_end(void)
{
	static const struct { mk_u16 op, code; } end[] = {
		{ POWER_GIO_OP_FAIL, EXIT_CODE }, { POWER_GIO_OP_OFF, 0 },
		{ POWER_GIO_OP_FAIL, PCMISC_EXIT_MAX }
	};
	unsigned k, st;
	mk_u64 start;

	for (k = 0; k < 3; k++) {
		start = mk_ticks;
		st = mk_gio(power[0], end[k].op, end[k].code, 0, 0, MS);
		if (st != UDI_STAT_NOT_RESPONDING || mk_ticks - start < 900)
			return mk_fail("pcmisc end %u: status %x after %lu ms", k, st,
				       (unsigned long)(mk_ticks - start));
	}
	return mk_host("exits 2a007f", 0, 0) && refusals() && mk_host("no more", 0, 0);
}

static int
a20(int want)
{
	mk_u8 b = 0xEE;
	unsigned st = mk_gio(gate, A20_GIO_OP_STATUS, 0, &b, 1, MS);

	return (st == UDI_OK && b == want) ||
	       mk_fail("pcmisc gate: status %x, level %x, not %d", st, b, want);
}

static int
address_line(void)
{
	unsigned st;

	/* The firmware has opened it. The host closes the gate and lets the
	 * keyboard controller open the line, while the guest stands still. */
	if (!a20(1) || !mk_host("close the gate", 0, 0) || !a20(0))
		return 0;
	st = mk_gio(gate, A20_GIO_OP_ENABLE, 0, 0, 0, MS);
	if (st != UDI_OK)
		return mk_fail("pcmisc gate: status %x", st);
	return a20(1) && mk_host("gate open", 0, 0);
}

static int console_done(void) { return mk_gio_done(console, 1, 0, 0); }

/* The second boot. Unbind with requests under way and waiting. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st[4] = { 0, 0, 0, 0 };
	mk_u64 start;
	int k;

	fill(out, 2, LONG);
	if (mk_gio_start(console, 1, UDI_GIO_OP_WRITE, 0, out, 1) != 0 ||
	    !mk_wait(console_done, 1000) ||
	    mk_gio_start(console, 0, UDI_GIO_OP_WRITE, 0, out + 1, LONG - 1) != 0 ||
	    mk_gio_start(console, 1, UDI_GIO_OP_WRITE, 0, out, 7) != 0 ||
	    mk_gio_start(power[0], 0, POWER_GIO_OP_FAIL, 5, 0, 0) != 0 ||
	    mk_gio_start(power[0], 1, POWER_GIO_OP_FAIL, 6, 0, 0) != 0)
		return mk_fail("pcmisc unbind: a request was not sent");
	mk_udi_run(10);
	start = mk_ticks;
	while (mk_bound("udi_pcmisc"))
		if (!mk_unbind("udi_pcmisc", MS))
			return mk_fail("pcmisc unbind did not finish");
	if (mk_ticks - start > 700)
		return mk_fail("pcmisc unbind took %lu ms", (unsigned long)(mk_ticks - start));
	for (k = 0; k < 4; k++)
		if (!mk_gio_done(k < 2 ? console : power[0], k & 1, &st[k], 0) ||
		    st[k] != UDI_STAT_TERMINATED)
			return mk_fail("pcmisc unbind: request %d: status %x", k, st[k]);
	if (mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("pcmisc unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_host("unbound", 0, 0) &&
	       mk_pass("unbound with a write and an end under way and two requests waiting");
}

static void
plain(void)
{
	char boot[8];

	if (!mk_host("boot", boot, sizeof boot))
		return;
	if (boot[0] == '1') {
		mk_pass("port 0x92 has reset the machine");
		if (!a20(1))		/* the firmware again */
			return;
		mk_pass("and everything is bound again");
		unbind();
		return;
	}
	mk_udi_report();
	if (writes() && no_end() && address_line() && mk_host("reset", 0, 0))
		mk_fail("reset: the machine still runs, status %x",
			mk_gio(power[1], POWER_GIO_OP_RESET, 0, 0, 0, MS));
}

/* ---- the other boots ------------------------------------------------------------- */

static void
really_exit(void)
{
	static const char text[] = "goodbye\n";

	mk_udi_report();
	if (!a20(1))
		return;
	mk_pass("port 0x92 of q35 answers");
	if (mk_gio(console, UDI_GIO_OP_WRITE, 0, (void *)text, sizeof text - 1, MS) != UDI_OK) {
		mk_fail("pcmisc: no write to the console at 0x403");
		return;
	}
	mk_pass("console at 0x403 written");
	if (mk_host("exit", 0, 0))
		mk_fail("exit: the machine still runs, status %x",
			mk_gio(power[0], POWER_GIO_OP_FAIL, EXIT_CODE, 0, 0, MS));
}

static void
test(void)
{
	if (variant_is("absent")) {
		mk_udi_report();
		if (mk_bound("udi_pcmisc") || mk_gio_units())
			mk_fail("pcmisc: bound without a device");
		else
			mk_pass("pcmisc: no device, no driver");
	} else if (find()) {
		if (variant_is("exit"))
			really_exit();
		else
			plain();
	}
}

/* The IDs are in the driver's udiprops.txt. */
static void
setup(void)
{
	static mk_isa_dev_t dev[] = {
		{ .vendor = MK_ISA_VENDOR, .device = 0xDEB0, .reg = { { 0xE9, 1, 0 } } },
		{ .vendor = MK_ISA_VENDOR, .device = 0xDEB1, .reg = { { 0x501, 1, 0 } } },
		{ .vendor = MK_ISA_VENDOR, .device = 0x0092, .reg = { { 0x92, 1, 0 } } }
	};
	int i;

	if (variant_is("exit"))
		dev[0].reg[0].base = 0x403;
	if (variant_is("absent"))
		dev[2].reg[0].base = 0x93;
	for (i = 0; i < 3; i++)
		mk_isa_add(&dev[i]);
}

MK_GROUP = { .name = "pcmisc", .test = test, .setup = setup };
