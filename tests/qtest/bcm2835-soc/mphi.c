/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_mphi */
#include "soc.h"
#include "../udi_bcm2835_mphi/swirq_gio.h"
#include "mk_gio.h"

#define SET	0x1f0
#define CLR	0x1f4

#define MPHI_AT(name_, base_, size_, ...) { .name = name_, .compatible = { "brcm,bcm2835-mphi" }, \
	.regs = { { .base = (base_) + MPHI, .size = size_, .widths = 4 } }, .irqs = { __VA_ARGS__ } }
const struct qt_device
mphi_old = MPHI_AT("mphi", OLD, 0x1000, QT_LINE(0)),
mphi_new = MPHI_AT("mphi", NEW, 0x1000, QT_LINE(0)),
mphi_short = MPHI_AT("short", NEW, 0x1f4, QT_LINE(0)),
mphi_deaf = MPHI_AT("deaf", NEW, 0x1000, { .kind = QT_IRQ_NONE });

static unsigned long offset;	/* interrupts before the driver was bound again */

static unsigned raise(uint32_t signals)
{
	uint8_t b[4];

	set_word(b, 0, signals);
	return mk_gio(0, SWIRQ_GIO_OP_RAISE, 0, b, 4, 100);
}

/* The signals since the last call. The number of interrupts must be the host's. */
static uint32_t seen(void)
{
	uint8_t b[8] = { 0 };

	if (mk_gio(0, SWIRQ_GIO_OP_READ, 0, b, 8, 100) != UDI_OK || word(b, 1) != qt_interrupts("mphi") - offset) {
		qt_log("READ: %x, %u interrupts", word(b, 0), word(b, 1));
		return ONES;
	}
	return word(b, 0);
}

static void ready(void)
{
	if (qt_bound("bcm2835_mphi") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(mk_gio_size(0) == 16, "the driver and a client are bound, 16 signals");
	offset = qt_interrupts("mphi");
}

void mphi_run(void)
{
	unsigned i, good = 0, events, code;
	unsigned long before;

	ready();
	qt_check(!qt_interrupts(NULL) && !REG(SET) && !qt_line_level(0) && seen() == 0, "nothing is raised at first");
	for (i = 0; i < 16; i++) {
		events = mk_gio_events(0, NULL);
		good += raise(1u << i) == UDI_OK && QT_WAIT(mk_gio_events(0, NULL) == events + 1, 10) &&
			mk_gio_events(0, &code) == events + 1 && code == (i ^ (qt_fault("other-signal") && i == 9)) &&
			seen() == 1u << i && !REG(SET) && !qt_line_level(0);
	}
	qt_check(good == 16 && qt_interrupts(NULL) == 16, "%u of 16 signals give an interrupt and an event each", good);
	events = mk_gio_events(0, NULL);
	before = qt_interrupts(NULL);
	qt_check(raise(0x8421) == UDI_OK && QT_WAIT(mk_gio_events(0, NULL) == events + 4, 10) && seen() == 0x8421 &&
		 qt_interrupts(NULL) == before + 1, "4 at once give one interrupt and 4 events");

	/* From the other side of the register */
	events = mk_gio_events(0, NULL);
	POKE(SET, 0x0300);
	qt_check(QT_WAIT(mk_gio_events(0, &code) == events + 2, 10) && code == 9 && seen() == 0x0300 && !REG(SET),
		 "so do those that somebody else raises");
	POKE(SET, 0x40000);
	qt_run(100);
	qt_check(!REG(SET) && !qt_line_level(0) && mk_gio_events(0, NULL) == events + 2 && seen() == 0,
		 "a bit above the signals is taken away and not reported");

	/* The driver raises while the interrupt is held back: the bits are in
	 * the register, and the line is up. */
	qt_hold_interrupts(true);
	events = mk_gio_events(0, NULL);
	qt_check(raise(1) == UDI_OK && raise(4) == UDI_OK && raise(4) == UDI_OK && REG(SET) == 5 && REG(CLR) == 5 &&
		 qt_line_level(0), "the register has %x and the line is up", REG(SET));
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_events(0, NULL) == events + 2, 10) && seen() == 5 && !REG(SET), "3 raised in time are 2 signals");
	qt_unbind("bcm2835_mphi");
}

void mphi_errors(void)
{
	uint8_t b[12];
	unsigned st, i, good, events, code;

	ready();
	qt_check(raise(0) == UDI_STAT_NOT_UNDERSTOOD && raise(0x10000) == UDI_STAT_NOT_UNDERSTOOD &&
		 raise(ONES) == UDI_STAT_NOT_UNDERSTOOD, "no signal, or one that does not exist");
	set_word(b, 0, 1);
	qt_check(mk_gio(0, SWIRQ_GIO_OP_RAISE, 0, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SWIRQ_GIO_OP_RAISE, 1, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SWIRQ_GIO_OP_RAISE, 1ul << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SWIRQ_GIO_OP_RAISE, 0, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SWIRQ_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_WRITE, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "other sizes, offsets and operations");
	qt_check(!qt_interrupts(NULL) && !REG(SET), "none of them raises anything");
	qt_inject("mphi", 0, SET, ONES, 1);
	st = raise(1);
	qt_check(st == UDI_STAT_HW_PROBLEM && !REG(SET) && !qt_injections_left(), "registers that are gone: status %u", st);

	/* Shared lines */
	qt_inject("mphi", 0, SET, 0, 1);
	POKE(SET, 2);
	qt_run(100);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && seen() == 2, "an interrupt of another device is not claimed");
	qt_inject("mphi", 0, SET, ONES, 1);
	POKE(SET, 8);
	qt_run(100);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && seen() == 8, "nor is one while the registers are gone");
	/* A bit that comes while the first is taken */
	events = mk_gio_events(0, NULL);
	qt_inject("mphi", 0, SET, 0x10, 1);
	POKE(SET, 0x30);
	qt_check(QT_WAIT(mk_gio_events(0, &code) == events + 2, 10) && code == 5 && seen() == 0x30 && !REG(SET),
		 "a signal that comes in the meantime is not lost");

	/* Unbind with an interrupt that has not been served, and with requests. */
	qt_hold_interrupts(true);
	raise(0x100);
	for (i = 0; i < 4; i++)
		mk_gio_start(0, (int)i, SWIRQ_GIO_OP_RAISE, 0, b, 4);
	qt_unbind_start("bcm2835_mphi");
	qt_check(QT_WAIT(qt_unbound(), 100), "unbind with an interrupt outstanding");
	for (i = 0, good = 0; i < 4; i++)
		good += mk_gio_done(0, (int)i, &st, NULL) && (st == UDI_OK || st == UDI_STAT_TERMINATED);
	qt_check(good == 4, "%u of 4 requests have ended", good);
	qt_hold_interrupts(false);

	qt_rescan();
	ready();
	qt_check(seen() == 0 && !REG(SET), "the next client does not see the old signals");
	qt_check(raise(0x80) == UDI_OK && QT_WAIT(seen() == 0x80, 10), "bound again, it works");

	qt_unbind("bcm2835_mphi");
	qt_inject("mphi", 0, SET, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_mphi") && !qt_injections_left(), "no registers: not bound");
	qt_inject("mphi", 0, CLR, 0, 2);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_mphi") && !qt_injections_left() && !REG(SET), "bits that do not stay: not bound");
}

void mphi_choice(void)
{
	qt_check(qt_bound("bcm2835_mphi") == 1 && mk_gio_units() == 1, "too few registers and no interrupt are refused");
	qt_check(raise(0x4000) == UDI_OK && QT_WAIT(seen() == 0x4000, 10), "the right one works");
}
