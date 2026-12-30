/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's multitouch screen through udi_vioinput. drive.py moves the fingers
 * and answers each request with the batches that the client should have seen,
 * written like this:
 *
 *	0:id=5 0:tip=1 0:x=100 0:y=200+ 1:x=7.
 *
 * is a frame of two batches. The number before the colon is the slot. A batch
 * ends with "+" if it has UDI_X_INPUT_MORE, else with ".", and starts with
 * "!" if it has UDI_X_INPUT_DROPPED. */
#include <stdarg.h>
#include "group.h"
#include "mk_udi.h"
#include "mtmap.h"

#define MS	5000UL
#define DROPPED	0x01			/* UDI_X_INPUT_* batch flags */
#define MORE	0x04
#define ABS	0x02			/* event flag */
#define NOT_SUPPORTED 1			/* UDI_STAT_NOT_SUPPORTED */

static char want[4096], got[4096];
static unsigned got_len;
static unsigned want_batches, next_seq;
static const mk_pci_dev_t *dev;

static void
add(const char *fmt, ...)
{
	unsigned long room = sizeof got - got_len;
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = mk_vsnprintf(got + got_len, room, fmt, ap);
	va_end(ap);
	got_len += (unsigned long)n < room ? (unsigned)n : (unsigned)room - 1;
}

static void
add_event(const struct mt_event *e)
{
	const char *name = 0;
	unsigned flags = 0;

	if (e->page == 0x01 && (e->usage == 0x30 || e->usage == 0x31)) {
		name = e->usage == 0x30 ? "x" : "y";
		flags = ABS;
	} else if (e->page == 0x0D && e->usage == 0x51)
		name = "id";
	else if (e->page == 0x0D && e->usage == 0x42)
		name = "tip";
	else if (e->page == 0x09)
		name = "button";
	if (!name || e->flags != flags)
		add("%u:<%x/%x flags %x>=%d", e->slot, e->page, e->usage, e->flags, e->value);
	else if (e->page == 0x09)
		add("%u:button%u=%d", e->slot, e->usage, e->value);
	else
		add("%u:%s=%d", e->slot, name, e->value);
}

/* All batches since the last mt_clear, as text. */
static void
render(void)
{
	const struct mt_batch *b;
	unsigned i, k;

	got_len = 0;
	got[0] = 0;
	for (i = 0; i < mt_batches(); i++) {
		b = mt_batch(i);
		if (!b) {
			add("too many batches");
			return;
		}
		if (i)
			add(" ");
		if (b->flags & DROPPED)
			add("!");
		if (b->flags & ~(unsigned)(DROPPED | MORE))
			add("<flags %x>", b->flags);
		/* one number per frame, however many batches it takes */
		if (b->seq != (next_seq & 0xFFFF))
			add("<frame %u, not %u>", b->seq, next_seq & 0xFFFF);
		for (k = 0; k < b->count; k++) {
			if (k)
				add(" ");
			add_event(&b->ev[k]);
		}
		add(b->flags & MORE ? "+" : ".");
		if (!(b->flags & MORE))
			next_seq = b->seq + 1;
	}
}

static int enough(void) { return mt_batches() >= want_batches; }

/* The host has injected everything before it answered. Wait for what it
 * expects, then a little for what it does not. */
static int
compare(const char *what)
{
	unsigned i, n;

	for (want_batches = 0, i = 0; want[i]; i++)
		want_batches += want[i] == '.' || want[i] == '+';
	(void)mk_wait(enough, MS);
	mk_udi_run(5);
	render();
	n = mt_batches();
	mt_clear();
	for (i = 0; want[i] && want[i] == got[i]; i++)
		;
	if (want[i] == got[i])
		return 1;
	mk_printf("touch %s: %u batches, expected %u\n", what, n, want_batches);
	i = i > 20 ? i - 20 : 0;
	mk_printf("touch %s: expected \"%s\"\n", what, want + i);
	return mk_fail("touch %s: at character %u \"%s\"", what, i, got + i);
}

static void
name_step(char *buf, unsigned long size, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)mk_vsnprintf(buf, size, fmt, ap);
	va_end(ap);
}

/* One report for each request. The driver may merge reports that come faster
 * than the client reads them. */
static int
reports(const char *what, unsigned n)
{
	char step[40];
	unsigned i, events = 0, k;

	for (i = 0; i < n; i++) {
		name_step(step, sizeof step, "%s %u", what, i);
		if (!mk_host(step, want, sizeof want) || !compare(step))
			return 0;
		for (k = 0; got[k]; k++)
			events += got[k] == '=';
	}
	return mk_pass("touch %s: %u reports, %u events as expected", what, n, events);
}

/* The client keeps the driver's four control blocks while reports arrive. */
static int
slow_client(const char *what, unsigned held)
{
	mt_hold(1);
	if (!mk_host(what, want, sizeof want))
		return 0;
	mk_udi_run(50);
	if (mt_held() != held || mt_batches() != held)
		return mk_fail("touch %s: %u batches of %u before the client goes on", what,
			       mt_held(), held);
	mt_hold(0);
	return compare(what) && mk_pass("touch %s: %u batches, %u of them held", what,
					want_batches, held);
}

static int answered(void) { return mt_leds_status() != -1; }
static int unbinding(void) { return mt_unbinding(); }

static int
attached(void)
{
	const struct mt_info *in = mt_bound();

	if (!in)
		return mk_fail("touch: no client is bound");
	/* touch only, a direct surface, a virtual bus */
	if (in->kinds != 0x10 || in->contacts != 11 || in->buttons != 5 || in->leds != 0 ||
	    in->props != 1 || in->bus != 8 || in->vendor != 0x0627 || in->product != 3 ||
	    in->version != 1 || in->events != 4)
		return mk_fail("touch: kinds %x, %u contacts, %u buttons, leds %x, props %x, "
			       "bus %u, %04x:%04x version %u, %u events", in->kinds,
			       in->contacts, in->buttons, in->leds, in->props, in->bus,
			       in->vendor, in->product, in->version, in->events);
	return mk_pass("touch screen with %u contacts and %u buttons", in->contacts, in->buttons);
}

static int
leds(void)
{
	if (!mt_set_leds(1) || !mk_wait(answered, MS) || mt_leds_status() != NOT_SUPPORTED)
		return mk_fail("touch LEDs: status %d", mt_leds_status());
	return mk_pass("touch LEDs refused, as there are none");
}

/* Two fingers are down and the client has two event control blocks. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	mt_hold(1);
	if (!mk_host("before unbind", want, sizeof want))
		return 0;
	mk_udi_run(50);
	if (mt_held() != 2)
		return mk_fail("touch unbind: %u events held", mt_held());
	if (!mk_unbind_start("vioinput") || !mk_wait(unbinding, MS))
		return mk_fail("touch unbind did not start");
	mk_udi_run(100);
	if (mk_unbind_done() || !mt_bound())
		return mk_fail("touch unbind did not wait for the client's events");
	mt_hold(0);
	if (!mk_wait(mk_unbind_done, MS))
		return mk_fail("touch unbind did not finish");
	if (mk_bound("vioinput") || mk_bound("mtmap") || mk_udi_heap_used() + 4096 > heap)
		return mk_fail("touch unbind: %d bound, heap %lu -> %lu", mk_bound("vioinput"),
			       heap, mk_udi_heap_used());
	mt_clear();
	if (!mk_host("after unbind", want, sizeof want))
		return 0;
	mk_udi_run(50);
	if (mt_batches())
		return mk_fail("touch unbind: %u batches afterwards", mt_batches());
	return mk_pass("touch unbound with two fingers down and two events with the client");
}

static void
test(void)
{
	mk_u64 irqs;

	mk_udi_report();
	dev = mk_pci_by_id(0x1af4, 0x1052, 0);
	if (!dev) {
		mk_fail("touch: no device");
		return;
	}
	irqs = mk_irq_count(dev->irq);
	if (!(attached() &&
	      reports("finger", 7) &&		/* one, as a screen sends it */
	      reports("hand", 6) &&		/* all slots, frames of 1 to 3 batches */
	      reports("buttons", 4) &&
	      reports("bad", 9) &&		/* slots, ids and positions out of range */
	      reports("flood", 2) &&		/* a report that the device drops */
	      reports("random", 60)))
		return;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (!irqs) {
		mk_fail("touch: no interrupt on line %d", dev->irq);
		return;
	}
	mk_pass("touch interrupts: %lu on line %d", irqs, dev->irq);
	(void)(slow_client("late", 4) &&	/* the fifth report only waits */
	       slow_client("merged", 4) &&	/* the sixth finds it waiting */
	       slow_client("undone", 4) &&	/* the rest of a frame disappears */
	       leds() && unbind());
}

MK_GROUP = { .name = "viomultitouch", .test = test };
