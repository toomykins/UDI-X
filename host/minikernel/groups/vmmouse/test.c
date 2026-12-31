/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's vmmouse through udi_vmmouse. drive.py moves the pointer and answers
 * each request with the batches that the client should have seen:
 *
 *	x=100 y=200 w=-1 b1=0 b2=1.
 *
 * is one batch with a position, a wheel step, button 1 released and button 2
 * pressed. "!" before it is UDI_X_INPUT_DROPPED, "?" UDI_X_INPUT_STATE_LOST. */
#include <stdarg.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_input.h"
#include "mtmap.h"

unsigned clock_power(const char *driver, int resume);	/* common/clock_power.c */

#define MS		5000UL
#define DROPPED		0x01		/* UDI_X_INPUT_* batch flags */
#define STATE_LOST	0x10
#define REL		1		/* and event flags */
#define ABS		2
#define NOT_SUPPORTED	1		/* UDI_STAT_NOT_SUPPORTED */
#define EVENTS		8		/* the driver's control blocks */
#define PIECE		64		/* packets at a time, as in drive.py */

/* ---- the device, behind the driver's back ---------------------------------- */

#define GET_DATA	39
#define GET_STATUS	40
#define CONTROL		41
#define DISABLE		0xF5
#define RELATIVE	0x4C455252
#define ABSOLUTE	0x53424152

static mk_u32
backdoor(mk_u32 command, mk_u32 arg)
{
	mk_u32 a = 0x564D5868, b = arg, c = command, d = 0x5658, s = 0, t = 0;

	__asm__ __volatile__("inl %%dx, %%eax" : "+a"(a), "+b"(b), "+c"(c), "+d"(d),
			     "+S"(s), "+D"(t) : : "memory");
	return a;
}

/* ---- the PS/2 mouse next to it ------------------------------------------------- */

static int ps2_x, ps2_y;
static unsigned ps2_others, ps2_lost;

static void
ps2_read(void)
{
	struct mk_input e;
	int rc;

	while ((rc = mk_input_read(&e)) > 0) {
		if (e.type != MK_REPORT)
			continue;
		if (e.page == 1 && e.usage == 0x30 && e.flags == MK_INPUT_REL)
			ps2_x += e.value;
		else if (e.page == 1 && e.usage == 0x31 && e.flags == MK_INPUT_REL)
			ps2_y += e.value;
		else
			ps2_others++;
	}
	ps2_lost += rc < 0;
}

/* ---- comparison ------------------------------------------------------------------ */

static char want[8192], got[8192];
static unsigned got_len, want_batches, next_seq;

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
	if (e->page == 1 && e->usage == 0x30 && e->flags == ABS && !e->slot)
		add("x=%d", e->value);
	else if (e->page == 1 && e->usage == 0x31 && e->flags == ABS && !e->slot)
		add("y=%d", e->value);
	else if (e->page == 1 && e->usage == 0x38 && e->flags == REL && !e->slot)
		add("w=%d", e->value);
	else if (e->page == 9 && !e->flags && !e->slot)
		add("b%u=%d", e->usage, e->value);
	else
		add("<%x/%x flags %x slot %u>=%d", e->page, e->usage, e->flags, e->slot,
		    e->value);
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
		if (!(b = mt_batch(i))) {
			add("too many batches");
			return;
		}
		if (i)
			add(" ");
		if (b->flags & DROPPED)
			add("!");
		if (b->flags & STATE_LOST)
			add("?");
		if (b->flags & ~(unsigned)(DROPPED | STATE_LOST))
			add("<flags %x>", b->flags);
		if (b->seq != (next_seq & 0xFFFF))	/* each batch is a frame */
			add("<frame %u, not %u>", b->seq, next_seq & 0xFFFF);
		next_seq = b->seq + 1;
		for (k = 0; k < b->count; k++) {
			if (k)
				add(" ");
			add_event(&b->ev[k]);
		}
		add(".");
	}
}

static int
enough(void)
{
	ps2_read();
	return mt_batches() >= want_batches;
}

/* The host has injected everything before it answered. Wait for what it
 * expects, then a little for what it does not. */
static int
compare(const char *what)
{
	unsigned i, n;

	for (want_batches = 0, i = 0; want[i]; i++)
		want_batches += want[i] == '.';
	(void)mk_wait(enough, MS);
	mk_udi_run(30);				/* three polls */
	ps2_read();
	render();
	n = mt_batches();
	mt_clear();
	for (i = 0; want[i] && want[i] == got[i]; i++)
		;
	if (want[i] == got[i])
		return 1;
	mk_printf("pointer %s: %u batches, expected %u\n", what, n, want_batches);
	i = i > 20 ? i - 20 : 0;
	mk_printf("pointer %s: expected \"%s\"\n", what, want + i);
	return mk_fail("pointer %s: at character %u \"%s\"", what, i, got + i);
}

static int
ask(const char *what)
{
	int ok = mk_host(what, want, sizeof want);

	ps2_read();
	return ok;
}

static int
reports(const char *what, unsigned n)
{
	char step[40], *p;
	const char *s;
	unsigned i, events = 0, k;

	for (i = 0; i < n; i++) {
		for (p = step, s = what; *s; )
			*p++ = *s++;
		*p++ = ' ';
		if (i >= 10)
			*p++ = (char)('0' + i / 10);
		*p++ = (char)('0' + i % 10);
		*p = 0;
		if (!ask(step) || !compare(step))
			return 0;
		for (k = 0; got[k]; k++)
			events += got[k] == '=';
	}
	return mk_pass("pointer %s: %u steps, %u events as expected", what, n, events);
}

/* Let the client keep all control blocks, so that the rest of the packets
 * stays in the device: `words` of them once the host has answered. */
static int all_held(void) { ps2_read(); return mt_held() == EVENTS; }

static int
fill(const char *first, const char *second, unsigned words)
{
	mk_u32 status;
	unsigned n;

	mt_hold(1);
	if (!ask(first))
		return 0;
	if (!mk_wait(all_held, MS))
		return mk_fail("pointer %s: only %u events held", first, mt_held());
	/* In pieces, as each packet also makes an event of the PS/2 mouse. The
	 * client for that has room for 128. */
	for (n = 0; n < words / 4; n += PIECE)
		if (!ask(second))
			return 0;
	mk_udi_run(50);
	ps2_read();
	status = backdoor(GET_STATUS, 0);
	if (mt_held() != EVENTS || mt_batches() != EVENTS || status != words)
		return mk_fail("pointer %s: %u batches, %u held, status %08x, not %x",
			       second, mt_batches(), mt_held(), status, words);
	return 1;
}

/* ---- the checks ---------------------------------------------------------------------- */

static int
attached(void)
{
	const struct mt_info *in = mt_bound();
	unsigned version = mk_variant()[0] ? 6 : 17;	/* as in run.sh */

	if (!in)
		return mk_fail("pointer: no client is bound");
	/* absolute with a wheel, on a legacy bus */
	if (in->kinds != 0x0C || in->contacts || in->buttons != 3 || in->leds || in->props ||
	    in->bus != 5 || in->vendor || in->product || in->version != version ||
	    in->events != EVENTS)
		return mk_fail("pointer: kinds %x, %u contacts, %u buttons, leds %x, props %x, "
			       "bus %u, %04x:%04x version %u, %u events", in->kinds,
			       in->contacts, in->buttons, in->leds, in->props, in->bus,
			       in->vendor, in->product, in->version, in->events);
	return mk_pass("absolute pointer with %u buttons, version %u", in->buttons, in->version);
}

/* A client that keeps its events loses none while the device has room. */
static int
slow_client(void)
{
	if (!fill("slow", "slower", 12 * 4))
		return 0;
	mt_hold(0);
	return ask("resumed") && compare("resumed") &&
	       mk_pass("pointer slow client: %u batches, none lost", want_batches);
}

/* When it has none, the gap is marked where it is. */
static int
overflow(void)
{
	if (!fill("full", "fuller", 256 * 4))
		return 0;
	mt_hold(0);
	return ask("overflowed") && compare("overflowed") &&
	       reports("after a gap", 1) &&
	       mk_pass("pointer recovered from an overflow");
}

/* Faults: one word less in the queue, and a device that is disabled while its
 * queue is full. Both times the driver has to begin anew. */
static int
out_of_step(void)
{
	if (!fill("shift", "shifted", 4 * 4))
		return 0;
	(void)backdoor(GET_DATA, 1);
	mt_hold(0);
	return ask("restarted") && compare("restarted") && reports("after a shift", 2) &&
	       mk_pass("pointer recovered from a queue out of step");
}

static int
disabled(void)
{
	if (!fill("stop", "stopped", 256 * 4))
		return 0;
	(void)backdoor(CONTROL, DISABLE);
	mt_hold(0);
	return ask("started") && compare("started") && reports("after a stop", 2) &&
	       mk_pass("pointer recovered from a disabled device");
}

/* Relative packets: buttons count, motion does not. */
static int
relative(void)
{
	(void)backdoor(CONTROL, RELATIVE);
	if (!ask("relative") || !compare("relative"))
		return 0;
	(void)backdoor(CONTROL, ABSOLUTE);
	return ask("absolute") && compare("absolute") &&
	       mk_pass("pointer ignores relative motion");
}

static int answered(void) { return mt_leds_status() != -1; }
static int unbinding(void) { return mt_unbinding(); }

static int
leds(void)
{
	if (!mt_set_leds(1) || !mk_wait(answered, MS) || mt_leds_status() != NOT_SUPPORTED)
		return mk_fail("pointer LEDs: status %d", mt_leds_status());
	return mk_pass("pointer LEDs refused, as there are none");
}

static int
suspend(void)
{
	unsigned st;

	if (!ask("before suspend") || !compare("before suspend"))
		return 0;
	if ((st = clock_power("udi_vmmouse", 0)) != 0)
		return mk_fail("pointer suspend: status %x", st);
	if (backdoor(GET_STATUS, 0) != 0xFFFF0000)
		return mk_fail("pointer suspend: the device is on");
	if (!ask("suspended") || !compare("suspended"))
		return 0;
	if ((st = clock_power("udi_vmmouse", 1)) != 0)
		return mk_fail("pointer resume: status %x", st);
	return ask("woken") && compare("woken") && reports("after resume", 2) &&
	       mk_pass("pointer suspended with a button down, and resumed");
}

/* Each packet for vmmouse makes the PS/2 mouse send one step to the right. */
static int
ps2(mk_u64 irqs)
{
	unsigned i, n = 0;

	if (!ask("packets"))
		return 0;
	for (i = 0; want[i] >= '0' && want[i] <= '9'; i++)
		n = n * 10 + (unsigned)(want[i] - '0');
	mk_udi_run(50);
	ps2_read();
	irqs = mk_irq_count(12) - irqs;
	if (!n || (unsigned)ps2_x != n || ps2_y || ps2_others || ps2_lost || !irqs)
		return mk_fail("pointer: the PS/2 mouse moved %d,%d, not %u,0, with %u other "
			       "events, %u losses and %lu interrupts", ps2_x, ps2_y, n,
			       ps2_others, ps2_lost, irqs);
	return mk_pass("pointer: %u packets made the PS/2 mouse move by as much, %lu interrupts",
		       n, irqs);
}

/* The client has all control blocks, and the device has more packets. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	if (!fill("leave", "left", 5 * 4))
		return 0;
	if (!mk_unbind_start("udi_vmmouse") || !mk_wait(unbinding, MS))
		return mk_fail("pointer unbind did not start");
	mk_udi_run(100);
	if (mk_unbind_done() || !mt_bound())
		return mk_fail("pointer unbind did not wait for the client's events");
	if (backdoor(GET_STATUS, 0) >> 16 != 0xFFFF)
		return mk_fail("pointer unbind left the device on");
	mt_hold(0);
	if (!mk_wait(mk_unbind_done, MS))
		return mk_fail("pointer unbind did not finish");
	if (mk_bound("udi_vmmouse") || mk_bound("vmmap") || mk_udi_heap_used() + 4096 > heap)
		return mk_fail("pointer unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_vmmouse"), heap, mk_udi_heap_used());
	mt_clear();
	ps2_read();
	ps2_x = ps2_y = 0;
	if (!ask("after unbind"))
		return 0;
	mk_udi_run(50);
	ps2_read();
	if (mt_batches() || ps2_x != 7 || ps2_y != -3 || ps2_others || ps2_lost)
		return mk_fail("pointer unbind: %u batches, PS/2 mouse at %d,%d", mt_batches(),
			       ps2_x, ps2_y);
	return mk_pass("pointer unbound with %u events held, and the PS/2 mouse works", EVENTS);
}

static int
is(const char *variant)
{
	const char *v = mk_variant();

	while (*v && *v == *variant)
		v++, variant++;
	return *v == *variant;
}

static void
test(void)
{
	mk_u64 irqs;

	mk_udi_report();
	if (is("none")) {
		if (mk_bound("udi_vmmouse") || mt_bound())
			mk_fail("pointer: bound without a device");
		else
			mk_pass("pointer: no device, no driver");
		return;
	}
	irqs = mk_irq_count(12);
	if (!attached())
		return;
	if (is("wrong")) {
		reports("one unit off", 1);
		return;
	}
	(void)(reports("place", 8) && reports("buttons", 7) && reports("wheel", 5) &&
	       reports("burst", 4) && slow_client() && overflow() && out_of_step() &&
	       disabled() && relative() && leds() && suspend() && ps2(irqs) && unbind());
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x5658, .reg = { { 0x5658, 1, 0 } }, .regcall = 1 },
	/* the keyboard controller, as in kernel/pci.c */
	{ .vendor = MK_ISA_VENDOR, .device = 0x0303, .reg = { { 0x60, 5, 0 } }, .irq = { 1, 12 } },
	{ 0 }
};
MK_GROUP = { .name = "vmmouse", .test = test, .isa = isa };
