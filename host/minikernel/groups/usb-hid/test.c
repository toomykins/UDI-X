/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's USB keyboard, mouse, tablet and PenPartner through udi_uhid.
 * drive.py acts on the devices and then tells the guest which events have to
 * arrive. Those, in the order of each device, and no others may come. */
#include "group.h"
#include "mk_udi.h"
#include "mk_input.h"

#define MS	15000UL
#define QUIET	100UL
#define MAX	32

/* One expected event. The host names devices by a letter. The guest learns
 * which input device that is from the first report that only it can have sent. */
struct expected {
	char device, type;		/* type: + attach, - remove, a, r or = */
	unsigned page, usage;
	int value, seen;
};

static struct expected want[MAX];
static unsigned nwant;
static unsigned id_of['z' + 1];
static char line[512];

static unsigned
hex(const char **p)
{
	unsigned v = 0;

	for (;; (*p)++) {
		if (**p >= '0' && **p <= '9')
			v = v << 4 | (unsigned)(**p - '0');
		else if (**p >= 'a' && **p <= 'f')
			v = v << 4 | (unsigned)(**p - 'a' + 10);
		else
			return v;
	}
}

/* "T1:30a7fff": device T, page 1, usage 30, absolute, hexadecimal value.
 * A minus sign may precede the value. "T+" and "T-": attach and remove. */
static int
parse(const char *p)
{
	struct expected *e;
	int minus;

	for (nwant = 0; *p; nwant++) {
		if (nwant == MAX || *p < 'A' || *p > 'z')
			return 0;
		e = &want[nwant];
		memset(e, 0, sizeof *e);
		e->device = *p++;
		if (*p == '+' || *p == '-') {
			e->type = *p++;
		} else {
			e->page = hex(&p);
			if (*p++ != ':')
				return 0;
			/* the usage has two digits, as `a' is a flag as well */
			for (minus = 0; minus < 2; minus++, p++) {
				char digit[2] = { *p, 0 };
				const char *q = digit;

				e->usage = e->usage << 4 | hex(&q);
				if (!*p || q == digit)
					return 0;
			}
			e->type = *p++;
			minus = *p == '-';
			p += minus;
			e->value = (int)hex(&p);
			if (minus)
				e->value = -e->value;
		}
		while (*p == ' ')
			p++;
	}
	return 1;
}

static int
matches(const struct expected *w, const struct mk_input *e)
{
	unsigned id = id_of[(int)w->device], k;

	if (w->type == '+')		/* K is the keyboard, pointers look alike */
		return e->type == MK_ATTACH && !id && e->keyboard == (w->device == 'K');
	if (id && id != e->id)
		return 0;
	if (!id)
		for (k = 'A'; k <= 'z'; k++)
			if (id_of[k] == e->id)
				return 0;
	if (w->type == '-')
		return e->type == MK_REMOVE;
	return e->type == MK_REPORT && e->keyboard == (w->device == 'K') &&
	       e->page == w->page && e->usage == w->usage && e->value == w->value &&
	       e->flags == (w->type == 'a' ? MK_INPUT_ABS : w->type == 'r' ? MK_INPUT_REL : 0U);
}

/* Find the event among those expected next, one for each device. */
static int
take(const struct mk_input *e)
{
	unsigned i, k;

	for (i = 0; i < nwant; i++) {
		for (k = 0; k < i; k++)
			if (!want[k].seen && want[k].device == want[i].device)
				break;
		if (want[i].seen || k < i || !matches(&want[i], e))
			continue;
		want[i].seen = 1;
		if (e->type == MK_REPORT)
			id_of[(int)want[i].device] = e->id;
		if (e->type == MK_REMOVE)
			id_of[(int)want[i].device] = 0;
		return 1;
	}
	return 0;
}

/* Every expected event, then a quiet moment. */
static int
receive(const char *title)
{
	mk_u64 end = mk_ticks + MS;
	unsigned seen = 0;
	struct mk_input e;
	int rc;

	if (nwant == 0)
		end = mk_ticks + QUIET;
	while (mk_ticks < end) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			if (!take(&e))
				return mk_fail("%s: unexpected event: type %d device %u usage "
					       "%x:%x flags %u value %d", title, e.type, e.id,
					       e.page, e.usage, e.flags, e.value);
			if (++seen == nwant)
				end = mk_ticks + 20;
		}
		if (rc < 0)
			return mk_fail("%s: events lost", title);
	}
	if (seen != nwant)
		return mk_fail("%s: %u of %u events", title, seen, nwant);
	return mk_pass("%s: %u events", title, nwant);
}

/* Interrupts of all USB controllers together. */
static mk_u64
interrupts(void)
{
	const mk_pci_dev_t *p;
	mk_u64 n = 0;
	int i;

	for (i = 0; (p = mk_pci_dev(i)) != 0; i++)
		if (p->cls == 0x0c && p->sub == 3 && p->irq < 16)
			n += mk_irq_count(p->irq);
	return n;
}

/* All devices are gone. The second time, no more may be in use than the first. */
static int
heap(void)
{
	static unsigned long first;
	unsigned long now;
	mk_u64 end = mk_ticks + QUIET;

	while (mk_ticks < end)
		mk_udi_run(1);
	if (mk_bound("udi_uhid") || mk_bound("inputmap"))
		return mk_fail("%d and %d still bound without devices",
			       mk_bound("udi_uhid"), mk_bound("inputmap"));
	now = mk_udi_heap_used();
	if (!first) {
		first = now;
		return 1;
	}
	if (now > first)
		return mk_fail("plugging and pulling leaks: heap %lu -> %lu", first, now);
	return mk_pass("plugging and pulling leaks nothing: heap %lu -> %lu", first, now);
}

/* Every driver has a report transfer outstanding here. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	int n = mk_bound("udi_uhid"), k;

	for (k = 0; k < n; k++)
		if (!mk_unbind("udi_uhid", 5000))
			return mk_fail("unbind %d did not finish", k);
	if (mk_bound("udi_uhid") || mk_bound("inputmap") || mk_udi_heap_used() >= heap)
		return mk_fail("unbind: %d and %d still bound, heap %lu -> %lu",
			       mk_bound("udi_uhid"), mk_bound("inputmap"), heap,
			       mk_udi_heap_used());
	return mk_pass("%d devices unbound while they were polled", n);
}

static void
test(void)
{
	static int reported;
	mk_u64 before = 0;
	char *title, *p;

	for (;;) {
		if (!mk_host("next", line, sizeof line))
			return;
		if (memcmp(line, "end", 4) == 0)
			return;
		if (memcmp(line, "heap", 5) == 0) {
			if (!heap())
				return;
			continue;
		}
		if (memcmp(line, "unbind", 7) == 0) {
			before = interrupts() - before;
			if (before)
				mk_pass("%lu interrupts during input", before);
			else
				mk_fail("no interrupts during input");
			if (!unbind())
				return;
			continue;
		}
		for (title = p = line; *p && *p != '|'; p++)
			;
		if (!*p || (*p = 0, !parse(p + 1))) {
			mk_fail("cannot parse what the host expects");
			return;
		}
		if (!receive(title))
			return;
		if (!reported++) {
			mk_udi_report();
			before = interrupts();
		}
	}
}

MK_GROUP = { .name = "usb-hid", .test = test };
