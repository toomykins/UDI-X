/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Virtio input boot: a keyboard and a mouse, or a tablet alone. The host
 * waits for our serial markers before injecting each report. Every report
 * must arrive through UDI exactly once, with the right device, usage,
 * flags and value; anything else fails. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_input.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

struct report {
	unsigned keyboard, page, usage, flags;
	int value;
};

static const char *name;
static unsigned id[2];		/* indexed by mk_input.keyboard */
static int passes;

static int
attach(int keyboard)
{
	mk_u64 until = mk_ticks + 15000;
	struct mk_input e;
	int rc;

	while (mk_ticks < until) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			if (e.type != MK_ATTACH || id[e.keyboard] || (e.keyboard && !keyboard)) {
				mk_printf("FAIL: %s unexpected device %u (type %d, keyboard %u)\n",
					  name, e.id, e.type, e.keyboard);
				return 0;
			}
			id[e.keyboard] = e.id;
		}
		if (rc < 0)
			break;
		if (id[0] && (id[1] || !keyboard)) {
			mk_printf("PASS: %s bound to the input client\n", name);
			passes++;
			return 1;
		}
	}
	mk_printf("FAIL: %s attach: keyboard %u pointer %u\n", name, id[1], id[0]);
	return 0;
}

static int
expect(const char *action, unsigned round, const struct report *want, unsigned n)
{
	mk_u64 until = mk_ticks + 15000;
	unsigned i, seen = 0;
	struct mk_input e;
	int rc;

	mk_printf("%s %s %u\n", name, action, round);
	while (mk_ticks < until) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			for (i = 0; i < n; i++)
				if (!(seen & 1U << i) && e.type == MK_REPORT &&
				    e.keyboard == want[i].keyboard && e.id == id[e.keyboard] &&
				    e.page == want[i].page && e.usage == want[i].usage &&
				    e.flags == want[i].flags && e.value == want[i].value)
					break;
			if (i == n) {
				mk_printf("FAIL: %s %s %u: unexpected event type %d device %u "
					  "usage %u:%u flags %u value %d\n", name, action, round,
					  e.type, e.id, e.page, e.usage, e.flags, e.value);
				return 0;
			}
			seen |= 1U << i;
		}
		if (rc < 0) {
			mk_printf("FAIL: %s %s %u: events lost\n", name, action, round);
			return 0;
		}
		if (seen == (1U << n) - 1) {
			mk_printf("PASS: %s %s %u verified:", name, action, round);
			for (i = 0; i < n; i++)
				mk_printf(" %u:%u=%d", want[i].page, want[i].usage, want[i].value);
			mk_printf("\n");
			passes++;
			return 1;
		}
	}
	mk_printf("FAIL: %s %s %u: timeout, %u reports expected, seen mask %u\n",
		  name, action, round, n, seen);
	return 0;
}

/* HID pages: 7 keyboard, 9 buttons, 1 generic desktop (0x30 X, 0x31 Y). */
static int
relative_round(unsigned round)
{
	int sign = round ? -1 : 1;
	const struct report press[] = {
		{1, 7, 4 + round, 0, 1},
		{0, 9, 1, 0, 1},
		{0, 1, 0x30, MK_INPUT_REL, 17 * sign},
		{0, 1, 0x31, MK_INPUT_REL, -9 * sign},
	};
	const struct report release[] = {
		{1, 7, 4 + round, 0, 0},
		{0, 9, 1, 0, 0},
	};

	return expect("PRESS", round, press, COUNT(press)) &&
	       expect("RELEASE", round, release, COUNT(release));
}

static int
tablet_round(unsigned round)
{
	/* An interior point, then the far X edge and the near Y edge. */
	const struct report move[] = {
		{0, 1, 0x30, MK_INPUT_ABS, round ? 32767 : 4660},
		{0, 1, 0x31, MK_INPUT_ABS, round ? 0 : 25923},
	};
	const struct report press[] = {{0, 9, 1, 0, 1}};
	const struct report release[] = {{0, 9, 1, 0, 0}};

	return expect("MOVE", round, move, COUNT(move)) &&
	       expect("PRESS", round, press, COUNT(press)) &&
	       expect("RELEASE", round, release, COUNT(release));
}

int
mk_input_tests(void)
{
	unsigned irq[2], n = 0, round, i;
	mk_u64 before[2];
	struct mk_input e;
	int k;

	for (k = 0; k < mk_pci_count(); k++) {
		const mk_pci_dev_t *p = mk_pci_dev(k);
		if (p->vendor != MK_VIRTIO_VENDOR || p->device != MK_VIRTIO_INPUT)
			continue;
		if (n == 2 || p->irq >= 16) {
			mk_printf("FAIL: virtio input: too many devices or no IRQ (%u)\n", p->irq);
			return 1;
		}
		irq[n++] = p->irq;
	}
	name = n == 2 ? "VIOINPUT" : "VIOTABLET";
	if (!attach(n == 2))
		return 1;
	mk_udi_report();
	for (i = 0; i < n; i++)
		before[i] = mk_irq_count(irq[i]);
	for (round = 0; round < 2; round++)
		if (!(n == 2 ? relative_round(round) : tablet_round(round)))
			return 1;

	/* Nothing may follow the last release. */
	mk_udi_run(50);
	if (mk_input_read(&e)) {
		mk_printf("FAIL: %s trailing input event\n", name);
		return 1;
	}
	for (i = 0; i < n; i++) {
		mk_u64 count = mk_irq_count(irq[i]) - before[i];
		if (!count) {
			mk_printf("FAIL: %s no input interrupt on line %u\n", name, irq[i]);
			return 1;
		}
		mk_printf("PASS: %s IRQ %u delivered %lu interrupts during input\n",
			  name, irq[i], count);
		passes++;
	}
	mk_printf("MK %s RESULT: %d passed, 0 failed\n", name, passes);
	return 0;
}
