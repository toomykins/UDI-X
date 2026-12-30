/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-multitouch-device in a virtio-MMIO slot of QEMU's Arm board. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "boards/arm-virt.h"
#include "../minikernel/groups/viomultitouch/mtmap.h"

/* The first of the board's 32 slots. */
#define SLOT0		0x0a000000
static const struct qt_device slot0 = {
	.name = "slot0", .compatible = { "virtio,mmio" },
	.regs = { { .base = SLOT0, .size = 0x200 } }, .irqs = { QT_LINE(16) },
};

/* Registers, VIRTIO 1.2 section 4.2.2. */
#define VERSION		0x04
#define DEVICE_ID	0x08
#define ISR		0x60
#define STATUS		0x70

#define MORE	0x04				/* batch flags */
#define DROPPED	0x01

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(SLOT0 + offset, 4, QT_LITTLE);
}

/* ---- fingers ---------------------------------------------------------------- */

static char events[1900];

static void add(const char *format, ...)
{
	size_t n = strlen(events);
	va_list ap;

	va_start(ap, format);
	n += (size_t)vsnprintf(events + n, sizeof events - n, format, ap);
	va_end(ap);
	if (n >= sizeof events)
		qt_fatal("report too long");
}

static void mtt(const char *type, int slot, int id, const char *axis, int value)
{
	add("%s{\"type\":\"mtt\",\"data\":{\"type\":\"%s\",\"slot\":%d,\"tracking-id\":%d,\"axis\":\"%s\",\"value\":%d}}",
	    events[0] ? "," : "", type, slot, id, axis, value);
}

static void finger(const char *type, int slot, int id, int x, int y)
{
	mtt(type, slot, id, "x", 0);
	mtt("data", slot, id, "x", x);
	mtt("data", slot, id, "y", y);
}

/* What was added since is one report. */
static void send(void)
{
	qt_qmp("{\"execute\":\"input-send-event\",\"arguments\":{\"events\":[%s]}}", events);
	events[0] = 0;
}

/* The batches that the client got, in the notation of the minikernel group. */
static const char *seen(void)
{
	static char text[4096];
	size_t n = 0;
	unsigned i, k;

	text[0] = 0;
	for (i = 0; i < mt_batches(); i++) {
		const struct mt_batch *b = mt_batch(i);

		if (!b)
			qt_fatal("too many batches");
		n += (size_t)snprintf(text + n, sizeof text - n, "%s%s", i ? " " : "", b->flags & DROPPED ? "!" : "");
		for (k = 0; k < b->count; k++) {
			const struct mt_event *e = &b->ev[k];
			const char *name = e->page == 0x01 && e->flags == 2 ? e->usage == 0x30 ? "x" : "y" :
				e->page == 0x0d && !e->flags ? e->usage == 0x51 ? "id" : "tip" : "?";

			n += (size_t)snprintf(text + n, sizeof text - n, "%s%u:%s=%d", k ? " " : "", e->slot, name,
					      e->value);
		}
		n += (size_t)snprintf(text + n, sizeof text - n, "%s", b->flags & MORE ? "+" : ".");
	}
	mt_clear();
	return text;
}

static void expect(const char *what, unsigned batches, const char *want)
{
	const char *got;

	QT_WAIT(mt_batches() >= batches, 100);
	qt_run(100);
	got = seen();
	qt_check(!strcmp(got, want), "%s: %s%s%s", what, got, strcmp(got, want) ? ", expected " : "",
		 strcmp(got, want) ? want : "");
}

/* ---- the cases ------------------------------------------------------------------ */

static void touch(void)
{
	const struct mt_info *in = mt_bound();
	unsigned long interrupts = qt_interrupts("slot0");
	char want[1024];
	size_t n = 0;
	int i;

	finger("begin", 0, 7, 100, 200);
	finger("begin", 10, 8, 32767, 0);
	send();
	expect("two fingers down", 1,
	       "0:id=7 0:tip=1 0:x=100 0:y=200 10:id=8 10:tip=1 10:x=32767 10:y=0.");
	finger("update", 10, 8, qt_fault("other-place") ? 32765 : 32766, 1);
	finger("update", 0, 7, 100, 201);
	send();
	expect("they move", 1, "0:y=201 10:x=32766 10:y=1.");
	finger("begin", 11, 9, 1, 1);
	finger("begin", -1, 9, 1, 1);
	finger("begin", 0, 9, 40000, -5);
	mtt("end", 10, -1, "x", 0);
	send();
	expect("one is replaced, one lifted, two are not on the screen", 1,
	       "0:tip=0 0:id=-1 10:tip=0 10:id=-1 0:id=9 0:tip=1 0:x=32767 0:y=0.");
	mtt("end", 0, -1, "x", 0);
	send();
	expect("the last is lifted", 1, "0:tip=0 0:id=-1.");
	qt_check(qt_interrupts("slot0") - interrupts == 4 && !reg(ISR), "%lu interrupts for 4 reports",
		 qt_interrupts("slot0") - interrupts);

	for (i = 0; i < 11; i++) {
		mtt("begin", i, 20 + i, "x", 0);
		n += (size_t)snprintf(want + n, sizeof want - n, "%s%d:id=%d %d:tip=1 %d:x=%d %d:y=%d",
				      i == 8 ? "+ " : i ? " " : "", i, 20 + i, i, i,
				      i == 0 ? 32767 : i == 10 ? 32766 : 0, i, i == 10);
	}
	snprintf(want + n, sizeof want - n, ".");
	send();
	expect("11 fingers, where the last ones in their slots were", 2, want);
	qt_check(in == mt_bound() && in->contacts == 11, "%u contacts", in->contacts);
}

/* The client keeps the driver's four control blocks. */
static void slow(void)
{
	int i;

	mt_hold(1);
	for (i = 0; i < 6; i++) {
		mtt("update", 1, 21, "x", 0);
		mtt("data", 1, 21, "x", 50 + i);
		send();
		qt_run(100);
	}
	qt_check(mt_batches() == 4 && mt_held() == 4, "%u batches with a client that keeps them", mt_batches());
	mt_hold(0);
	expect("the rest follows, with the loss", 5, "1:x=50. 1:x=51. 1:x=52. 1:x=53. !1:x=55.");
}

static void unbind(void)
{
	mt_hold(1);
	mtt("end", 1, -1, "x", 0);
	send();
	QT_WAIT(mt_held() == 1, 100);
	qt_unbind_start("vioinput");
	qt_run(10000);
	qt_check(mt_held() == 1 && !qt_unbound() && reg(STATUS) & 4, "unbind waits for the client's event");
	mt_hold(0);
	QT_WAIT(qt_unbound(), 1000);
	qt_check(qt_unbound() && !qt_bound("vioinput") && !qt_bound("mtmap"), "then it finishes");
	qt_check(!reg(STATUS) && !qt_dma_in_use(), "the device is reset, status %u", reg(STATUS));
	mt_clear();
	finger("begin", 1, 5, 1, 2);
	send();
	qt_run(10000);
	qt_check(!mt_batches(), "another touch has no effect");
}

static void run(void)
{
	const struct mt_info *in = mt_bound();
	unsigned version = !strcmp(qt_case->name, "mmio") ? 2 : 1;

	if (!qt_check(qt_bound("vioinput") == 1 && qt_bound("mtmap") == 1 && in, "the driver and its client are bound"))
		return;
	qt_check(reg(DEVICE_ID) == 18 && reg(VERSION) == version && (reg(STATUS) & 0x84) == 4,
		 "an input device behind register version %u, status 0x%x", reg(VERSION), reg(STATUS));
	qt_check(in->kinds == 0x10 && in->contacts == 11 && in->props == 1 && in->vendor == 0x0627 && in->product == 3,
		 "a touch screen, %04x:%04x, with %u contacts", in->vendor, in->product, in->contacts);
	touch();
	slow();
	unbind();
}

#define TOUCH	"-device", "virtio-multitouch-device,bus=virtio-mmio-bus.0"
const struct qt_case qt_cases[] = {
	{ .name = "mmio", .board = &arm_virt, .devices = QT_DEVICES(&slot0),
	  .args = QT_LIST("-global", "virtio-mmio.force-legacy=off", TOUCH), .run = run },
	{ .name = "mmio-legacy", .board = &arm_virt, .devices = QT_DEVICES(&slot0),
	  .args = QT_LIST("-global", "virtio-mmio.force-legacy=on", TOUCH), .run = run },
	{0}
};
