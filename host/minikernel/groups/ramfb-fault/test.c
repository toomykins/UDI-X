/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_ramfb when fw_cfg is late or fails, as fwcfg-fault's late.c makes it. */
#include "scene.h"
#include "agent.h"
#include "fault.h"

#define DRIVER		"udi_ramfb"
#define FLUSHES		7		/* and a flip: the driver's max_req */
#define FLIP_SLOT	11
#define MEMORY		0x800000UL
#define NO_PCI		0xFFFFFFFFU

static scene_t s = { .id = "ramfb" };

/* Load the driver, and show a picture. */
static int
load(unsigned seed)
{
	unsigned st = agent_load(DRIVER);

	if (st != UDI_OK || !screen_find(NO_PCI, &s.unit))
		return mk_fail("ramfb fault: bound with status %x", st);
	return picture(&s, 640, 480, XRGB, seed);
}

static int
errors(void)
{
	unsigned a, b, c;

	fwcfg_fault = F_ERROR;
	a = flip(&s, 640 * 480 * 4);
	b = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3);
	fwcfg_fault = F_NONE;
	if (a != UDI_STAT_HW_PROBLEM || b != UDI_STAT_HW_PROBLEM)
		return mk_fail("ramfb fault: flip has status %x, DPMS %x", a, b);
	/* What is drawn now has to go to the picture that is on the screen. */
	if (!connector(&s, 1, 0, 0, 0) || !paint(&s, 9, 9, 99, 99, 2) || !screen_is(&s, "shows"))
		return 0;
	fwcfg_fault = F_ERROR;
	a = try_mode(&s, 800, 600, XRGB, 0, 0);
	fwcfg_fault = F_NONE;
	b = flip(&s, 0);
	c = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (a != UDI_STAT_HW_PROBLEM || b != UDI_STAT_INVALID_STATE || c != UDI_STAT_INVALID_STATE)
		return mk_fail("ramfb fault: mode has status %x, then flip %x, DPMS %x", a, b, c);
	return connector(&s, 0, 0, 0, 0) && picture(&s, 800, 600, XRGB, 3) &&
	       mk_pass("ramfb fault: a flip, DPMS and a mode fail, and the next mode works");
}

/* run.sh counts the event. */
static int
resume(void)
{
	unsigned st = agent_power(DRIVER, 0);

	if (st != UDI_OK)
		return mk_fail("ramfb fault: suspend: status %x", st);
	fwcfg_fault = F_ERROR;
	st = agent_power(DRIVER, 1);
	fwcfg_fault = F_NONE;
	if (st != UDI_STAT_HW_PROBLEM)
		return mk_fail("ramfb fault: resume: status %x", st);
	mk_udi_run(20);
	if (flip(&s, 0) != UDI_STAT_INVALID_STATE)
		return mk_fail("ramfb fault: a flip after the mode was lost");
	return connector(&s, 0, 0, 0, 0) && screen_is(&s, "off") &&
	       picture(&s, 640, 480, XRGB, 4) &&
	       mk_pass("ramfb fault: a resume fails, and the next mode works");
}

static int
unload(void)
{
	static const udi_x_display_rect_t one[1] = { { 8, 9, 90, 60 } };
	udi_size_t heap = mk_udi_heap_used();
	unsigned st = ~0U, ok, stopped;
	screen_cb_t cb;
	mk_u64 start;

	memset(&cb, 0, sizeof cb);
	fwcfg_hold = 200;
	if (screen_start(s.unit, FLIP_SLOT, UDI_X_DISPLAY_FLIP_CB_NUM, &cb, 0, 0) != 0 ||
	    !burst(&s, FLUSHES, 1, one, 50))
		return mk_fail("ramfb fault: requests not sent");
	start = mk_ticks;
	mk_udi_run(20);
	if (screen_done(s.unit, FLIP_SLOT, 0, 0, 0))
		return mk_fail("ramfb fault: a flip was answered too early");
	agent_unload(DRIVER);
	if (fwcfg_hold != 0 || mk_ticks - start < 200)
		return mk_fail("ramfb fault: the unload did not wait for the device");
	if (!screen_done(s.unit, FLIP_SLOT, &st, 0, 0) || st != UDI_OK)
		return mk_fail("ramfb fault: the flip has status %x", st);
	if (!collect(&s, FLUSHES, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (stopped != FLUSHES || mk_bound(DRIVER) || mk_udi_heap_used() + MEMORY > heap)
		return mk_fail("ramfb fault: %u flushes terminated, heap %lu -> %lu", stopped,
			       (unsigned long)heap, (unsigned long)mk_udi_heap_used());
	return mk_pass("ramfb fault: an unload waits for the device, %u flushes terminated",
		       stopped);
}

static int
bind(void)
{
	udi_size_t heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		fwcfg_fault = F_ERROR;
		st = agent_load(DRIVER);
		fwcfg_fault = F_NONE;
		if (st == UDI_OK || mk_bound(DRIVER) || mk_bound("screenmap"))
			return mk_fail("ramfb fault: bound without an answer, status %x", st);
		agent_unload(DRIVER);
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("ramfb fault: bind: heap %lu -> %lu", (unsigned long)heap[0],
			       (unsigned long)heap[1]);
	return load(5) && mk_pass("ramfb fault: a bind fails, and a later one works");
}

static int
timeout(void)
{
	udi_size_t heap = mk_udi_heap_used();
	mk_u64 start = mk_ticks, took;
	unsigned a, b;

	fwcfg_hold = FOREVER;
	a = try_mode(&s, 800, 600, XRGB, 0, 0);
	took = mk_ticks - start;
	b = try_mode(&s, 800, 600, XRGB, 0, 0);
	if (a != UDI_STAT_HW_PROBLEM || b != UDI_STAT_HW_PROBLEM || took < 900 || took > 4000)
		return mk_fail("ramfb fault: a mode without an answer: status %x after %lu ms, "
			       "then %x", a, (unsigned long)took, b);
	if (!connector(&s, 0, 0, 0, 0))
		return 0;
	agent_unload(DRIVER);
	if (mk_bound(DRIVER) || mk_udi_heap_used() + MEMORY > heap)
		return mk_fail("ramfb fault: unload after a timeout: heap %lu -> %lu",
			       (unsigned long)heap, (unsigned long)mk_udi_heap_used());
	return mk_pass("ramfb fault: modes fail without an answer, and the driver can go");
}

static void
test(void)
{
	mk_udi_report();
	if (!screen_find(NO_PCI, &s.unit)) {
		mk_fail("ramfb fault: no driver is bound");
		return;
	}
	(void)(picture(&s, 640, 480, XRGB, 1) && errors() && resume() && unload() && bind() &&
	       timeout());
}

#ifdef __x86_64__
static const mk_isa_dev_t isa[] = {
	{ .vendor = 0x5145, .device = 0x0002, .reg = { { 0x510, 12, 0 } } },
	{ 0 }
};
MK_GROUP = { .name = "ramfb-fault", .test = test, .skip = "displaymap", .isa = isa };
#else
MK_GROUP = { .name = "ramfb-fault", .test = test, .skip = "displaymap",
	     .compatible = "qemu,fw-cfg-mmio" };
#endif
