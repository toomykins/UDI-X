/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-vga through udi_viogpu: a virtio GPU that is also a VGA. QEMU shows
 * the VGA side until the driver sets a mode. scene.h draws, and scene.py
 * compares with screendumps. */
#include "scene.h"

#define SLOT	16
#define WIDTH	640			/* the driver's only mode */
#define HEIGHT	480
#define QUEUE	4			/* the driver's max_req */

static scene_t s = { .id = "gpu" };
static const udi_x_display_rect_t one[1] = { { 8, 9, 90, 60 } };

static int
open_display(void)
{
	const udi_x_display_bind_cb_t *i = screen_find(SLOT << 3, &s.unit);
	screen_cb_t cb;
	unsigned st;

	s.info = i;
	s.pci = mk_pci_find(SLOT << 3);
	if (!s.pci || !i)
		return mk_fail("gpu: no driver is bound");
	if (s.pci->cls != 3 || s.pci->sub != 0 || i->vendor_id != 0x1af4 ||
	    i->device_id != 0x1050 || i->caps != UDI_X_DISPLAY_CAP_FLUSH_DATA ||
	    i->formats != UDI_X_DISPLAY_FMT_MASK(XRGB) || i->max_req != QUEUE ||
	    i->max_width != WIDTH || i->max_height != HEIGHT || i->n_connectors != 1)
		return mk_fail("gpu: class %x %x, caps %x, formats %x, %ux%u", s.pci->cls,
			       s.pci->sub, i->caps, i->formats, i->max_width, i->max_height);
	if (!connector(&s, 0, &cb, 0, 0))
		return 0;
	memset(&cb, 0, sizeof cb);
	st = screen_request(s.unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.count != 1 || cb.modes.total != 1 ||
	    cb.modes.mode[0].hdisplay != WIDTH || cb.modes.mode[0].vdisplay != HEIGHT)
		return mk_fail("gpu: modes: status %x, %u", st, cb.modes.count);
	return mk_pass("gpu bound: a VGA with one virtio mode");
}

/* The VGA side: SeaBIOS has put it in text mode, if the ROM ran. Otherwise it
 * shows nothing, and QEMU says so. */
static int
firmware(void)
{
#ifdef __x86_64__
	if (!is(mk_variant(), "layout"))
		return screen_is(&s, "text");
#endif
	return screen_is(&s, "notice");
}

static int
without_mode(void)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };

	if (scene_flush(&s, 1, &r, 4) != UDI_STAT_INVALID_STATE ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3) != UDI_STAT_INVALID_STATE)
		return mk_fail("gpu: a flush or DPMS without a mode was not refused");
	return firmware() && mk_pass("gpu: the VGA screen stays until a mode is set");
}

static int
drawing(void)
{
	mk_u64 before = mk_irq_count(s.pci->irq);

	if (!picture(&s, WIDTH, HEIGHT, XRGB, 1) || !one_pixel(&s, 321, 123) ||
	    !one_pixel(&s, WIDTH - 1, HEIGHT - 1) || !rectangles(&s, 2))
		return 0;
	before = mk_irq_count(s.pci->irq) - before;
	return before != 0 ? mk_pass("gpu: a picture, pixels and rectangles, %lu interrupts", before) :
	       mk_fail("gpu: no interrupt on line %d", s.pci->irq);
}

static int
refusals(void)
{
	static const struct {
		unsigned w, h, fmt;
		unsigned long offset, pitch;
		unsigned st;
	} bad[] = {
		{ 800, 600, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ WIDTH, HEIGHT, R565, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ WIDTH, HEIGHT, XRGB, WIDTH * 4, 0, UDI_STAT_INVALID_STATE },
		{ WIDTH, HEIGHT, XRGB, 0, WIDTH * 4 + 64, UDI_STAT_INVALID_STATE }
	};
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = try_mode(&s, bad[i].w, bad[i].h, bad[i].fmt, bad[i].offset, bad[i].pitch);
		if (st != bad[i].st)
			return mk_fail("gpu: bad mode %u: status %x, not %x", i, st, bad[i].st);
	}
	if (!bad_flushes(&s, UDI_STAT_NOT_SUPPORTED))	/* no data: nothing is mapped */
		return 0;
	if (flip(&s, 0) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 4) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("gpu: a flip or a bad control request was not refused");
	return connector(&s, 1, 0, 0, 0) && screen_is(&s, "shows") &&
	       mk_pass("gpu: bad modes, flushes, flips and control requests refused");
}

/* DPMS and mode off. The driver keeps the picture for the next time. */
static int
power(void)
{
	unsigned st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3);

	if (st != UDI_OK)
		return mk_fail("gpu: DPMS off: status %x", st);
	if (!connector(&s, 0, 0, 0, 0) || !screen_is(&s, "notice"))
		return 0;
	st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("gpu: DPMS on: status %x", st);
	if (!connector(&s, 1, 0, 0, 0) || !screen_is(&s, "shows"))
		return 0;
	mk_pass("gpu: DPMS off and on");
	st = dark(&s);
	if (st != UDI_OK)
		return mk_fail("gpu: mode off: status %x", st);
	if (!connector(&s, 0, 0, 0, 0) || !screen_is(&s, "notice"))
		return 0;
	return mk_pass("gpu: the screen is off");
}

/* The queue takes max_req requests in order. More are turned away. */
static int
queue(void)
{
	unsigned ok, busy;

	if (!picture(&s, WIDTH, HEIGHT, XRGB, 10))
		return 0;
	if (!burst(&s, QUEUE + 3, 1, one, 40))
		return mk_fail("gpu: queue: not sent");
	if (!collect(&s, QUEUE + 3, UDI_STAT_BUSY, &ok, &busy))
		return 0;
	if (ok != QUEUE)
		return mk_fail("gpu: queue: %u requests done, %u turned away", ok, busy);
	burst_shows(&s, QUEUE - 1, 1, one, 40);
	return screen_is(&s, "shows") &&
	       mk_pass("gpu: %u flushes at once in order, %u turned away", ok, busy);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	if (!mk_unbind("viogpu", 10000) || mk_bound("viogpu") || mk_bound("screenmap"))
		return mk_fail("gpu: unbind did not finish");
	/* the copy of the picture is the largest part */
	if (mk_udi_heap_used() + WIDTH * HEIGHT * 4 > heap)
		return mk_fail("gpu: unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return 1;
}

/* The driver resets the device, which takes the picture away. */
static int
unbind_busy(void)
{
	unsigned ok, stopped;

	if (!burst(&s, QUEUE, 1, one, 50))
		return mk_fail("gpu: unbind: not sent");
	if (!unbind() || !collect(&s, QUEUE, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (stopped == 0)
		return mk_fail("gpu: unbind: no request was outstanding");
	return screen_is(&s, "notice") &&
	       mk_pass("gpu unbound: %u flushes done, %u terminated, no picture", ok, stopped);
}

/* The device has too little memory for the picture. */
static void
no_memory(void)
{
	int i;
	unsigned st;

	for (i = 0; i < 2; i++) {
		st = try_mode(&s, WIDTH, HEIGHT, XRGB, 0, 0);
		if (st != UDI_STAT_RESOURCE_UNAVAIL) {
			mk_fail("gpu: mode without memory: status %x", st);
			return;
		}
		if (!connector(&s, 0, 0, 0, 0) || !firmware())
			return;
	}
	mk_pass("gpu: refused twice for want of memory, the VGA screen stays");
	if (unbind())
		mk_pass("gpu unbound");
}

/* Without INTx no answer reaches the driver. */
static void
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(s.pci->bdf, 4, 2);
	mk_u64 start;
	unsigned first, second;

	mk_pci_write(s.pci->bdf, 4, 2, cmd | 0x400);
	start = mk_ticks;
	first = try_mode(&s, WIDTH, HEIGHT, XRGB, 0, 0);
	start = mk_ticks - start;
	second = try_mode(&s, WIDTH, HEIGHT, XRGB, 0, 0);
	if (first != UDI_STAT_NOT_RESPONDING || second != UDI_STAT_NOT_RESPONDING ||
	    start < 4900 || start > 9000) {
		mk_fail("gpu without INTx: status %x and %x after %lu ms", first, second, start);
		return;
	}
	mk_pass("gpu: a silent device is given up after %lu ms", start);
	if (unbind() && firmware())
		mk_pass("gpu unbound");
}

static void
test(void)
{
	mk_udi_report();
	if (!open_display())
		return;
	if (is(mk_variant(), "nomem"))
		no_memory();
	else if (is(mk_variant(), "silent"))
		no_interrupt();
	else
		(void)(without_mode() && drawing() && refusals() && power() && queue() &&
		       unbind_busy());
}

MK_GROUP = { .name = "viogpu-vga", .test = test, .skip = "displaymap" };
