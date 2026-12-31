/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* VMware SVGA II through udi_vmsvga. draw.h draws. drive.py compares every
 * pixel with a screendump and reads the command FIFO. */
#include "draw.h"

#define SLOT	16
#define QUEUE	8			/* the driver's max_req */
#define UPDATES	((0x10000 - 16) / 20)	/* UPDATE commands that fit in the FIFO */

static scene_t s = { .id = "svga" };
static mk_u8 *fb;

static int
open_display(unsigned mib)
{
	const udi_x_display_bind_cb_t *i = svgaclient_info();
	const unsigned most = i ? i->max_width * i->max_height * 4U : 0;

	s.info = i;
	s.pci = mk_pci_find(SLOT << 3);
	if (!s.pci || !i)
		return mk_fail("svga: no driver is bound");
	if (s.pci->bar[1].size != (mk_u64)mib << 20 || i->vendor_id != 0x15ad ||
	    i->device_id != 0x0405 || i->fb_regset != 1 || i->fb_offset != 0 ||
	    i->fb_size != (most < mib << 20 ? most : mib << 20) || i->n_connectors != 1 ||
	    i->max_req != QUEUE || i->max_width < 1920 || i->max_height < 1200 ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_NEEDS_FLUSH |
			UDI_X_DISPLAY_CAP_FLUSH_DATA) ||
	    i->formats != UDI_X_DISPLAY_FMT_MASK(XRGB))
		return mk_fail("svga: caps %x, formats %x, %u bytes of %lu, max %ux%u", i->caps,
			       i->formats, i->fb_size, s.pci->bar[1].size, i->max_width,
			       i->max_height);
	fb = mk_mmio_map(s.pci->bar[1].base, i->fb_size);
	return mk_pass("svga bound: %u KiB for pictures, max %ux%u", i->fb_size >> 10,
		       i->max_width, i->max_height);
}

/* The list of modes: n of them, the best one first. */
static int
modes(unsigned w, unsigned h, unsigned n)
{
	svgaclient_cb_t cb;
	unsigned st, start, got = 0, i;

	if (!connector(&s, 0, &cb))
		return 0;
	if (cb.conn.n_modes != n || cb.conn.edid_buf != 0)
		return mk_fail("svga: %u modes instead of %u, or an EDID", cb.conn.n_modes, n);
	for (start = 0; start < n; start += UDI_X_DISPLAY_MODES_PER_CB) {
		memset(&cb, 0, sizeof cb);
		cb.modes.start = (udi_ubit16_t)start;
		st = svgaclient_request(UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
		if (st != UDI_OK || cb.modes.total != n)
			return mk_fail("svga: modes from %u: status %x, %u", start, st, cb.modes.total);
		got += cb.modes.count;
		for (i = 0; i < cb.modes.count; i++)
			if ((start + i == 0) != (cb.modes.mode[i].hdisplay == w &&
						 cb.modes.mode[i].vdisplay == h) ||
			    cb.modes.mode[i].hdisplay * cb.modes.mode[i].vdisplay * 4U >
			    s.info->fb_size)
				return mk_fail("svga: mode %u is %ux%u", start + i,
					       cb.modes.mode[i].hdisplay, cb.modes.mode[i].vdisplay);
	}
	return got == n ? mk_pass("svga: %u modes that fit, %ux%u first", n, w, h) :
	       mk_fail("svga: %u of %u modes listed", got, n);
}

static int
without_mode(void)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };

	if (scene_flush(&s, 1, &r, 4) != UDI_STAT_INVALID_STATE ||
	    scene_flush(&s, 1, &r, 0) != UDI_STAT_INVALID_STATE || dark(&s) != UDI_OK)
		return mk_fail("svga: a flush without a mode was not refused");
	return mk_pass("svga: flushes refused without a mode");
}

/* Requests that the driver must refuse, with the picture as it was. */
static int
refusals(void)
{
	const unsigned mw = s.info->max_width, mh = s.info->max_height;
	const struct {
		unsigned w, h, fmt;
		unsigned long offset, pitch;
		unsigned st;
	} bad[] = {
		{ 640, 480, R565, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 0, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 0, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 644, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ (mw & ~7U) + 8, 64, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 64, mh + 1, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 65528, 65535, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, XRGB, 640 * 4, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 640 * 4 + 256, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 640 * 2, UDI_STAT_INVALID_STATE }
	};
	svgaclient_cb_t cb;
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = try_mode(&s, bad[i].w, bad[i].h, bad[i].fmt, bad[i].offset, bad[i].pitch);
		if (st != bad[i].st)
			return mk_fail("svga: bad mode %u: status %x, not %x", i, st, bad[i].st);
	}
	if (!bad_flushes(&s))
		return 0;
	memset(&cb, 0, sizeof cb);
	cb.conn.connector = 1;
	st = svgaclient_request(UDI_X_DISPLAY_CONN_CB_NUM, &cb, 0, 0);
	if (st != UDI_STAT_NOT_UNDERSTOOD || flip(&s, 0) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("svga: a flip, a bad connector or control request was not refused");
	return connector(&s, 1, 0) && screen_is(&s, "shows") &&
	       mk_pass("svga: bad modes, flushes, flips and control requests refused");
}

/* Draw a rectangle of a pattern in the mapped framebuffer. */
static void
draw(const udi_x_display_rect_t *r, unsigned seed)
{
	unsigned x, y;
	mk_u32 v, at = 0;
	int k;

	for (y = 0; y < r->h; y++)
		for (x = 0; x < r->w; x++, at += 4) {
			for (v = 0, k = 3; k >= 0; k--)
				v = v << 8 | mk_pattern(seed, at + (mk_u32)k);
			*(volatile mk_u32 *)(fb + (r->y + y) * s.pitch + (r->x + x) * 4UL) = v;
		}
}

static void
drawn(const udi_x_display_rect_t *r, unsigned seed)
{
	mk_printf("DRAW: svga rect %u %u %u %u %u\n", r->x, r->y, r->w, r->h, seed);
}

/* Wait for the update that the driver sends by itself once the device has
 * taken up a mode. The device does so when the host looks. */
static int
settled(void)
{
	if (!screen_is(&s, "shows"))
		return 0;
	(void)mk_udi_run(600);
	return screen_is(&s, "shows") && screen_is(&s, "empty");
}

/* Flush four rectangles that were drawn in the mapped framebuffer. */
static int
mapped(unsigned seed)
{
	static const udi_x_display_rect_t r[4] = {
		{ 0, 0, 640, 100 }, { 17, 200, 33, 77 }, { 600, 470, 40, 10 }, { 639, 300, 1, 1 }
	};
	unsigned i, st;

	if (!settled())
		return 0;
	for (i = 0; i < 4; i++) {
		draw(&r[i], seed + i);
		drawn(&r[i], seed + i);
	}
	st = scene_flush(&s, 4, r, 0);
	if (st != UDI_OK)
		return mk_fail("svga: flush of the mapped framebuffer: status %x", st);
	return screen_is(&s, "shows") && screen_is(&s, "updated") &&
	       mk_pass("svga: four rectangles drawn in the mapped framebuffer");
}

/* In the bare boot QEMU's picture is a copy that only UPDATEs change. So a
 * new drawing has to stay invisible, but for the rectangle that is flushed. */
static int
updates(void)
{
	static const udi_x_display_rect_t all = { 0, 0, 640, 480 };
	static const udi_x_display_rect_t r[2] = { { 40, 50, 101, 7 }, { 333, 9, 1, 300 } };
	unsigned st, i;

	if (!settled())
		return 0;
	draw(&all, 70);
	if (!screen_is(&s, "shows") || !mk_pass("svga: a drawing stays invisible without a flush"))
		return 0;
	for (i = 0; i < 2; i++) {
		draw(&r[i], 71 + i);
		drawn(&r[i], 71 + i);
	}
	st = scene_flush(&s, 2, r, 0);
	if (st != UDI_OK || !screen_is(&s, "shows") || !screen_is(&s, "updated"))
		return st == UDI_OK ? 0 : mk_fail("svga: flush: status %x", st);
	/* and then the rest */
	drawn(&all, 70);
	for (i = 0; i < 2; i++)
		drawn(&r[i], 71 + i);
	st = scene_flush(&s, 1, &all, 0);
	return st == UDI_OK && screen_is(&s, "shows") &&
	       mk_pass("svga: the flushed rectangles appear, and nothing else");
}

/* A large mode. Parts of the picture will do: off() has left the rest black. */
static int
large(void)
{
	return mode(&s, 1920, 1080) && paint(&s, 0, 0, 1920, 5, 60) &&
	       paint(&s, 3, 500, 1901, 40, 61) && paint(&s, 0, 1078, 1920, 2, 62) &&
	       screen_is(&s, "shows") &&
	       mk_pass("svga: 1920x1080");
}

/* Nobody looks at the screen, so the device leaves the commands in the FIFO.
 * More than fit into it make the driver ask for room, with SYNC. */
static int
full_fifo(void)
{
	udi_x_display_rect_t r = { 5, 6, 7, 8 };
	unsigned i, st;

	if (!mode(&s, 640, 480) || !paint(&s, 0, 0, 640, 480, 80))
		return 0;
	for (i = 0; i < UPDATES + 500; i++) {
		st = scene_flush(&s, 1, &r, 0);
		if (st != UDI_OK)
			return mk_fail("svga: flush %u: status %x", i, st);
	}
	if (!screen_is(&s, "waiting"))
		return 0;
	return screen_is(&s, "shows") && screen_is(&s, "empty") && rectangles(&s, 81) &&
	       mk_pass("svga: %u flushes through a FIFO for %u", i, UPDATES);
}

/* Behind the driver's back: stop the device from reading its FIFO. SYNC does
 * nothing then, as if the device had died. Only a modeset undoes it. */
static void
stall(void)
{
	const mk_u16 io = (mk_u16)s.pci->bar[0].base;

	mk_outl(io, 20);			/* CONFIG_DONE */
	mk_outl((mk_u16)(io + 1), 0);
}

/* A mode, a stalled device, and a FIFO without room for another command. The
 * driver has put one UPDATE there itself, and never fills the last word. */
static int
filled(void)
{
	static const udi_x_display_rect_t r = { 5, 6, 7, 8 };
	unsigned i, st;

	if (!mode(&s, 640, 480))
		return 0;
	stall();
	for (i = 0; i < UPDATES - 2; i++) {
		st = scene_flush(&s, 1, &r, 0);
		if (st != UDI_OK)
			return mk_fail("svga: stalled: flush %u: status %x", i, st);
	}
	return 1;
}

static int
timeout(void)
{
	static const udi_x_display_rect_t r = { 5, 6, 7, 8 };
	mk_u64 start;
	unsigned st;

	if (!filled())
		return 0;
	start = mk_ticks;
	st = scene_flush(&s, 1, &r, 0);
	start = mk_ticks - start;
	if (st != UDI_STAT_TIMEOUT || start < 900 || start > 15000)
		return mk_fail("svga: stalled: status %x after %lu ms", st, start);
	if (scene_flush(&s, 1, &r, 0) != UDI_STAT_INVALID_STATE || !connector(&s, 0, 0))
		return mk_fail("svga: stalled: another flush was not refused");
	mk_pass("svga: a stalled device is given up after %lu ms", start);
	return picture(&s, 640, 480, 3) && rectangles(&s, 4) &&
	       mk_pass("svga: a modeset revives it");
}

/* Overwrite the free memory, and let time pass. A timer that the driver left
 * running has its control block there, and the next look at the list of timers
 * is then fatal. */
static void
use_after_free(void)
{
	mk_u8 *list = 0, *p;
	unsigned long n;

	for (n = 1UL << 20; n >= 32; n /= 2)
		while ((p = mk_heap_alloc(n, 32)) != 0) {
			memset(p, 0x5A, n);
			memcpy(p, &list, sizeof list);
			list = p;
		}
	while ((p = list) != 0) {
		memcpy(&list, p, sizeof list);
		memset(p, 0x5A, sizeof list);
		mk_heap_free(p);
	}
	(void)mk_udi_run(600);			/* the longest timer has 500 ms */
}

/* One flush waits for room in the FIFO, the others in the queue. */
static int
unbind_busy(void)
{
	unsigned long heap;
	unsigned ok, n, st;
	int k;

	if (!filled())
		return 0;
	heap = mk_udi_heap_used();
	if (!burst(&s, QUEUE + 2, 90, 60, 50))
		return mk_fail("svga: unbind: not sent");
	(void)mk_udi_run(20);
	for (k = QUEUE; k < QUEUE + 2; k++)
		if (!svgaclient_done(k, &st, 0) || st != UDI_STAT_BUSY)
			return mk_fail("svga: request %d was not turned away", k);
	if (!mk_unbind("udi_vmsvga", 500) || mk_bound("udi_vmsvga") || mk_bound("svgaclient"))
		return mk_fail("svga: unbind did not finish");
	if (!collect(&s, QUEUE, UDI_STAT_TERMINATED, &ok, &n))
		return 0;
	if (ok != 0 || mk_udi_heap_used() + 16384 > heap)
		return mk_fail("svga: unbind: %u flushes done, heap %lu -> %lu", ok, heap,
			       mk_udi_heap_used());
	use_after_free();
	return mk_pass("svga unbound: %u flushes terminated, 2 turned away before", n);
}

static int
queue(void)
{
	unsigned ok, busy;

	if (!burst(&s, QUEUE, 200, 40, 40))
		return mk_fail("svga: queue: not sent");
	if (!collect(&s, QUEUE, UDI_STAT_BUSY, &ok, &busy))
		return 0;
	if (ok != QUEUE)
		return mk_fail("svga: %u of %u queued requests turned away", busy, QUEUE);
	mk_printf("DRAW: svga rect 8 9 200 40 %u\n", 40 + QUEUE - 1);
	return screen_is(&s, "shows") && mk_pass("svga: %u flushes at once, in order", QUEUE);
}

static int
off(void)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };
	unsigned st = dark(&s);

	if (st != UDI_OK || scene_flush(&s, 1, &r, 4) != UDI_STAT_INVALID_STATE)
		return mk_fail("svga: mode off: status %x, or a flush afterwards", st);
	return connector(&s, 0, 0) && screen_is(&s, "blank") &&
	       mk_pass("svga: the screen is off");
}

/* Unbind right after a burst, with the driver's timer still running: nobody
 * has refreshed the screen since the modeset. The picture stays. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped;

	if (!mode(&s, 800, 600) || !paint(&s, 0, 0, 800, 600, 90))
		return 0;
	if (!burst(&s, 6, 100, 100, 91) || !mk_unbind_start("udi_vmsvga"))
		return mk_fail("svga: unbind did not start");
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("udi_vmsvga") || mk_bound("svgaclient"))
		return mk_fail("svga: unbind did not finish");
	if (!collect(&s, 6, UDI_STAT_TERMINATED, &ok, &stopped))
		return 0;
	if (mk_udi_heap_used() + 16384 > heap)
		return mk_fail("svga: unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	use_after_free();
	if (ok != 0)
		mk_printf("DRAW: svga rect 8 9 100 100 %u\n", 91 + ok - 1);
	return screen_is(&s, "shows") &&
	       mk_pass("svga unbound: %u flushes done, %u terminated, the picture stays", ok,
		       stopped);
}

/* 1 MiB has no room for 640x480. The driver must leave the VGA alone. */
static int
refused(void)
{
	s.pci = mk_pci_find(SLOT << 3);
	if (!s.pci || s.pci->bar[1].size != 1UL << 20)
		return mk_fail("svga: no device with 1 MiB");
	if (mk_bound("udi_vmsvga") || svgaclient_info())
		return mk_fail("svga: a driver is bound");
	use_after_free();
	return screen_is(&s, "text") && mk_pass("svga: a device without room for a mode is refused");
}

static void
test(void)
{
	mk_udi_report();
	if (is(mk_variant(), "tiny")) {
		(void)refused();
		return;
	}
	if (is(mk_variant(), "bare")) {
		(void)(open_display(2) && modes(800, 600, 2) && without_mode() &&
		       picture(&s, 640, 480, 1) && one_pixel(&s, 639, 479) &&
		       mk_pass("svga: 640x480 as the first mode") && updates() && full_fifo() &&
		       picture(&s, 800, 600, 2) && refusals() && unbind());
		return;
	}
	if (is(mk_variant(), "stalled")) {
		(void)(open_display(16) && timeout() && unbind_busy());
		return;
	}
	(void)(open_display(16) && modes(1024, 768, 9) && screen_is(&s, "text") &&
	       without_mode() && screen_is(&s, "text") && picture(&s, 1024, 768, 1) &&
	       one_pixel(&s, 321, 123) && rectangles(&s, 2) &&
	       mk_pass("svga: 1024x768, single pixels and four rectangles at once") &&
	       refusals() && off() && large() && mapped(50) && queue() && off() && unbind());
}

MK_GROUP = { .name = "vmware-svga", .test = test, .skip = "displaymap" };
