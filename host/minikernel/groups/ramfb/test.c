/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's ramfb through udi_ramfb and udi_fwcfg. scene.h draws, and scene.py
 * compares every pixel with a screendump. */
#include "scene.h"
#include "agent.h"
#include "firmware.h"

#define DRIVER		"udi_ramfb"
#define QUEUE		8		/* the driver's max_req */
#define MEMORY		0x800000UL	/* for pictures */
#define NO_PCI		0xFFFFFFFFU	/* the display is on no bus */

static scene_t s = { .id = "ramfb" };

static int
open_display(void)
{
	const udi_x_display_bind_cb_t *i = s.info = screen_find(NO_PCI, &s.unit);
	screen_cb_t cb;
	unsigned st;

	if (!i)
		return mk_fail("ramfb: no driver is bound");
	if (i->caps != (UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP) ||
	    i->formats != UDI_X_DISPLAY_FMT_MASK(XRGB) || i->fb_size != MEMORY ||
	    i->fb_regset != UDI_X_DISPLAY_NO_REGSET || i->max_req != QUEUE ||
	    i->max_width != 16000 || i->max_height != 12000 || i->n_connectors != 1)
		return mk_fail("ramfb: caps %x, formats %x, %u bytes, %ux%u", i->caps, i->formats,
			       i->fb_size, i->max_width, i->max_height);
	if (!connector(&s, 0, &cb, 0, 0))
		return 0;
	if (cb.conn.type != UDI_X_DISPLAY_CONN_VIRTUAL || cb.conn.n_modes != 9)
		return mk_fail("ramfb: connector type %u, %u modes", cb.conn.type, cb.conn.n_modes);
	memset(&cb, 0, sizeof cb);
	st = screen_request(s.unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.count != 8 || cb.modes.total != 9 ||
	    cb.modes.mode[0].hdisplay != 1024 || cb.modes.mode[0].vdisplay != 768 ||
	    !(cb.modes.mode[0].flags & UDI_X_DISPLAY_MODE_PREFERRED))
		return mk_fail("ramfb: modes: status %x, %u of %u, %ux%u first", st, cb.modes.count,
			       cb.modes.total, cb.modes.mode[0].hdisplay, cb.modes.mode[0].vdisplay);
	memset(&cb, 0, sizeof cb);
	cb.modes.start = 8;
	st = screen_request(s.unit, UDI_X_DISPLAY_MODES_CB_NUM, &cb, 0, 0);
	if (st != UDI_OK || cb.modes.count != 1 || cb.modes.mode[0].hdisplay != 1920)
		return mk_fail("ramfb: last mode: status %x, %u, %ux%u", st, cb.modes.count,
			       cb.modes.mode[0].hdisplay, cb.modes.mode[0].vdisplay);
	return mk_pass("ramfb bound: 9 modes, 1024x768 first");
}

static int
without_mode(void)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };

	if (scene_flush(&s, 1, &r, 4) != UDI_STAT_INVALID_STATE ||
	    flip(&s, 0) != UDI_STAT_INVALID_STATE ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3) != UDI_STAT_INVALID_STATE)
		return mk_fail("ramfb: a flush, flip or DPMS without a mode was not refused");
	return screen_is(&s, "first") &&
	       mk_pass("ramfb: flush, flip and DPMS refused without a mode");
}

static int
drawing(void)
{
	return picture(&s, 1024, 768, XRGB, 1) && one_pixel(&s, 321, 123) &&
	       one_pixel(&s, 1023, 767) && rectangles(&s, 2) &&
	       mk_pass("ramfb: a picture, single pixels and four rectangles at once");
}

/* The limits of the device, which refuses a picture without a word, and the
 * largest mode in the driver's list. */
static int
sizes(void)
{
	return picture(&s, 16, 16, XRGB, 6) && picture(&s, 16000, 16, XRGB, 7) &&
	       picture(&s, 16, 12000, XRGB, 8) && picture(&s, 641, 479, XRGB, 9) &&
	       mk_pass("ramfb: 16x16, 16000x16, 16x12000 and 641x479") &&
	       picture(&s, 1920, 1080, XRGB, 10) && one_pixel(&s, 1919, 1079) &&
	       mk_pass("ramfb: 1920x1080");
}

static int
refusals(void)
{
	static const struct {
		unsigned w, h, fmt;
		unsigned long offset, pitch;
		unsigned st;
	} bad[] = {
		{ 640, 480, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, R565, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 0, 0, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 15, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 15, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 16001, 16, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 16, 12001, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 16000, 12000, XRGB, 0, 0, UDI_STAT_INVALID_STATE },
		{ 1920, 1093, XRGB, 0, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 640 * 4 - 4, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 640 * 4 + 2, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0, 0xFFFFFFFCUL, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 2, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, MEMORY, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, MEMORY - 640 * 480 * 4 + 4, 0, UDI_STAT_INVALID_STATE },
		{ 640, 480, XRGB, 0xFFFFFFFCUL, 0, UDI_STAT_INVALID_STATE }
	};
	screen_cb_t cb;
	unsigned i, st;

	if (!picture(&s, 800, 600, XRGB, 11))
		return 0;
	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = try_mode(&s, bad[i].w, bad[i].h, bad[i].fmt, bad[i].offset, bad[i].pitch);
		if (st != bad[i].st)
			return mk_fail("ramfb: bad mode %u: status %x, not %x", i, st, bad[i].st);
	}
	if (!bad_flushes(&s, UDI_STAT_NOT_SUPPORTED))	/* no data: nothing is mapped */
		return 0;
	memset(&cb, 0, sizeof cb);
	cb.conn.connector = 1;
	st = screen_request(s.unit, UDI_X_DISPLAY_CONN_CB_NUM, &cb, 0, 0);
	if (st != UDI_STAT_NOT_UNDERSTOOD ||
	    control(&s, UDI_X_DISPLAY_CTRL_DPMS, 4) != UDI_STAT_NOT_UNDERSTOOD ||
	    control(&s, UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1) != UDI_STAT_NOT_SUPPORTED ||
	    control(&s, UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("ramfb: a bad connector or control request was not refused");
	return connector(&s, 1, 0, 0, 0) && screen_is(&s, "shows") &&
	       mk_pass("ramfb: bad modes, flushes and control requests refused");
}

/* Two pictures in the memory, with padded lines. */
static int
buffers(void)
{
	const unsigned long pitch = 640 * 4 + 52, size = 479 * pitch + 640 * 4;
	const unsigned long back = MEMORY - size;
	static const unsigned long bad[] = { 2, 0xFFFFFFFCUL };
	unsigned i, st;

	/* black first, not what the last picture left there */
	if (!mode(&s, 640, 480, XRGB, 0, pitch) || !screen_is(&s, "shows") ||
	    !paint(&s, 0, 0, 640, 480, 20) || !screen_is(&s, "shows"))
		return 0;
	st = flip(&s, back);
	if (st != UDI_OK)
		return mk_fail("ramfb: flip: status %x", st);
	if (!paint(&s, 0, 0, 640, 480, 21) || !screen_is(&s, "shows"))
		return 0;
	for (i = 0; i < 2; i++)
		if ((st = flip(&s, bad[i])) != UDI_STAT_INVALID_STATE)
			return mk_fail("ramfb: flip to %lx: status %x", bad[i], st);
	if ((st = flip(&s, back + 4)) != UDI_STAT_INVALID_STATE)
		return mk_fail("ramfb: flip past the end: status %x", st);
	if (!screen_is(&s, "shows"))
		return 0;
	st = flip(&s, 0);
	if (st != UDI_OK)
		return mk_fail("ramfb: flip back: status %x", st);
	mk_printf("DRAW: %s rect 0 0 640 480 20\n", s.id);
	return screen_is(&s, "shows") &&
	       mk_pass("ramfb: two pictures with %lu-byte lines, and flips", pitch);
}

static int
power(void)
{
	udi_x_display_rect_t r = { 5, 6, 70, 80 };
	unsigned st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 3);

	if (st != UDI_OK)
		return mk_fail("ramfb: DPMS off: status %x", st);
	if (!connector(&s, 0, 0, 0, 0) || !screen_is(&s, "off"))
		return 0;
	/* drawn in the dark, seen afterwards */
	if (!paint(&s, r.x, r.y, r.w, r.h, 23) || !screen_is(&s, "off"))
		return 0;
	st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("ramfb: DPMS on: status %x", st);
	return connector(&s, 1, 0, 0, 0) && screen_is(&s, "shows") &&
	       mk_pass("ramfb: DPMS off and on");
}

/* The firmware takes the screen while the driver sleeps, as it may while the
 * machine does. The resume takes it back. */
static int
interrupted(void)
{
	unsigned st = agent_power(DRIVER, 0);

	if (st != UDI_OK)
		return mk_fail("ramfb: suspend: status %x", st);
	if (!firmware_shows(320, 200))
		return mk_fail("ramfb: the firmware cannot write");
	if (!screen_is(&s, "firmware"))
		return 0;
	st = agent_power(DRIVER, 1);
	return st == UDI_OK ? 1 : mk_fail("ramfb: resume: status %x", st);
}

/* The state after a resume is the one before, whether lit or dark. */
static int
firmware(void)
{
	unsigned st;

	if (!interrupted() || !connector(&s, 1, 0, 0, 0) || !screen_is(&s, "shows"))
		return 0;
	st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 1);
	if (st != UDI_OK)
		return mk_fail("ramfb: DPMS standby: status %x", st);
	if (!interrupted() || !connector(&s, 0, 0, 0, 0) || !screen_is(&s, "off"))
		return 0;
	st = control(&s, UDI_X_DISPLAY_CTRL_DPMS, 0);
	if (st != UDI_OK)
		return mk_fail("ramfb: DPMS on after a resume: status %x", st);
	return screen_is(&s, "shows") &&
	       mk_pass("ramfb: resume after the firmware has used the screen, lit and dark");
}

/* Requests wait while the driver is suspended. */
static int
sleep(void)
{
	static const udi_x_display_rect_t one[1] = { { 100, 100, 50, 50 } };
	unsigned st = agent_power(DRIVER, 0), ok, other;

	if (st != UDI_OK || !screen_is(&s, "off"))
		return st == UDI_OK ? 0 : mk_fail("ramfb: suspend: status %x", st);
	if (!burst(&s, 1, 1, one, 24))
		return mk_fail("ramfb: suspend: not sent");
	mk_udi_run(100);
	if (screen_done(s.unit, 0, &st, 0, 0))
		return mk_fail("ramfb: a flush was answered during suspend: status %x", st);
	st = agent_power(DRIVER, 1);
	if (st != UDI_OK)
		return mk_fail("ramfb: resume: status %x", st);
	if (!collect(&s, 1, UDI_STAT_TERMINATED, &ok, &other) || ok != 1)
		return 0;
	burst_shows(&s, 0, 1, one, 24);
	return screen_is(&s, "shows") && mk_pass("ramfb: suspend and resume");
}

static int
off(void)
{
	unsigned st = dark(&s);

	if (st != UDI_OK || flip(&s, 0) != UDI_STAT_INVALID_STATE)
		return mk_fail("ramfb: mode off: status %x, or a flip afterwards", st);
	return connector(&s, 0, 0, 0, 0) && screen_is(&s, "off") && interrupted() &&
	       connector(&s, 0, 0, 0, 0) && screen_is(&s, "off") &&
	       mk_pass("ramfb: the screen is off, also after a resume");
}

static const udi_x_display_rect_t one[1] = { { 8, 9, 90, 60 } };

/* A flip, which waits for udi_fwcfg, and flushes behind it, all sent while the
 * driver does not run. The flip has slot 11. */
#define FLIP_SLOT	11
static int
pile_up(unsigned flushes, unsigned seed)
{
	screen_cb_t cb;

	memset(&cb, 0, sizeof cb);
	if (!screen_hold(s.unit))
		return 0;
	if (screen_start(s.unit, FLIP_SLOT, UDI_X_DISPLAY_FLIP_CB_NUM, &cb, 0, 0) != 0 ||
	    !burst(&s, flushes, 1, one, seed)) {
		screen_release();
		return 0;
	}
	mk_udi_run(20);
	return 1;
}

static int
flipped(void)
{
	unsigned st = ~0U;

	return screen_done(s.unit, FLIP_SLOT, &st, 0, 0) && st == UDI_OK ? 1 :
	       mk_fail("ramfb: the flip in front: status %x", st);
}

/* The queue takes max_req requests in order. More are turned away. */
static int
queue(void)
{
	unsigned ok, busy;

	if (!picture(&s, 640, 480, XRGB, 30))
		return 0;
	if (!pile_up(QUEUE + 2, 40))
		return mk_fail("ramfb: queue: not sent");
	screen_release();
	if (!collect(&s, QUEUE + 2, UDI_STAT_BUSY, &ok, &busy) || !flipped())
		return 0;
	if (ok != QUEUE - 1)
		return mk_fail("ramfb: queue: %u flushes done, %u turned away", ok, busy);
	burst_shows(&s, QUEUE - 2, 1, one, 40);
	return screen_is(&s, "shows") &&
	       mk_pass("ramfb: a flip and %u flushes at once in order, %u turned away", ok, busy);
}

/* After an unbind the screen has the firmware's picture again. If there was
 * none, it has the small one, whose memory is somebody else's by now. */
static int
given_back(void)
{
#ifdef __x86_64__
	return screen_is(&s, "again");
#else
	return screen_is(&s, "small");
#endif
}

/* Unload the driver and load it again, twice. It finds what the instance before
 * has left. */
static int
rebind(void)
{
	unsigned long heap[2];
	unsigned k, st;

	for (k = 0; k < 2; k++) {
		agent_unload(DRIVER);
		st = agent_load(DRIVER);
		if (st != UDI_OK || mk_bound(DRIVER) != 1)
			return mk_fail("ramfb bound again: status %x", st);
		if (!given_back() || !open_display() || !picture(&s, 640, 480, XRGB, 60 + k))
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	return heap[0] == heap[1] ? mk_pass("ramfb bound again, twice, with the same heap in use") :
	       mk_fail("ramfb bound again: heap %lu -> %lu", heap[0], heap[1]);
}

/* The file has a picture that the device refuses. The driver cannot know that,
 * but it must not leave its own on the screen when it goes. */
static int
useless(void)
{
	mk_u8 before[28];
	unsigned st;

	agent_unload(DRIVER);
	if (!firmware_get(before) || !firmware_shows(20000, 100))
		return mk_fail("ramfb: the firmware cannot write");
	st = agent_load(DRIVER);
	if (st != UDI_OK || mk_bound(DRIVER) != 1)
		return mk_fail("ramfb bound after a useless picture: status %x", st);
	if (!open_display() || !picture(&s, 640, 480, XRGB, 70))
		return 0;
	agent_unload(DRIVER);
	if (!screen_is(&s, "small"))
		return 0;
	/* for the checks that follow */
	if (!firmware_put(before) || (st = agent_load(DRIVER)) != UDI_OK)
		return mk_fail("ramfb bound again: status %x", st);
	return given_back() && open_display() &&
	       mk_pass("ramfb unbound after a picture that the device refuses");
}

/* Unbind udi_fwcfg, which takes ramfb along, while the queue is full. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ok, stopped;

	if (!pile_up(QUEUE - 1, 50))
		return mk_fail("ramfb: unbind: not sent");
	if (!mk_unbind_start("udi_fwcfg"))
		return mk_fail("ramfb: unbind did not start");
	mk_udi_run(20);
	screen_release();
	if (!mk_wait(mk_unbind_done, 5000) || mk_bound("udi_fwcfg") || mk_bound(DRIVER))
		return mk_fail("ramfb: unbind did not finish");
	if (!collect(&s, QUEUE - 1, UDI_STAT_TERMINATED, &ok, &stopped) || !flipped())
		return 0;
	if (stopped != QUEUE - 1)
		return mk_fail("ramfb: unbind: %u flushes done, %u terminated", ok, stopped);
	if (mk_udi_heap_used() + MEMORY > heap)
		return mk_fail("ramfb: unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return given_back() &&
	       mk_pass("ramfb unbound: the flip done, %u flushes terminated", stopped);
}

/* The file takes no writes. The driver notices with the first mode. */
static void
readonly(void)
{
	unsigned st, i;

	for (i = 0; i < 2; i++) {
		st = try_mode(&s, 640, 480, XRGB, 0, 0);
		if (st != UDI_STAT_HW_PROBLEM) {
			mk_fail("ramfb: mode with a read-only file: status %x", st);
			return;
		}
		if (!connector(&s, 0, 0, 0, 0))
			return;
	}
	mk_pass("ramfb: a mode is refused twice when the write fails");
	if (!mk_unbind(DRIVER, 5000) || mk_bound(DRIVER))
		mk_fail("ramfb: unbind did not finish");
	else
		mk_pass("ramfb unbound");
}

static void
test(void)
{
	const char *v = mk_variant();

	mk_udi_report();
	if (is(v, "absent") || is(v, "size")) {
		if (mk_bound(DRIVER) || mk_bound("screenmap"))
			mk_fail("ramfb: bound without the device");
		else
			mk_pass("ramfb: refused without the device");
		return;
	}
	if (!open_display())
		return;
	if (is(v, "readonly")) {
		readonly();
		return;
	}
	(void)(without_mode() && drawing() && sizes() && refusals() && buffers() && power() &&
	       sleep() && firmware() && off() && rebind() && useless() && queue() && unbind());
}

#ifdef __x86_64__
static const mk_isa_dev_t isa[] = {
	{ .vendor = 0x5145, .device = 0x0002, .reg = { { 0x510, 12, 0 } } },
	{ 0 }
};
MK_GROUP = { .name = "ramfb", .test = test, .skip = "displaymap", .isa = isa };
#else
MK_GROUP = { .name = "ramfb", .test = test, .skip = "displaymap",
	     .compatible = "qemu,fw-cfg-mmio" };
#endif
