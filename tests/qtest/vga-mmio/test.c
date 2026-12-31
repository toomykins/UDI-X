/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_vga on the VGA of QEMU's Acer PICA-61. The test keeps its own copy of
 * the picture in the client's colours. From that it computes what a screendump
 * has to show, where the VGA sends each pixel twice and each line twice, and
 * what each byte of the video memory has to be.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_VERSION	0x101
#include <udi.h>
#include "boards/pica61.h"
#include "qt_display.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565
#define W	320
#define H	200
#define DUMP	(2 * W * 2 * H * 3)

static uint8_t canvas[H][W][3];			/* 8 bits per colour */
static uint8_t dump[DUMP];
static unsigned format;

static uint8_t vga_in(unsigned port) { return (uint8_t)qt_read(PICA61_VGA_PORTS + port, 1, QT_LITTLE); }
static void vga_out(unsigned port, unsigned v) { qt_write(PICA61_VGA_PORTS + port, 1, QT_LITTLE, v); }
static uint8_t vga_reg(unsigned port, unsigned index)
{
	vga_out(port, index);
	return vga_in(port + 1);
}

static unsigned bytes(void) { return format == XRGB ? 4 : 2; }

/* ---- what has to be on the screen ------------------------------------------ */

/* The nearest of max + 1 evenly spaced levels, by looking at all of them. */
static unsigned nearest(unsigned v, unsigned max)
{
	unsigned k, best = 0;

	for (k = 1; k <= max; k++)
		if (abs((int)(k * 255) - (int)(v * max)) < abs((int)(best * 255) - (int)(v * max)))
			best = k;
	return best;
}

static unsigned colour(const uint8_t *p)
{
	return nearest(p[0], 7) << 5 | nearest(p[1], 7) << 2 | nearest(p[2], 3);
}

/* A level as the DAC has it, in 6 bits, and as QEMU shows that in 8. */
static uint8_t shown(unsigned level, unsigned max)
{
	unsigned six = level * 63 / max;

	return (uint8_t)(six << 2 | (six & 1) << 1 | (six & 1));
}

static bool take_dump(void)
{
	char head[32] = "";
	static const char want[] = "P6\n640 400\n255\n";

	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, head, sizeof want - 1);
	if (!qt_check(!strcmp(head, want), "the screen has 640x400 dots"))
		return false;
	qt_load("screen.ppm", sizeof want - 1, dump, DUMP);
	return true;
}

/* The number of wrong pixels, in the screendump and in the video memory. */
static unsigned differences(unsigned *bad_x, unsigned *bad_y)
{
	unsigned x, y, i, c, wrong = 0;
	uint64_t memory = 0;
	uint8_t want[3];
	const uint8_t *p;

	for (y = 0; y < H; y++)
		for (x = 0; x < W; x++) {
			bool ok = true;

			if (x % 8 == 0)
				memory = qt_read(PICA61_VGA_MEMORY + y * W + x, 8, QT_LITTLE);
			c = colour(canvas[y][x]);
			want[0] = shown(c >> 5, 7);
			want[1] = shown(c >> 2 & 7, 7);
			want[2] = shown(c & 3, 3);
			for (i = 0; i < 4; i++) {
				p = dump + ((2 * y + i / 2) * 2 * W + 2 * x + i % 2) * 3;
				ok = ok && !memcmp(p, want, 3);
			}
			ok = ok && (memory >> x % 8 * 8 & 0xff) == c;
			if (!ok && !wrong++) {
				*bad_x = x;
				*bad_y = y;
			}
		}
	return wrong;
}

static void expect_screen(const char *what)
{
	unsigned x = 0, y = 0, wrong;

	if (!take_dump())
		return;
	wrong = differences(&x, &y);
	qt_check(!wrong, "%s: %u of %u pixels are wrong", what, wrong, W * H);
	if (wrong)
		qt_log("the first at %u,%u", x, y);
}

static void expect_dark(const char *what)
{
	unsigned i, lit = 0;

	if (qt_fault("still-lit")) {
		vga_in(0x3da);
		vga_out(0x3c0, 0x20);
	}
	if (!take_dump())
		return;
	for (i = 0; i < DUMP; i++)
		lit += dump[i] != 0;
	qt_check(!lit && (vga_reg(0x3c4, 1) & 0x20), "%s: the screen is black, with the video signal off", what);
}

/* ---- requests -------------------------------------------------------------- */

static unsigned set_mode(unsigned w, unsigned h, unsigned fmt, unsigned offset, unsigned *pitch)
{
	union qt_display_request r;
	unsigned st;

	memset(&r, 0, sizeof r);
	r.modeset.mode.hdisplay = r.modeset.width = (uint16_t)w;
	r.modeset.mode.vdisplay = r.modeset.height = (uint16_t)h;
	r.modeset.format = (uint8_t)fmt;
	r.modeset.fb_offset = offset;
	r.modeset.pitch = *pitch;
	st = qt_display_call(0, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);
	if (st == UDI_OK) {
		*pitch = r.modeset.pitch;
		format = fmt;
		memset(canvas, 0, sizeof canvas);
	}
	return st;
}

static unsigned off(void)
{
	union qt_display_request r;

	memset(&r, 0, sizeof r);
	r.modeset.flags = UDI_X_DISPLAY_MODESET_OFF;
	return qt_display_call(0, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);
}

static unsigned ctrl(unsigned op, unsigned value, unsigned connector)
{
	union qt_display_request r;

	memset(&r, 0, sizeof r);
	r.ctrl.op = (uint8_t)op;
	r.ctrl.value = value;
	r.ctrl.connector = (uint8_t)connector;
	return qt_display_call(0, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
}

static unsigned flip(void)
{
	union qt_display_request r;

	memset(&r, 0, sizeof r);
	return qt_display_call(0, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0);
}

static bool active(void)
{
	union qt_display_request r;
	unsigned st;

	memset(&r, 0, sizeof r);
	st = qt_display_call(0, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.conn.type == UDI_X_DISPLAY_CONN_VGA &&
		 r.conn.status == UDI_X_DISPLAY_STATUS_UNKNOWN && r.conn.n_modes == 1 && !r.conn.edid_buf,
		 "a VGA connector with one mode");
	return r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE;
}

/* Pixels for a rectangle, in the client's format, and in the canvas if show. */
static void pixels(const udi_x_display_rect_t *r, unsigned seed, uint8_t *to, bool show)
{
	size_t size = (size_t)r->w * r->h * bytes(), i;
	uint8_t c[3];

	qt_pattern(to, size, seed);
	for (i = 0; show && i < (size_t)r->w * r->h; i++) {
		const uint8_t *p = to + i * bytes();

		if (format == XRGB) {
			c[0] = p[2];
			c[1] = p[1];
			c[2] = p[0];
		} else {
			unsigned v = p[0] | p[1] << 8;

			c[0] = (uint8_t)((v >> 11) * 0x21 >> 2);
			c[1] = (uint8_t)((v >> 5 & 63) * 0x41 >> 4);
			c[2] = (uint8_t)((v & 31) * 0x21 >> 2);
		}
		memcpy(canvas[r->y + i / r->w][r->x + i % r->w], c, 3);
	}
}

/* n rectangles in one request, each with a seed of its own. */
static unsigned flush(unsigned n, const udi_x_display_rect_t *rect, unsigned seed)
{
	union qt_display_request r;
	size_t size = 0;
	uint8_t *data;
	unsigned i, st;

	for (i = 0; i < n; i++)
		size += (size_t)rect[i].w * rect[i].h * bytes();
	data = malloc(size);
	memset(&r, 0, sizeof r);
	r.flush.n_rects = (uint8_t)n;
	for (i = 0, size = 0; i < n; i++) {
		r.flush.rect[i] = rect[i];
		pixels(&rect[i], seed + i, data + size, true);
		size += (size_t)rect[i].w * rect[i].h * bytes();
	}
	if (qt_fault("changed-flush"))
		data[size / 2 / bytes() * bytes() + 1] ^= 0x80;
	st = qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, data, size);
	free(data);
	return st;
}

/* ---- the checks ------------------------------------------------------------- */

static const udi_x_display_rect_t whole = { 0, 0, W, H };

static bool described(void)
{
	const udi_x_display_bind_cb_t *b = qt_display_bound(0);
	union qt_display_request r;
	unsigned st;

	if (!qt_check(qt_bound("udi_vga") == 1 && b, "the driver and its client are bound"))
		return false;
	qt_check(b->caps == UDI_X_DISPLAY_CAP_FLUSH_DATA && b->fb_regset == UDI_X_DISPLAY_NO_REGSET &&
		 b->formats == (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(RGB565)) &&
		 b->max_width == W && b->max_height == H && b->max_req == 8 && b->n_connectors == 1,
		 "a display of %ux%u that only takes pixels", b->max_width, b->max_height);
	memset(&r, 0, sizeof r);
	st = qt_display_call(0, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.modes.total == 1 && r.modes.count == 1 && r.modes.mode[0].hdisplay == W &&
		 r.modes.mode[0].vdisplay == H && (r.modes.mode[0].flags & UDI_X_DISPLAY_MODE_PREFERRED),
		 "its mode is %ux%u", r.modes.mode[0].hdisplay, r.modes.mode[0].vdisplay);
	memset(&r, 0, sizeof r);
	r.modes.start = 1;
	st = qt_display_call(0, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.modes.count == 0, "and there is no second one");
	return true;
}

/* Every colour of the palette, and the edges between them. */
static void colours(void)
{
	static uint8_t data[W * H * 4];
	union qt_display_request r;
	unsigned x, y;

	for (y = 0; y < H; y++)
		for (x = 0; x < W; x++) {
			uint8_t *p = data + (y * W + x) * 4;

			canvas[y][x][0] = p[2] = (uint8_t)(x < 256 ? x : 255);
			canvas[y][x][1] = p[1] = (uint8_t)(y < 128 ? 2 * y + (x & 1) : x);
			canvas[y][x][2] = p[0] = (uint8_t)(y * 5 + x / 7);
			p[3] = (uint8_t)x;			/* X: ignored */
		}
	memset(&r, 0, sizeof r);
	r.flush.n_rects = 1;
	r.flush.rect[0] = whole;
	qt_check(qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, data, sizeof data) == UDI_OK, "ramps of colour");
	expect_screen("ramps of colour");
}

/* What a monitor would get. QEMU does not look at most of this. A PC's 400 line
 * modes have 449 lines of 800 dots of 25.175 MHz, and tell the monitor their
 * height by a negative horizontal and a positive vertical sync. */
static void timing(void)
{
	unsigned c[25], i, high, misc = vga_in(0x3cc), sync, back;

	for (i = 0; i < 25; i++)
		c[i] = vga_reg(0x3d4, i);
	high = c[7];
	sync = c[0x10] | (high & 4) << 6 | (high & 0x80) << 2;
	back = c[0x15] | (high & 8) << 5 | (c[9] & 0x20) << 4;
	qt_check((c[1] + 1) * 8 == 2 * W && (c[0] + 5) * 8 == 800 && c[1] < c[2] && c[2] <= c[4] && c[4] < c[0] &&
		 (c[0x12] | (high & 2) << 7 | (high & 0x40) << 3) + 1 == 2 * H &&
		 (c[6] | (high & 1) << 8 | (high & 0x20) << 4) + 2 == 449 &&
		 back >= 2 * H - 1 && back < sync && sync < 447 && (c[9] & 0x1f) == 1 &&
		 (misc & 0xcf) == 0x43 && vga_reg(0x3c4, 0) == 3,
		 "the timing is that of 400 lines at 70 Hz, and the sequencer runs");
}

static void draw(unsigned fmt, unsigned seed)
{
	static const udi_x_display_rect_t rects[4] = {
		{ 0, 0, 1, 200 }, { 319, 199, 1, 1 }, { 33, 7, 101, 53 }, { 100, 40, 219, 3 }
	};
	unsigned pitch = 0;

	qt_check(set_mode(W, H, fmt, 0, &pitch) == UDI_OK && pitch == W * bytes(), "%u bits: %u bytes a line",
		 8 * bytes(), pitch);
	expect_screen("a new mode is black");
	timing();
	qt_check(flush(1, &whole, seed) == UDI_OK, "a whole screen");
	if (qt_fault("changed-colour")) {
		vga_out(0x3c8, 0x92);		/* takes effect with the third byte */
		vga_out(0x3c9, 35);
		vga_out(0x3c9, 36);
		vga_out(0x3c9, 42);
	}
	expect_screen("a whole screen");
	qt_check(flush(4, rects, seed + 1) == UDI_OK, "four rectangles");
	expect_screen("four rectangles");
	qt_check(active(), "the connector is lit");
}

static void refusals(void)
{
	static uint8_t data[W * 4 * 4];
	static const struct {
		unsigned w, h, fmt, offset, pitch, st;
	} modes[] = {
		{ W, H, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ W, H, 3, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 640, 480, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ W, 240, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ 0, 0, XRGB, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ W, H, XRGB, 4, 0, UDI_STAT_INVALID_STATE },
		{ W, H, XRGB, 0, W * 2, UDI_STAT_INVALID_STATE },
		{ W, H, RGB565, 0, W * 4, UDI_STAT_INVALID_STATE },
	};
	static const struct {
		unsigned n;
		udi_x_display_rect_t r;
		unsigned size, st;
	} flushes[] = {
		{ 0, { 0, 0, 1, 1 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 5, { 0, 0, 1, 1 }, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 1, 0, W, 1 }, W * 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, H - 1, W, 2 }, W * 8, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 65535, 0, 2, 1 }, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 65535, 1, 2 }, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 0, 1 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 1, 0 }, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, W, 2 }, W * 8 - 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 2, { 0, 0, W, 1 }, W * 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, { 0, 0, 1, 1 }, 0, UDI_STAT_NOT_SUPPORTED },
	};
	union qt_display_request r;
	unsigned i, k, st, pitch, good = 0;

	memset(data, 0xff, sizeof data);
	for (i = 0; i < sizeof modes / sizeof modes[0]; i++) {
		pitch = modes[i].pitch;
		st = set_mode(modes[i].w, modes[i].h, modes[i].fmt, modes[i].offset, &pitch);
		if (st == modes[i].st)
			good++;
		else
			qt_log("mode %u: status 0x%x", i, st);
	}
	qt_check(good == i, "%u of %u bad modes are refused", good, i);
	for (i = good = 0; i < sizeof flushes / sizeof flushes[0]; i++) {
		memset(&r, 0, sizeof r);
		r.flush.n_rects = (uint8_t)flushes[i].n;
		for (k = 0; k < 4; k++)
			r.flush.rect[k] = flushes[i].r;
		st = qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, flushes[i].size ? data : NULL, flushes[i].size);
		if (st == flushes[i].st)
			good++;
		else
			qt_log("flush %u: status 0x%x", i, st);
	}
	qt_check(good == i, "%u of %u bad flushes are refused", good, i);
	memset(&r, 0, sizeof r);
	r.conn.connector = 1;
	qt_check(qt_display_call(0, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 ctrl(UDI_X_DISPLAY_CTRL_DPMS, 4, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 ctrl(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1, 0) == UDI_STAT_NOT_SUPPORTED &&
		 ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 flip() == UDI_STAT_NOT_SUPPORTED, "bad connectors and control requests, and flips, are refused");
	expect_screen("after the refusals");
}

static void power(void)
{
	udi_x_display_rect_t r = { 50, 60, 70, 80 };

	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3, 0) == UDI_OK && !active(), "DPMS off");
	expect_dark("DPMS off");
	qt_check(flush(1, &r, 60) == UDI_OK, "pixels for a dark screen");
	expect_dark("pixels for a dark screen");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0, 0) == UDI_OK && active(), "DPMS on");
	expect_screen("DPMS on");
	qt_check(off() == UDI_OK && !active(), "mode off");
	expect_dark("mode off");
	qt_check(flush(1, &r, 61) == UDI_STAT_INVALID_STATE &&
		 ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0, 0) == UDI_STAT_INVALID_STATE, "no flush or DPMS without a mode");
}

/* Flushes at once, each of four columns of pixels. The driver takes 50 steps
 * for one, which is more than UDI runs without a break. The driver is paused
 * until all have been sent, so it sees the others at its first break. */
#define BURST	QT_DISPLAY_REQUESTS
static const udi_x_display_rect_t columns[4] = {
	{ 8, 0, 1, H }, { 11, 0, 1, H }, { 200, 0, 1, H }, { 319, 0, 1, H }
};
static union qt_display_request burst_r[BURST];
static uint8_t burst_data[BURST][4 * H * 4];

static void burst_pixels(unsigned k, unsigned seed, bool show)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		pixels(&columns[i], seed + 4 * k + i, burst_data[k] + i * H * bytes(), show);
}

static void burst(unsigned n, unsigned seed, bool and_unbind)
{
	unsigned k, sent = 0;

	qt_check(qt_display_pause(0, 1), "the driver is busy elsewhere");
	for (k = 0; k < n; k++) {
		memset(&burst_r[k], 0, sizeof burst_r[k]);
		burst_r[k].flush.n_rects = 4;
		memcpy(burst_r[k].flush.rect, columns, sizeof columns);
		burst_pixels(k, seed, false);
		sent += (unsigned)qt_display_send(0, k, UDI_X_DISPLAY_FLUSH_CB_NUM, &burst_r[k], burst_data[k],
						  4 * H * bytes());
	}
	qt_run(1000);
	if (and_unbind)
		qt_unbind_start("udi_vga");
	qt_run(1000);
	for (k = 0; k < n; k++)
		sent -= (unsigned)qt_display_done(0, k, &seed);
	qt_check(sent == n, "%u flushes at once", sent);
	qt_display_pause(0, 0);
}

/* How many were done and how many ended with other. The last one done is in
 * the canvas afterwards. */
static void collect(unsigned n, unsigned seed, unsigned other, unsigned *ok, unsigned *with)
{
	unsigned k, st;

	*ok = *with = 0;
	for (k = 0; k < n; k++) {
		if (!QT_WAIT(qt_display_done(0, k, &st), 10000))
			qt_fatal("no answer to flush %u", k);
		if (st == UDI_OK) {
			++*ok;
			burst_pixels(k, seed, true);
		}
		*with += st == other;
	}
}

static void queue(void)
{
	unsigned ok, busy, pitch = 0;

	qt_check(set_mode(W, H, XRGB, 0, &pitch) == UDI_OK, "a mode for the queue");
	burst(BURST, 100, false);
	collect(BURST, 100, UDI_STAT_BUSY, &ok, &busy);
	qt_check(ok == 8 && busy == BURST - 8, "%u flushes are done, %u turned away", ok, busy);
	expect_screen("after the queue");
}

static void unbind(void)
{
	unsigned ok, ended;

	burst(8, 200, true);
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("udi_vga"), "the driver unbinds");
	collect(8, 200, UDI_STAT_TERMINATED, &ok, &ended);
	qt_check(ok == 1 && ended == 7, "%u flush was done, %u terminated", ok, ended);
	expect_screen("the picture stays");
}

/* The next driver finds a lit screen, and a VGA that does not answer. */
static void again(void)
{
	unsigned pitch = 0;

	qt_rescan();
	qt_check(qt_bound("udi_vga") == 1 && qt_display_bound(0), "the driver binds again");
	expect_screen("and leaves the picture alone");
	qt_check(flush(1, &whole, 1) == UDI_STAT_INVALID_STATE, "it has no mode yet");
	/* Firmware for a monochrome screen has the status port elsewhere. */
	vga_out(0x3c2, vga_in(0x3cc) & ~1u);
	qt_check(off() == UDI_OK && !active(), "off, without a mode of its own");
	expect_dark("a monochrome screen of the firmware");
	/* The first read of the sequencer's data port checks the mode. */
	qt_inject("vga", 0, 0x3c5, 0, 1);
	qt_check(set_mode(W, H, XRGB, 0, &pitch) == UDI_STAT_HW_PROBLEM && !active(),
		 "a mode that does not reach the registers is an error");
	qt_check(set_mode(W, H, RGB565, 0, &pitch) == UDI_OK && flush(1, &whole, 9) == UDI_OK, "the next one works");
	expect_screen("after the error");
	qt_inject("vga", 0, 0x3c4, 0xff, ~0u);
	qt_rescan();
	qt_check(!qt_bound("udi_vga"), "it refuses registers that read as all ones");
	qt_inject("vga", 0, 0x3c4, 0, ~0u);
	qt_rescan();
	qt_check(!qt_bound("udi_vga"), "or as zero");
	qt_inject("vga", 0, 0x3c4, 0, 0);
	qt_rescan();
	qt_check(qt_bound("udi_vga") == 1, "it binds when they are back");
}

static void run(void)
{
	udi_x_display_rect_t r = { 0, 0, 1, 1 };

	format = XRGB;
	if (!described())
		return;
	qt_check(!active() && flush(1, &r, 1) == UDI_STAT_INVALID_STATE, "no mode is set yet");
	memset(canvas, 0, sizeof canvas);
	draw(RGB565, 10);
	draw(XRGB, 20);
	colours();
	refusals();
	power();
	queue();
	unbind();
	again();
}

/* Registers four bytes apart, as other boards have them: QEMU's device on
 * this board does not, so this driver has to miss it. */
static const struct qt_device spread = {
	.name = "vga", .compatible = { "vga-mmio" },
	.regs = { { .base = PICA61_VGA_PORTS, .size = 0x100000, .widths = 1 },
		  { .base = PICA61_VGA_WINDOW, .size = 0x20000, .widths = 1 | 4 } },
	.attrs = { QT_U32("plat_reg_shift", 2) },
};
static void run_spread(void) { qt_check(!qt_bound("udi_vga"), "no VGA where the registers would be 4 bytes apart"); }

const struct qt_case qt_cases[] = {
	{ .name = "big-endian", .board = &pica61, .devices = QT_DEVICES(&pica61_vga), .run = run },
	{ .name = "little-endian", .board = &pica61el, .devices = QT_DEVICES(&pica61_vga), .run = run },
	{ .name = "spread", .board = &pica61, .devices = QT_DEVICES(&spread), .run = run_spread },
	{0}
};
