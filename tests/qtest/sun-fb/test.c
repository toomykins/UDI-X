/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sunfb on QEMU's TCX with 8 and 24 bits and on its cgthree. A canvas in this
 * file says what the screen has to show, and QEMU's screendump what it does
 * show. The colours of an 8-bit screen are worked out here by search.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "qt_display.h"
#include "boards/sun4m.h"

#define XRGB	UDI_X_DISPLAY_FMT_XRGB8888
#define RGB565	UDI_X_DISPLAY_FMT_RGB565
#define MAX_W	1152
#define MAX_H	900

/* ---- the devices --------------------------------------------------------------- */

static void watch(uint32_t offset, uint8_t *b, unsigned width_, bool write);

/* The register sets of the PROM's "reg" property, where QEMU has them. */
#define TCX_REGS(base_, thc) { \
	{ .base = (base_) + 0x00800000, .size = 0x100000, .extra = watch },	/* DFB8 */ \
	{ .base = (base_) + 0x02000000, .size = 0x400000, .extra = watch },	/* DFB24 */ \
	{ .base = (base_) + 0x04000000, .size = 0x800000, .widths = 8, .extra = watch },	/* STIP */ \
	{ .base = (base_) + 0x06000000, .size = 0x800000, .widths = 8 },	/* BLIT */ \
	{ .base = (base_) + 0x0a000000, .size = 0x400000 },		/* RDFB32 */ \
	{ .base = (base_) + 0x0c000000, .size = 0x800000, .widths = 8, .extra = watch },	/* RSTIP */ \
	{ .base = (base_) + 0x0e000000, .size = 0x800000, .widths = 8 },	/* RBLIT */ \
	{ .base = (base_) + 0x00700000, .size = 0x1000, .widths = 4 },	/* TEC */ \
	{ .base = (base_) + 0x00200000, .size = 0x10, .widths = 4 },	/* CMAP */ \
	{ .base = (base_) + (thc), .size = 0x1000, .widths = 4 },		/* THC */ \
	{ .base = (base_), .size = 0x10000 },				/* ROM */ \
	{ .base = (base_) + 0x00240000, .size = 0x4000, .widths = 4 },	/* DHC */ \
	{ .base = (base_) + 0x00280000, .size = 0x8000, .widths = 4 } }	/* ALT */
#define SIZE(w, h, line) QT_U32("width", w), QT_U32("height", h), QT_U32("linebytes", line)

#define SS5_FB	0x50000000u
#define SS20_FB	0xe20000000u

static const struct qt_device tcx = {
	.name = "fb", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS5_FB, 0x300000),
	.irqs = { QT_LINE(11) }, .attrs = { SIZE(1024, 768, 1024), QT_BOOL("tcx-8-bit", 1) },
};
static const struct qt_device ss20_tcx = {
	.name = "fb", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS20_FB, 0x300000),
	.irqs = { QT_LINE(11) }, .attrs = { SIZE(1024, 768, 1024), QT_BOOL("tcx-8-bit", 1) },
};
static const struct qt_device s24 = {
	.name = "fb", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS5_FB, 0x301000),
	.irqs = { QT_LINE(11) }, .attrs = { SIZE(1024, 768, 1024) },
};
#define CG3_REGS	{ { .base = SS5_FB, .size = 0x1000000, .extra = watch } }
static const struct qt_device cg3 = {
	.name = "fb", .compatible = { "cgthree" }, .regs = CG3_REGS,
	.irqs = { QT_LINE(11) }, .attrs = { SIZE(1024, 768, 1024) },
};
static const struct qt_device cg3_large = {		/* and no linebytes */
	.name = "fb", .compatible = { "cgthree" }, .regs = CG3_REGS,
	.irqs = { QT_LINE(11) }, .attrs = { QT_U32("width", 1152), QT_U32("height", 900) },
};
static const struct qt_device cg3_polled = {
	.name = "fb", .compatible = { "cgthree" }, .regs = CG3_REGS, .attrs = { SIZE(1024, 768, 1024) },
};

static const struct qt_device *fb(void) { return qt_case->devices[0]; }
static bool is_cg3(void) { return !strcmp(fb()->compatible[0], "cgthree"); }
static bool is_s24(void) { return fb() == &s24; }
static unsigned width(void) { return fb()->attrs[0].value; }
static unsigned height(void) { return fb()->attrs[1].value; }

/* ---- registers ------------------------------------------------------------------ */

#define CTRL	0x400010
#define STATUS	0x400011
#define THC	9
#define MISC	0x818

static uint32_t control(void)
{
	return (uint32_t)(is_cg3() ? qt_read(SS5_FB + CTRL, 1, QT_BIG) : qt_read(fb()->regs[THC].base + MISC, 4, QT_BIG));
}
static void set_control(uint32_t v)
{
	if (is_cg3())
		qt_write(SS5_FB + CTRL, 1, QT_BIG, v);
	else
		qt_write(fb()->regs[THC].base + MISC, 4, QT_BIG, v);
}
static bool video(void) { return control() & (is_cg3() ? 0x40 : 0x400); }
static bool interrupts_on(void) { return control() & (is_cg3() ? 0x80 : 0x20); }
/* The driver's next read of the control register returns this. */
static void inject_control(uint32_t v)
{
	qt_inject("fb", is_cg3() ? 0 : THC, is_cg3() ? CTRL : MISC, v, 1);
}

/* A pixel, or the memory behind the picture. */
static uint64_t pixel_at(uint32_t n)
{
	return is_cg3() ? SS5_FB + 0x800000 + n : is_s24() ? s24.regs[1].base + 4 * n : fb()->regs[0].base + n;
}

static void set_colour(unsigned index, uint8_t r, uint8_t g, uint8_t b)
{
	uint64_t dac = is_cg3() ? SS5_FB + 0x400000 : fb()->regs[8].base;
	unsigned width_ = is_cg3() ? 1 : 4, shift = is_cg3() ? 0 : 24;

	if (is_cg3())
		qt_write(dac, 4, QT_BIG, index);
	else
		qt_write(dac, 4, QT_BIG, index << 24);
	qt_write(dac + 4, width_, QT_BIG, (uint32_t)r << shift);
	qt_write(dac + 4, width_, QT_BIG, (uint32_t)g << shift);
	qt_write(dac + 4, width_, QT_BIG, (uint32_t)b << shift);
}

/* ---- requests ------------------------------------------------------------------------ */

static udi_x_display_mode_t offered;

static unsigned modeset_as(const udi_x_display_mode_t *m, unsigned format, uint32_t offset, uint32_t *pitch)
{
	union qt_display_request r = { .modeset = { .mode = *m, .fb_offset = offset, .pitch = *pitch,
		.width = m->hdisplay, .height = m->vdisplay, .format = (udi_ubit8_t)format, .pipe = 9 } };
	unsigned st = qt_display_call(0, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);

	*pitch = r.modeset.pitch;
	return st;
}

static unsigned modeset(unsigned format)
{
	uint32_t pitch = 0;
	unsigned st = modeset_as(&offered, format, 0, &pitch);

	if (st == UDI_OK)
		qt_check(pitch == width() * (format == XRGB ? 4 : 2), "%u bytes a line", pitch);
	return st;
}

static unsigned modeset_off(void)
{
	union qt_display_request r = { .modeset = { .flags = UDI_X_DISPLAY_MODESET_OFF } };

	return qt_display_call(0, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0);
}

static unsigned ctrl(unsigned op, uint32_t value)
{
	union qt_display_request r = { .ctrl = { .op = (udi_ubit8_t)op, .value = value } };

	return qt_display_call(0, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0);
}

static bool active(void)
{
	union qt_display_request r = { .conn = { .connector = 0 } };

	return qt_display_call(0, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0) == UDI_OK &&
	       (r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE);
}

/* ---- pictures ------------------------------------------------------------------------------ */

static uint8_t canvas[MAX_H][MAX_W][3];

static unsigned bytes(unsigned format) { return format == XRGB ? 4 : 2; }

/* The nearest of n levels from 0 to 255. There are no ties. */
static uint8_t level(unsigned v, unsigned n)
{
	unsigned k, best = 0;

	for (k = 1; k < n; k++)
		if (abs((int)(k * 255) - (int)(v * (n - 1))) < abs((int)(best * 255) - (int)(v * (n - 1))))
			best = k;
	return (uint8_t)((best * 255 * 2 + n - 1) / (2 * (n - 1)));
}

/* What an 8-bit screen shows: 40 greys, or six levels of each colour. */
static void reduce(uint8_t *c)
{
	static uint8_t greys[256], sixths[256];
	unsigned v;

	if (!greys[255])
		for (v = 0; v < 256; v++) {
			greys[v] = level(v, 40);
			sixths[v] = level(v, 6);
		}
	if (c[0] == c[1] && c[1] == c[2])
		c[0] = c[1] = c[2] = greys[c[0]];
	else
		for (v = 0; v < 3; v++)
			c[v] = sixths[c[v]];
}

static uint8_t widen(unsigned v, unsigned bits) { return (uint8_t)(v << (8 - bits) | v >> (2 * bits - 8)); }

/* One pixel of the client, and the colour that a screendump has for it. */
static void pixel(unsigned format, unsigned seed, unsigned x, unsigned y, uint8_t *mem, uint8_t *shown)
{
	uint32_t v = (x * 0x010305u + y * 0x0b0701u) ^ seed * 0x9e3779b9u;

	if ((x + y) % 5 == 0)				/* grey, and white and black among it */
		v = format == XRGB ? ((x + seed) & 0xff) * 0x010101u : x % 2 ? 0xffff : 0;
	mem[0] = (uint8_t)v;
	mem[1] = (uint8_t)(v >> 8);
	if (format == XRGB) {
		mem[2] = (uint8_t)(v >> 16);
		mem[3] = (uint8_t)(x * 7);		/* must not matter */
		shown[0] = mem[2];
		shown[1] = mem[1];
		shown[2] = mem[0];
	} else {
		shown[0] = widen(v >> 11 & 31, 5);
		shown[1] = widen(v >> 5 & 63, 6);
		shown[2] = widen(v & 31, 5);
	}
	if (!is_s24())
		reduce(shown);
}

struct rect { unsigned x, y, w, h; };

/* Pixels for up to four rectangles, each with a seed of its own. */
static uint8_t *draw(const struct rect *r, unsigned n, unsigned format, unsigned seed, udi_x_display_rect_t *to,
		     size_t *size)
{
	uint8_t *pixels, *p;
	unsigned i, x, y;

	*size = 0;
	for (i = 0; i < n; i++)
		*size += (size_t)r[i].w * r[i].h * bytes(format);
	p = pixels = malloc(*size + 1);
	for (i = 0; i < n; i++) {
		to[i] = (udi_x_display_rect_t){ (udi_ubit16_t)r[i].x, (udi_ubit16_t)r[i].y,
						(udi_ubit16_t)r[i].w, (udi_ubit16_t)r[i].h };
		for (y = 0; y < r[i].h; y++)
			for (x = 0; x < r[i].w; x++, p += bytes(format))
				pixel(format, seed + i, x, y, p, canvas[r[i].y + y][r[i].x + x]);
	}
	return pixels;
}

static unsigned flush(const struct rect *r, unsigned n, unsigned format, unsigned seed)
{
	union qt_display_request q = { .flush = { .n_rects = (udi_ubit8_t)n } };
	size_t size;
	uint8_t *pixels = draw(r, n, format, seed, q.flush.rect, &size);
	unsigned st;

	if (qt_fault("changed-flush"))
		pixels[(size / 2 & ~3u) + 1] ^= 0x80;	/* green */
	st = qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, pixels, size);
	free(pixels);
	return st;
}

static unsigned fill(unsigned format, unsigned seed)
{
	return flush(&(struct rect){ 0, 0, width(), height() }, 1, format, seed);
}

/* A part of the screen, which takes less time than all of it. */
static unsigned band(unsigned format, unsigned seed)
{
	return flush(&(struct rect){ 0, seed * 7, width(), 40 }, 1, format, seed);
}

static void screendump(void)
{
	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
}

static void expect_screen(const char *what)
{
	static uint8_t shown[MAX_H * MAX_W * 3];
	char header[32], got[32] = "";
	unsigned x, y, wrong = 0, bad_x = 0, bad_y = 0;
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", width(), height());

	screendump();
	qt_load("screen.ppm", 0, got, (size_t)n);
	if (strcmp(got, header)) {
		qt_check(false, "%s: the screen is not %ux%u", what, width(), height());
		return;
	}
	qt_load("screen.ppm", (uint64_t)n, shown, (size_t)width() * height() * 3);
	for (y = 0; y < height(); y++)
		for (x = 0; x < width(); x++)
			if (memcmp(shown + (y * width() + x) * 3, canvas[y][x], 3) && !wrong++) {
				bad_x = x;
				bad_y = y;
			}
	qt_check(!wrong, "%s: %u of %u pixels are wrong", what, wrong, width() * height());
	if (wrong) {
		const uint8_t *s = shown + (bad_y * width() + bad_x) * 3, *c = canvas[bad_y][bad_x];

		qt_log("the first at %u,%u: %02x%02x%02x, not %02x%02x%02x", bad_x, bad_y, s[0], s[1], s[2], c[0], c[1], c[2]);
	}
}

/* A modeset makes the screen black. */
static unsigned new_picture(unsigned format)
{
	memset(canvas, 0, sizeof canvas);
	return modeset(format);
}

static void expect_black(const char *what)
{
	memset(canvas, 0, sizeof canvas);
	expect_screen(what);
}

/* ---- checks ------------------------------------------------------------------------------------- */

static bool described(bool interrupts)
{
	const udi_x_display_bind_cb_t *b = qt_display_bound(0);
	union qt_display_request r = { .conn = { .connector = 0 } };
	unsigned st;

	if (!qt_check(b != NULL && qt_bound("sunfb") == 1, "the driver and its client are bound"))
		return false;
	qt_check(b->caps == (UDI_X_DISPLAY_CAP_FLUSH_DATA | (interrupts ? UDI_X_DISPLAY_CAP_VBLANK : 0u)) &&
		 b->formats == (1u << XRGB | 1u << RGB565) && b->fb_regset == UDI_X_DISPLAY_NO_REGSET &&
		 b->n_connectors == 1 && b->n_pipes == 1 && b->max_req == 8 && b->max_width == width() &&
		 b->max_height == height() && b->fb_size == width() * height() * 4, "caps 0x%x, formats 0x%x, %ux%u",
		 (unsigned)b->caps, (unsigned)b->formats, b->max_width, b->max_height);
	st = qt_display_call(0, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.conn.n_modes == 1 && r.conn.status == UDI_X_DISPLAY_STATUS_UNKNOWN && !r.conn.edid_buf &&
		 !(r.conn.flags & UDI_X_DISPLAY_CONN_ACTIVE), "a connector that is not ours yet, with %u mode", r.conn.n_modes);
	memset(&r.modes, 0, sizeof r.modes);
	st = qt_display_call(0, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	offered = r.modes.mode[0];
	qt_check(st == UDI_OK && r.modes.total == 1 && r.modes.count == 1 && offered.hdisplay == width() &&
		 offered.vdisplay == height() && offered.clock_khz == 0 && (offered.flags & UDI_X_DISPLAY_MODE_PREFERRED),
		 "the mode of the PROM: %ux%u", offered.hdisplay, offered.vdisplay);
	memset(&r.modes, 0, sizeof r.modes);
	r.modes.start = 1;
	st = qt_display_call(0, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0);
	qt_check(st == UDI_OK && r.modes.total == 1 && r.modes.count == 0, "and none after it");
	return true;
}

static void pictures(unsigned format, unsigned seed)
{
	/* Odd places and sizes, up to the last pixel, one inside another, a narrow
	 * one within a word, and an empty one. */
	const struct rect some[4] = {
		{ width() - 101, height() - 57, 101, 57 }, { 3, 1, 603, 5 }, { 0, height() - 1, 1, 1 }, { 5, 2, 7, 3 }
	}, more[4] = {
		{ 9, 20, 2, 3 }, { 40, 20, 0, 9 }, { 14, 20, 3, 2 }, { width() - 1, 20, 1, 9 }
	};

	qt_check(modeset(format) == UDI_OK && video() && active(), "modeset with %u bits", 8 * bytes(format));
	expect_black("after the modeset");
	qt_check(fill(format, seed) == UDI_OK, "a flush of the whole screen");
	if (qt_fault("changed-colour"))
		set_colour(255, 255, 255, 254);
	if (qt_fault("changed-control"))
		qt_write(s24.regs[4].base + 4 * 5000, 4, QT_BIG, 0);
	expect_screen("whole screen");
	qt_check(flush(some, 4, format, seed + 1) == UDI_OK && flush(more, 4, format, seed + 5) == UDI_OK, "eight rectangles");
	expect_screen("rectangles");
}

/* Every grey and every step of each colour at once. */
static void colours(void)
{
	static uint8_t pixels[256 * 4 * 4];
	union qt_display_request q = { .flush = { .n_rects = 1, .rect = { { 1, 40, 256, 4 } } } };
	unsigned x, y, c;

	for (y = 0; y < 4; y++)
		for (x = 0; x < 256; x++) {
			uint8_t *p = pixels + (y * 256 + x) * 4, *s = canvas[40 + y][1 + x];

			for (c = 0; c < 3; c++)
				p[2 - c] = s[c] = y == 3 || y == c ? (uint8_t)x : 0;
			if (!is_s24())
				reduce(s);
		}
	qt_check(qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, pixels, sizeof pixels) == UDI_OK, "all shades");
	expect_screen("all shades");
}

/* No refused request may change the control register or the screen. */
static void refusals(void)
{
	static const uint32_t white[16 * 16] = { [0 ... 255] = 0xffffffff };
	unsigned long interrupts = qt_interrupts(NULL);
	uint32_t before = control(), pitch;
	union qt_display_request r;
	udi_x_display_mode_t bad[4];
	unsigned i, st;

#define REFUSED(status, call, what) \
	do { st = (call); qt_check(st == (status), "%s is refused (0x%x)", what, st); } while (0)
	for (i = 0; i < 4; i++)
		bad[i] = offered;
	bad[0].hdisplay -= 8;
	bad[1].vdisplay++;
	bad[2].flags |= UDI_X_DISPLAY_MODE_INTERLACE;
	bad[3].hdisplay = 0;
	for (i = 0; i < 4; i++) {
		pitch = 0;
		REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&bad[i], XRGB, 0, &pitch), "another mode");
	}
	pitch = 0;
	REFUSED(UDI_STAT_NOT_SUPPORTED, modeset_as(&offered, 7, 0, &pitch), "an unknown format");
	pitch = width() * 4u + 32;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&offered, XRGB, 0, &pitch), "a gap between the lines");
	pitch = 0;
	REFUSED(UDI_STAT_INVALID_STATE, modeset_as(&offered, XRGB, 4, &pitch), "a picture at another place");

#define FLUSH(what, connector_, n, ...) do { \
	memset(&r, 0, sizeof r); \
	r.flush.connector = connector_; \
	r.flush.n_rects = n; \
	r.flush.rect[0] = (udi_x_display_rect_t){ __VA_ARGS__ }; \
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, white, sizeof white), what); \
	} while (0)
	FLUSH("a flush over the right edge", 0, 1, (udi_ubit16_t)(width() - 15), 0, 16, 16);
	FLUSH("a flush over the lower edge", 0, 1, 0, (udi_ubit16_t)(height() - 15), 16, 16);
	FLUSH("a flush far outside", 0, 1, 0xffff, 0xffff, 16, 16);
	FLUSH("a flush with too few pixels", 0, 1, 0, 0, 17, 16);
	FLUSH("a flush of no rectangle", 0, 0, 0, 0, 16, 16);
	FLUSH("a flush of five rectangles", 0, 5, 0, 0, 16, 16);
	FLUSH("a flush to another connector", 1, 1, 0, 0, 16, 16);
	memset(&r, 0, sizeof r);
	r.flush.n_rects = 1;
	REFUSED(UDI_STAT_NOT_SUPPORTED, qt_display_call(0, UDI_X_DISPLAY_FLUSH_CB_NUM, &r, NULL, 0), "a flush without pixels");
	memset(&r, 0, sizeof r);
	REFUSED(UDI_STAT_NOT_SUPPORTED, qt_display_call(0, UDI_X_DISPLAY_FLIP_CB_NUM, &r, NULL, 0), "a flip");
	memset(&r, 0, sizeof r);
	r.modes.connector = 1;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_MODES_CB_NUM, &r, NULL, 0), "another connector's mode list");
	memset(&r, 0, sizeof r);
	r.conn.connector = 1;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_CONN_CB_NUM, &r, NULL, 0), "another connector");
	/* Switching off what is not there must leave the screen on. */
	for (i = 0; i < 2; i++) {
		memset(&r, 0, sizeof r);
		r.modeset.connector = i == 0;
		r.modeset.flags = UDI_X_DISPLAY_MODESET_OFF | (i ? 0x80 : 0);
		REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_MODESET_CB_NUM, &r, NULL, 0),
			i ? "an unknown kind of modeset" : "a modeset of another connector");
	}
	memset(&r, 0, sizeof r);
	r.ctrl.connector = 1;
	r.ctrl.op = UDI_X_DISPLAY_CTRL_DPMS;
	r.ctrl.value = 3;
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, qt_display_call(0, UDI_X_DISPLAY_CTRL_CB_NUM, &r, NULL, 0), "to switch off another connector");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, 1), "a backlight");
	REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(99, 0), "an unknown control");
	REFUSED(UDI_STAT_NOT_UNDERSTOOD, ctrl(UDI_X_DISPLAY_CTRL_DPMS, 4), "an unknown power state");
	if (!(qt_display_bound(0)->caps & UDI_X_DISPLAY_CAP_VBLANK))
		REFUSED(UDI_STAT_NOT_SUPPORTED, ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0), "vertical blank events");

	qt_check(control() == before && qt_interrupts(NULL) == interrupts, "none of them changes the control register");
	expect_screen("after the refusals");
}

/* QEMU's cgthree has a vertical blank each time that it updates the screen, which
 * is at each screendump here. */
static void vblanks(void)
{
	struct qt_display_events *e = qt_display_events(0);
	unsigned long n = qt_interrupts("fb");
	unsigned i;

#define FRAMES(count) do { for (i = 0; i < (count); i++) { screendump(); qt_run(2000); } } while (0)
	FRAMES(2);
	qt_check(!e->vblanks && qt_interrupts("fb") == n, "no events that nobody asked for");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK && interrupts_on(), "vertical blank events on");
	FRAMES(10);
	qt_check(e->vblanks == 10 && !e->gaps && !e->other && qt_interrupts("fb") == n + 10,
		 "%lu events for ten frames, %lu interrupts", e->vblanks, qt_interrupts("fb") - n);
	qt_check(!(qt_read(SS5_FB + STATUS, 1, QT_BIG) & 0x80), "none is pending");
	qt_display_hold(0, 1);
	FRAMES(6);
	qt_check(e->vblanks == 12, "a client that keeps the events gets two");
	qt_display_hold(0, 0);
	FRAMES(2);
	qt_check(e->gaps == 1 && e->vblanks == 14, "then it sees that some are missing");

	/* Another device on the same line. */
	qt_unclaimed();
	n = qt_interrupts("fb");
	qt_set_line(qt_case->board->intercept.path, NULL, 11, true);
	qt_run(100);
	qt_set_line(qt_case->board->intercept.path, NULL, 11, false);
	qt_run(100);
	qt_check(qt_unclaimed() && qt_interrupts("fb") == n, "the driver leaves another device's interrupt alone");

	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK && !interrupts_on(), "display off");
	FRAMES(3);
	qt_check(e->vblanks == 14, "no events while it is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && interrupts_on(), "display on");
	FRAMES(3);
	qt_check(e->vblanks == 17, "they come back with it");
	qt_check(qt_display_power(0, 0) == UDI_OK && !interrupts_on(), "suspend with events on");
	FRAMES(3);
	qt_check(e->vblanks == 17, "no events while suspended");
	qt_check(qt_display_power(0, 1) == UDI_OK && interrupts_on(), "resume");
	FRAMES(3);
	qt_check(e->vblanks == 20 && !e->other, "they come back with the picture");
	/* A client that has all the events hears of a lost picture when it returns one. */
	qt_display_hold(0, 1);
	FRAMES(3);
	qt_check(e->vblanks == 22 && qt_display_power(0, 0) == UDI_OK, "suspend while the client keeps the events");
	qt_write(pixel_at(width() * height()), 4, QT_BIG, 0);
	qt_check(qt_display_power(0, 1) == UDI_OK && !e->other, "resume without the memory");
	FRAMES(1);
	qt_display_hold(0, 0);
	qt_run(1000);
	qt_check(e->other == 1 && e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST && e->vblanks == 22,
		 "the first event says that the picture is lost");
	expect_black("the lost picture");
	qt_run(2000);
	n = e->vblanks;
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_OFF, 0) == UDI_OK && !interrupts_on() && video(), "events off");
	FRAMES(3);
	qt_check(e->vblanks == n && e->other == 1, "none any more");
}

/* What a card without power forgets. */
static void forget_registers(void)
{
	unsigned i;

	set_control(0);
	for (i = 0; i < 256; i += 5)
		set_colour(i, 1, 2, 3);
	if (is_cg3())
		for (i = 0x14; i < 0x20; i++)
			qt_write(SS5_FB + 0x400000 + i, 1, QT_BIG, 0);
}

static bool timing_kept(void)
{
	unsigned i;

	if (is_cg3())
		for (i = 0x14; i < 0x20; i++)
			if (qt_read(SS5_FB + 0x400000 + i, 1, QT_BIG) != 0xa0 + i)
				return false;
	return true;
}

static void power(void)
{
	static union qt_display_request r[QT_DISPLAY_REQUESTS];
	struct qt_display_events *e = qt_display_events(0);
	unsigned k, st, good = 0, busy = 0, waiting = 0;
	unsigned long other = e->other;

	qt_check(new_picture(XRGB) == UDI_OK && band(XRGB, 70) == UDI_OK, "a picture");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK && !video() && !active(), "display off");
	qt_check(flush(&(struct rect){ 3, 3, 30, 30 }, 1, XRGB, 71) == UDI_OK, "a flush into the dark");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 1) == UDI_OK && !video(), "off is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && video() && active(), "display on");
	expect_screen("display on");

	/* Suspended, the driver keeps as many requests as it promised. */
	qt_check(qt_display_power(0, 0) == UDI_OK && !video(), "suspend");
	forget_registers();
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++) {
		memset(&r[k], 0, sizeof r[k]);
		qt_display_send(0, k, UDI_X_DISPLAY_CONN_CB_NUM, &r[k], NULL, 0);
	}
	qt_run(100000);
	for (k = 0; k < QT_DISPLAY_REQUESTS; k++)
		if (!qt_display_done(0, k, &st))
			waiting++;
		else
			busy += k >= 8 && st == UDI_STAT_BUSY;
	qt_check(waiting == 8 && busy == 4, "of 12 requests 8 wait and 4 find it busy");
	qt_check(qt_display_power(0, 1) == UDI_OK && video(), "resume");
	for (k = 0; k < 8; k++)
		good += QT_WAIT(qt_display_done(0, k, &st), 100) && st == UDI_OK;
	qt_check(good == 8, "then they are done");
	expect_screen("resumed");
	qt_check(timing_kept() && e->other == other, "with its timing, and nothing was lost");

	/* The memory loses its contents, or a part of them. */
	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	forget_registers();
	qt_write(pixel_at(width() * height()), 4, QT_BIG, 0x12345678);
	qt_write(pixel_at(1000), 4, QT_BIG, 0xffffffff);
	qt_check(qt_display_power(0, 1) == UDI_OK && video(), "resume without the memory");
	expect_black("resumed without the memory");
	qt_check(e->other == other + 1 && e->other_kind == UDI_X_DISPLAY_EV_HOTPLUG &&
		 e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "the client hears that its picture is lost");
	qt_check(band(XRGB, 72) == UDI_OK, "a new one");
	expect_screen("a new one");

	/* Off stays off. */
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK && qt_display_power(0, 0) == UDI_OK &&
		 qt_display_power(0, 1) == UDI_OK && !video(), "suspend and resume a display that is off");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && video(), "display on");
	expect_screen("on again");

	qt_check(modeset_off() == UDI_OK && !video() && !active(), "a modeset to nothing");
	qt_check(band(XRGB, 1) == UDI_STAT_INVALID_STATE && ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_STAT_INVALID_STATE,
		 "then there is nothing to fill or switch on");
	qt_check(qt_display_power(0, 0) == UDI_OK && qt_display_power(0, 1) == UDI_OK && !video(), "nor to resume");
	qt_check(new_picture(RGB565) == UDI_OK && band(RGB565, 73) == UDI_OK, "a picture again");
	expect_screen("a picture again");
}

/* A control register that does not take what is written. */
static void errors(void)
{
	struct qt_display_events *e = qt_display_events(0);
	unsigned long other = e->other;
	unsigned st;

	inject_control(0);
	st = modeset(XRGB);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !active() && !video(), "a modeset without effect fails (0x%x)", st);
	qt_check(band(XRGB, 0) == UDI_STAT_INVALID_STATE, "there is no picture then");
	qt_check(new_picture(XRGB) == UDI_OK && band(XRGB, 80) == UDI_OK, "the next one works");
	expect_screen("after the failed modeset");
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 3) == UDI_OK, "display off");
	inject_control(0);
	st = ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active(), "it does not come on (0x%x)", st);
	qt_check(ctrl(UDI_X_DISPLAY_CTRL_DPMS, 0) == UDI_OK && active() && video(), "it does the next time");
	expect_screen("display on after all");

	qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	inject_control(0);
	st = qt_display_power(0, 1);
	qt_check(st == UDI_STAT_HW_PROBLEM && !active() && !video(), "a resume without effect fails (0x%x)", st);
	qt_check(e->other == other + 1 && e->other_flags == UDI_X_DISPLAY_EVF_STATE_LOST, "the client hears that its mode is lost");
	qt_check(new_picture(XRGB) == UDI_OK && band(XRGB, 81) == UDI_OK, "a modeset helps");
	expect_screen("after the failed resume");
}

static unsigned unbind_after;			/* so many writes to the picture */
static unsigned long watched, misaligned;

/* Each access of the driver to the picture. A SPARC traps on one that is not
 * aligned. QEMU's qtest takes it. */
static void watch(uint32_t offset, uint8_t *b, unsigned width_, bool write)
{
	(void)b;
	watched++;
	misaligned += offset % width_ != 0;
	if (write && unbind_after && !--unbind_after)
		qt_unbind_start("sunfb");
}

static void expect_aligned(void)
{
	qt_check(watched > 100000 && !misaligned, "%lu of %lu accesses to the picture are misaligned", misaligned, watched);
}

/* Unbind right behind four flushes, or while they wait for a resume. The picture
 * stays as it is. */
static void unbind(bool suspended)
{
	static union qt_display_request q[4];
	static uint8_t kept[MAX_W][3];
	bool interrupts = is_cg3() && fb()->irqs[0].kind != QT_IRQ_NONE;
	const struct rect line = { 0, 0, width(), 1 };
	unsigned k, st, ended = 0;
	uint8_t *pixels[4];
	size_t size[4];

	if (interrupts) {
		qt_check(ctrl(UDI_X_DISPLAY_CTRL_VBLANK_ON, 0) == UDI_OK, "events on");
		qt_display_hold(0, 1);
		screendump();
		qt_run(2000);
	}
	if (suspended)
		qt_check(qt_display_power(0, 0) == UDI_OK, "suspend");
	memcpy(kept, canvas[0], sizeof kept);
	for (k = 0; k < 4; k++) {			/* four times the same line */
		memset(&q[k], 0, sizeof q[k]);
		q[k].flush.n_rects = 1;
		pixels[k] = draw(&line, 1, XRGB, 99, q[k].flush.rect, &size[k]);
		qt_display_send(0, k, UDI_X_DISPLAY_FLUSH_CB_NUM, &q[k], pixels[k], size[k]);
	}
	if (suspended) {
		memcpy(canvas[0], kept, sizeof kept);
		qt_run(1000);
	}
	qt_unbind_start("sunfb");
	qt_run(100000);
	if (interrupts) {
		qt_check(!qt_unbound() && !interrupts_on(), "the driver waits for the client's events, without interrupts");
		qt_display_hold(0, 0);
	}
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("sunfb"), "the driver unbinds");
	for (k = 0; k < 4; k++) {
		if (!qt_display_done(0, k, &st))
			continue;
		ended += st == (suspended ? UDI_STAT_TERMINATED : UDI_OK);
		free(pixels[k]);
	}
	qt_check(ended == 4, "the four flushes end as %s", suspended ? "terminated" : "done");
	qt_check(video() == !suspended && !interrupts_on(), "the screen stays as it was");
	expect_screen("unbound");
	expect_aligned();
}

/* The unbind starts in the middle of a flush. This environment finishes the flush
 * before it tells the driver. */
static void leave_in_a_flush(void)
{
	static union qt_display_request q = { .flush = { .n_rects = 1 } };
	const struct rect most = { 0, 0, width(), 300 };
	size_t size;
	uint8_t *pixels = draw(&most, 1, XRGB, 0, q.flush.rect, &size);
	unsigned st = 99;

	unbind_after = 5000;				/* of 76800 */
	qt_display_send(0, 0, UDI_X_DISPLAY_FLUSH_CB_NUM, &q, pixels, size);
	qt_check(QT_WAIT(!unbind_after && qt_unbound(), 1000) && !qt_bound("sunfb"), "the client leaves in the middle of a flush");
	qt_check(qt_display_done(0, 0, &st) && st == UDI_OK && video(), "which is done before (0x%x)", st);
	free(pixels);
	expect_screen("all of the flush");
	expect_aligned();
}

/* What the PROM shows is not the driver's until the first modeset. */
static void inherited(void)
{
	uint32_t prom = is_cg3() ? 0x64 : 0x49f;
	unsigned i;

	set_control(prom | (is_cg3() ? 0x90 : 0x20000020));		/* and it left its interrupts on */
	if (is_cg3())
		for (i = 0x14; i < 0x20; i++)
			qt_write(SS5_FB + 0x400000 + i, 1, QT_BIG, 0xa0 + i);
	screendump();						/* one is pending already */
	qt_rescan();
	qt_check(qt_bound("sunfb") == 1 && qt_display_bound(0) != NULL, "the driver binds");
	/* QEMU always reads the TCX's "vertical sync off" as set */
	qt_check((control() & ~0x02000000u) == prom, "the PROM's picture stays, its interrupts do not (0x%x)", control());
	if (is_cg3())
		qt_check(!(qt_read(SS5_FB + STATUS, 1, QT_BIG) & 0x80), "nor what was pending");
	qt_check(qt_display_power(0, 0) == UDI_OK && !video() && qt_display_power(0, 1) == UDI_OK && video(),
		 "suspend and resume the PROM's picture");
	qt_unbind("sunfb");
	qt_check((control() & ~0x02000000u) == prom, "it stays also when the driver leaves");

	/* A card that is none, or gone. */
	qt_inject("fb", is_cg3() ? 0 : THC, is_cg3() ? STATUS : MISC, is_cg3() ? 0x62 : 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sunfb"), "another card is refused");
	inject_control(is_cg3() ? 0xff : 0);
	qt_inject_skip(1);
	qt_rescan();
	qt_check(!qt_bound("sunfb") && !qt_injections_left(), "a control register that does not work is refused");
	qt_rescan();
	qt_check(qt_bound("sunfb") == 1, "the right one is not");
}

/* The cursor of an S24 may be on the screen when the driver comes. */
static void cursor(void)
{
	const uint64_t thc = s24.regs[THC].base;
	static uint8_t line[1024 * 3];
	unsigned i;

	for (i = 0; i < 32; i++) {
		qt_write(thc + 0x900 + 4 * i, 4, QT_BIG, 0xffffffff);
		qt_write(thc + 0x980 + 4 * i, 4, QT_BIG, 0);
	}
	qt_write(thc + 0x8fc, 4, QT_BIG, 100 << 16 | 200);
	screendump();
	qt_load("screen.ppm", 16 + 210 * 1024 * 3, line, sizeof line);
	qt_check(line[3 * 99] == 0 && line[3 * 100] == 255 && line[3 * 131] == 255 && line[3 * 132] == 0, "a cursor of the PROM");
}

/* ---- the cases ------------------------------------------------------------------------------------------- */

static void run_all(void)
{
	bool interrupts = is_cg3();

	if (!described(interrupts))
		return;
	if (is_s24())
		cursor();
	pictures(XRGB, 10);
	colours();
	refusals();
	unbind(true);
	inherited();
	pictures(RGB565, 20);
	if (interrupts)
		vblanks();
	power();
	errors();
	unbind(false);
}

/* The largest picture, or another board: what depends on addresses and sizes. */
static void run_short(void)
{
	if (!described(is_cg3() && fb()->irqs[0].kind != QT_IRQ_NONE))
		return;
	pictures(RGB565, 30);
	pictures(XRGB, 40);
	refusals();
	qt_check(qt_display_power(0, 0) == UDI_OK && qt_display_power(0, 1) == UDI_OK, "suspend and resume");
	expect_screen("resumed");
	if (is_cg3())
		unbind(false);
	else
		leave_in_a_flush();
}

/* Descriptions that cannot be right. */
static const struct qt_device no_size = {
	.name = "no-size", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS5_FB, 0x300000),
};
static const struct qt_device too_large = {
	.name = "too-large", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS5_FB, 0x300000),
	.attrs = { SIZE(1152, 1024, 1152), QT_BOOL("tcx-8-bit", 1) },
};
static const struct qt_device short_line = {
	.name = "short-line", .compatible = { "SUNW,tcx" }, .regs = TCX_REGS(SS5_FB, 0x300000), .attrs = { SIZE(1024, 768, 512) },
};
static const struct qt_device few_registers = {
	.name = "few-registers", .compatible = { "SUNW,tcx" }, .attrs = { SIZE(1024, 768, 1024) },
	.regs = { { .base = SS5_FB, .size = 0x1000000 } },
};
static const struct qt_device half_a_cg3 = {
	.name = "half", .compatible = { "cgthree" }, .regs = { { .base = SS5_FB, .size = 0x800000 } },
	.attrs = { SIZE(1024, 768, 1024) },
};
static const struct qt_device not_a_cg3 = {		/* only RAM */
	.name = "not-a-cg3", .compatible = { "cgthree" }, .regs = { { .base = 0x02000000, .size = 0x1000000 } },
	.attrs = { SIZE(1024, 768, 1024) },
};

#define TCX_SIZES(dfb8, dfb24, stip, rstip) { \
	{ .base = SS5_FB + 0x00800000, .size = (dfb8) }, { .base = SS5_FB + 0x02000000, .size = (dfb24) }, \
	{ .base = SS5_FB + 0x04000000, .size = (stip), .widths = 8 }, \
	{ .base = SS5_FB + 0x06000000, .size = 0x800000, .widths = 8 }, { .base = SS5_FB + 0x0a000000, .size = 0x400000 }, \
	{ .base = SS5_FB + 0x0c000000, .size = (rstip), .widths = 8 }, \
	{ .base = SS5_FB + 0x0e000000, .size = 0x800000, .widths = 8 }, \
	{ .base = SS5_FB + 0x00700000, .size = 0x1000, .widths = 4 }, { .base = SS5_FB + 0x00200000, .size = 0x10, .widths = 4 }, \
	{ .base = SS5_FB + 0x00300000, .size = 0x1000, .widths = 4 } }
/* Each has one register set that is 4 bytes too short for the picture, or for the
 * driver's mark behind it. The others are large enough. */
#define SHORT(id, bits8, ...) \
	static const struct qt_device id = { \
		.name = #id, .compatible = { "SUNW,tcx" }, .regs = TCX_SIZES(__VA_ARGS__), \
		.attrs = { SIZE(1024, 768, 1024), QT_BOOL("tcx-8-bit", bits8) }, \
	}
SHORT(short_dfb8, 1, 0xc0000, 0x400000, 0x800000, 0x800000);
SHORT(short_stip, 1, 0x100000, 0x400000, 0x5ffffc, 0x800000);
SHORT(short_dfb24, 0, 0x100000, 0x300000, 0x800000, 0x800000);
SHORT(short_rstip, 0, 0x100000, 0x400000, 0x800000, 0x5ffffc);
static const struct qt_device short_cg3 = {
	.name = "short-cg3", .compatible = { "cgthree" }, .regs = { { .base = SS5_FB, .size = 0x8c0000 } },
	.attrs = { SIZE(1024, 768, 1024) },
};

static void run_refused(void)
{
	qt_check(!qt_bound("sunfb"), "none of them is bound");
}

#define TCX(depth)	QT_LIST("-vga", "tcx", "-g", "1024x768x" depth)
#define CG3(size)	QT_LIST("-vga", "cg3", "-g", size "x8")

const struct qt_case qt_cases[] = {
	{ .name = "tcx", .board = &ss5, .devices = QT_DEVICES(&tcx), .args = TCX("8"), .run = run_all },
	{ .name = "s24", .board = &ss5, .devices = QT_DEVICES(&s24), .args = TCX("24"), .run = run_all },
	{ .name = "cg3", .board = &ss5, .devices = QT_DEVICES(&cg3), .args = CG3("1024x768"), .run = run_all },
	{ .name = "cg3-1152", .board = &ss5, .devices = QT_DEVICES(&cg3_large), .args = CG3("1152x900"), .run = run_short },
	{ .name = "cg3-polled", .board = &ss5, .devices = QT_DEVICES(&cg3_polled), .args = CG3("1024x768"), .run = run_short },
	{ .name = "tcx-ss20", .board = &ss20, .devices = QT_DEVICES(&ss20_tcx), .args = TCX("8"), .run = run_short },
	{ .name = "refused", .board = &ss5, .args = TCX("8"), .run = run_refused,
	  .devices = QT_DEVICES(&no_size, &too_large, &short_line, &few_registers, &half_a_cg3, &not_a_cg3) },
	{ .name = "short", .board = &ss5, .args = TCX("8"), .run = run_refused,
	  .devices = QT_DEVICES(&short_dfb8, &short_stip, &short_dfb24, &short_rstip, &short_cg3) },
	{0}
};
