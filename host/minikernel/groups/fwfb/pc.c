/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The variant usb, for a machine that is not QEMU: nobody at the other end of the
 * console, perhaps no serial port, and only a person to look at the screen. It draws
 * and reports, and does nothing else. The kernel does not look for PCI devices in
 * this variant, so no driver can find a disk. */
#include "fwfb.h"
#define UDI_VERSION	0x101
#include <udi.h>
#include "mk_udi.h"
#include "screen.h"
#include "agent.h"
#include "fwfb_desc.h"
#include "font.h"

#define DRIVER	"udi_fwfb"
#define SECONDS	10

/* ---- characters --------------------------------------------------------------------- */

static int
dot(char c, unsigned x, unsigned y)		/* within a cell of 6 by 10 */
{
	unsigned i;

	if (c >= 'a' && c <= 'z')
		c = (char)(c - 'a' + 'A');
	if (x > 4 || y < 1 || y > 7)
		return 0;
	for (i = 0; i < sizeof font / sizeof font[0]; i++)
		if (font[i].c == c)
			return font[i].row[y - 1] >> (4 - x) & 1;
	return 0;
}

/* How large a dot is. The panel of 64 by 16 characters has to fit on very wide
 * screens too. */
static unsigned
scale(unsigned width, unsigned height)
{
	unsigned z = width / 480 < height / 200 ? width / 480 : height / 200;

	return z ? z : 1;
}

/* ---- the kernel's log, before the driver has the screen -------------------------------- */

static struct {
	mk_fb_t	fb;
	unsigned scale, col, row, cols, rows;
} log;

static void
log_pixels(unsigned x, unsigned y, unsigned n, int lit)
{
	mk_u32 v = lit ? log.fb.red | log.fb.green | log.fb.blue : 0;
	unsigned bytes = log.fb.bpp / 8, i, k;
	volatile mk_u8 *p = (volatile mk_u8 *)(mk_uptr)(log.fb.base + (mk_u64)y * log.fb.stride +
							(mk_u64)x * bytes);

	for (i = 0; i < n; i++)
		for (k = 0; k < bytes; k++)
			*p++ = (mk_u8)(v >> (8 * k));
}

static void
log_row(void)					/* empty */
{
	unsigned h = 10 * log.scale, y;

	for (y = 0; y < h; y++)
		log_pixels(0, log.row * h + y, log.fb.width, 0);
}

static void
log_write(const char *s, unsigned long len)
{
	unsigned x, y, z = log.scale;

	for (; len; len--, s++) {
		if (*s == '\n' || log.col == log.cols) {
			log.col = 0;
			log.row = (log.row + 1) % log.rows;	/* from the top again */
			log_row();
		}
		if (*s < ' ')
			continue;
		for (y = 0; y < 10 * z; y++)
			for (x = 0; x < 6; x++)
				log_pixels((log.col * 6 + x) * z, log.row * 10 * z + y, z,
					   dot(*s, x, y / z));
		log.col++;
	}
}

/* Once the driver has the screen, the kernel leaves it alone, except to die. */
static void
only_panic(const char *s, unsigned long len)
{
	if (len >= 5 && memcmp(s, "PANIC", 5) == 0) {
		mk_write_too = log_write;
		log_write("\n", 1);
		log_write(s, len);
	}
}

void
pc_setup(void)
{
	const mk_fb_t *fb = mk_boot_fb();
	fwfb_shape_t shape;
	fwfb_desc_t d;
	unsigned y;

	if (!fb)
		return;				/* pc_test() reports it */
	mk_plat_fb(fb, 0);
	d.size = (udi_ubit32_t)fb->size;
	d.width = fb->width;
	d.height = fb->height;
	d.stride = fb->stride;
	d.bpp = fb->bpp;
	d.red = fb->red;
	d.green = fb->green;
	d.blue = fb->blue;
	d.base_lo = (udi_ubit32_t)fb->base;
	d.base_hi = (udi_ubit32_t)(fb->base >> 32);
	d.have_base = TRUE;
	if (fb->size >> 32 || fwfb_check(&d, &shape) != NULL || fb->width < 320 ||
	    fb->height < 200 || !mk_mmio_map(fb->base, fb->size))
		return;
	log.fb = *fb;
	log.scale = scale(fb->width, fb->height);
	log.cols = fb->width / (6 * log.scale);
	log.rows = fb->height / (10 * log.scale);
	for (y = 0; y < fb->height; y++)
		log_pixels(0, y, fb->width, 0);
	mk_write_too = log_write;
	mk_printf("UDI-X: a test of the framebuffer. It writes to no disk.\n"
		  "framebuffer at %lx: %ux%u, %u bits, stride %u\n", fb->base, fb->width,
		  fb->height, fb->bpp, fb->stride);
}

/* ---- the picture ------------------------------------------------------------------------- */

#define COLS	64
#define ROWS	16
static struct {
	int	unit;
	unsigned w, h, fmt, scale, left, top;	/* the panel's place */
	char	text[ROWS][COLS];
} pc;
static mk_u8 band[4 * (FWFB_MAX_SIDE + 1)];

/* The colour at a place, 0xRRGGBB. drive.py has the same in Python. */
static mk_u32
colour(unsigned x, unsigned y)
{
	static const mk_u32 bars[8] = {
		0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00, 0xFF00FF, 0xFF0000, 0x0000FF, 0x000000
	};
	static const mk_u32 ramps[4] = { 0x010000, 0x000100, 0x000001, 0x010101 };
	const unsigned w = pc.w, h = pc.h, z = pc.scale;

	if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
		return 0xFFFFFF;		/* a frame of one pixel */
	if (x >= pc.left && x < pc.left + COLS * 6 * z &&
	    y >= pc.top && y < pc.top + ROWS * 10 * z) {
		x = (x - pc.left) / z;
		y = (y - pc.top) / z;
		return dot(pc.text[y / 10][x / 6], x % 6, y % 10) ? 0xFFFFFF : 0x202040;
	}
	if (y < h / 5)
		return bars[x * 8 / w];
	if (y >= h - h / 5)			/* from black to the full colour */
		return ramps[(y - (h - h / 5)) * 4 / (h / 5 + 1)] * (x * 256 / w);
	return (x + y) & 1 ? 0xFFFFFF : 0;	/* grey, if every pixel is separate */
}

/* All of it, or some rows of the panel */
static int
show(unsigned y, unsigned end)
{
	const unsigned bytes = pc.fmt == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 4;
	screen_cb_t cb;
	unsigned x, st;
	mk_u32 v;

	for (; y < end; y++) {
		for (x = 0; x < pc.w; x++) {
			v = colour(x, y);
			if (bytes == 2) {
				v = (v >> 8 & 0xF800) | (v >> 5 & 0x7E0) | (v >> 3 & 0x1F);
				((mk_u16 *)band)[x] = (mk_u16)v;
			} else {
				((mk_u32 *)band)[x] = v;
			}
		}
		memset(&cb, 0, sizeof cb);
		cb.flush.n_rects = 1;
		cb.flush.rect[0].y = (udi_ubit16_t)y;
		cb.flush.rect[0].w = (udi_ubit16_t)pc.w;
		cb.flush.rect[0].h = 1;
		st = screen_request(pc.unit, UDI_X_DISPLAY_FLUSH_CB_NUM, &cb, band,
				    (unsigned long)pc.w * bytes);
		if (st != UDI_OK)
			return mk_fail("line %u: status %x", y, st);
	}
	return 1;
}

/* A line of the panel. The serial line gets it too, for drive.py. */
static int
line(unsigned row, const char *s)
{
	unsigned n;

	memset(pc.text[row], ' ', COLS);
	for (n = 0; s[n] && n < COLS - 2; n++)
		pc.text[row][n + 1] = s[n];
	mk_printf("PANEL: %u %s\n", row, s);
	return show(pc.top + row * 10 * pc.scale, pc.top + (row + 1) * 10 * pc.scale);
}

static char *
put(char *p, const char *s)
{
	while (*s)
		*p++ = *s++;
	*p = 0;
	return p;
}

static char *
put_number(char *p, unsigned v)
{
	char digits[12];
	unsigned n = sizeof digits;

	digits[--n] = 0;
	do
		digits[--n] = (char)('0' + v % 10);
	while (v /= 10);
	return put(p, digits + n);
}

static unsigned
set_mode(unsigned w, unsigned h)
{
	screen_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.modeset.mode.hdisplay = cb.modeset.width = (udi_ubit16_t)w;
	cb.modeset.mode.vdisplay = cb.modeset.height = (udi_ubit16_t)h;
	cb.modeset.format = (udi_ubit8_t)pc.fmt;
	return screen_request(pc.unit, UDI_X_DISPLAY_MODESET_CB_NUM, &cb, 0, 0);
}

static int
open_screen(void)
{
	const mk_plat_dev_t *d = mk_plat_by_compatible("simple-framebuffer", 0);
	const udi_x_display_bind_cb_t *i = d ? screen_find(d->bdf, &pc.unit) : 0;

	if (!i)
		return 0;
	pc.w = i->max_width;
	pc.h = i->max_height;
	pc.fmt = i->formats & UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) ?
		 UDI_X_DISPLAY_FMT_XRGB8888 : UDI_X_DISPLAY_FMT_RGB565;
	pc.scale = scale(pc.w, pc.h);
	pc.left = (pc.w - COLS * 6 * pc.scale) / 2;
	pc.top = (pc.h - ROWS * 10 * pc.scale) / 2;
	return set_mode(pc.w, pc.h) == UDI_OK;
}

void
pc_test(void)
{
	const mk_fb_t *fb = mk_boot_fb();
	char text[COLS + 32], *p;
	unsigned t;
	int good;

	if (!fb) {
		mk_fail("the boot loader has described no framebuffer");
		return;
	}
	/* If this fails, the log with the driver's reason stays on the screen. */
	if (fb->width < COLS * 6 || fb->height < ROWS * 10 || !open_screen()) {
		mk_fail("no picture through " DRIVER);
		return;
	}
	if (mk_write_too)
		mk_write_too = only_panic;
	memset(pc.text, ' ', sizeof pc.text);
	if (!show(0, pc.h))
		return;
	p = put_number(put(text, "Screen "), pc.w);
	p = put_number(put(p, "x"), pc.h);
	p = put_number(put(p, ", "), fb->bpp);
	p = put_number(put(p, " bits, "), fb->stride);
	put(p, " bytes from line to line");
	if (!line(1, "UDI-X: the firmware's framebuffer through " DRIVER) || !line(2, text) ||
	    !line(4, "Top: white, yellow, cyan, green, magenta, red, blue, black") ||
	    !line(5, "Bottom: red, green, blue and grey, dark to bright") ||
	    !line(6, "Around it all: a white frame, one pixel wide"))
		return;
	mk_pass("a picture");
	mk_udi_run(3000);

	good = set_mode(pc.w - 8, pc.h) == UDI_STAT_NOT_SUPPORTED;
	if (!line(8, good ? "Another mode: refused, as it should" : "Another mode: FAILED"))
		return;
	good ? mk_pass("another mode refused") : mk_fail("another mode");

	good = agent_power(DRIVER, 0) == UDI_OK;
	mk_udi_run(1000);
	good = good && agent_power(DRIVER, 1) == UDI_OK && set_mode(pc.w, pc.h) == UDI_OK;
	if (!line(9, good ? "The driver suspended and resumed: good" :
		  "The driver suspended and resumed: FAILED"))
		return;
	good ? mk_pass("suspend and resume") : mk_fail("suspend and resume");

	agent_unload(DRIVER);
	good = !mk_bound(DRIVER);
	mk_udi_run(1000);
	if (agent_load(DRIVER) != UDI_OK || !open_screen()) {
		mk_fail("loaded again");
		return;
	}
	if (!show(0, pc.h) || !line(10, good ? "The driver unloaded and loaded again: good" :
				    "The driver unloaded and loaded again: FAILED"))
		return;
	good ? mk_pass("unloaded and loaded again") : mk_fail("unloaded and loaded again");

	for (t = 1; t <= SECONDS; t++) {
		mk_udi_run(1000);
		p = put_number(put(text, "Seconds, compare them with a clock: "), t);
		put_number(put(p, " of "), SECONDS);
		if (!line(12, text))
			return;
	}
	mk_pass("%d seconds", SECONDS);
	(void)line(14, "End of the test. Switch the machine off.");
}
