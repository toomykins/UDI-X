/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_bcm2835_fb on two boards, through QEMU's mailbox, property channel and
 * framebuffer. A canvas in this file says what the screen has to show, and
 * QEMU's screendump what it does show. The case "firmware" is different: there
 * the test itself answers the mailbox, for what QEMU's firmware never does.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "boards/raspi0.h"
#include "boards/raspi2b.h"
#include "mk_display.h"

#define XRGB	MK_DISPLAY_XRGB8888
#define RGB565	MK_DISPLAY_RGB565

/* Mailbox registers, from the start of register set 0. */
#define STATUS0	0x18
#define WRITE	0x20
#define STATUS1	0x38
#define FULL	0x80000000
#define EMPTY	0x40000000

/* Property tags. */
#define GET_SIZE	0x00040003
#define GET_VIRTUAL	0x00040004
#define GET_DEPTH	0x00040005
#define GET_ORDER	0x00040006
#define GET_PITCH	0x00040008
#define GET_OFFSET	0x00040009

#define MESSAGE		0x02f00000	/* RAM for the test's own messages */
#define BUS		0xc0000000	/* RAM as VideoCore sees it */
#define PITCH(w)	(((w) * 4 + 4 + 63) / 64 * 64)	/* the driver's, which leaves room to the right */
#define MAX_W		1024
#define MAX_H		768

static struct mk_display_info info;
static uint8_t canvas[MAX_H][MAX_W][3];

static const struct qt_device *mbox(void) { return qt_case->devices[0]; }
static unsigned bytes(unsigned format) { return format == XRGB ? 4 : 2; }
static uint8_t *scanout(unsigned long offset, size_t size)
{
	return qt_ram(mbox()->regs[1].base + info.fb_offset + offset, size);
}

/* One pixel in memory, and the colour that a screendump has for it. */
static void pixel(unsigned format, unsigned seed, unsigned x, unsigned y, uint8_t *memory, uint8_t *shown)
{
	uint32_t v = (x * 0x010305u + y * 0x0b0701u) ^ seed * 0x9e3779b9u;

	if (format == XRGB) {
		shown[0] = (uint8_t)(v >> 16);
		shown[1] = (uint8_t)(v >> 8);
		shown[2] = (uint8_t)v;
		memory[3] = 0;
		memory[2] = shown[0];
		memory[1] = shown[1];
		memory[0] = shown[2];
	} else {
		memory[1] = (uint8_t)(v >> 8);
		memory[0] = (uint8_t)v;
		shown[0] = (uint8_t)(memory[1] & 0xf8);
		shown[1] = (uint8_t)((memory[1] & 7) << 5 | (memory[0] & 0xe0) >> 3);
		shown[2] = (uint8_t)((memory[0] & 0x1f) << 3);
	}
}

/* Draw the whole screen as a client does that has mapped the framebuffer. */
static void draw(unsigned w, unsigned h, unsigned format, unsigned pitch, unsigned long offset, unsigned seed)
{
	uint8_t *fb = scanout(offset, (size_t)pitch * h);
	unsigned x, y;

	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			pixel(format, seed, x, y, fb + y * pitch + x * bytes(format), canvas[y][x]);
	if (qt_fault("changed-drawing"))
		fb[(h / 2) * pitch + 9] ^= 0x10;
}

/* Have the driver write a rectangle. */
static int flush(unsigned x0, unsigned y0, unsigned w, unsigned h, unsigned format, unsigned seed)
{
	size_t size = (size_t)w * h * bytes(format);
	uint8_t *pixels = malloc(size);
	unsigned x, y;
	int rc;

	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			pixel(format, seed, x, y, pixels + (y * w + x) * bytes(format), canvas[y0 + y][x0 + x]);
	if (qt_fault("changed-flush"))
		pixels[size / 2] ^= 0x10;
	rc = mk_display_flush(x0, y0, w, h, pixels, size);
	free(pixels);
	return rc;
}

static void expect_screen(unsigned w, unsigned h, const char *what)
{
	static uint8_t shown[MAX_H * MAX_W * 3];
	char header[32], got[32] = "";
	unsigned x, y, wrong = 0, bad_x = 0, bad_y = 0;
	int n = snprintf(header, sizeof header, "P6\n%u %u\n255\n", w, h);

	qt_qmp("{\"execute\": \"screendump\", \"arguments\": {\"filename\": \"%s\"}}", qt_path("screen.ppm"));
	qt_load("screen.ppm", 0, got, (size_t)n);
	if (strcmp(got, header)) {
		qt_check(false, "%s: the screen is not %ux%u", what, w, h);
		return;
	}
	qt_load("screen.ppm", (uint64_t)n, shown, (size_t)w * h * 3);
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			if (memcmp(shown + (y * w + x) * 3, canvas[y][x], 3) && !wrong++) {
				bad_x = x;
				bad_y = y;
			}
	qt_check(!wrong, "%s: %u of %u pixels are wrong", what, wrong, w * h);
	if (wrong)
		qt_log("the first at %u,%u", bad_x, bad_y);
}

/* Ask the firmware behind the driver's back. Its interrupt handler gets the
 * answer's message and has to cope with it. */
static void ask(uint32_t tag, uint32_t *a, uint32_t *b)
{
	uint32_t *m = qt_ram(MESSAGE, 32);

	memset(m, 0, 32);
	m[0] = 32;
	m[2] = tag;
	m[3] = 8;
	qt_write(mbox()->regs[0].base + WRITE, 4, QT_LITTLE, (MESSAGE + BUS) | 8);
	qt_run(100);
	if (m[1] != 0x80000000)
		qt_fatal("the firmware does not answer tag 0x%x", tag);
	*a = m[5];
	*b = m[6];
}

static void expect_mode(unsigned w, unsigned h, unsigned format, unsigned pitch, unsigned long offset)
{
	uint32_t size[2], virtual[2], depth[2], order[2], bytes_per_line[2], at[2];

	ask(GET_SIZE, size, size + 1);
	ask(GET_VIRTUAL, virtual, virtual + 1);
	ask(GET_DEPTH, depth, depth + 1);
	ask(GET_ORDER, order, order + 1);
	ask(GET_PITCH, bytes_per_line, bytes_per_line + 1);
	ask(GET_OFFSET, at, at + 1);
	qt_check(size[0] == w && size[1] == h && depth[0] == 8 * bytes(format) && bytes_per_line[0] == pitch &&
		 virtual[0] * bytes(format) == pitch && virtual[1] >= h &&
		 at[1] * pitch + at[0] * bytes(format) == offset,
		 "the firmware has %ux%u in %ux%u at %u,%u, %u bits, order %u, %u bytes a line", size[0], size[1],
		 virtual[0], virtual[1], at[0], at[1], depth[0], order[0], bytes_per_line[0]);
}

static unsigned modeset(unsigned w, unsigned h, unsigned format, unsigned long offset)
{
	unsigned pitch = 0;
	int rc = mk_display_modeset(w, h, format, offset, &pitch);

	qt_check(!rc && pitch >= w * bytes(format) && pitch % info.pitch_align == 0, "%ux%u with %u bits: %d, %u bytes a line",
		 w, h, 8 * bytes(format), rc, pitch);
	expect_mode(w, h, format, pitch, offset);
	return pitch;
}

static bool described(unsigned w, unsigned h, unsigned modes)
{
	struct mk_display_connector c;

	if (!qt_check(qt_bound("bcmfb") == 1 && !mk_display_info(&info), "the driver and its client are bound"))
		return false;
	qt_check(info.caps == (MK_DISPLAY_MAPPABLE | MK_DISPLAY_FLUSH_DATA | MK_DISPLAY_FLIP) &&
		 info.formats == (MK_DISPLAY_FORMAT(XRGB) | MK_DISPLAY_FORMAT(RGB565)) &&
		 info.max_width == w && info.max_height == h && info.connectors == 1,
		 "a display of up to %ux%u", info.max_width, info.max_height);
	qt_check(info.fb_bar == 1 && info.fb_offset == 0x100000 && info.fb_size == 2ul * h * PITCH(w),
		 "0x%lx bytes of framebuffer at offset 0x%lx", info.fb_size, info.fb_offset);
	qt_check(!mk_display_connector(&c) && c.connected && c.active && c.modes == modes && !c.edid_size,
		 "a connected display with %u modes and no EDID", c.modes);
	return true;
}

/* Every size, both formats, both ways to get pixels on the screen, and two pages. */
static void pages(unsigned w, unsigned h, unsigned format, unsigned seed)
{
	unsigned long page;
	unsigned pitch = modeset(w, h, format, 0);

	draw(w, h, format, pitch, 0, seed);
	expect_screen(w, h, "drawn");
	qt_check(!mk_display_flush(0, 0, w, h, NULL, 0), "a flush without pixels");
	/* An odd number of pixels, at an odd place, up to the corner. */
	qt_check(!flush(w - 101, h - 57, 101, 57, format, seed + 1) && !flush(3, 1, 64, 5, format, seed + 2),
		 "two rectangles");
	expect_screen(w, h, "flushed");

	page = (unsigned long)pitch * h;
	draw(w, h, format, pitch, page, seed + 3);
	qt_check(!mk_display_flip(page), "flip to the second page");
	expect_mode(w, h, format, pitch, page);
	expect_screen(w, h, "second page");
	qt_check(!flush(7, 11, 33, 21, format, seed + 4), "a rectangle on it");
	expect_screen(w, h, "second page flushed");
	draw(w, h, format, pitch, 0, seed + 5);
	qt_check(!mk_display_flip(0), "flip back");
	expect_screen(w, h, "first page");
}

/* No refused request may change the firmware's state or the screen. */
static void refusals(unsigned w, unsigned h, unsigned pitch)
{
	static uint32_t black[16 * 16];
	unsigned narrow = w * 4 - 4, odd = w * 4 + 2, any = 0;
	unsigned long interrupts = qt_interrupts("mbox");

	qt_check(mk_display_modeset(w, h, 7, 0, &any), "an unknown format is refused");
	qt_check(mk_display_modeset(w, h, XRGB, info.fb_size, &any), "a buffer behind the framebuffer is refused");
	qt_check(mk_display_modeset(w, h, XRGB, 0, &narrow), "a line shorter than the screen is refused");
	qt_check(mk_display_modeset(w, h, XRGB, 0, &odd), "a line of a broken number of pixels is refused");
	qt_check(mk_display_modeset(w, h, XRGB, 2, &any), "a misaligned buffer is refused");
	qt_check(mk_display_flip(info.fb_size) && mk_display_flip(0xfffffff0) && mk_display_flip(pitch * h + 1),
		 "flips to three impossible places are refused");
	qt_check(mk_display_flush(w - 15, 0, 16, 16, black, sizeof black) &&
		 mk_display_flush(0, h - 15, 16, 16, black, sizeof black) &&
		 mk_display_flush(0, 0, 16, 16, black, sizeof black - 4), "three impossible flushes are refused");
	qt_check(qt_interrupts("mbox") == interrupts, "none of them reaches the mailbox");
	expect_mode(w, h, XRGB, pitch, 0);
	expect_screen(w, h, "after the refusals");
}

static void unbind_now(void) { qt_unbind_start("bcmfb"); }

static void run(void)
{
	bool small = qt_case->board == &raspi0;
	unsigned w = small ? 320 : 1024, h = small ? 200 : 768, pitch;
	unsigned long interrupts;
	uint64_t start;

	if (!described(w, h, small ? 1 : 3))
		return;
	pages(w, h, XRGB, 1);
	pages(w, h, RGB565, 2);
	if (small) {
		pitch = modeset(w, h, XRGB, 0);
		qt_check(!flush(0, 0, w, h, XRGB, 3), "a flush of the whole screen");
		expect_screen(w, h, "whole screen");
	} else {
		pages(800, 600, RGB565, 4);
		pages(640, 480, XRGB, 5);
		pitch = modeset(w, h, XRGB, 0);
		draw(w, h, XRGB, pitch, 0, 6);
		qt_check(!mk_display_flip(0), "flip to the page that is shown");
	}
	refusals(w, h, pitch);

	/* The driver also looks every 5 ms. It must not need to. */
	interrupts = qt_interrupts("mbox");
	start = qt_now();
	qt_check(!mk_display_flip(0) && qt_now() - start < 4000000, "a flip takes %u us",
		 (unsigned)((qt_now() - start) / 1000));
	qt_check(qt_interrupts("mbox") == interrupts + 1, "and one interrupt");

	qt_check(!mk_display_off(), "turn the display off");
	qt_check(mk_display_flip(0) && flush(0, 0, 4, 4, XRGB, 1), "no flip or flush while it is off");
	pitch = modeset(w, h, XRGB, 0);
	draw(w, h, XRGB, pitch, 0, 7);
	expect_screen(w, h, "on again");

	/* A full mailbox: the driver tries again until there is room. */
	qt_inject("mbox", 0, STATUS1, FULL, 3);
	qt_check(!mk_display_flip((unsigned long)pitch * h) && !qt_injections_left(), "a flip waits for a full mailbox");
	expect_mode(w, h, XRGB, pitch, (unsigned long)pitch * h);
	/* It stays full. The request fails, and the unbind behind it goes on. */
	qt_inject("mbox", 0, STATUS1, FULL, ~0u);
	start = qt_now();
	qt_after(500000, unbind_now);
	qt_check(mk_display_flip(0) == MK_DISPLAY_FAILED && qt_now() - start >= 1900000000 && qt_now() - start < 2100000000,
		 "a flip gives up after %u ms", (unsigned)((qt_now() - start) / 1000000));
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("bcmfb"), "the driver unbinds");
	qt_inject("mbox", 0, STATUS1, 0, 0);
	qt_check(!(qt_read(mbox()->regs[0].base + 0x1c, 4, QT_LITTLE) & 1), "the mailbox interrupt is off");

	/* The firmware now has a mode of ours. Bind again, and with a dead mailbox. */
	qt_rescan();
	qt_check(qt_bound("bcmfb") == 1 && !mk_display_info(&info), "the driver binds again");
	qt_inject("mbox", 0, STATUS1, 0xffffffff, ~0u);
	qt_rescan();
	qt_check(!qt_bound("bcmfb"), "it refuses a mailbox that reads as all ones");
	qt_inject("mbox", 0, STATUS1, 0, 0);
	qt_rescan();
	qt_check(qt_bound("bcmfb") == 1 && !mk_display_info(&info), "it binds when the mailbox is back");
}

/* ---- another firmware ---------------------------------------------------- */

/* Its mailbox registers are plain RAM. */
#define FAKE	0x02e00000
#define PAGE	(600 * PITCH(800))
static const struct qt_device fake_mbox = {
	.name = "mbox", .compatible = { "brcm,bcm2835-mbox" },
	.regs = { { .base = FAKE, .size = 0x40, .widths = 4 }, { .base = RASPI0_VC, .size = 64 << 20 } },
};

static struct {
	bool on, refuse;
	uint32_t base, align, limit;	/* framebuffer, of a line, bytes to give at most */
	uint32_t pitch, lines;		/* if not 0, what it claims: any number */
	uint32_t w, h, vw, vh, depth, x, y, messages;
	uint8_t edid[128];
} fw;

static void make_edid(void)
{
	/* 800x600 at 60 Hz and 40 MHz, 230 mm by 173 mm, by "UDI" */
	static const uint8_t timing[18] = {
		0xa0, 0x0f, 0x20, 0x00, 0x31, 0x58, 0x1c, 0x20, 0x28, 0x80, 0x14, 0x00, 0xe6, 0xad, 0, 0, 0, 0x1e
	};
	unsigned i, sum = 0;

	memset(fw.edid, 0, sizeof fw.edid);
	memset(fw.edid + 1, 0xff, 6);
	fw.edid[8] = 0x54;
	fw.edid[9] = 0x89;
	fw.edid[10] = 1;
	fw.edid[18] = 1;
	fw.edid[19] = 3;
	fw.edid[20] = 0x80;
	memset(fw.edid + 38, 1, 16);
	memcpy(fw.edid + 54, timing, sizeof timing);
	for (i = 72; i < 126; i += 18)
		fw.edid[i + 3] = 0x10;		/* unused descriptors */
	for (i = 0; i < 127; i++)
		sum += fw.edid[i];
	fw.edid[127] = (uint8_t)-(sum + qt_fault("bad-edid"));
}

static uint32_t fw_pitch(void) { return (fw.vw * fw.depth / 8 + fw.align - 1) / fw.align * fw.align; }

static uint32_t fw_tag(uint32_t tag, uint32_t *v)
{
	uint32_t size;

	switch (tag) {
	case GET_SIZE: v[0] = fw.w; v[1] = fw.h; return 8;
	case 0x00048003: fw.w = v[0]; fw.h = v[1]; return 8;
	case 0x00048004: fw.vw = v[0]; fw.vh = v[1]; v[1] = fw.lines ? fw.lines : v[1]; return 8;
	case 0x00048005: fw.depth = v[0]; return 4;
	case 0x00048009: fw.x = v[0]; fw.y = v[1]; return 8;
	case GET_PITCH: v[0] = fw.pitch ? fw.pitch : fw_pitch(); return 4;
	case 0x00030020: v[1] = 0; memcpy(v + 2, fw.edid, 128); return 136;
	case 0x00040001:
		size = fw_pitch() * fw.vh;
		v[0] = size > fw.limit ? 0 : fw.base;
		v[1] = size > fw.limit ? 0 : size;
		return 8;
	case 0x00040002: case 0x00048006: return 4;
	default: return 0;			/* a tag it does not know */
	}
}

/* Look every 500 us for a message, and answer it. */
static void firmware(void)
{
	uint32_t *regs = qt_ram(FAKE, 0x40), *m, at, n;

	if (!fw.on)
		return;
	if (regs[WRITE / 4]) {
		m = qt_ram((regs[WRITE / 4] & ~15u) - BUS, 1024);
		regs[WRITE / 4] = 0;
		fw.messages++;
		for (at = 2; at + 3 <= m[0] / 4 && m[at]; at += 3 + m[at + 1] / 4) {
			if (at + 3 + m[at + 1] / 4 > m[0] / 4)
				qt_fatal("a tag runs over the end of its message");
			n = fw.refuse ? 0 : fw_tag(m[at], m + at + 3);
			if (n)
				m[at + 2] = 0x80000000 | n;
		}
		m[1] = 0x80000000 | fw.refuse;
	}
	qt_after(500, firmware);
}

static void fw_reset(uint32_t limit)
{
	memset(qt_ram(FAKE, 0x40), 0, 0x40);
	((uint32_t *)qt_ram(FAKE, 0x40))[STATUS0 / 4] = EMPTY;
	fw.base = 0x40000000 + RASPI0_VC + 0x200000;	/* another alias */
	fw.align = 1;
	fw.limit = limit;
	fw.w = 800;
	fw.h = 600;
}

static void fw_setup(void)
{
	make_edid();
	fw_reset(2 * PAGE);
	fw.on = true;
	firmware();
}
static const struct qt_board other = {
	.name = "raspi0 with another firmware", .qemu = "arm", .machine = "raspi0",
	.ram_base = 0, .ram_size = 512 << 20, .dma_offset = BUS, .setup = fw_setup,
};

static void other_firmware(void)
{
	struct mk_display_connector c = { 0 };
	unsigned pitch;
	uint64_t start;

	qt_check(qt_bound("bcmfb") == 1 && !mk_display_info(&info) && info.fb_size == 2 * PAGE &&
		 info.fb_offset == 0x200000, "it binds: 0x%lx bytes at offset 0x%lx", info.fb_size, info.fb_offset);
	qt_check(!mk_display_connector(&c) && c.connected && c.edid_size == 128 && c.modes == 2,
		 "a display with an EDID of %lu bytes and %u modes", c.edid_size, c.modes);
	/* Lines twice as long as the driver expects: the same offset is another place. */
	pitch = 0;
	fw.align = 2 * PITCH(640);
	fw.limit *= 4;
	qt_check(!mk_display_modeset(640, 480, XRGB, 2 * PITCH(640), &pitch) && pitch == fw.align && !fw.x &&
		 fw.y == 1, "the firmware pads lines to %u bytes and starts at %u,%u", pitch, fw.x, fw.y);
	pitch = 0;
	fw.align = 2 * PITCH(800);
	qt_check(mk_display_modeset(800, 600, XRGB, 2 * PITCH(800), &pitch) == MK_DISPLAY_UNSUPPORTED,
		 "but not to so many that the screen ends behind the framebuffer");
	fw.limit /= 4;
	pitch = 0;
	fw.align = 1;
	fw.pitch = 1u << 27;		/* times 480 is 0 in 32 bits */
	qt_check(mk_display_modeset(640, 480, XRGB, 0, &pitch) == MK_DISPLAY_UNSUPPORTED,
		 "nor to lines so long that their product with the height overflows");
	fw.pitch = 0;
	pitch = 0;
	fw.lines = 5000;
	qt_check(!mk_display_modeset(640, 480, XRGB, 0, &pitch) && pitch == PITCH(640) &&
		 !mk_display_flip((2 * PAGE / PITCH(640) - 480) * PITCH(640)) &&
		 mk_display_flip((2 * PAGE / PITCH(640) - 479) * PITCH(640)),
		 "no flip behind the framebuffer, whatever number of lines the firmware claims");
	fw.lines = 0;
	pitch = 0;
	fw.base += 4096;
	qt_check(mk_display_modeset(640, 480, XRGB, 0, &pitch) == MK_DISPLAY_FAILED,
		 "a modeset that moves the framebuffer fails");
	fw.base -= 4096;
	fw.refuse = true;
	qt_check(mk_display_modeset(640, 480, XRGB, 0, &pitch) == MK_DISPLAY_UNSUPPORTED,
		 "a refused message fails the modeset");
	fw.refuse = false;
	qt_check(!mk_display_modeset(800, 600, RGB565, 0, &pitch) && !mk_display_flip(pitch * 600),
		 "the driver goes on after both");
	fw.on = false;
	start = qt_now();
	qt_check(mk_display_flip(0) == MK_DISPLAY_FAILED && qt_now() - start < 2100000000,
		 "a flip without an answer fails after %u ms", (unsigned)((qt_now() - start) / 1000000));
	start = qt_now();
	qt_check(mk_display_flip(0) == MK_DISPLAY_FAILED && qt_now() - start < 10000000, "and the next at once");

	qt_unbind("bcmfb");

	fw_reset(PAGE);
	fw.on = true;
	firmware();
	qt_rescan();
	qt_check(qt_bound("bcmfb") == 1 && !mk_display_info(&info) && info.fb_size == PAGE,
		 "with little memory it takes 0x%lx bytes", info.fb_size);
	fw_reset(PAGE - 1);
	qt_rescan();
	qt_check(mk_display_info(&info), "with less it offers no display");
	fw_reset(2 * PAGE);
	fw.pitch = 1u << 28;
	qt_rescan();
	qt_check(mk_display_info(&info), "nor with lines of 256 MiB");
	fw.pitch = 0;
	fw_reset(PAGE);
	fw.on = false;
	start = qt_now();
	qt_rescan();
	qt_check(!qt_bound("bcmfb") && qt_now() - start < 2100000000, "a mailbox that never answers is refused");
}

const struct qt_case qt_cases[] = {
	{ .name = "raspi0", .board = &raspi0, .devices = QT_DEVICES(&raspi0_mbox), .run = run,
	  .intercept = { "/machine/soc/peripherals/mbox", "sysbus-irq" },
	  .args = QT_LIST("-global", "bcm2835-fb.xres=320", "-global", "bcm2835-fb.yres=200") },
	{ .name = "raspi2b", .board = &raspi2b, .devices = QT_DEVICES(&raspi2b_mbox), .run = run,
	  .intercept = { "/machine/soc/peripherals/mbox", "sysbus-irq" },
	  .args = QT_LIST("-global", "bcm2835-fb.xres=1024", "-global", "bcm2835-fb.yres=768") },
	{ .name = "firmware", .board = &other, .devices = QT_DEVICES(&fake_mbox), .run = other_firmware },
	{0}
};
