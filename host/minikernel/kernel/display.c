/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Display boot: scanout through udi_x_display. The guest draws a frame and
 * announces it on the console. run_display.py takes a screendump, compares
 * every pixel with its own copy of the pattern, and presses that frame's key
 * on a virtio keyboard. Only then does the guest go on, so a missing or
 * wrong frame fails the boot on both sides. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_input.h"
#include "mk_display.h"

#define TIMEOUT		30000	/* ms, for the host to check one frame */
#define BAND		16	/* rows per flush */
#define MAX_WIDTH	1024
#define WRONG_X		321	/* keep these in step with run_display.py */
#define WRONG_Y		123

#define VIRTIO_GPU	0x1050

/* To test another display, add it here and in run_display.py. */
struct target {
	const char *name;
	mk_u16 vendor, device;
	mk_u8 cls, sub;
	unsigned caps, formats;		/* the driver must offer all of these */
};
static const struct target targets[] = {
	/* The standard VGA has the same IDs but is class 03 00. It is on every
	 * default x86 boot and must not select this test. */
	{ "BOCHS", 0x1234, 0x1111, 3, 0x80,
	  MK_DISPLAY_MAPPABLE | MK_DISPLAY_FLUSH_DATA | MK_DISPLAY_FLIP,
	  MK_DISPLAY_FORMAT(MK_DISPLAY_XRGB8888) | MK_DISPLAY_FORMAT(MK_DISPLAY_RGB565) },
	{ "VIOGPU", MK_VIRTIO_VENDOR, VIRTIO_GPU, 3, 0x80,
	  MK_DISPLAY_FLUSH_DATA, MK_DISPLAY_FORMAT(MK_DISPLAY_XRGB8888) },
};

static const struct target *target;
static const mk_pci_dev_t *pci;
static unsigned frame;
static int passes;
static mk_u32 band[BAND * MAX_WIDTH];

/* Select the display before dispatching tests for the keyboard. */
int
mk_display_boot(void)
{
	const mk_pci_dev_t *p;
	unsigned t;
	int i;

	for (i = 0; !mk_group() && (p = mk_pci_dev(i)) != 0; i++)
		for (t = 0; t < sizeof targets / sizeof targets[0]; t++)
			if (p->vendor == targets[t].vendor && p->device == targets[t].device &&
			    p->cls == targets[t].cls && p->sub == targets[t].sub) {
				target = &targets[t];
				pci = p;
				return 1;
			}
	return 0;
}

/* Standard VGA shares the Bochs PCI IDs. Leave it alone on other boots. */
int
mk_bochs_boot(void)
{
	return mk_display_boot() && target->vendor == 0x1234;
}

/* All 32 bits depend on the seed and on both coordinates, so a shifted,
 * swapped or stale line cannot match. RGB565 uses the low half. */
static mk_u32
pixel(unsigned seed, unsigned x, unsigned y)
{
	mk_u32 h = (y << 16 | x) + seed * 0x9E3779B9U;

	h *= 2654435761U;
	h ^= h >> 15;
	h *= 2246822507U;
	return h ^ h >> 13;
}

static int
failed(const char *what, int rc)
{
	mk_printf("FAIL: %s %s (rc %d)\n", target->name, what, rc);
	return 0;
}

/* Send the pattern as flush data. */
static int
draw(unsigned seed, unsigned width, unsigned height, unsigned format)
{
	unsigned bytes = format == MK_DISPLAY_XRGB8888 ? 4 : 2;
	unsigned y, rows, n, k;
	mk_u32 p;
	int rc;

	for (y = 0; y < height; y += rows) {
		rows = height - y < BAND ? height - y : BAND;
		for (n = 0; n < rows * width; n++) {
			p = pixel(seed, n % width, y + n / width);
			for (k = 0; k < bytes; k++, p >>= 8)
				((mk_u8 *)band)[n * bytes + k] = (mk_u8)p;
		}
		rc = mk_display_flush(0, y, width, rows, band,
				      (unsigned long)rows * width * bytes);
		if (rc != 0)
			return failed("flush with data", rc);
	}
	return 1;
}

/* Set the mode and check what the driver then says about the connector. */
static int
modeset(unsigned width, unsigned height, unsigned format, unsigned *pitch)
{
	unsigned want = *pitch, least = width * (format == MK_DISPLAY_XRGB8888 ? 4 : 2);
	struct mk_display_connector c;
	int rc = mk_display_modeset(width, height, format, 0, pitch);

	if (rc != 0)
		return failed("modeset", rc);
	if (*pitch < least || (want != 0 && *pitch != want))
		return failed("modeset pitch", (int)*pitch);
	rc = mk_display_connector(&c);
	if (rc != 0 || !c.active)
		return failed("connector not active after modeset", rc);
	return 1;
}

/* The next key event must be this frame's, pressed or released. */
static int
key(int down)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_input e;
	int rc;

	while (mk_ticks < until) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			if (e.type == MK_ATTACH)
				continue;
			return e.type == MK_REPORT && e.page == 7 && e.usage == 4 + frame &&
			       e.value == down;
		}
		if (rc < 0)
			break;
	}
	return 0;
}

/* Announce what is on the screen and wait for the host's verdict. */
static int
confirm(const char *what, unsigned width, unsigned height, unsigned format)
{
	mk_printf("%s FRAME %u %ux%u %s %s\n", target->name, frame, width, height,
		  format == MK_DISPLAY_XRGB8888 ? "XRGB8888" : "RGB565", what);
	if (!key(1) || !key(0)) {
		mk_printf("FAIL: %s frame %u: not confirmed by the host\n", target->name, frame);
		return 0;
	}
	mk_printf("PASS: %s frame %u (%s) confirmed by the host\n", target->name, frame, what);
	frame++;
	passes++;
	return 1;
}

static int
bind_display(struct mk_display_info *info)
{
	mk_u64 until = mk_ticks + 5000;

	while (mk_display_info(info) != 0) {
		if (mk_ticks >= until)
			return failed("no client bound to the driver", 0);
		mk_udi_run(1);
	}
	mk_udi_report();
	return 1;
}

static int
describe(struct mk_display_info *info)
{
	struct mk_display_connector c;
	int rc;

	if (!bind_display(info))
		return 0;
	if (info->vendor != pci->vendor || info->device != pci->device ||
	    (info->caps & target->caps) != target->caps ||
	    (info->formats & target->formats) != target->formats ||
	    info->connectors != 1 || info->max_width < 1024 || info->max_height < 768) {
		mk_printf("FAIL: %s %04x:%04x caps %x formats %x, %u connectors, max %ux%u\n",
			  target->name, info->vendor, info->device, info->caps, info->formats,
			  info->connectors, info->max_width, info->max_height);
		return 0;
	}
	mk_printf("PASS: %s bound: caps %x formats %x, max %ux%u\n", target->name,
		  info->caps, info->formats, info->max_width, info->max_height);
	passes++;

	rc = mk_display_connector(&c);
	if (rc != 0 || !c.connected || c.active || c.modes == 0 || c.edid_size < 128)
		return failed("connector, EDID or mode list", rc);
	mk_printf("PASS: %s connector: %u modes, %lu EDID bytes\n", target->name,
		  c.modes, c.edid_size);
	passes++;
	return 1;
}

/* Flush data in 32 bits: a good frame, one bad pixel, then a repair. */
static int
flushed_frames(void)
{
	mk_u32 p = pixel(0, WRONG_X, WRONG_Y), wrong = p ^ 0x010000;
	unsigned pitch = 0, other = 0;
	int rc;

	if (!modeset(640, 480, MK_DISPLAY_XRGB8888, &pitch) ||
	    !draw(0, 640, 480, MK_DISPLAY_XRGB8888) ||
	    !confirm("flushed", 640, 480, MK_DISPLAY_XRGB8888))
		return 0;

	/* The low bit of red: the host must report exactly this pixel. */
	rc = mk_display_flush(WRONG_X, WRONG_Y, 1, 1, &wrong, sizeof wrong);
	if (rc != 0)
		return failed("one-pixel flush", rc);
	if (!confirm("wrong pixel", 640, 480, MK_DISPLAY_XRGB8888))
		return 0;

	/* A refused modeset must not disturb the picture. */
	rc = mk_display_modeset(800, 600, 7, 0, &other);
	if (rc != MK_DISPLAY_UNSUPPORTED)
		return failed("modeset with an unknown format not refused", rc);
	mk_printf("PASS: %s modeset with an unknown format refused\n", target->name);
	passes++;
	rc = mk_display_flush(WRONG_X, WRONG_Y, 1, 1, &p, sizeof p);
	if (rc != 0)
		return failed("one-pixel flush", rc);
	return confirm("repaired", 640, 480, MK_DISPLAY_XRGB8888);
}

/* Two buffers drawn through the mapped framebuffer, with padded lines. */
static int
mapped_frames(const struct mk_display_info *info)
{
	const unsigned width = 1024, height = 768;
	unsigned pitch = width * 4 + 256, buffer, x, y;
	unsigned long back = (unsigned long)pitch * height;
	mk_u8 *fb;
	int rc;

	if (info->fb_bar > 5 || pci->bar[info->fb_bar].io || pitch % info->pitch_align ||
	    info->fb_size < 2 * back || info->fb_offset > pci->bar[info->fb_bar].size ||
	    info->fb_size > pci->bar[info->fb_bar].size - info->fb_offset)
		return failed("framebuffer range", (int)info->fb_bar);
	fb = mk_mmio_map(pci->bar[info->fb_bar].base + info->fb_offset, info->fb_size);
	if (fb == 0)
		return failed("framebuffer map", 0);
	if (!modeset(width, height, MK_DISPLAY_XRGB8888, &pitch))
		return 0;
	for (buffer = 0; buffer < 2; buffer++)
		for (y = 0; y < height; y++)
			for (x = 0; x < pitch / 4; x++)
				((volatile mk_u32 *)(fb + buffer * back + y * pitch))[x] =
					x < width ? pixel(2 + buffer, x, y) : 0xFFFFFF;
	rc = mk_display_flush(0, 0, width, height, 0, 0);
	if (rc != 0)
		return failed("flush of the mapped framebuffer", rc);
	if (!confirm("mapped", width, height, MK_DISPLAY_XRGB8888))
		return 0;
	rc = mk_display_flip(back);
	if (rc != 0)
		return failed("flip", rc);
	return confirm("flipped", width, height, MK_DISPLAY_XRGB8888);
}

static int
bochs_tests(void)
{
	struct mk_display_info info;
	unsigned pitch = 0;

	if (!describe(&info) || !flushed_frames())
		return 0;
	if (target->formats & MK_DISPLAY_FORMAT(MK_DISPLAY_RGB565)) {
		if (!modeset(800, 600, MK_DISPLAY_RGB565, &pitch) ||
		    !draw(1, 800, 600, MK_DISPLAY_RGB565) ||
		    !confirm("flushed", 800, 600, MK_DISPLAY_RGB565))
			return 0;
	}
	if (target->caps & MK_DISPLAY_MAPPABLE)
		return mapped_frames(&info);
	return 1;
}

/* Virtio GPU offers only a single fixed mode with inline flush data. */
#define WIDTH		640
#define HEIGHT		480
#define PITCH		(WIDTH * 4)

static int
passed(const char *what)
{
	mk_printf("PASS: VIOGPU %s\n", what);
	passes++;
	return 1;
}

/* Is the connector there, and lit or dark as expected? */
static int
connector(int active)
{
	struct mk_display_connector c;
	int rc = mk_display_connector(&c);

	if (rc != 0 || !c.connected || c.active != active || c.modes != 1 || c.edid_size != 0)
		return failed(active ? "connector not lit" : "connector not dark", rc);
	return 1;
}

static int
gpu_modeset(void)
{
	unsigned pitch = 0;
	int rc = mk_display_modeset(WIDTH, HEIGHT, MK_DISPLAY_XRGB8888, 0, &pitch);

	if (rc != 0 || pitch != PITCH)
		return failed("modeset", rc);
	return connector(1);
}

static int
flush_pixel(mk_u32 value)
{
	int rc = mk_display_flush(WRONG_X, WRONG_Y, 1, 1, &value, sizeof value);

	return rc == 0 ? 1 : failed("one-pixel flush", rc);
}

/* Each of these must be refused and leave the picture alone. */
static int
refusals(void)
{
	unsigned pitch = 0;
	int rc;

	rc = mk_display_modeset(800, 600, MK_DISPLAY_XRGB8888, 0, &pitch);
	if (rc != MK_DISPLAY_NONE)
		return failed("800x600 listed", rc);
	rc = mk_display_modeset(WIDTH, HEIGHT, MK_DISPLAY_RGB565, 0, &pitch);
	if (rc != MK_DISPLAY_UNSUPPORTED)
		return failed("RGB565 not refused", rc);
	pitch = 0;
	rc = mk_display_modeset(WIDTH, HEIGHT, MK_DISPLAY_XRGB8888, PITCH, &pitch);
	if (rc != MK_DISPLAY_FAILED)
		return failed("framebuffer offset not refused", rc);
	pitch = PITCH + 64;
	rc = mk_display_modeset(WIDTH, HEIGHT, MK_DISPLAY_XRGB8888, 0, &pitch);
	if (rc != MK_DISPLAY_FAILED)
		return failed("padded pitch not refused", rc);
	rc = mk_display_flip(0);
	if (rc != MK_DISPLAY_UNSUPPORTED)
		return failed("flip not refused", rc);
	rc = mk_display_flush(0, 0, WIDTH, BAND, 0, 0);
	if (rc != MK_DISPLAY_UNSUPPORTED)
		return failed("flush without data not refused", rc);
	/* The band is full of pixels that would show. */
	rc = mk_display_flush(1, 0, WIDTH, 1, band, PITCH);
	if (rc != MK_DISPLAY_FAILED)
		return failed("flush past the right edge not refused", rc);
	rc = mk_display_flush(0, HEIGHT - 1, WIDTH, 2, band, 2 * PITCH);
	if (rc != MK_DISPLAY_FAILED)
		return failed("flush past the bottom not refused", rc);
	rc = mk_display_flush(0, 0, WIDTH, 2, band, PITCH);
	if (rc != MK_DISPLAY_FAILED)
		return failed("flush with too little data not refused", rc);
	rc = mk_display_flush(0, 0, 0, 1, band, 4);
	if (rc != MK_DISPLAY_FAILED)
		return failed("empty flush not refused", rc);
	return passed("unsupported requests refused");
}

static int
bound(void)
{
	struct mk_display_info info;

	if (!bind_display(&info))
		return 0;
	if (info.vendor != pci->vendor || info.device != pci->device ||
	    info.caps != target->caps || info.formats != target->formats ||
	    info.connectors != 1 || info.max_width != WIDTH || info.max_height != HEIGHT)
		return failed("capabilities", (int)info.caps);
	return passed("bound: 640x480 XRGB8888, flush with data");
}

static int
gpu_tests(void)
{
	mk_u32 right = pixel(0, WRONG_X, WRONG_Y);
	int rc;

	if (!bound() || !connector(0))
		return 0;
	passed("connector: one mode, dark");
	rc = mk_display_flush(0, 0, WIDTH, 1, band, PITCH);
	if (rc != MK_DISPLAY_FAILED)
		return failed("flush before modeset not refused", rc);
	passed("flush before modeset refused");

	if (!gpu_modeset() || !draw(0, WIDTH, HEIGHT, MK_DISPLAY_XRGB8888) ||
	    !confirm("flushed", WIDTH, HEIGHT, MK_DISPLAY_XRGB8888))
		return 0;
	/* The low bit of red: the host must report exactly this pixel. */
	if (!flush_pixel(right ^ 0x010000) || !confirm("wrong pixel", WIDTH, HEIGHT, MK_DISPLAY_XRGB8888))
		return 0;
	if (!refusals() || !flush_pixel(right) || !confirm("repaired", WIDTH, HEIGHT, MK_DISPLAY_XRGB8888))
		return 0;

	rc = mk_display_off();
	if (rc != 0)
		return failed("display off", rc);
	if (!connector(0) || !confirm("off", WIDTH, HEIGHT, MK_DISPLAY_XRGB8888))
		return 0;
	/* Nothing is drawn again: the driver has kept the frame. */
	return gpu_modeset() && confirm("relit", WIDTH, HEIGHT, MK_DISPLAY_XRGB8888);
}

int
mk_display_tests(void)
{
	int bad = target->vendor == MK_VIRTIO_VENDOR ? !gpu_tests() : !bochs_tests();

	mk_printf("MK %s RESULT: %d passed, %d failed\n", target->name, passes, bad);
	return bad;
}
