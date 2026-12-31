/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The standard VGA in its variants through udi_bochs_display. scene.h draws,
 * and scene.py compares every pixel with a screendump. */
#include "checks.h"

static const char *const ids[] = { "vga", "secondary", "bochs" };	/* slots 16 to 18 */

/* The display in this slot, bound to the client. */
static int
open_display(scene_t *s, unsigned slot)
{
	const udi_x_display_bind_cb_t *i;

	memset(s, 0, sizeof *s);
	s->id = ids[slot - 16];
	s->pci = mk_pci_find(slot << 3);
	if (!s->pci || !(i = s->info = screen_find(slot << 3, &s->unit)))
		return mk_fail("%s: no driver is bound to slot %u", s->id, slot);
	if (s->pci->vendor != 0x1234 || s->pci->device != 0x1111 || s->pci->cls != 3 ||
	    s->pci->sub != (slot == 16 ? 0 : 0x80) || i->vendor_id != 0x1234 ||
	    i->device_id != 0x1111 || i->fb_regset != 0 || i->fb_offset != 0 ||
	    i->fb_size != s->pci->bar[0].size || i->n_connectors != 1 || i->max_req != QUEUE ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
			UDI_X_DISPLAY_CAP_FLIP) ||
	    i->formats != (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(R565)))
		return mk_fail("%s: class %x %x, caps %x, formats %x, %u bytes of %lu", s->id,
			       s->pci->cls, s->pci->sub, i->caps, i->formats, i->fb_size,
			       s->pci->bar[0].size);
	/* bochs-display cannot tell its limit */
	if (i->max_width != (slot == 18 ? 2560 : 16000) ||
	    i->max_height != (slot == 18 ? 1600 : 12000))
		return mk_fail("%s: modes up to %ux%u", s->id, i->max_width, i->max_height);
	return mk_pass("%s bound: class 03%02x, %u KiB, max %ux%u", s->id, s->pci->sub,
		       i->fb_size >> 10, i->max_width, i->max_height);
}

/* 3840 pixels are more than the driver copies at a time. Parts of the picture
 * will do: the rest of the video memory is still black. */
static int
wide(scene_t *s)
{
	return mode(s, 3840, 2160, XRGB, 0, 0) && paint(s, 0, 0, 3840, 5, 1) &&
	       paint(s, 3, 1000, 3801, 40, 2) && paint(s, 0, 2158, 3840, 2, 3) &&
	       screen_is(s, "shows") && mk_pass("%s: rows of 3840 pixels", s->id);
}

/* The DISPI registers, behind the driver's back. */
static volatile mk_u16 *
dispi_of(const mk_pci_dev_t *pci)
{
	return (volatile mk_u16 *)((char *)mk_mmio_map(pci->bar[2].base, 4096) + 0x500);
}

/* QEMU's byte order register. The big-endian-framebuffer property would do the
 * same, but QEMU forgets it when -device sets it. */
static volatile mk_u32 *
order_of(const mk_pci_dev_t *pci)
{
	return (volatile mk_u32 *)((char *)mk_mmio_map(pci->bar[2].base, 4096) + 0x604);
}
#define BIG	0xbebebebeU

/* A display as firmware or an earlier driver leaves it. */
static void
leave(unsigned slot, unsigned w, unsigned h, unsigned enable)
{
	const mk_pci_dev_t *pci = mk_pci_find(slot << 3);
	volatile mk_u16 *dispi;

	if (!pci)
		return;			/* open_display() reports it */
	mk_pci_write(pci->bdf, 4, 2, mk_pci_read(pci->bdf, 4, 2) | 2);
	dispi = dispi_of(pci);
	dispi[1] = (mk_u16)w;
	dispi[2] = (mk_u16)h;
	dispi[3] = 32;
	dispi[4] = (mk_u16)enable;
}

#define LIT	0x41			/* DISPI enabled, linear framebuffer */

/* three: one screen is lit already, and one had a mode that is off again.
 * Neither may be taken for the largest mode of the device, and the first stays
 * lit until the client sets a mode.
 * secondary: the framebuffer is big-endian until then. */
static void
setup(void)
{
	const mk_pci_dev_t *pci = mk_pci_find(17 << 3);

	if (is(mk_variant(), "secondary") && pci) {
		mk_pci_write(pci->bdf, 4, 2, mk_pci_read(pci->bdf, 4, 2) | 2);
		*order_of(pci) = BIG;
	}
	if (!is(mk_variant(), "three"))
		return;
	leave(17, 640, 480, LIT);
	leave(18, 800, 600, 0);
}

/* Three devices and three modes at the same time. */
static void
three(void)
{
	static scene_t s[3];
	int k;

	for (k = 0; k < 3; k++)
		if (!open_display(&s[k], 16 + (unsigned)k))
			return;
	if (dispi_of(s[1].pci)[4] != LIT || dispi_of(s[1].pci)[1] != 640) {
		mk_fail("secondary: the driver changed the firmware's screen");
		return;
	}
	if (!picture(&s[0], 800, 600, XRGB, 1) || !picture(&s[1], 640, 480, R565, 2) ||
	    !picture(&s[2], 1024, 768, XRGB, 3))
		return;
	for (k = 0; k < 3; k++)
		if (!rectangles(&s[k], 10 * (unsigned)k + 10))
			return;
	for (k = 0; k < 3; k++)
		if (!screen_is(&s[k], "shows"))
			return;
	mk_pass("three displays with their own modes");
	/* One goes. The others keep their pictures and still draw. */
	if (!unbind(&s[0], 50))
		return;
	(void)(rectangles(&s[1], 60) && rectangles(&s[2], 70) && screen_is(&s[0], "shows") &&
	       mk_pass("the other two still draw") && queue(&s[2]));
}

static void
test(void)
{
	const char *v = mk_variant();
	int second = is(v, "secondary"), bare = is(v, "bare");
	static scene_t s;
	unsigned w = 1152, h = 864;

	mk_udi_report();
	if (is(v, "nommio")) {
		if (mk_bound("screenmap") != 0)
			mk_fail("a display without registers was bound");
		else
			mk_pass("a VGA without its register BAR is left alone");
		return;
	}
	if (is(v, "three")) {
		three();
		return;
	}
	if (second)
		w = 3840, h = 2160;
	if (bare)
		w = h = 0;
	if (!open_display(&s, second ? 17 : 16) || !modes(&s, w, h))
		return;
#ifdef __x86_64__
	/* SeaBIOS has run the VGA BIOS: the driver starts from text mode. */
	if (!second && !bare && !screen_is(&s, "text"))
		return;
#endif
	if (second && *order_of(s.pci) != BIG) {
		mk_fail("secondary: the framebuffer is not big-endian at the start");
		return;
	}
	if (!still_dark(&s) || (second && !wide(&s)))
		return;
	if (second || bare)
		w = 1024, h = 768;
	(void)(picture(&s, w, h, XRGB, 4) && mk_pass("%s: %ux%u in 32 bits", s.id, w, h) &&
	       one_pixel(&s, 321, 123) && rectangles(&s, 5) &&
	       mk_pass("%s: single pixels and four rectangles at once", s.id) && refusals(&s) &&
	       picture(&s, 800, 600, R565, 9) && one_pixel(&s, 799, 599) && rectangles(&s, 10) &&
	       mk_pass("%s: 800x600 in 16 bits", s.id) && buffers(&s) && flip_limits(&s) &&
	       power(&s) && queue(&s) && off(&s) && unbind(&s, 30));
}

MK_GROUP = { .name = "bochs-vga", .test = test, .setup = setup,
	 .use = "bochsfb", .skip = "displaymap" };
