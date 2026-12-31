/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's isa-vga through udi_bochs_display: DISPI and the VGA behind I/O
 * ports, the framebuffer at 0xE0000000. The checks are those of bochs-vga. */
#include "checks.h"

static mk_isa_dev_t card = {
	.vendor = MK_ISA_VENDOR, .device = 0x0900, .cls = 3,
	.reg = { { 0xE0000000, 0, 1 }, { 0x1CE, 4, 0 }, { 0x3C0, 0x20, 0 } }
};

static void
setup(void)
{
	char text[8];
	unsigned mb = 0, i;

	if (mk_option("vram", text, sizeof text) <= 0)
		mk_panic("vga-isa: run.sh did not say how much video memory there is");
	for (i = 0; text[i] >= '0' && text[i] <= '9'; i++)
		mb = mb * 10 + (unsigned)(text[i] - '0');
	card.reg[0].size = mb << 20;
	mk_isa_add(&card);
}

static int
open_card(scene_t *s)
{
	const udi_x_display_bind_cb_t *i;

	memset(s, 0, sizeof *s);
	s->id = "vga";
	s->pci = mk_pci_by_id(MK_ISA_VENDOR, 0x0900, 0);
	if (!s->pci || !(i = s->info = screen_find(s->pci->bdf, &s->unit)))
		return mk_fail("vga: no driver is bound");
	if (i->vendor_id != MK_ISA_VENDOR || i->device_id != 0x0900 || i->fb_regset != 0 ||
	    i->fb_offset != 0 || i->fb_size != card.reg[0].size || i->n_connectors != 1 ||
	    i->max_req != QUEUE || i->max_width != 16000 || i->max_height != 12000 ||
	    i->caps != (UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
			UDI_X_DISPLAY_CAP_FLIP) ||
	    i->formats != (UDI_X_DISPLAY_FMT_MASK(XRGB) | UDI_X_DISPLAY_FMT_MASK(R565)))
		return mk_fail("vga: caps %x, formats %x, %u bytes, max %ux%u", i->caps, i->formats,
			       i->fb_size, i->max_width, i->max_height);
	return mk_pass("vga bound: %u KiB, max %ux%u", i->fb_size >> 10, i->max_width,
		       i->max_height);
}

/* The DISPI registers, behind the driver's back. */
static unsigned
dispi(unsigned index)
{
	mk_outw(0x1CE, (mk_u16)index);
	return mk_inw(0x1D0);
}

static int
registers(scene_t *s)
{
	unsigned w = dispi(1), h = dispi(2), bpp = dispi(3), on = dispi(4), virt = dispi(6);

	if (w != 1024 || h != 768 || bpp != 32 || on != 0xC1 || virt != 1024)
		return mk_fail("%s: DISPI has %ux%u-%u in %u, enable %x", s->id, w, h, bpp, virt, on);
	return mk_pass("%s: the DISPI ports hold the mode", s->id);
}

static void
test(void)
{
	static scene_t s;

	mk_udi_report();
	if (is(mk_variant(), "nodispi")) {
		if (mk_bound("screenmap") != 0)
			mk_fail("a VGA without DISPI was bound");
		else
			mk_pass("a VGA without DISPI is left alone");
		return;
	}
	/* SeaBIOS has run the VGA BIOS: the driver starts from text mode. */
	(void)(open_card(&s) && modes(&s, 0, 0) && screen_is(&s, "text") && still_dark(&s) &&
	       picture(&s, 1024, 768, XRGB, 4) && mk_pass("%s: 1024x768 in 32 bits", s.id) &&
	       registers(&s) && one_pixel(&s, 321, 123) && rectangles(&s, 5) &&
	       mk_pass("%s: single pixels and four rectangles at once", s.id) && refusals(&s) &&
	       picture(&s, 800, 600, R565, 9) && one_pixel(&s, 799, 599) && rectangles(&s, 10) &&
	       mk_pass("%s: 800x600 in 16 bits", s.id) && buffers(&s) && flip_limits(&s) &&
	       power(&s) && queue(&s) && off(&s) && unbind(&s, 30));
}

MK_GROUP = { .name = "vga-isa", .test = test, .setup = setup,
	 .use = "bochsfb", .skip = "displaymap" };
