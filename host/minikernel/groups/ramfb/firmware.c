/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The DMA interface of fw_cfg, after QEMU's docs/specs/fw_cfg.rst, without
 * UDI. The device is done when the write to its register returns. */
#include "mk.h"
#include "firmware.h"

#define SIZE		28
#define FILES		64
#define DIRECTORY	0x19		/* a count, then 64 bytes for each file */
#define READ		0x02
#define SELECT		0x08
#define WRITE		0x10

static mk_u8 pixels[640 * 480 * 4];

static void
be32(mk_u8 *p, mk_u32 v)
{
	p[0] = (mk_u8)(v >> 24);
	p[1] = (mk_u8)(v >> 16);
	p[2] = (mk_u8)(v >> 8);
	p[3] = (mk_u8)v;
}

static int
dma(unsigned item, mk_u32 how, void *data, mk_u32 len)
{
	static mk_u8 d[16] __attribute__((aligned(16)));
	mk_u64 at = (mk_uptr)data;
	mk_u8 reg[8];
	mk_u32 half[2];

	be32(d, (mk_u32)item << 16 | SELECT | how);
	be32(d + 4, len);
	be32(d + 8, (mk_u32)(at >> 32));
	be32(d + 12, (mk_u32)at);
	at = (mk_uptr)d;
	be32(reg, (mk_u32)(at >> 32));
	be32(reg + 4, (mk_u32)at);
	memcpy(half, reg, sizeof half);
#ifdef MK_VIRT
	{
		volatile mk_u32 *r = (volatile mk_u32 *)
			(mk_uptr)(mk_plat_by_compatible("qemu,fw-cfg-mmio", 0)->reg[0].base + 16);

		mk_io_fence();
		r[0] = half[0];
		r[1] = half[1];
		mk_io_fence();
	}
#else
	__asm__ __volatile__("" ::: "memory");
	mk_outl(0x514, half[0]);
	mk_outl(0x518, half[1]);
	__asm__ __volatile__("" ::: "memory");
#endif
	return (((volatile mk_u8 *)d)[0] | ((volatile mk_u8 *)d)[1] |
		((volatile mk_u8 *)d)[2] | ((volatile mk_u8 *)d)[3]) == 0;
}

/* The item of etc/ramfb, or 0 */
static unsigned
item(void)
{
	static mk_u8 dir[4 + 64 * FILES];
	unsigned i;

	if (!dma(DIRECTORY, READ, dir, sizeof dir))
		return 0;
	for (i = 4; i < sizeof dir; i += 64)
		if (memcmp(dir + i + 8, "etc/ramfb", 10) == 0)
			return (unsigned)dir[i + 4] << 8 | dir[i + 5];
	return 0;
}

int
firmware_get(unsigned char picture[SIZE])
{
	unsigned n = item();

	return n != 0 && dma(n, READ, picture, SIZE);
}

int
firmware_put(const unsigned char picture[SIZE])
{
	static mk_u8 copy[SIZE];
	unsigned n = item();

	memcpy(copy, picture, SIZE);
	return n != 0 && dma(n, WRITE, copy, SIZE);
}

int
firmware_shows(unsigned width, unsigned height)
{
	mk_u8 p[SIZE];
	mk_u64 at = (mk_uptr)pixels;

	memset(pixels, 0x55, sizeof pixels);
	memset(p, 0, sizeof p);
	be32(p, (mk_u32)(at >> 32));
	be32(p + 4, (mk_u32)at);
	be32(p + 8, 0x34325258);		/* XRGB8888 */
	be32(p + 16, width);
	be32(p + 20, height);
	be32(p + 24, width * 4);
	return firmware_put(p);
}
