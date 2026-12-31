/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The PHY of the LM3S6965, which QEMU's stellaris_enet leaves out. It is part of
 * the test, not of QEMU: phy_extra() sees the driver's accesses to the management
 * registers and answers in MAC_MRXD. Its registers are those of the data sheet.
 *
 * It also counts how often the interrupts were switched off and MAC_IM read back at
 * once, which only the driver's interrupt preprocessing does.
 */
#ifndef STELLARIS_PHY_H
#define STELLARIS_PHY_H
#include "qtest.h"

#define PHY_AGREE_MS	1500		/* the negotiation takes that long */

static struct {
	bool absent;
	bool cable;
	uint16_t agreed;		/* DIAG_xxx */
	uint16_t control, advertised;
	uint16_t in, out;
	uint64_t done;			/* virtual time */
	unsigned writes, bad;
	unsigned reads[32];
	bool off;			/* MAC_IM was just written with 0 */
	unsigned long masked;
} phy;

static void phy_plug(bool cable, uint16_t agreed)
{
	phy.cable = cable;
	phy.agreed = agreed;
	phy.done = qt_now() + PHY_AGREE_MS * 1000000ull;
}

static bool phy_link(void)
{
	return phy.cable && phy.control & BMCR_ANENABLE && qt_now() >= phy.done;
}

static uint16_t phy_register(unsigned r)
{
	phy.reads[r]++;
	switch (r) {
	case PHY_BMCR:	return phy.control;
	case PHY_BMSR:	return 0x7809 | (phy_link() ? BMSR_LINK | BMSR_ANEGDONE : 0);
	case PHY_ID1:	return 0x000e;
	case PHY_ID1 + 1: return 0x7237;
	case PHY_ANAR:	return phy.advertised;
	case PHY_DIAG:	return phy_link() ? phy.agreed : 0;
	}
	phy.bad++;
	return 0;
}

static void phy_write(unsigned r, uint16_t v)
{
	/* What the driver is expected to write, in this order. */
	static const struct { uint8_t r; uint16_t v; } want[] = {
		{ PHY_BMCR, 0x1000 }, { PHY_ANAR, 0x01e1 }, { PHY_BMCR, 0x1200 },
	};
	const unsigned at = phy.writes++ % 3;

	phy.bad += want[at].r != r || want[at].v != v;
	if (r == PHY_ANAR)
		phy.advertised = v;
	if (r == PHY_BMCR) {
		phy.control = v & (uint16_t)~BMCR_ANRESTART;
		if (v & BMCR_ANRESTART)
			phy.done = qt_now() + PHY_AGREE_MS * 1000000ull;
	}
}

static void phy_extra(uint32_t offset, uint8_t *b, unsigned width, bool write)
{
	uint32_t v = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;

	(void)width;				/* the device takes 4 only */
	phy.masked += phy.off && offset == MAC_IM && !write;
	phy.off = offset == MAC_IM && write && !v;
	if (phy.absent)
		return;
	if (offset == MAC_MTXD && write)
		phy.out = (uint16_t)v;
	if (offset == MAC_MCTL && write && v & MCTL_START) {
		if (v & MCTL_WRITE)
			phy_write(v >> 3 & 31, phy.out);
		else
			phy.in = phy_register(v >> 3 & 31);
	}
	if (offset == MAC_MRXD && !write) {
		b[0] = (uint8_t)phy.in;
		b[1] = (uint8_t)(phy.in >> 8);
	}
}
#endif
