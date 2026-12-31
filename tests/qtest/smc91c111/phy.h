/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A PHY for QEMU's LAN91C111, which has none. It is part of the test, not of
 * QEMU: phy_extra() sees the driver's accesses to the chip, decodes the
 * management frames of IEEE 802.3 clause 22 bit by bit from the MGMT register
 * and answers in its bit MDI. It counts frames that break the rules of the
 * standard or of the chip's data sheet.
 *
 * It also notes the multicast table, which the model ignores.
 */
#ifndef SMC91C111_PHY_H
#define SMC91C111_PHY_H
#include "qtest.h"

#define PHY_ISOLATED	0x0400		/* control: off the chip, as after a reset */
#define PHY_NEGOTIATES	0x1000
#define PHY_RESTART	0x0200
#define PHY_START_MS	50		/* after a reset it cannot be accessed */
#define PHY_AGREE_MS	1500		/* the negotiation takes that long */

static struct {
	unsigned address;		/* on the management bus */
	uint16_t partner;		/* abilities at the other end, 0: no cable */
	uint16_t control, advertised;
	bool lost;			/* status: latched until read */
	uint64_t ready, agreed;		/* virtual times */
	/* the management bus */
	unsigned bank, ones, bits;
	bool clock, data;
	uint32_t shift, written;
	uint16_t out;
	unsigned frames, resets, errors;
	uint16_t multicast[4];
} phy;

static bool phy_link(void)
{
	return phy.partner && phy.control & PHY_NEGOTIATES && qt_now() >= phy.agreed;
}

static void phy_negotiate(void)
{
	phy.lost = true;
	phy.agreed = qt_now() + PHY_AGREE_MS * 1000000ull;
}

static void phy_cable(uint16_t partner)
{
	phy.partner = partner;
	phy_negotiate();
}

static void phy_reset(void)
{
	phy.control = 0x3000 | PHY_ISOLATED;
	phy.advertised = 0;		/* the driver has to say it */
	phy.ready = qt_now() + PHY_START_MS * 1000000ull;
	phy.resets++;
	phy_negotiate();
}

static uint16_t phy_register(unsigned r)
{
	bool lost = phy.lost;

	switch (r) {
	case 0:	return phy.control;
	case 1:
		phy.lost = !phy_link();
		return 0x7809 | (phy_link() ? 0x0020 : 0) | (phy_link() && !lost ? 0x0004 : 0);
	case 2:	return 0x0016;
	case 3:	return 0xf840;
	case 4:	return phy.advertised;
	case 5:	return phy_link() ? phy.partner : 0;
	}
	return 0;
}

static void phy_set(unsigned r, uint16_t value)
{
	if (r == 4)
		phy.advertised = value;
	if (r == 0) {
		phy.control = value & (uint16_t)~PHY_RESTART;
		if (value & PHY_RESTART)
			phy_negotiate();
	}
}

/* A rising edge of the clock. After 32 ones a frame has 2 bits start, 2 bits
 * operation, 5 bits address, 5 bits register, 2 bits to turn around and 16 bits
 * data. The PHY changes its output now, for the driver to read before the next. */
static void phy_edge(bool driven, bool bit)
{
	unsigned address = phy.shift >> 5 & 31, r = phy.shift & 31;
	bool mine = address == phy.address;

	if (!phy.bits) {
		if (driven && bit) {
			phy.ones++;
			return;
		}
		phy.errors += !driven || phy.ones < 32 || qt_now() < phy.ready;
		phy.ones = 0;
		phy.shift = 0;
		phy.bits = 1;
		phy.data = true;
		return;
	}
	phy.bits++;
	if (phy.bits <= 14) {
		phy.errors += !driven;
		phy.shift = phy.shift << 1 | bit;
		if (phy.bits == 14) {
			phy.errors += phy.shift >> 10 != 6 && phy.shift >> 10 != 5;	/* read, write */
			if (phy.shift >> 10 == 6 && (phy.shift >> 5 & 31) == phy.address)
				phy.out = phy_register(phy.shift & 31);
		}
		return;
	}
	if ((phy.shift >> 10 & 3) == 2) {
		phy.errors += driven;
		phy.data = !mine || (phy.bits > 15 && phy.bits < 32 && phy.out >> (31 - phy.bits) & 1);
	} else {
		phy.errors += !driven;
		phy.written = phy.written << 1 | bit;
		if (phy.bits == 32) {
			phy.errors += (phy.written >> 16 & 3) != 2;
			if (mine)
				phy_set(r, (uint16_t)phy.written);
		}
	}
	if (phy.bits == 32) {
		phy.frames += mine;
		phy.bits = 0;
		phy.data = true;
	}
}

static void phy_extra(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	unsigned value = bytes[0] | (width > 1 ? bytes[1] << 8 : 0);
	unsigned r = REG(phy.bank, offset);

	if (offset == R_BANK) {
		if (write)
			phy.bank = value & 7;
	} else if (r == R_MGMT && write) {
		if (value & MGMT_MCLK && !phy.clock)
			phy_edge(value & MGMT_MDOE, value & MGMT_MDO);
		phy.clock = value & MGMT_MCLK;
	} else if (r == R_MGMT) {
		bytes[0] = (uint8_t)((bytes[0] & ~MGMT_MDI) | (phy.data ? MGMT_MDI : 0));
	} else if (r == R_RCR && write && value & RCR_SOFT_RST) {
		phy_reset();
	} else if (phy.bank == 3 && offset < 8 && write) {
		phy.multicast[offset / 2] = (uint16_t)value;
	}
}
#endif
