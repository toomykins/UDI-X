/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_mcf_sdramc has to report the memory that QEMU was started with. */
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/coldfire.h"
#include "mk_gio.h"
#include "../../../drivers/udi_mcf_sdramc/mcf_sdramc_gio.h"

#define SDCS0	0x110
#define SDCS1	0x114
#define RAM	0x40000000ull

static struct qt_device sdramc = MCF5208_SDRAMC("sdramc");

static unsigned bank(uint32_t select, uint32_t w[2])
{
	w[0] = w[1] = ~0u;
	return mk_gio(0, MCF_SDRAMC_GIO_OP_BANK, select, w, 8, 100);
}

static bool bound(void)
{
	return qt_check(qt_bound("mcfsdramc") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == 2,
			"the driver and its client are bound, with two chip selects");
}

static void memory(void)
{
	uint32_t w[2], megabytes = (uint32_t)(qt_case->name[4] - '0');
	uint64_t top;

	for (const char *p = qt_case->name + 5; *p != 'm'; p++)
		megabytes = megabytes * 10 + (uint32_t)(*p - '0');
	if (!bound())
		return;
	if (qt_fault("half"))
		qt_inject("sdramc", 0, SDCS0, 0x40000019, ~0u);
	qt_check(bank(0, w) == UDI_OK && w[0] == RAM && w[1] < 32 && 1u << w[1] == megabytes << 20,
		 "%u MiB at 0x%08x", (1u << w[1]) >> 20, w[0]);
	/* The first and the last word of the bank are memory, and not the same. */
	top = RAM + ((uint64_t)1 << w[1]) - 4;
	qt_write(RAM, 4, QT_BIG, 0x12345678);
	qt_write(top, 4, QT_BIG, 0x9abcdef0);
	qt_check(qt_read(RAM, 4, QT_BIG) == 0x12345678 && qt_read(top, 4, QT_BIG) == 0x9abcdef0,
		 "and it is there");
	qt_check(bank(1, w) == UDI_OK && !w[0] && !w[1], "the second chip select is off");
	qt_unbind("mcfsdramc");
}

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("mcfsdramc") && !mk_gio_units();
}

static void odd(void)
{
	uint32_t w[2], many[6][2];
	unsigned status, answered = 0;
	int i;

	if (!bound())
		return;
	qt_inject("sdramc", 0, SDCS1, 0x80000015, 1);
	qt_check(bank(1, w) == UDI_OK && w[0] == 0x80000000 && w[1] == 22, "a second bank of 4 MiB");
	qt_inject("sdramc", 0, SDCS1, 0x80000012, 1);
	qt_check(bank(1, w) == UDI_OK && !w[0] && !w[1], "a size that does not exist is off");
	qt_inject("sdramc", 0, SDCS0, 0xffffffff, 1);
	qt_check(bank(0, w) == UDI_STAT_HW_PROBLEM, "a read fails when nothing answers");
	qt_check(bank(2, w) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, MCF_SDRAMC_GIO_OP_BANK, 1ul << 32, w, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, MCF_SDRAMC_GIO_OP_BANK, 0, w, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, MCF_SDRAMC_GIO_OP_BANK, 0, w, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, w, 8, 100) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(0, UDI_GIO_OP_WRITE, 0, w, 8, 100) == UDI_STAT_NOT_SUPPORTED, "bad requests are refused");

	qt_inject("sdramc", 0, SDCS0, 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject("sdramc", 0, SDCS0, 0, 0);
	sdramc.regs[0].size = 0x110;
	qt_check(absent(), "not bound: too few registers");
	sdramc.regs[0].size = 0x4000;
	sdramc.compatible[0] = "fsl,mcf5208-pit";
	qt_check(absent(), "not bound: another device");
	sdramc.compatible[0] = "fsl,mcf5208-sdramc";
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && bank(0, w) == UDI_OK, "it binds again");

	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, MCF_SDRAMC_GIO_OP_BANK, 0, many[i], 8);
	qt_unbind("mcfsdramc");
	for (i = 0; i < 6; i++)
		answered += mk_gio_done(0, i, &status, NULL) &&
			(status == UDI_OK || status == UDI_STAT_TERMINATED);
	qt_check(answered == 6, "unbinding answered 6 requests");
}

const struct qt_case qt_cases[] = {
	{ .name = "ram-128m", .board = &mcf5208evb, .args = QT_LIST("-m", "128M"), .devices = QT_DEVICES(&sdramc),
	  .run = memory },
	{ .name = "ram-32m", .board = &mcf5208evb, .args = QT_LIST("-m", "32M"), .devices = QT_DEVICES(&sdramc),
	  .run = memory },
	{ .name = "odd", .board = &mcf5208evb, .args = QT_LIST("-m", "64M"), .devices = QT_DEVICES(&sdramc),
	  .run = odd },
	{0}
};
