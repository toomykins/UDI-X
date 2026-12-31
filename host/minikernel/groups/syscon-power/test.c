/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The power-off and reset register of RISC-V virt. Each of the driver's
 * operations ends one boot, and drive.py starts the next. */
#include "group.h"
#include <udi.h>
#include "syscon_power_gio.h"
#include "mk_gio.h"
#include "mk_udi.h"

static void
end(unsigned op, unsigned long code, const char *what)
{
	unsigned status;

	if (!mk_host(what, 0, 0))
		return;
	status = mk_gio(0, op, code, 0, 0, 5000);
	mk_fail("%s: the machine still runs, status %u", what, status);
}

static void
test(void)
{
	char text[32];
	mk_u8 b[4] = { 0 };
	unsigned n = 0;

	if (mk_bound("syscon_power") != 1 || mk_gio_units() != 1) {
		mk_fail("no test finisher");
		return;
	}
	if (!mk_host("boot", text, sizeof text))
		return;
	switch (text[0]) {
	case '0':
		end(POWER_GIO_OP_OFF, 0, "power off");
		return;
	case '1':
		end(POWER_GIO_OP_RESET, 0, "reset");
		return;
	case '2':
		end(POWER_GIO_OP_FAIL, 7, "fail");
		return;
	default:
		break;
	}
	mk_udi_report();
	mk_pass("the machine came back three times");
	n += mk_gio(0, POWER_GIO_OP_OFF, 1, 0, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, POWER_GIO_OP_FAIL, 0x10000, 0, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, POWER_GIO_OP_RESET, 0, b, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, UDI_GIO_OP_CUSTOM + 3, 0, 0, 0, 1000) == UDI_STAT_NOT_SUPPORTED;
	mk_udi_run(50);
	if (n == 4)
		mk_pass("malformed requests are refused and do nothing");
	else
		mk_fail("%u of 4 malformed requests refused", n);
	if (mk_unbind("syscon_power", 5000) && mk_bound("syscon_power") == 0)
		mk_pass("the driver is unbound");
	else
		mk_fail("unbind");
	if (mk_host("still here", 0, 0))
		mk_pass("the machine goes on");
}

MK_GROUP = { .name = "syscon-power", .test = test, .compatible = "sifive,test1" };
