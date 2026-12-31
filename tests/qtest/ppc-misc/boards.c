/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The FPGA of the 405EP evaluation board, and the reset register of the MPC8544. */
#include "../udi_ppc_soc/bubinga_fpga_gio.h"
#include "../udi_syscon_power/syscon_power_gio.h"
#include "ppc.h"

/* ---- FPGA ------------------------------------------------------------------ */

#define FPGA		0xf0300000u
#define UPDATE		BUBINGA_FPGA_GIO_OP_UPDATE

static bool absent;
static unsigned writes;
static uint8_t written[2];	/* the last byte for each register */

static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write) {
		writes++;
		written[offset & 1] = bytes[0];
	} else if (absent)
		bytes[0] = 0xff;
}
const struct qt_device fpga = {
	.name = "fpga", .compatible = { "udi,bubinga-fpga" },
	.regs = { { .base = FPGA, .size = 0x100, .widths = 1, .extra = watch } },
};

static uint8_t reg(unsigned n) { return (uint8_t)qt_read(FPGA + n, 1, QT_BIG); }

void fpga_registers(void)
{
	uint8_t b[4] = { 0 }, value = 0x0f;
	unsigned i, n = 0;

	if (!bound("at first"))
		return;
	qt_check(writes == 0 && mk_gio_size(0) == 2, "binding writes nothing, and there are 2 registers");
	qt_check(request(UDI_GIO_OP_READ, 0, 0, b, 2) == UDI_OK && b[0] == 0 && b[1] == 0x0f,
		 "the registers have their reset values");

	/* The model keeps the second register, and the first is constant. */
	for (i = 0; i < 256; i++) {
		b[0] = (uint8_t)i;
		n += request(UDI_GIO_OP_WRITE, 1, 0, b, 1) == UDI_OK;
		if (qt_fault("other-writer"))
			qt_write(FPGA + 1, 1, QT_BIG, i ^ 0x10);
		n += reg(1) == i;
		b[0] = 0xaa;
		n += request(UDI_GIO_OP_READ, 1, 0, b, 1) == UDI_OK && b[0] == i;
	}
	qt_check(n == 3 * 256 && writes == 256, "register 1 takes all 256 values");
	b[0] = 0x25;
	b[1] = value;
	qt_check(request(UDI_GIO_OP_WRITE, 0, 0, b, 2) == UDI_OK && writes == 258 && written[0] == 0x25 &&
		 reg(1) == value, "both are written at once");
	for (i = n = 0; i < 256; i++) {
		b[0] = (uint8_t)i;		/* which */
		b[1] = (uint8_t)(i * 167 + 13);	/* and what */
		value = (uint8_t)((value & ~i) | (b[1] & i));
		n += request(UPDATE, 1, 0, b, 2) == UDI_OK && reg(1) == value;
	}
	qt_check(n == 256, "%u of 256 updates change their bits only", n);
	b[0] = b[1] = BUBINGA_FPGA_LED1;
	qt_check(request(UPDATE, 0, 0, b, 2) == UDI_OK && written[0] == BUBINGA_FPGA_LED1, "a LED goes on");

	writes = 0;
	n = request(UDI_GIO_OP_READ, 0, 0, b, 3) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 1, 0, b, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 0, 0, b, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, 2, 0, b, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, 0, 1, b, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UPDATE, 2, 0, b, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UPDATE, 0, 0, b, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_CUSTOM + 9, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 8 && writes == 0, "%u of 8 wrong requests are refused and write nothing", n);

	/* Unbind right after requests, before any has an answer. */
	{
		static uint8_t v[8][2];
		unsigned status, ok = 0, ended = 0;

		b[0] = 0;
		request(UDI_GIO_OP_WRITE, 1, 0, b, 1);
		for (i = 0; i < 8; i++) {
			v[i][0] = v[i][1] = (uint8_t)(1 << i);
			if (mk_gio_start(0, (int)i, UPDATE, 1, v[i], 2))
				qt_fatal("not accepted");
		}
		qt_unbind("ppc_soc");
		for (i = 0; i < 8; i++)
			if (mk_gio_done(0, (int)i, &status, NULL)) {
				ok += status == UDI_OK && (reg(1) >> i & 1);
				ended += status == UDI_STAT_TERMINATED && !(reg(1) >> i & 1);
			}
		qt_check(ok + ended == 8, "an unbind overtakes 8 requests: %u are done, %u ended without a trace",
			 ok, ended);
	}
	absent = true;
	qt_rescan();
	qt_check(qt_bound("ppc_soc") == 0 || mk_gio_units() == 0, "registers of all ones are refused");
	absent = false;
	qt_rescan();
	bound("again");
}

/* ---- global utilities --------------------------------------------------------- */

#define GUTS(id, name_, address, size_) \
	const struct qt_device id = { \
		.name = name_, .compatible = { "fsl,mpc8544-guts" }, \
		.regs = { { .base = address, .size = size_, .widths = 4 } } }
GUTS(guts_8544, "global-utilities", 0xe00e0000, 0x1000);
GUTS(guts_e500, "global-utilities", 0xfe00e0000, 0x1000);
GUTS(guts_short, "global-utilities-short", 0xe00e0000, 0xb0);

static const char *reset_event(void)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return qt_qmp_event("RESET");
}

void guts(void)
{
	uint64_t start;
	const char *event;
	unsigned n, status;
	uint8_t b[4] = { 0 };

	/* Of two descriptions, that without the register is refused. */
	if (!qt_check(mk_gio_units() == 1, "driver and client are bound to the right one"))
		return;
	qt_check(!reset_event(), "binding does nothing");
	n = request(POWER_GIO_OP_OFF, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(POWER_GIO_OP_FAIL, 1, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(POWER_GIO_OP_RESET, 1, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_RESET, 0, 1, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_RESET | UDI_GIO_DIR_WRITE, 0, 0, b, 4) != UDI_OK;
	qt_check(n == 5 && !reset_event(), "%u of 5 requests that it does not have do nothing", n);

	start = qt_now();
	if (mk_gio_start(0, 0, qt_fault("other-operation") ? POWER_GIO_OP_OFF : POWER_GIO_OP_RESET, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	event = reset_event();
	qt_check(event && strstr(event, "\"reason\": \"guest-reset\"") && !reset_event(), "the machine is reset once");
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - start >= 1000000000, "as this process goes on, it is told so after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));

	if (mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_unbind("syscon_power");
	qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED && reset_event(),
		 "an unbind ends a request, and the machine is reset");
	qt_rescan();
	qt_check(mk_gio_units() == 1 && !reset_event(), "driver and client are bound again");
}
