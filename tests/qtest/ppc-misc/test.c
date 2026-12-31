/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ppc_soc, and udi_syscon_power for the MPC8544, on QEMU's embedded PowerPC
 * boards. gpio.c, iic.c, gpt.c and boards.c have the checks.
 */
#include "ppc.h"

const struct qt_board ppce500 = { .name = "ppce500", .qemu = "ppc", .machine = "ppce500" };
const struct qt_board mpc8544ds = { .name = "mpc8544ds", .qemu = "ppc", .machine = "mpc8544ds" };
const struct qt_board ref405ep = { .name = "ref405ep", .qemu = "ppc", .machine = "ref405ep" };
const struct qt_board sam460ex = { .name = "sam460ex", .qemu = "ppc", .machine = "sam460ex" };

#define PINS_OUT	.intercept = { .path = "/machine/unattached/device[8]", .output = "unnamed-gpio-out" }
#define PINS_IRQ	.intercept = { .path = "/machine/pic" }
#define UIC_405		.intercept = { .path = "/machine/soc/uic" }
#define UIC_460		.intercept = { .path = "/machine/unattached/device[2]" }
/* The machine stays when it is switched off. */
#define PAUSE		.args = QT_LIST("-action", "shutdown=pause")
/* Two EEPROMs. QEMU's controller reads addresses 0x50 to 0x57 in another way
 * than others. */
#define EEPROMS(bus) .prepare = iic_images, .args = QT_LIST( \
	"-drive", "if=none,id=a,format=raw,file={dir}/a", "-drive", "if=none,id=b,format=raw,file={dir}/b", \
	"-device", "at24c-eeprom,bus=" bus ",address=0x51,rom-size=4096,drive=a", \
	"-device", "at24c-eeprom,bus=" bus ",address=0x41,rom-size=4096,drive=b")

const struct qt_case qt_cases[] = {
	{ .name = "pins", .board = &ppce500, .devices = QT_DEVICES(&gpio_pins), PINS_OUT, .run = pins },
	{ .name = "edges", .board = &ppce500, .devices = QT_DEVICES(&gpio), PINS_IRQ, .run = edges },
	{ .name = "power-pin", .board = &ppce500, .devices = QT_DEVICES(&gpio), PINS_IRQ, PAUSE, .run = power_pin },
	{ .name = "gpio-inflight", .board = &ppce500, .devices = QT_DEVICES(&gpio), PINS_IRQ, .run = gpio_inflight },
	{ .name = "gpio-no-irq", .board = &ppce500, .devices = QT_DEVICES(&gpio_no_irq), .run = gpio_no_interrupt },
	{ .name = "gpio-refused", .board = &ppce500, .devices = QT_DEVICES(&gpio_short, &gpio_arm), .run = gpio_refused },

	{ .name = "iic-ref405ep", .board = &ref405ep, .devices = QT_DEVICES(&iic_405), UIC_405, EEPROMS("i2c"),
	  .run = iic_transfers },
	{ .name = "iic-sam460ex", .board = &sam460ex, .devices = QT_DEVICES(&iic_460_1), UIC_460, EEPROMS("i2c"),
	  .run = iic_transfers },
	{ .name = "iic-board", .board = &sam460ex, .devices = QT_DEVICES(&iic_460_0), UIC_460, .run = iic_board_slaves },
	{ .name = "iic-errors", .board = &ref405ep, .devices = QT_DEVICES(&iic_405), UIC_405, EEPROMS("i2c"),
	  .run = iic_errors },
	{ .name = "iic-inflight", .board = &ref405ep, .devices = QT_DEVICES(&iic_405), UIC_405, EEPROMS("i2c"),
	  .run = iic_inflight },
	{ .name = "iic-refused", .board = &ref405ep, .devices = QT_DEVICES(&iic_no_clock, &iic_slow), UIC_405,
	  .run = iic_refused },

	{ .name = "gpt-refused", .board = &ref405ep, .devices = QT_DEVICES(&gpt_model), .run = gpt_refused },
	{ .name = "timers", .board = &ref405ep, .devices = QT_DEVICES(&gpt_stand_in), .run = timers, .max_step_us = 50 },
	{ .name = "timers-late", .board = &ref405ep, .devices = QT_DEVICES(&gpt_stand_in), .run = timers_late,
	  .max_step_us = 50 },
	{ .name = "timers-inflight", .board = &ref405ep, .devices = QT_DEVICES(&gpt_stand_in), .run = timers_inflight,
	  .max_step_us = 50 },

	{ .name = "fpga", .board = &ref405ep, .devices = QT_DEVICES(&fpga), .run = fpga_registers },
	{ .name = "guts-mpc8544ds", .board = &mpc8544ds, .devices = QT_DEVICES(&guts_8544, &guts_short), .run = guts },
	{ .name = "guts-ppce500", .board = &ppce500, .devices = QT_DEVICES(&guts_e500, &guts_short), .run = guts },
	{0}
};
