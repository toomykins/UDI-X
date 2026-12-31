/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The boards and cases for Xilinx' FPGA cores. Each core has a file of its own. */
#include "xilinx.h"

#define MACHINE(id, qemu_, name_, n, ...)	static const struct qt_board id = { \
	.name = name_, .qemu = qemu_, .machine = name_, .setup = intc_setup, \
	.intercept = { .path = "/machine/unattached/device[" #n "]" }, __VA_ARGS__ }
MACHINE(s3a_be, "microblaze", "petalogix-s3adsp1800", 2);
MACHINE(s3a_le, "microblazeel", "petalogix-s3adsp1800", 2);
MACHINE(ml605_be, "microblaze", "petalogix-ml605", 2);
MACHINE(ml605_le, "microblazeel", "petalogix-ml605", 2);
/* This machine ignores shared RAM. Only the DMA engine needs any. */
MACHINE(ml605_ram, "microblazeel", "petalogix-ml605", 2, .args = QT_LIST("-m", "128M"),
	.ram_base = 0x50000000, .ram_size = 128 << 20, .private_ram = true);
MACHINE(ml507, "ppc", "virtex-ml507", 3);

void intc_setup(void)
{
	poke_at(INTC_IER, ~0u);
	poke_at(INTC_MER, 3);
	if (qt_case->run == timer_run)
		timer_firmware();
}

bool intc_edge(unsigned irq)
{
	if (!(reg_at(INTC_ISR) & 1u << irq))
		return false;
	poke_at(INTC_IAR, 1u << irq);
	return true;
}

#define SERIAL	"-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"
#define UART(name_, board_, run_, ...)	{ .name = name_, .board = &board_, .links = { "line" }, .run = run_, \
	.args = QT_LIST(SERIAL), .devices = QT_DEVICES(__VA_ARGS__) }

#define TIMERS(name_, board_, device)	{ .name = name_, .board = &board_, .devices = QT_DEVICES(device), \
	.run = timer_run, .max_step_us = 20 }

#define FLASH	"-drive", "if=mtd,index=0,format=raw,file={dir}/flash0.img", \
		"-drive", "if=mtd,index=3,format=raw,file={dir}/flash3.img"
#define SPI(name_, board_, function, device)	{ .name = name_, .board = &board_, .devices = QT_DEVICES(device), \
	.prepare = spi_images, .run = function, .args = QT_LIST(FLASH) }
#define ALONE(function, device) { .name = "spi-" #function, .board = &ml605_be, .devices = QT_DEVICES(device), \
	.intercept = { "/machine/unattached/device[5]", "sysbus-irq" }, .prepare = spi_images, .run = spi_##function, \
	.args = QT_LIST(FLASH) }

#define NET	"-nic", "socket,id=net1,fd={link:wire},mac=52:54:00:12:34:56"
#define LITE(name_, board_, function, device)	{ .name = "lite-" name_, .board = &board_, .links = { "wire" }, \
	.run = emaclite_##function, .args = QT_LIST(NET), .devices = QT_DEVICES(device), .max_step_us = 10000 }

#define AXI(function, device, ...)	{ .name = "axi-" #function, .board = &ml605_ram, .links = { "wire" }, \
	.run = axienet_##function, .args = QT_LIST(NET), .devices = QT_DEVICES(device), __VA_ARGS__ }

const struct qt_case qt_cases[] = {
	UART("uart-be", s3a_be, uart_run, &uartlite_be),
	UART("uart-le", s3a_le, uart_run, &uartlite_le),
	UART("uart-polled", s3a_be, uart_polled, &uart_bare),
	UART("uart-choice", s3a_be, uart_choice, &uart_swapped, &uart_rateless, &uart_cut, &uart_seven, &uartlite_be),
	TIMERS("timer-s3a-be", s3a_be, &timer_s3a_be), TIMERS("timer-s3a-le", s3a_le, &timer_s3a_le),
	TIMERS("timer-ml605-be", ml605_be, &timer_ml605_be), TIMERS("timer-ml605-le", ml605_le, &timer_ml605_le),
	TIMERS("timer-ml507", ml507, &timer_ml507),
	{ .name = "timer-long", .board = &s3a_be, .devices = QT_DEVICES(&timer_s3a_be), .run = timer_long,
	  .max_step_us = 10000 },
	{ .name = "timer-choice", .board = &s3a_be, .devices = QT_DEVICES(&timer_fickle), .run = timer_choice },
	SPI("spi-be", ml605_be, spi_flash, &spi_be), SPI("spi-le", ml605_le, spi_flash, &spi_le),
	SPI("spi-polled", ml605_be, spi_polled, &spi_bare),
	ALONE(refused, &spi_lines), ALONE(errors, &spi_lines), ALONE(probe, &spi_probed), ALONE(unbind, &spi_lines),
	LITE("be", s3a_be, run, &emaclite_be), LITE("le", s3a_le, run, &emaclite_le),
	LITE("pairs-be", s3a_be, pairs, &emaclite_two), LITE("pairs-le", s3a_le, pairs, &emaclite_two_le),
	LITE("requests", s3a_be, requests, &emaclite_be), LITE("errors", s3a_be, errors, &emaclite_be),
	LITE("busy", s3a_be, busy, &emaclite_be), LITE("busy-pairs", s3a_be, busy, &emaclite_two),
	LITE("link", s3a_be, link, &emaclite_phy), LITE("refused", s3a_be, refused, &emaclite_odd),
	AXI(run, &axienet), AXI(filter, &axienet), AXI(link, &axienet), AXI(gigabit, &axienet_giga),
	AXI(damage, &axienet), AXI(refused, &axienet_odd),
	AXI(recovery, &axienet_shared, .guest_errors = "the DMA engine is sent where there is no memory"),
	{0}
};
