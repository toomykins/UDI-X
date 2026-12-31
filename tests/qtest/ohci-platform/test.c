/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ohci against QEMU's sysbus-ohci on three boards where it has its own
 * bus: the H3, the PXA270 and the SM501, which reaches only its own memory.
 * The EHCI companions are in ../ehci-platform.
 */
#include "boards/orangepi-pc.h"
#include "checks/usb.h"

#define H3_OHCI1	0x01c1b400	/* SPI 75 */
#define PXA_OHCI	0x4c000000
#define SM501_MEMORY	0x10000000	/* 8 MiB */
#define SM501_OHCI	0x13e40000

/* From the start of the registers. OpenHCI 1.0a, chapter 7. */
#define CONTROL		0x04		/* bits 6-7: the state, 2 operational */
#define INTERRUPT	0x0c
#define UNRECOVERABLE	0x10
#define REVISION	0x00

static const struct qt_device h3_ohci = {
	.name = "ohci", .compatible = { "allwinner,sun8i-h3-ohci", "generic-ohci" },
	.regs = { { .base = H3_OHCI1, .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(75) },
};

/* The PXA270 needs its glue registers set first and is an ordinary OHCI then. */
static const struct qt_device pxa_ohci = {
	.name = "ohci", .compatible = { "generic-ohci" },
	.regs = { { .base = PXA_OHCI, .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(0) },
};
static const struct qt_board spitz = {
	.name = "spitz", .qemu = "arm", .machine = "spitz", .args = QT_LIST("-audio", "none"),
	.ram_base = 0xa0000000, .ram_size = 64 << 20, .private_ram = true,
	.intercept = { .path = "/machine/unattached/device[9]", .output = "sysbus-irq" },
};

/* The SM501 has its memory at 0 on its side. The test lays shared memory over
 * the model's, which is what the OHCI then uses. 0 is no address for a
 * descriptor, so the pool starts at 1 MiB. */
static const struct qt_device sm501_ohci = {
	.name = "ohci", .compatible = { "generic-ohci" },
	.regs = { { .base = SM501_OHCI, .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(0) },
};
static const struct qt_board r2d = {
	.name = "r2d", .qemu = "sh4", .machine = "r2d",
	.ram_base = SM501_MEMORY, .ram_size = 8 << 20, .private_ram = true,
	.dma_base = SM501_MEMORY + (1 << 20), .dma_size = 4 << 20, .dma_offset = -(int64_t)SM501_MEMORY,
	.intercept = { .path = "/machine/unattached/device[5]", .output = "sysbus-irq" },
};

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void ohci(void)
{
	if (!qt_check(usb_disk_ready() && qt_bound("udi_ohci") == 1 && qt_bound("udi_usbd") == 1,
		      "controller, bus and disk are bound"))
		return;
	qt_check((reg(CONTROL) & 0xc0) == 0x80, "the controller is operational");
	usb_disk("ohci");
	usb_keyboard();
	usb_hotplug(!strcmp(qt_case->name, "orangepi-pc") ? "usb-bus.5" : "usb-bus.0", NULL);

	/* An unrecoverable error. The driver stops until it is bound again. */
	usb_controller_error("ohci", INTERRUPT, UNRECOVERABLE);
	qt_unbind("udi_ohci");
	qt_check((reg(CONTROL) & 0xc0) != 0x80, "the controller is stopped");

	/* A bus that reads as all ones. */
	qt_inject("ohci", 0, REVISION, 0xffffffff, ~0u);
	qt_rescan();
	qt_run(1000000);
	qt_check(!qt_bound("udi_ohci"), "an absent controller is refused");
	qt_inject("ohci", 0, REVISION, 0, 0);

	qt_rescan();
	qt_check(usb_disk_ready() && usb_disk_works(), "the controller works after it is bound again");
	usb_unbind_reading("udi_ohci", 2000, 0);	/* it takes 60 ms */
	qt_check((reg(CONTROL) & 0xc0) != 0x80, "the controller is stopped");
	qt_run(10000);
}

#define CASE(name_, board_, device, bus, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(&device), \
	.prepare = usb_prepare, .run = ohci, .args = QT_LIST(USB_DRIVE, "-device", USB_STICK bus, ##__VA_ARGS__) }
const struct qt_case qt_cases[] = {
	CASE("orangepi-pc", orangepi_pc, h3_ohci, "usb-bus.5", "-device", "usb-kbd,bus=usb-bus.5"),
	CASE("spitz", spitz, pxa_ohci, "usb-bus.0", "-device", "usb-kbd,bus=usb-bus.0"),
	/* The board has a USB keyboard. */
	CASE("r2d", r2d, sm501_ohci, "usb-bus.0"),
	{0}
};
