/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_xhci against every xHCI that QEMU has on a board instead of PCI:
 * sysbus-xhci by itself, and in a DWC_usb3, which udi_xhci must make a host.
 * On the Versal the DWC_usb3 sits in a wrapper with udi_versal_usb2.
 */
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "checks/usb.h"
#include "versal_usb2_gio.h"
#include "mk_gio.h"

/* From the start of the registers. xHCI 1.2, chapter 5. */
#define HCSPARAMS1	0x04		/* bits 0-7: device slots, 24-31: ports */
#define HCCPARAMS1	0x10		/* bit 3: port power is switched */
/* From the operational registers, which follow the capability registers. */
#define USBCMD		0x00		/* bit 0: run */
#define USBSTS		0x04		/* bit 0: halted */
#define HOST_ERROR	0x04
#define NOT_READY	0x800
#define DCBAAP		0x30
#define PORTSC		0x400		/* bits 10-13: speed */
#define FULL_SPEED	1
#define HIGH_SPEED	3
#define SUPER_SPEED	4

/* The global registers of a DWC_usb3. */
#define GSBUSCFG0	0xc100
#define GSBUSCFG1	0xc104
#define GCTL		0xc110		/* bits 12-13: 1 host, 2 device, 3 dual-role */
#define GSNPSID		0xc120
#define GHWPARAMS0	0xc140		/* bits 0-2: 0 is a device only, 1 a host only */
#define GUSB2PHYCFG	0xc200		/* bit 6: suspend the PHY */
#define GEVNTADRLO	0xc400		/* the event buffer of a device */
#define GFLADJ		0xc630

/* ---- the boards --------------------------------------------------------------- */

#define XHCI(id, name_, compatible_, base_, size_, line) static const struct qt_device id = \
	{ .name = name_, .compatible = { compatible_ }, .regs = { { .base = (base_), .size = (size_) } }, \
	  .irqs = { QT_LINE(line) } }

/* All its RAM is above 1 TiB. */
XHCI(sbsa_xhci, "xhci0", "generic-xhci", 0x60110000, 0x10000, 11);
static const struct qt_board sbsa_ref = {
	.name = "sbsa-ref", .qemu = "aarch64", .machine = "sbsa-ref",
	.ram_base = 0x10000000000, .ram_size = 1024 << 20,
	.intercept = { .path = "/machine/unattached/device[4]" },
};

XHCI(microvm_xhci, "xhci0", "generic-xhci", 0xfe900000, 0x4000, 0);
static const struct qt_board microvm = {
	.name = "microvm", .qemu = "x86_64", .machine = "microvm,usb=on",
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[29]", .output = "sysbus-irq" },
};

static uint32_t reg(unsigned n, unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[n]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set(unsigned n, unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[n]->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* What firmware leaves behind: the first core was a USB device (to load
 * software, say), with the board's bus settings and a suspended PHY. */
#define BURSTS		0x0000000e
#define PIPELINE	0x00000700
#define FRAME_LENGTH	0x0c83f0a1
#define EVENTS		0x00200000
static void was_device(void)
{
	set(0, GCTL, (reg(0, GCTL) & ~0x3000u) | 0x2000);
	set(0, GSBUSCFG0, BURSTS);
	set(0, GSBUSCFG1, PIPELINE);
	set(0, GFLADJ, FRAME_LENGTH);
	set(0, GEVNTADRLO, EVENTS);
	set(0, GUSB2PHYCFG, reg(0, GUSB2PHYCFG) | 0x40);
}

/* The second was a host already. */
static void zcu102_firmware(void)
{
	was_device();
	set(1, GCTL, (reg(1, GCTL) & ~0x3000u) | 0x1000);
	set(1, GSBUSCFG0, BURSTS);
	set(1, GEVNTADRLO, EVENTS);
	set(1, GUSB2PHYCFG, reg(1, GUSB2PHYCFG) | 0x40);
}

XHCI(zcu102_usb0, "xhci0", "snps,dwc3", 0xfe200000, 0x10000, 65);
XHCI(zcu102_usb1, "xhci1", "snps,dwc3", 0xfe300000, 0x10000, 70);
static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 1024 << 20, .intercept = { .path = "/machine/soc/gic" }, .setup = zcu102_firmware,
};

/* The Versal's wrapper, with the wrong byte order, a controller that may not
 * master the bus, and its errors enabled. */
#define WRAPPER		0xff9d0000
#define BIGENDIAN	0x40
#define COHERENCY	0x44
#define XHC_BME		0x48
#define IR_STATUS	0x64
#define IR_MASK		0x68
#define IR_ENABLE	0x6c
static uint32_t wrapper(unsigned offset)
{
	return (uint32_t)qt_read(WRAPPER + offset, 4, QT_LITTLE);
}

static void versal_firmware(void)
{
	was_device();
	qt_write(WRAPPER + BIGENDIAN, 4, QT_LITTLE, 1);
	qt_write(WRAPPER + XHC_BME, 4, QT_LITTLE, 0);
	qt_write(WRAPPER + IR_ENABLE, 4, QT_LITTLE, 3);
}

XHCI(versal_usb, "xhci0", "snps,dwc3", 0xfe200000, 0x10000, 22);
static const struct qt_device versal_wrapper = {
	.name = "wrapper", .compatible = { "xlnx,versal-dwc3" },
	.regs = { { .base = WRAPPER, .size = 0x10000, .widths = 4 } },
};
static const struct qt_board versal = {
	.name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt",
	.ram_base = 0, .ram_size = 1024 << 20, .intercept = { .path = "/machine/xlnx-versal/apu-gic" },
	.setup = versal_firmware,
};

/* ---- the test ----------------------------------------------------------------- */

/* The xHCIs come first in every list of devices. */
static unsigned xhcis(void)
{
	unsigned i, n = 0;

	for (i = 0; qt_case->devices[i]; i++)
		n += !strncmp(qt_case->devices[i]->name, "xhci", 4);
	return n;
}

static bool dwc3(void)
{
	return !strcmp(qt_case->devices[0]->compatible[0], "snps,dwc3");
}

static unsigned operational(void)
{
	return (unsigned)qt_read(qt_case->devices[0]->regs[0].base, 1, QT_LITTLE);
}

static void expect_stopped(void)
{
	unsigned i, n = 0;

	for (i = 0; i < xhcis(); i++)
		n += !(reg(i, operational() + USBCMD) & 1) && reg(i, operational() + USBSTS) & 1;
	qt_check(n == xhcis(), "%u controllers are halted", n);
}

/* Ports with a device of this speed. */
static unsigned at_speed(unsigned speed)
{
	unsigned i, p, n = 0;

	for (i = 0; i < xhcis(); i++)
		for (p = 0; p < reg(i, HCSPARAMS1) >> 24; p++) {
			uint32_t v = reg(i, operational() + PORTSC + 16 * p);

			n += (v & 1) && (v >> 10 & 15) == speed;
		}
	return n;
}

static bool all_bound(void)
{
	return qt_check(usb_disk_ready() && qt_bound("udi_xhci") == xhcis() && qt_bound("udi_usbd") == xhcis(),
			"%u controllers and a disk are bound", xhcis());
}

/* At SuperSpeed the model ends each transfer at once, so a read takes no time.
 * For something to happen during one, interrupts wait for 3 ms: the driver has
 * not heard by then that the command, the first of three transfers, is done. */
static void let_interrupts(void)
{
	qt_hold_interrupts(false);
}

static void stretch_read(void)
{
	qt_hold_interrupts(true);
	qt_after(3000, let_interrupts);
}

/* The cores became hosts, and kept what is the board's. */
static void hosts(void)
{
	unsigned i;

	if (qt_fault("lost-settings"))
		set(0, GSBUSCFG0, 0);
	for (i = 0; i < xhcis(); i++) {
		qt_check((reg(i, GCTL) & 0x3800) == 0x1000, "core %u is a host (0x%x)", i, reg(i, GCTL));
		qt_check(!(reg(i, GUSB2PHYCFG) & 0x40), "its PHY is awake");
		qt_check(reg(i, GSBUSCFG0) == BURSTS, "its bus settings are kept (0x%x)", reg(i, GSBUSCFG0));
	}
	qt_check(reg(0, GSBUSCFG1) == PIPELINE && reg(0, GFLADJ) == FRAME_LENGTH, "and the others of core 0");
	qt_check(reg(0, GEVNTADRLO) == 0, "the core that was a device was reset");
	if (xhcis() > 1)
		qt_check(reg(1, GEVNTADRLO) == EVENTS, "the one that was a host was not");
}

static void wrapper_checks(void)
{
	uint32_t s[8] = { 0 }, on = 1, off = 0, all = 3, bad = 4;

	if (qt_fault("no-bus-master"))
		qt_write(WRAPPER + XHC_BME, 4, QT_LITTLE, 0);
	qt_check(qt_bound("versal_usb2") == 1 && mk_gio_units() == 1, "the wrapper and its client are bound");
	qt_check(!wrapper(BIGENDIAN) && wrapper(XHC_BME) == 1 && wrapper(IR_MASK) == 3,
		 "it is little-endian, the controller may master the bus, its interrupts are masked");
	qt_check(mk_gio(0, VUSB2_OP_COHERENCY, 0, &on, 4, 1000) == UDI_OK && wrapper(COHERENCY) == 1,
		 "coherent DMA is on");
	qt_check(mk_gio(0, VUSB2_OP_STATUS, 0, s, sizeof s, 1000) == UDI_OK && s[2] == wrapper(0x38) && s[2] == 0x20 &&
		 !s[3] && s[4] == 1 && s[5] == 1 && !s[6] && s[7] == 3, "STATUS has the registers");
	qt_check(mk_gio(0, VUSB2_OP_COHERENCY, 0, &off, 4, 1000) == UDI_OK && !wrapper(COHERENCY), "and off");
	/* The model never sets an error. */
	qt_inject("wrapper", 0, IR_STATUS, VUSB2_ERR_SYSTEM, 1);
	qt_check(mk_gio(0, VUSB2_OP_STATUS, 0, s, sizeof s, 1000) == UDI_OK && s[6] == VUSB2_ERR_SYSTEM,
		 "an error is reported");
	qt_check(mk_gio(0, VUSB2_OP_CLEAR, 0, &all, 4, 1000) == UDI_OK, "errors are cleared");
	qt_check(mk_gio(0, VUSB2_OP_CLEAR, 0, &bad, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, VUSB2_OP_COHERENCY, 0, &all, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, VUSB2_OP_STATUS, 0, s, 28, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, s, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "bad requests are refused");
	qt_inject("wrapper", 0, XHC_BME, 0xffffffff, 1);
	qt_check(mk_gio(0, VUSB2_OP_STATUS, 0, s, sizeof s, 1000) == UDI_STAT_NOT_RESPONDING,
		 "a wrapper that has gone is reported");
	qt_unbind("versal_usb2");
	qt_check(wrapper(XHC_BME) == 1 && usb_disk_works(), "the controller works on without the wrapper's driver");

	qt_inject("wrapper", 0, XHC_BME, 0, ~0u);
	qt_rescan();
	qt_check(!qt_bound("versal_usb2"), "a wrapper that does not take the settings is refused");
	qt_inject("wrapper", 0, 0, 0, 0);
	qt_rescan();
	qt_check(qt_bound("versal_usb2") == 1, "it is bound the next time");
}

/* The model has two device slots there: the disk and the keyboard. */
static void too_many(void)
{
	unsigned inputs = qt_bound("udi_uhid");

	qt_qmp("{\"execute\": \"device_add\", \"arguments\": {\"driver\": \"usb-tablet\", \"id\": \"third\", "
	       "\"bus\": \"usb-bus.0\"}}");
	qt_run(1000000);
	qt_check(at_speed(HIGH_SPEED) == 2 && (reg(0, HCSPARAMS1) & 0xff) == 2,
		 "a third device is on a port, and there are 2 slots");
	qt_check(qt_bound("udi_uhid") == inputs && usb_disk_works(), "it is left out, the disk works");
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"third\"}}");
	qt_check(QT_WAIT(usb_unplugged("third"), 1000), "it is unplugged");
}

static void refused(uint32_t offset, uint32_t value, const char *what)
{
	qt_inject("xhci0", 0, offset, value, ~0u);
	qt_rescan();
	qt_check(qt_bound("udi_xhci") == xhcis() - 1, "%s is refused", what);
}

/* An error in the fifth read of USBSTS of a bring-up, when the controller runs. */
static void refused_running(void)
{
	qt_inject("xhci0", 0, operational() + USBSTS, HOST_ERROR, 1);
	qt_inject_skip(4);
	qt_rescan();
	qt_check(!qt_injections_left() && qt_bound("udi_xhci") == xhcis() - 1, "one that fails at its start is refused");
	qt_check(!(reg(0, operational() + USBCMD) & 1), "and stopped");
}

static void xhci(void)
{
	unsigned i, n = xhcis();
	char bus[24], name[16];

	if (!all_bound())
		return;
	if (dwc3())
		hosts();
	if (qt_case->board == &versal) {
		wrapper_checks();
		if (!all_bound())
			return;
	}
	if (qt_case->board == &sbsa_ref)
		qt_check(reg(0, operational() + DCBAAP + 4) == 0x100, "the controller's memory is above 1 TiB");
	usb_disk("xhci0");
	usb_keyboard();
	qt_check(at_speed(SUPER_SPEED) == 1 && at_speed(HIGH_SPEED) == 1,
		 "the disk runs at SuperSpeed, the keyboard at high speed");
	if (qt_case->board == &versal)
		too_many();
	/* The disk visits every controller and ends on the first one. */
	for (i = 1; i <= n; i++) {
		unsigned long interrupts;

		snprintf(bus, sizeof bus, "usb-bus.%u", i % n);
		snprintf(name, sizeof name, "xhci%u", i % n);
		interrupts = qt_interrupts(name);
		stretch_read();
		usb_hotplug(bus, NULL);
		qt_check(qt_interrupts(name) - interrupts >= 10, "%s interrupts", name);
	}

	usb_controller_error("xhci0", operational() + USBSTS, HOST_ERROR);
	qt_unbind("udi_xhci");
	expect_stopped();

	/* A bus that reads as all ones, and a controller that is never ready. */
	refused(0, 0xffffffff, "an absent controller");
	refused(operational() + USBSTS, NOT_READY, "a controller that does not get ready");
	refused_running();
	if (dwc3()) {
		refused(GSNPSID, 0xffffffff, "an absent core");
		refused(GSNPSID, 0x33313130, "another core");
		refused(GHWPARAMS0, 0x40204048, "a core that can only be a device");
		refused(GCTL, 0x2000, "a core that does not become a host");
	}
	qt_inject("xhci0", 0, 0, 0, 0);

	qt_rescan();
	qt_check(usb_disk_ready() && usb_disk_works(), "the controller works after it is bound again");
	stretch_read();
	usb_unbind_reading("udi_xhci", 2000, 0);
	expect_stopped();
	qt_run(10000);
}

/* A disk and a keyboard behind a hub, a full-speed one in QEMU. */
static void hub(void)
{
	if (!all_bound())
		return;
	qt_check(at_speed(FULL_SPEED) == 1 && !at_speed(SUPER_SPEED), "a full-speed hub is all there is");
	usb_disk("xhci0");
	usb_keyboard();
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"hub\"}}");
	qt_check(QT_WAIT(usb_unit() < 0 && !qt_bound("umass") && !qt_bound("udi_uhid") && usb_unplugged("hub"), 5000),
		 "the hub is unplugged with both");
	usb_plug("usb-bus.0", NULL);
}

/* As many ports as QEMU can have, and their power is switched, which the model
 * never says. */
static void ports(void)
{
	if (!all_bound())
		return;
	qt_check(reg(0, HCSPARAMS1) >> 24 == 30, "the controller has %u ports", reg(0, HCSPARAMS1) >> 24);
	qt_unbind("udi_xhci");
	qt_inject("xhci0", 0, HCCPARAMS1, reg(0, HCCPARAMS1) | 8, 1);
	qt_rescan();
	qt_check(usb_disk_ready() && !qt_injections_left() && usb_disk_works(), "the disk works with switched ports");
}

/* The first node has fewer registers than it needs. */
static void small(void)
{
	qt_check(qt_bound("udi_xhci") == xhcis() - 1 && qt_bound("udi_usbd") == xhcis() - 1,
		 "a controller with too few registers is refused");
}
XHCI(small_window, "xhci0", "generic-xhci", 0xfe900000, 0x1c, 0);
XHCI(small_doorbells, "xhci0", "generic-xhci", 0xfe900000, 0x2000, 0);
XHCI(small_dwc3, "xhci0", "snps,dwc3", 0xfe200000, 0xc000, 65);

#define CASE(name_, board_, run_, args_, ...) { .name = name_, .board = &board_, .run = run_, \
	.prepare = usb_prepare, .args = args_, .devices = QT_DEVICES(__VA_ARGS__) }
#define DEVICES(keyboard) QT_LIST(USB_DRIVE, "-device", USB_STICK "usb-bus.0", "-device", "usb-kbd,bus=" keyboard)
const struct qt_case qt_cases[] = {
	CASE("sbsa-ref", sbsa_ref, xhci, DEVICES("usb-bus.0"), &sbsa_xhci),
	CASE("microvm", microvm, xhci, DEVICES("usb-bus.0"), &microvm_xhci),
	CASE("zcu102", zcu102, xhci, DEVICES("usb-bus.1"), &zcu102_usb0, &zcu102_usb1),
	CASE("versal", versal, xhci, DEVICES("usb-bus.0"), &versal_usb, &versal_wrapper),
	CASE("microvm-hub", microvm, hub, QT_LIST(USB_DRIVE, "-device", "usb-hub,id=hub,bus=usb-bus.0,port=1",
		"-device", USB_STICK "usb-bus.0,port=1.1", "-device", "usb-kbd,bus=usb-bus.0,port=1.2"), &microvm_xhci),
	CASE("sbsa-ref-ports", sbsa_ref, ports, QT_LIST("-global", "sysbus-xhci.p2=15", "-global", "sysbus-xhci.p3=15",
		USB_DRIVE, "-device", USB_STICK "usb-bus.0"), &sbsa_xhci),
	{ .name = "microvm-window", .board = &microvm, .run = small, .devices = QT_DEVICES(&small_window) },
	{ .name = "microvm-doorbells", .board = &microvm, .run = small, .devices = QT_DEVICES(&small_doorbells) },
	{ .name = "zcu102-small", .board = &zcu102, .run = small, .devices = QT_DEVICES(&small_dwc3, &zcu102_usb1) },
	{0}
};
