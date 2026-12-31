/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ehci against every EHCI that QEMU has on a board: the sysbus-ehci-usb
 * family, some with OHCI companions for full speed, and usb-chipidea.
 */
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/orangepi-pc.h"
#include "checks/usb.h"
#include "mxs_usbphy_gio.h"
#include "mk_gio.h"

/* From the start of the EHCI registers. EHCI 1.0, chapter 2. */
#define USBCMD		0x00		/* after the capability registers. bit 0: run */
#define USBSTS		0x04		/* bit 12: halted */
#define PORTSC		0x44		/* of the first port */
#define USBMODE		0x68		/* ChipIdea only. bits 0-1: 3 is a host */
#define HOST_ERROR	0x10
#define CONFIGFLAG	0x40

#define REGS(base_, size_)	.regs = { { .base = (base_), .size = (size_) } }
#define EHCI(id, n, compatible_, base, size, line) static const struct qt_device id = \
	{ .name = "ehci" #n, .compatible = { compatible_ }, REGS(base, size), .irqs = { QT_LINE(line) } }
#define OHCI(id, n, compatible_, base, size, line) static const struct qt_device id = \
	{ .name = "ohci" #n, .compatible = { compatible_ }, REGS(base, size), .irqs = { QT_LINE(line) } }

/* ---- the boards --------------------------------------------------------------- */

EHCI(h3_ehci0, 0, "allwinner,sun8i-h3-ehci", 0x01c1a000, 0x100, 72);
EHCI(h3_ehci1, 1, "allwinner,sun8i-h3-ehci", 0x01c1b000, 0x100, 74);
EHCI(h3_ehci2, 2, "allwinner,sun8i-h3-ehci", 0x01c1c000, 0x100, 76);
EHCI(h3_ehci3, 3, "allwinner,sun8i-h3-ehci", 0x01c1d000, 0x100, 78);

EHCI(a10_ehci0, 0, "allwinner,sun4i-a10-ehci", 0x01c14000, 0x100, 39);
EHCI(a10_ehci1, 1, "allwinner,sun4i-a10-ehci", 0x01c1c000, 0x100, 40);
OHCI(a10_ohci0, 0, "generic-ohci", 0x01c14400, 0x100, 64);
OHCI(a10_ohci1, 1, "generic-ohci", 0x01c1c400, 0x100, 65);
static const struct qt_board cubieboard = {
	.name = "cubieboard", .qemu = "arm", .machine = "cubieboard,usb=on",
	.ram_base = 0x40000000, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc" },
};

EHCI(exynos_ehci, 0, "samsung,exynos4210-ehci", 0x12580000, 0x100, 0);
static const struct qt_board smdkc210 = {
	.name = "smdkc210", .qemu = "arm", .machine = "smdkc210",
	.ram_base = 0x40000000, .ram_size = 1024 << 20, .private_ram = true,
	/* Its interrupt goes through a combiner to a GIC. */
	.intercept = { .path = "/machine/unattached/device[32]", .output = "sysbus-irq" },
};

EHCI(npcm_ehci, 0, "nuvoton,npcm750-ehci", 0xf0806000, 0x1000, 61);
OHCI(npcm_ohci, 0, "generic-ohci", 0xf0807000, 0x1000, 62);
static const struct qt_board npcm750_evb = {
	.name = "npcm750-evb", .qemu = "arm", .machine = "npcm750-evb",
	.ram_base = 0, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a9mpcore/gic" },
};

EHCI(ppc460_ehci, 0, "ibm,usb-ehci-460ex", 0x4bffd0400, 0x90, 29);
OHCI(ppc460_ohci, 0, "ohci-le", 0x4bffd0000, 0x60, 30);
static const struct qt_board sam460ex = {
	.name = "sam460ex", .qemu = "ppc", .machine = "sam460ex",
	.ram_base = 0, .ram_size = 512 << 20, .intercept = { .path = "/machine/unattached/device[4]" },
};

EHCI(imx6_usb0, 0, "fsl,imx6q-usb", 0x02184000, 0x200, 43);
EHCI(imx6_usb1, 1, "fsl,imx6q-usb", 0x02184200, 0x200, 40);
EHCI(imx6_usb2, 2, "fsl,imx6q-usb", 0x02184400, 0x200, 41);
EHCI(imx6_usb3, 3, "fsl,imx6q-usb", 0x02184600, 0x200, 42);
static const struct qt_board sabrelite = {
	.name = "sabrelite", .qemu = "arm", .machine = "sabrelite",
	.ram_base = 0x10000000, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a9mpcore/gic" },
};

/* The PHYs of ports 0 and 1. The other ports of the i.MX6Q are HSIC. */
#define PHY(id, n, compatible_, base) static const struct qt_device id = \
	{ .name = "usbphy" #n, .compatible = { compatible_, "fsl,imx23-usbphy" }, REGS(base, 0x1000) }
PHY(imx6_phy0, 0, "fsl,imx6q-usbphy", 0x020c9000);
PHY(imx6_phy1, 1, "fsl,imx6q-usbphy", 0x020ca000);

PHY(ul_phy0, 0, "fsl,imx6ul-usbphy", 0x020c9000);
PHY(ul_phy1, 1, "fsl,imx6ul-usbphy", 0x020ca000);
EHCI(ul_usb0, 0, "fsl,imx6ul-usb", 0x02184000, 0x200, 43);
EHCI(ul_usb1, 1, "fsl,imx6ul-usb", 0x02184200, 0x200, 42);
static const struct qt_board mcimx6ul_evk = {
	.name = "mcimx6ul-evk", .qemu = "arm", .machine = "mcimx6ul-evk",
	.ram_base = 0x80000000, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
};

EHCI(imx7_usb0, 0, "fsl,imx7d-usb", 0x30b10000, 0x200, 43);
EHCI(imx7_usb1, 1, "fsl,imx7d-usb", 0x30b20000, 0x200, 42);
EHCI(imx7_usb2, 2, "fsl,imx7d-usb", 0x30b30000, 0x200, 40);
static const struct qt_board mcimx7d_sabre = {
	.name = "mcimx7d-sabre", .qemu = "arm", .machine = "mcimx7d-sabre",
	.ram_base = 0x80000000, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
};

EHCI(imx25_usb0, 0, "fsl,imx25-usb", 0x53ff4000, 0x200, 37);
EHCI(imx25_usb1, 1, "fsl,imx25-usb", 0x53ff4400, 0x200, 35);
static const struct qt_board imx25_pdk = {
	.name = "imx25-pdk", .qemu = "arm", .machine = "imx25-pdk",
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/avic" },
};

EHCI(zynq_usb0, 0, "xlnx,zynq-usb-2.20a", 0xe0002000, 0x1000, 21);
EHCI(zynq_usb1, 1, "xlnx,zynq-usb-2.20a", 0xe0003000, 0x1000, 44);
static const struct qt_board zynq = {
	.name = "xilinx-zynq-a9", .qemu = "arm", .machine = "xilinx-zynq-a9",
	.ram_base = 0, .ram_size = 128 << 20, .intercept = { .path = "/machine/unattached/device[3]/gic" },
};

/* ---- the i.MX6 PHYs ------------------------------------------------------------ */

#define PHY_PWD		0x00
#define PHY_CTRL	0x30
#define PHY_VERSION	0x80
#define PHY_RUNNING	0x20c000	/* both UTMI levels, not in reset, not gated; bit 21 stays from reset */

static uint32_t phy_reg(unsigned n, unsigned offset)
{
	return (uint32_t)qt_read(0x020c9000 + n * 0x1000 + offset, 4, QT_LITTLE);
}

static void phys(void)
{
	unsigned i;

	qt_check(qt_bound("mxsphy") == 2 && mk_gio_units() == 2, "two PHYs and their clients are bound");
	for (i = 0; i < 2; i++) {
		uint32_t s[4] = { 0 }, on = 1, off = 0, bad = 2;

		if (qt_fault("dead-phy"))
			qt_inject("usbphy0", 0, PHY_CTRL, 0xffffffff, 1);
		qt_check(!phy_reg(i, PHY_PWD) && phy_reg(i, PHY_CTRL) == PHY_RUNNING, "PHY %u runs (0x%x)", i,
			 phy_reg(i, PHY_CTRL));
		qt_check(mk_gio(i, MXSPHY_OP_DETECT, 0, &on, 4, 1000) == UDI_OK &&
			 phy_reg(i, PHY_CTRL) == (PHY_RUNNING | 2) && phy_reg(!i, PHY_CTRL) == PHY_RUNNING,
			 "its disconnect detector is on");
		qt_check(mk_gio(i, MXSPHY_OP_STATUS, 0, s, sizeof s, 1000) == UDI_OK && !s[0] &&
			 s[1] == (PHY_RUNNING | 2) && s[3] == phy_reg(i, PHY_VERSION), "STATUS: version 0x%x", s[3]);
		qt_check(mk_gio(i, MXSPHY_OP_DETECT, 0, &off, 4, 1000) == UDI_OK &&
			 phy_reg(i, PHY_CTRL) == PHY_RUNNING, "and off");
		qt_check(mk_gio(i, MXSPHY_OP_DETECT, 0, &bad, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
			 mk_gio(i, MXSPHY_OP_STATUS, 0, s, 12, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
			 mk_gio(i, UDI_GIO_OP_READ, 0, s, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "bad requests are refused");
		qt_inject(i ? "usbphy1" : "usbphy0", 0, PHY_CTRL, 0xffffffff, 1);
		qt_check(mk_gio(i, MXSPHY_OP_STATUS, 0, s, sizeof s, 1000) == UDI_STAT_NOT_RESPONDING,
			 "a PHY that has gone is reported");
	}
	qt_unbind("mxsphy");
	qt_check(phy_reg(0, PHY_CTRL) >> 30 == 3 && phy_reg(1, PHY_CTRL) >> 30 == 3 && phy_reg(0, PHY_PWD) &&
		 phy_reg(1, PHY_PWD), "the PHYs are in reset and powered down");
	/* Without its clock the block reads as zeroes. */
	qt_inject("usbphy0", 0, PHY_VERSION, 0, ~0u);
	qt_rescan();
	qt_check(qt_bound("mxsphy") == 1, "a PHY without a clock is refused");
	qt_inject("usbphy0", 0, PHY_VERSION, 0, 0);
	qt_rescan();
	qt_check(qt_bound("mxsphy") == 2, "it is bound the next time");
}

/* ---- the test ----------------------------------------------------------------- */

static unsigned n_devices(const char *name)
{
	unsigned i, n = 0;

	for (i = 0; qt_case->devices[i]; i++)
		n += !strncmp(qt_case->devices[i]->name, name, strlen(name));
	return n;
}

static unsigned ehcis(void) { return n_devices("ehci"); }
static unsigned ohcis(void) { return n_devices("ohci"); }

/* The EHCIs come first in every list of devices. ChipIdea cores have 256 bytes
 * of their own before the EHCI registers. */
static bool chipidea(void)
{
	return strstr(qt_case->devices[0]->compatible[0], "fsl,") || strstr(qt_case->devices[0]->compatible[0], "zynq");
}

static unsigned operational(unsigned n)
{
	unsigned caps = chipidea() ? 0x100 : 0;

	return caps + (unsigned)qt_read(qt_case->devices[n]->regs[0].base + caps, 1, QT_LITTLE);
}

static uint32_t reg(unsigned n, unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[n]->regs[0].base + operational(n) + offset, 4, QT_LITTLE);
}

static void expect_stopped(void)
{
	unsigned i, n = 0;

	for (i = 0; i < ehcis(); i++)
		n += !(reg(i, USBCMD) & 1) && reg(i, USBSTS) & 0x1000 && (chipidea() || !(reg(i, CONFIGFLAG) & 1));
	qt_check(n == ehcis(), "%u controllers are halted", n);
}

/* QEMU puts a full-speed hub into the last free port of a bus unless the device
 * names its port. */
#define ONE_PORT	(!strncmp(qt_case->name, "npcm750-evb", 11) ? "1" : NULL)

static bool all_bound(void)
{
	return qt_check(usb_disk_ready() && qt_bound("udi_ehci") == ehcis() && qt_bound("udi_ohci") == ohcis() &&
			qt_bound("udi_usbd") == ehcis() + ohcis(), "%u EHCIs, %u OHCIs and a disk are bound",
			ehcis(), ohcis());
}

static void refused(uint32_t offset, uint32_t value, const char *what)
{
	qt_inject("ehci0", 0, offset, value, ~0u);
	qt_rescan();
	qt_check(qt_bound("udi_ehci") == ehcis() - 1, "%s is refused", what);
}

/* What QEMU's model lacks of a real core, laid over its registers: the ID, a
 * mode that sticks and the speed of the port. The device on port 1 stays the
 * high-speed disk. */
static void real_chipidea(void)
{
	unsigned regs = operational(0);

	qt_inject("ehci0", 0, 0, 0xe4a1fa05, ~0u);
	qt_inject_also("ehci0", 0, regs + USBMODE, 3, ~0u);
	qt_inject_also("ehci0", 0, regs + PORTSC, 0x00001005, ~0u);	/* connected, enabled, full speed */
	qt_rescan();
	/* The high-speed disk below takes 0.2 s. */
	qt_check(qt_bound("udi_ehci") == ehcis() && !QT_WAIT(usb_unit() >= 0, 500),
		 "a core with an ID is bound, a full-speed device in its port is not used");

	qt_inject("ehci0", 0, 0, 0xe4a1fa05, ~0u);
	qt_inject_also("ehci0", 0, regs + USBMODE, 3, ~0u);
	qt_inject_also("ehci0", 0, regs + PORTSC,
		       qt_fault("full-speed") ? 0x00001005 : 0x08001005, ~0u);		/* high speed */
	qt_rescan();
	qt_check(QT_WAIT(usb_unit() >= 0, 1000) && usb_disk_works(), "a high-speed disk in its port works");
}

static void ehci(void)
{
	unsigned i, n = ehcis();
	unsigned long companion = 0;
	char bus[24];

	if (!all_bound())
		return;
	if (n_devices("usbphy")) {
		phys();
		if (!all_bound())
			return;
	}
	usb_disk("ehci0");
	if (strcmp(qt_case->name, "npcm750-evb")) {	/* it has one port */
		if (!strcmp(qt_case->name, "cubieboard"))
			companion = qt_interrupts("ohci1");
		usb_keyboard();
		if (!strcmp(qt_case->name, "cubieboard"))
			qt_check(qt_interrupts("ohci1") - companion >= 12, "a full-speed keyboard is the companion's");
	}
	if (chipidea()) {	/* one port each: the disk needs the keyboard's */
		qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"keys\"}}");
		qt_check(QT_WAIT(!qt_bound("udi_uhid") && usb_unplugged("keys"), 5000), "the keyboard is unplugged");
	}
	/* The disk visits every controller and ends on the first one. */
	for (i = 1; i <= n; i++) {
		char name[16];
		unsigned long interrupts;

		snprintf(bus, sizeof bus, "usb-bus.%u", i % n);
		snprintf(name, sizeof name, "ehci%u", i % n);
		interrupts = qt_interrupts(name);
		usb_hotplug(bus, ONE_PORT);
		qt_check(qt_interrupts(name) - interrupts >= 10, "%s interrupts", name);
	}

	usb_controller_error("ehci0", operational(0) + USBSTS, HOST_ERROR);
	qt_unbind("udi_ehci");
	expect_stopped();

	/* A bus that reads as all ones. */
	refused(chipidea() ? 0x100 : 0, 0xffffffff, "an absent controller");
	/* The model has no ID register and no USBMODE. With an ID the driver
	 * insists on the mode. */
	if (chipidea()) {
		refused(0, 0xe4a1fa05, "a ChipIdea core that does not become a host");
		refused(0, 0x00000001, "one with an unknown ID");
		refused(0x108, 0x20006, "a ChipIdea core with the other register layout");
		real_chipidea();
	}
	qt_inject("ehci0", 0, 0, 0, 0);

	qt_rescan();
	qt_check(usb_disk_ready() && usb_disk_works(), "the controller works after it is bound again");
	usb_unbind_reading("udi_ehci", 200, ohcis());
	expect_stopped();
	qt_run(10000);
}

/* A disk and a keyboard behind a hub, which is a full-speed one in QEMU. The
 * EHCI gives its port away, and takes the next high-speed device itself. */
static void companion(void)
{
	unsigned long interrupts;
	unsigned inputs;

	if (!all_bound())
		return;
	usb_disk("ohci0");
	interrupts = qt_interrupts("ohci0");
	usb_keyboard();
	qt_check(qt_interrupts("ohci0") - interrupts >= 12, "the keyboard interrupts the companion");
	inputs = qt_bound("udi_uhid");
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"hub\"}}");
	qt_check(QT_WAIT(usb_unit() < 0 && !qt_bound("umass") && qt_bound("udi_uhid") == inputs - 1 &&
			 usb_unplugged("hub"), 5000),
		 "the hub is unplugged");
	interrupts = qt_interrupts("ehci0");
	usb_plug("usb-bus.0", ONE_PORT);
	qt_check(qt_interrupts("ehci0") - interrupts >= 10, "the EHCI has the disk");
	usb_unbind_reading("udi_ehci", 200, ohcis());
	expect_stopped();
	qt_check(qt_bound("udi_ohci") == ohcis(), "the companions stay");
	qt_run(10000);
}

/* The first node of each driver has fewer registers than one port needs. */
static void small(void)
{
	qt_check(qt_bound("udi_ehci") == ehcis() - 1 && qt_bound("udi_ohci") == (ohcis() ? ohcis() - 1 : 0) &&
		 qt_bound("udi_usbd") == qt_bound("udi_ehci") + qt_bound("udi_ohci"),
		 "a controller with too few registers is refused, the others are bound");
}
EHCI(small_ehci, 0, "allwinner,sun4i-a10-ehci", 0x01c14000, 0x50, 39);
OHCI(small_ohci, 0, "generic-ohci", 0x01c14400, 0x54, 64);
EHCI(small_chipidea, 0, "fsl,imx25-usb", 0x53ff4000, 0x1a8, 37);

#define ARGS(...)	.args = QT_LIST(USB_DRIVE, ##__VA_ARGS__)
#define CASE(name_, board_, run_, args_, ...) { .name = name_, .board = &board_, .run = run_, \
	.prepare = usb_prepare, args_, .devices = QT_DEVICES(__VA_ARGS__) }
#define EHCI_CASE(name, board, keyboard, ...) \
	CASE(name, board, ehci, ARGS("-device", USB_STICK "usb-bus.0", "-device", keyboard), __VA_ARGS__)
#define COMPANION(name, board, ...) CASE(name "-companion", board, companion, \
	ARGS("-device", "usb-hub,id=hub,bus=usb-bus.0,port=" HUB, \
	     "-device", USB_STICK "usb-bus.0,port=" HUB ".1", \
	     "-device", "usb-kbd,bus=usb-bus.0,port=" HUB ".2"), __VA_ARGS__)
const struct qt_case qt_cases[] = {
	EHCI_CASE("orangepi-pc", orangepi_pc, "usb-kbd,bus=usb-bus.3", &h3_ehci0, &h3_ehci1, &h3_ehci2, &h3_ehci3),
	EHCI_CASE("cubieboard", cubieboard, "usb-kbd,bus=usb-bus.1,usb_version=1", &a10_ehci0, &a10_ehci1,
		  &a10_ohci0, &a10_ohci1),
	EHCI_CASE("smdkc210", smdkc210, "usb-kbd,bus=usb-bus.0", &exynos_ehci),
	CASE("npcm750-evb", npcm750_evb, ehci, ARGS("-device", USB_STICK "usb-bus.0,port=1"), &npcm_ehci, &npcm_ohci),
	/* The board has a USB keyboard and a USB mouse. */
	CASE("sam460ex", sam460ex, ehci, ARGS("-device", USB_STICK "usb-bus.0"), &ppc460_ehci, &ppc460_ohci),
	EHCI_CASE("sabrelite", sabrelite, "usb-kbd,id=keys,bus=usb-bus.3", &imx6_usb0, &imx6_usb1, &imx6_usb2,
		  &imx6_usb3, &imx6_phy0, &imx6_phy1),
	EHCI_CASE("mcimx6ul-evk", mcimx6ul_evk, "usb-kbd,id=keys,bus=usb-bus.1", &ul_usb0, &ul_usb1, &ul_phy0,
		  &ul_phy1),
	EHCI_CASE("mcimx7d-sabre", mcimx7d_sabre, "usb-kbd,id=keys,bus=usb-bus.2", &imx7_usb0, &imx7_usb1, &imx7_usb2),
	EHCI_CASE("imx25-pdk", imx25_pdk, "usb-kbd,id=keys,bus=usb-bus.1", &imx25_usb0, &imx25_usb1),
	EHCI_CASE("xilinx-zynq-a9", zynq, "usb-kbd,id=keys,bus=usb-bus.1", &zynq_usb0, &zynq_usb1),
#define HUB "1"
	COMPANION("cubieboard", cubieboard, &a10_ehci0, &a10_ehci1, &a10_ohci0, &a10_ohci1),
	COMPANION("npcm750-evb", npcm750_evb, &npcm_ehci, &npcm_ohci),
#undef HUB
#define HUB "3"
	COMPANION("sam460ex", sam460ex, &ppc460_ehci, &ppc460_ohci),
	{ .name = "cubieboard-small", .board = &cubieboard, .run = small, .devices = QT_DEVICES(&small_ehci, &a10_ehci1,
		&small_ohci, &a10_ohci1) },
	{ .name = "imx25-pdk-small", .board = &imx25_pdk, .run = small, .devices = QT_DEVICES(&small_chipidea,
		&imx25_usb1) },
	{0}
};
