/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_smc91x against QEMU's smc91c111 on the seven Arm boards that have one.
 * The test is at the other end of the wire. */
#include <udi.h>
#include "smc91x_hw.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "phy.h"

/* ---- the boards ----------------------------------------------------------- */

/* The driver may use 16-bit accesses only: not every board can do others. */
#define SMC(n, base_, ...)								\
	static const struct qt_device n = {						\
		.name = "ethernet", .compatible = { "smsc,lan91c111" },		\
		.regs = { { .base = base_, .size = 16, .widths = 2 } },		\
		.irqs = { QT_LINE(0) }, .attrs = { __VA_ARGS__ },			\
	}

SMC(versatile_smc, 0x10010000, QT_U32("plat_reg_io_width", 2));
SMC(integrator_smc, 0xc8000000);
SMC(mainstone_smc, 0x10000300);
SMC(realview_smc, 0x4e000000);
SMC(verdex_smc, 0x04000300);

/* The interrupt is that of the controller itself. There is no DMA, so
 * the boards need no RAM. */
#define BOARD(n, target, machine_, device)						\
	static const struct qt_board n = {						\
		.name = machine_, .qemu = target, .machine = machine_,			\
		.args = QT_LIST("-audio", "none"),					\
		.intercept = { .path = "/machine/unattached/device[" #device "]", .output = "sysbus-irq" }, \
	}

BOARD(versatilepb, "arm", "versatilepb", 8);
BOARD(versatileab, "arm", "versatileab", 8);
BOARD(integratorcp, "arm", "integratorcp", 14);
BOARD(integratorcp64, "aarch64", "integratorcp", 14);
BOARD(mainstone, "arm", "mainstone", 20);
BOARD(realview_eb, "arm", "realview-eb", 23);
BOARD(realview_eb_mpcore, "arm", "realview-eb-mpcore", 24);
BOARD(verdex, "arm", "verdex", 18);

/* ---- the checks ------------------------------------------------------------- */

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
/* The model stores a frame below 64 bytes as one of 64, and has no address
 * filter. */
#define QUIRKS	(NIC_PADS_TO_64 | NIC_NO_FILTER)

static uint64_t base;

/* The driver selects a bank before each use, so the test may change it. */
static unsigned reg(unsigned r)
{
	qt_write(base + R_BANK, 2, QT_LITTLE, r >> 4);
	return (unsigned)qt_read(base + REG_OFFSET(r), 2, QT_LITTLE);
}

static void set_reg(unsigned r, unsigned value)
{
	qt_write(base + R_BANK, 2, QT_LITTLE, r >> 4);
	qt_write(base + REG_OFFSET(r), 2, QT_LITTLE, value);
}

static bool begin(const uint8_t *address)
{
	base = qt_case->devices[0]->regs[0].base;
	return qt_check(qt_bound("udi_smc91x") == 1, "the driver is bound") && nic_ready(address);
}

static bool is_on(void)
{
	return reg(R_RCR) == (RCR_RXEN | RCR_STRIP_CRC) && reg(R_TCR) == TCR_TXENA && reg(R_CTR) == CTR_DEFAULT;
}

/* One frame each way. */
static bool passes(unsigned number)
{
	nic_send("wire", mac, 700, number);
	return nic_in(mac, 700, number, QUIRKS) && nic_out("wire", mac, 700, number + 1);
}

/* Without interrupts everything after this would only take very long. */
static bool traffic(void)
{
	unsigned long interrupts = qt_interrupts("ethernet");

	nic_exchange("wire", mac, QUIRKS);
	interrupts = qt_interrupts("ethernet") - interrupts;
	return qt_check(interrupts > 400, "%lu interrupts", interrupts);
}

static void leave(void)
{
	nic_unbind("udi_smc91x", "wire", mac);
	qt_check(!reg(R_RCR) && !reg(R_TCR) && !(reg(R_INT) >> 8), "receiver, transmitter and interrupts are off");
	qt_check(!(reg(REG(0, 8)) >> 8), "no packet is left in the chip");
}

/* 1518 bytes with a VLAN tag are the most. Longer ones must not reach the
 * client. The model takes up to 2042 and drops others by itself. */
static void lengths(void)
{
	static const unsigned sizes[] = { 1519, 1520, 1999, 2000, 2041, 2042, 2043, 9000 };
	static uint8_t f[9000];
	uint8_t got[2048];
	unsigned i, good = 0;

	for (i = 1515; i <= 1518; i++) {
		nic_frame(f, mac, nic_peer, i, i);
		qt_send_frame("wire", f, i);
		good += nic_take(got, sizeof got, 100) == (int)i && !memcmp(f, got, i);
	}
	qt_check(good == 4, "1515 to 1518 bytes received");
	for (i = good = 0; i < sizeof sizes / sizeof *sizes; i++) {
		nic_frame(f, mac, nic_peer, sizes[i], i);
		qt_send_frame("wire", f, qt_fault("legal-length") ? 1518 : sizes[i]);
		nic_send("wire", mac, 100 + i, 300 + i);
		good += nic_in(mac, 100 + i, 300 + i, QUIRKS);
	}
	qt_check(good == i && !nic_take(got, sizeof got, 20), "%u longer frames dropped, each next one received", good);
}

/* A start writes CTR. A different value that does no harm shows whether that
 * happened. */
#define OTHER_CTR	0x1200
static bool started_again(unsigned ms)
{
	return QT_WAIT(reg(R_CTR) == CTR_DEFAULT && reg(R_TCR) & TCR_TXENA, ms) &&
	       QT_WAIT(mk_nic_link(0) == 1, 1000);
}

/* The chip reports errors of sending in the packet's status, which the driver
 * reads last. The transmitter stops then, and the driver must enable it. */
static void sending_errors(void)
{
	udi_nic_info_cb_t before, after;
	static const unsigned status[] = { 0x0010, 0x0200, 0x0400 };	/* 16 collisions, a late one, no carrier */
	unsigned i;

	qt_nic_info(0, &before, false);
	for (i = 0; i < 3; i++) {
		set_reg(R_TCR, TCR_TXENA | 0x80);	/* what the driver does not set */
		qt_inject("ethernet", 0, REG_OFFSET(R_DATA), qt_fault("legal-status") ? TS_TX_SUC : status[i], 1);
		qt_check(nic_out("wire", mac, 200, 400 + i) && QT_WAIT(!qt_injections_left(), 10) &&
			 QT_WAIT(reg(R_TCR) == TCR_TXENA, 10), "the transmitter goes on after status %04x", status[i]);
	}
	qt_check(passes(410), "frames pass");
	qt_check(QT_WAIT(qt_nic_info(0, &after, false) == UDI_OK && after.tx_packets == before.tx_packets + 1, 10) &&
		 after.tx_errors == before.tx_errors + 3, "one frame and 3 errors counted");
}

/* The same value is read for the status and the length. */
static void rubbish(void)
{
	static const unsigned words[] = { 0, 2, 4, 6, 18, 0x05f8, 0x07fe, 0x0800, RS_BADCRC | 206, RS_ALGNERR | 206,
					  RS_TOOSHORT | 206, 0xffff };
	udi_nic_info_cb_t before, after;
	uint8_t f[2048];
	unsigned i, good = 0;

	qt_nic_info(0, &before, false);
	for (i = 0; i < sizeof words / sizeof *words; i++) {
		qt_inject("ethernet", 0, REG_OFFSET(R_DATA), words[i], 2);
		nic_send("wire", mac, 200, 420 + i);
		good += !nic_take(f, sizeof f, 20) && !qt_injections_left();
		nic_send("wire", mac, 200, 440 + i);
		good += nic_in(mac, 200, 440 + i, QUIRKS);
	}
	qt_check(good == 2 * i, "%u of %u frames with a bad status or length dropped, each next one received", good / 2, i);
	qt_inject("ethernet", 0, REG_OFFSET(R_INT), INT_RX_OVRN << 8 | INT_RX_OVRN, 1);
	nic_send("wire", mac, 200, 460);
	qt_check(nic_in(mac, 200, 460, QUIRKS) && !qt_injections_left(), "an overrun does not disturb the next frame");
	qt_check(qt_nic_info(0, &after, false) == UDI_OK && after.rx_errors == before.rx_errors + i &&
		 after.rx_packets == before.rx_packets + i + 1 && after.rx_overrun == before.rx_overrun + 1,
		 "%u errors, %u frames and an overrun counted", i, i + 1);
	/* As if the interrupt were that of another device on the line. */
	qt_inject("ethernet", 0, REG_OFFSET(R_INT), INT_RCV, 1);
	nic_send("wire", mac, 200, 461);
	qt_check(nic_in(mac, 200, 461, QUIRKS) && qt_unclaimed() == 1, "an interrupt that is switched off is not claimed");
}

static void resets(void)
{
	uint8_t f[NIC_MAX];

	/* 50 reads of the busy bit, then the driver gives up. */
	set_reg(R_CTR, OTHER_CTR);
	qt_inject("ethernet", 0, REG_OFFSET(R_MMUCR), MMU_BUSY, 50);
	nic_send("wire", mac, 100, 470);
	qt_check(started_again(1000) && !qt_injections_left(), "started again when the MMU stays busy");
	nic_take(f, sizeof f, 20);		/* it has arrived already */
	qt_check(passes(471), "frames pass");

	/* That start fails, too: 21 times 50 reads. The tick tries again. */
	set_reg(R_CTR, OTHER_CTR);
	qt_inject("ethernet", 0, REG_OFFSET(R_MMUCR), MMU_BUSY, 1200);
	nic_send("wire", mac, 100, 474);
	qt_check(QT_WAIT(!qt_injections_left(), 5000) && started_again(2000), "and again when a start fails");
	nic_take(f, sizeof f, 20);
	qt_check(passes(475), "frames pass");

	/* Something switches the transmitter off behind the driver's back. */
	set_reg(R_CTR, OTHER_CTR);
	set_reg(R_TCR, 0);
	nic_frame(f, nic_peer, mac, 100, 480);
	qt_check(!mk_nic_tx(0, f, 100) && started_again(5000), "started again when nothing was sent");
	qt_check(passes(481), "frames pass");
}

/* The number of packets that the chip's memory holds, of four. */
static unsigned used(void)
{
	return reg(REG(0, 8)) >> 8;
}

/* Frames that nobody takes, first in the client and then in the chip. */
static void fill(unsigned number)
{
	unsigned i;

	for (i = 0; i < (qt_fault("few-frames") ? 5 : 30); i++) {
		nic_send("wire", mac, 300, number + i);
		qt_run(200);
	}
	qt_check(used() == 4, "received frames fill the chip");
}

/* Sending must go on nevertheless. */
static void memory(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, good = 0;

	fill(500);
	for (i = 0; i < 4; i++)
		good += nic_out("wire", mac, 1000, 540 + i);
	qt_check(good == 4, "%u of 4 frames are sent all the same", good);
	while (nic_take(got, sizeof got, 20))
		;
	qt_check(QT_WAIT(!used(), 100) && passes(550), "the chip is empty again and frames pass");

	/* One frame has been sent, but nobody has told the driver. The next
	 * one has to wait for its memory, and an interrupt tells when it is free. */
	fill(560);
	qt_hold_interrupts(true);
	for (i = 0; i < 2; i++) {
		nic_frame(f, nic_peer, mac, 1000, 610 + i);
		qt_check(!mk_nic_tx(0, f, 1000), "a frame to send");
		qt_run(200);
	}
	qt_check(used() == 4, "the chip is still full");
	qt_check(!(reg(R_INT) & INT_ALLOC) && reg(R_INT) >> 8 & INT_ALLOC, "a frame waits for memory");
	qt_hold_interrupts(false);
	for (i = good = 0; i < 2; i++) {
		nic_frame(f, nic_peer, mac, 1000, 610 + i);
		good += qt_receive_frame("wire", got, sizeof got, 100) == 1000 && !memcmp(f, got, 1000);
	}
	qt_check(good == 2, "and is sent when there is some");
	while (nic_take(got, sizeof got, 20))
		;
	qt_check(QT_WAIT(!used(), 100) && passes(620), "the chip is empty again and frames pass");
}

/* The model's link is always up. */
static void link(void)
{
	uint8_t f[NIC_MAX], got[2048];

	qt_inject("ethernet", 0, REG_OFFSET(R_EPHSR), 0, 1000);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the link goes down");
	nic_frame(f, nic_peer, mac, 200, 700);
	qt_check(!mk_nic_tx(0, f, 200) && !qt_receive_frame("wire", got, sizeof got, 1000), "a frame waits");
	qt_inject("ethernet", 0, REG_OFFSET(R_EPHSR), 0, 0);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "and up");
	qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 200 && !memcmp(f, got, 200), "it is sent now");
	qt_check(passes(710), "frames pass");
}

/* The link goes down while a frame waits for memory. The interrupt that tells
 * of memory stays asserted until the frame is written, which has to wait for
 * the link, so the driver must switch it off. */
static void link_and_memory(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned long n;
	unsigned i;

	fill(900);
	qt_hold_interrupts(true);
	for (i = 0; i < 2; i++) {
		nic_frame(f, nic_peer, mac, 1000, 940 + i);
		qt_check(!mk_nic_tx(0, f, 1000), "a frame to send");
		qt_run(200);
	}
	qt_check(!(reg(R_INT) & INT_ALLOC) && reg(R_INT) >> 8 & INT_ALLOC, "a frame waits for memory");
	qt_inject("ethernet", 0, REG_OFFSET(R_EPHSR), 0, 1000);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 1000), "the link goes down");
	n = qt_interrupts("ethernet");
	qt_hold_interrupts(false);
	qt_run(20000);
	n = qt_interrupts("ethernet") - n;
	qt_check(n && n < 10 && reg(R_INT) & INT_ALLOC, "there is memory now, %lu interrupts", n);
	nic_frame(f, nic_peer, mac, 1000, 940);
	qt_check(qt_receive_frame("wire", got, sizeof got, 100) == 1000 && !memcmp(f, got, 1000) &&
		 !qt_receive_frame("wire", got, sizeof got, 1000), "only the first frame has been sent");
	qt_inject("ethernet", 0, REG_OFFSET(R_EPHSR), 0, 0);
	nic_frame(f, nic_peer, mac, 1000, 941);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000) && qt_receive_frame("wire", got, sizeof got, 1000) == 1000 &&
		 !memcmp(f, got, 1000), "the second is sent when the link is up");
	while (nic_take(got, sizeof got, 20))
		;
	qt_check(QT_WAIT(!used(), 100) && passes(950), "the chip is empty again and frames pass");
}

static bool command(unsigned what)
{
	bool done = qt_nic_ctrl(0, what, NULL, 0, 0) == UDI_OK;

	qt_run(100);
	return done;
}

/* The model has the filter bits, but neither a filter nor a multicast table. */
static void control(void)
{
	static uint8_t groups[12] = { 1, 0, 0x5e, 0, 0, 1, 1, 0, 0x5e, 0, 0, 0xfb };
	const unsigned on = RCR_RXEN | RCR_STRIP_CRC;
	uint8_t got[6] = { 0 }, f[NIC_MAX];
	udi_nic_info_cb_t info;

	qt_check(command(UDI_NIC_PROMISC_ON) && reg(R_RCR) == (on | RCR_PRMS), "promiscuous");
	qt_check(command(UDI_NIC_ALLMULTI_ON) && reg(R_RCR) == (on | RCR_PRMS | RCR_ALMUL), "and all multicast");
	set_reg(R_CTR, OTHER_CTR);
	qt_check(command(UDI_NIC_HW_RESET) && started_again(1000) && reg(R_RCR) == (on | RCR_PRMS | RCR_ALMUL),
		 "a reset keeps that");
	qt_check(command(UDI_NIC_PROMISC_OFF) && command(UDI_NIC_ALLMULTI_OFF) && reg(R_RCR) == on, "off again");
	qt_check(qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, groups, 12, 1) == UDI_OK &&
		 qt_nic_ctrl(0, UDI_NIC_DEL_MULTI, groups, 6, 1) == UDI_OK &&
		 qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, groups, 12, 3) == UDI_STAT_NOT_UNDERSTOOD,
		 "multicast lists accepted, one of a wrong size refused");
	qt_check(qt_nic_ctrl(0, UDI_NIC_GET_CURR_MAC, got, 6, 0) == UDI_OK && !memcmp(got, mac, 6) &&
		 qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, got, 6, 6) == UDI_STAT_NOT_SUPPORTED,
		 "the address can be read and not changed");
	qt_check(passes(640), "frames pass");

	qt_check(qt_nic_info(0, &info, true) == UDI_OK && info.interface_is_active && info.link_is_active &&
		 qt_nic_info(0, &info, false) == UDI_OK && !info.rx_packets && !info.rx_errors, "counters reset");

	nic_frame(f, nic_peer, mac, 1000, 650);
	mk_nic_tx(0, f, 1000);
	mk_nic_tx(0, f, 1000);
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(!reg(R_RCR) && !reg(R_TCR) && !(reg(R_INT) >> 8), 100),
		 "disabled while sending, and all is off");
	qt_run(3000000);
	qt_check(!reg(R_RCR), "and stays off");
	while (qt_receive_frame("wire", f, sizeof f, 10))
		;
	qt_inject("ethernet", 0, REG_OFFSET(R_MMUCR), MMU_BUSY, 100000);
	qt_check(qt_nic_enable(0) == UDI_STAT_TIMEOUT && QT_WAIT(!reg(R_RCR) && !reg(R_TCR), 100),
		 "a chip that does not start cannot be enabled");
	qt_inject("ethernet", 0, REG_OFFSET(R_MMUCR), 0, 0);
	qt_run(1000000);
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 1000) && is_on(), "enabled again");
	qt_check(passes(660), "frames pass");
}

/* First something else is at the address, then the chip again. */
static void bind_again(void)
{
	uint8_t f[2048];

	while (qt_receive_frame("wire", f, sizeof f, 10))
		;			/* sent before the unbind */
	qt_inject("ethernet", 0, REG_OFFSET(R_REV), 0x3371, 1);
	qt_rescan();
	qt_run(10000);
	qt_check(qt_bound("udi_smc91x") == 0 && !qt_injections_left(), "no bind to another chip");
	qt_inject("ethernet", 0, R_BANK, 0xffff, 1);
	qt_rescan();
	qt_run(10000);
	qt_check(qt_bound("udi_smc91x") == 0 && !qt_injections_left(), "no bind to nothing");
	qt_rescan();
	if (qt_check(qt_bound("udi_smc91x") == 1, "bound again") && nic_ready(mac))
		qt_check(passes(800), "frames pass");
	qt_unbind("udi_smc91x");
}

static void run_board(void)
{
	if (!begin(mac) || !traffic())
		return;
	nic_flood("wire", mac, QUIRKS);
	leave();
}

static void run_versatilepb(void)
{
	if (!begin(mac))
		return;
	qt_check(is_on(), "receiver and transmitter are on");
	if (!traffic())
		return;
	lengths();
	sending_errors();
	rubbish();
	resets();
	memory();
	link();
	link_and_memory();
	control();
	nic_flood("wire", mac, QUIRKS);
	leave();
	bind_again();
}

/* Firmware has left the receiver and all interrupts on. One is there already. */
static void after_firmware(void)
{
	base = versatile_smc.regs[0].base;
	set_reg(R_RCR, RCR_RXEN);
	set_reg(R_INT, 0xff00);
}
static const struct qt_board versatileab_used = {
	.name = "versatileab", .qemu = "arm", .machine = "versatileab", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[8]", .output = "sysbus-irq" }, .setup = after_firmware,
};

static void run_firmware(void)
{
	static uint8_t own[6] = { 0x02, 0x91, 0x10, 0x01, 0x00, 0x00 };

	if (!begin(mac))
		return;
	qt_check(is_on() && passes(1), "frames pass");
	qt_unbind("udi_smc91x");
	/* Without an EEPROM there is no address in the chip. */
	if (qt_fault("other-address"))
		own[5] ^= 1;
	after_firmware();
	qt_inject("ethernet", 0, REG_OFFSET(R_IA(0)), 0xffff, 1);
	qt_rescan();
	if (!begin(own))
		return;
	nic_send("wire", own, 300, 1);
	qt_check(nic_in(own, 300, 1, QUIRKS) && nic_out("wire", own, 300, 2), "frames pass");
	nic_unbind("udi_smc91x", "wire", own);
}

/* The same chip with the PHY of phy.h. */
static const struct qt_device smc_with_phy = {
	.name = "ethernet", .compatible = { "smsc,lan91c111" },
	.regs = { { .base = 0x10010000, .size = 16, .widths = 2, .extra = phy_extra } },
	.irqs = { QT_LINE(0) },
};

static void internal_phy(void)
{
	phy_reset();
	phy.address = 0;
	phy.partner = 0x41e1;			/* everything */
}

/* Firmware or an EEPROM has selected the external one. */
static void external_phy(void)
{
	internal_phy();
	phy.address = 5;
	base = smc_with_phy.regs[0].base;
	set_reg(R_CONFIG, reg(R_CONFIG) | CONFIG_EXT_PHY);
}

static const struct qt_board versatileab_phy = {
	.name = "versatileab", .qemu = "arm", .machine = "versatileab", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[8]", .output = "sysbus-irq" }, .setup = internal_phy,
};
static const struct qt_board versatileab_external_phy = {
	.name = "versatileab", .qemu = "arm", .machine = "versatileab", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[8]", .output = "sysbus-irq" }, .setup = external_phy,
};

/* What the driver has made of the partner's abilities. */
static bool mode_is(unsigned mbps, bool full)
{
	udi_nic_info_cb_t info;

	return QT_WAIT(reg(R_TCR) == (TCR_TXENA | (full ? TCR_SWFDUP : 0)), 100) &&
	       qt_nic_info(0, &info, false) == UDI_OK && info.link_is_active && info.link_mbps == mbps &&
	       !info.is_full_duplex == !full;
}

static bool phy_is_set_up(void)
{
	return phy.advertised == 0x01e1 && phy.control & PHY_NEGOTIATES && !(phy.control & PHY_ISOLATED);
}

static void run_phy(void)
{
	static const struct {
		uint16_t partner;
		unsigned mbps;
		bool full;
	} modes[] = {				/* the best that both have */
		{ 0x0021, 10, false }, { 0x0061, 10, true }, { 0x00e1, 100, false }, { 0x0101, 100, true },
		{ 0x0081, 100, false },
	};
	/* The examples of the data sheet, chapter 8.2. */
	static uint8_t groups[24] = { 0xed, 0, 0, 0, 0, 0, 0x0d, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0x2f, 0, 0, 0, 0, 0 };
	static const uint16_t table[4] = { 0x0001, 0x0001, 0x0080, 0x8000 }, none[4];
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, resets;

	base = smc_with_phy.regs[0].base;
	if (qt_fault("other-partner"))
		phy.partner = 0x00a1;
	if (!qt_check(qt_bound("udi_smc91x") == 1, "the driver is bound") || !nic_ready(mac))
		return;
	qt_check(phy_is_set_up(), "the PHY at address %u offers all modes", phy.address);
	qt_check(mode_is(100, true), "100 Mbit/s, full duplex");
	if (!traffic())
		return;
	for (i = 0; i < sizeof modes / sizeof *modes; i++) {
		phy_cable(0);
		qt_check(QT_WAIT(mk_nic_link(0) == 0, 1000), "the link goes down");
		nic_frame(f, nic_peer, mac, 200, 20 + i);
		qt_check(!mk_nic_tx(0, f, 200) && !qt_receive_frame("wire", got, sizeof got, 1000), "a frame waits");
		phy_cable(modes[i].partner);
		qt_check(QT_WAIT(mk_nic_link(0) == 1, 3000) && mode_is(modes[i].mbps, modes[i].full),
			 "and up with %u Mbit/s, %s duplex", modes[i].mbps, modes[i].full ? "full" : "half");
		qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 200 && !memcmp(f, got, 200) &&
			 passes(30 + 2 * i), "it is sent now, and frames pass");
	}

	qt_check(qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, groups, 24, 0) == UDI_OK &&
		 QT_WAIT(!memcmp(phy.multicast, table, 8), 100), "the multicast table is that of the data sheet");
	phy_cable(0x41e1);
	resets = phy.resets;
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(phy.resets > resets, 100) &&
		 QT_WAIT(mk_nic_link(0) == 0, 1000) && QT_WAIT(mk_nic_link(0) == 1, 5000) && phy_is_set_up() &&
		 mode_is(100, true) && !memcmp(phy.multicast, table, 8), "a reset sets everything up again");
	qt_check(qt_nic_ctrl(0, UDI_NIC_DEL_MULTI, groups, 24, 4) == UDI_OK &&
		 QT_WAIT(!memcmp(phy.multicast, none, 8), 100), "the multicast table is empty again");
	qt_check(passes(50), "frames pass");
	nic_unbind("udi_smc91x", "wire", mac);
	qt_check(phy.frames && !phy.errors, "%u management frames, %u errors in them", phy.frames, phy.errors);
}

/* Registers that this driver cannot reach on such a bus. */
static void run_refused(void)
{
	qt_run(10000);
	qt_check(qt_bound("udi_smc91x") == 0, "the driver does not bind");
}
SMC(bytes_only, 0x10010000, QT_U32("plat_reg_io_width", 1));
SMC(spread_out, 0x10010000, QT_U32("plat_reg_shift", 1));
SMC(big_endian, 0x10010000, QT_BOOL("plat_big_endian", 1));

#define WIRE	.links = { "wire" }, .args = QT_LIST("-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56")

const struct qt_case qt_cases[] = {
	{ .name = "versatilepb", .board = &versatilepb, .devices = QT_DEVICES(&versatile_smc), .run = run_versatilepb, WIRE },
	{ .name = "versatileab", .board = &versatileab, .devices = QT_DEVICES(&versatile_smc), .run = run_board, WIRE },
	{ .name = "integratorcp", .board = &integratorcp, .devices = QT_DEVICES(&integrator_smc), .run = run_board, WIRE },
	{ .name = "integratorcp-aarch64", .board = &integratorcp64, .devices = QT_DEVICES(&integrator_smc),
	  .run = run_board, WIRE },
	{ .name = "mainstone", .board = &mainstone, .devices = QT_DEVICES(&mainstone_smc), .run = run_board, WIRE },
	{ .name = "realview-eb", .board = &realview_eb, .devices = QT_DEVICES(&realview_smc), .run = run_board, WIRE },
	{ .name = "realview-eb-mpcore", .board = &realview_eb_mpcore, .devices = QT_DEVICES(&realview_smc),
	  .run = run_board, WIRE },
	{ .name = "verdex", .board = &verdex, .devices = QT_DEVICES(&verdex_smc), .run = run_board, WIRE },
	{ .name = "firmware", .board = &versatileab_used, .devices = QT_DEVICES(&versatile_smc), .run = run_firmware, WIRE },
	{ .name = "phy", .board = &versatileab_phy, .devices = QT_DEVICES(&smc_with_phy), .run = run_phy, WIRE },
	{ .name = "external-phy", .board = &versatileab_external_phy, .devices = QT_DEVICES(&smc_with_phy),
	  .run = run_phy, WIRE },
	{ .name = "bytes-only", .board = &versatilepb, .devices = QT_DEVICES(&bytes_only), .run = run_refused, WIRE },
	{ .name = "spread-out", .board = &versatilepb, .devices = QT_DEVICES(&spread_out), .run = run_refused, WIRE },
	{ .name = "big-endian", .board = &versatilepb, .devices = QT_DEVICES(&big_endian), .run = run_refused, WIRE },
	{0}
};
