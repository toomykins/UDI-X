/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_etsec against QEMU's eTSEC on the platform bus of the ppce500 machine, a
 * big-endian PowerPC board. The test is at the other end of the wire. */
#include <udi.h>
#include "etsec_hw.h"
#include "checks/nic.h"
#include "qt_nic.h"

/* ---- the board ------------------------------------------------------------ */

/* The machine places each -device eTSEC on its platform bus, in the order of the
 * command line: 4 KiB of registers, and three inputs of the interrupt
 * controller from 5 on for sending, receiving and errors. */
#define NIC1	0xf00000000ull
#define NIC2	0xf00001000ull
#define ETSEC(n, name_, base_, irq, ...)						\
	static const struct qt_device n = {						\
		.name = name_, .compatible = { "fsl,etsec2" },				\
		.regs = { { .base = base_, .size = 0x1000, .widths = 4 } },		\
		.irqs = { QT_LINE(irq), QT_LINE(irq + 1), QT_LINE(irq + 2) },		\
		.attrs = { __VA_ARGS__ },						\
	}
#define MAC1	QT_BYTES("etsec_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x56)
#define MAC2	QT_BYTES("etsec_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x57)

/* QEMU's own device tree gives it a fixed link of 1000 Mbit/s. */
ETSEC(nic1_fixed, "nic1", NIC1, 5, MAC1, QT_U32("etsec_fixed_link_mbps", 1000));
ETSEC(nic2_fixed, "nic2", NIC2, 8, MAC2, QT_U32("etsec_fixed_link_mbps", 100));
ETSEC(nic1_phy, "nic1", NIC1, 5, MAC1, QT_U32("etsec_phy_addr", 0));
ETSEC(nic2_bare, "nic2", NIC2, 8, QT_U32("etsec_fixed_link_mbps", 10));
ETSEC(nic1_no_link, "nic1", NIC1, 5, MAC1);

/* The node promises a third interrupt that the bus cannot attach. */
static const struct qt_device nic1_two_lines = {
	.name = "nic1", .compatible = { "fsl,etsec2" },
	.regs = { { .base = NIC1, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_LINE(5), QT_LINE(6) },
	.attrs = { MAC1, QT_U32("etsec_fixed_link_mbps", 1000), QT_U32("plat_nirq", 3) },
};

/* The model never asserts the third line, as nothing can go wrong in it. Here it
 * is asserted while there is an injected value of IEVENT to be read. */
static bool err_line(void)
{
	return qt_injections_left() != 0;
}
static const struct qt_device nic1_err = {
	.name = "nic1", .compatible = { "fsl,etsec2" },
	.regs = { { .base = NIC1, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_LINE(5), QT_LINE(6), QT_ASSERTED(err_line) },
	.attrs = { MAC1, QT_U32("etsec_fixed_link_mbps", 1000) },
};

#define BOARD(n, qemu_, ...)								\
	static const struct qt_board n = {						\
		.name = "ppce500", .qemu = qemu_, .machine = "ppce500", .args = QT_LIST("-m", "128M"), \
		.ram_base = 0, .ram_size = 128 << 20, .intercept = { .path = "/machine/pic" }, __VA_ARGS__ \
	}
BOARD(ppce500, "ppc");
BOARD(ppce500_64, "ppc64");

/* ---- the checks ------------------------------------------------------------- */

static const uint8_t mac1[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t mac2[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };
/* The model has no address filter. */
#define QUIRKS	NIC_NO_FILTER
#define RING	256		/* receive descriptors of the driver */
#define KEPT	(RING - 64)	/* frames it keeps for a client that takes none */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(NIC1 + offset, 4, QT_BIG);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(NIC1 + offset, 4, QT_BIG, value);
}

static bool begin(unsigned devices)
{
	return qt_check(qt_bound("udi_etsec") == devices, "%u bound", devices) && nic_ready(mac1);
}

/* One frame each way. */
static bool passes(unsigned number)
{
	nic_send("wire", mac1, 700, number);
	return nic_in(mac1, 700, number, QUIRKS) && nic_out("wire", mac1, 700, number + 1);
}

static bool is_off(void)
{
	return !reg(R_MACCFG1) && !reg(R_IMASK) && reg(R_DMACTRL) & DMA_GRS;
}

static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	qt_check(qt_nic_info(0, &i, false) == UDI_OK, "statistics");
	return i;
}

/* Many times more frames than there is room for, while the client takes none. The
 * driver looks after every 50. It drops old ones, so that the ring never
 * halts, and goes on with the others. nic_flood() would not let it look. */
static void crowd(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, k, next = 0, good = 0, taken = 0, lost = info().rx_discards;
	int n;

	for (i = 0; i < 20; i++) {
		for (k = 0; k < 50; k++)
			nic_send("wire", mac1, 1000, 5000 + i * 50 + k);
		qt_run(2000);
	}
	qt_check(!(reg(R_RSTAT) & RSTAT_QHLT0), "the ring has not halted");
	while ((n = nic_take(got, sizeof got, 50)) > 0) {
		taken++;
		while (next < 1000) {
			nic_frame(f, mac1, nic_peer, 1000, 5000 + next++);
			if (n == 1000 && !memcmp(f, got, 1000)) {
				good++;
				break;
			}
		}
	}
	lost = info().rx_discards - lost;
	qt_check(good >= KEPT && good == taken && next == 1000, "%u of 1000 frames, whole and in order, with the last",
		 good);
	qt_check(good + lost == 1000, "the other %u are counted", lost);
	qt_check(passes(6000), "the next frames pass");
}

/* The registers are not reached, or do not do what they should. Then a new attempt
 * finds everything in order. */
static void bind_again(void)
{
	static const struct { unsigned offset; uint32_t value; const char *what; } faults[] = {
		{ R_TSEC_ID, 0xffffffff, "without registers" }, { R_TSEC_ID, 0x00820000, "to another controller" },
		{ R_MACCFG1, MAC1_RESET, "without an answer to the reset" },
	};
	unsigned i;

	for (i = 0; i < sizeof faults / sizeof *faults; i++) {
		qt_inject("nic1", 0, faults[i].offset, faults[i].value, 100000);
		qt_rescan();
		qt_run(200000);
		qt_check(qt_bound("udi_etsec") == 0, "no bind %s", faults[i].what);
	}
	qt_inject("nic1", 0, R_TSEC_ID, 0, 0);
	qt_rescan();
	if (begin(1))
		qt_check(passes(600), "frames pass");
	qt_unbind("udi_etsec");
}

static void run_fixed(void)
{
	unsigned long interrupts;
	uint8_t f[2048];

	if (!begin(1))
		return;
	qt_check((reg(R_MACCFG2) & 0x307) == (MAC2_GMII | MAC2_PADCRC | MAC2_FULL) && !(reg(R_ECNTRL) & ECNTRL_R100),
		 "1000 Mbit/s, full duplex");
	qt_check(reg(R_MACSTNADDR1) == 0x56341200 && reg(R_MACSTNADDR2) == 0x54520000, "the station address");
	qt_check(info().link_mbps == 1000 && info().is_full_duplex, "the client is told");

	interrupts = qt_interrupts("nic1");
	nic_exchange("wire", mac1, QUIRKS);
	interrupts = qt_interrupts("nic1") - interrupts;
	/* without them everything after this would only take very long */
	if (!qt_check(interrupts > 400, "%lu interrupts", interrupts))
		return;
	crowd();
	nic_unbind("udi_etsec", "wire", mac1);
	qt_check(is_off(), "the controller is off");
	while (qt_receive_frame("wire", f, sizeof f, 10))
		;			/* sent before the unbind */
	bind_again();
}

static void run_ppc64(void)
{
	if (!begin(1))
		return;
	nic_exchange("wire", mac1, QUIRKS);
	crowd();
	nic_unbind("udi_etsec", "wire", mac1);
	qt_check(is_off(), "the controller is off");
}

/* A burst that nearly fills the receive ring before the driver looks: all of it
 * arrives. Then one that does not fit. The ring halts, and the driver must
 * lift that once. In QEMU nothing is received from then on, and lifting it
 * twice would be the end of QEMU. A reset of the machine empties the model and
 * "cont" the queue in front of it. */
static void run_halt(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, good = 0, next = 0, taken = 0;
	int n;

	if (!begin(1))
		return;
	qt_hold_interrupts(true);
	for (i = 0; i < KEPT; i++)
		nic_send("wire", mac1, 300 + i, 100 + i);
	qt_run(3000);
	qt_check(!(reg(R_RSTAT) & RSTAT_QHLT0), "%u frames fit", KEPT);
	qt_hold_interrupts(false);
	for (i = 0; i < KEPT; i++)
		good += nic_in(mac1, 300 + i, 100 + i, QUIRKS);
	qt_check(good == KEPT && !nic_take(got, sizeof got, 20), "%u arrive whole and in order", good);

	qt_hold_interrupts(true);
	for (i = 0; i < (qt_fault("short-burst") ? RING : RING + 6); i++)
		nic_send("wire", mac1, 300 + i, 1000 + i);
	qt_run(3000);
	qt_check(reg(R_RSTAT) & RSTAT_QHLT0, "the ring has halted");
	qt_hold_interrupts(false);
	for (good = 0; (n = nic_take(got, sizeof got, 50)) > 0; taken++) {
		while (next < RING) {
			nic_frame(f, mac1, nic_peer, 300 + next, 1000 + next);
			next++;
			if (n == (int)(299 + next) && !memcmp(f, got, 299 + next)) {
				good++;
				break;
			}
		}
	}
	qt_check(taken >= KEPT && good == taken, "%u of the first %u arrive whole and in order", good, RING);
	qt_check(next == RING, "the newest is among them");
	qt_check(!(reg(R_RSTAT) & RSTAT_QHLT0), "the halt is lifted");
	qt_run(3000000);
	qt_check(nic_out("wire", mac1, 700, 1), "frames are still sent after 3 seconds");
	nic_unbind("udi_etsec", "wire", mac1);
	qt_check(is_off(), "the controller is off");

	qt_qmp("{\"execute\": \"system_reset\"}");
	qt_qmp("{\"execute\": \"stop\"}");
	qt_qmp("{\"execute\": \"cont\"}");
	while (qt_receive_frame("wire", got, sizeof got, 10))
		;
	qt_rescan();
	if (begin(1))
		qt_check(passes(4000), "frames pass both ways after a reset of the machine");
}

/* A frame may have 1518 bytes with a VLAN tag. Longer ones must not reach the
 * client, nor disturb the next. From 1532 on they fill more than one descriptor. */
static void run_long(void)
{
	static const unsigned sizes[] = { 1519, 1531, 1532, 1533, 1534, 1535, 1536, 1537, 2000, 3000, 3068, 3071, 9000 };
	static uint8_t f[9000];
	uint8_t got[2048];
	unsigned i, k, good = 0;
	const unsigned n = sizeof sizes / sizeof *sizes;

	if (!begin(1))
		return;
	nic_frame(f, mac1, nic_peer, 1518, 1);
	qt_send_frame("wire", f, 1518);
	qt_check(nic_take(got, sizeof got, 100) == 1518 && !memcmp(f, got, 1518), "1518 bytes received");
	for (k = 0; k < 10; k++)
		for (i = 0; i < n; i++) {
			nic_frame(f, mac1, nic_peer, sizes[i], i);
			qt_send_frame("wire", f, qt_fault("legal-length") ? 1518 : sizes[i]);
			nic_send("wire", mac1, 100 + i, 300 + i);
			good += nic_in(mac1, 100 + i, 300 + i, QUIRKS);
		}
	qt_check(good == 10 * n && !nic_take(got, sizeof got, 20), "%u longer frames dropped, each next one received",
		 good);
	qt_check(info().rx_errors == 10 * n, "%u counted as errors", (unsigned)info().rx_errors);
	qt_check(passes(400), "frames pass");
}

/* A start writes MAXFRM. */
static bool started_again(unsigned ms)
{
	return QT_WAIT(reg(R_MAXFRM) == 1536 && reg(R_MACCFG1) == (MAC1_RX_EN | MAC1_TX_EN) && reg(R_IMASK), ms);
}

static void run_errors(void)
{
	static const struct { uint32_t event; bool restart; const char *name; } errors[] = {
		{ (uint32_t)EV_EBERR, true, "a bus error" }, { (uint32_t)(EV_TXE | EV_XFUN), true, "an underrun" },
		{ (uint32_t)(EV_TXE | EV_LC), false, "a late collision" },
		{ (uint32_t)(EV_TXE | EV_CRL), false, "too many collisions" },
		{ (uint32_t)EV_BSY, false, "a frame without a descriptor" },
	};
	uint8_t f[NIC_MAX];
	unsigned i;

	if (!begin(1))
		return;
	qt_check(passes(1), "frames pass");
	for (i = 0; i < sizeof errors / sizeof *errors; i++) {
		qt_run(1000);
		set_reg(R_MAXFRM, 1600);
		qt_inject("nic1", 0, R_IEVENT, qt_fault("no-error") ? 0 : errors[i].event, 1);
		qt_check(QT_WAIT(!qt_injections_left(), 1), "%s", errors[i].name);
		if (errors[i].restart)
			qt_check(started_again(100), "started again");
		else
			qt_check(!started_again(50), "not started again");
		qt_check(passes(10 + 2 * i), "frames pass");
	}
	qt_check(info().tx_underrun == 1 && info().rx_discards == 1, "underrun and lost frame counted");

	/* Something switches the controller off behind the driver's back. */
	set_reg(R_MAXFRM, 1600);
	set_reg(R_MACCFG1, 0);
	nic_frame(f, nic_peer, mac1, 100, 30);
	qt_check(!mk_nic_tx(0, f, 100) && started_again(5000), "started again when nothing was sent");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000) && passes(40), "frames pass");
}

static void phy_write(unsigned r, unsigned value)
{
	set_reg(R_MIIMADD, r);
	set_reg(R_MIIMCON, value);
}

static bool speed_is(uint32_t maccfg2, uint32_t ecntrl)
{
	return QT_WAIT((reg(R_MACCFG2) & 0x301) == maccfg2 && (reg(R_ECNTRL) & ECNTRL_R100) == ecntrl &&
		       reg(R_MACCFG1) == (MAC1_RX_EN | MAC1_TX_EN), 2000);
}

/* What the last user of the PHY can leave. */
static void phy_off(void)
{
	phy_write(MII_BMCR, BMCR_PDOWN);
}

static void run_phy(void)
{
	static const char set_link[] = "{\"execute\": \"set_link\", \"arguments\": {\"name\": \"nic1\", \"up\": %s}}";
	uint8_t f[NIC_MAX], got[2048];

	if (!begin(1))
		return;
	qt_check(reg(R_TBIPA) == 31, "the TBI makes way for the PHY at address 0");
	set_reg(R_MIIMADD, MII_BMCR);
	set_reg(R_MIIMCOM, 0);
	set_reg(R_MIIMCOM, MIIMCOM_READ);
	qt_check((reg(R_MIIMSTAT) & (BMCR_PDOWN | BMCR_ANEN)) == BMCR_ANEN, "the PHY is switched on");
	nic_exchange("wire", mac1, QUIRKS);

	if (!qt_fault("link-stays"))
		qt_qmp(set_link, "false");
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the link goes down");
	nic_frame(f, nic_peer, mac1, 200, 500);
	qt_check(!mk_nic_tx(0, f, 200) && !qt_receive_frame("wire", got, sizeof got, 1000), "a frame waits");
	qt_qmp(set_link, "true");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "and up");
	qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 200 && !memcmp(f, got, 200), "it is sent now");
	qt_check(passes(510), "frames pass");

	/* The model has no partner to negotiate with, so the PHY is told the mode. */
	phy_write(MII_BMCR, BMCR_1000);
	qt_check(speed_is(MAC2_GMII | MAC2_FULL, 0) && passes(520), "1000 Mbit/s");
	phy_write(MII_BMCR, BMCR_100);
	qt_check(speed_is(MAC2_MII, ECNTRL_R100) && passes(530), "100 Mbit/s half duplex");
	phy_write(MII_BMCR, 0);
	qt_check(speed_is(MAC2_MII, 0) && passes(540), "10 Mbit/s half duplex");

	qt_inject("nic1", 0, R_MIIMIND, MIIMIND_BUSY, 1200);
	qt_check(QT_WAIT(!qt_injections_left(), 5000), "a management frame without an end");
	qt_check(passes(550), "frames pass all the same");
}
BOARD(ppce500_phy_off, "ppc", .setup = phy_off);

static bool ctrl(unsigned command, const void *data, unsigned size, unsigned expected)
{
	uint8_t copy[64];
	unsigned status;

	if (size)
		memcpy(copy, data, size);
	status = qt_nic_ctrl(0, command, copy, size, 0);
	qt_run(5000);		/* it answers before the registers are written */
	return status == expected;
}

static bool groups_are(const uint32_t *expected)
{
	unsigned i;

	for (i = 0; i < 8; i++)
		if (reg(R_GADDR0 + 4 * i) != expected[i]) {
			qt_log("GADDR%u is %08x", i, reg(R_GADDR0 + 4 * i));
			return false;
		}
	return true;
}

/* The model stores the filter and does not use it. Its registers are compared
 * with values that Python's zlib gave: the bits of the CRC in reverse, of which
 * the first three are the register and the next five the bit from the top. */
static void run_control(void)
{
	uint8_t groups[4 * 6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01, 0x33, 0x33, 0x00, 0x00, 0x00, 0x01,
				  0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa, 0x33, 0x33, 0xff, 0x12, 0x34, 0x56 };
	static const uint32_t set[8] = { 0x00100000, 0, 0, 0x00000001, 0, 0x00020000, 0, 0x00000040 };
	static const uint32_t none[8] = { 0 };
	static const uint32_t all[8] = { ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u };
	static const uint8_t other[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	uint8_t got[6], f[2048];

	if (!begin(1))
		return;
	qt_check(groups_are(none) && !reg(R_RCTRL), "no groups at first");
	if (qt_fault("other-group"))
		groups[5] ^= 2;
	qt_check(ctrl(UDI_NIC_ADD_MULTI, groups, sizeof groups, UDI_OK) && groups_are(set), "four groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, UDI_OK) && groups_are(all), "all groups");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, UDI_OK) && reg(R_RCTRL) == RCTRL_PROM, "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, UDI_OK) && !reg(R_RCTRL), "no longer");
	set_reg(R_MAXFRM, 1600);
	qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, UDI_OK) && started_again(100) && groups_are(all),
		 "a reset keeps the filter");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, UDI_OK) && groups_are(set), "only the four again");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, UDI_OK) && reg(R_MACSTNADDR1) == 0x55443322 &&
		 reg(R_MACSTNADDR2) == 0x11020000, "another station address");
	qt_check(qt_nic_ctrl(0, UDI_NIC_GET_CURR_MAC, got, 6, 0) == UDI_OK && !memcmp(got, other, 6) &&
		 qt_nic_ctrl(0, UDI_NIC_GET_FACT_MAC, got, 6, 0) == UDI_OK && !memcmp(got, mac1, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, groups, 6, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, mac1, 5, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, UDI_STAT_NOT_SUPPORTED) && reg(R_MACSTNADDR1) == 0x55443322,
		 "nonsense is refused and changes nothing");
	qt_check(passes(1), "frames pass");

	nic_send("wire", mac1, 1000, 10);
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(is_off(), 100), "disabled, the controller is off");
	qt_run(2000000);
	qt_check(is_off(), "and stays off");
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(20) && reg(R_MACSTNADDR1) == 0x55443322 && groups_are(set), "frames pass, all as before");

	/* The reset answers before it has begun. The enable that follows must
	 * outlast both it and the stop. */
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && !reg(R_IMASK), "a reset runs");
	qt_check(qt_nic_disable(0) == UDI_OK && !reg(R_IMASK), "disabled before it is over");
	qt_check(qt_nic_enable(0) == UDI_OK, "enabled");
	qt_run(100000);
	qt_check(reg(R_MACCFG1) == (MAC1_RX_EN | MAC1_TX_EN) && QT_WAIT(mk_nic_link(0) == 1, 2000), "the controller is on");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(30), "frames pass");
	qt_unbind("udi_etsec");
	qt_check(is_off() && reg(R_MACSTNADDR1) == 0x56341200 && reg(R_MACSTNADDR2) == 0x54520000,
		 "off, with the first address");
}

/* Two controllers at once. The checks above run on the first. */
static void run_second(void)
{
	uint8_t f[NIC_MAX], got[2048], address[6];
	unsigned i, good = 0;
	int n;

	if (!begin(2) || !qt_check(QT_WAIT(mk_nic_count() == 2 && mk_nic_link(1) == 1, 2000) && !mk_nic_mac(1, address) &&
				   !memcmp(address, mac2, 6), "the second is up"))
		return;
	for (i = 0; i < 100; i++) {
		nic_send("wire", mac1, 100 + i, i);
		nic_send("wire2", mac2, 1100 + i, 1000 + i);
		good += nic_in(mac1, 100 + i, i, QUIRKS);
		nic_frame(f, mac2, nic_peer, 1100 + i, 1000 + i);
		n = 0;
		QT_WAIT((n = mk_nic_rx(1, got, sizeof got)) != 0, 1000);
		good += n == (int)(1100 + i) && !memcmp(f, got, 1100 + i);

		good += nic_out("wire", mac1, 200 + i, 2000 + i);
		nic_frame(f, nic_peer, mac2, 1200 + i, 3000 + i);
		good += !mk_nic_tx(1, f, 1200 + i) && qt_receive_frame("wire2", got, sizeof got, 1000) == 1200 + i &&
			!memcmp(f, got, 1200 + i);
	}
	qt_check(good == 400, "%u of 400 frames, each on its own wire", good);
	qt_check(!qt_receive_frame("wire", got, sizeof got, 10) && !qt_receive_frame("wire2", got, sizeof got, 10) &&
		 !mk_nic_rx(0, got, sizeof got) && !mk_nic_rx(1, got, sizeof got), "no others");
	qt_check(qt_interrupts("nic1") > 100 && qt_interrupts("nic2") > 100, "interrupts of both");
	qt_check((qt_read(NIC2 + R_MACCFG2, 4, QT_BIG) & 0x301) == (MAC2_MII | MAC2_FULL) &&
		 qt_read(NIC2 + R_ECNTRL, 4, QT_BIG) & ECNTRL_R100, "the second has 100 Mbit/s");
}

/* The node names no address, and firmware has set none. */
static void run_no_address(void)
{
	static uint8_t own[6] = { 0x02, 0x45, 0x00, 0x00, 0x10, 0x01 };

	if (qt_fault("other-address"))
		own[4] ^= 1;
	if (!qt_check(qt_bound("udi_etsec") == 1, "bound") || !nic_ready(own))
		return;
	nic_send("wire2", own, 300, 1);
	qt_check(nic_in(own, 300, 1, QUIRKS) && nic_out("wire2", own, 300, 2), "frames pass");
	qt_unbind("udi_etsec");
	qt_write(NIC2 + R_MACSTNADDR1, 4, QT_BIG, 0x57341200);
	qt_write(NIC2 + R_MACSTNADDR2, 4, QT_BIG, 0x54520000);
	qt_rescan();
	qt_check(qt_bound("udi_etsec") == 1 && nic_ready(mac2), "firmware's address is taken");
	nic_send("wire2", mac2, 300, 3);
	qt_check(nic_in(mac2, 300, 3, QUIRKS) && nic_out("wire2", mac2, 300, 4), "frames pass");
}

/* Neither a PHY nor a fixed link. */
static void run_no_link(void)
{
	qt_check(qt_bound("udi_etsec") == 0 && !reg(R_MACCFG1), "not bound");
}

/* The bus refuses the last interrupt. The host looks for what is left behind. */
static void run_no_interrupt(void)
{
	qt_check(qt_bound("udi_etsec") == 0 && is_off(), "not bound, the controller is off");
}

#define WIRE	"-netdev", "socket,id=wire,fd={link:wire}", \
		"-device", "eTSEC,id=nic1,netdev=wire,mac=52:54:00:12:34:56"
#define WIRE2	"-netdev", "socket,id=wire2,fd={link:wire2}", \
		"-device", "eTSEC,id=nic2,netdev=wire2,mac=52:54:00:12:34:57"
/* what the model says to frames of MAXFRM bytes and more */
#define LONG	.guest_errors = "\"frame length violation\": the test sends long frames"

const struct qt_case qt_cases[] = {
	{ .name = "fixed", .board = &ppce500, .devices = QT_DEVICES(&nic1_fixed), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_fixed },
	{ .name = "phy", .board = &ppce500_phy_off, .devices = QT_DEVICES(&nic1_phy), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_phy },
	{ .name = "halt", .board = &ppce500, .devices = QT_DEVICES(&nic1_fixed), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_halt },
	{ .name = "long", .board = &ppce500, .devices = QT_DEVICES(&nic1_fixed), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_long, LONG },
	{ .name = "errors", .board = &ppce500, .devices = QT_DEVICES(&nic1_err), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_errors },
	{ .name = "control", .board = &ppce500, .devices = QT_DEVICES(&nic1_fixed), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_control },
	{ .name = "second", .board = &ppce500, .devices = QT_DEVICES(&nic1_fixed, &nic2_fixed),
	  .links = { "wire", "wire2" }, .args = QT_LIST(WIRE, WIRE2), .run = run_second },
	{ .name = "no-address", .board = &ppce500, .devices = QT_DEVICES(&nic2_bare), .links = { "wire", "wire2" },
	  .args = QT_LIST(WIRE, WIRE2), .run = run_no_address },
	{ .name = "no-link", .board = &ppce500, .devices = QT_DEVICES(&nic1_no_link), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_no_link },
	{ .name = "no-interrupt", .board = &ppce500, .devices = QT_DEVICES(&nic1_two_lines), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_no_interrupt },
	{ .name = "ppc64", .board = &ppce500_64, .devices = QT_DEVICES(&nic1_fixed), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_ppc64 },
	{0}
};
