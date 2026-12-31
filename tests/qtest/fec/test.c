/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_fec against the three QEMU models of the controller, on five boards:
 * imx.enet (i.MX6, i.MX6UL, i.MX7), imx.fec (i.MX25) and mcf-fec (ColdFire
 * MCF5208, big-endian). The test is at the other end of the wire. */
#include <udi.h>
#include "fec_hw.h"
#include "checks/nic.h"

/* ---- the boards ----------------------------------------------------------- */

/* Addresses and interrupts are those of QEMU's boards. On the Arm boards line N
 * is input N of the interrupt controller. */
#define ENET(n, base_, irq_, name1, name2, mode, ...)					\
	static const struct qt_device n = {						\
		.name = "enet", .compatible = { name1, name2 },				\
		.regs = { { .base = base_, .size = 0x4000, .widths = 4 } },		\
		.irqs = { QT_LINE(irq_), QT_LINE(irq_ + 1) },				\
		.attrs = { QT_U32("plat_clock_frequency", 66000000),			\
			   QT_STRING("fec_phy_mode", mode), __VA_ARGS__ },		\
	}

ENET(mx6_enet, 0x02188000, 118, "fsl,imx6q-fec", NULL, "rgmii");
/* Both PHYs of these two boards are on the management bus of one
 * controller. The other one cannot ask its PHY, so its link is fixed. */
ENET(ul_enet1, 0x02188000, 118, "fsl,imx6ul-fec", "fsl,imx6q-fec", "rmii", QT_U32("fec_fixed_link_mbps", 100));
ENET(ul_enet2, 0x020b4000, 120, "fsl,imx6ul-fec", "fsl,imx6q-fec", "rmii", QT_U32("fec_phy_addr", 1));
ENET(mx7_enet1, 0x30be0000, 118, "fsl,imx7d-fec", "fsl,imx6sx-fec", "rgmii", QT_U32("fec_phy_addr", 0));
ENET(mx7_enet2, 0x30bf0000, 100, "fsl,imx7d-fec", "fsl,imx6sx-fec", "rgmii", QT_U32("fec_fixed_link_mbps", 100));

#define MX25_FEC	0x50038000
static const struct qt_device mx25_fec = {
	.name = "enet", .compatible = { "fsl,imx25-fec" },
	.regs = { { .base = MX25_FEC, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(57) },
	.attrs = { QT_U32("plat_clock_frequency", 66500000), QT_STRING("fec_phy_mode", "rmii") },
};
static const struct qt_device mx25_fec_10 = {
	.name = "enet", .compatible = { "fsl,imx25-fec" },
	.regs = { { .base = MX25_FEC, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(57) },
	.attrs = { QT_U32("fec_fixed_link_mbps", 10) },
};
/* Outputs of the controller itself: frame sent, frame received, bus error. */
static const struct qt_device mcf_fec = {
	.name = "enet", .compatible = { "fsl,mcf-fec" },
	.regs = { { .base = 0xfc030000, .size = 0x400, .widths = 4 } },
	.irqs = { QT_LINE(0), QT_LINE(4), QT_LINE(10) },
	.attrs = { QT_U32("plat_clock_frequency", 83333333) },
};

static const struct qt_board sabrelite = {
	.name = "sabrelite", .qemu = "arm", .machine = "sabrelite", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x10000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/a9mpcore/gic" },
};
static const struct qt_board mcimx6ul_evk = {
	.name = "mcimx6ul-evk", .qemu = "arm", .machine = "mcimx6ul-evk", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
};
static const struct qt_board mcimx7d_sabre = {
	.name = "mcimx7d-sabre", .qemu = "arm", .machine = "mcimx7d-sabre", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
};
/* What Linux leaves behind. */
static void after_linux(void)
{
	qt_write(0x30be0000 + R_RACC, 4, QT_LITTLE, RACC_SHIFT16);
}
static const struct qt_board mcimx7d_after_linux = {
	.name = "mcimx7d-sabre", .qemu = "arm", .machine = "mcimx7d-sabre", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
	.setup = after_linux,
};
static const struct qt_board imx25_pdk = {
	.name = "imx25-pdk", .qemu = "arm", .machine = "imx25-pdk", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/avic" },
};
static void no_address(void)
{
	qt_write(MX25_FEC + R_PALR, 4, QT_LITTLE, 0);
	qt_write(MX25_FEC + R_PAUR, 4, QT_LITTLE, 0);
	qt_write(MX25_FEC + R_MIIGSK_CFGR, 4, QT_LITTLE, GSK_RMII);
}
static const struct qt_board imx25_no_address = {
	.name = "imx25-pdk", .qemu = "arm", .machine = "imx25-pdk", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x80000000, .ram_size = 128 << 20, .intercept = { .path = "/machine/soc/avic" },
	.setup = no_address,
};
static const struct qt_board mcf5208evb = {
	.name = "mcf5208evb", .qemu = "m68k", .machine = "mcf5208evb", .args = QT_LIST("-m", "128M"),
	.ram_base = 0x40000000, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[5]", .output = "sysbus-irq" },
};

/* ---- the checks ------------------------------------------------------------- */

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
/* None of the models has an address filter. */
#define QUIRKS	NIC_NO_FILTER

static uint64_t base;
static enum qt_order order;

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(base + offset, 4, order);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(base + offset, 4, order, value);
}

static bool begin(const struct qt_device *d, enum qt_order o)
{
	base = d->regs[0].base;
	order = o;
	return qt_check(qt_bound("udi_fec") == 1, "the driver is bound");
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
	unsigned long interrupts = qt_interrupts("enet");

	nic_exchange("wire", mac, QUIRKS);
	interrupts = qt_interrupts("enet") - interrupts;
	return qt_check(interrupts > 400, "%lu interrupts", interrupts);
}

/* A frame may have 1518 bytes with a VLAN tag. Longer ones must not reach the
 * client, nor disturb the next. ENET cuts them off. The other two models
 * spread them over descriptors of 1536 bytes, and fail at some lengths that are
 * left out here: 1533 to 1535, where the checksum is in two descriptors, end
 * QEMU, and mcf-fec never gets past 1532, which fill one exactly. */
static void too_long(void)
{
	static const unsigned sizes[] = { 1519, 1531, 1536, 1537, 2000, 3000, 9000 };
	static uint8_t f[9000];
	uint8_t got[2048];
	unsigned i, good = 0;

	nic_frame(f, mac, nic_peer, 1518, 1);
	qt_send_frame("wire", f, 1518);
	qt_check(nic_take(got, sizeof got, 100) == 1518 && !memcmp(f, got, 1518), "1518 bytes received");
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		nic_frame(f, mac, nic_peer, sizes[i], i);
		qt_send_frame("wire", f, qt_fault("legal-length") ? 1518 : sizes[i]);
		nic_send("wire", mac, 100 + i, 300 + i);
		good += nic_in(mac, 100 + i, 300 + i, QUIRKS);
	}
	qt_check(good == i && !nic_take(got, sizeof got, 20), "%u longer frames dropped, each next one received", good);
}

/* The start of the controller writes MRBR. A different value that also works
 * shows whether that happened. */
#define OTHER_MRBR	0x5f0
static bool started_again(unsigned ms)
{
	return QT_WAIT(reg(R_MRBR) != OTHER_MRBR && reg(R_ECR) & ECR_ETHEREN && reg(R_EIMR), ms);
}

static void errors(void)
{
	static const struct { uint32_t event; const char *name; } sending[] = {
		{ (uint32_t)EV_UN, "an underrun" }, { (uint32_t)EV_LC, "a late collision" },
		{ (uint32_t)EV_RL, "too many collisions" }
	};
	uint8_t f[NIC_MAX];
	unsigned i;

	set_reg(R_MRBR, OTHER_MRBR);
	qt_inject("enet", 0, R_EIR, (uint32_t)(EV_RXF | EV_EBERR), 1);
	nic_send("wire", mac, 100, 400);
	qt_check(started_again(1000) && !qt_injections_left(), "started again after a bus error");
	nic_take(f, sizeof f, 20);		/* whether this one arrives is open */
	qt_check(passes(410), "frames pass");

	for (i = 0; order == QT_BIG && i < sizeof sending / sizeof *sending; i++) {
		set_reg(R_MRBR, OTHER_MRBR);
		qt_inject("enet", 0, R_EIR, (uint32_t)EV_RXF | sending[i].event, 1);
		nic_send("wire", mac, 100, 413 + i);
		qt_check(started_again(1000) && !qt_injections_left(), "started again after %s", sending[i].name);
		nic_take(f, sizeof f, 20);
		qt_check(passes(416 + 2 * i), "frames pass");
	}

	/* Something switches the controller off behind the driver's back. */
	set_reg(R_MRBR, OTHER_MRBR);
	set_reg(R_ECR, 0);
	nic_frame(f, nic_peer, mac, 100, 420);
	qt_check(!mk_nic_tx(0, f, 100) && started_again(5000), "started again when nothing was sent");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000) && passes(430), "frames pass");
}

/* The PHY goes on without the driver seeing it answer. */
static void silent_phy(void)
{
	qt_inject("enet", 0, R_EIR, 0, 1200);
	qt_check(QT_WAIT(!qt_injections_left(), 5000), "a management frame without an end");
	qt_check(passes(440), "frames pass all the same");
}

static void link(const char *nic)
{
	uint8_t f[NIC_MAX], got[2048];

	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"%s\", \"up\": false}}", nic);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the link goes down");
	nic_frame(f, nic_peer, mac, 200, 500);
	qt_check(!mk_nic_tx(0, f, 200) && !qt_receive_frame("wire", got, sizeof got, 1000), "a frame waits");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"%s\", \"up\": true}}", nic);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "and up");
	qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 200 && !memcmp(f, got, 200), "it is sent now");
	qt_check(passes(510), "frames pass");

	qt_check(reg(R_TCR) & TCR_FDEN && !(reg(R_RCR) & RCR_DRT), "full duplex");
}

static void phy_write(unsigned phy, unsigned r, unsigned value)
{
	set_reg(R_MMFR, (uint32_t)(MMFR_WRITE | MMFR_PHY(phy) | MMFR_REG(r) | value));
}

/* Only on the i.MX7, where the driver does not reset the controller: a reset
 * in this model takes the PHY along, and what is set here would be lost. The
 * model does not keep the bit of RCR for 10 Mbit/s. */
static void half_duplex(unsigned phy)
{
	phy_write(phy, MII_BMCR, 0);
	qt_check(QT_WAIT(!(reg(R_TCR) & TCR_FDEN) && reg(R_RCR) & RCR_DRT, 2000),
		 "half duplex when the PHY says so");
	qt_run(10000);
	qt_check(passes(520), "frames pass");
}

static void leave(void)
{
	nic_unbind("udi_fec", "wire", mac);
	qt_check(!(reg(R_ECR) & ECR_ETHEREN) && !reg(R_EIMR), "the controller is off");
}

/* The reset never ends. Then a new attempt finds everything in order. */
static void bind_again(void)
{
	uint8_t f[2048];

	while (qt_receive_frame("wire", f, sizeof f, 10))
		;			/* sent before the unbind */
	qt_inject("enet", 0, R_ECR, 3, 100000);
	qt_rescan();
	qt_run(200000);
	qt_check(qt_bound("udi_fec") == 0, "no bind without an answer to the reset");
	qt_inject("enet", 0, R_ECR, 0, 0);
	qt_rescan();
	if (qt_check(qt_bound("udi_fec") == 1, "bound again") && nic_ready(mac))
		qt_check(passes(600), "frames pass");
	qt_unbind("udi_fec");
}

static void enet_registers(void)
{
	qt_check(reg(R_ECR) == (ECR_ETHEREN | ECR_EN1588 | ECR_DBSWP) && reg(R_FTRL) == 1522 &&
		 reg(R_TFWR) == TFWR_STRFWD, "enhanced descriptors, whole frames");
	qt_check(reg(R_MSCR) == 13 << 1, "the management clock is 66 MHz / 28");
}

static void run_sabrelite(void)
{
	if (!begin(&mx6_enet, QT_LITTLE) || !nic_ready(mac))
		return;
	enet_registers();
	if (!traffic())
		return;
	too_long();
	errors();
	silent_phy();
	link("imx.enet.0");
	leave();
	bind_again();
}

static void run_imx25(void)
{
	if (!begin(&mx25_fec, QT_LITTLE) || !nic_ready(mac))
		return;
	qt_check(reg(R_ECR) == ECR_ETHEREN && reg(R_MIIGSK_CFGR) == GSK_RMII && reg(R_MIIGSK_ENR) & GSK_READY,
		 "8-byte descriptors, RMII");
	if (!traffic())
		return;
	too_long();
	errors();
	silent_phy();
	link("imx.fec.0");
	leave();
	bind_again();
}

/* The floods of the i.MX models have cases of their own, as the model complains
 * then and must not in the others. */
static void flood(const struct qt_device *d)
{
	if (!begin(d, QT_LITTLE) || !nic_ready(mac))
		return;
	nic_flood("wire", mac, QUIRKS);
	leave();
}
static void run_sabrelite_flood(void) { flood(&mx6_enet); }
static void run_imx25_flood(void) { flood(&mx25_fec); }

/* This model has no way to change the link. */
static void run_mcf5208(void)
{
	if (!begin(&mcf_fec, QT_BIG) || !nic_ready(mac))
		return;
	qt_check(reg(R_ECR) == ECR_ETHEREN && reg(R_MSCR) == 17 << 1, "8-byte descriptors, management clock 83 MHz / 34");
	if (!traffic())
		return;
	nic_flood("wire", mac, QUIRKS);
	too_long();
	errors();
	silent_phy();
	leave();
	bind_again();
}

/* The other controllers of the i.MX6UL and i.MX7. No flood here, so that the
 * model has no reason to complain. */
static void second(const struct qt_device *d, const char *nic)
{
	uint8_t f[2048];

	if (!begin(d, QT_LITTLE) || !nic_ready(mac))
		return;
	enet_registers();
	if (!traffic())
		return;
	too_long();
	errors();
	if (nic)
		link(nic);
	if (d == &mx7_enet1)
		half_duplex(0);
	qt_check(!qt_receive_frame("other", f, sizeof f, 10), "nothing on the wire of the other controller");
	leave();
}
static void run_ul_enet1(void) { second(&ul_enet1, NULL); }
static void run_ul_enet2(void) { second(&ul_enet2, "imx.enet.1"); }
static void run_mx7_enet1(void) { second(&mx7_enet1, "imx.enet.0"); }
static void run_mx7_enet2(void) { second(&mx7_enet2, NULL); }

/* Firmware has set RMII but no address, the clock is unknown and the link
 * fixed. The driver resets the controller. What it found must be there again
 * for the next bind. */
static void run_no_firmware(void)
{
	static uint8_t own[6] = { 0x02, 0x46, 0x50, 0x03, 0x80, 0x01 };

	if (qt_fault("other-address"))
		own[2] ^= 1;
	if (!begin(&mx25_fec_10, QT_LITTLE) || !nic_ready(own))
		return;
	qt_check(reg(R_PALR) == 0x02465003 && reg(R_PAUR) == 0x80018808, "a local address in the registers");
	qt_check(reg(R_MSCR) == 63 << 1 && reg(R_MIIGSK_CFGR) == (GSK_RMII | GSK_10T),
		 "slowest clock, 10 Mbit/s, firmware's RMII");
	nic_send("wire", own, 300, 1);
	qt_check(nic_in(own, 300, 1, QUIRKS) && nic_out("wire", own, 300, 2), "frames pass");
	nic_unbind("udi_fec", "wire", own);
	qt_check(!(reg(R_ECR) & ECR_ETHEREN) && reg(R_PALR) == 0x02465003 && reg(R_MIIGSK_CFGR) & GSK_RMII,
		 "off, with address and RMII kept");
	qt_rescan();
	qt_check(qt_bound("udi_fec") == 1 && nic_ready(own) && reg(R_MIIGSK_CFGR) == (GSK_RMII | GSK_10T),
		 "bound again as before");
}

#define WIRE	"-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56"
#define OTHER	"-nic", "socket,fd={link:other},mac=52:54:00:12:34:99"

/* When descriptors become free, QEMU delivers the frames that wait without
 * asking, until the model refuses one and calls that a guest error. */
#define FULL	.guest_errors = "\"Unexpected packet\": QEMU offers frames to a full ring"

const struct qt_case qt_cases[] = {
	{ .name = "sabrelite", .board = &sabrelite, .devices = QT_DEVICES(&mx6_enet), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_sabrelite },
	{ .name = "sabrelite-flood", .board = &sabrelite, .devices = QT_DEVICES(&mx6_enet), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_sabrelite_flood, FULL },
	{ .name = "imx25", .board = &imx25_pdk, .devices = QT_DEVICES(&mx25_fec), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_imx25 },
	{ .name = "imx25-flood", .board = &imx25_pdk, .devices = QT_DEVICES(&mx25_fec), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_imx25_flood, FULL },
	{ .name = "mcf5208", .board = &mcf5208evb, .devices = QT_DEVICES(&mcf_fec), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_mcf5208 },
	{ .name = "imx6ul-enet1", .board = &mcimx6ul_evk, .devices = QT_DEVICES(&ul_enet1), .links = { "wire", "other" },
	  .args = QT_LIST(WIRE, OTHER), .run = run_ul_enet1 },
	{ .name = "imx6ul-enet2", .board = &mcimx6ul_evk, .devices = QT_DEVICES(&ul_enet2), .links = { "wire", "other" },
	  .args = QT_LIST(OTHER, WIRE), .run = run_ul_enet2 },
	{ .name = "imx7-enet1", .board = &mcimx7d_after_linux, .devices = QT_DEVICES(&mx7_enet1), .links = { "wire", "other" },
	  .args = QT_LIST(WIRE, OTHER), .run = run_mx7_enet1 },
	{ .name = "imx7-enet2", .board = &mcimx7d_sabre, .devices = QT_DEVICES(&mx7_enet2), .links = { "wire", "other" },
	  .args = QT_LIST(OTHER, WIRE), .run = run_mx7_enet2 },
	{ .name = "no-firmware", .board = &imx25_no_address, .devices = QT_DEVICES(&mx25_fec_10), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = run_no_firmware },
	{0}
};
