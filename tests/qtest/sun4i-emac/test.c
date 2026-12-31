/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sun4i_emac against the EMAC of cubieboard and bpim2u, with the test at the
 * other end of the wire. */
#include <stdio.h>
#include <udi.h>
#include "boards/bpim2u.h"
#include "boards/cubieboard.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "sun4i_emac_hw.h"

#define DRIVER	"udi_sun4i_emac"
#define EMAC	0x01c0b000u		/* on both, interrupt 55 */
#define MAC	"mac=52:54:00:12:34:56"

static const uint8_t mac0[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };

/* The model does not keep the station address, so the node has to give it. */
#define EMAC_DEVICE(...) {								\
	.name = "emac", .compatible = { "allwinner,sun4i-a10-emac" },			\
	.regs = { { .base = EMAC, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(55) }, \
	.attrs = { QT_BYTES("sun4i_emac_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x56), \
		   __VA_ARGS__ } }
static const struct qt_device emac = EMAC_DEVICE();
static struct qt_device bind_emac = EMAC_DEVICE(QT_U32("sun4i_emac_phy_addr", 1));

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(EMAC + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t value) { qt_write(EMAC + offset, 4, QT_LITTLE, value); }

/* The driver's next reads of a register return this value. */
static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject("emac", 0, offset, value, count);
}

static bool ready(void)
{
	return qt_check(qt_bound(DRIVER) == 1, "the driver is bound") && nic_ready(mac0);
}

/* A frame each way. */
static bool passes(unsigned number)
{
	nic_send("wire", mac0, 700, number);
	return nic_in(mac0, 700, number, 0) && nic_out("wire", mac0, 700, number + 1);
}

/* The client gives a buffer back only when the main loop runs. If the run ends
 * before that, the mapper loses the buffer. */
static void settle(void) { qt_run(1000); }

/* What was sent before and nobody has read. */
static void drain(void)
{
	static uint8_t f[2048];

	while (nic_take(f, sizeof f, 20) > 0 || qt_receive_frame("wire", f, sizeof f, 20))
		;
}

/* Bind again, and see whether frames pass. */
static bool again(unsigned number)
{
	qt_rescan();
	if (!nic_ready(mac0))
		return false;
	settle();
	drain();
	return passes(number);
}

static void check_off(void)
{
	qt_check(!reg(EMAC_CTL) && !reg(INT_CTL), "transmitter, receiver and every interrupt are off");
}

/* ---- both boards ------------------------------------------------------------ */

static void ethernet(void)
{
	unsigned long interrupts;

	if (!ready())
		return;
	interrupts = qt_interrupts("emac");
	nic_exchange("wire", mac0, 0);
	interrupts = qt_interrupts("emac") - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac0, 0);
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
	qt_check(again(8000), "bound again, frames pass");
}

/* ---- control requests --------------------------------------------------------- */

static unsigned next_number = 9000;

/* Whether a frame to this address arrives. One to the station follows it, so
 * that nothing has to wait for a frame that does not come. */
static bool arrives(const uint8_t *to, const uint8_t *station)
{
	uint8_t got[2048], f[NIC_MAX];
	unsigned n = next_number;
	int size;

	next_number += 2;
	settle();			/* the registers follow the acknowledgement */
	nic_send("wire", to, 100, n);
	nic_send("wire", station, 200, n + 1);
	size = nic_take(got, sizeof got, 1000);
	nic_frame(f, to, nic_peer, 100, n);
	if (size == 100 && !memcmp(got, f, 100)) {
		nic_in(station, 200, n + 1, 0);
		return true;
	}
	nic_frame(f, station, nic_peer, 200, n + 1);
	qt_check(size == 200 && !memcmp(got, f, 200), "the station's own frame arrives");
	return false;
}

static void control(void)
{
	static const uint8_t multi[3][6] = {
		{ 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, { 0x33, 0x33, 0x00, 0x00, 0x00, 0x01 },
		{ 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb },
	};
	static const uint8_t other[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };
	uint8_t data[17 * 6];
	udi_nic_info_cb_t info;
	unsigned sent = 0, i;

	if (!ready())
		return;
	if (qt_fault("filter-off"))
		qt_nic_ctrl(0, UDI_NIC_PROMISC_ON, NULL, 0, 0);
	qt_check(!arrives(multi[0], mac0) && !arrives(multi[1], mac0) && !arrives(other, mac0),
		 "two multicasts and a unicast for others do not arrive");
	memcpy(data, multi, 12);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, data, 12, 0), "ask for the multicasts");
	qt_check(arrives(multi[0], mac0) && arrives(multi[1], mac0), "both arrive");
	qt_check(!arrives(multi[2], mac0) && !arrives(other, mac0), "others do not");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_DEL_MULTI, data, 12, 1) && !arrives(multi[0], mac0) &&
		 arrives(multi[1], mac0), "without the first, only the second arrives");
	for (i = 0; i < sizeof data; i++)
		data[i] = i % 6 == 5 ? (uint8_t)(i / 6) : 0x03;
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, data, 16 * 6, 0) && arrives(data + 15 * 6, mac0) &&
		 !arrives(data + 16 * 6, mac0), "of 16 addresses the last arrives, another does not");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, data, 17 * 6, 0) && arrives(data + 16 * 6, mac0) &&
		 arrives(multi[2], mac0) && !arrives(other, mac0), "with 17, all multicasts arrive");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_DEL_MULTI, data, 6, 1) && !arrives(data, mac0), "without any, none");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_ON, NULL, 0, 0) && arrives(multi[2], mac0) &&
		 !arrives(other, mac0), "all multicasts arrive");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_OFF, NULL, 0, 0) && !arrives(multi[2], mac0), "and no more");
	qt_check(!(reg(RX_CTL) & RX_ALL) && !qt_nic_ctrl(0, UDI_NIC_PROMISC_ON, NULL, 0, 0) &&
		 arrives(other, mac0) && arrives(multi[2], mac0) && (reg(RX_CTL) & RX_ALL), "everything arrives");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_PROMISC_OFF, NULL, 0, 0) && !arrives(other, mac0) &&
		 reg(RX_CTL) == (RX_TYPED | RX_UNICAST | RX_DA_FILTER | RX_MULTICAST | RX_BROADCAST), "and no more");

	memcpy(data, other, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) && !arrives(mac0, other),
		 "another station address");
	memset(data, 0, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_GET_CURR_MAC, data, 6, 0) && !memcmp(data, other, 6), "it is read back");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) && !arrives(mac0, other),
		 "it stays after a reset");
	memset(data, 0, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_GET_FACT_MAC, data, 6, 0) && !memcmp(data, mac0, 6), "so is the first");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) && !arrives(other, mac0), "which is set again");
	memcpy(data, multi[0], 6);
	qt_check(qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 5, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, data, 6, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, 99, NULL, 0, 0) == UDI_STAT_NOT_SUPPORTED, "four bad requests are refused");
	qt_check(passes(100), "and change nothing");

	settle();
	qt_check(!qt_nic_info(0, &info, true) && info.interface_is_active && info.link_is_active &&
		 info.is_full_duplex && info.link_mbps == 100, "link of 100 Mbit/s, full duplex");
	for (i = 0; i < 5; i++)
		sent += nic_out("wire", mac0, 100, 200 + i);
	nic_send("wire", mac0, 100, 210);
	nic_in(mac0, 100, 210, 0);
	settle();
	qt_check(!qt_nic_info(0, &info, false) && sent == 5 && info.tx_packets == 5 && info.rx_packets == 1 &&
		 !info.rx_errors && !info.tx_errors && !info.tx_discards, "counters: %u out, %u in", info.tx_packets,
		 info.rx_packets);

	for (i = 0; i < 10; i++) {
		uint8_t f[NIC_MAX];

		nic_frame(f, nic_peer, mac0, 1000, 300 + i);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", mac0, 1000, 320 + i);
		if (qt_nic_disable(0) || !QT_WAIT(!(reg(EMAC_CTL) & (CTL_RX | CTL_TX)), 100) || qt_nic_enable(0))
			break;
	}
	qt_check(i == 10 && QT_WAIT(mk_nic_link(0) == 1, 3000), "disabled and enabled 10 times, with work");
	drain();
	qt_check(passes(400), "frames pass");
}

/* ---- the link ----------------------------------------------------------------- */

static void set_link(bool up)
{
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"wire\", \"up\": %s}}", up ? "true" : "false");
}

static void link_changes(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t info;
	unsigned i, good = 0;

	if (!ready())
		return;
	set_link(false);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000) && !qt_nic_info(0, &info, false) && !info.link_is_active &&
		 !info.link_mbps, "the link goes down");
	for (i = 0; i < 12; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		mk_nic_tx(0, f, 600);
	}
	qt_run(5000000);
	qt_check(!qt_available("wire"), "12 frames wait");
	if (!qt_fault("no-link"))
		set_link(true);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link comes up");
	for (i = 0; i < 12; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		good += qt_receive_frame("wire", got, sizeof got, 100) == 600 && !memcmp(got, f, 600);
	}
	qt_check(good == 12, "%u of them follow, in order", good);
	qt_check(passes(600), "frames pass");
}

/* The driver's next write to a register in QEMU's trace. The model keeps none of
 * the MAC's registers. */
static bool next_write(FILE *f, unsigned *offset, uint32_t *value)
{
	char line[256];
	unsigned long long address, v;

	while (fgets(line, sizeof line, f))
		if (sscanf(line, "memory_region_ops_write cpu %*d mr %*s addr 0x%llx value 0x%llx", &address, &v) == 2 &&
		    address >= EMAC && address < EMAC + EMAC_REGS) {
			*offset = (unsigned)(address - EMAC);
			*value = (uint32_t)v;
			return true;
		}
	return false;
}

static FILE *open_trace(void)
{
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("QEMU's log cannot be read");
	return f;
}

/* The last value written to a register. */
static bool written(unsigned offset, uint32_t *value)
{
	unsigned at;
	uint32_t v;
	bool found = false;
	FILE *f = open_trace();

	while (next_write(f, &at, &v))
		if (at == offset) {
			*value = v;
			found = true;
		}
	fclose(f);
	return found;
}

/* How often the interrupts were switched off alone. A pass goes on to clear the
 * status, and a stop to EMAC_CTL. So this is the interrupt preprocessing. */
static unsigned long masked(void)
{
	unsigned at;
	uint32_t v;
	unsigned long n = 0;
	bool off = false;
	FILE *f = open_trace();

	while (next_write(f, &at, &v)) {
		n += off && at != INT_STA && at != EMAC_CTL;
		off = at == INT_CTL && !v;
	}
	fclose(f);
	return n;
}

static bool wrote(unsigned offset, uint32_t value)
{
	uint32_t got = ~value;

	if (written(offset, &got) && got == value)
		return true;
	qt_log("register %02x: %08x instead of %08x", offset, got, value);
	return false;
}

/* The model reads the address registers as 0. */
static void firmware_address(void)
{
	inject(MAC_A1, 0x525401, 1);
	qt_inject_also("emac", 0, MAC_A0, 0x123499, 1);
}

/* What the driver has told the PHY. The model negotiates without it. */
static bool negotiates(unsigned phy)
{
	static const struct { unsigned reg; uint32_t value; } expected[] = {
		{ PHY_BMCR, BMCR_ANENABLE }, { PHY_ANAR, AN_ALL }, { PHY_BMCR, BMCR_ANENABLE | BMCR_ANRESTART },
	};
	const unsigned count = sizeof expected / sizeof *expected;
	unsigned at, n = 0;
	uint32_t v, address = 0;
	bool good = true;
	FILE *f = open_trace();

	while (next_write(f, &at, &v)) {
		if (at == MII_ADDR)
			address = v;
		if (at != MII_WRITE)
			continue;
		good = good && n < count && address == (phy << 8 | expected[n].reg) && v == expected[n].value;
		n++;
	}
	fclose(f);
	return good && n == count;
}

static void registers(void)
{
	uint8_t data[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	const uint32_t ctl1 = CTL1_CHECK_LEN | CTL1_CRC | CTL1_PAD;
	udi_nic_info_cb_t info;

	if (!ready())
		return;
	settle();
	qt_check(wrote(MAC_A1, 0x525400) && wrote(MAC_A0, 0x123456), "the station address is written");
	qt_check(negotiates(1), "the PHY is powered up, offers every mode and negotiates");
	qt_check(wrote(MAC_CTL1, ctl1 | CTL1_FD) && wrote(MAC_IPGT, IPGT_FD) && wrote(MAC_SUPP, SUPP_100),
		 "100 Mbit/s, full duplex");
	qt_check(wrote(MAC_MAXF, 0x600) && wrote(MAC_IPGR, 0x0c12) && wrote(MAC_CLRT, 0x370f) &&
		 wrote(MAC_CTL0, 0xc) && wrote(MII_CFG, 0x34), "and the other settings of the MAC");
	/* The next two reads of the PHY return this. As its status it is a link,
	 * and the partner offers 10 Mbit/s, half duplex, only. */
	inject(MII_READ, BMSR_LINK | BMSR_ANEGDONE, 2);
	qt_check(QT_WAIT(!qt_injections_left(), 2000), "the partner changes");
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 10 && !info.is_full_duplex, "it is reported");
	qt_check(wrote(MAC_CTL1, ctl1) && wrote(MAC_IPGT, IPGT_HD) && wrote(MAC_SUPP, 0), "10 Mbit/s, half duplex");
	qt_check(passes(610), "frames pass");
	qt_run(1100000);
	qt_check(wrote(MAC_CTL1, ctl1 | CTL1_FD) && wrote(MAC_IPGT, IPGT_FD) && wrote(MAC_SUPP, SUPP_100) &&
		 passes(620), "and at 100 Mbit/s, full duplex, again");
	settle();
	qt_check(qt_interrupts("emac") >= 4 && masked() == qt_interrupts("emac"),
		 "each of %lu interrupts switches them off at once", qt_interrupts("emac"));
	qt_check(!qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0), "another station address");
	settle();
	qt_check(wrote(MAC_A1, 0x021122) && wrote(MAC_A0, 0x334455), "is written");
	qt_unbind(DRIVER);
	qt_check(wrote(MAC_A1, 0x525400) && wrote(MAC_A0, 0x123456), "and the first one at unbind");
	check_off();

	bind_emac.attrs[0] = (struct qt_attr)QT_U32("sun4i_emac_phy_addr", 2);
	bind_emac.attrs[1] = (struct qt_attr){ 0 };
	firmware_address();
	qt_rescan();
	qt_check(!qt_bound(DRIVER) && !qt_injections_left(), "without a PHY the driver does not bind");
	qt_check(wrote(MAC_A1, 0x525401) && wrote(MAC_A0, 0x123499), "but firmware's address is back");
	check_off();
}

/* ---- errors --------------------------------------------------------------------- */

/* The driver never sets this bit, and a reset of the model clears it. */
#define MARK	0x100u

static void mark(void)
{
	qt_run(1100000);		/* one restart in a second */
	set_reg(TX_MODE, reg(TX_MODE) | MARK);
}

static bool was_reset(void) { return QT_WAIT(reg(TX_MODE) == TX_MODE_ABORTED, 100); }

/* Have a frame in the FIFO that the driver has not seen, and take the first
 * words. It ends with fewer words than its header says. */
static void take_words(const uint8_t *frame, unsigned size, unsigned words)
{
	qt_hold_interrupts(true);
	qt_send_frame("wire", frame, size);
	qt_check(QT_WAIT(reg(RX_COUNT) == 1, 100), "a frame waits in the FIFO");
	while (words--)
		reg(RX_DATA);
}

static void recovery(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, k, good;
	uint64_t begin;
	udi_nic_info_cb_t info;

	if (!ready())
		return;
	mark();
	qt_check(passes(690) && reg(TX_MODE) == (MARK | TX_MODE_ABORTED), "no reset without an error");

	mark();
	nic_frame(f, mac0, nic_peer, 400, 700);
	take_words(f, 400, qt_fault("in-step") ? 0 : 3);
	qt_hold_interrupts(false);
	qt_check(was_reset(), "a FIFO out of step: reset");
	qt_check(passes(702), "the frame is lost, the next pass");

	mark();
	inject(RX_DATA, RX_MAGIC, 2);	/* as a length that is 16717 bytes */
	nic_send("wire", mac0, 400, 710);
	qt_check(was_reset() && !qt_injections_left(), "an impossible length: reset");
	qt_check(passes(712), "frames pass");

	/* The second in a second has to wait, and so has the third after it. */
	begin = qt_now();
	for (i = good = 0; i < 3; i++) {
		set_reg(TX_MODE, reg(TX_MODE) | MARK);
		inject(RX_DATA, RX_MAGIC, 2);
		nic_send("wire", mac0, 400, 720 + i);
		good += QT_WAIT(reg(TX_MODE) == TX_MODE_ABORTED, 1500) && !qt_injections_left();
	}
	begin = (qt_now() - begin) / 1000000;
	qt_check(good == 3 && begin >= 1000, "three more in a row: %u resets in %lu ms", good,
		 (unsigned long)begin);
	qt_check(passes(730), "frames pass");

	mark();
	set_reg(EMAC_CTL, 0);
	qt_check(QT_WAIT((reg(EMAC_CTL) & (CTL_RX | CTL_TX)) == (CTL_RX | CTL_TX), 2500) && was_reset(),
		 "a MAC that someone has switched off is started again");
	qt_check(passes(760), "frames pass");

	/* Nobody learns that the first two frames were sent. So both channels
	 * stay in use, four more frames wait, and all six follow a reset. */
	mark();
	qt_hold_interrupts(true);
	for (i = good = 0; i < 8; i++) {
		k = i < 2 ? i : i - 2;
		nic_frame(f, nic_peer, mac0, 800 + k, 770 + k);
		if (i < 2)
			mk_nic_tx(0, f, 800 + k);
		good += qt_receive_frame("wire", got, sizeof got, i == 2 ? 6000 : 100) == 800 + k &&
			!memcmp(got, f, 800 + k);
		if (i < 2) {
			qt_check(reg(INT_STA) == INT_TX(i), "a frame is sent on channel %u", i);
			set_reg(INT_STA, INT_ALL);
		}
		if (i != 1)
			continue;
		qt_hold_interrupts(false);
		for (k = 2; k < 6; k++) {
			nic_frame(f, nic_peer, mac0, 800 + k, 770 + k);
			mk_nic_tx(0, f, 800 + k);
		}
		qt_run(1000);
		qt_check(!qt_available("wire"), "four frames wait");
	}
	qt_check(good == 8 && reg(TX_MODE) == TX_MODE_ABORTED,
		 "a stuck transmitter: reset, %u of 2 + 6 frames in order", good);
	qt_check(passes(780), "frames pass");

	/* Now channel 0 is done and has a third frame, while the second still
	 * is in channel 1. So channel 1 is the first to be sent again. */
	mark();
	qt_hold_interrupts(true);
	for (i = good = 0; i < 5; i++) {
		k = i < 3 ? i : i - 2;
		nic_frame(f, nic_peer, mac0, 900 + k, 783 + k);
		if (i == 2)
			inject(INT_STA, INT_TX(0), 1);
		if (i < 3)
			mk_nic_tx(0, f, 900 + k);
		good += qt_receive_frame("wire", got, sizeof got, i == 3 ? 6000 : 100) == 900 + k &&
			!memcmp(got, f, 900 + k);
		if (i < 3) {
			good += reg(INT_STA) == INT_TX(i & 1);
			set_reg(INT_STA, INT_ALL);
		}
		if (i == 2)
			qt_hold_interrupts(false);
	}
	qt_check(good == 8 && !qt_injections_left() && reg(TX_MODE) == TX_MODE_ABORTED,
		 "stuck again, with the older frame in channel 1: both follow in order");
	qt_check(passes(787), "frames pass");

	/* Without interrupts, the look every second finds the frames. */
	qt_run(1100000);
	qt_hold_interrupts(true);
	for (k = good = 0; k < 5; k++)
		nic_send("wire", mac0, 400, 790 + k);
	for (k = 0; k < 5; k++)
		good += nic_in(mac0, 400, 790 + k, 0) || (!k && nic_in(mac0, 400, 790, 0));
	qt_check(good == 5, "%u of 5 frames arrive without an interrupt", good);
	qt_hold_interrupts(false);
	qt_check(passes(800), "frames pass");

	/* The management port stays busy: 20 polls in each of 101 ms. */
	mark();
	inject(MII_IND, MII_IND_BUSY, 20 * 101);
	qt_check(QT_WAIT(!qt_injections_left(), 2000) && was_reset(), "a management port that hangs: reset");
	qt_check(passes(805), "frames pass");

	mark();
	for (i = 0; i < 100; i++)
		nic_send("wire", mac0, 1500, 810 + i);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) && was_reset(),
		 "a reset on request, with frames that nobody has taken");
	drain();
	qt_check(passes(920) && !qt_nic_info(0, &info, false) && !info.tx_errors && !info.rx_errors,
		 "frames pass, and no error was counted");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* A frame that contains the end of another: magic, a header with this status
 * and length, and data up to its own FCS. */
static bool damaged(uint32_t header, unsigned number)
{
	uint8_t f[NIC_MAX];
	const unsigned length = (RXH_LEN(header) + 3) / 4 * 4;
	const unsigned at = length < 60 ? 60 : 16;	/* the model fills frames up to 60 bytes */
	const unsigned size = at + 8 + length - 4;
	unsigned i;

	nic_frame(f, mac0, nic_peer, size, number);
	for (i = 0; i < 4; i++) {
		f[at + i] = (uint8_t)(RX_MAGIC >> 8 * i);
		f[at + 4 + i] = (uint8_t)(header >> 8 * i);
	}
	take_words(f, size, 2 + at / 4);
	nic_send("wire", mac0, 333, number + 1);
	qt_hold_interrupts(false);
	return nic_in(mac0, 333, number + 1, 0);
}

/* Frames that the driver has to refuse, or that have the greatest length. */
static void frames(void)
{
	uint8_t f[2100], got[2048];
	unsigned i, good = 0;
	udi_nic_info_cb_t info;
	int n;

	if (!ready())
		return;
	mark();
	for (i = 0; i < 3; i++) {
		nic_frame(f, mac0, nic_peer, NIC_MAX, 1000 + i);
		memset(f + NIC_MAX, 0xa5, sizeof f - NIC_MAX);
		qt_send_frame("wire", f, i == 2 ? 2044 : 1519 + i);
		nic_send("wire", mac0, 500, 1010 + i);
		good += nic_in(mac0, 500, 1010 + i, 0);
	}
	qt_check(good == 3 && !qt_nic_info(0, &info, false) && info.rx_errors == 3,
		 "%u of 3 frames arrive, each after one that is too long", good);
	/* 1518 bytes without FCS: a full frame with a VLAN tag */
	nic_frame(f, mac0, nic_peer, NIC_MAX, 1030);
	memset(f + NIC_MAX, 0x5a, 4);
	qt_send_frame("wire", f, 1518);
	n = nic_take(got, sizeof got, 1000);
	qt_check(n == 1518 && !memcmp(got, f, 1518), "%d of 1518 bytes with a VLAN tag", n);
	qt_check(qt_interrupts("emac") >= 4, "%lu interrupts", qt_interrupts("emac"));
	settle();

	qt_check(damaged(0x00100000 | 304, 1040), "after a frame with a wrong FCS, the next arrives");
	qt_check(damaged(0x00600000 | 304, 1050), "after one with a wrong length, too");
	qt_check(damaged(0x00800000 | 17, 1060), "after a fragment, too");
	qt_check(damaged(0x00800000 | 63, 1062), "after one that is a byte too short, too");
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.rx_errors == 7, "%u damaged frames", info.rx_errors);
	qt_check(reg(TX_MODE) == (MARK | TX_MODE_ABORTED), "all of it without a reset");

	mark();
	nic_frame(f, mac0, nic_peer, NIC_MAX, 1070);
	qt_send_frame("wire", f, 2045);
	qt_check(was_reset() && passes(1072), "a frame of 2049 bytes: reset, frames pass");
}

/* The model aborts no frames. */
static void aborted(void)
{
	udi_nic_info_cb_t info;
	uint8_t f[NIC_MAX], got[2048];

	if (!ready())
		return;
	settle();
	qt_nic_info(0, &info, true);
	mark();
	qt_hold_interrupts(true);
	qt_check(nic_out("wire", mac0, 100, 1), "a frame goes to channel 0");
	inject(INT_STA, INT_ABORT(0) | INT_TX(0), 2);
	qt_hold_interrupts(false);
	settle();
	qt_check(!qt_nic_info(0, &info, true) && !qt_injections_left() && info.tx_errors == 1 && !info.tx_packets,
		 "it is aborted and has ended");
	qt_check(passes(2) && reg(TX_MODE) == (MARK | TX_MODE_ABORTED), "frames pass without a reset");

	/* This one never ends. It must not be sent again for ever. */
	settle();
	qt_nic_info(0, &info, true);
	qt_hold_interrupts(true);
	qt_check(nic_out("wire", mac0, 100, 4), "a frame goes to channel 0");
	set_reg(INT_STA, INT_TX(0));
	inject(INT_STA, INT_ABORT(0), 1);
	qt_check(QT_WAIT(!qt_injections_left(), 2000), "it is aborted and does not end");
	qt_hold_interrupts(false);
	nic_frame(f, nic_peer, mac0, 300, 5);
	mk_nic_tx(0, f, 300);
	qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 300 && !memcmp(got, f, 300),
		 "channel 1 still sends");
	qt_check(QT_WAIT(reg(TX_MODE) == TX_MODE_ABORTED, 6000) && !qt_available("wire"),
		 "reset, and the frame is not sent again");
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.tx_errors == 1 && info.tx_packets == 1,
		 "%u aborted, %u sent", info.tx_errors, info.tx_packets);
	qt_check(passes(6), "frames pass");
}

/* ---- bind ------------------------------------------------------------------------ */

static void binding(void)
{
	static const struct qt_attr none;
	const struct qt_attr mac = bind_emac.attrs[0];
	uint8_t got[6];

	if (!ready())
		return;
	qt_check(passes(1100), "with the PHY's address, frames pass");
	qt_unbind(DRIVER);
	bind_emac.attrs[1].value = 2;
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "the driver does not bind if there is no PHY at the address");
	bind_emac.attrs[1] = none;
	qt_check(again(1110), "it finds the PHY by itself");
	qt_unbind(DRIVER);

	inject(MII_READ, 0xffff, 32);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "no PHY anywhere");
	inject(MII_IND, MII_IND_BUSY, 20 * 101);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "a management port that is always busy");
	inject(MII_IND, MII_IND_BUSY, 25);
	qt_check(again(1120) && !qt_injections_left(), "one that is busy for a while");
	qt_unbind(DRIVER);

	/* The model reads these registers as 0. */
	bind_emac.attrs[0] = none;
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "no station address");
	inject(MAC_A1, 0xffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "all ones is none, either");
	firmware_address();
	qt_rescan();
	qt_check(qt_bound(DRIVER) && QT_WAIT(mk_nic_count() > 0 && !mk_nic_mac(0, got), 20000) &&
		 !memcmp(got, "\x52\x54\x01\x12\x34\x99", 6), "the address that firmware has set");
	qt_unbind(DRIVER);
	bind_emac.attrs[0] = mac;

	/* What firmware left running must not disturb. It has received frames
	 * for anyone, and the interrupt is asserted. */
	set_reg(EMAC_CTL, CTL_TX | CTL_RX);
	set_reg(INT_CTL, INT_ALL);
	nic_send("wire", nic_peer, 300, 1130);
	nic_send("wire", mac0, 300, 1131);
	qt_check(QT_WAIT(reg(RX_COUNT) == 2, 1000) && (reg(INT_STA) & INT_RX), "firmware leaves two frames");
	qt_rescan();
	settle();
	qt_check(nic_ready(mac0) && passes(1132), "bound after it, the next frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* ---- cases ------------------------------------------------------------------------ */

#define CASE(n, b, d, f, ...)								\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(&(d)), .links = { "wire" },	\
	  .args = QT_LIST("-nic", "socket,id=wire,fd={link:wire}," MAC __VA_ARGS__), .run = (f)

const struct qt_case qt_cases[] = {
	CASE("cubieboard", cubieboard, emac, ethernet) },
	/* This board also has the R40's GMAC, so name the NIC. */
	CASE("bpim2u", bpim2u, emac, ethernet, ",model=emac") },
	CASE("control", cubieboard, emac, control) },
	CASE("link", cubieboard, emac, link_changes) },
	CASE("registers", cubieboard, bind_emac, registers, "", "-trace", "memory_region_ops_write"),
	  .guest_errors = "they are the trace of writes to registers, which written() reads" },
	CASE("recovery", cubieboard, emac, recovery) },
	CASE("frames", cubieboard, emac, frames) },
	CASE("aborted", cubieboard, emac, aborted) },
	CASE("bind", cubieboard, bind_emac, binding) },
	{0}
};
