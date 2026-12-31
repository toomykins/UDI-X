/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_lan9118 against the LAN9118 of ten boards, with the test at the other end
 * of the wire. */
#include <udi.h>
#include "boards.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "lan9118_hw.h"

#define DRIVER	"udi_lan9118"
#define WIRE	"-nic", "socket,id=wire,fd={link:wire},mac=52:54:00:12:34:56,model=lan9118"

static const uint8_t mac0[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* The model carries out a MAC command at once. */
static uint32_t mac_reg(unsigned number)
{
	set_reg(MAC_CMD, MAC_BUSY | MAC_READ | number);
	return reg(MAC_DATA);
}

static void set_mac_reg(unsigned number, uint32_t value)
{
	set_reg(MAC_DATA, value);
	set_reg(MAC_CMD, MAC_BUSY | number);
}

/* The driver's next reads of a register return this value. */
static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject(qt_case->devices[0]->name, 0, offset, value, count);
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
	qt_check(!(mac_reg(MAC_CR) & (CR_RXEN | CR_TXEN)) && !(reg(TX_CFG) & TX_CFG_ON),
		 "receiver and transmitter are off");
	qt_check(!reg(INT_EN) && !(reg(IRQ_CFG) & IRQ_EN), "every interrupt is off");
	qt_check(mac_reg(MAC_ADDRL) == 0x12005452 && (mac_reg(MAC_ADDRH) & 0xffff) == 0x5634,
		 "the station address is the first one");
}

/* ---- every board ------------------------------------------------------------ */

static void ethernet(void)
{
	unsigned long interrupts;

	if (!ready())
		return;
	interrupts = qt_interrupts(NULL);
	nic_exchange("wire", mac0, 0);
	interrupts = qt_interrupts(NULL) - interrupts;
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
	settle();			/* the filter follows the acknowledgement */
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
	/* The hash is the start of the CRC-32: 31, 62, 15 and 62 again. */
	static const uint8_t multi[4][6] = {
		{ 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, { 0x33, 0x33, 0x00, 0x00, 0x00, 0x01 },
		{ 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb }, { 0x01, 0x00, 0x5e, 0x00, 0x00, 0xce },
	};
	static const uint8_t other[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };
	uint8_t data[12];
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
	qt_check(mac_reg(MAC_HASHL) == 0x80000000 && mac_reg(MAC_HASHH) == 0x40000000, "hash registers %08x %08x",
		 mac_reg(MAC_HASHH), mac_reg(MAC_HASHL));
	qt_check(!arrives(multi[2], mac0) && !arrives(other, mac0), "others do not");
	qt_check(arrives(multi[3], mac0), "one with the same hash does");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_DEL_MULTI, data, 12, 1) && !arrives(multi[0], mac0) &&
		 arrives(multi[1], mac0), "without the first, only the second arrives");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_ON, NULL, 0, 0) && arrives(multi[2], mac0) &&
		 !arrives(other, mac0), "all multicasts arrive");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_OFF, NULL, 0, 0) && !arrives(multi[2], mac0), "and no more");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_PROMISC_ON, NULL, 0, 0) && arrives(other, mac0) &&
		 arrives(multi[2], mac0), "everything arrives");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_PROMISC_OFF, NULL, 0, 0) && !arrives(other, mac0), "and no more");

	memcpy(data, other, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) && !arrives(mac0, other),
		 "another station address");
	memset(data, 0, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_GET_CURR_MAC, data, 6, 0) && !memcmp(data, other, 6), "it is read back");
	/* The reset loads the first address from the EEPROM. */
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
	qt_check(mac_reg(MAC_CR) & CR_FDPX, "the MAC is set to it");
	for (i = 0; i < 5; i++)
		sent += nic_out("wire", mac0, 100, 200 + i);
	nic_send("wire", mac0, 100, 210);
	nic_in(mac0, 100, 210, 0);
	/* The model has neither errors nor this counter. */
	inject(RX_DROP, 7, 1);
	QT_WAIT(!qt_injections_left(), 2000);
	inject(RX_STATUS, (300 + 4) << 16 | RXS_ERROR | 2, 1);
	nic_send("wire", mac0, 300, 211);
	nic_send("wire", mac0, 100, 212);
	qt_check(nic_in(mac0, 100, 212, 0) && !qt_injections_left(), "a damaged frame does not arrive, the next does");
	settle();
	qt_check(!qt_nic_info(0, &info, false) && sent == 5 && info.tx_packets == 5 && info.rx_packets == 2 &&
		 info.rx_overrun == 7 && info.rx_errors == 1 && !info.tx_errors && !info.tx_discards,
		 "counters: %u out, %u in, %u lost, %u damaged", info.tx_packets, info.rx_packets, info.rx_overrun,
		 info.rx_errors);

	for (i = 0; i < 10; i++) {
		uint8_t f[NIC_MAX];

		nic_frame(f, nic_peer, mac0, 1000, 300 + i);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", mac0, 1000, 320 + i);
		if (qt_nic_disable(0) || !QT_WAIT(!(mac_reg(MAC_CR) & CR_RXEN), 100) || qt_nic_enable(0))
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

	/* All seven reads of the MAC's data register in one look return 0x2c. As
	 * MAC_CR this is on, as BMSR it is a link, and as ANLPAR it offers 10
	 * Mbit/s, half duplex, only. The next look changes it back. */
	inject(MAC_DATA, BMSR_LINK | BMSR_ANEGDONE | CR_TXEN, 7);
	qt_check(QT_WAIT(!qt_injections_left() && !(mac_reg(MAC_CR) & CR_FDPX), 2000), "10 Mbit/s, half duplex");
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 10 && !info.is_full_duplex, "it is reported");
	qt_check(mac_reg(MAC_CR) & CR_RCVOWN, "the MAC does not receive its own frames");
	qt_check(passes(610), "frames pass");
	qt_check(QT_WAIT(mac_reg(MAC_CR) & CR_FDPX, 2000) && !(mac_reg(MAC_CR) & CR_RCVOWN) && passes(620),
		 "and at 100 Mbit/s, full duplex, again");
}

/* ---- errors --------------------------------------------------------------------- */

/* The driver never writes this value, and its reset replaces it. */
#define MARK	0x12000000u

static void mark(void)
{
	qt_run(1100000);
	set_reg(FIFO_INT, MARK);
}

static bool was_reset(void) { return QT_WAIT(reg(FIFO_INT) == FIFO_INT_VALUE, 100); }

/* Ten frames, of which each arrives, in order. After a reset the driver sends
 * those again whose status it has not seen. */
static unsigned ten_out(unsigned number, unsigned ms, unsigned *twice)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, good = 0;
	size_t n;

	for (i = 0; i < 10; i++) {
		nic_frame(f, nic_peer, mac0, 800 + i, number + i);
		mk_nic_tx(0, f, 800 + i);
	}
	*twice = 0;
	while (good < 10) {
		n = qt_receive_frame("wire", got, sizeof got, ms);
		nic_frame(f, nic_peer, mac0, 800 + good, number + good);
		if (n != 800 + good || memcmp(got, f, n)) {
			nic_frame(f, nic_peer, mac0, 800, number);
			if (n != 800 || memcmp(got, f, n))
				return good;
			good = 0;
			++*twice;
		}
		good++;
	}
	return qt_receive_frame("wire", got, sizeof got, 100) ? 0 : good;
}

static void recovery(void)
{
	unsigned i, k, good, twice;

	if (!ready())
		return;
	mark();
	qt_check(passes(690) && reg(FIFO_INT) == MARK, "no reset without an error");

	/* The model itself reports this one: a read from the empty FIFO. */
	mark();
	reg(RX_DATA);
	qt_check(was_reset() && passes(692), "an underrun of the receive FIFO: reset, frames pass");

	mark();
	inject(INT_STS, INT_TXE | INT_RSFL, 1);
	nic_send("wire", mac0, 400, 700);
	qt_check(was_reset() && !qt_injections_left(), "a transmitter error: reset");
	drain();
	qt_check(passes(702), "frames pass");

	mark();
	inject(RX_STATUS, 1500u << 16, 1);
	nic_send("wire", mac0, 400, 710);
	qt_check(was_reset() && !qt_injections_left(), "a frame longer than what the FIFO has: reset");
	drain();
	qt_check(passes(712), "frames pass");

	mark();
	inject(TX_STATUS, 0x7fff0000, 1);
	nic_out("wire", mac0, 400, 720);
	qt_check(was_reset() && !qt_injections_left(), "the status of an unknown frame: reset");
	drain();
	qt_check(passes(722), "frames pass");

	/* Someone else switches the MAC off. */
	mark();
	set_mac_reg(MAC_CR, 0);
	qt_check(QT_WAIT((mac_reg(MAC_CR) & (CR_RXEN | CR_TXEN)) == (CR_RXEN | CR_TXEN), 2500) && was_reset(),
		 "a MAC that is off is started again");
	qt_check(passes(760), "frames pass");

	/* No status comes for a while. */
	mark();
	inject(TX_FIFO_INF, 0x1200, 60);
	good = ten_out(770, 6000, &twice);
	qt_check(good == 10 && was_reset(), "a stuck transmitter: %u of 10 frames follow in order", good);
	qt_log("the first ones again %u times", twice);
	QT_WAIT(!qt_injections_left(), 20000);
	drain();
	qt_check(passes(780), "frames pass");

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

	/* A reset that never ends: 20 polls in each of 101 ms. */
	qt_check(!qt_nic_disable(0), "disable");
	inject(HW_CFG, HW_CFG_SRST_TO, 20 * 101);
	qt_check(qt_nic_enable(0) == UDI_STAT_HW_PROBLEM && !qt_injections_left(),
		 "enable fails if the reset does not end");
	qt_run(1100000);
	qt_check(!qt_nic_enable(0) && QT_WAIT(mk_nic_link(0) == 1, 3000), "and then succeeds");
	drain();
	qt_check(passes(805), "frames pass");

	for (i = 0; i < 100; i++)
		nic_send("wire", mac0, 1500, 810 + i);
	ten_out(910, 1000, &twice);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0), "a reset, with frames that nobody has taken");
	drain();
	qt_check(passes(920), "frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* A transmit error, of the first frame after a bind, whose tag is 0. */
static void transmit_error(void)
{
	udi_nic_info_cb_t info;

	if (!ready())
		return;
	inject(TX_STATUS, TXS_ERROR | 3 << TXS_COLL_SHIFT, 1);
	nic_out("wire", mac0, 100, 1);
	settle();
	qt_check(!qt_nic_info(0, &info, false) && !qt_injections_left() && info.tx_errors == 1 &&
		 info.collisions == 3 && !info.tx_packets, "%u frame with an error after %u collisions",
		 info.tx_errors, info.collisions);
	qt_check(passes(2), "frames pass");
}

/* Frames that are longer than the driver takes, with good statuses. */
static void oversize(void)
{
	uint8_t f[2000], got[2048];
	unsigned i, good = 0;
	udi_nic_info_cb_t info;
	int n;

	if (!ready())
		return;
	for (i = 0; i < 3; i++) {
		nic_frame(f, mac0, nic_peer, NIC_MAX, 1000 + i);
		memset(f + NIC_MAX, 0xa5, sizeof f - NIC_MAX);
		qt_send_frame("wire", f, i ? sizeof f : 1519);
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
	qt_check(qt_interrupts(NULL) >= 4, "%lu interrupts", qt_interrupts(NULL));
	settle();
}

/* ---- bind ------------------------------------------------------------------------ */

/* The case changes its attributes. */
static struct qt_device bind_eth = LAN9118(0x4e000000, 15, 4, "smsc,lan9118");

static void binding(void)
{
	if (!ready())
		return;
	qt_unbind(DRIVER);
	bind_eth.attrs[0].value = 1;
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "the driver does not bind to a chip on an 8-bit bus");
	bind_eth.attrs[0].value = 4;
	bind_eth.attrs[3] = (struct qt_attr)QT_U32("plat_reg_shift", 1);
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "nor to shifted registers");
	bind_eth.attrs[3].value = 0;
	set_mac_reg(MAC_ADDRL, 0xffffffff);
	set_mac_reg(MAC_ADDRH, 0xffff);
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "nor without a station address");
	set_mac_reg(MAC_ADDRL, 0x12005452);
	set_mac_reg(MAC_ADDRH, 0x5634);

	inject(ID_REV, 0x92500000, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to another chip");
	inject(BYTE_TEST, 0x43218765, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to one whose bytes are in another order");
	inject(BYTE_TEST, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to nothing");
	/* This one cannot read its address, so its unbind must not write one. */
	inject(MAC_CMD, MAC_BUSY, 20 * 101);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to one whose MAC does not answer");
	qt_check(mac_reg(MAC_ADDRL) == 0x12005452 && (mac_reg(MAC_ADDRH) & 0xffff) == 0x5634,
		 "which keeps its station address");
	inject(PMT_CTRL, 0, 2 * 20 * 101);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to one that does not wake up");

	/* 20 polls in each of 101 ms, then the driver wakes the chip. */
	inject(PMT_CTRL, 0, 20 * 101 + 5);
	qt_check(again(1100) && !qt_injections_left(), "it wakes one that sleeps, frames pass");

	/* These IDs also need PHY register 17, which the model ignores. */
	qt_unbind(DRIVER);
	inject(ID_REV, 0x92200000, 1);
	qt_check(again(1110) && !qt_injections_left(), "as a LAN9220, frames pass");

	/* What firmware left running must not disturb. It has received frames
	 * for anyone, and the interrupt is asserted. */
	qt_unbind(DRIVER);
	set_reg(INT_EN, INT_ALL);
	set_reg(FIFO_INT, 0);
	set_reg(TX_CFG, TX_CFG_ON);
	set_mac_reg(MAC_CR, CR_PRMS | CR_RXEN | CR_TXEN);
	nic_send("wire", nic_peer, 300, 1120);
	nic_send("wire", mac0, 300, 1121);
	qt_check(QT_WAIT(reg(RX_FIFO_INF) >> 16 == 2, 1000), "firmware leaves two frames");
	set_reg(IRQ_CFG, reg(IRQ_CFG) | IRQ_EN);
	qt_rescan();
	settle();
	qt_check(nic_ready(mac0) && passes(1122), "bound after it, the next frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* ---- cases ------------------------------------------------------------------------ */

#define CASE(n, b, d, f)								\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(&(d)), .links = { "wire" },	\
	  .args = QT_LIST(WIRE), .run = (f) }

const struct qt_case qt_cases[] = {
	CASE("vexpress-a9", vexpress_a9, vexpress_a9_eth, ethernet),
	CASE("vexpress-a15", vexpress_a15, vexpress_a15_eth, ethernet),
	CASE("realview-pb-a8", realview_pb_a8, realview_eth, ethernet),
	CASE("realview-pbx-a9", realview_pbx_a9, realview_eth, ethernet),
	CASE("kzm", kzm, kzm_eth, ethernet),
	CASE("smdkc210", smdkc210, smdkc210_eth, ethernet),
	CASE("smdkc210-32", smdkc210, smdkc210_eth32, ethernet),
	CASE("mps2-an385", mps2_an385, mps2_eth, ethernet),
	CASE("mps2-an386", mps2_an386, mps2_eth, ethernet),
	CASE("mps2-an500", mps2_an500, an500_eth, ethernet),
	CASE("mps2-an511", mps2_an511, an511_eth, ethernet),
	CASE("control", vexpress_a9, vexpress_a9_eth, control),
	CASE("control-smdkc210", smdkc210, smdkc210_eth, control),
	CASE("link", vexpress_a9, vexpress_a9_eth, link_changes),
	CASE("recovery", vexpress_a9, vexpress_a9_eth, recovery),
	CASE("transmit-error", vexpress_a9, vexpress_a9_eth, transmit_error),
	CASE("oversize", vexpress_a9, vexpress_a9_eth, oversize),
	{ .name = "bind", .board = &vexpress_a9, .devices = QT_DEVICES(&bind_eth), .links = { "wire" },
	  .args = QT_LIST(WIRE), .run = binding,
	  .guest_errors = "the model does not know that a write to BYTE_TEST wakes the chip" },
	{0}
};
