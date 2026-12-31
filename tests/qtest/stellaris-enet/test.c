/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_stellaris_enet against stellaris_enet of lm3s6965evb, with the test at the
 * other end of the wire. */
#include <udi.h>
#include "boards/lm3s6965evb.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "stellaris_enet_hw.h"
#include "phy.h"

#define DRIVER	"udi_stellaris_enet"
#define ENET	0x40048000u		/* interrupt 42 */
#define USER	0x400fe1e0u
#define RCGC2	0x400fe108u
#define MAC	"mac=52:54:00:12:34:56"

static const uint8_t mac0[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };

static struct qt_device enet = {
	.name = "enet", .compatible = { "ti,lm3s6965-enet" },
	.regs = { { .base = ENET, .size = 0x1000, .widths = 4, .extra = phy_extra },
		  { .base = USER, .size = 8, .widths = 4 } },
	.irqs = { QT_LINE(42) }, .attrs = { QT_U32("plat_clock_frequency", 50000000) },
};

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(ENET + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t value) { qt_write(ENET + offset, 4, QT_LITTLE, value); }

/* Firmware switches the clocks of MAC and PHY on. */
static void clocks(void)
{
	qt_write(RCGC2, 4, QT_LITTLE, 0x50000000);
	phy_plug(true, DIAG_DPLX | DIAG_RATE);
}
static void clocks_without_phy(void)
{
	clocks();
	phy.absent = true;
}

/* The driver's next reads of a register return this value. */
static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject("enet", 0, offset, value, count);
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
	qt_check(!(reg(MAC_RCTL) & RCTL_RXEN) && !(reg(MAC_TCTL) & TCTL_TXEN) && !reg(MAC_IM),
		 "transmitter, receiver and every interrupt are off");
}

/* ---- the data path ------------------------------------------------------------ */

static void ethernet(void)
{
	unsigned long interrupts;

	if (!ready())
		return;
	qt_check(reg(MAC_RCTL) == (RCTL_RXEN | RCTL_BADCRC) && reg(MAC_MDV) == 9 && reg(MAC_THR) == THR_OFF &&
		 reg(MAC_TCTL) == (TCTL_TXEN | TCTL_PADEN | TCTL_CRC | TCTL_DUPLEX), "the MAC is set up");
	interrupts = qt_interrupts("enet");
	nic_exchange("wire", mac0, 0);
	interrupts = qt_interrupts("enet") - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac0, 0);
	settle();
	qt_check(phy.masked == qt_interrupts("enet"), "each of %lu interrupts switched them off at once",
		 qt_interrupts("enet"));
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
	qt_check(again(8000), "bound again, frames pass");
}

/* The controller as QEMU has it, without a PHY. */
static void model(void)
{
	udi_nic_info_cb_t info;

	ethernet();
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.link_is_active && info.link_mbps == 100,
		 "without a PHY the link counts as up");
	qt_run(3000000);
	qt_check(mk_nic_link(0) == 1 && passes(8010), "and stays so");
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
	qt_check(!(reg(MAC_RCTL) & RCTL_AMUL), "nor does the MAC look for one");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_ON, NULL, 0, 0) && arrives(multi[2], mac0) &&
		 !arrives(other, mac0), "all multicasts arrive");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_ALLMULTI_OFF, NULL, 0, 0) && !arrives(multi[2], mac0), "and no more");
	qt_check(!(reg(MAC_RCTL) & RCTL_PRMS) && !qt_nic_ctrl(0, UDI_NIC_PROMISC_ON, NULL, 0, 0) &&
		 arrives(other, mac0) && arrives(multi[2], mac0) && (reg(MAC_RCTL) & RCTL_PRMS), "everything arrives");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_PROMISC_OFF, NULL, 0, 0) && !arrives(other, mac0) &&
		 reg(MAC_RCTL) == (RCTL_RXEN | RCTL_BADCRC), "and no more");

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
		if (qt_nic_disable(0) || !QT_WAIT(!((reg(MAC_RCTL) & RCTL_RXEN) || (reg(MAC_TCTL) & TCTL_TXEN)), 100) || qt_nic_enable(0))
			break;
	}
	qt_check(i == 10 && QT_WAIT(mk_nic_link(0) == 1, 3000), "disabled and enabled 10 times, with work");
	drain();
	qt_check(passes(400), "frames pass");
}

/* ---- the link ----------------------------------------------------------------- */

static void link_changes(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t info;
	unsigned i, good = 0;

	if (!ready())
		return;
	phy_plug(false, 0);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000) && !qt_nic_info(0, &info, false) && !info.link_is_active &&
		 !info.link_mbps, "the link goes down");
	for (i = 0; i < 12; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		mk_nic_tx(0, f, 600);
	}
	qt_run(5000000);
	qt_check(!qt_available("wire"), "12 frames wait");
	if (!qt_fault("no-link"))
		phy_plug(true, DIAG_DPLX | DIAG_RATE);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 4000), "the link comes up");
	for (i = 0; i < 12; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		good += qt_receive_frame("wire", got, sizeof got, 100) == 600 && !memcmp(got, f, 600);
	}
	qt_check(good == 12, "%u of them follow, in order", good);
	qt_check(passes(600) && reg(MAC_TCTL) == (TCTL_TXEN | TCTL_PADEN | TCTL_CRC | TCTL_DUPLEX), "frames pass");

	phy_plug(true, 0);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000) && QT_WAIT(mk_nic_link(0) == 1, 4000), "another partner");
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 10 && !info.is_full_duplex &&
		 reg(MAC_TCTL) == (TCTL_TXEN | TCTL_PADEN | TCTL_CRC), "10 Mbit/s, half duplex");
	qt_check(passes(610), "frames pass");
	phy.agreed = DIAG_DPLX | DIAG_RATE;
	qt_run(1100000);
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 100 && info.is_full_duplex &&
		 (reg(MAC_TCTL) & TCTL_DUPLEX), "100 Mbit/s, full duplex, again");
	qt_check(phy.writes == 3 && !phy.bad, "the PHY was told to negotiate, once, and asked for what it has");
}

/* ---- errors --------------------------------------------------------------------- */

/* The driver writes MAC_THR only when it starts the MAC. The mark still keeps
 * the MAC from sending early. */
#define MARK	(THR_OFF | 0x100u)

static void mark(void)
{
	qt_run(1100000);		/* one restart in a second */
	set_reg(MAC_THR, MARK);
}

static bool was_reset(void) { return QT_WAIT(reg(MAC_THR) == THR_OFF, 100); }

/* Have a frame in the FIFO that the driver has not seen, and take the first
 * words. It ends with fewer words than its header says. */
static void take_words(const uint8_t *frame, unsigned size, unsigned words)
{
	qt_hold_interrupts(true);
	qt_send_frame("wire", frame, size);
	qt_check(QT_WAIT(reg(MAC_NP) == 1, 100), "a frame waits in the FIFO");
	while (words--)
		reg(MAC_DATA);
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
	qt_check(passes(690) && reg(MAC_THR) == MARK, "no restart without an error");

	/* The words after the header are 0, so no length. */
	mark();
	nic_frame(f, mac0, nic_peer, 400, 700);
	memset(f + 14, 0, 386);
	take_words(f, 400, qt_fault("in-step") ? 0 : 5);
	qt_hold_interrupts(false);
	qt_check(was_reset(), "a FIFO out of step: restart");
	qt_check(passes(702), "the frame is lost, the next pass");

	mark();
	inject(MAC_DATA, 2049, 1);
	nic_send("wire", mac0, 400, 710);
	qt_check(was_reset() && !qt_injections_left(), "an impossible length: restart");
	qt_check(passes(712), "frames pass");

	/* The second in a second has to wait, and so has the third after it. */
	begin = qt_now();
	for (i = good = 0; i < 3; i++) {
		set_reg(MAC_THR, MARK);
		inject(MAC_DATA, 0, 1);
		nic_send("wire", mac0, 400, 720 + i);
		good += QT_WAIT(reg(MAC_THR) == THR_OFF, 1500) && !qt_injections_left();
	}
	begin = (qt_now() - begin) / 1000000;
	qt_check(good == 3 && begin >= 1000, "three more in a row: %u restarts in %lu ms", good,
		 (unsigned long)begin);
	qt_check(passes(730), "frames pass");

	mark();
	set_reg(MAC_RCTL, 0);
	qt_check(QT_WAIT(reg(MAC_RCTL) & RCTL_RXEN, 2500) && was_reset(), "a receiver that someone has switched off");
	qt_check(passes(760), "frames pass");
	mark();
	set_reg(MAC_TCTL, 0);
	qt_check(QT_WAIT(reg(MAC_TCTL) & TCTL_TXEN, 2500) && was_reset(), "a transmitter, too");
	qt_check(passes(765), "frames pass");

	/* Nobody learns that the first frame was sent. So the FIFO stays in use,
	 * four more frames wait, and all five follow a restart. */
	mark();
	qt_hold_interrupts(true);
	nic_frame(f, nic_peer, mac0, 800, 770);
	mk_nic_tx(0, f, 800);
	qt_check(qt_receive_frame("wire", got, sizeof got, 100) == 800 && !memcmp(got, f, 800) &&
		 reg(MAC_RIS) == INT_TXEMP, "a frame is sent");
	set_reg(MAC_RIS, INT_BITS);
	qt_hold_interrupts(false);
	for (k = 1; k < 5; k++) {
		nic_frame(f, nic_peer, mac0, 800 + k, 770 + k);
		mk_nic_tx(0, f, 800 + k);
	}
	qt_run(1000);
	qt_check(!qt_available("wire"), "four frames wait");
	for (k = good = 0; k < 5; k++) {
		nic_frame(f, nic_peer, mac0, 800 + k, 770 + k);
		good += qt_receive_frame("wire", got, sizeof got, k ? 100 : 6000) == 800 + k && !memcmp(got, f, 800 + k);
	}
	qt_check(good == 5 && reg(MAC_THR) == THR_OFF, "a stuck transmitter: restart, %u of 5 frames in order", good);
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

	/* The management port stays busy: 20 polls in each of 101 ms. */
	mark();
	inject(MAC_MCTL, MCTL_START, 20 * 101);
	qt_check(QT_WAIT(!qt_injections_left(), 2000) && was_reset(), "a management port that hangs: restart");
	qt_check(passes(805), "frames pass");

	/* The FIFO is full, and QEMU keeps the rest until it was read. */
	mark();
	qt_hold_interrupts(true);
	for (i = 0; i < 100; i++)
		nic_send("wire", mac0, 1500, 810 + i);
	qt_check(QT_WAIT(reg(MAC_NP) == NP_MAX, 100), "31 frames fill the FIFO");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) && was_reset(), "a restart on request");
	qt_hold_interrupts(false);
	drain();
	qt_check(passes(920) && !qt_nic_info(0, &info, false) && !info.tx_errors && !info.rx_errors,
		 "frames pass, and no error was counted");

	/* All ones, as from a controller that is gone: first the interrupt handler
	 * reads them, then the look every second. */
	mark();
	qt_unclaimed();
	inject(MAC_RIS, 0xffffffff, 1);
	qt_check(passes(930) && !qt_injections_left() && qt_unclaimed() == 1 && reg(MAC_THR) == MARK,
		 "an interrupt with a status of all ones is not claimed");
	settle();
	qt_hold_interrupts(true);
	inject(MAC_RIS, 0xffffffff, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1200) && was_reset(), "a status of all ones: restart");
	qt_hold_interrupts(false);
	qt_check(passes(932), "frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* A frame that contains the end of another, with this length before it, that
 * goes on for so many words. */
static bool damaged(unsigned length, unsigned number)
{
	uint8_t f[NIC_MAX];
	const unsigned at = 58;			/* a word begins here in the FIFO */
	const unsigned size = at + (length + 3) / 4 * 4 - 4;
	unsigned long before = qt_interrupts("enet");

	nic_frame(f, mac0, nic_peer, size, number);
	f[at] = (uint8_t)length;
	f[at + 1] = (uint8_t)(length >> 8);
	memcpy(f + at + 2, mac0, 6);
	take_words(f, size, (2 + at) / 4);
	nic_send("wire", mac0, 333, number + 1);
	qt_hold_interrupts(false);
	return nic_in(mac0, 333, number + 1, 0) && qt_interrupts("enet") > before;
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
		qt_send_frame("wire", f, i == 2 ? 2041 : 1519 + i);
		nic_send("wire", mac0, 500, 1010 + i);
		good += nic_in(mac0, 500, 1010 + i, 0);
	}
	settle();
	qt_check(good == 3 && !qt_nic_info(0, &info, false) && info.rx_errors == 3,
		 "%u of 3 frames arrive, each after one that is too long", good);
	/* 1518 bytes without FCS: a full frame with a VLAN tag */
	nic_frame(f, mac0, nic_peer, NIC_MAX, 1030);
	memset(f + NIC_MAX, 0x5a, 4);
	qt_send_frame("wire", f, 1518);
	n = nic_take(got, sizeof got, 1000);
	qt_check(n == 1518 && !memcmp(got, f, 1518), "%d of 1518 bytes with a VLAN tag", n);
	qt_check(qt_interrupts("enet") >= 4, "%lu interrupts", qt_interrupts("enet"));
	qt_check(damaged(65, 1040), "after a frame that is a byte too short, the next arrives");
	qt_check(damaged(20, 1050), "after a fragment, too");
	settle();
	qt_check(!qt_nic_info(0, &info, true) && info.rx_errors == 5 && reg(MAC_THR) == MARK,
		 "%u damaged frames, and no restart", info.rx_errors);

	/* More than the FIFO can hold, which the model reports */
	qt_send_frame("wire", f, 2042);
	qt_check(QT_WAIT(!qt_nic_info(0, &info, false) && info.rx_overrun == 1, 100), "a frame of 2042 bytes is an overrun");
	qt_check(passes(1072) && reg(MAC_THR) == MARK, "frames pass, without a restart");

	/* What the model never reports */
	settle();
	qt_nic_info(0, &info, true);
	qt_hold_interrupts(true);
	qt_check(nic_out("wire", mac0, 100, 1080), "a frame goes out");
	set_reg(MAC_RIS, INT_BITS);
	inject(MAC_RIS, INT_TXER | INT_RXER, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 2000), "as if it had met too many collisions");
	qt_hold_interrupts(false);
	settle();
	qt_check(!qt_nic_info(0, &info, false) && info.tx_errors == 1 && !info.tx_packets && info.rx_errors == 1,
		 "it is an error, as is a received frame with a wrong FCS");
	qt_check(passes(1090) && reg(MAC_THR) == MARK, "frames pass, without a restart");
}

/* ---- bind ------------------------------------------------------------------------ */

static bool unbound(void)
{
	qt_rescan();
	return !qt_bound(DRIVER);
}

static bool bound_with(const uint8_t *want)
{
	uint8_t got[6];

	qt_rescan();
	return qt_bound(DRIVER) && QT_WAIT(mk_nic_count() > 0 && !mk_nic_mac(0, got), 20000) && !memcmp(got, want, 6);
}

static void binding(void)
{
	static const uint8_t node[6] = { 0x02, 1, 2, 3, 4, 5 }, user[6] = { 0x56, 0x34, 0x12, 0xbc, 0x9a, 0x78 };
	const struct qt_range second = enet.regs[1];

	if (!ready())
		return;
	qt_check(reg(MAC_IA0) == 0x12005452 && reg(MAC_IA1) == 0x5634, "the address of the user registers is written");
	qt_unbind(DRIVER);

	/* The model keeps the address in both places, so say other things. */
	qt_inject("enet", 1, 0, 0x00123456, 1);
	qt_inject_also("enet", 1, 4, qt_fault("other-address") ? 0x00789abd : 0x00789abc, 1);
	qt_check(bound_with(user) && !qt_injections_left(), "the first byte is the lowest");
	qt_unbind(DRIVER);
	qt_check(reg(MAC_IA0) == 0xbc123456 && reg(MAC_IA1) == 0x789a, "it stays at unbind");
	set_reg(MAC_IA0, 0x12005452);
	set_reg(MAC_IA1, 0x5634);
	qt_inject("enet", 1, 0, 0xffffffff, 1);
	qt_inject_also("enet", 1, 4, 0xffffffff, 1);
	qt_check(bound_with(mac0) && !qt_injections_left(), "never written: what firmware has left in the MAC");
	qt_unbind(DRIVER);
	enet.regs[1] = (struct qt_range){0};
	qt_check(bound_with(mac0), "without user registers, too");
	qt_unbind(DRIVER);
	inject(MAC_IA0, 0, 1);
	qt_inject_also("enet", 0, MAC_IA1, 0, 1);
	qt_check(unbound() && !qt_injections_left(), "no address: not bound");
	enet.attrs[1] = (struct qt_attr)QT_BYTES("stellaris_enet_mac_address", 0x02, 1, 2, 3, 4, 5);
	enet.regs[1] = second;
	qt_check(bound_with(node), "the address of the node comes first");
	qt_unbind(DRIVER);
	enet.attrs[1] = (struct qt_attr){0};
	set_reg(MAC_IA0, 0x12005452);
	set_reg(MAC_IA1, 0x5634);

	inject(MAC_IM, 0xffffffff, 1);
	qt_check(unbound() && !qt_injections_left(), "nothing at the address: not bound");
	inject(MAC_MCTL, MCTL_START, 20 * 101);
	qt_check(unbound() && !qt_injections_left(), "a management port that is always busy: not bound");
	check_off();
	inject(MAC_MCTL, MCTL_START, 25);
	enet.attrs[0].value = 8000000;
	qt_check(again(1120) && !qt_injections_left() && reg(MAC_MDV) == 1, "busy for a while, and a clock of 8 MHz");
	qt_unbind(DRIVER);
	enet.attrs[0].value = 5000001;
	qt_check(again(1122) && reg(MAC_MDV) == 1, "just above 5 MHz");
	qt_unbind(DRIVER);
	enet.attrs[0] = (struct qt_attr){0};
	qt_check(again(1124) && reg(MAC_MDV) == 9, "without a clock the fastest is assumed");
	qt_unbind(DRIVER);

	enet.irqs[0].kind = QT_IRQ_NONE;
	qt_check(unbound(), "no interrupt: not bound");
	enet.irqs[0] = (struct qt_irq)QT_LINE(42);

	/* What firmware left running must not disturb. It has received frames
	 * for anyone, and the interrupt is asserted. */
	set_reg(MAC_RCTL, RCTL_RXEN);
	set_reg(MAC_IM, INT_BITS);
	nic_send("wire", nic_peer, 300, 1130);
	nic_send("wire", mac0, 300, 1131);
	set_reg(MAC_DATA, 100);				/* half a frame to send */
	set_reg(MAC_DATA, 0);
	qt_check(QT_WAIT(reg(MAC_NP) == 2, 1000) && (reg(MAC_RIS) & INT_RX), "firmware leaves two frames");
	qt_rescan();
	settle();
	qt_check(nic_ready(mac0) && passes(1132), "bound after it, the next frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
	qt_check(!phy.bad, "nobody asked the PHY for what it does not have");
}

/* ---- cases ------------------------------------------------------------------------ */

static const struct qt_board board = {
	.name = "lm3s6965evb", .qemu = "arm", .machine = "lm3s6965evb",
	.intercept = { .path = "/machine/unattached/device[1]" }, .setup = clocks,
};
static const struct qt_board board_without_phy = {
	.name = "lm3s6965evb", .qemu = "arm", .machine = "lm3s6965evb",
	.intercept = { .path = "/machine/unattached/device[1]" }, .setup = clocks_without_phy,
};

#define CASE(n, b, f)									\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(&enet), .links = { "wire" },	\
	  .args = QT_LIST("-nic", "socket,id=wire,fd={link:wire}," MAC), .run = (f) }

const struct qt_case qt_cases[] = {
	CASE("model", board_without_phy, model),
	CASE("phy", board, ethernet),
	CASE("control", board, control),
	CASE("link", board, link_changes),
	CASE("recovery", board, recovery),
	CASE("frames", board, frames),
	CASE("bind", board, binding),
	{0}
};
