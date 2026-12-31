/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_cadence_gem against the GEMs of five boards, with the test at the other
 * end of each wire. */
#include <udi.h>
#include "boards.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "gem_hw.h"

#define DRIVER	"udi_cadence_gem"

#define IMR	0x030		/* a bit is set if the interrupt is off */
#define ALL_INTS 0x7ffffffu
#define Q1_IER	0x600
#define Q1_IMR	0x640
#define Q1_INTS	0xce6		/* those that a further queue has */

static const uint8_t mac0[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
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
	qt_check(!(reg(NWCTRL) & (NWCTRL_RXEN | NWCTRL_TXEN)), "receiver and transmitter are off");
	qt_check((reg(IMR) & ALL_INTS) == ALL_INTS && !reg(ISR), "every interrupt is off, and none is pending");
}

/* ---- every board ------------------------------------------------------------ */

static void ethernet(void)
{
	unsigned long interrupts;

	if (!ready())
		return;
	interrupts = qt_interrupts(qt_case->devices[0]->name);
	nic_exchange("wire", mac0, 0);
	interrupts = qt_interrupts(qt_case->devices[0]->name) - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac0, 0);
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
	qt_check(again(8000), "bound again, frames pass");
}

/* All GEMs of a board at the same time, each with its own wire and address. */
static void together(void)
{
	static const char *const wires[] = { "wire", "wire1", "wire2", "wire3" };
	uint8_t f[NIC_MAX], got[2048], mac[6];
	unsigned count = 0, i, k, in, out;
	unsigned long interrupts;
	int nic[4], n, r;

	while (qt_case->devices[count])
		count++;
	if (!qt_check(qt_bound(DRIVER) == count, "%u drivers are bound", count) ||
	    !qt_check(QT_WAIT(mk_nic_count() == (int)count, 1000), "%u interfaces", count))
		return;
	for (i = 0; i < count; i++) {
		memcpy(mac, mac0, 6);
		mac[5] += i;
		for (nic[i] = (int)count - 1; nic[i] >= 0; nic[i]--)
			if (!mk_nic_mac(nic[i], got) && !memcmp(got, mac, 6))
				break;
		qt_check(nic[i] >= 0 && QT_WAIT(mk_nic_link(nic[i]) == 1, 5000), "%s has its address and link",
			 qt_case->devices[i]->name);
	}
	/* Everything is on its way before the first frame is taken. */
	for (i = 0; i < count; i++)
		for (k = 0; k < 10; k++) {
			memcpy(mac, mac0, 6);
			mac[5] += i;
			nic_send(wires[i], mac, 300 + k, 100 * i + k);
			nic_frame(f, nic_peer, mac, 900 + k, 100 * i + 50 + k);
			QT_WAIT((r = mk_nic_tx(nic[i], f, 900 + k)) != -1, 100);
			if (r)
				qt_check(false, "%s sends a frame", qt_case->devices[i]->name);
		}
	for (i = 0; i < count; i++) {
		memcpy(mac, mac0, 6);
		mac[5] += i;
		for (k = in = out = 0; k < 10; k++) {
			nic_frame(f, mac, nic_peer, 300 + k, 100 * i + k);
			n = 0;
			QT_WAIT((n = mk_nic_rx(nic[i], got, sizeof got)) != 0, 100);
			in += n == (int)(300 + k) && !memcmp(got, f, 300 + k);
			nic_frame(f, nic_peer, mac, 900 + k, 100 * i + 50 + k);
			r = (int)qt_receive_frame(wires[i], got, sizeof got, 100);
			out += r == (int)(900 + k) && !memcmp(got, f, 900 + k);
		}
		interrupts = qt_interrupts(qt_case->devices[i]->name);
		qt_check(in == 10 && out == 10 && interrupts, "%s: %u of 10 frames in, %u of 10 out, %lu interrupts",
			 qt_case->devices[i]->name, in, out, interrupts);
	}
	settle();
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
	/* The hash is the exclusive or of the address in groups of 6 bits. The
	 * first two have the hashes 0 and 63, the third 1 and the last 63. */
	static const uint8_t multi[4][6] = {
		{ 0x01, 0x00, 0x00, 0x00, 0x00, 0x04 }, { 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00 },
		{ 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 }, { 0x33, 0x03, 0x00, 0x00, 0x00, 0x00 },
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
	qt_check(reg(HASHLO) == 1 && reg(HASHHI) == 0x80000000, "hash registers %08x %08x", reg(HASHHI),
		 reg(HASHLO));
	qt_check(arrives(multi[0], mac0) && arrives(multi[1], mac0), "both arrive");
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
	memset(data, 0, 6);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_GET_FACT_MAC, data, 6, 0) && !memcmp(data, mac0, 6), "so is the first");
	qt_check(!qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) && !arrives(other, mac0), "which is set again");
	memcpy(data, multi[0], 6);
	qt_check(qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 6, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, UDI_NIC_SET_CURR_MAC, data, 5, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, UDI_NIC_ADD_MULTI, data, 6, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 qt_nic_ctrl(0, 99, NULL, 0, 0) == UDI_STAT_NOT_SUPPORTED, "four bad requests are refused");
	qt_check(passes(100), "and change nothing");

	qt_check(!qt_nic_info(0, &info, true) && info.interface_is_active && info.link_is_active &&
		 info.is_full_duplex && info.link_mbps == 1000, "link of 1000 Mbit/s, full duplex");
	qt_check((reg(NWCFG) & (NWCFG_1000 | NWCFG_FD)) == (NWCFG_1000 | NWCFG_FD), "the MAC is set to it");
	for (i = 0; i < 5; i++)
		sent += nic_out("wire", mac0, 100, 200 + i);
	nic_send("wire", mac0, 100, 210);
	nic_in(mac0, 100, 210, 0);
	/* The model does not count these errors. */
	inject(STAT_RXLOST, 7, 1);
	QT_WAIT(!qt_injections_left(), 2000);
	inject(STAT_RXERR + 12, 3, 1);
	QT_WAIT(!qt_injections_left(), 2000);
	qt_check(!qt_nic_info(0, &info, false) && sent == 5 && info.tx_packets == 5 && info.rx_packets == 1 &&
		 info.rx_overrun == 7 && info.rx_errors == 3 && !info.tx_errors && !info.tx_discards,
		 "counters: %u out, %u in, %u lost, %u damaged", info.tx_packets, info.rx_packets, info.rx_overrun,
		 info.rx_errors);

	for (i = 0; i < 10; i++) {
		uint8_t f[NIC_MAX];

		nic_frame(f, nic_peer, mac0, 1000, 300 + i);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", mac0, 1000, 320 + i);
		if (qt_nic_disable(0) || (reg(NWCTRL) & NWCTRL_RXEN) || qt_nic_enable(0))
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
	for (i = 0; i < 20; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		mk_nic_tx(0, f, 600);
	}
	qt_run(5000000);
	qt_check(!qt_available("wire"), "20 frames wait");
	if (!qt_fault("no-link"))
		set_link(true);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link comes up");
	for (i = 0; i < 20; i++) {
		nic_frame(f, nic_peer, mac0, 600, 500 + i);
		good += qt_receive_frame("wire", got, sizeof got, 100) == 600 && !memcmp(got, f, 600);
	}
	qt_check(good == 20, "%u of them follow, in order", good);
	qt_check(passes(600), "frames pass");

	/* The other end negotiates less: ANLPAR and GBSR of the PHY, whose
	 * reads come after that of BMSR. The next look changes it back. */
	inject(PHYMNTNC, BMSR_LINK | BMSR_ANEGDONE | AN_100 | AN_10FD, 3);
	qt_check(QT_WAIT(!qt_injections_left() && !(reg(NWCFG) & NWCFG_1000), 2000) &&
		 (reg(NWCFG) & (NWCFG_100 | NWCFG_FD)) == NWCFG_100, "100 Mbit/s, half duplex");
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 100 && !info.is_full_duplex, "it is reported");
	qt_check(passes(610), "frames pass");
	qt_check(QT_WAIT(reg(NWCFG) & NWCFG_1000, 2000) && passes(620), "and at 1000 Mbit/s again");
}

/* ---- errors --------------------------------------------------------------------- */

/* Ten frames, of which each arrives once and in order. */
static unsigned ten_out(unsigned number, unsigned ms)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, good = 0;

	for (i = 0; i < 10; i++) {
		nic_frame(f, nic_peer, mac0, 800 + i, number + i);
		mk_nic_tx(0, f, 800 + i);
	}
	for (i = 0; i < 10; i++) {
		nic_frame(f, nic_peer, mac0, 800 + i, number + i);
		if (qt_receive_frame("wire", got, sizeof got, ms) != 800 + i || memcmp(got, f, 800 + i))
			return good;
		good++;
	}
	return qt_receive_frame("wire", got, sizeof got, 100) ? 0 : good;
}

static void recovery(void)
{
	static const struct { uint32_t isr; const char *name; } errors[] = {
		{ INT_AHB, "a bus error" }, { INT_TXRETRY, "too many collisions" }, { INT_TXURUN, "an underrun" },
	};
	unsigned i, k, good;

	if (!ready())
		return;
	/* The injected value replaces the reasons of the frame's interrupt. The
	 * driver must stop, deliver what is there and start again. */
	for (i = 0; i < 3; i++) {
		qt_run(1100000);
		/* Only a new start writes this register. */
		set_reg(SA2LO, 0x5a5a5a5a);
		qt_check(passes(690 + 2 * i) && reg(SA2LO) == 0x5a5a5a5a, "no new start without an error");
		inject(ISR, errors[i].isr, 1);
		for (k = good = 0; k < 5; k++)
			nic_send("wire", mac0, 400, 700 + 10 * i + k);
		for (k = 0; k < 5; k++)
			good += nic_in(mac0, 400, 700 + 10 * i + k, 0);
		qt_check(good == 5 && !qt_injections_left() && passes(740 + 2 * i), "%s: %u of 5 frames arrive",
			 errors[i].name, good);
		qt_check(!reg(SA2LO), "the MAC was started again");
	}

	/* Someone else switches the MAC off. The model then starts at the head of
	 * the transmit ring again, where it finds nothing. */
	set_reg(NWCTRL, 0);
	qt_check(QT_WAIT((reg(NWCTRL) & (NWCTRL_RXEN | NWCTRL_TXEN)) == (NWCTRL_RXEN | NWCTRL_TXEN), 2500),
		 "a MAC that is off is started again");
	qt_check(passes(760), "frames pass");
	nic_out("wire", mac0, 100, 762);
	qt_run(1100000);
	set_reg(NWCTRL, NWCTRL_MDEN);
	good = ten_out(770, 6000);
	qt_check(good == 10, "a stuck transmitter: %u of 10 frames follow, once and in order", good);
	qt_check(passes(780), "frames pass");

	/* Without interrupts, the look every second finds the frames. */
	qt_hold_interrupts(true);
	for (k = good = 0; k < 5; k++)
		nic_send("wire", mac0, 400, 790 + k);
	for (k = 0; k < 5; k++)
		good += nic_in(mac0, 400, 790 + k, 0) || (!k && nic_in(mac0, 400, 790, 0));
	qt_check(good == 5, "%u of 5 frames arrive without an interrupt", good);
	qt_hold_interrupts(false);
	qt_check(passes(800), "frames pass");

	for (i = 0; i < 100; i++)
		nic_send("wire", mac0, 1500, 810 + i);
	ten_out(910, 1000);
	qt_check(!qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0), "a reset, with frames that nobody has taken");
	drain();
	qt_check(passes(920), "frames pass");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* A frame that is longer than the MAC takes. The model reports it as a
 * corrupt frame of the transmitter. */
static void oversize(void)
{
	uint8_t f[2000];
	unsigned i, good = 0;

	if (!ready())
		return;
	qt_run(1100000);
	for (i = 0; i < 3; i++) {
		nic_frame(f, mac0, nic_peer, NIC_MAX, 1000 + i);
		memset(f + NIC_MAX, 0xa5, sizeof f - NIC_MAX);
		qt_send_frame("wire", f, sizeof f);
		nic_send("wire", mac0, 500, 1010 + i);
		good += nic_in(mac0, 500, 1010 + i, 0) || nic_in(mac0, 500, 1010 + i, 0);
	}
	qt_check(good == 3, "%u of 3 frames arrive, each after one of 2000 bytes", good);
	qt_check(passes(1020), "frames pass");
	/* 1518 bytes without FCS: a full frame with a VLAN tag */
	nic_frame(f, mac0, nic_peer, NIC_MAX, 1030);
	memset(f + NIC_MAX, 0x5a, 4);
	qt_send_frame("wire", f, 1518);
	{
		uint8_t got[2048];
		int n = nic_take(got, sizeof got, 1000);

		qt_check(n == 1518 && !memcmp(got, f, 1518), "%d of 1518 bytes with a VLAN tag", n);
		settle();
	}
}

/* ---- bind ------------------------------------------------------------------------ */

static void binding(void)
{
	udi_nic_info_cb_t info;

	if (!ready())
		return;
	qt_unbind(DRIVER);
	set_reg(SA1LO, 0);
	set_reg(SA1HI, 0);
	qt_rescan();
	qt_check(!qt_bound(DRIVER), "without a station address the driver does not bind");
	set_reg(SA1LO, 0x12005452);
	set_reg(SA1HI, 0x5634);

	inject(MODID, 0x0001010e, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to the older MAC");
	inject(MODID, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound(DRIVER), "nor to nothing");

	/* What firmware left running must not disturb. Its rings are empty, so
	 * interrupts are pending in both queues that nobody has asked for. */
	memcpy(qt_ram(0x100, 4), "\1\0\0", 4);
	set_reg(RXQBASE, 0x100);
	set_reg(Q1_RXQBASE, 0x100);
	set_reg(IER, ALL_INTS);
	set_reg(Q1_IER, Q1_INTS);
	set_reg(NWCTRL, NWCTRL_RXEN | NWCTRL_TXEN);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 1 && (reg(IMR) & ALL_INTS) == (ALL_INTS & ~INT_ALL) &&
		 (reg(Q1_IMR) & Q1_INTS) == Q1_INTS && !reg(Q1_ISR), "firmware's interrupts are off, masks %08x and %08x",
		 reg(IMR), reg(Q1_IMR));
	qt_check(again(1100), "bound after firmware has used it, frames pass");

	/* No PHY answers. The speed that firmware has set is used. */
	qt_unbind(DRIVER);
	set_reg(NWCFG, NWCFG_100 | NWCFG_FD);
	inject(PHYMNTNC, 0xffff, 32);
	qt_check(again(1110) && !qt_injections_left(), "without a PHY, frames pass");
	qt_check(!qt_nic_info(0, &info, false) && info.link_mbps == 100 && info.is_full_duplex &&
		 (reg(NWCFG) & (NWCFG_1000 | NWCFG_100 | NWCFG_FD)) == (NWCFG_100 | NWCFG_FD),
		 "at the speed that was set");

	/* A core whose ISR is cleared by writing. The model's is cleared by
	 * reading as well, so this shows only that the other list works. */
	qt_unbind(DRIVER);
	inject(DCFG1, 0x02500111, 1);
	qt_check(again(1120) && !qt_injections_left(), "with the other way to clear ISR, too");
	nic_unbind(DRIVER, "wire", mac0);
	check_off();
}

/* ---- cases ------------------------------------------------------------------------ */

#define NIC(link, last)	"-nic", "socket,id=" link ",fd={link:" link "},mac=52:54:00:12:34:" last
#define CASE(n, b, d, f)							\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(&(d)), .links = { "wire" },	\
	  .args = QT_LIST(NIC("wire", "56")), .run = (f) }
#define TWO(n, b, d0, d1)							\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(&(d0), &(d1)), .links = { "wire", "wire1" }, \
	  .args = QT_LIST(NIC("wire", "56"), NIC("wire1", "57")), .run = together }

const struct qt_case qt_cases[] = {
	CASE("zynq", zynq, zynq_gem0, ethernet),
	CASE("zynq-a64", zynq_a64, zynq_gem0, ethernet),
	CASE("zcu102", zcu102, zynqmp_gem0, ethernet),
	CASE("versal", versal, versal_gem0, ethernet),
	CASE("fu540", sifive_u, fu540_gem, ethernet),
	CASE("fu540-rv32", sifive_u32, fu540_gem, ethernet),
	CASE("mpfs", icicle, mpfs_gem0, ethernet),
	TWO("zynq-both", zynq, zynq_gem0, zynq_gem1),
	TWO("versal-both", versal, versal_gem0, versal_gem1),
	TWO("mpfs-both", icicle, mpfs_gem0, mpfs_gem1),
	{ .name = "zcu102-all", .board = &zcu102,
	  .devices = QT_DEVICES(&zynqmp_gem0, &zynqmp_gem1, &zynqmp_gem2, &zynqmp_gem3),
	  .links = { "wire", "wire1", "wire2", "wire3" },
	  .args = QT_LIST(NIC("wire", "56"), NIC("wire1", "57"), NIC("wire2", "58"), NIC("wire3", "59")),
	  .run = together },
	CASE("control", zynq, zynq_gem0, control),
	CASE("control-zcu102", zcu102, zynqmp_gem0, control),
	CASE("link", zynq, zynq_gem0, link_changes),
	CASE("recovery", zynq, zynq_gem0, recovery),
	CASE("recovery-zcu102", zcu102, zynqmp_gem0, recovery),
	{ .name = "oversize", .board = &sifive_u, .devices = QT_DEVICES(&fu540_gem), .links = { "wire" },
	  .args = QT_LIST(NIC("wire", "56")), .run = oversize,
	  .guest_errors = "frames that are too long for the MAC" },
	CASE("bind", zcu102, zynqmp_gem0, binding),
	{0}
};
