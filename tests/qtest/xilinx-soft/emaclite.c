/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_emaclite on petalogix-s3adsp1800, with the test at the other end of the wire. */
#include <udi.h>
#include "xilinx.h"

/* The core leaves a frame's checksum behind it in the buffer, and the driver needs it
 * to find the end. QEMU's link has none and its model adds none, so the test does. */
static void send_with_checksum(const char *link, const void *frame, size_t size);
#define qt_send_frame	send_with_checksum
#include "checks/nic.h"
#undef qt_send_frame
#include "qt_nic.h"

/* Registers. Those of the second buffer are 0x800 behind. */
#define MDIOADDR	0x7e4
#define MDIOWR		0x7e8
#define MDIORD		0x7ec
#define MDIOCTRL	0x7f0
#define TPLR	0x7f4
#define GIE	0x7f8
#define TSR	0x7fc
#define RSR	0x17fc
#define PONG	0x800
#define ON	0x80000000u

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t local[6] = { 0x02, 0x0c, 0x81, 0x00, 0x00, 0x01 };

/* The core's pulses, and those that the test sends in its place. */
static bool pulse;
static bool edge(void)
{
	bool sent = pulse;

	pulse = false;
	return intc_edge(S3A_ETHLITE_IRQ) || sent;
}
#define CORE(...)	{ .name = "enet", .compatible = { "xlnx,xps-ethernetlite-2.00.a" }, \
	.regs = { { .base = S3A_ETHLITE, .size = 0x2000, .widths = 4 } }, .irqs = { QT_ASSERTED(edge) }, \
	.attrs = { QT_BYTES("emaclite_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x56), __VA_ARGS__ } }
#define BIG	QT_BOOL("plat_big_endian", 1)
#define TWO_OUT	QT_BOOL("emaclite_tx_ping_pong", 1)
#define TWO_IN	QT_BOOL("emaclite_rx_ping_pong", 1)
const struct qt_device emaclite_be = CORE(BIG), emaclite_le = CORE(QT_BOOL("plat_big_endian", 0));
const struct qt_device emaclite_two = CORE(BIG, TWO_OUT, TWO_IN), emaclite_two_le = CORE(TWO_OUT, TWO_IN);
const struct qt_device emaclite_phy = CORE(BIG, QT_U32("emaclite_phy_addr", 3));
struct qt_device emaclite_odd = CORE(BIG, QT_BOOL("emaclite_half_duplex", 1));

/* ---- helpers --------------------------------------------------------------------- */

static uint32_t checksum(const uint8_t *p, size_t n)
{
	uint32_t crc = ~0u;
	int bit;

	while (n--)
		for (crc ^= *p++, bit = 0; bit < 8; bit++)
			crc = crc >> 1 ^ (crc & 1 ? 0xedb88320u : 0);
	return ~crc;
}

/* Four bytes of a buffer as a register's value. */
static uint32_t word(const uint8_t *p)
{
	return order() == QT_BIG ? (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3] :
	       (uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0];
}

static void send_with_checksum(const char *link, const void *frame, size_t size)
{
	uint8_t f[2048];
	unsigned at;
	uint32_t crc;
	int i;

	memcpy(f, frame, size);
	if (size < 60) {		/* as every sender does */
		memset(f + size, 0, 60 - size);
		size = 60;
	}
	crc = checksum(f, size);
	for (i = 0; i < 4; i++)
		f[size + i] = (uint8_t)(crc >> 8 * i);
	/* QEMU's model has room for one frame. Others wait outside, but as the driver
	 * frees the buffer the model drops them. So give it time for each. */
	QT_WAIT(!(REG(RSR) & 1), 20);
	qt_send_frame(link, f, size + 4);
	at = (unsigned)(size & ~(size_t)3);
	QT_WAIT(REG(0x1000 + at) == word(f + at) && REG(0x1000) == word(f), 300);
}

static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(0, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool start(const uint8_t *address)
{
	return qt_check(qt_bound("emaclite") == 1, "the driver is bound") && nic_ready(address);
}

static unsigned next_number = 20000;

static bool frames_pass(const uint8_t *address)
{
	unsigned n = next_number;

	next_number += 2;
	nic_send("wire", address, 700, n);
	return nic_in(address, 700, n, 0) && nic_out("wire", address, 700, n + 1);
}

/* An interrupt is a pulse and says nothing about its frame. The driver may have taken
 * that one already, together with the one before. */
static void check_stopped(void)
{
	unsigned refused = qt_unclaimed();

	qt_check(!REG(GIE) && !(REG(RSR) & 8), "its interrupts are off");
	qt_check(2 * refused <= qt_interrupts("enet"), "of %lu, %u found nothing left to do", qt_interrupts("enet"), refused);
}

/* ---- frames ------------------------------------------------------------------------ */

/* A frame of size bytes with this type and length field arrives as so many. */
static bool arrives(unsigned type, unsigned field, unsigned at, unsigned size, unsigned expected, bool tagged, bool sum)
{
	uint8_t f[NIC_MAX + 4], got[2048];
	unsigned k = 12;
	int n;

	nic_frame(f, mac, nic_peer, size < 1514 ? size : 1514, next_number++);
	f[size - 1] = 0xa5;
	if (tagged) {
		f[k++] = 0x81;
		f[k++] = 0;
		k += 2;
	}
	f[k++] = (uint8_t)(type >> 8);
	f[k++] = (uint8_t)type;
	if (at) {
		f[k + at] = (uint8_t)(field >> 8);
		f[k + at + 1] = (uint8_t)field;
	}
	if (sum)
		send_with_checksum("wire", f, size);
	else
		qt_send_frame("wire", f, size);
	n = nic_take(got, sizeof got, 1000);
	if (n != (int)expected)
		qt_log("type %04x of %u bytes: got %d", type, size, n);
	return n == (int)expected && !memcmp(got, f, size < expected ? size : expected);
}

static void lengths(void)
{
	bool sum;
	int k;

	for (k = 0; k < 2; k++) {
		sum = k;
		qt_check(arrives(0x0800, 86, 2, 100, 100, false, sum) && arrives(0x0800, 1500, 2, 1514, 1514, false, sum) &&
			 arrives(0x0800, 28, 2, 60, 60, false, sum) && arrives(0x0800, 82, 2, 100, 100, true, sum) &&
			 arrives(0x0800, 1500, 2, 1518, 1518, true, sum), "IPv4 %s checksum", sum ? "with a" : "without");
		qt_check(arrives(0x86dd, 47, 4, 101, 101, false, sum) && arrives(0x86dd, 1460, 4, 1514, 1514, false, sum) &&
			 arrives(0x86dd, 47, 4, 105, 105, true, sum), "IPv6");
		qt_check(arrives(0x0806, 0, 0, 60, 60, false, sum) && arrives(0x0806, 0, 0, 60, 60, true, sum), "ARP");
		qt_check(arrives(46, 0, 0, 60, 60, false, sum) && arrives(1499, 0, 0, 1513, 1513, false, sum) &&
			 arrives(3, 0, 0, 60, 60, false, sum), "IEEE 802.3");
		qt_check(arrives(0x88b5, 0, 0, 333, sum ? 333 : 1514, false, sum) &&
			 arrives(0x88b5, 0, 0, 1518, sum ? 1518 : 1514, true, sum), "another type");
	}
	k = (int)info().rx_errors;
	arrives(0x0800, 1501, 2, 100, 0, false, true);
	arrives(0x86dd, 0xffff, 4, 100, 0, false, true);
	qt_check(info().rx_errors == (unsigned)k + 2 && frames_pass(mac), "lengths that cannot be are errors");
}

void emaclite_run(void)
{
	unsigned long interrupts;
	uint8_t f[60], got[2048];
	udi_nic_info_cb_t i;
	int n;

	if (!start(mac))
		return;
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex, "100 Mbit/s full duplex: %u", i.link_mbps);
	qt_check(REG(GIE) == ON && REG(RSR) == 8 && REG(TSR) == 8, "the interrupts are on");
	interrupts = qt_interrupts("enet");
	qt_check(nic_out("wire", mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts("enet") > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts("enet");
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts("enet") - interrupts;
	qt_check(interrupts > 425, "%lu interrupts", interrupts);
	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	n = (int)qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(n == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", n);
	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards, "the driver counts %u sent, %u received and no error", i.tx_packets, i.rx_packets);
	lengths();
	nic_flood("wire", mac, 0);
	nic_unbind("emaclite", "wire", mac);
	check_stopped();
}

/* The model has a second buffer to send. It never fills the second one to receive,
 * so the test does. */
static void put_pong(unsigned number)
{
	uint8_t f[204];
	uint32_t crc;
	int i;

	nic_frame(f, mac, nic_peer, 200, number);
	crc = checksum(f, 200);
	for (i = 0; i < 4; i++)
		f[200 + i] = (uint8_t)(crc >> 8 * i);
	for (i = 0; i < 204; i += 4)
		POKE(0x1000 + PONG + (unsigned)i, word(f + i));
	POKE(RSR + PONG, 1);
}

void emaclite_pairs(void)
{
	unsigned k, good = 0;
	uint32_t first;

	if (!start(mac))
		return;
	nic_exchange("wire", mac, 0);
	first = REG(PONG + 0x10);
	qt_check(nic_out("wire", mac, 100, 1) && nic_out("wire", mac, 100, 2) && REG(PONG + 0x10) != first &&
		 REG(PONG + TPLR) == 100, "both buffers send");
	/* Now frames in both, or in the second one alone. Ping is the older one if
	 * the driver expects it. */
	for (k = 0; k < 3; k++) {
		qt_hold_interrupts(true);
		put_pong(200 + k);
		qt_hold_interrupts(false);
		good += nic_in(mac, 200, 200 + k, 0);
	}
	qt_check(good == 3, "%u of 3 frames from the second one", good);
	for (k = good = 0; k < 3; k++) {
		qt_hold_interrupts(true);
		nic_send("wire", mac, 200, 100 + k);
		put_pong(200 + k);
		qt_hold_interrupts(false);
		good += nic_in(mac, 200, 100 + k, 0) && nic_in(mac, 200, 200 + k, 0);
	}
	qt_check(good == 3, "%u of 3 pairs in the right order", good);
	qt_check(QT_WAIT(!(REG(RSR) & 1) && !(REG(RSR + PONG) & 1), 10), "both buffers are free again");
	nic_unbind("emaclite", "wire", mac);
	check_stopped();
}

/* ---- the client's requests ------------------------------------------------------------ */

static bool ctrl(unsigned command, void *data, unsigned size, unsigned expected)
{
	unsigned status = qt_nic_ctrl(0, command, data, size, 0);

	qt_run(10000);			/* it answers before the registers are written */
	if (status != expected)
		qt_log("request %u: status %u", command, status);
	return status == expected;
}

static bool ignored(const uint8_t *to, const uint8_t *station)
{
	unsigned n = next_number;

	next_number += 2;
	nic_send("wire", to, 100, n);
	nic_send("wire", station, 100, n + 1);
	return nic_in(station, 100, n + 1, 0);
}

static void start_unbind(void) { qt_unbind_start("emaclite"); }

void emaclite_requests(void)
{
	uint8_t group[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, new[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };
	uint8_t f[NIC_MAX], got[2048], a[6];
	unsigned k;

	if (!start(mac))
		return;
	memcpy(a, group, 6);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, UDI_STAT_NOT_SUPPORTED) &&
		 ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, UDI_STAT_NOT_SUPPORTED) &&
		 ctrl(UDI_NIC_PROMISC_ON, NULL, 0, UDI_STAT_NOT_SUPPORTED) &&
		 ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, UDI_OK) && ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, UDI_OK),
		 "the core has no filter to set");
	qt_check(ignored(group, mac) && ignored(new, mac), "groups and other stations are not received");
	memcpy(a, new, 6);
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, UDI_OK) && ignored(mac, new) && frames_pass(new), "another station address");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, a, 6, UDI_OK) && !memcmp(a, new, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, a, 6, UDI_OK) && !memcmp(a, mac, 6), "both are known");
	memcpy(a, group, 6);
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, a, 5, UDI_STAT_NOT_UNDERSTOOD) && frames_pass(new), "nonsense is refused");
	POKE(GIE, 0);
	qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, UDI_OK) && REG(GIE) == ON && ignored(mac, new) && frames_pass(new),
		 "a reset sets the core up again, with this address");

	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, new, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", new, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(!REG(GIE), 1000), "disabled");
	qt_run(2000000);
	while (nic_take(got, sizeof got, 20) > 0)
		;
	k = info().rx_packets;
	nic_send("wire", new, 100, 60);
	qt_run(2000000);
	qt_check(!REG(GIE) && info().rx_packets == k && mk_nic_rx(0, got, sizeof got) <= 0, "and stays off: %u, %u", k,
		 info().rx_packets);
	while (qt_receive_frame("wire", got, sizeof got, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (nic_take(got, sizeof got, 20) > 0)
		;
	qt_check(frames_pass(new), "frames pass");
	qt_unbind("emaclite");
	check_stopped();

	/* The client leaves during an enable and during a reset, while a frame does not
	 * end. */
	qt_rescan();
	if (!nic_ready(mac))
		return;
	qt_check(qt_nic_disable(0) == UDI_OK, "bound again and disabled");
	qt_run(10000);
	qt_inject("enet", 0, TSR, 9, 200);
	qt_after(1000, start_unbind);
	(void)qt_nic_enable(0);
	qt_check(QT_WAIT(qt_unbound(), 1000), "unbound during an enable");
	check_stopped();
	qt_inject("enet", 0, TSR, 0, 0);
	qt_rescan();
	if (!nic_ready(mac))
		return;
	qt_inject("enet", 0, TSR, 9, 200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK, "bound again, and a reset");
	qt_unbind("emaclite");
	qt_inject("enet", 0, TSR, 0, 0);
	check_stopped();
}

/* ---- errors ----------------------------------------------------------------------------- */

void emaclite_errors(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start(mac))
		return;
	/* A frame that never ends. */
	qt_inject("enet", 0, TSR, ON | 9, ~0u);
	nic_frame(f, nic_peer, mac, 100, 1);
	QT_WAIT(!mk_nic_tx(0, f, 100), 100);
	mk_nic_tx(0, f, 100);
	k = (unsigned)qt_receive_frame("wire", got, sizeof got, 100);
	qt_check(k == 100 && !qt_receive_frame("wire", got, sizeof got, 1000), "the transmitter hangs: %u", k);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 5000), "the driver notices, and cannot start it again");
	qt_inject("enet", 0, TSR, 0, 0);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 5000), "until it is over");
	i = info();
	qt_check(!i.tx_packets && i.tx_discards == 2, "both frames count as lost: %u", i.tx_discards);
	while (qt_receive_frame("wire", got, sizeof got, 1))
		;
	qt_check(frames_pass(mac), "the next ones are not");

	qt_hold_interrupts(true);
	nic_send("wire", mac, 300, 1);
	nic_frame(f, nic_peer, mac, 300, 2);
	mk_nic_tx(0, f, 300);
	qt_check(nic_in(mac, 300, 1, 0) && qt_receive_frame("wire", got, sizeof got, 1) == 300, "the tick finds what sent no interrupt");
	qt_run(1000000);
	qt_check(info().tx_packets == i.tx_packets + 2, "and what was sent");
	(void)edge();
	qt_hold_interrupts(false);

	/* Interrupts that are not ours, and a core that is gone. */
	(void)frames_pass(mac);		/* after which no frame waits for its interrupt */
	qt_run(1000);
	qt_unclaimed();
	pulse = true;
	qt_run(10000);
	qt_check(!pulse && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	POKE(GIE, 0);
	nic_send("wire", mac, 300, 3);
	QT_WAIT(REG(RSR) & 1, 100);
	POKE(GIE, ON);
	qt_check(nic_in(mac, 300, 3, 0), "a frame without an interrupt");
	qt_inject("enet", 0, RSR, ~0u, 3);
	for (k = 0; k < 4 && qt_injections_left(); k++)
		qt_run(600000);
	qt_check(!qt_injections_left() && frames_pass(mac) && !info().rx_errors, "a status of all ones is no frame");

	/* Unbind while the transmitter hangs, with frames that wait. */
	while (qt_receive_frame("wire", got, sizeof got, 1))
		;
	qt_inject("enet", 0, TSR, ON | 9, ~0u);
	for (k = 0; k < 40 && !mk_nic_tx(0, f, 300); k++)
		;
	qt_run(10000);
	qt_check(k == 8, "%u frames wait", k);
	qt_unbind("emaclite");
	qt_inject("enet", 0, TSR, 0, 0);
	qt_check(qt_receive_frame("wire", got, sizeof got, 10) == 300 && !qt_receive_frame("wire", got, sizeof got, 10),
		 "only the first was sent");
	check_stopped();
}

/* A busy line: whenever the driver's tick looks, a frame is on its way, but each time
 * it is another one. In the model a frame takes no time, so its end is held back. */
void emaclite_busy(void)
{
	uint8_t f[NIC_MAX], got[2048];
	const unsigned buffers = DEVICE == &emaclite_two ? 2 : 1;
	unsigned k, n, sent = 0;

	if (!start(mac))
		return;
	for (k = 0; k < 8; k++) {
		qt_inject("enet", 0, TSR, ON | 9, ~0u);
		qt_inject_also("enet", 0, TSR + PONG, ON | 9, ~0u);
		for (n = 0; n < buffers; n++) {
			nic_frame(f, nic_peer, mac, 300, 10 * k + n);
			QT_WAIT(!mk_nic_tx(0, f, 300), 100);
			sent += qt_receive_frame("wire", got, sizeof got, 100) == 300 && !memcmp(f, got, 300);
		}
		qt_run(600000);
		if (!qt_fault("standstill"))
			qt_inject("enet", 0, TSR, 0, 0);
		pulse = true;
		qt_run(1000);
	}
	qt_check(sent == 8 * buffers && info().tx_packets == sent && !info().tx_discards && mk_nic_link(0) == 1,
		 "%u of %u frames sent in 5 s, %u lost by a restart", sent, 8 * buffers, info().tx_discards);
	(void)qt_unclaimed();		/* those for the frames that had not ended */
	qt_check(frames_pass(mac), "frames pass");
	qt_run(1000);			/* the client gives the last frame back */
	qt_unbind("emaclite");
	check_stopped();
}

/* ---- the PHY -------------------------------------------------------------------------------- */

/* The model's management registers are plain memory. So the test answers for a PHY:
 * the driver reads status twice, control, its offer and the partner's. */
#define MANY	1000000u
static void phy_says(unsigned status, unsigned control, unsigned partner)
{
	qt_inject("enet", 0, MDIOCTRL, 8, MANY);
	qt_inject_also("enet", 0, MDIORD, status, 2);
	qt_inject_also("enet", 0, MDIORD, control, 1);
	qt_inject_also("enet", 0, MDIORD, 0x141, 1);
	qt_inject_also("enet", 0, MDIORD, partner, 1);
}

static bool link_becomes(bool up, unsigned mbps)
{
	QT_WAIT(qt_injections_left() <= MANY, 1000);
	qt_run(1000);
	return info().link_is_active == up && info().link_mbps == (up ? mbps : 0) && mk_nic_link(0) == up;
}

void emaclite_link(void)
{
	/* ID and status at the probe */
	qt_inject("enet", 0, MDIOCTRL, 8, MANY);
	qt_inject_also("enet", 0, MDIORD, 0x0022, 1);
	qt_inject_also("enet", 0, MDIORD, 0x782d, 3);
	qt_inject_also("enet", 0, MDIORD, 0x1000, 1);
	qt_inject_also("enet", 0, MDIORD, 0x0141, 1);
	qt_inject_also("enet", 0, MDIORD, 0x41e1, 1);
	qt_rescan();
	if (!start(mac))
		return;
	qt_check(REG(MDIOADDR) >> 5 == (0x400 >> 5 | 3) && info().link_mbps == 100, "a PHY at 3, 100 Mbit/s: %x", REG(MDIOADDR));
	qt_check(REG(MDIOWR) == 0x1200, "negotiation is started");
	phy_says(0x7809, 0x1000, 0);
	qt_check(link_becomes(false, 0), "the link goes down");
	phy_says(0x782d, 0x1000, 0x0061);
	qt_check(link_becomes(true, 10), "and comes back with 10 Mbit/s");
	phy_says(0x782d, 0x1000, 0x00a1);
	qt_check(link_becomes(false, 0), "a partner without full duplex is none");
	phy_says(0x780d, 0x2100, 0);
	qt_check(link_becomes(true, 100), "without negotiation it is what is set");
	phy_says(0xffff, 0xffff, 0xffff);
	qt_check(link_becomes(false, 0), "a PHY that is gone has no link");
	phy_says(0x782d, 0x1000, 0x41e1);
	qt_check(link_becomes(true, 100), "until it is back");
	qt_unbind("emaclite");
	check_stopped();
}

/* ---- bind -------------------------------------------------------------------------------------- */

static bool binds(void)
{
	qt_rescan();
	qt_run(100000);
	return qt_bound("emaclite") != 0;
}

void emaclite_refused(void)
{
	static const struct { unsigned at; uint32_t value; } wrong[] = {
		{ TSR, 0x20 }, { TSR, ~0u }, { RSR, 0x10 }, { GIE, 1 }, { TPLR, 0 }, { 0, ~0u }, { 4, 0 },
	};
	struct qt_device *d = &emaclite_odd;
	unsigned k;

	if (!start(mac))
		return;
	qt_check(!info().is_full_duplex && frames_pass(mac), "a core built for half duplex");
	qt_unbind("emaclite");
	for (k = 0; k < sizeof wrong / sizeof *wrong; k++) {
		qt_inject("enet", 0, wrong[k].at, wrong[k].value, 1);
		qt_check(!binds() && !qt_injections_left(), "a register %03x with %08x is refused", wrong[k].at, wrong[k].value);
	}
	d->regs[0].size = 0x1ffc;
	qt_check(!binds(), "and too few registers");
	d->regs[0].size = 0x2000;
	d->irqs[0].kind = QT_IRQ_NONE;
	qt_check(!binds(), "and no interrupt");
	d->irqs[0] = (struct qt_irq)QT_ASSERTED(edge);
	d->attrs[1].value = 0;
	qt_check(!binds(), "and the other byte order");
	d->attrs[1].value = 1;

	d->attrs[0].name = "local-mac-address";
	qt_rescan();
	if (start(local))
		qt_check(frames_pass(local), "without an address it takes a local one");
	nic_unbind("emaclite", "wire", local);
	check_stopped();
}
