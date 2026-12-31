/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_lance against the Ethernet of QEMU's SPARCstations: "lance" behind
 * "sparc32-ledma" and the IOMMU. The test is at the other end of the wire.
 */
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "boards/sun4m.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "am7990_hw.h"

static const uint8_t mac[6] = { 0x08, 0x00, 0x20, 0x12, 0x34, 0x56 };

/* ---- the device ---------------------------------------------------------- */

#define LE(lance, ledma, irq, ...) {									\
	.name = "le", .compatible = { "le" },								\
	.regs = { { .base = (lance), .size = LE_SIZE, .widths = 2 },					\
		  { .base = (ledma), .size = DMA_SIZE, .widths = 4 } },					\
	.irqs = { irq }, .attrs = { __VA_ARGS__ } }
#define ADDRESS	QT_BYTES("local-mac-address", 0x08, 0x00, 0x20, 0x12, 0x34, 0x56)

static const struct qt_device ss5_le = LE(SS5_LE, SS5_LEDMA, QT_LINE(16), ADDRESS);
static const struct qt_device ss20_le = LE(SS20_LE, SS20_LEDMA, QT_LINE(16), ADDRESS);

/* An interrupt line that the LANCE shares with a device that the test plays. */
static bool other_device;
static bool shared_line(void)
{
	uint32_t csr = (uint32_t)qt_read(SS5_LEDMA + DMA_CSR, 4, QT_BIG);

	return other_device || (csr & DMA_INT_EN && csr & DMA_INT_PEND);
}
static const struct qt_device ss5_shared = LE(SS5_LE, SS5_LEDMA, QT_ASSERTED(shared_line), ADDRESS);
/* The case "refused" takes things from it. */
static struct qt_device ss5_changing = LE(SS5_LE, SS5_LEDMA, QT_LINE(16), ADDRESS);

/* DMA memory of which 0xff000000 of the bus is in the middle: the LANCE reaches
 * only one side at a time. */
static const struct qt_board ss5_split = {
	.name = "SS-5", .qemu = "sparc", .machine = "SS-5", .ram_size = 64 << 20,
	.dma_base = 16 << 20, .dma_size = 1 << 20, .dma_offset = SUN4M_BUS(16 << 20, 0xfeff8000),
	.setup = ss5_setup, .intercept = { .path = "/machine/unattached/device[4]" },
};

/* ---- helpers ------------------------------------------------------------- */

static uint16_t csr(unsigned n)
{
	uint64_t le = qt_case->devices[0]->regs[0].base;
	uint16_t v;

	qt_write(le + LE_RAP, 2, QT_BIG, n);
	v = (uint16_t)qt_read(le + LE_RDP, 2, QT_BIG);
	qt_write(le + LE_RAP, 2, QT_BIG, 0);		/* where the driver expects it */
	return v;
}

static uint32_t dma_reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[1].base + offset, 4, QT_BIG);
}

static void set_dma_reg(unsigned offset, uint32_t v)
{
	qt_write(qt_case->devices[0]->regs[1].base + offset, 4, QT_BIG, v);
}

/* Has the driver started the LANCE again since mark()? The model has the
 * registers of a PCnet, too. CSR8 is a part of the group filter, which comes
 * from the init block. */
#define MARK	0x5aa5
static void mark(void)
{
	uint64_t le = qt_case->devices[0]->regs[0].base;

	qt_write(le + LE_RAP, 2, QT_BIG, 8);
	qt_write(le + LE_RDP, 2, QT_BIG, MARK);
	qt_write(le + LE_RAP, 2, QT_BIG, 0);
}
static bool started_again(unsigned ms)
{
	return QT_WAIT(csr(8) != MARK && (csr(0) & CSR0_ON) == (CSR0_TXON | CSR0_RXON), ms);
}

static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(0, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool start(void)
{
	return qt_check(qt_bound("udi_lance") == 1, "the driver is bound") && nic_ready(mac);
}

static void check_stopped(void)
{
	qt_check(csr(0) == CSR0_STOP && !(dma_reg(DMA_CSR) & (DMA_INT_EN | DMA_INT_PEND | DMA_RESET)),
		 "the LANCE is stopped and its interrupt off");
	qt_check(!(qt_read((qt_case->board == &ss20 ? SS20_IOMMU : SS5_IOMMU) + 0x1000, 4, QT_BIG) >> 31),
		 "the IOMMU saw no wrong address");
}

static bool both_ways(unsigned number)
{
	nic_send("wire", mac, 100, number);
	return nic_in(mac, 100, number, 0) && nic_out("wire", mac, 100, number + 1);
}

/* Descriptors and init block as the LANCE sees them: 16-bit big-endian words. */
static uint16_t word(const uint8_t *p, unsigned n) { return (uint16_t)(p[2 * n] << 8 | p[2 * n + 1]); }
static void set_word(uint8_t *p, unsigned n, uint16_t v)
{
	p[2 * n] = (uint8_t)(v >> 8);
	p[2 * n + 1] = (uint8_t)v;
}

static uint8_t *memory(uint32_t bus24, size_t size)
{
	uint32_t bus = dma_reg(DMA_BASE) | bus24;

	return qt_ram((uint64_t)bus - (uint64_t)qt_case->board->dma_offset, size);
}

#define OWN	0x8000
#define ERR	0x4000
#define STP	0x0200
#define ENP	0x0100

/* A ring of the init block: 0 receive, 1 transmit. */
static uint8_t *ring(unsigned which, unsigned *n)
{
	uint8_t *ib = memory(csr(1) | (uint32_t)(csr(2) & 0xff) << 16, 24);
	uint16_t high = word(ib, 9 + 2 * which);

	*n = 1u << (high >> 13);
	return memory((uint32_t)(high & 0xff) << 16 | word(ib, 8 + 2 * which), *n * 8);
}

/* ---- the common checks --------------------------------------------------- */

static void ethernet(void)
{
	const bool is_ss20 = qt_case->board == &ss20;
	uint8_t idprom[8], f[NIC_MAX + 4], got[2048];
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	unsigned k;
	int len;

	/* The attribute stands for the PROM's. Is it what the machine has? */
	for (k = 0; k < 8; k++)
		idprom[k] = (uint8_t)qt_read((is_ss20 ? SS20_NVRAM : SS5_NVRAM) + 0x1fd8 + k, 1, QT_BIG);
	qt_check(idprom[0] == 1 && !memcmp(idprom + 2, mac, 6), "the IDPROM has the address of the attribute");
	if (!start())
		return;
	qt_check(dma_reg(DMA_BASE) == (is_ss20 ? 0xfd000000 : 0xff000000), "DMA goes to the window 0x%08x",
		 dma_reg(DMA_BASE));
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 10 && !i.is_full_duplex, "10 Mbit/s half duplex");
	if (qt_fault("wrong-window")) {
		/* what a driver does that leaves out the upper address bits */
		set_dma_reg(DMA_BASE, 0xff000000);
	}
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts("le");
	if (!qt_check(nic_out("wire", mac, 100, 302), "a frame sent") ||
	    !qt_check(QT_WAIT(qt_interrupts("le") > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts("le");
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts("le") - interrupts;
	qt_check(interrupts > 425, "%lu interrupts", interrupts);

	/* The LANCE does not pad. The buffers have held longer frames. */
	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	len = (int)qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(len == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", len);

	/* 1518 bytes with a VLAN tag, the longest that Ethernet has, each way */
	nic_frame(f, mac, nic_peer, sizeof f, 300);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame("wire", f, sizeof f);
	len = nic_take(got, sizeof got, 1000);
	qt_check(len == sizeof f && !memcmp(f, got, sizeof f), "a tagged frame of 1518 bytes received: %d", len);

	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 + 1 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards && !i.rx_overrun, "the driver counts %u sent, %u received and no error", i.tx_packets,
		 i.rx_packets);
	nic_flood("wire", mac, 0);
	qt_check(info().rx_overrun > 0 && !info().rx_errors, "%u times the LANCE had no buffer", info().rx_overrun);
	nic_unbind("udi_lance", "wire", mac);
	check_stopped();
}

/* ---- the client's requests ----------------------------------------------- */

static unsigned next_number = 20000;

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *station)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned number = next_number;

	next_number += 2;
	nic_send("wire", to, 100, number);
	nic_send("wire", station, 100, number + 1);
	nic_frame(f, to, nic_peer, 100, number);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(station, 100, number + 1, 0);
	nic_frame(f, station, nic_peer, 100, number + 1);
	if (memcmp(f, got, 100))
		qt_fatal("neither the frame nor the marker behind it arrived");
	return false;
}

static bool ctrl(unsigned command, void *data, unsigned size, unsigned indicator, unsigned expected)
{
	uint8_t copy[128 * 6];
	unsigned status;

	if (size)
		memcpy(copy, data, size);
	status = qt_nic_ctrl(0, command, copy, size, indicator);
	qt_run(5000);		/* it answers before the chip starts again */
	if (size && (command == UDI_NIC_GET_CURR_MAC || command == UDI_NIC_GET_FACT_MAC))
		memcpy(data, copy, size);
	if (status != expected)
		qt_log("request %u: status %u", command, status);
	return status == expected;
}

static void filter(void)
{
	uint8_t a[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, b[6] = { 0x33, 0x33, 0x00, 0x00, 0x00, 0xfb };
	uint8_t c[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa }, other[6], got[6], many[64 * 6];
	uint8_t f[NIC_MAX], wire[2048];
	udi_nic_info_cb_t i;
	unsigned k, groups = 0;

	if (!start())
		return;
	memcpy(other, mac, 6);
	other[5] ^= 1;
	qt_check(!passes(a, mac) && !passes(other, mac), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, 0, UDI_OK) && passes(a, mac) && !passes(b, mac), "one group");
	memcpy(many, b, 6);
	memcpy(many + 6, a, 6);
	memcpy(many + 12, b, 6);
	if (qt_fault("changed-group"))
		many[13] ^= 0x10;
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 18, 1, UDI_OK) && passes(a, mac) && passes(b, mac) && !passes(c, mac),
		 "two groups, not a third");
	memcpy(many, a, 6);
	memcpy(many + 6, b, 6);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 12, 1, UDI_OK) && !passes(a, mac) && passes(b, mac), "one less");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(c, mac) &&
		 !passes(other, mac), "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && passes(b, mac),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(other, mac), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(other, mac), "no longer");
	for (k = 0; k < 64; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 5] = (uint8_t)(k + 2);
	}
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, sizeof many, 0, UDI_OK), "64 groups");
	for (k = 0; k < 64; k++)
		groups += passes(many + 6 * k, mac);
	qt_check(groups == 64, "%u of them pass", groups);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 6, 1, UDI_OK) && !passes(c, mac) && !passes(a, mac), "none");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && !passes(mac, other),
		 "another station address");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, other, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, mac, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, other, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other),
		 "nonsense is refused and changes nothing");
	mark();
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 started_again(100), "a reset starts the LANCE again");
	qt_check(passes(b, other) && !passes(a, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, (void *)(uintptr_t)mac, 6, 0, UDI_OK) && nic_out("wire", mac, 200, 1),
		 "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(csr(0) & CSR0_STOP, 1000), "disabled, the LANCE is stopped");
	qt_run(2000000);
	qt_check(csr(0) & CSR0_STOP && !(csr(0) & CSR0_RXON), "and stays so");
	while (qt_receive_frame("wire", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(mac, mac) && nic_out("wire", mac, 200, 2), "frames pass");
	i = info();
	qt_check(i.interface_is_active && !i.rx_errors && !i.tx_errors, "no error");
	qt_unbind("udi_lance");
	check_stopped();
}

/* ---- the carrier --------------------------------------------------------- */

static void link_state(void)
{
	static const uint8_t test[6] = { 0x90, 0x00, 0, 0, 1, 0 };
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	size_t n;

	if (!start())
		return;
	qt_check(both_ways(1), "frames pass");
	if (!qt_fault("link-stays"))
		qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net\", \"up\": false}}");
	nic_frame(f, nic_peer, mac, 600, 3);
	mk_nic_tx(0, f, 600);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 3000), "a frame without a carrier and one of the driver's: the link is down");
	i = info();
	qt_check(!i.link_is_active && !i.link_mbps && i.tx_errors == 1, "one error counts, that of the client");
	mk_nic_tx(0, f, 600);
	qt_run(3000000);
	qt_check(info().tx_errors == 2 && mk_nic_link(0) == 0, "the next frame fails, too");
	while (qt_receive_frame("wire", got, sizeof got, 1))
		;
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net\", \"up\": true}}");
	n = qt_receive_frame("wire", got, sizeof got, 2000);
	qt_check(n == 60 && !memcmp(got, mac, 6) && !memcmp(got + 6, mac, 6) && !memcmp(got + 12, test, 6),
		 "the driver tries with a frame to itself");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 1000), "the link is back");
	qt_check(!qt_receive_frame("wire", got, sizeof got, 3000), "and the driver silent");
	qt_check(both_ways(5) && info().tx_errors == 2, "frames pass");

	/* a single loss, as noise may cause */
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net\", \"up\": false}}");
	mk_nic_tx(0, f, 600);
	qt_check(QT_WAIT(info().tx_errors == 3, 100), "one more error");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net\", \"up\": true}}");
	qt_check(qt_receive_frame("wire", got, sizeof got, 2000) == 60 && mk_nic_link(0) == 1 && info().link_is_active,
		 "a single failure does not take the link down");
	qt_check(both_ways(7), "frames pass");
	qt_unbind("udi_lance");
}

/* ---- errors -------------------------------------------------------------- */

/* A frame waits in the ring and the driver has not seen it: its descriptor. The
 * driver's look once a second may come first, then try again. */
static uint8_t *received(unsigned number)
{
	unsigned i, k, n, found;
	uint8_t *d, *it = NULL;

	for (k = 0; k < 3; k++) {
		nic_send("wire", mac, 300, number);
		QT_WAIT(dma_reg(DMA_CSR) & DMA_INT_PEND, 100);
		d = ring(0, &n);
		for (i = found = 0; i < n; i++)
			if (!(word(d + 8 * i, 1) & OWN)) {
				it = d + 8 * i;
				found++;
			}
		if (found == 1)
			return it;
		if (!nic_in(mac, 300, number, 0))
			break;
	}
	qt_fatal("no received frame in the ring");
}

/* The driver believes nothing that a descriptor says. */
static void damage(void)
{
	static const struct {
		const char *what;
		unsigned word;
		uint16_t clear, set;
	} cases[] = {
		{ "a length of 4095", 3, 0, 0x0fff },
		{ "a length of 1523", 3, 0xffff, 1523 },
		{ "a length of 17", 3, 0xffff, 17 },
		{ "no length", 3, 0xffff, 0 },
		{ "no beginning", 1, STP, 0 },
		{ "an error", 1, 0, ERR },
		{ "a bad checksum", 1, 0, ERR | 0x0800 },
		{ "an overflow", 1, ENP, ERR | 0x1000 },
		{ "a buffer error", 1, ENP, ERR | 0x0400 },
	};
	unsigned k, n;
	unsigned good = 0;
	uint8_t *d, f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;

	if (!start())
		return;
	/* The client takes a second before it sends. */
	qt_check(nic_out("wire", mac, 100, 1), "a frame sent");
	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		d = received(100 + k);
		if (!qt_fault("good-descriptor"))
			set_word(d, cases[k].word, (uint16_t)((word(d, cases[k].word) & ~cases[k].clear) | cases[k].set));
		qt_hold_interrupts(false);
		nic_send("wire", mac, 300, 200 + k);
		good += nic_in(mac, 300, 200 + k, 0);
		qt_check(good == k + 1 && info().rx_errors == k + 1, "a frame with %s is dropped", cases[k].what);
	}

	/* A transmit error that the model does not have. The chip starts with an
	 * empty ring, so this is descriptor 0. */
	qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0);
	qt_run(5000);
	qt_hold_interrupts(true);
	nic_frame(f, nic_peer, mac, 300, 300);
	mk_nic_tx(0, f, 300);
	qt_check(qt_receive_frame("wire", got, sizeof got, 100) == 300, "a frame leaves");
	d = ring(1, &n);
	qt_check(n == 16 && word(d, 1) >> 8 == (STP | ENP) >> 8, "its descriptor is done");
	set_word(d, 3, 0xc000);
	set_word(d, 1, word(d, 1) | ERR);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(info().tx_errors == 1, 100), "an underflow is an error");
	i = info();
	qt_check(i.tx_underrun == 1 && i.link_is_active, "and nothing else");
	qt_check(both_ways(400), "frames pass");
	qt_unbind("udi_lance");
}

/* Frames longer than Ethernet has. A buffer has 1536 bytes. */
static void too_long(void)
{
	static const unsigned sizes[] = { 1519, 1532, 1533, 2000, 3068, 3069, 4000 };
	uint8_t f[4000];
	unsigned k, good = 0;

	if (!start())
		return;
	nic_frame(f, mac, nic_peer, sizeof f, 1);
	for (k = 0; k < sizeof sizes / sizeof *sizes; k++) {
		qt_send_frame("wire", f, sizes[k]);
		nic_send("wire", mac, NIC_MAX, 2 + k);
		good += nic_in(mac, NIC_MAX, 2 + k, 0) && info().rx_errors == k + 1;
	}
	qt_check(good == k, "%u of %u long frames are one error each and hurt no other", good, k);
	qt_unbind("udi_lance");
}

static void recovery(void)
{
	unsigned long before;
	uint8_t *d, f[NIC_MAX], got[2048];
	unsigned n, k, good, sent;
	udi_nic_info_cb_t i;

	if (!start())
		return;

	/* another device on the line */
	qt_check(both_ways(1), "frames pass");
	before = qt_interrupts("le");
	qt_check(!qt_unclaimed(), "all interrupts were the driver's");
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts("le") == before, "that of another device is refused");

	/* No answer from memory, says the LANCE. Its transmitter and receiver look
	 * well, so that nothing else can be the reason to start again. */
	qt_run(1100000);			/* the driver restarts once a second */
	mark();
	qt_inject("le", 0, LE_RDP, CSR0_MERR | 0x8000 | CSR0_TXON | CSR0_RXON, 1);
	qt_check(started_again(1500), "a memory error starts it again");
	qt_check(both_ways(11), "frames pass");

	/* The same after every start: the driver must not spin. */
	qt_run(1100000);
	qt_inject("le", 0, LE_RDP, CSR0_MERR | 0x8000 | CSR0_IDON | CSR0_TXON | CSR0_RXON, 1000);
	qt_run(5000000);
	n = 1000 - qt_injections_left();
	qt_inject("le", 0, LE_RDP, 0, 0);
	qt_check(n >= 9 && n <= 24, "one that stays: %u reads in 5 s, some for each second", n);
	qt_run(1100000);
	qt_check(both_ways(13), "frames pass");

	/* and says the DMA2. Its interrupt has no other cause. */
	qt_run(1100000);
	nic_send("wire", mac, 100, 20);
	qt_check(nic_in(mac, 100, 20, 0), "a frame");
	mark();
	qt_inject("le", 1, DMA_CSR, DMA_ID_DMA2 | DMA_INT_EN | DMA_ERR_PEND, 1);
	other_device = true;
	qt_check(QT_WAIT(!qt_injections_left(), 100), "an error of the DMA2");
	other_device = false;
	qt_check(started_again(100), "starts it again, too");
	qt_unclaimed();
	qt_check(both_ways(21), "frames pass");

	/* Half a frame, whose end does not come: the model stops the transmitter
	 * as a LANCE does. */
	qt_run(1100000);
	qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0);
	qt_run(1100000);
	d = ring(1, &n);
	set_word(d, 0, word(d + 8, 0));
	set_word(d, 2, 0xff00);
	set_word(d, 1, OWN | STP);
	mark();
	qt_write(SS5_LE + LE_RDP, 2, QT_BIG, CSR0_TDMD | CSR0_IENA);
	qt_check(started_again(100), "a transmitter that stops is started again at once");
	qt_check(!qt_receive_frame("wire", got, sizeof got, 10) && both_ways(31), "frames pass");

	/* A LANCE that says it is well and sends nothing. The reset below is one
	 * that the driver does not know of. It must not find out from CSR0, which
	 * reads well until the end. */
	qt_run(1100000);
	set_dma_reg(DMA_CSR, DMA_RESET);
	set_dma_reg(DMA_CSR, 0);
	set_dma_reg(DMA_BASE, 0);
	qt_inject("le", 0, LE_RDP, CSR0_IDON | CSR0_TXON | CSR0_RXON, 1000);
	/* as many as the client has control blocks: 16 fill the ring, 8 wait */
	for (n = 0; n < 100; n++) {
		nic_frame(f, nic_peer, mac, 700 + n, 40 + n);
		if (mk_nic_tx(0, f, 700 + n))
			break;
	}
	qt_check(n == 24 && !qt_receive_frame("wire", got, sizeof got, 1500), "%u frames do not leave", n);
	sent = info().tx_packets;
	qt_check(QT_WAIT(dma_reg(DMA_BASE) == 0xff000000, 4000) && qt_injections_left(), "the driver notices");
	qt_inject("le", 0, LE_RDP, 0, 0);
	for (k = good = 0; k < n; k++) {
		nic_frame(f, nic_peer, mac, 700 + k, 40 + k);
		good += qt_receive_frame("wire", got, sizeof got, 100) == 700 + k && !memcmp(f, got, 700 + k);
	}
	qt_check(good == n && !qt_receive_frame("wire", got, sizeof got, 100), "and sends %u after all, once and in order",
		 good);
	i = info();
	qt_check(i.tx_packets == sent + n && !i.tx_errors && !i.tx_discards, "it counts them once, too");

	/* The initialization does not finish: 100 reads, and one before the stop. */
	qt_run(1100000);
	qt_inject("le", 0, LE_RDP, CSR0_INIT, 101);
	mark();
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(!qt_injections_left(), 100),
		 "a LANCE that does not initialize");
	qt_check(started_again(2500) && both_ways(51), "gets another chance");
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_run(5000);
	qt_inject("le", 0, LE_RDP, CSR0_INIT, 100);
	qt_check(qt_nic_enable(0) == UDI_STAT_HW_PROBLEM, "enabling fails without one");
	qt_run(5000);
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 1000) && both_ways(61), "and then works");

	/* The interrupt is off, as if the driver had missed its event. */
	set_dma_reg(DMA_CSR, 0);
	nic_send("wire", mac, 100, 70);
	qt_check(QT_WAIT(dma_reg(DMA_CSR) & DMA_INT_EN, 1100) && nic_in(mac, 100, 70, 0),
		 "an interrupt that was turned off comes back, and its frame");
	qt_check(both_ways(71), "frames pass");
	nic_unbind("udi_lance", "wire", mac);
	check_stopped();
}

/* ---- bind ---------------------------------------------------------------- */

static void refused(void)
{
	const struct qt_attr address = ss5_changing.attrs[0];
	const struct qt_irq irq = ss5_changing.irqs[0];
	const struct qt_attr bad[] = {
		{ 0 },
		QT_BYTES("local-mac-address", 0x09, 0, 0x20, 1, 2, 3),
		QT_BYTES("local-mac-address", 0, 0, 0, 0, 0, 0),
		QT_BYTES("local-mac-address", 0x08, 0, 0x20, 1, 2),
		QT_STRING("local-mac-address", "8:0:20:1:2:3"),
	};
	unsigned k, bound = 0;

	if (!start())
		return;
	qt_unbind("udi_lance");
	for (k = 0; k < 5; k++) {
		ss5_changing.attrs[0] = k == 1 && qt_fault("good-address") ? address : bad[k];
		qt_rescan();
		bound += qt_bound("udi_lance");
	}
	ss5_changing.attrs[0] = address;
	qt_check(!bound, "a LANCE without an address, or with one of a group, is refused");
	ss5_changing.regs[1].size = 0;
	qt_rescan();
	qt_check(!qt_bound("udi_lance"), "and one without a DMA2");
	ss5_changing.regs[1].size = DMA_SIZE;
	memset(&ss5_changing.irqs[0], 0, sizeof irq);
	qt_rescan();
	qt_check(!qt_bound("udi_lance"), "and one without an interrupt");
	ss5_changing.irqs[0] = irq;
	qt_inject("le", 1, DMA_CSR, 0x80000000, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_lance") && !qt_injections_left(), "and one with another DMA controller");
	qt_inject("le", 0, LE_RDP, 0xffff, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_lance") && !qt_injections_left(), "and one that does not answer");
	qt_check(!qt_dma_in_use(), "nothing is left");

	/* The cable is the firmware's choice. */
	set_dma_reg(DMA_CSR, DMA_TP_AUI);
	qt_rescan();
	qt_check(start() && both_ways(1) && dma_reg(DMA_CSR) & DMA_TP_AUI, "the twisted pair port stays on");
	qt_unbind("udi_lance");
	qt_check(dma_reg(DMA_CSR) & DMA_TP_AUI, "also afterwards");
	check_stopped();
}

/* DMA memory on both sides of a 16 MiB boundary of the bus */
static void split(void)
{
	qt_check(!qt_bound("udi_lance") && !qt_dma_in_use(), "refused: not all memory has the same upper address bits");
}

/* ---- the cases ----------------------------------------------------------- */

#define NET	.links = { "wire" }, .args = QT_LIST("-nic", "socket,id=net,model=lance,fd={link:wire},mac=08:00:20:12:34:56")

const struct qt_case qt_cases[] = {
	{ .name = "ss5", .board = &ss5, .devices = QT_DEVICES(&ss5_le), NET, .run = ethernet },
	{ .name = "ss20", .board = &ss20, .devices = QT_DEVICES(&ss20_le), NET, .run = ethernet },
	{ .name = "filter", .board = &ss5, .devices = QT_DEVICES(&ss5_le), NET, .run = filter },
	{ .name = "link", .board = &ss5, .devices = QT_DEVICES(&ss5_le), NET, .run = link_state },
	{ .name = "damage", .board = &ss5, .devices = QT_DEVICES(&ss5_le), NET, .run = damage },
	{ .name = "too-long", .board = &ss5, .devices = QT_DEVICES(&ss5_le), NET, .run = too_long },
	{ .name = "recovery", .board = &ss5, .devices = QT_DEVICES(&ss5_shared), NET, .run = recovery },
	{ .name = "refused", .board = &ss5, .devices = QT_DEVICES(&ss5_changing), NET, .run = refused },
	{ .name = "split", .board = &ss5_split, .devices = QT_DEVICES(&ss5_le), NET, .run = split },
	{0}
};
