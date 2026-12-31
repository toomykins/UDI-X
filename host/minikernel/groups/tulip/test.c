/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two 21143 cards through shrkudi and the network mapper. See nictest.h. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "nictest.h"

#define CSR(n)		(*(volatile mk_u32 *)(regs + 8 * (n)))
#define RUNNING		0x2002U		/* ST and SR in CSR6 */
#define SUMMARY		0x18000U	/* in CSR5 and CSR7 */
#define OWN		0x80000000U	/* RDES0 */
#define ERROR		0x8000U
#define FIRST		0x200U
#define LAST		0x100U
#define DESCS		128U		/* 32 bytes each */
#define BLOCKS		48		/* the driver's default for both directions */

const char *nic_driver = "shrkudi";
mk_u8 user_mac[6] = { 0x52, 0x54, 0, 0x21, 0x14, 0x3A };
mk_u8 wire_mac[6] = { 0x52, 0x54, 0, 0x21, 0x14, 0x3B };
mk_u8 host_mac[6] = { 0x52, 0x54, 0, 0x21, 0x14, 0xFE };
const mk_pci_dev_t *user_pci, *wire_pci;
static volatile mk_u8 *regs;		/* wire's, for looking behind the driver */

/* Frames below the Ethernet minimum, and above the maximum. */
static int
odd_lengths(void)
{
	static const mk_u16 lens[] = { 16, 17, 42, 59, 16 };
	struct net_info a, b;
	unsigned k;

	if (net_info(wire, &a) != 0)
		return mk_fail("odd lengths: no statistics");
	for (k = 0; k < sizeof lens / sizeof lens[0]; k++)
		if (!send_test(100 + k, lens[k]))
			return 0;
	if (!mk_host("odd lengths", 0, 0) ||
	    !expect("odd lengths", 1, 42) || !expect("odd lengths", 5, 60))
		return 0;
	if (net_info(wire, &b) != 0 || b.rx - a.rx != 2 || b.rx_errors - a.rx_errors != 3)
		return mk_fail("odd lengths: %lu frames, %lu errors", b.rx - a.rx,
			       b.rx_errors - a.rx_errors);
	return mk_pass("wire: short frames both ways, 1515 to 2000 bytes dropped and counted");
}

/* Nothing takes frames until the ring is full. */
static int
overflow(void)
{
	mk_u64 end = mk_ticks + MS;
	struct net_info a, b;
	unsigned k;

	mk_udi_run(20);
	if (net_info(wire, &a) != 0 || !mk_host("burst", 0, 0))
		return 0;
	while (!(CSR(5) & 0x80)) {		/* RU; UDI stands still */
		if (mk_ticks > end)
			return mk_fail("overflow: status %x", CSR(5));
		mk_idle();
	}
	for (k = 0; k < BLOCKS; k++)
		if (!expect("overflow", k, 1514))
			return 0;
	if (net_info(wire, &b) != 0 || b.rx_overruns == a.rx_overruns)
		return mk_fail("overflow: not counted");
	while (receive(100))			/* a late part of the burst */
		;
	return exchange("overflow") &&
	       mk_pass("wire: %d frames kept when the ring overflows, then it goes on", BLOCKS);
}

static int
filter(void)
{
	static const mk_u8 group1[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0x01 };
	static const mk_u8 bad[2][6] = { { 1, 2, 3, 4, 5, 6 }, { 0 } };
	mk_u8 list[16][6], other[6];
	unsigned k;

	memset(list, 0, sizeof list);
	memcpy(list[0], group1, 6);
	memcpy(list[1], group1, 6);
	memcpy(other, wire_mac, 6);
	other[5] = 0x77;
	/* one changed address, then the complete list */
	if (!filtered("normal", 0x25) ||
	    !control(UDI_NIC_ADD_MULTI, list[0], 2, 1, UDI_OK) ||
	    !filtered("one group", 0x2D) ||
	    !control(UDI_NIC_ALLMULTI_ON, 0, 0, 0, UDI_OK) ||
	    !filtered("all groups", 0x3D) ||
	    !control(UDI_NIC_PROMISC_ON, 0, 0, 0, UDI_OK) ||
	    !filtered("promiscuous", 0x3F) ||
	    net_ctrl(wire, UDI_NIC_HW_RESET, 0, 0, 0) != UDI_OK || !mk_wait(wire_up, MS) ||
	    !filtered("promiscuous after a reset", 0x3F) ||
	    !control(UDI_NIC_ALLMULTI_OFF, 0, 0, 0, UDI_OK) ||
	    !control(UDI_NIC_PROMISC_OFF, 0, 0, 0, UDI_OK) ||
	    !filtered("one group again", 0x2D) ||
	    !control(UDI_NIC_DEL_MULTI, list[0], 1, 1, UDI_OK) ||
	    !filtered("no group", 0x25))
		return 0;
	/* 14 groups fit, 15 do not. */
	for (k = 0; k < 16; k++) {
		memcpy(list[k], group1, 6);
		list[k][5] = (mk_u8)(0x10 + k);
	}
	memcpy(list[14], group1, 6);
	if (!control(UDI_NIC_ADD_MULTI, list[0], 15, 1, UDI_OK) ||
	    !filtered("14 groups", 0x2D) ||
	    !control(UDI_NIC_ADD_MULTI, list[0], 16, 1, UDI_OK) ||
	    !filtered("15 groups", 0x3D) ||
	    !control(UDI_NIC_DEL_MULTI, list[0], 1, 1, UDI_OK) ||
	    !filtered("no group again", 0x25))
		return 0;
	/* Another station address, and two that no station can have. */
	if (!control(UDI_NIC_SET_CURR_MAC, other, 1, 0, UDI_OK) || !mk_host("other", 0, 0) ||
	    !expect("new address", 2, 60) ||
	    !address(UDI_NIC_GET_CURR_MAC, other) ||
	    !address(UDI_NIC_GET_FACT_MAC, wire_mac) ||
	    !control(UDI_NIC_SET_CURR_MAC, bad[0], 1, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !control(UDI_NIC_SET_CURR_MAC, bad[1], 1, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !control(UDI_NIC_SET_CURR_MAC, wire_mac, 1, 0, UDI_OK) ||
	    !address(UDI_NIC_GET_CURR_MAC, wire_mac) ||
	    !filtered("own address again", 0x25))
		return 0;
	return mk_pass("wire: receive filter in ten states, and another station address");
}

/* ---- faults, made behind the driver's back --------------------------------------- */

/* Change the status of a frame after it has arrived and before the driver sees
 * it: the frame must be dropped, and its buffer used again. */
static int
bad_status(mk_u32 clear, mk_u32 set)
{
	volatile mk_u32 *ring = (volatile mk_u32 *)(mk_uptr)CSR(3);
	mk_u64 end = mk_ticks + MS;
	struct net_info a, b;
	unsigned k = 0;

	mk_udi_run(20);
	if (net_info(wire, &a) != 0 || !mk_host("one frame", 0, 0))
		return 0;
	while ((ring[8 * k] & OWN) || !ring[8 * k]) {	/* UDI stands still */
		k = (k + 1) % DESCS;
		if (mk_ticks > end)
			return mk_fail("bad status: no frame came");
	}
	ring[8 * k] = (ring[8 * k] & ~clear) | set;
	if (receive(100))
		return mk_fail("bad status -%x +%x: frame delivered", clear, set);
	if (net_info(wire, &b) != 0 || b.rx != a.rx || b.rx_errors - a.rx_errors != 1)
		return mk_fail("bad status -%x +%x: %lu frames, %lu errors", clear, set,
			       b.rx - a.rx, b.rx_errors - a.rx_errors);
	return exchange("bad status");
}

static int
bad_statuses(void)
{
	return bad_status(0, ERROR) && bad_status(0, 0x3FFF0000) &&	/* 16383 bytes */
	       bad_status(0x3FFF0000, 0x30000) &&		/* less than a checksum */
	       bad_status(FIRST, 0) && bad_status(LAST, 0) &&
	       mk_pass("wire: five kinds of bad receive status, each frame dropped");
}

static int
stalled_transmitter(void)
{
	mk_u64 end = mk_ticks + 15000;
	struct net_info a, b;

	if (net_info(wire, &a) != 0)
		return 0;
	CSR(6) &= ~0x2000U;
	if (!send_test(300, 60))
		return 0;
	do {
		mk_udi_run(20);
		if (net_info(wire, &b) != 0)
			return mk_fail("stall: no statistics");
	} while (b.tx_errors == a.tx_errors && mk_ticks < end);
	if (!mk_wait(wire_up, MS) || (CSR(6) & RUNNING) != RUNNING)
		return mk_fail("stall: not restarted, CSR6 %x", CSR(6));
	return all_blocks("stall", BLOCKS) && exchange("stall") &&
	       mk_pass("wire: stalled transmitter found and restarted");
}

static int
off(const char *what)
{
	return (!(CSR(6) & RUNNING) && !(CSR(5) & CSR(7) & SUMMARY)) ||
	       mk_fail("%s: CSR5 %x, CSR6 %x, CSR7 %x", what, CSR(5), CSR(6), CSR(7));
}

static int gone(void) { return CSR(0) == 0xFFFFFFFFU || (!CSR(0) && !CSR(5)); }

static void
test(void)
{
	mk_udi_report();
	wire_pci = mk_pci_by_id(0x1011, 0x19, 0);
	user_pci = mk_pci_by_id(0x1011, 0x19, 1);
	if (!wire_pci || !user_pci) {
		mk_fail("cards missing");
		return;
	}
	regs = mk_mmio_map(wire_pci->bar[1].base, 0x80);
	nic_bar = 0x14;
	nic_blocks = BLOCKS;
	nic_off = off;
	nic_gone = gone;
	(void)(binding() && user_net() && lengths() && odd_lengths() && overflow() &&
	       duplex() && filter() && bad_statuses() && stalled_transmitter() && reset() &&
	       down_and_up() && reload() && absent_card() && unbind());
}

MK_GROUP = { .name = "tulip", .test = test };
