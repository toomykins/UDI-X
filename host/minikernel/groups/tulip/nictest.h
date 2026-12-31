/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Checks for a pair of Ethernet cards. "user" is on QEMU's user network, which
 * answers ARP and ICMP. "wire" ends at wire.py on the host, which makes and
 * checks every frame. The groups tulip and ne2k use this.
 *
 * A test frame is: destination, source, type 0x88B5 (for local experiments),
 * a 16-bit number, then bytes 16 to the end of the pattern with that seed.
 * Frames from the guest have the top bit of the number set.
 *
 * All functions that return int return 0 after they have reported a failure.
 */
#ifndef NICTEST_H
#define NICTEST_H

#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "nicctl.h"

#define MS		5000UL
#define MAX_FRAME	1514U

/* The test sets these. The MAC addresses of the cards end in wire_mac and
 * host_mac, which wire.py also has. */
extern const char *nic_driver;
extern mk_u8 user_mac[6], wire_mac[6], host_mac[6];
extern const mk_pci_dev_t *user_pci, *wire_pci;
/* Frames that the receive ring can hold. 32 unless the test and drive.py set it
 * to something else that divides 608. */
extern unsigned nic_batch;
extern unsigned nic_blocks;		/* transmit control blocks of the driver */
extern unsigned nic_mbps;		/* what the driver reports: 100 */
extern int nic_full;			/* 1 */
extern int nic_shared;			/* 1: both cards have one interrupt line */
extern unsigned nic_bar;		/* config register of the BAR in use */
/* The wire card is stopped and asks for no interrupt; else report. */
extern int (*nic_off)(const char *what);
extern int (*nic_gone)(void);		/* its registers read as all ones or 0 */

extern int user, wire;			/* NIC numbers */
extern mk_u8 out[2048], in[2048];

int	nic_with(const mk_u8 *mac);
int	wire_up(void);			/* for mk_wait() */
int	send_out(int nic, unsigned len);		/* out[] */
void	make_test(unsigned seq, unsigned len);		/* a test frame in out[] */
int	send_test(unsigned seq, unsigned len);		/* to the host */
unsigned receive(unsigned long ms);	/* a test frame to in[]: its length, or 0 */
unsigned number(void);			/* of that frame */
int	expect(const char *what, unsigned seq, unsigned len);
int	exchange(const char *what);	/* one frame each way */
int	all_blocks(const char *what, int count);
int	ping(unsigned len, mk_u16 seq);
int	control(int command, const mk_u8 *addrs, unsigned count, unsigned indicator, int want);
/* The driver returns this address for UDI_NIC_GET_CURR_MAC or _FACT_MAC. */
int	address(int command, const mk_u8 *want);
int	filtered(const char *mode, unsigned want);

/* Whole tests, the same for both cards. */
int	found(void);			/* both cards bound, with a link */
int	binding(void);
int	user_net(void);
int	lengths(void);
int	duplex(void);
int	reset(void);
int	down_and_up(void);
int	reload(void);
int	absent_card(void);
int	unbind(void);

#endif
