/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers and messages of the Rocker switch. PROVENANCE.md has the sources.
 * Everything is little-endian, except for what the switch compares with
 * packets, which is in network order. */
#ifndef ROCKER_HW_H
#define ROCKER_HW_H

/* ---- BAR 0 -------------------------------------------------------------- */
#define REG_SIZE	0x2000
#define R_BOGUS		0x0000	/* reads as BOGUS_VALUE */
#define  BOGUS_VALUE	0xDEADBABEUL
#define R_TEST		0x0010	/* reads as twice what was written */
#define R_CONTROL	0x0300
#define  CONTROL_RESET	1
#define R_PORT_COUNT	0x0304
#define R_LINK		0x0310	/* 64 bits: port n is bit n, from 1 on */
#define R_ENABLE	0x0318	/* the same */
#define R_SWITCH_ID	0x0320	/* 64 bits */

/* The lower half of a 64-bit register has to be written first. */
#define R_RING(n)	(0x1000 + 32 * (n))
#define RING_ADDR	0x00	/* 64 bits */
#define RING_SIZE	0x08	/* entries */
#define RING_HEAD	0x0C	/* ours */
#define RING_TAIL	0x10	/* the switch's */
#define RING_CTRL	0x14
#define  RING_RESET	1
#define RING_CMD	0
#define RING_EVENT	1
#define RING_TX(i)	(2 + 2 * (i))	/* i counts from 0 */
#define RING_RX(i)	(3 + 2 * (i))

#define MAX_PORTS	62

/* ---- descriptors -------------------------------------------------------- */
#define DESC_SIZE	32
#define D_ADDR		0	/* 64 bits: the message */
#define D_BUF_SIZE	16	/* 16 bits: room for it */
#define D_TLV_SIZE	18	/* 16 bits: its length */
#define D_COMP		30	/* 16 bits */
#define  COMP_DONE	0x8000
#define  COMP_ERROR	0x7FFF

/* ---- messages ----------------------------------------------------------- */
/* A message is a list of items, and an item can be a list itself. Each has a
 * 32-bit type, the 16-bit length of header and value, and 16 bits of
 * nothing. The next one starts at a multiple of eight. */
#define TLV_HDR		8

#define TLV_CMD_TYPE		1	/* 16 bits */
#define  CMD_GET_PORT		1
#define  CMD_SET_PORT		2
#define  CMD_FLOW_ADD		3
#define  CMD_GROUP_ADD		7
#define TLV_CMD_INFO		2	/* list */

/* port settings, in TLV_CMD_INFO */
#define TLV_PORT_PPORT		1	/* 32 bits, from 1 on */
#define TLV_PORT_SPEED		2	/* 32 bits, Mb/s */
#define TLV_PORT_DUPLEX		3	/* 8 bits */
#define TLV_PORT_MAC		5
#define TLV_PORT_MODE		6	/* 8 bits */
#define  MODE_OF_DPA		0
#define TLV_PORT_LEARNING	7	/* 8 bits */

/* flows and groups, in TLV_CMD_INFO. (N): network order */
#define TLV_TABLE		1	/* 16 bits */
#define  TABLE_INGRESS		0
#define  TABLE_VLAN		10
#define  TABLE_TERM_MAC		20
#define  TABLE_ACL		60
#define TLV_PRIORITY		2	/* 32 bits, the highest wins */
#define TLV_HARDTIME		3	/* 32 bits, 0: for ever */
#define TLV_COOKIE		5	/* 64 bits, the flow's name */
#define TLV_IN_PPORT		6	/* 32 bits */
#define TLV_IN_PPORT_MASK	7	/* 32 bits */
#define TLV_OUT_PPORT		8	/* 32 bits */
#define  PPORT_CPU		0
#define TLV_GOTO_TABLE		9	/* 16 bits */
#define TLV_GROUP_ID		10	/* 32 bits */
#define TLV_VLAN_ID		14	/* 16 bits (N) */
#define TLV_VLAN_ID_MASK	15	/* 16 bits (N) */
#define TLV_NEW_VLAN_ID		19	/* 16 bits (N) */
#define TLV_ETHERTYPE		23	/* 16 bits (N), 0: any */
#define TLV_POP_VLAN		59	/* 8 bits */

/* An "L2 interface" group sends to one port. */
#define GROUP_L2(vlan, pport)	((udi_ubit32_t)(vlan) << 16 | (pport))

/* transmit */
#define TLV_TX_FRAGS		5	/* list of TLV_TX_FRAG */
#define TLV_TX_FRAG		1	/* list */
#define TLV_TX_FRAG_ADDR	1	/* 64 bits */
#define TLV_TX_FRAG_LEN		2	/* 16 bits */

/* receive */
#define TLV_RX_FRAG_ADDR	3	/* 64 bits */
#define TLV_RX_FRAG_MAX		4	/* 16 bits: room for the frame */
#define TLV_RX_FRAG_LEN		5	/* 16 bits: the switch's answer */

#endif
