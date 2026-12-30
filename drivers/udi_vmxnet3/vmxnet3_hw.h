/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vmxnet3/vmxnet3_hw.h -- the device interface of VMware's
 * vmxnet3 network adapter, revision 1, as far as the driver uses it. See
 * PROVENANCE.md for the sources. All registers are 32 bits wide. Everything in
 * memory is little endian and given here as byte offsets.
 */
#ifndef VMXNET3_HW_H
#define VMXNET3_HW_H

/* ---- BAR 0: written often ----------------------------------------------- */
#define R_IMR		0x000	/* interrupt 0: 1 masks, 0 unmasks */
#define R_TXPROD	0x600	/* transmit queue 0: next free descriptor */
#define R_RXPROD	0x800	/* receive queue 0, ring 0 */

/* ---- BAR 1: configuration ----------------------------------------------- */
#define R_VRRS		0x00	/* device revisions: read a mask, write one */
#define R_UVRS		0x08	/* the same for the "UPT" interface version */
#define R_DSAL		0x10	/* address of the shared area, low half first */
#define R_DSAH		0x18
#define R_CMD		0x20	/* write a command, read its answer */
#define R_MACL		0x28	/* the current address, bytes 0-3 */
#define R_MACH		0x30	/* bytes 4 and 5 */
#define R_ICR		0x38	/* INTx cause. A read clears and masks it */
#define R_ECR		0x40	/* write events to clear them */
#define REG_SIZE	0x1000	/* of either BAR */

/* commands: the high half says whether there is an answer */
#define CMD_SET		0xCAFE
#define  SET_ACTIVATE	0	/* does answer: 0 is success */
#define  SET_QUIESCE	1
#define  SET_RESET	2
#define  SET_RX_MODE	3
#define  SET_MAC_FILTER	4
#define  SET_VLAN_FILTER 5
#define CMD_GET		0xF00D
#define  GET_QSTATUS	0	/* into the queue descriptors */
#define  GET_STATS	1	/* into the queue descriptors */
#define  GET_LINK	2	/* bit 0: up. 31:16: Mb/s */
#define  GET_PERM_MACL	3
#define  GET_PERM_MACH	4
#define  GET_INTR_CONF	8	/* 1:0 type, 3:2 mask mode */
#define   INTR_MASK_MODE(v) (((v) >> 2) & 3)
#define   INTR_MASK_AUTO 0

/* ---- the shared area ---------------------------------------------------- */
#define DS_MAGIC	0
#define  DS_MAGIC_VALUE	0xBABEFEE1UL
#define DS_DRV_VERSION	8
#define DS_GUEST_OS	12	/* 1:0 word size, 5:2 kind of system */
#define  GUEST_32BIT	1
#define  GUEST_64BIT	2
#define DS_REVISION	16	/* the ones selected in R_VRRS and R_UVRS */
#define DS_UPT_VERSION	20
#define DS_FEATURES	24	/* 64 bits: offloads */
#define DS_DRV_DATA	32	/* for the hypervisor's debugger: none */
#define DS_QUEUES	40	/* address of the queue descriptors */
#define DS_DRV_DATA_LEN	48
#define DS_QUEUES_LEN	52
#define DS_MTU		56
#define DS_MAX_RX_SG	60	/* 16 bits: receive buffers per frame */
#define DS_N_TXQ	62	/* 8 bits */
#define DS_N_RXQ	63	/* 8 bits */
#define DS_AUTO_MASK	80	/* 8 bits: a read of R_ICR also masks */
#define DS_N_INTR	81	/* 8 bits */
#define DS_EVENT_INTR	82	/* 8 bits: the interrupt for events */
#define DS_INTR_LEVEL	83	/* 8 bits for each interrupt: moderation */
#define  LEVEL_ADAPTIVE	8
#define DS_INTR_CTRL	108
#define  INTR_ALL_OFF	1
#define DS_RX_MODE	120
#define  RXM_UCAST	0x01
#define  RXM_MCAST	0x02	/* those in the table */
#define  RXM_BCAST	0x04
#define  RXM_ALLMULTI	0x08
#define  RXM_PROMISC	0x10
#define DS_MCAST_LEN	124	/* 16 bits, in bytes */
#define DS_MCAST	128	/* address of the table: 6 bytes an entry */
#define DS_VLANS	136	/* a bit for each VLAN to receive */
#define  VLANS_LEN	512
#define DS_EVENTS	696	/* written by the device */
#define  EV_RXQ_ERROR	0x01
#define  EV_TXQ_ERROR	0x02
#define  EV_LINK	0x04
#define DS_SIZE		720

/* ---- queue descriptors: all transmit queues, then all receive queues ---- */
#define Q_ALIGN		128
#define Q_SIZE		256
#define TQ_RING		16
#define TQ_DATA_RING	24	/* copies of headers: not used */
#define TQ_COMP		32
#define TQ_RING_LEN	56	/* these are numbers of entries */
#define TQ_DATA_LEN	60
#define TQ_COMP_LEN	64
#define RQ_USE_PROD	0	/* 8 bits, by the device: write R_RXPROD */
#define RQ_RING0	16
#define RQ_RING1	24
#define RQ_COMP		32
#define RQ_RING0_LEN	56
#define RQ_RING1_LEN	60
#define RQ_COMP_LEN	64
#define Q_INTR		72	/* 8 bits: the interrupt of this queue */
#define Q_STOPPED	80	/* 8 bits */
#define Q_ERROR		84
#define TQ_STAT_ERROR	152	/* 64 bits, since activation */
#define TQ_STAT_DISCARD	160
#define RQ_STAT_NOBUF	152

/* ---- rings -------------------------------------------------------------- */
/*
 * A descriptor belongs to the device while its generation bit has the value
 * of the device's current pass over the ring: 1 in the first pass, then
 * alternating. Completions work the same way in the other direction.
 */
#define DESC_SIZE	16
#define RING_ALIGN_BITS	9
#define RING_MULTIPLE	32	/* of entries */

/* transmit: address (64 bits), length and generation, flags */
#define TXD_LEN		8	/* 14 bits */
#define TXD_GEN_BYTE	9
#define  TXD_GEN_SHIFT	6
#define TXD_FLAGS	12
#define  TXD_EOP	0x1000UL
#define  TXD_CQ		0x2000UL	/* report completion */

/* receive: address (64 bits), length, kind and generation */
#define RXD_LEN		8	/* 14 bits. Kind 0: a frame starts here */
#define RXD_GEN_BYTE	11
#define  RXD_GEN	0x80

/* completions */
#define COMP_INDEX	0	/* 12 bits: the descriptor */
#define  COMP_INDEX_MASK 0xFFFUL
#define COMP_GEN_BYTE	15
#define  COMP_GEN_SHIFT	7
#define  RXC_EOP	0x4000UL	/* in the index word */
#define  RXC_SOP	0x8000UL
#define  RXC_RING(v)	(((v) >> 16) & 0x3FF)	/* 0: ring 0 of queue 0 */
#define RXC_LEN		8
#define  RXC_LEN_MASK	0x3FFFUL
#define  RXC_ERROR	0x4000UL

#endif
