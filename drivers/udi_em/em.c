/*
 * drivers/udi_em/em.c -- UDI network driver (ND) for the Intel PRO/1000
 * family: 8254x (82540/82541/82544/82545/82546/82547), 8257x (82571,
 * 82572, 82573, 82574, 82583) and the ICH8/9/10 and PCH integrated MACs
 * (82566, 82567, 82577, 82578, 82579, I217, I218, I219).  Strict ISO C90,
 * one region, provides udi_nic.
 *
 * Tested against QEMU 8.2's e1000 (82540EM), e1000-82545em,
 * e1000-82544gc and e1000e (82574L) only.  Everything else is written
 * from the datasheets and from FreeBSD's e1000 shared code and is
 * UNTESTED on physical hardware.
 *
 * Sources: Intel's public documentation (8254x Software Developer's
 * Manual, 82574 datasheet, I217/I219 datasheets) for the register model
 * and the legacy descriptors; the ICH/PCH bring-up steps (software flag,
 * ULP exit through the ME, LANPHYPC toggle, forced SMBus, reset with the
 * PHY) follow FreeBSD sys/dev/e1000/e1000_ich8lan.c and the per-family
 * transmit settings follow sys/dev/e1000/if_em.c, both BSD-3-Clause:
 *
 *   Copyright (c) 2001-2020, Intel Corporation.  All rights reserved.
 *   Redistribution and use in source and binary forms, with or without
 *   modification, are permitted provided that the following conditions
 *   are met: 1. Redistributions of source code must retain the above
 *   copyright notice, this list of conditions and the following
 *   disclaimer.  2. Redistributions in binary form must reproduce the
 *   above copyright notice, this list of conditions and the following
 *   disclaimer in the documentation and/or other materials provided with
 *   the distribution.  3. Neither the name of the Intel Corporation nor
 *   the names of its contributors may be used to endorse or promote
 *   products derived from this software without specific prior written
 *   permission.  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 *   CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES ... ARE
 *   DISCLAIMED.  (Full text: PROVENANCE.md.)
 *
 * No code was copied: the sequences were re-expressed as register
 * scripts.  The register-script interpreter and the UDI skeleton come
 * from this project's drivers/udi_atl1e.
 *
 * The rest:
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause (see
 * em_hw.h for the text).
 *
 * Structure
 *   Register access goes through one generic PIO trans list (vm_list), a
 *   "register script" interpreter: the region builds a script of 16-byte
 *   entries {op, offset, a, b} in movable memory and runs it with one
 *   udi_pio_trans.  Ops: write 8/16/32, read 32 (into the entry), poll
 *   32 (mask/expect, bounded), read-modify-write 32, wait, end.  A wait
 *   ends the trans with result 1 and the region resumes the script from
 *   a UDI timer; a poll that runs out is retried every millisecond until
 *   the run's budget is spent.  Engines (each a gcb + script memory) keep
 *   independent flows apart: CTRL (probe, bring-up, link, filter, reset,
 *   teardown), TX (tail doorbell), RX (tail doorbell).
 *
 *   Interrupts: the preprocessing list reads ICR (read to clear) and
 *   returns ICR & EM_IMS_USED as the event's intr_result, or unclaimed.
 *
 *   DMA: 4 KiB grants below 4 GiB.  Grant 0 holds both rings (TX at 0,
 *   RX at 2048, legacy 16-byte descriptors).  Then EM_NRXD / 2 grants of
 *   two 2 KiB receive buffers, and EM_NTXD / 2 grants of two 2 KiB
 *   transmit slots.  Frames are copied both ways (udi_buf data is not
 *   reachable by the device on the original host).  Descriptor i always uses buffer
 *   or slot i.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "em_hw.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define EM_META_BUS	1
#define EM_META_NIC	2

#define EM_OPS_DEV	1
#define EM_OPS_CTRL	2
#define EM_OPS_TX	3
#define EM_OPS_RX	4
#define EM_OPS_IRQ	5

#define EM_CB_BUS_BIND		1
#define EM_CB_INTR		2
#define EM_CB_INTR_EVENT	3
#define EM_CB_NIC_STATUS	4
#define EM_CB_NIC_TX		5
#define EM_CB_GCB		6
#define EM_CB_INTR_DETACH	7

/* ---- sizes ------------------------------------------------------------ */

#ifndef EM_NRXD
#define EM_NRXD		32	/* receive descriptors = buffers (8..128) */
#endif
#ifndef EM_NTXD
#define EM_NTXD		32	/* transmit descriptors = slots (8..128) */
#endif
#if (EM_NRXD % 8) != 0 || EM_NRXD < 8 || EM_NRXD > 64
#error "EM_NRXD: a multiple of 8, 8..64 (RDLEN is in 128-byte units; the region data must fit 4000 bytes)"
#endif
#if (EM_NTXD % 8) != 0 || EM_NTXD < 8 || EM_NTXD > 64
#error "EM_NTXD: a multiple of 8, 8..64"
#endif
#define EM_GRANT	4096
#define EM_BUFSZ	2048
#define EM_RXRING_OFF	2048
#define EM_G_RXBUF	1			/* first RX buffer grant */
#define EM_G_TXBUF	(1 + EM_NRXD / 2)	/* first TX slot grant */
#define EM_NGRANT	(1 + EM_NRXD / 2 + EM_NTXD / 2)
#define EM_NTXCB	(EM_NTXD - 1)		/* the ring keeps one free */
#define EM_MAX_FRAME	1514			/* without FCS, no VLAN */
#define EM_MIN_FRAME	14
#define EM_NUM_INTR_EVENT_CBS	4
#define EM_MAX_MCAST	128	/* hashed; more turns on all-multicast */
#define EM_MTA_MAX	128

#ifndef EM_TICK_MS
#define EM_TICK_MS	500
#endif
#define EM_TX_WATCHDOG	6
#ifndef EM_DIAG
#define EM_DIAG		0	/* 1: log the state every tick */
#endif	/* ticks without TX progress, link up */

/* ---- device families -------------------------------------------------- */

#define F_8254X_OLD	1	/* 82544: no EERD */
#define F_8254X_E8	2	/* 82540/82545/82546: EERD addr<<8, done 4 */
#define F_8254X_E2	3	/* 82541/82547: EERD addr<<2, done 1 */
#define F_8257X		4	/* 82571/82572/82573/82574/82583 */
#define F_ICH		5	/* ICH8/9/10 (82566/82567) */
#define F_PCH		6	/* 82577/82578 */
#define F_PCH2		7	/* 82579 */
#define F_PCH_LPT	8	/* I217/I218 */
#define F_PCH_SPT	9	/* I219 (SPT and later) */

/* per-device flags */
#define DF_TESTED	0x01	/* run against QEMU */
#define DF_FAST		0x02	/* 10/100 only (ICH IFE parts) */
#define DF_NO_ULP	0x04	/* LPT parts without ULP (I217, I218 LM2/V2) */
#define DF_82571	0x08	/* 82571/82572: TARC speed-mode bit */
#define DF_82574	0x10	/* 82574/82583: TARC errata bit, ACK_DIS */
#define DF_82547	0x20	/* 82547: TX FIFO hang workaround not ported */

typedef struct {
	udi_ubit16_t	id;
	udi_ubit8_t	fam;
	udi_ubit8_t	flags;
} em_dev_t;

static const em_dev_t em_devs[] = {
	{ 0x1008, F_8254X_OLD, 0 },		/* 82544EI copper */
	{ 0x100C, F_8254X_OLD, DF_TESTED },	/* 82544GC copper (QEMU) */
	{ 0x100D, F_8254X_OLD, 0 },		/* 82544GC LOM */
	{ 0x100E, F_8254X_E8, DF_TESTED },	/* 82540EM (QEMU e1000) */
	{ 0x1015, F_8254X_E8, 0 },		/* 82540EM LOM */
	{ 0x1016, F_8254X_E8, 0 },		/* 82540EP LOM */
	{ 0x1017, F_8254X_E8, 0 },		/* 82540EP */
	{ 0x101E, F_8254X_E8, 0 },		/* 82540EP LP */
	{ 0x100F, F_8254X_E8, DF_TESTED },	/* 82545EM copper (QEMU) */
	{ 0x1026, F_8254X_E8, 0 },		/* 82545GM copper */
	{ 0x1010, F_8254X_E8, 0 },		/* 82546EB copper */
	{ 0x101D, F_8254X_E8, 0 },		/* 82546EB quad copper */
	{ 0x1079, F_8254X_E8, 0 },		/* 82546GB copper */
	{ 0x108A, F_8254X_E8, 0 },		/* 82546GB PCIe */
	{ 0x1099, F_8254X_E8, 0 },		/* 82546GB quad copper */
	{ 0x10B5, F_8254X_E8, 0 },		/* 82546GB quad copper KSP3 */
	{ 0x1013, F_8254X_E2, 0 },		/* 82541EI */
	{ 0x1018, F_8254X_E2, 0 },		/* 82541EI mobile */
	{ 0x1014, F_8254X_E2, 0 },		/* 82541ER LOM */
	{ 0x1078, F_8254X_E2, 0 },		/* 82541ER */
	{ 0x1076, F_8254X_E2, 0 },		/* 82541GI */
	{ 0x107C, F_8254X_E2, 0 },		/* 82541GI LF */
	{ 0x1077, F_8254X_E2, 0 },		/* 82541GI mobile */
	{ 0x1019, F_8254X_E2, DF_82547 },	/* 82547EI */
	{ 0x101A, F_8254X_E2, DF_82547 },	/* 82547EI mobile */
	{ 0x1075, F_8254X_E2, DF_82547 },	/* 82547GI */
	{ 0x105E, F_8257X, DF_82571 },		/* 82571EB copper */
	{ 0x10A4, F_8257X, DF_82571 },		/* 82571EB quad copper */
	{ 0x10BC, F_8257X, DF_82571 },		/* 82571EB quad copper LP */
	{ 0x10D5, F_8257X, DF_82571 },		/* 82571PT quad copper */
	{ 0x107D, F_8257X, DF_82571 },		/* 82572EI copper */
	{ 0x10B9, F_8257X, DF_82571 },		/* 82572EI */
	{ 0x108B, F_8257X, 0 },			/* 82573E */
	{ 0x108C, F_8257X, 0 },			/* 82573E IAMT */
	{ 0x109A, F_8257X, 0 },			/* 82573L */
	{ 0x10D3, F_8257X, DF_82574 | DF_TESTED },	/* 82574L (QEMU e1000e) */
	{ 0x10F6, F_8257X, DF_82574 },		/* 82574LA */
	{ 0x150C, F_8257X, DF_82574 },		/* 82583V */
	{ 0x1049, F_ICH, 0 },			/* ICH8 IGP M AMT */
	{ 0x104A, F_ICH, 0 },			/* ICH8 IGP AMT */
	{ 0x104B, F_ICH, 0 },			/* ICH8 IGP C */
	{ 0x104C, F_ICH, DF_FAST },		/* ICH8 IFE */
	{ 0x10C4, F_ICH, DF_FAST },		/* ICH8 IFE GT */
	{ 0x10C5, F_ICH, DF_FAST },		/* ICH8 IFE G */
	{ 0x104D, F_ICH, 0 },			/* ICH8 IGP M */
	{ 0x1501, F_ICH, 0 },			/* ICH8 82567V-3 */
	{ 0x10BF, F_ICH, 0 },			/* ICH9 IGP M */
	{ 0x10F5, F_ICH, 0 },			/* ICH9 IGP M AMT */
	{ 0x10CB, F_ICH, 0 },			/* ICH9 IGP M V */
	{ 0x10BD, F_ICH, 0 },			/* ICH9 IGP AMT */
	{ 0x10E5, F_ICH, 0 },			/* ICH9 BM */
	{ 0x294C, F_ICH, 0 },			/* ICH9 IGP C */
	{ 0x10C0, F_ICH, DF_FAST },		/* ICH9 IFE */
	{ 0x10C3, F_ICH, DF_FAST },		/* ICH9 IFE GT */
	{ 0x10C2, F_ICH, DF_FAST },		/* ICH9 IFE G */
	{ 0x10CC, F_ICH, 0 },			/* ICH10 R BM LM */
	{ 0x10CD, F_ICH, 0 },			/* ICH10 R BM LF */
	{ 0x10CE, F_ICH, 0 },			/* ICH10 R BM V */
	{ 0x10DE, F_ICH, 0 },			/* ICH10 D BM LM */
	{ 0x10DF, F_ICH, 0 },			/* ICH10 D BM LF */
	{ 0x1525, F_ICH, 0 },			/* ICH10 D BM V */
	{ 0x10EA, F_PCH, 0 },			/* 82577LM */
	{ 0x10EB, F_PCH, 0 },			/* 82577LC */
	{ 0x10EF, F_PCH, 0 },			/* 82578DM */
	{ 0x10F0, F_PCH, 0 },			/* 82578DC */
	{ 0x1502, F_PCH2, 0 },			/* 82579LM */
	{ 0x1503, F_PCH2, 0 },			/* 82579V */
	{ 0x153A, F_PCH_LPT, DF_NO_ULP },	/* I217-LM */
	{ 0x153B, F_PCH_LPT, DF_NO_ULP },	/* I217-V */
	{ 0x155A, F_PCH_LPT, 0 },		/* I218-LM (LPT-LP) */
	{ 0x1559, F_PCH_LPT, 0 },		/* I218-V (LPT-LP) */
	{ 0x15A0, F_PCH_LPT, DF_NO_ULP },	/* I218-LM2 */
	{ 0x15A1, F_PCH_LPT, DF_NO_ULP },	/* I218-V2 */
	{ 0x15A2, F_PCH_LPT, 0 },		/* I218-LM3 */
	{ 0x15A3, F_PCH_LPT, 0 },		/* I218-V3 */
	{ 0x156F, F_PCH_SPT, 0 },		/* I219-LM */
	{ 0x1570, F_PCH_SPT, 0 },		/* I219-V */
	{ 0x15B7, F_PCH_SPT, 0 },		/* I219-LM2 */
	{ 0x15B8, F_PCH_SPT, 0 },		/* I219-V2 */
	{ 0x15B9, F_PCH_SPT, 0 },		/* I219-LM3 */
	{ 0x15D7, F_PCH_SPT, 0 },		/* I219-LM4 */
	{ 0x15D8, F_PCH_SPT, 0 },		/* I219-V4 */
	{ 0x15E3, F_PCH_SPT, 0 },		/* I219-LM5 */
	{ 0x15D6, F_PCH_SPT, 0 },		/* I219-V5 */
	{ 0x15BD, F_PCH_SPT, 0 },		/* I219-LM6 (CNP) */
	{ 0x15BE, F_PCH_SPT, 0 },		/* I219-V6 */
	{ 0x15BB, F_PCH_SPT, 0 },		/* I219-LM7 */
	{ 0x15BC, F_PCH_SPT, 0 },		/* I219-V7 */
	{ 0x15DF, F_PCH_SPT, 0 },		/* I219-LM8 (ICP) */
	{ 0x15E0, F_PCH_SPT, 0 },		/* I219-V8 */
	{ 0x15E1, F_PCH_SPT, 0 },		/* I219-LM9 */
	{ 0x15E2, F_PCH_SPT, 0 },		/* I219-V9 */
	{ 0x0D4E, F_PCH_SPT, 0 },		/* I219-LM10 (CMP) */
	{ 0x0D4F, F_PCH_SPT, 0 },		/* I219-V10 */
	{ 0x0D4C, F_PCH_SPT, 0 },		/* I219-LM11 */
	{ 0x0D4D, F_PCH_SPT, 0 },		/* I219-V11 */
	{ 0x0D53, F_PCH_SPT, 0 },		/* I219-LM12 */
	{ 0x0D55, F_PCH_SPT, 0 },		/* I219-V12 */
	{ 0x15FB, F_PCH_SPT, 0 },		/* I219-LM13 (TGP) */
	{ 0x15FC, F_PCH_SPT, 0 },		/* I219-V13 */
	{ 0x15F9, F_PCH_SPT, 0 },		/* I219-LM14 */
	{ 0x15FA, F_PCH_SPT, 0 },		/* I219-V14 */
	{ 0x15F4, F_PCH_SPT, 0 },		/* I219-LM15 */
	{ 0x15F5, F_PCH_SPT, 0 },		/* I219-V15 */
	{ 0x1A1E, F_PCH_SPT, 0 },		/* I219-LM16 (ADP) */
	{ 0x1A1F, F_PCH_SPT, 0 },		/* I219-V16 */
	{ 0x1A1C, F_PCH_SPT, 0 },		/* I219-LM17 */
	{ 0x1A1D, F_PCH_SPT, 0 },		/* I219-V17 */
	{ 0x0000, 0, 0 }
};

#define FAM_HAS_EERD(f)	((f) == F_8254X_E8 || (f) == F_8254X_E2 || \
			 (f) == F_8257X)
#define FAM_ICHPCH(f)	((f) >= F_ICH)
#define FAM_PCH(f)	((f) >= F_PCH)
#define FAM_8254X(f)	((f) <= F_8254X_E2)

/* ---- the register-script interpreter ---------------------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	200
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	50	/* register reads per poll round */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 * (The interpreter of drivers/udi_atl1e, unchanged but for the labels.)
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16: entry.a = [off] */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing); labels 1-3
 * (normal, flow-controlled, overrunning) read ICR, which clears it and
 * drops the line, and return the bits we enabled.  In the overrunning
 * state the events are lost; the tick picks up their work.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, EM_ICR },
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, EM_IMS_USED },
	SKIPNZ(R1), BR(9),
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0
#define ENG_TX		1
#define ENG_RX		2
#define ENG_STAT	3	/* status-cb and detach-cb allocation */
#define ENG_TICK	4	/* the repeating timer */
#define ENG_N		5
#define ENG_SCRIPTS	3	/* engines 0..2 run scripts */

struct em_rdata;
typedef void em_done_t(struct em_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	em_done_t	*done;
} em_eng_t;

/* CTRL engine operations (a step machine each) */
#define C_NONE		0
#define C_PROBE		1
#define C_ENABLE	2
#define C_LINK		3
#define C_FILTER	4
#define C_RESET		5
#define C_DISABLE	6
#define C_TEARDOWN	7

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

/* teardown (UDI_DMGMT_UNBIND) */
#define TD_NONE		0
#define TD_WAIT		1
#define TD_QUIESCE	2
#define TD_DETACH	3
#define TD_UNBIND	4
#define TD_FREE		5

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} em_grant_t;

typedef struct em_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind cb (kept until unbind) */
	udi_cb_t	*active_cb;	/* the CHANNEL_BOUND event */
	udi_pio_handle_t vm;		/* BAR0 */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	udi_index_t	n_grant;	/* grants allocated */
	udi_boolean_t	intr_attached, tick_on, have_path;
	em_eng_t	eng[ENG_N];
	em_grant_t	g[EM_NGRANT];

	/* chip */
	udi_ubit16_t	devid;
	udi_ubit8_t	fam, dflags, rev;
	udi_ubit8_t	phy_addr;
	udi_ubit16_t	mta_n;		/* MTA registers: 128 or 32 */
	udi_ubit8_t	mac[6];
	udi_ubit32_t	phy_id;
	udi_ubit32_t	fwsm;
	udi_ubit8_t	pch_step;	/* PCH PHY-access recovery stage */
	udi_ubit8_t	ulp_stage;	/* PCH LPT+ ULP exit */
	udi_ubit16_t	swflag_ent;	/* script entry that set SWFLAG */
	udi_boolean_t	swflag_stuck;	/* a failed run left SWFLAG ours */

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_ubit8_t	req;
	udi_ubit16_t	e_tmp[8];	/* entry indices of reads */
	udi_ubit16_t	nvm_word;	/* NVM checksum progress */
	udi_ubit16_t	nvm_sum;
	udi_ubit16_t	nvm_mac[3];
	udi_boolean_t	nvm_ok;
	udi_ubit32_t	rctl;		/* last RCTL written (filter bits) */
	udi_boolean_t	promisc, allmulti, mc_overflow;
	udi_ubit32_t	*mta;		/* shadow of the MTA (EM_MTA_MAX) */

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_nic_cb_t	*enable_cb;
	udi_nic_cb_t	*unbind_cb;	/* udi_nd_unbind_req in progress */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UDI_DMGMT_UNBIND in progress */
	udi_ubit8_t	td_step;
	udi_boolean_t	nic_bound, enabled, up, link_up, link_reported;
	udi_boolean_t	status_busy, want_disable;
	udi_ubit32_t	link_mbps;
	udi_boolean_t	link_full;

	/* TX */
	udi_nic_tx_cb_t	*tx_free;	/* our cbs not handed to the NSR */
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for link/room */
	udi_nic_tx_cb_t	*txd_cb[EM_NTXD];
	udi_ubit16_t	tx_prod, tx_cons, tx_tdt;
	udi_boolean_t	tx_again;
	udi_ubit16_t	tx_cons_seen;
	udi_ubit8_t	tx_stall_ticks;

	/* RX */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_ubit16_t	rx_next;	/* next descriptor to look at */
	udi_ubit16_t	rx_rdt_want, rx_rdt;	/* RDT to write, written */
	udi_boolean_t	rx_busy, rx_more;
	udi_ubit32_t	rx_gen;		/* bumped by every ring reset */
	udi_ubit32_t	rx_cb_gen;
	udi_ubit8_t	rx_cb_match;

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, rx_discards;
	udi_ubit32_t	tx_discards, rx_overruns, resets, n_intr;
} em_rdata_t;

/* UDI_MIN_ALLOC_LIMIT: the region data must fit 4000 bytes */
typedef char em_rdata_fits[sizeof (em_rdata_t) <= 4000 ? 1 : -1];

static void ctrl_sched(em_rdata_t *rd);
static void ctrl_step(em_rdata_t *rd, udi_status_t st);
static void tx_kick(em_rdata_t *rd);
static void tx_start_queued(em_rdata_t *rd);
static void tx_reclaim(em_rdata_t *rd);
static void rx_kick(em_rdata_t *rd);
static void rx_tail_kick(em_rdata_t *rd);
static void link_report(em_rdata_t *rd);
static void bind_continue(em_rdata_t *rd);
static void bind_fail(em_rdata_t *rd, udi_status_t st);
static void teardown_step(em_rdata_t *rd);
static void unbind_try(em_rdata_t *rd);
static void idle_check(em_rdata_t *rd);

/* ---- little-endian helpers ---------------------------------------------- */

static udi_ubit32_t
get_le16(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8);
}

static void
put_le32(void *p, udi_ubit32_t v)
{
	udi_ubit8_t *b = p;

	b[0] = v & 0xFF;
	b[1] = (v >> 8) & 0xFF;
	b[2] = (v >> 16) & 0xFF;
	b[3] = (v >> 24) & 0xFF;
}

/* ---- script building and running ---------------------------------------- */

static void
s_begin(em_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(em_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAXENT - 1);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value an R32/R16 entry read */
static udi_ubit32_t
s_val(em_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static em_eng_t *
eng_of(em_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_SCRIPTS; i++)
		if (rd->eng[i].gcb == gcb)
			return &rd->eng[i];
	udi_assert(0);
	return NULL;
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	em_rdata_t *rd = gcb->context;
	em_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(em_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	em_rdata_t *rd = gcb->context;
	em_eng_t *e = eng_of(rd, gcb);
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT && e->poll_ms > 0) {
		e->poll_ms--;
		e->mem[0] -= 16;			/* re-run that poll */
		eng_wait(e, 1);
		return;
	}
	if (st == UDI_OK && result != VM_DONE)
		st = UDI_STAT_HW_PROBLEM;	/* a poll ran out */
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(em_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	em_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- script fragments ----------------------------------------------------- */

/* MDIC write; the caller checks nothing (a write has no answer) */
static void
s_mdic_w(em_rdata_t *rd, em_eng_t *e, udi_ubit32_t reg, udi_ubit32_t val)
{
	W32(e, EM_MDIC, (val & 0xFFFF) | EM_MDIC_REG(reg) |
	    EM_MDIC_PHY(rd->phy_addr) | EM_MDIC_OP_WRITE);
	POLL(e, EM_MDIC, EM_MDIC_READY, EM_MDIC_READY);
}

/* MDIC read: returns the R32 entry (data 15:0, EM_MDIC_ERROR) */
static udi_ubit16_t
s_mdic_r(em_rdata_t *rd, em_eng_t *e, udi_ubit32_t reg)
{
	W32(e, EM_MDIC, EM_MDIC_REG(reg) | EM_MDIC_PHY(rd->phy_addr) |
	    EM_MDIC_OP_READ);
	POLL(e, EM_MDIC, EM_MDIC_READY, EM_MDIC_READY);
	return R32(e, EM_MDIC);
}

/* EERD read of one NVM word: returns the R32 entry (data 31:16) */
static udi_ubit16_t
s_eerd(em_rdata_t *rd, em_eng_t *e, udi_ubit32_t word)
{
	if (rd->fam == F_8254X_E8) {
		W32(e, EM_EERD, (word << 8) | EM_EERD_START);
		POLL(e, EM_EERD, EM_EERD_DONE8, EM_EERD_DONE8);
	} else {
		W32(e, EM_EERD, (word << 2) | EM_EERD_START);
		POLL(e, EM_EERD, EM_EERD_DONE2, EM_EERD_DONE2);
	}
	return R32(e, EM_EERD);
}

/*
 * ICH/PCH: take the software flag (EXTCNF_CTRL.SWFLAG).  If an earlier
 * run stopped (a poll ran out) after taking it and before its release,
 * release it first: waiting for our own flag would never end.
 */
static void
s_swflag(em_rdata_t *rd, em_eng_t *e)
{
	if (rd->swflag_stuck) {
		RMW(e, EM_EXTCNF_CTRL, ~EM_EXTCNF_SWFLAG, 0);
		rd->swflag_stuck = FALSE;
	}
	POLL(e, EM_EXTCNF_CTRL, EM_EXTCNF_SWFLAG, 0);
	rd->swflag_ent = RMW(e, EM_EXTCNF_CTRL, 0xFFFFFFFFUL,
			     EM_EXTCNF_SWFLAG);
	POLL(e, EM_EXTCNF_CTRL, EM_EXTCNF_SWFLAG, EM_EXTCNF_SWFLAG);
}

/* index of the entry a failed run stopped at */
static udi_ubit16_t
s_failed_at(em_eng_t *e)
{
	return (udi_ubit16_t)((e->mem[0] - VM_HDR) / 16 - 1);
}

/* after a run that took SWFLAG and released it at its end: did it stop
 * in between? */
static void
swflag_check(em_rdata_t *rd, em_eng_t *e, udi_status_t st)
{
	if (st != UDI_OK && s_failed_at(e) > rd->swflag_ent)
		rd->swflag_stuck = TRUE;
}

/* PHY reset allowed (FWSM.RSPCIPHY set or no ICH/PCH) */
static udi_boolean_t
phy_reset_ok(em_rdata_t *rd)
{
	return !FAM_ICHPCH(rd->fam) || (rd->fwsm & EM_FWSM_RSPCIPHY) != 0;
}

/*
 * Global reset: interrupts off, receive and transmit off, settle, then
 * CTRL.RST (with PHY_RST on ICH/PCH when the ME allows it, as
 * e1000_reset_hw_ich8lan does), wait, interrupts off again.  The polls
 * that follow are in reset_wait (a separate run: some are soft).
 */
static void
s_reset(em_rdata_t *rd, em_eng_t *e)
{
	W32(e, EM_IMC, 0xFFFFFFFFUL);
	W32(e, EM_RCTL, 0);
	W32(e, EM_TCTL, EM_TCTL_PSP);
	R32(e, EM_STATUS);			/* flush */
	WAIT(e, 10);
	if (FAM_ICHPCH(rd->fam)) {
		s_swflag(rd, e);
		RMW(e, EM_CTRL, 0xFFFFFFFFUL, EM_CTRL_RST |
		    (phy_reset_ok(rd) ? EM_CTRL_PHY_RST : 0));
		WAIT(e, 20);	/* "cannot issue a flush here" (FreeBSD) */
		if (rd->fam >= F_PCH2)
			RMW(e, EM_FEXTNVM3, ~EM_FEXTNVM3_CNT_MASK,
			    EM_FEXTNVM3_CNT_50MS);
	} else {
		RMW(e, EM_CTRL, 0xFFFFFFFFUL, EM_CTRL_RST);
		WAIT(e, 5);
	}
	POLL(e, EM_CTRL, EM_CTRL_RST, 0);
	W32(e, EM_IMC, 0xFFFFFFFFUL);
	R32(e, EM_ICR);
}

/* RCTL value for the current filter state */
static udi_ubit32_t
rctl_value(em_rdata_t *rd)
{
	udi_ubit32_t v = EM_RCTL_EN | EM_RCTL_BAM | EM_RCTL_SECRC |
			 EM_RCTL_BSIZE_2048 | EM_RCTL_RDMTS_HALF |
			 EM_RCTL_MO(0);

	if (rd->promisc)
		v |= EM_RCTL_UPE | EM_RCTL_MPE;
	if (rd->allmulti || rd->mc_overflow)
		v |= EM_RCTL_MPE;
	return v;
}

/* ---- CTRL engine: probe ------------------------------------------------- */

static const char *
fam_name(udi_ubit8_t f)
{
	switch (f) {
	case F_8254X_OLD:	return "82544";
	case F_8254X_E8:	return "82540/82545/82546";
	case F_8254X_E2:	return "82541/82547";
	case F_8257X:		return "8257x";
	case F_ICH:		return "ICH8/9/10";
	case F_PCH:		return "PCH (82577/82578)";
	case F_PCH2:		return "PCH2 (82579)";
	case F_PCH_LPT:		return "PCH-LPT (I217/I218)";
	default:		return "PCH-SPT+ (I219)";
	}
}

static udi_boolean_t
mac_valid(const udi_ubit8_t *m)
{
	return (m[0] & 1) == 0 &&
	       (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

/* PHY ID read for the PCH accessibility check: returns TRUE if sane */
static udi_boolean_t
phy_id_ok(em_rdata_t *rd, em_eng_t *e)
{
	udi_ubit32_t a = s_val(e, rd->e_tmp[0]), b = s_val(e, rd->e_tmp[1]);

	if ((a | b) & EM_MDIC_ERROR)
		return FALSE;
	a &= 0xFFFF;
	b &= 0xFFFF;
	rd->phy_id = (a << 16) | b;
	return a != 0xFFFF && a != 0 && b != 0xFFFF;
}

/*
 * Probe steps (the case labels are rd->cstep before the increment):
 *  0  config space: ids, revision
 *  1  classify; ICH/PCH: FWSM (+ the ULP exit request on LPT+)
 *  2  ULP exit done (H2ME enforce off); PCH: PHY ID read
 *  3  PCH recovery stages (forced SMBus, LANPHYPC), re-check the PHY
 *  4  global reset
 *  5  after the reset: soft polls (auto-read / LAN init done)
 *  6  MAC from RAL/RAH and NVM words 0-2; PHY ID (not PCH)
 *  7.. NVM checksum, 16 words per run
 *  then PHY autoneg setup (8254x/8257x copper); done.
 */
#define PS_CFG		0
#define PS_CLASSIFY	1
#define PS_ULP		2
#define PS_PCHFIX	3
#define PS_RESET	4
#define PS_POSTRESET	5
#define PS_MAC		6
#define PS_NVM		7
#define PS_PHY		8
#define PS_DONE		9

static void probe_fail(em_rdata_t *rd, const char *why);

static void
probe_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];
	const em_dev_t *d;
	udi_ubit32_t v, lo, hi;
	int i;

	switch (rd->cstep) {
	case PS_CFG:
		s_begin(e);
		rd->e_tmp[0] = R32(e, 0x00);
		rd->e_tmp[1] = R32(e, 0x08);
		rd->cstep = PS_CLASSIFY;
		eng_run(e, rd->cfg, 0, ctrl_step);
		return;

	case PS_CLASSIFY:
		if (st != UDI_OK) {
			probe_fail(rd, "config space");
			return;
		}
		v = s_val(e, rd->e_tmp[0]);
		rd->rev = s_val(e, rd->e_tmp[1]) & 0xFF;
		rd->devid = (udi_ubit16_t)(v >> 16);
		for (d = em_devs; d->id != 0 && d->id != rd->devid; d++)
			;
		if ((v & 0xFFFF) != 0x8086 || d->id == 0) {
			probe_fail(rd, "not a supported device");
			return;
		}
		rd->fam = d->fam;
		rd->dflags = d->flags;
		rd->phy_addr = FAM_PCH(rd->fam) ? 2 : 1;
		rd->mta_n = FAM_ICHPCH(rd->fam) ? 32 : 128;
		udi_debug_printf("em: 8086:%04x rev %02x, family %s%s\n",
				 (unsigned)rd->devid, (unsigned)rd->rev,
				 fam_name(rd->fam), (rd->dflags & DF_TESTED) ?
				 "" : " (UNTESTED)");
		if (rd->dflags & DF_82547)
			udi_debug_printf("em: 82547: the TX FIFO hang "
					 "workaround is not ported\n");
		s_begin(e);
		if (FAM_ICHPCH(rd->fam)) {
			rd->e_tmp[0] = R32(e, EM_FWSM);
			rd->cstep = PS_ULP;
		} else {
			rd->cstep = PS_RESET;
			probe_step(rd, UDI_OK);
			return;
		}
		eng_run(e, rd->vm, 0, ctrl_step);
		return;

	case PS_ULP:
		/*
		 * e1000_disable_ulp_lpt_lp, ME path: ask the ME to take the
		 * PHY out of ULP and wait (up to 2.5 s) for ULP_CFG_DONE to
		 * clear, then drop the enforce bit.  Without an ME (FW_VALID
		 * clear) the LANPHYPC toggle of PS_PCHFIX is what brings the
		 * PHY back (FreeBSD also rewrites PHY registers there: not
		 * ported).
		 */
		if (rd->ulp_stage == 0) {
			if (st != UDI_OK) {
				probe_fail(rd, "FWSM");
				return;
			}
			rd->fwsm = s_val(e, rd->e_tmp[0]);
			udi_debug_printf("em: FWSM %08x (ME %s, PHY reset "
					 "%s)\n", (unsigned)rd->fwsm,
					 (rd->fwsm & EM_FWSM_FW_VALID) ?
					 "present" : "absent",
					 phy_reset_ok(rd) ? "allowed" :
					 "blocked");
			if (rd->fam >= F_PCH_LPT &&
			    !(rd->dflags & DF_NO_ULP) &&
			    (rd->fwsm & EM_FWSM_FW_VALID)) {
				rd->ulp_stage = 1;
				s_begin(e);
				RMW(e, EM_H2ME, ~EM_H2ME_ULP,
				    EM_H2ME_ENFORCE);
				POLL(e, EM_FWSM, EM_FWSM_ULP_CFG_DONE, 0);
				eng_run(e, rd->vm, 2500, ctrl_step);
				return;
			}
		} else if (rd->ulp_stage == 1) {
			if (st != UDI_OK)
				udi_debug_printf("em: ULP exit not confirmed "
						 "by the ME (going on)\n");
			rd->ulp_stage = 2;
			s_begin(e);
			RMW(e, EM_H2ME, ~EM_H2ME_ENFORCE, 0);
			eng_run(e, rd->vm, 0, ctrl_step);
			return;
		}
		if (!FAM_PCH(rd->fam)) {
			rd->cstep = PS_RESET;
			probe_step(rd, UDI_OK);
			return;
		}
		rd->cstep = PS_PCHFIX;
		rd->pch_step = 0;
		s_begin(e);
		s_swflag(rd, e);
		rd->e_tmp[0] = s_mdic_r(rd, e, MII_PHYID1);
		rd->e_tmp[1] = s_mdic_r(rd, e, MII_PHYID2);
		RMW(e, EM_EXTCNF_CTRL, ~EM_EXTCNF_SWFLAG, 0);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;

	case PS_PCHFIX:
		/*
		 * e1000_init_phy_workarounds_pchlan: if the PHY does not
		 * answer, force SMBus (LPT+), then toggle LANPHYPC (unless
		 * the ME blocks PHY resets), then leave forced SMBus.
		 * pch_step: the attempt that just ran (0 plain, 1 forced
		 * SMBus, 2 LANPHYPC, 3 unforced SMBus; 9 the final unforce).
		 */
		swflag_check(rd, e, st);
		if (rd->pch_step == 9) {
			rd->cstep = PS_RESET;
			probe_step(rd, UDI_OK);
			return;
		}
		s_begin(e);
		if (st == UDI_OK && phy_id_ok(rd, e)) {
			udi_debug_printf("em: PHY %08x at address %d\n",
					 (unsigned)rd->phy_id,
					 (int)rd->phy_addr);
			if (rd->fam >= F_PCH_LPT && rd->pch_step >= 1 &&
			    rd->pch_step < 3 &&
			    !(rd->fwsm & EM_FWSM_FW_VALID)) {
				/* MAC side only; the PHY's CV_SMB_CTRL
				 * (page 769) is not handled */
				rd->pch_step = 9;
				RMW(e, EM_CTRL_EXT, ~EM_CTRL_EXT_FORCE_SMBUS,
				    0);
				eng_run(e, rd->vm, 0, ctrl_step);
				return;
			}
			rd->cstep = PS_RESET;
			probe_step(rd, UDI_OK);
			return;
		}
		i = rd->pch_step + 1;
		if (i == 1 && rd->fam < F_PCH_LPT)
			i = 2;
		if (i == 2 && (!phy_reset_ok(rd) || (rd->fam == F_PCH &&
		    (rd->fwsm & EM_FWSM_FW_VALID)))) {
			udi_debug_printf("em: PHY not accessible, LANPHYPC "
					 "toggle not allowed (going on)\n");
			i = 4;
		}
		if (i == 3 && rd->fam < F_PCH_LPT)
			i = 4;
		if (i >= 4) {
			udi_debug_printf("em: PHY not accessible (going on: "
					 "the MAC may still work)\n");
			rd->cstep = PS_RESET;
			probe_step(rd, UDI_OK);
			return;
		}
		rd->pch_step = (udi_ubit8_t)i;
		if (i == 1) {
			RMW(e, EM_CTRL_EXT, 0xFFFFFFFFUL,
			    EM_CTRL_EXT_FORCE_SMBUS);
			WAIT(e, 50);
		} else if (i == 2) {
			if (rd->fam >= F_PCH2)
				RMW(e, EM_FEXTNVM3, ~EM_FEXTNVM3_CNT_MASK,
				    EM_FEXTNVM3_CNT_50MS);
			RMW(e, EM_CTRL, ~EM_CTRL_LANPHYPC_VAL,
			    EM_CTRL_LANPHYPC_OVR);
			R32(e, EM_STATUS);
			WAIT(e, 1);
			RMW(e, EM_CTRL, ~EM_CTRL_LANPHYPC_OVR, 0);
			R32(e, EM_STATUS);
			if (rd->fam < F_PCH_LPT)
				WAIT(e, 50);
			else {
				WAIT(e, 5);
				POLL(e, EM_CTRL_EXT, EM_CTRL_EXT_LPCD,
				     EM_CTRL_EXT_LPCD);
				WAIT(e, 30);
			}
		} else
			RMW(e, EM_CTRL_EXT, ~EM_CTRL_EXT_FORCE_SMBUS, 0);
		s_swflag(rd, e);
		rd->e_tmp[0] = s_mdic_r(rd, e, MII_PHYID1);
		rd->e_tmp[1] = s_mdic_r(rd, e, MII_PHYID2);
		RMW(e, EM_EXTCNF_CTRL, ~EM_EXTCNF_SWFLAG, 0);
		eng_run(e, rd->vm, 150, ctrl_step);
		return;

	case PS_RESET:
		s_begin(e);
		s_reset(rd, e);
		rd->cstep = PS_POSTRESET;
		eng_run(e, rd->vm, 100, ctrl_step);
		return;

	case PS_POSTRESET:
		if (st != UDI_OK) {
			probe_fail(rd, "reset did not complete");
			return;
		}
		/* soft: a timeout here is logged, not fatal */
		s_begin(e);
		if (rd->fam == F_8257X)
			POLL(e, EM_EECD, EM_EECD_AUTO_RD, EM_EECD_AUTO_RD);
		else if (FAM_PCH(rd->fam))
			POLL(e, EM_STATUS, EM_STATUS_LAN_INIT_DONE,
			     EM_STATUS_LAN_INIT_DONE);
		else if (rd->fam == F_ICH)
			WAIT(e, 10);	/* PHY config after the PHY reset */
		rd->cstep = PS_MAC;
		eng_run(e, rd->vm, 20, ctrl_step);
		return;

	case PS_MAC:
		if (st != UDI_OK)
			udi_debug_printf("em: NVM auto-read/LAN init not "
					 "signalled (going on)\n");
		s_begin(e);
		/* LAN_INIT_DONE and PHYRA are sticky: software clears
		 * them (e1000_get_cfg_done_ich8lan) */
		if (FAM_PCH(rd->fam))
			RMW(e, EM_STATUS, ~EM_STATUS_LAN_INIT_DONE, 0);
		if (FAM_ICHPCH(rd->fam))
			RMW(e, EM_STATUS, ~EM_STATUS_PHYRA, 0);
		rd->e_tmp[0] = R32(e, EM_RAL(0));
		rd->e_tmp[1] = R32(e, EM_RAH(0));
		if (FAM_HAS_EERD(rd->fam))
			for (i = 0; i < 3; i++)
				rd->e_tmp[2 + i] = s_eerd(rd, e, i);
		if (!FAM_PCH(rd->fam)) {
			if (rd->fam == F_ICH)
				s_swflag(rd, e);
			rd->e_tmp[5] = s_mdic_r(rd, e, MII_PHYID1);
			rd->e_tmp[6] = s_mdic_r(rd, e, MII_PHYID2);
			if (rd->fam == F_ICH)
				RMW(e, EM_EXTCNF_CTRL, ~EM_EXTCNF_SWFLAG, 0);
		}
		rd->cstep = PS_NVM;
		rd->nvm_word = 0;
		rd->nvm_sum = 0;
		eng_run(e, rd->vm, 50, ctrl_step);
		return;

	case PS_NVM:
		if (rd->nvm_word == 0) {
			/* the PS_MAC run */
			if (st != UDI_OK) {
				probe_fail(rd, "NVM/PHY read timed out");
				return;
			}
			lo = s_val(e, rd->e_tmp[0]);
			hi = s_val(e, rd->e_tmp[1]);
			if (FAM_HAS_EERD(rd->fam))
				for (i = 0; i < 3; i++)
					rd->nvm_mac[i] = (udi_ubit16_t)
						(s_val(e, rd->e_tmp[2 + i])
						 >> 16);
			if (!FAM_PCH(rd->fam)) {
				v = s_val(e, rd->e_tmp[5]);
				rd->phy_id = ((v & 0xFFFF) << 16) |
					     (s_val(e, rd->e_tmp[6]) & 0xFFFF);
				if (v & EM_MDIC_ERROR)
					rd->phy_id = 0;
			}
			for (i = 0; i < 4; i++)
				rd->mac[i] = (udi_ubit8_t)(lo >> (8 * i));
			rd->mac[4] = (udi_ubit8_t)hi;
			rd->mac[5] = (udi_ubit8_t)(hi >> 8);
			if (!(hi & EM_RAH_AV) || !mac_valid(rd->mac)) {
				if (!FAM_HAS_EERD(rd->fam)) {
					probe_fail(rd, "no MAC address "
						   "(RAR0 invalid)");
					return;
				}
				for (i = 0; i < 3; i++) {
					rd->mac[2 * i] = (udi_ubit8_t)
						rd->nvm_mac[i];
					rd->mac[2 * i + 1] = (udi_ubit8_t)
						(rd->nvm_mac[i] >> 8);
				}
				if (!mac_valid(rd->mac)) {
					probe_fail(rd, "no MAC address in "
						   "RAR0 or the NVM");
					return;
				}
				udi_debug_printf("em: MAC from the NVM "
						 "(RAR0 not loaded)\n");
			} else if (FAM_HAS_EERD(rd->fam) &&
				   (rd->nvm_mac[0] != get_le16(rd->mac) ||
				    rd->nvm_mac[1] != get_le16(rd->mac + 2) ||
				    rd->nvm_mac[2] != get_le16(rd->mac + 4)))
				udi_debug_printf("em: note: RAR0 and NVM "
						 "words 0-2 differ\n");
		} else if (st == UDI_OK) {
			for (i = 0; i < 16; i++)
				rd->nvm_sum = (udi_ubit16_t)(rd->nvm_sum +
					(s_val(e, rd->e_tmp[0] + 3 * i) >>
					 16));
		} else {
			udi_debug_printf("em: NVM read timed out at word "
					 "%d\n", (int)rd->nvm_word - 16);
			rd->nvm_word = 0xFFFF;
		}
		if (FAM_HAS_EERD(rd->fam) && rd->nvm_word < EM_NVM_CSUM_WORDS) {
			/* 16 words per run: W32, POLL, R32 each */
			s_begin(e);
			rd->e_tmp[0] = e->n + 2;
			for (i = 0; i < 16; i++)
				(void)s_eerd(rd, e, rd->nvm_word + i);
			rd->nvm_word += 16;
			eng_run(e, rd->vm, 50, ctrl_step);
			return;
		}
		if (FAM_HAS_EERD(rd->fam) && rd->nvm_word != 0xFFFF) {
			rd->nvm_ok = rd->nvm_sum == EM_NVM_CSUM;
			if (!rd->nvm_ok)
				udi_debug_printf("em: NVM checksum %04x, "
						 "want %04x (going on)\n",
						 (unsigned)rd->nvm_sum,
						 (unsigned)EM_NVM_CSUM);
		}
		rd->cstep = PS_PHY;
		st = UDI_OK;
		/* FALLTHROUGH */
	case PS_PHY:
		rd->cstep = PS_DONE;
		if (!FAM_PCH(rd->fam))
			udi_debug_printf("em: PHY %08x\n",
					 (unsigned)rd->phy_id);
		/*
		 * Copper autonegotiation, all speeds (1000 full only), no
		 * pause.  ICH/PCH: the PHY's reset defaults already
		 * advertise everything; its registers sit behind pages
		 * this driver does not handle, so it is left alone.
		 */
		if (!FAM_ICHPCH(rd->fam) && rd->phy_id != 0) {
			s_begin(e);
			s_mdic_w(rd, e, MII_ANAR, ANAR_ALL_10_100);
			s_mdic_w(rd, e, MII_GTCR, GTCR_1000FD);
			s_mdic_w(rd, e, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
			eng_run(e, rd->vm, 50, ctrl_step);
			return;
		}
		/* FALLTHROUGH */
	case PS_DONE:
		if (st != UDI_OK)
			udi_debug_printf("em: PHY setup timed out (going "
					 "on)\n");
		udi_debug_printf("em: mac %02x:%02x:%02x:%02x:%02x:%02x\n",
				 rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5]);
		rd->cop = C_NONE;
		bind_continue(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
probe_fail(em_rdata_t *rd, const char *why)
{
	udi_debug_printf("em: probe failed: %s\n", why);
	rd->cop = C_NONE;
	bind_fail(rd, UDI_STAT_HW_PROBLEM);
}

/* ---- CTRL engine: bring-up ---------------------------------------------- */

static void
rings_reset(em_rdata_t *rd)
{
	udi_ubit8_t *ring = rd->g[0].va, *d;
	em_grant_t *g;
	int i;

	udi_memset(ring, 0, EM_GRANT);
	for (i = 0; i < EM_NRXD; i++) {
		g = &rd->g[EM_G_RXBUF + i / 2];
		d = ring + EM_RXRING_OFF + EM_DESC_SIZE * i;
		put_le32(d, g->bus + (i & 1) * EM_BUFSZ);
	}
	rd->tx_prod = rd->tx_cons = rd->tx_cons_seen = rd->tx_tdt = 0;
	rd->tx_stall_ticks = 0;
	rd->rx_next = 0;
	rd->rx_rdt = rd->rx_rdt_want = EM_NRXD - 1;
	rd->rx_gen++;		/* a copy in flight is from the old ring */
	udi_dma_mem_barrier(rd->g[0].dmah);
}

static void
s_mta(em_rdata_t *rd, em_eng_t *e)
{
	int i;

	for (i = 0; i < rd->mta_n; i++)
		W32(e, EM_MTA + 4 * i, rd->mta[i]);
}

static void
s_bringup(em_rdata_t *rd, em_eng_t *e)
{
	udi_ubit32_t lo, hi, v;
	int i;

	lo = (udi_ubit32_t)rd->mac[0] | ((udi_ubit32_t)rd->mac[1] << 8) |
	     ((udi_ubit32_t)rd->mac[2] << 16) |
	     ((udi_ubit32_t)rd->mac[3] << 24);
	hi = (udi_ubit32_t)rd->mac[4] | ((udi_ubit32_t)rd->mac[5] << 8) |
	     EM_RAH_AV;
	rd->link_up = FALSE;
	rd->link_mbps = 0;

	/* link: copper autonegotiation, the MAC follows the PHY */
	v = EM_CTRL_SLU | (FAM_8254X(rd->fam) ? EM_CTRL_ASDE : 0);
	RMW(e, EM_CTRL, ~(EM_CTRL_FRCSPD | EM_CTRL_FRCDPLX | EM_CTRL_ILOS |
	    EM_CTRL_LRST | EM_CTRL_VME | EM_CTRL_RFCE | EM_CTRL_TFCE |
	    EM_CTRL_ASDE), v);
	W32(e, EM_FCAL, 0);
	W32(e, EM_FCAH, 0);
	W32(e, EM_FCT, 0);
	W32(e, EM_FCTTV, 0);
	/* addresses */
	W32(e, EM_RAL(0), lo);
	W32(e, EM_RAH(0), hi);
	for (i = 1; i < 4; i++) {
		W32(e, EM_RAH(i), 0);
		W32(e, EM_RAL(i), 0);
	}
	s_mta(rd, e);
	/* transmit */
	W32(e, EM_TDBAL, rd->g[0].bus);
	W32(e, EM_TDBAH, 0);
	W32(e, EM_TDLEN, EM_NTXD * EM_DESC_SIZE);
	W32(e, EM_TDH, 0);
	W32(e, EM_TDT, 0);
	W32(e, EM_TIPG, FAM_8254X(rd->fam) ? EM_TIPG_8254X : EM_TIPG_8257X);
	W32(e, EM_TIDV, 0);
	if (rd->fam != F_8254X_OLD) {
		W32(e, EM_TADV, 0);
		W32(e, EM_TXDCTL, EM_TXDCTL_BASE | (FAM_8254X(rd->fam) ? 0 :
		    EM_TXDCTL_COUNT_DESC));
	}
	if (rd->dflags & DF_82571)
		RMW(e, EM_TARC0, 0xFFFFFFFFUL, EM_TARC_SPEED_MODE);
	if (rd->dflags & DF_82574)
		RMW(e, EM_TARC0, 0xFFFFFFFFUL, EM_TARC_ERRATA);
	if (rd->fam == F_PCH_SPT) {
		/* SPT errata (if_em.c, "i218-i219 Specification Update
		 * 1.5.4.5") */
		RMW(e, EM_IOSFPC, 0xFFFFFFFFUL, EM_IOSFPC_RDMTS_HEX);
		RMW(e, EM_TARC0, (udi_ubit32_t)~EM_TARC0_CB_MULTIQ_MASK,
		    EM_TARC0_CB_MULTIQ_2);
	}
	W32(e, EM_TCTL, EM_TCTL_EN | EM_TCTL_PSP | EM_TCTL_CT(15) |
	    EM_TCTL_COLD(EM_COLD_FD) | EM_TCTL_RTLC |
	    (FAM_8254X(rd->fam) ? 0 : EM_TCTL_MULR));
	/* receive */
	if (!(rd->dflags & DF_82574))
		W32(e, EM_RCTL, 0);
	W32(e, EM_RDTR, 0);
	if (rd->fam != F_8254X_OLD) {
		W32(e, EM_RADV, 0);
		W32(e, EM_ITR, 488);	/* about 8000 interrupts/s */
	}
	if (rd->dflags & DF_82574)
		RMW(e, EM_RFCTL, 0xFFFFFFFFUL, EM_RFCTL_ACK_DIS);
	W32(e, EM_RXCSUM, 0);		/* checksum offload off */
	W32(e, EM_RDBAL, rd->g[0].bus + EM_RXRING_OFF);
	W32(e, EM_RDBAH, 0);
	W32(e, EM_RDLEN, EM_NRXD * EM_DESC_SIZE);
	W32(e, EM_RDH, 0);
	W32(e, EM_RDT, EM_NRXD - 1);
	rd->rctl = rctl_value(rd);
	W32(e, EM_RCTL, rd->rctl);
	/* interrupts */
	R32(e, EM_ICR);
	W32(e, EM_IMS, EM_IMS_USED);
	R32(e, EM_STATUS);		/* flush */
}

static void tx_release(em_rdata_t *rd, udi_boolean_t queued);

static void
enable_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];
	udi_nic_cb_t *cb;
	udi_nic_tx_cb_t *t;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		rings_reset(rd);
		s_begin(e);
		s_bringup(rd, e);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	cb = rd->enable_cb;
	/* not up if a disable or an unbind came in meanwhile */
	rd->up = st == UDI_OK && (cb != NULL || rd->enabled) &&
		 !rd->want_disable && rd->unbind_cb == NULL;
	if (st != UDI_OK)
		udi_debug_printf("em: bring-up failed\n");
	rd->enable_cb = NULL;
	if (cb != NULL) {
		t = rd->tx_free;
		/* (after a disable, the next enable hands the cbs over) */
		rd->enabled = st == UDI_OK && !rd->want_disable;
		udi_nsr_enable_ack(cb, st);
		if (rd->enabled && t != NULL) {
			rd->tx_free = NULL;	/* the NSR's now */
			udi_nsr_tx_rdy(t);
		}
	}
	if (rd->up) {
		/* C_LINK sets the collision distance, tells the NSR and
		 * sends what has been waiting for this */
		rx_kick(rd);
		rd->req |= REQ_LINK;
	} else
		link_report(rd);
	ctrl_sched(rd);
}

/* Full reset: quiesce, release TX, bring up again. */
static void
reset_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep == 0) {
		rd->cstep = 1;
		rd->resets++;
		rd->up = FALSE;
		udi_debug_printf("em: full reset\n");
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	/* an RX copy still in flight finishes on its own (rx_gen) */
	tx_release(rd, FALSE);
	if (!rd->enabled || rd->want_disable || rd->unbind_cb != NULL) {
		rd->cop = C_NONE;	/* a disable/unbind came in */
		ctrl_sched(rd);
		return;
	}
	rd->cop = C_ENABLE;
	rd->cstep = 0;
	enable_step(rd, UDI_OK);
}

/* ---- CTRL engine: link ------------------------------------------------ */

static void
link_eval(em_rdata_t *rd, udi_ubit32_t status)
{
	udi_boolean_t up = (status & EM_STATUS_LU) != 0;
	udi_ubit32_t sp = EM_STATUS_SPEED(status);

	if (up) {
		rd->link_mbps = sp == 0 ? 10 : sp == 1 ? 100 : 1000;
		rd->link_full = (status & EM_STATUS_FD) != 0;
	}
	if (up && !rd->link_up)
		udi_debug_printf("em: link up %d Mb/s %s duplex\n",
				 (int)rd->link_mbps,
				 rd->link_full ? "full" : "half");
	else if (!up && rd->link_up)
		udi_debug_printf("em: link down\n");
	rd->link_up = up;
}

static void
link_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];
	udi_boolean_t was = rd->link_up, was_full = rd->link_full;

	switch (rd->cstep++) {
	case 0:
		s_begin(e);
		rd->e_tmp[0] = R32(e, EM_STATUS);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	case 1:
		if (st == UDI_OK && rd->up) {
			link_eval(rd, s_val(e, rd->e_tmp[0]));
			if (rd->link_up && (!was || was_full != rd->link_full)) {
				/* collision distance follows the duplex */
				s_begin(e);
				RMW(e, EM_TCTL, (udi_ubit32_t)~EM_TCTL_COLD(0x3FF),
				    EM_TCTL_COLD(rd->link_full ? EM_COLD_FD :
						 EM_COLD_HD));
				eng_run(e, rd->vm, 0, ctrl_step);
				return;
			}
		}
		/* FALLTHROUGH */
	default:
		rd->cop = C_NONE;
		link_report(rd);
		if (rd->link_up)
			tx_start_queued(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
filter_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_mta(rd, e);
		rd->rctl = rctl_value(rd);
		W32(e, EM_RCTL, rd->rctl);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* disable, and the quiesce of udi_nd_unbind_req: reset the chip */
static void
disable_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	rd->link_up = FALSE;
	rd->up = FALSE;
	tx_release(rd, TRUE);
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* teardown: the same reset, for an unbind with no NSR in front */
static void
teardown_quiesce_step(em_rdata_t *rd, udi_status_t st)
{
	em_eng_t *e = &rd->eng[ENG_CTRL];

	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("em: quiesce at unbind timed out\n");
	rd->cop = C_NONE;
	rd->td_step = TD_DETACH;
	teardown_step(rd);
}

static void
ctrl_step(em_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:		probe_step(rd, st); break;
	case C_ENABLE:		enable_step(rd, st); break;
	case C_LINK:		link_step(rd, st); break;
	case C_FILTER:		filter_step(rd, st); break;
	case C_RESET:		reset_step(rd, st); break;
	case C_DISABLE:		disable_step(rd, st); break;
	case C_TEARDOWN:	teardown_quiesce_step(rd, st); break;
	default:		udi_assert(0);
	}
}

static void
ctrl_start(em_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL request, if the engine is free. */
static void
ctrl_sched(em_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng[ENG_CTRL].busy)
		return;
	if (rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->want_disable) {
		rd->want_disable = FALSE;
		rd->req = 0;
		ctrl_start(rd, C_DISABLE);
	} else if (rd->unbind_cb != NULL) {
		idle_check(rd);
	} else if (rd->enable_cb != NULL) {
		rd->req &= ~REQ_RESET;
		ctrl_start(rd, C_ENABLE);
	} else if (!rd->enabled) {
		rd->req = 0;
	} else if (rd->req & REQ_RESET) {
		rd->req &= ~(REQ_RESET | REQ_LINK);
		ctrl_start(rd, C_RESET);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		ctrl_start(rd, C_FILTER);
	} else if (rd->req & REQ_LINK) {
		rd->req &= ~REQ_LINK;
		if (rd->up)
			ctrl_start(rd, C_LINK);
	}
}

static void
ctrl_request(em_rdata_t *rd, udi_ubit8_t req)
{
	rd->req |= req;
	ctrl_sched(rd);
}

/* ---- link status to the NSR ------------------------------------------ */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	em_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		udi_cb_free(new_cb);
		idle_check(rd);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
}

static void
link_report(em_rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->unbind_cb != NULL ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->eng[ENG_STAT].gcb, EM_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

/* ---- TX ------------------------------------------------------------------ */

static void tx_kick_done(em_rdata_t *rd, udi_status_t st);

static udi_ubit8_t *
txd(em_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + EM_DESC_SIZE * i;
}

static void
tx_kick(em_rdata_t *rd)
{
	em_eng_t *e = &rd->eng[ENG_TX];

	if (e->busy || !rd->up) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (rd->tx_tdt == rd->tx_prod)
		return;
	udi_dma_mem_barrier(rd->g[0].dmah);	/* descriptors first */
	s_begin(e);
	W32(e, EM_TDT, rd->tx_prod);
	rd->tx_tdt = rd->tx_prod;
	eng_run(e, rd->vm, 0, tx_kick_done);
}

static void
tx_kick_done(em_rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->tx_again)
		tx_kick(rd);
}

/* Return completed TX cbs (descriptor DD set) to the NSR. */
static void
tx_reclaim(em_rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;
	udi_ubit8_t *d;

	if (rd->tx_cons == rd->tx_prod)
		return;
	udi_dma_mem_barrier(rd->g[0].dmah);
	while (rd->tx_cons != rd->tx_prod) {
		d = txd(rd, rd->tx_cons);
		if (!(d[12] & EM_TXD_STA_DD))
			break;
		cb = rd->txd_cb[rd->tx_cons];
		rd->txd_cb[rd->tx_cons] = NULL;
		if (cb != NULL) {
			cb->chain = NULL;
			if (tail)
				tail->chain = cb;
			else
				head = cb;
			tail = cb;
			rd->tx_packets++;
		}
		rd->tx_cons = (udi_ubit16_t)((rd->tx_cons + 1) % EM_NTXD);
	}
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
			udi_nsr_tx_rdy(head);
		else {
			tail->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

/* Put one frame on the ring; FALSE if there is no room. */
static udi_boolean_t
tx_put(em_rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_ubit8_t *d, *slot;
	udi_size_t len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
	udi_ubit16_t next = (udi_ubit16_t)((rd->tx_prod + 1) % EM_NTXD);
	em_grant_t *g;
	int i = rd->tx_prod;

	if (next == rd->tx_cons)
		return FALSE;
	if (len < EM_MIN_FRAME || len > EM_MAX_FRAME) {
		/* not sendable: hand the cb straight back */
		rd->tx_discards++;
		cb->chain = NULL;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	g = &rd->g[EM_G_TXBUF + i / 2];
	slot = (udi_ubit8_t *)g->va + (i & 1) * EM_BUFSZ;
	udi_buf_read(cb->tx_buf, 0, len, slot);
	d = txd(rd, i);
	put_le32(d, g->bus + (i & 1) * EM_BUFSZ);
	put_le32(d + 4, 0);
	d[8] = (udi_ubit8_t)len;
	d[9] = (udi_ubit8_t)(len >> 8);
	d[10] = 0;				/* CSO */
	d[11] = EM_TXD_CMD_EOP | EM_TXD_CMD_IFCS | EM_TXD_CMD_RS;
	d[12] = 0;				/* status */
	d[13] = 0;				/* CSS */
	d[14] = d[15] = 0;			/* special */
	rd->txd_cb[i] = cb;
	rd->tx_prod = next;
	return TRUE;
}

static void
tx_start_queued(em_rdata_t *rd)
{
	udi_boolean_t any = FALSE;
	udi_nic_tx_cb_t *cb;

	/* nothing goes on the ring while the link is down */
	while (rd->up && rd->link_up && (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		cb->chain = NULL;
		if (!tx_put(rd, cb)) {
			cb->chain = rd->txq_head;
			rd->txq_head = cb;
			if (rd->txq_tail == NULL)
				rd->txq_tail = cb;
			break;
		}
		any = TRUE;
	}
	if (any)
		tx_kick(rd);
}

/* Release the TX cbs on the ring, and with `queued' (disable, unbind) those
 * that wait for the link too. */
static void
tx_release(em_rdata_t *rd, udi_boolean_t queued)
{
	udi_nic_tx_cb_t *cb, *head = NULL;
	int i;

	for (i = 0; i < EM_NTXD; i++)
		if ((cb = rd->txd_cb[i]) != NULL) {
			rd->txd_cb[i] = NULL;
			cb->chain = head;
			head = cb;
			rd->tx_discards++;
		}
	while (queued && (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		cb->chain = head;
		head = cb;
		rd->tx_discards++;
	}
	if (rd->txq_head == NULL)
		rd->txq_tail = NULL;
	rd->tx_cons = rd->tx_prod = rd->tx_tdt = 0;
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
			udi_nsr_tx_rdy(head);
		else {
			cb = head;
			while (cb->chain)
				cb = cb->chain;
			cb->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

static void
em_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->unbind_cb != NULL || !rd->nic_bound) {
			/* the NSR is going: keep it, freed at unbind */
			cb->chain = rd->tx_free;
			rd->tx_free = cb;
			continue;
		}
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	tx_start_queued(rd);
}

static void
em_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	em_nd_tx_req(cb);
}

static void
em_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- RX ------------------------------------------------------------------ */

static void rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);
static void rx_tail_done(em_rdata_t *rd, udi_status_t st);

static udi_ubit8_t *
rxd(em_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + EM_RXRING_OFF + EM_DESC_SIZE * i;
}

static udi_ubit8_t *
rx_buf_va(em_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[EM_G_RXBUF + i / 2].va +
	       (i & 1) * EM_BUFSZ;
}

/* Descriptor rx_next is consumed: give it back, move RDT up to it. */
static void
rx_recycle(em_rdata_t *rd)
{
	udi_ubit8_t *d = rxd(rd, rd->rx_next);

	udi_memset(d + 8, 0, 8);		/* length, csum, status... */
	rd->rx_rdt_want = rd->rx_next;
	rd->rx_next = (udi_ubit16_t)((rd->rx_next + 1) % EM_NRXD);
}

static void
rx_tail_kick(em_rdata_t *rd)
{
	em_eng_t *e = &rd->eng[ENG_RX];

	if (e->busy || !rd->up || rd->rx_rdt == rd->rx_rdt_want)
		return;
	udi_dma_mem_barrier(rd->g[0].dmah);
	s_begin(e);
	W32(e, EM_RDT, rd->rx_rdt_want);
	rd->rx_rdt = rd->rx_rdt_want;
	eng_run(e, rd->vm, 0, rx_tail_done);
}

static void
rx_tail_done(em_rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	rx_tail_kick(rd);
}

static void
rx_kick(em_rdata_t *rd)
{
	udi_ubit8_t *d;
	udi_ubit32_t len;
	udi_nic_rx_cb_t *cb;
	int i;

	if (rd->rx_busy) {
		rd->rx_more = TRUE;
		return;
	}
	rd->rx_more = FALSE;
	while (rd->up && rd->unbind_cb == NULL) {
		udi_dma_mem_barrier(rd->g[0].dmah);
		i = rd->rx_next;
		d = rxd(rd, i);
		if (!(d[12] & EM_RXD_STA_DD))
			break;
		/* the rest, and the frame, count only if read after DD */
		udi_dma_mem_barrier(rd->g[0].dmah);
		len = get_le16(d + 8);
		if (!(d[12] & EM_RXD_STA_EOP) || (d[13] & EM_RXD_ERR_FRAME) ||
		    len < EM_MIN_FRAME || len > EM_MAX_FRAME + 4) {
			/* errored, or part of a frame larger than 2 KiB
			 * (a VLAN-tagged 1518 is delivered whole) */
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			break;			/* rx_rdy will kick */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_busy = TRUE;
		rd->rx_cb_gen = rd->rx_gen;
		{
			udi_ubit8_t *p = rx_buf_va(rd, i);
			int k = 0;

			while (k < 6 && p[k] == rd->mac[k])
				k++;
			rd->rx_cb_match = (p[0] & p[1] & p[2] & p[3] & p[4] &
					   p[5]) == 0xFF ? UDI_NIC_RX_BROADCAST :
					  (p[0] & 1) ? UDI_NIC_RX_HASH :
					  k == 6 ? UDI_NIC_RX_EXACT :
					  UDI_NIC_RX_UNKNOWN;	/* promiscuous */
			/* may call back before it returns */
			udi_buf_write(rx_buf_done, UDI_GCB(cb), p, len,
				      cb->rx_buf, 0, cb->rx_buf != NULL ?
				      cb->rx_buf->buf_size : 0, rd->buf_path);
		}
		return;
	}
	rx_tail_kick(rd);
}

static void
rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	em_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = new_buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = rd->rx_cb_match;
	rd->rx_busy = FALSE;
	if (rd->rx_cb_gen != rd->rx_gen)	/* the ring was reset under the
						 * copy: the data may be torn */
		cb->rx_status = UDI_NIC_RX_OTHER_ERR;
	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* the NSR is going: the cb is ours to free (netmap.c) */
		if (new_buf != NULL)
			udi_buf_free(new_buf);
		udi_cb_free(gcb);
		idle_check(rd);
		return;
	}
	if (!rd->enabled) {
		/* disabled under the copy: keep the cb for the next enable */
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
		return;
	}
	rd->rx_packets++;
	if (rd->rx_cb_gen == rd->rx_gen)
		rx_recycle(rd);
	/* (else the rings were reset meanwhile: deliver it marked) */
	udi_nsr_rx_ind(cb);
	if (rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	rx_kick(rd);
}

static void
em_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *next;

	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* late (the NSR is going): free them */
		for (; cb != NULL; cb = next) {
			next = cb->chain;
			if (cb->rx_buf != NULL)
				udi_buf_free(cb->rx_buf);
			udi_cb_free(UDI_GCB(cb));
		}
		return;
	}
	if (rd->rx_tail)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_kick(rd);
}

static void
em_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- interrupts --------------------------------------------------------- */

static void
em_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	if (rd->up) {
		if (r & (EM_ICR_LSC | EM_ICR_RXSEQ))
			ctrl_request(rd, REQ_LINK);
		if (r & EM_ICR_RXO)
			rd->rx_overruns++;
		if (r & (EM_ICR_RXT0 | EM_ICR_RXDMT0 | EM_ICR_RXO))
			rx_kick(rd);
		if (r & EM_ICR_TXDW) {
			tx_reclaim(rd);
			tx_start_queued(rd);
		}
	}
	udi_intr_event_rdy(cb);
}

static void
em_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* EM_TICK_MS: link poll, RX/TX safety net, TX watchdog. */
static void
em_tick(void *context, udi_ubit32_t nmissed)
{
	em_rdata_t *rd = context;

	(void)nmissed;
#if EM_DIAG
	udi_debug_printf("em: diag up %d en %d link %d cop %d req %x eng "
			 "%d%d%d\n", rd->up, rd->enabled, rd->link_up,
			 rd->cop, rd->req, rd->eng[0].busy, rd->eng[1].busy,
			 rd->eng[2].busy);
	udi_debug_printf("em: diag rx_next %d rdt %d/%d busy %d head %d\n",
			 rd->rx_next, rd->rx_rdt, rd->rx_rdt_want,
			 rd->rx_busy, rd->rx_head != NULL);
	udi_debug_printf("em: diag tx %d/%d tdt %d q %d free %d intr %u\n",
			 rd->tx_cons, rd->tx_prod, rd->tx_tdt,
			 rd->txq_head != NULL, rd->tx_free != NULL,
			 (unsigned)rd->n_intr);
#endif
	if (!rd->up || rd->unbind_cb != NULL)
		return;
	ctrl_request(rd, REQ_LINK);
	rx_kick(rd);
	tx_reclaim(rd);
	tx_start_queued(rd);
	if (rd->tx_cons != rd->tx_prod && rd->link_up) {
		if (rd->tx_cons == rd->tx_cons_seen) {
			if (++rd->tx_stall_ticks >= EM_TX_WATCHDOG) {
				udi_debug_printf("em: transmit stalled\n");
				rd->tx_stall_ticks = 0;
				rd->up = FALSE;
				ctrl_request(rd, REQ_RESET);
				return;
			}
		} else
			rd->tx_stall_ticks = 0;
		rd->tx_cons_seen = rd->tx_cons;
		tx_kick(rd);
	} else
		rd->tx_stall_ticks = 0;
}

/* ---- management --------------------------------------------------------- */

static void
em_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = udi_strlen(v) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

static void
em_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	static const char hex[] = "0123456789ABCDEF";
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "if_num");
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "if_media", "eth");
		a++;
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
		}
		id[12] = 0;
		set_attr_str(a, "identifier", id);
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, EM_OPS_CTRL);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

/*
 * UDI_DMGMT_UNBIND (the NSR is gone): wait for the engines, quiesce the
 * chip (reset), stop the tick, detach the interrupt, unbind from the
 * bus, free everything, ack.
 */
static void td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static udi_boolean_t
engines_idle(em_rdata_t *rd)
{
	int i;

	for (i = 0; i < ENG_SCRIPTS; i++)
		if (rd->eng[i].busy)
			return FALSE;
	return rd->cop == C_NONE && !rd->status_busy && !rd->rx_busy;
}

/* A flow finished: an unbind or a teardown may be waiting for that. */
static void
idle_check(em_rdata_t *rd)
{
	if (rd->unbind_cb != NULL)
		unbind_try(rd);
	else if (rd->td_step == TD_WAIT)
		teardown_step(rd);
}

static void
teardown_step(em_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;
	int i;

	switch (rd->td_step) {
	case TD_WAIT:
		if (rd->tick_on) {
			udi_timer_cancel(rd->eng[ENG_TICK].gcb);
			rd->tick_on = FALSE;
		}
		rd->up = FALSE;
		rd->enabled = FALSE;
		if (!engines_idle(rd) || rd->unbind_cb != NULL)
			return;		/* idle_check calls again */
		rd->td_step = TD_QUIESCE;
		ctrl_start(rd, C_TEARDOWN);
		return;
	case TD_DETACH:
		if (rd->intr_attached) {
			udi_cb_alloc(td_detach_cb, rd->eng[ENG_STAT].gcb,
				     EM_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		rd->td_step = TD_UNBIND;
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td_step = TD_FREE;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TD_FREE:
		for (i = 0; i < rd->n_grant; i++)
			udi_dma_free(rd->g[i].dmah);
		rd->n_grant = 0;
		if (rd->have_path)
			udi_buf_path_free(rd->buf_path);
		rd->have_path = FALSE;
		/* (both null unless the bind failed on the way) */
		if (rd->intr_channel != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel);
		rd->intr_channel = UDI_NULL_CHANNEL;
		udi_pio_unmap(rd->isr);
		udi_pio_unmap(rd->vm);
		udi_pio_unmap(rd->cfg);
		udi_dma_constraints_free(rd->constraints);
		while ((t = rd->tx_free) != NULL) {
			rd->tx_free = t->chain;
			if (t->tx_buf != NULL)
				udi_buf_free(t->tx_buf);
			udi_cb_free(UDI_GCB(t));
		}
		while ((r = rd->rx_head) != NULL) {
			rd->rx_head = r->chain;
			if (r->rx_buf != NULL)
				udi_buf_free(r->rx_buf);
			udi_cb_free(UDI_GCB(r));
		}
		rd->rx_tail = NULL;
		if (rd->mta != NULL)
			udi_mem_free(rd->mta);
		rd->mta = NULL;
		for (i = 0; i < ENG_N; i++) {
			if (rd->eng[i].mem != NULL)
				udi_mem_free(rd->eng[i].mem);
			rd->eng[i].mem = NULL;
			if (rd->eng[i].gcb != NULL)
				udi_cb_free(rd->eng[i].gcb);
			rd->eng[i].gcb = NULL;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		rd->td_step = TD_NONE;
		udi_debug_printf("em: unbound (%u tx, %u rx, %u rx errors, "
				 "%u interrupts, %u resets)\n",
				 (unsigned)rd->tx_packets,
				 (unsigned)rd->rx_packets,
				 (unsigned)rd->rx_errors, (unsigned)rd->n_intr,
				 (unsigned)rd->resets);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
em_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	rd->td_step = TD_UNBIND;
	teardown_step(rd);
}

static void
em_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->unbind_mgmt != NULL) {
		rd->bind_gcb = NULL;
		udi_cb_free(UDI_GCB(cb));
		teardown_step(rd);
	}
}

static void
em_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("em: unbind\n");
	rd->unbind_mgmt = cb;
	rd->want_disable = FALSE;
	rd->enable_cb = NULL;
	rd->req = 0;
	rd->td_step = TD_WAIT;
	teardown_step(rd);
}

static void
em_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(em_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
em_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->isr = UDI_NULL_PIO_HANDLE;
		rd->intr_channel = rd->tx_channel = rd->rx_channel =
			UDI_NULL_CHANNEL;
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
em_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, EM_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	em_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng[rd->init_i].gcb = new_cb;
	if (++rd->init_i < ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, EM_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	em_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	em_rdata_t *rd = gcb->context;

	if (rd->init_i < ENG_SCRIPTS) {
		rd->eng[rd->init_i].mem = mem;
		if (++rd->init_i < ENG_SCRIPTS) {
			udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE,
				      UDI_MEM_MOVABLE);
			return;
		}
		/* the MTA shadow (zeroed: no multicast) */
		udi_mem_alloc(bind_mem_got, gcb, 4 * EM_MTA_MAX, 0);
		return;
	}
	rd->mta = mem;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, EM_BAR0_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	em_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 7 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, EM_BAR0_LEN,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	case 1:
		rd->isr = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->cfg = h;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	em_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->n_grant = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, EM_GRANT, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	em_rdata_t *rd = gcb->context;
	em_grant_t *g = &rd->g[rd->n_grant];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < EM_GRANT) {
		udi_debug_printf("em: DMA grant %d unusable\n",
				 (int)rd->n_grant);
		if (mem != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->n_grant < EM_NGRANT) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, EM_GRANT, 0);
		return;
	}
	/* chip probe on the CTRL engine; continues in bind_continue */
	ctrl_start(rd, C_PROBE);
}

static void
bind_continue(em_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, EM_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	em_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, EM_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	em_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
em_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, EM_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	em_rdata_t *rd = gcb->context;
	udi_time_t t;

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_event_cb < EM_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(bind_event_cb, gcb, EM_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = EM_TICK_MS / 1000;
	t.nanoseconds = (EM_TICK_MS % 1000) * 1000000UL;
	udi_timer_start_repeating(em_tick, rd->eng[ENG_TICK].gcb, t);
	rd->tick_on = TRUE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

/* ---- NIC control ---------------------------------------------------------- */

static void nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
em_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
em_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	em_rdata_t *rd = gcb->context;

	/* nothing of an earlier client */
	rd->promisc = rd->allmulti = rd->mc_overflow = FALSE;
	udi_memset(rd->mta, 0, 4 * EM_MTA_MAX);
	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(nic_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  EM_OPS_TX, rd);
}

static void
nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	em_rdata_t *rd = gcb->context;

	rd->tx_channel = ch;
	udi_channel_spawn(nic_bind_rx_ch, gcb, gcb->channel, rd->rx_chan_index,
			  EM_OPS_RX, rd);
}

static void
nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	em_rdata_t *rd = gcb->context;

	rd->rx_channel = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(nic_bind_tx_cb, gcb, EM_CB_NIC_TX, rd->tx_channel);
}

static void
nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	em_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < EM_NTXCB) {
		udi_cb_alloc(nic_bind_tx_cb, gcb, EM_CB_NIC_TX,
			     rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = (rd->dflags & DF_FAST) ? UDI_NIC_FASTETHER :
			 UDI_NIC_GIGETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;		/* no checksum offload */
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = EM_MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

/*
 * udi_nd_unbind_req: the NSR goes away.  Stop the chip (a reset: no DMA
 * after it), wait for every flow that holds one of the NSR's cbs, then
 * free the receive cbs we hold (theirs, handed to us: netmap.c expects
 * the ND to free them) and the transmit cbs we hold (ours).
 */
static void
unbind_try(em_rdata_t *rd)
{
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;
	udi_nic_cb_t *cb;

	if (rd->unbind_cb == NULL || !engines_idle(rd) || rd->want_disable)
		return;
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	cb = rd->unbind_cb;
	rd->unbind_cb = NULL;
	rd->nic_bound = FALSE;
	/* a region's end destroys its bind channels only */
	if (rd->tx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->tx_channel);
	if (rd->rx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->rx_channel);
	rd->tx_channel = rd->rx_channel = UDI_NULL_CHANNEL;
	udi_nsr_unbind_ack(cb, UDI_OK);
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

static void
em_nd_unbind_req(udi_nic_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	if (rd->enable_cb != NULL) {
		/* an enable not finished: refuse it (netmap frees the cb) */
		udi_nic_cb_t *e = rd->enable_cb;

		rd->enable_cb = NULL;
		udi_nsr_enable_ack(e, UDI_STAT_ABORTED);
	}
	rd->want_disable = TRUE;
	ctrl_sched(rd);
	unbind_try(rd);
}

static void
em_nd_enable_req(udi_nic_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	ctrl_sched(rd);
}

static void
em_nd_disable_req(udi_nic_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	/* udi_nd_disable_req has no ack: the cb is ours to free (as
	 * shrkudi and pseudond do) */
	udi_cb_free(UDI_GCB(cb));
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	rd->want_disable = TRUE;
	ctrl_sched(rd);
}

/*
 * The multicast hash (8254x SDM, MTA): 12 bits of the address picked by
 * RCTL.MO (0: bits 47:36), reduced to the table size (4096 bits, or 1024
 * on ICH/PCH: e1000_hash_mc_addr_generic's shift).
 */
static void
mta_add(em_rdata_t *rd, const udi_ubit8_t *a)
{
	udi_ubit32_t mask = rd->mta_n * 32 - 1, h;
	int shift = 0;

	while ((mask >> shift) != 0xFF)
		shift++;
	h = (((udi_ubit32_t)a[4] >> (8 - shift)) |
	     ((udi_ubit32_t)a[5] << shift)) & mask;
	rd->mta[(h >> 5) & (rd->mta_n - 1)] |= 1UL << (h & 31);
}

/*
 * ADD_MULTI/DEL_MULTI: data_buf holds addresses; the ones from index
 * `indicator` on are the complete set to enable (shrkudi's reading of
 * the NIC spec; the original mapper sends the whole set with indicator 0).
 */
static udi_status_t
mcast_set(em_rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];
	udi_size_t n, i;

	n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;
	if (cb->indicator > n)
		return UDI_STAT_INVALID_STATE;	/* the old set stays */
	udi_memset(rd->mta, 0, 4 * EM_MTA_MAX);
	rd->mc_overflow = FALSE;
	if (n - cb->indicator > EM_MAX_MCAST) {
		rd->mc_overflow = TRUE;
		return UDI_OK;
	}
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;		/* not a group address */
		mta_add(rd, a);
	}
	return UDI_OK;
}

static void
ctrl_mac_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
em_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = mcast_set(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_done, UDI_GCB(cb), rd->mac, 6,
			      cb->data_buf, 0, cb->data_buf != NULL ?
			      cb->data_buf->buf_size : 0, rd->buf_path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->enabled)
			ctrl_request(rd, REQ_RESET);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	/* a bring-up on its way may have taken the old settings already */
	if (st == UDI_OK && (rd->enabled || rd->enable_cb != NULL))
		ctrl_request(rd, REQ_FILTER);
	udi_nsr_ctrl_ack(cb, st);
}

static void
em_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	em_rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_full;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = 0;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t em_mgmt_ops = {
	em_usage_ind,
	em_enumerate_req,
	em_devmgmt_req,
	em_final_cleanup_req
};
static udi_bus_device_ops_t em_bus_dev_ops = {
	em_bus_channel_event_ind,
	em_bus_bind_ack,
	em_bus_unbind_ack,
	em_intr_attach_ack,
	em_intr_detach_ack
};
static udi_intr_handler_ops_t em_intr_ops = {
	em_intr_channel_event_ind,
	em_intr_event_ind
};
static udi_nd_ctrl_ops_t em_nd_ctrl_ops = {
	em_nd_ctrl_channel_event_ind,
	em_nd_bind_req,
	em_nd_unbind_req,
	em_nd_enable_req,
	em_nd_disable_req,
	em_nd_ctrl_req,
	em_nd_info_req
};
static udi_nd_tx_ops_t em_nd_tx_ops = {
	em_nd_tx_channel_event_ind,
	em_nd_tx_req,
	em_nd_exp_tx_req
};
static udi_nd_rx_ops_t em_nd_rx_ops = {
	em_nd_rx_channel_event_ind,
	em_nd_rx_rdy
};

static const udi_ubit8_t em_flags_8[8] = { 0 };

static udi_primary_init_t em_primary_init = {
	&em_mgmt_ops,
	em_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (em_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t em_ops_init_list[] = {
	{ EM_OPS_DEV, EM_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&em_bus_dev_ops, em_flags_8 },
	{ EM_OPS_CTRL, EM_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&em_nd_ctrl_ops, em_flags_8 },
	{ EM_OPS_TX, EM_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&em_nd_tx_ops, em_flags_8 },
	{ EM_OPS_RX, EM_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&em_nd_rx_ops, em_flags_8 },
	{ EM_OPS_IRQ, EM_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&em_intr_ops, em_flags_8 },
	{ 0 }
};

static udi_cb_init_t em_cb_init_list[] = {
	{ EM_CB_BUS_BIND, EM_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ EM_CB_INTR, EM_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ EM_CB_INTR_EVENT, EM_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ EM_CB_NIC_STATUS, EM_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ EM_CB_NIC_TX, EM_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ EM_CB_INTR_DETACH, EM_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t em_gcb_init_list[] = {
	{ EM_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&em_primary_init,
	NULL,			/* secondary regions */
	em_ops_init_list,
	em_cb_init_list,
	em_gcb_init_list,
	NULL			/* cb_select_list */
};
