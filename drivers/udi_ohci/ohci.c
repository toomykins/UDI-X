/*
 * drivers/udi_ohci/ohci.c -- UDI 1.01 driver for OpenHCI 1.0a USB 1.1
 * host controllers, on PCI (class 0c/03/10) or on a platform bus
 * (device tree "generic-ohci", "allwinner,sun8i-h3-ohci").  It is the
 * provider side of the udi_usbhc metalanguage (meta/usbhc); the USB bus
 * driver udi_usbd binds to it as its child.  Control, bulk and interrupt
 * transfers at full and low speed; no isochronous transfers.
 *
 * Written from the OpenHCI 1.0a specification, with OpenBSD's ohci(4)
 * (sys/dev/usb/ohci.c rev 1.166, ohcireg.h rev 1.14) as the reference for
 * the controller bring-up and root-port sequences; the register and
 * descriptor definitions in ohci_hw.h are a port of ohcireg.h.  The UDI
 * structure (register-script engine, endpoint/transfer tables, chunks,
 * bounce blocks, quarantine) is this tree's udi_uhci.  What came from
 * where: PROVENANCE.md.  Strict ISO C90, one region.
 *
 * Copyright (c) 1998 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * This code is derived from software contributed to The NetBSD Foundation
 * by Lennart Augustsson (lennart@augustsson.net) at
 * Carlstedt Research & Technology.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * UDI driver: Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 *
 * Structure
 *
 *   Registers: register set 0 (PCI BAR 0, or the platform node's reg[0]),
 *   0x100 bytes, 32-bit accesses only.  No PCI configuration access at
 *   all (the PCI binding owns the command register; a platform node has
 *   no configuration space), so the PCI and the platform binding run the
 *   same code.  Three PIO handles on it: the register-script interpreter
 *   (vm_list, udi_atl1e's engine as in udi_uhci/udi_ehci; one CTRL
 *   engine runs bring-up, stop, root-port requests and the 100 ms port
 *   poll), the interrupt preprocessing list, and a one-register "kick"
 *   list that writes HcCommandStatus ControlListFilled / BulkListFilled
 *   on its own cb, so a 50 ms port reset on the CTRL engine never delays
 *   a transfer.
 *
 *   Platform resources (udi_x_platform.h, "resources already on" mode): an H3 OHCI node (sun8i-h3.dtsi,
 *   e.g. ohci0 usb@1c1a400) needs clocks 0..2 = CLK_BUS_EHCIn,
 *   CLK_BUS_OHCIn, CLK_USB_OHCIn (the 12/48 MHz OHCI clock), resets
 *   0..1 = RST_BUS_EHCIn, RST_BUS_OHCIn, and phys 0 = the usbphy port n
 *   (usb-phy: CLK_USB_PHYn, RST_USB_PHYn, its PMU's SIDDQ and HCI
 *   pass-by bits at the HCI base + 0x800).  The OS (kernel / PHY
 *   service) does all of that before enumerating the node; the driver
 *   touches none of it.
 *
 *   Interrupts: the preprocessing list reads HcInterruptStatus and
 *   claims WritebackDoneHead and UnrecoverableError (the only sources
 *   enabled; all ones = device gone: UNCLAIMED), writes them back (W1C)
 *   and hands them to the region.  Root-hub changes are found by the
 *   100 ms poll (RHSC is not enabled: it would fire until the change
 *   bits are cleared).  A repeating 10 ms timer is the safety net: it
 *   sweeps and scans too, so the driver also works with no interrupt.
 *
 *   Schedule: the 32 HCCA interrupt-table entries all point at one
 *   skeleton interrupt ED (sKip set), so interrupt endpoints are polled
 *   every frame (more often than bInterval asks: allowed).  The control
 *   and bulk lists start at skeleton EDs too.  Every open endpoint owns
 *   one ED and one dummy TD (its TailP, for good) from EP_OPEN to
 *   EP_CLOSE; the ED is linked right after its list's skeleton.  The
 *   done queue is not used: completions are found by reading the EDs
 *   and TDs of the chunks in flight (see "chunks").
 *
 *   DMA memory (every udi_dma_mem_alloc is one 4 KiB page below 4 GiB):
 *     pages 0..OHCI_NDESC_PAGES-1   16-byte descriptor slots (EDs, TDs,
 *                              8-byte SETUP packets); page 0's slots
 *                              0-15 are the HCCA (256-byte aligned as
 *                              the page is), 16-18 the skeleton EDs
 *     next OHCI_NBB_PAGES pages     bounce buffers in 512-byte blocks
 *   11 pages in all.
 *
 *   Cache coherence (the H3 is not coherent):
 *   every descriptor or bounce access is bracketed by udi_dma_sync.  The
 *   writer side: a chunk's TDs (and its OUT data) are synced (UDI_DMA_OUT)
 *   before the ED's HeadP points at them, the HeadP write is synced
 *   before the list-filled kick; an ED being linked is written and synced
 *   before the endpoint's OPEN is acked.  The reader side: a "sweep"
 *   (its own cb) syncs every descriptor page (UDI_DMA_IN | UDI_DMA_OUT)
 *   before the ED/TD scan reads anything the controller wrote, and IN
 *   data is synced (UDI_DMA_IN) before it is copied out.  Writes that
 *   need no reply (sKip on an abort, unlinks, a halted ED's HeadP reset)
 *   ask for a sweep, which publishes them; udi_dma_mem_barrier orders
 *   the stores within each step.
 *
 *   Chunks: one transfer per endpoint is on the hardware at a time
 *   (later ones queue).  A transfer moves in chunks: [SETUP TD] [one
 *   data TD of up to 4 KiB in one bounce page] [status TD], linked
 *   ED.HeadP -> ... -> the endpoint's dummy TD.  The ED is idle (HeadP
 *   = TailP = dummy) when a chunk starts; starting it is one HeadP
 *   write.  Data toggles live in the ED's toggleCarry (data TDs take
 *   the carry; SETUP is DATA0, status DATA1) and are copied to the
 *   endpoint after every chunk, so EP_RESET and an abort restart
 *   with the right toggle.  Every TD rounds (R = 1): a short packet
 *   retires its TD without halting, and a control transfer goes on to
 *   its status stage.  A chunk has stopped when HeadP is back on the
 *   dummy (every TD retired) or the ED is Halted (a TD failed: the
 *   condition code says why; the driver puts HeadP back on the dummy).
 *
 *   Reuse safety: a chunk that ended cleanly (HeadP on the dummy) is
 *   reused only two frames later by the HCCA frame number: retiring a TD
 *   also writes its NextTD (the done-queue link), which OHCI 1.0a does
 *   not order before the HeadP update, but every write of a frame's
 *   retirements is done within that frame (chunk_fq, fq_age).  A halted
 *   chunk, and one taken off the hardware by an abort, a timeout or a
 *   close, go into quarantine (three generations aged by the tick, as in
 *   udi_uhci).  An abort sets the ED's sKip and keeps the endpoint quiet
 *   for three ticks (the controller lets go of a skipped ED at the next
 *   frame); then HeadP goes back to the dummy and sKip off.
 *
 *   Unbind (UDI_DMGMT_UNBIND): tick off, controller halted (HCFS reset),
 *   engines idle, interrupt detached (and our interrupt channel closed),
 *   udi_bus_unbind_req, then every DMA page, PIO handle, memory block, cb,
 *   the constraints and the buffer path freed before the ack.  A usbhc
 *   unbind waits for a root-port request in flight to be acked first.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_PCI_VERSION
#define UDI_PCI_VERSION		0x101
#endif
#ifndef UDI_USBHC_VERSION
#define UDI_USBHC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_usbhc.h>

#include "ohci_hw.h"

#ifdef OHCI_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define OHCI_META_BUS		1
#define OHCI_META_HC		2

#define OHCI_OPS_DEV		1
#define OHCI_OPS_HC		2
#define OHCI_OPS_IRQ		3

#define OHCI_CB_BUS_BIND	1
#define OHCI_CB_INTR		2
#define OHCI_CB_INTR_EVENT	3
#define OHCI_CB_EVENT		4
#define OHCI_CB_GCB		5
#define OHCI_CB_INTR_DETACH	6

/* ---- tunables ---------------------------------------------------------- */

#ifndef OHCI_TICK_MS
#define OHCI_TICK_MS		10	/* sweep / timeout / quarantine tick */
#endif
#define OHCI_POLL_TICKS		((100 + OHCI_TICK_MS - 1) / OHCI_TICK_MS)

#define OHCI_PAGE		4096
#define OHCI_SLOT		16
#define OHCI_SLOTS_PER_PAGE	(OHCI_PAGE / OHCI_SLOT)
#define OHCI_NDESC_PAGES	3
#define OHCI_NSLOT		(OHCI_NDESC_PAGES * OHCI_SLOTS_PER_PAGE)
#define OHCI_NBB_PAGES		8
#define OHCI_BB_BLOCK		512
#define OHCI_BB_PER_PAGE	(OHCI_PAGE / OHCI_BB_BLOCK)
#define OHCI_NBB		(OHCI_NBB_PAGES * OHCI_BB_PER_PAGE)
#define OHCI_PG_DESC		0
#define OHCI_PG_BB		(OHCI_PG_DESC + OHCI_NDESC_PAGES)
#define OHCI_NPAGE		(OHCI_PG_BB + OHCI_NBB_PAGES)
#define OHCI_DMAP_WORDS		(OHCI_NSLOT / 32)
#define OHCI_BMAP_WORDS		((OHCI_NBB + 31) / 32)

#define OHCI_CHUNK_MAX		OHCI_PAGE	/* data bytes per chunk */

#define OHCI_NEP		32
#define OHCI_NXFER		64
/* udi_usbhc limits stated in the bind ack: transfers
   are cut into chunks, so these are policy, not hardware limits */
#define OHCI_MAX_XFER		0x100000UL	/* 1 MiB */
#define OHCI_MAX_CTRL		0xFFFFU		/* any wLength */
#define OHCI_NPORTQ		8
#define OHCI_NONE		0xFF
#define OHCI_NUM_INTR_EVENT_CBS	4
#define OHCI_NEV		(OHCI_MAX_PORTS + 1)	/* ports + HC error */
#define OHCI_EV_ERR		OHCI_MAX_PORTS

/* the interrupts the driver enables (and the preprocessing list claims) */
#define OHCI_INTRS		(OHCI_WDH | OHCI_UE)

/* times (ms) */
#define OHCI_BUS_RESET_MS	50	/* USB 2.0 7.1.7.5: >= 50 ms */
#define OHCI_SMM_MS		100	/* OpenBSD ohci_handover */
#define OHCI_HCR_MS		10	/* HCR clears in 10 us nominally */
#define OHCI_PORT_RESET_MS	17	/* x3: a 50 ms root port reset */
#define OHCI_PORT_PRS_MS	50	/* budget for PRS to clear */
#define OHCI_STOP_MS		2	/* a frame after HCFS = RESET */
#define OHCI_QUIET_TICKS	3	/* sKip set to HeadP reset */

/* descriptor slots: HCCA (0-15), skeleton EDs (classes 0-2) */
#define SK_HCCA			0
#define SK_HCCA_SLOTS		(OHCI_HCCA_SIZE / OHCI_SLOT)
#define SK_INTR			16
#define SK_CTRL			17
#define SK_BULK			18
#define SK_N			19
#define CLS_INTR		0
#define CLS_CTRL		1
#define CLS_BULK		2
#define OHCI_NCLS		3

/* ---- the register-script interpreter (udi_atl1e's, as udi_ehci's) ------ */

#define OP_END		0
#define OP_W32		1
#define OP_R32		2
#define OP_POLL		3
#define OP_RMW		4
#define OP_WAIT		5

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	64
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	200	/* register reads per poll round */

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
 * Entries are 16 bytes {op, offset, a, b}; reads store into a.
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
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(23),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(24),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(25),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing, raises no
 * event); labels 1-3 read HcInterruptStatus.  All ones (device gone) and
 * none of OHCI_INTRS set are UNCLAIMED (a shared line, or a status bit
 * that is not enabled, such as SF every frame); else those bits are
 * written back (W1C) and are the intr_result.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, OHCI_INTERRUPT_STATUS },
	MOV(R1, R0), ADDI(R1, 1),
	SKIPNZ(R1), BR(9),				/* all ones: gone */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, OHCI_INTRS },
	SKIPNZ(R1), BR(9),				/* not ours */
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, OHCI_INTERRUPT_STATUS },
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* HcCommandStatus = mem[0] (ControlListFilled / BulkListFilled) */
static udi_pio_trans_t kick_list[] = {
	IMM(R1, 0), LDM(R1, R0),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, OHCI_COMMAND_STATUS },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

struct ohci_rdata;
typedef void ohci_done_t(struct ohci_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_boolean_t	timed_out;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	ohci_done_t	*done;
	udi_ubit8_t	sync_pg;	/* page being synced (init) */
} ohci_eng_t;

/* teardown steps (rd->tear) */
#define TEAR_NONE	0
#define TEAR_STOP	1	/* halting the controller */
#define TEAR_WAIT	2	/* engines finishing */
#define TEAR_DETACH	3	/* interrupt detached (or never attached) */
#define TEAR_UNBIND	4	/* udi_bus_unbind_req sent */
#define TEAR_FREE	5
#define TEAR_DONE	6

/* CTRL engine operations */
#define C_NONE		0
#define C_INIT		1
#define C_STOP		2
#define C_POLL		3
#define C_PORT		4

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} ohci_page_t;

/* endpoint states */
#define EP_FREE		0
#define EP_OPEN		1
#define EP_CLOSING	2	/* ED unlinked; waits for async work */
#define EP_OPENING	3	/* ED linked; its sync before the ack */

typedef struct {
	udi_ubit8_t	state;
	udi_ubit32_t	cid;		/* the client's ep_handle (X4) */
	udi_ubit8_t	addr, epn, type, speed, in, cls;
	udi_ubit8_t	toggle;		/* ED toggleCarry when idle */
	udi_ubit8_t	next;		/* class chain */
	udi_ubit8_t	qhead, qtail;	/* transfer queue (xfer indices) */
	udi_boolean_t	quiet;		/* sKip set: no chunk before
					   quiet_until, then HeadP reset */
	udi_ubit16_t	mps;
	udi_ubit16_t	ed;		/* descriptor slot; ed + 1 = dummy TD */
	udi_ubit32_t	quiet_until;
	udi_usbhc_ep_cb_t *ep_cb;	/* ABORT/CLOSE waiting for async work;
					   OPEN in progress */
} ohci_ep_t;

/* transfer states */
#define XS_FREE		0
#define XS_QUEUED	1	/* waiting for its (next) chunk */
#define XS_START	2	/* chunk built, syncs before it goes live */
#define XS_ACTIVE	3	/* a chunk is on the hardware */
#define XS_COPY		4	/* IN data being synced and copied out */

/* transfer phases */
#define X_SETUP		0	/* control: nothing sent yet */
#define X_DATA		1
#define X_STATUS	2	/* control: only the status stage is left */

typedef struct ohci_xfer_s {
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t	state, phase, ep, next;
	udi_ubit8_t	abort_res;	/* != 0: abort when the async op ends */
	udi_ubit8_t	sstep;		/* XS_START sync steps */
	udi_boolean_t	in, short_seen, timed;
	udi_ubit32_t	off;		/* data stage bytes done */
	udi_ubit32_t	deadline;	/* tick (timed) */
	/* the current chunk */
	udi_ubit16_t	c_slot, c_nslot;	/* descriptor slot run */
	udi_ubit16_t	c_td, c_ntd;		/* the TDs within it */
	udi_ubit16_t	c_bb, c_nbb;		/* bounce block run */
	udi_ubit32_t	c_len;			/* data bytes */
	udi_ubit32_t	c_actual;
	udi_ubit8_t	c_cc;			/* condition code of a failure */
	udi_boolean_t	c_setup, c_data, c_status;	/* TDs it has */
	udi_boolean_t	c_short, c_stdone, c_clean;
	udi_ubit16_t	c_frame;		/* HCCA frame it was seen done */
} ohci_xfer_t;

typedef struct ohci_rdata {
	udi_init_context_t init_context;	/* the environment fills it in */
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_cb_t	*active_cb;	/* parent channel event */
	udi_pio_handle_t mmio;		/* register set 0: scripts */
	udi_pio_handle_t isr;		/* register set 0: preprocessing */
	udi_pio_handle_t kick;		/* register set 0: list filled */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;	/* for IN buffers we allocate */
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	ohci_eng_t	eng;
	udi_cb_t	*tick_gcb;
	udi_cb_t	*sweep_gcb;
	udi_cb_t	*kick_gcb;
	udi_ubit32_t	*kick_mem;
	ohci_page_t	pg[OHCI_NPAGE];

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_boolean_t	want_init, want_stop, want_poll;
	udi_boolean_t	init_for_bind;	/* INIT finishes a usbhc bind */
	udi_ubit16_t	e_tmp[OHCI_MAX_PORTS + 4];	/* script reads */
	udi_usbhc_port_cb_t *port_cb;	/* in progress */
	udi_usbhc_port_cb_t *portq[OHCI_NPORTQ];
	udi_ubit8_t	pq_head, pq_n;
	udi_ubit8_t	nports;
	udi_ubit32_t	map_len;	/* register set 0 bytes mapped */
	udi_ubit8_t	attr[4];	/* an enumeration attribute read */
	udi_ubit32_t	portsc[OHCI_MAX_PORTS];
	udi_ubit32_t	ctl0, fmi0, desca, descb;	/* found at bring-up */
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting for the stop */

	/* controller */
	udi_boolean_t	hc_running, dead, stopping, attached;
	udi_ubit32_t	now;		/* ticks */
	udi_ubit8_t	poll_ticks;
	udi_boolean_t	starved;	/* a chunk waits for memory */

	/* sweep (sync + scan) and kick (list filled) */
	udi_boolean_t	sweep_busy, sweep_again;
	udi_ubit8_t	sweep_pg;
	udi_boolean_t	kick_busy;
	udi_ubit32_t	kick_want;

	/* usbhc child */
	udi_channel_t	hc_ch;
	udi_boolean_t	bound;
	udi_usbhc_bind_cb_t *bind_cb;	/* bind or unbind in progress */
	udi_usbhc_bind_cb_t *unbind_cb;
	udi_usbhc_event_cb_t *ev_cb[OHCI_NEV];
	udi_boolean_t	ev_busy[OHCI_NEV];

	/* descriptor and bounce memory */
	udi_ubit32_t	dmap[OHCI_DMAP_WORDS];
	udi_ubit32_t	bmap[OHCI_BMAP_WORDS];
	udi_ubit32_t	qd[3][OHCI_DMAP_WORDS];	/* quarantine generations */
	udi_ubit32_t	qb[3][OHCI_BMAP_WORDS];
	/* retired cleanly, reusable two frames after it was seen: [0]
	   collects, [1] waits for HCCA frame fq_frame[1] + 2 */
	udi_ubit32_t	fq[2][OHCI_DMAP_WORDS];
	udi_ubit32_t	fb[2][OHCI_BMAP_WORDS];
	udi_ubit16_t	fq_frame[2];
	udi_boolean_t	fq_any[2];
	udi_ubit8_t	cls_first[OHCI_NCLS];

	/* teardown (UDI_DMGMT_UNBIND) */
	udi_boolean_t	intr_attached;
	udi_boolean_t	isr_given;	/* isr went with udi_intr_attach_req */
	udi_boolean_t	have_path;
	udi_ubit8_t	tear;		/* TEAR_* */

	/* allocated at bind: rdata must stay under UDI_MIN_ALLOC_LIMIT */
	ohci_ep_t	*ep;		/* [OHCI_NEP] */
	ohci_xfer_t	*xf;		/* [OHCI_NXFER] */
} ohci_rdata_t;

static void ctrl_sched(ohci_rdata_t *rd);
static void ctrl_step(ohci_rdata_t *rd, udi_status_t st);
static void hc_error(ohci_rdata_t *rd, udi_ubit32_t why);
static void ep_kick(ohci_rdata_t *rd, udi_ubit8_t ei);
static void kick_all(ohci_rdata_t *rd);
static void chunk_after(ohci_rdata_t *rd, ohci_xfer_t *x);
static void unbind_continue(ohci_rdata_t *rd);
static void attach_continue(ohci_rdata_t *rd, udi_status_t st);
static void bind_finish(ohci_rdata_t *rd, udi_status_t st);
static void sweep_req(ohci_rdata_t *rd);
static void kick_req(ohci_rdata_t *rd, udi_ubit32_t bits);
static void xfer_finish(ohci_rdata_t *rd, ohci_xfer_t *x, udi_ubit8_t res);
static void ep_cb_maybe_done(ohci_rdata_t *rd, udi_ubit8_t ei);
static void teardown_step(ohci_rdata_t *rd);
static void tear_check(ohci_rdata_t *rd);

/* ---- little-endian DMA access ------------------------------------------ */

/*
 * Descriptor words are shared with the controller, which reads and
 * writes them as whole 32-bit words.  Every access is one aligned 32-bit
 * load or store, with the byte order fixed by going through a byte array.
 */
typedef union {
	udi_ubit32_t	w;
	udi_ubit8_t	b[4];
} ohci_le32_t;

static udi_ubit32_t
rd32(const void *p)
{
	ohci_le32_t u;

	u.w = *(const volatile udi_ubit32_t *)p;
	return (udi_ubit32_t)u.b[0] | ((udi_ubit32_t)u.b[1] << 8) |
	       ((udi_ubit32_t)u.b[2] << 16) | ((udi_ubit32_t)u.b[3] << 24);
}

static void
wr32(void *p, udi_ubit32_t v)
{
	ohci_le32_t u;

	u.b[0] = (udi_ubit8_t)(v & 0xFF);
	u.b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	u.b[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	u.b[3] = (udi_ubit8_t)((v >> 24) & 0xFF);
	*(volatile udi_ubit32_t *)p = u.w;
}

static udi_boolean_t
tick_reached(ohci_rdata_t *rd, udi_ubit32_t t)
{
	return (rd->now - t) < 0x80000000UL;
}

/* ---- descriptor slots and bounce blocks --------------------------------- */

static ohci_page_t *
slot_pg(ohci_rdata_t *rd, udi_ubit16_t s)
{
	return &rd->pg[OHCI_PG_DESC + s / OHCI_SLOTS_PER_PAGE];
}

static udi_ubit8_t *
slot_va(ohci_rdata_t *rd, udi_ubit16_t s)
{
	return (udi_ubit8_t *)slot_pg(rd, s)->va +
	       (s % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT;
}

static udi_ubit32_t
slot_bus(ohci_rdata_t *rd, udi_ubit16_t s)
{
	return slot_pg(rd, s)->bus +
	       (udi_ubit32_t)(s % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT;
}

/* order the stores to slot s's page before the next ones */
static void
slot_bar(ohci_rdata_t *rd, udi_ubit16_t s)
{
	udi_dma_mem_barrier(slot_pg(rd, s)->dmah);
}

static ohci_page_t *
bb_pg(ohci_rdata_t *rd, udi_ubit16_t b)
{
	return &rd->pg[OHCI_PG_BB + b / OHCI_BB_PER_PAGE];
}

static udi_ubit8_t *
bb_va(ohci_rdata_t *rd, udi_ubit16_t b)
{
	return (udi_ubit8_t *)bb_pg(rd, b)->va +
	       (b % OHCI_BB_PER_PAGE) * OHCI_BB_BLOCK;
}

static udi_ubit32_t
bb_bus(ohci_rdata_t *rd, udi_ubit16_t b)
{
	return bb_pg(rd, b)->bus +
	       (udi_ubit32_t)(b % OHCI_BB_PER_PAGE) * OHCI_BB_BLOCK;
}

#define MAP_BIT(i)	((udi_ubit32_t)1 << ((i) % 32))

/* First fit: n contiguous free bits inside one "page" of per bits. */
static int
map_alloc(udi_ubit32_t *map, unsigned npages, unsigned per, unsigned n)
{
	unsigned p, i, run, bit, k;

	for (p = 0; p < npages; p++) {
		run = 0;
		for (i = 0; i < per; i++) {
			bit = p * per + i;
			if (map[bit / 32] & MAP_BIT(bit)) {
				run = 0;
				continue;
			}
			if (++run == n) {
				for (k = bit + 1 - n; k <= bit; k++)
					map[k / 32] |= MAP_BIT(k);
				return (int)(bit + 1 - n);
			}
		}
	}
	return -1;
}

static void
map_set(udi_ubit32_t *map, unsigned first, unsigned n)
{
	for (; n > 0; n--, first++)
		map[first / 32] |= MAP_BIT(first);
}

static void
map_clear(udi_ubit32_t *map, unsigned first, unsigned n)
{
	for (; n > 0; n--, first++)
		map[first / 32] &= ~MAP_BIT(first);
}

/* chunk memory back to the pools now */
static void
chunk_free(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	map_clear(rd->dmap, x->c_slot, x->c_nslot);
	if (x->c_nbb)
		map_clear(rd->bmap, x->c_bb, x->c_nbb);
	x->c_nslot = x->c_nbb = 0;
}

/* chunk memory into quarantine: reusable two full ticks from now */
static void
chunk_quarantine(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	map_set(rd->qd[0], x->c_slot, x->c_nslot);
	if (x->c_nbb)
		map_set(rd->qb[0], x->c_bb, x->c_nbb);
	x->c_nslot = x->c_nbb = 0;
}

/* once per tick: the oldest generation becomes free */
static void
q_age(ohci_rdata_t *rd)
{
	unsigned w;
	udi_boolean_t any = FALSE;

	for (w = 0; w < OHCI_DMAP_WORDS; w++) {
		any |= rd->qd[2][w] != 0;
		rd->dmap[w] &= ~rd->qd[2][w];
		rd->qd[2][w] = rd->qd[1][w];
		rd->qd[1][w] = rd->qd[0][w];
		rd->qd[0][w] = 0;
	}
	for (w = 0; w < OHCI_BMAP_WORDS; w++) {
		any |= rd->qb[2][w] != 0;
		rd->bmap[w] &= ~rd->qb[2][w];
		rd->qb[2][w] = rd->qb[1][w];
		rd->qb[1][w] = rd->qb[0][w];
		rd->qb[0][w] = 0;
	}
	if (any)
		rd->starved = TRUE;	/* let waiting chunks retry */
}

/*
 * A chunk the controller retired cleanly.  Retiring a TD also writes its
 * NextTD (the done-queue link), and OHCI 1.0a does not order that before
 * the ED's HeadP update that told us the chunk is done.  It does finish
 * every write of a frame's retirements within that frame, so the memory
 * is reused only once the HCCA frame number (written at each SOF) has
 * moved two frames past the one read when the chunk was seen done
 * (fq_age).  (Taking TDs off the done queue instead would need
 * HccaDoneHead read before WDH is cleared; the preprocessing list clears
 * WDH at once.)
 */
static void
chunk_fq(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	map_set(rd->fq[0], x->c_slot, x->c_nslot);
	if (x->c_nbb)
		map_set(rd->fb[0], x->c_bb, x->c_nbb);
	rd->fq_frame[0] = x->c_frame;
	rd->fq_any[0] = TRUE;
	x->c_nslot = x->c_nbb = 0;
}

/* the HCCA frame number, as the last sweep brought it in */
static udi_ubit16_t
hcca_frame(ohci_rdata_t *rd)
{
	return (udi_ubit16_t)(rd32((udi_ubit8_t *)rd->pg[OHCI_PG_DESC].va +
				   OHCI_HCCA_FRAME) & 0xFFFF);
}

/* after a sweep: free the waiting generation once its frames are over */
static void
fq_age(ohci_rdata_t *rd)
{
	udi_ubit16_t d = (udi_ubit16_t)(hcca_frame(rd) - rd->fq_frame[1]);
	unsigned w;

	if (rd->fq_any[1] && d >= 2 && d < 0x8000) {
		for (w = 0; w < OHCI_DMAP_WORDS; w++) {
			rd->dmap[w] &= ~rd->fq[1][w];
			rd->fq[1][w] = 0;
		}
		for (w = 0; w < OHCI_BMAP_WORDS; w++) {
			rd->bmap[w] &= ~rd->fb[1][w];
			rd->fb[1][w] = 0;
		}
		rd->fq_any[1] = FALSE;
		rd->starved = TRUE;
	}
	if (!rd->fq_any[1] && rd->fq_any[0]) {
		udi_memcpy(rd->fq[1], rd->fq[0], sizeof rd->fq[0]);
		udi_memcpy(rd->fb[1], rd->fb[0], sizeof rd->fb[0]);
		udi_memset(rd->fq[0], 0, sizeof rd->fq[0]);
		udi_memset(rd->fb[0], 0, sizeof rd->fb[0]);
		rd->fq_frame[1] = rd->fq_frame[0];
		rd->fq_any[1] = TRUE;
		rd->fq_any[0] = FALSE;
	}
}

/* the controller is stopped: nothing it saw can be in use */
static void
q_flush(ohci_rdata_t *rd)
{
	unsigned g, w;

	for (g = 0; g < 2; g++) {
		for (w = 0; w < OHCI_DMAP_WORDS; w++) {
			rd->dmap[w] &= ~rd->fq[g][w];
			rd->fq[g][w] = 0;
		}
		for (w = 0; w < OHCI_BMAP_WORDS; w++) {
			rd->bmap[w] &= ~rd->fb[g][w];
			rd->fb[g][w] = 0;
		}
		rd->fq_any[g] = FALSE;
	}

	for (g = 0; g < 3; g++) {
		for (w = 0; w < OHCI_DMAP_WORDS; w++) {
			rd->dmap[w] &= ~rd->qd[g][w];
			rd->qd[g][w] = 0;
		}
		for (w = 0; w < OHCI_BMAP_WORDS; w++) {
			rd->bmap[w] &= ~rd->qb[g][w];
			rd->qb[g][w] = 0;
		}
	}
}

/* ---- script building and running (udi_atl1e's engine) ------------------ */

static void
s_begin(ohci_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(ohci_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value an R32 entry read */
static udi_ubit32_t
s_val(ohci_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_eng_t *e = &rd->eng;

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(ohci_eng_t *e, udi_ubit32_t ms)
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
	ohci_rdata_t *rd = gcb->context;
	ohci_eng_t *e = &rd->eng;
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
	if (st == UDI_OK && result == VM_POLL_OUT)
		e->timed_out = TRUE;
	if (st == UDI_OK && result != VM_DONE) {
		if (!e->timed_out)
			udi_debug_printf("ohci: register script failed (%d) "
					 "at entry %d\n", (int)result,
					 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script; done(rd, status) when finished. */
static void
eng_run(ohci_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	ohci_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->timed_out = FALSE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* sync every descriptor page on the CTRL engine's cb, then done(rd, OK) */
static void
eng_sync_cb(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_eng_t *e = &rd->eng;

	if (++e->sync_pg < OHCI_NDESC_PAGES) {
		udi_dma_sync(eng_sync_cb, gcb,
			     rd->pg[OHCI_PG_DESC + e->sync_pg].dmah, 0,
			     OHCI_PAGE, UDI_DMA_IN | UDI_DMA_OUT);
		return;
	}
	e->busy = FALSE;
	e->done(rd, UDI_OK);
}

static void
eng_sync(ohci_eng_t *e, ohci_rdata_t *rd, ohci_done_t *done)
{
	udi_assert(!e->busy);
	e->busy = TRUE;
	e->done = done;
	e->sync_pg = 0;
	udi_dma_sync(eng_sync_cb, e->gcb, rd->pg[OHCI_PG_DESC].dmah, 0,
		     OHCI_PAGE, UDI_DMA_IN | UDI_DMA_OUT);
}

/* ---- sweep: sync the descriptor pages, then scan ------------------------ */

static void scan_all(ohci_rdata_t *rd);

static void
sweep_cb(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;

	if (++rd->sweep_pg < OHCI_NDESC_PAGES) {
		udi_dma_sync(sweep_cb, gcb,
			     rd->pg[OHCI_PG_DESC + rd->sweep_pg].dmah, 0,
			     OHCI_PAGE, UDI_DMA_IN | UDI_DMA_OUT);
		return;
	}
	rd->sweep_again = FALSE;
	scan_all(rd);			/* sweep_busy: requests set again */
	rd->sweep_busy = FALSE;
	if (rd->sweep_again && rd->tear < TEAR_WAIT) {
		rd->sweep_again = FALSE;
		sweep_req(rd);		/* publish what the scan wrote */
		return;
	}
	tear_check(rd);
}

/*
 * Make every descriptor write so far visible to the controller and every
 * controller write visible to us, then look at the chunks in flight.
 */
static void
sweep_req(ohci_rdata_t *rd)
{
	if (rd->sweep_gcb == NULL)
		return;
	if (rd->sweep_busy) {
		rd->sweep_again = TRUE;
		return;
	}
	rd->sweep_busy = TRUE;
	rd->sweep_pg = 0;
	udi_dma_sync(sweep_cb, rd->sweep_gcb, rd->pg[OHCI_PG_DESC].dmah, 0,
		     OHCI_PAGE, UDI_DMA_IN | UDI_DMA_OUT);
}

/* ---- kick: ControlListFilled / BulkListFilled --------------------------- */

static void
kick_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	  udi_ubit16_t result)
{
	ohci_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	rd->kick_busy = FALSE;
	if (rd->kick_want != 0)
		kick_req(rd, 0);
	tear_check(rd);
}

static void
kick_req(ohci_rdata_t *rd, udi_ubit32_t bits)
{
	rd->kick_want |= bits;
	if (rd->kick_busy || rd->kick_want == 0 || !rd->hc_running ||
	    rd->dead || rd->kick_gcb == NULL)
		return;
	rd->kick_busy = TRUE;
	rd->kick_mem[0] = rd->kick_want;
	rd->kick_want = 0;
	udi_pio_trans(kick_done, rd->kick_gcb, rd->kick, 0, NULL,
		      rd->kick_mem);
}

/* ---- schedule ---------------------------------------------------------- */

/*
 * The HCCA and the skeleton EDs (cf. ohci_init: the dummy control, bulk
 * and interrupt-tree EDs).  OpenBSD's 63-ED interrupt tree is reduced to
 * one interrupt ED that every HCCA interrupt-table entry points at.  Only
 * called while the controller is stopped and nothing is open.
 */
static void
sched_init(ohci_rdata_t *rd)
{
	udi_ubit8_t *hcca, *p;
	unsigned i;

	udi_memset(rd->dmap, 0, sizeof rd->dmap);
	udi_memset(rd->bmap, 0, sizeof rd->bmap);
	udi_memset(rd->qd, 0, sizeof rd->qd);
	udi_memset(rd->qb, 0, sizeof rd->qb);
	udi_memset(rd->fq, 0, sizeof rd->fq);
	udi_memset(rd->fb, 0, sizeof rd->fb);
	rd->fq_any[0] = rd->fq_any[1] = FALSE;
	for (i = 0; i < OHCI_NDESC_PAGES; i++)
		udi_memset(rd->pg[OHCI_PG_DESC + i].va, 0, OHCI_PAGE);
	i = (unsigned)map_alloc(rd->dmap, OHCI_NDESC_PAGES,
				OHCI_SLOTS_PER_PAGE, SK_N);
	udi_assert(i == 0);
	for (i = SK_INTR; i < SK_N; i++) {
		p = slot_va(rd, (udi_ubit16_t)i);
		wr32(p + OHCI_ED_FLAGS, OHCI_ED_SKIP);
		wr32(p + OHCI_ED_TAILP, 0);
		wr32(p + OHCI_ED_HEADP, 0);
		wr32(p + OHCI_ED_NEXTED, 0);
	}
	hcca = slot_va(rd, SK_HCCA);
	for (i = 0; i < OHCI_NO_INTRS; i++)
		wr32(hcca + OHCI_HCCA_INTR(i), slot_bus(rd, SK_INTR));
	for (i = 0; i < OHCI_NCLS; i++)
		rd->cls_first[i] = OHCI_NONE;
	slot_bar(rd, 0);
}

static udi_ubit16_t
cls_skel(udi_ubit8_t cls)
{
	return (udi_ubit16_t)(SK_INTR + cls);
}

/* the endpoint's ED, idle (HeadP = TailP = its dummy), after the skeleton */
static void
ed_link(ohci_rdata_t *rd, udi_ubit8_t ei)
{
	ohci_ep_t *ep = &rd->ep[ei];
	udi_ubit16_t sk = cls_skel(ep->cls);
	udi_ubit8_t *ed = slot_va(rd, ep->ed), *dummy = slot_va(rd,
					(udi_ubit16_t)(ep->ed + 1));
	udi_ubit32_t f;

	f = OHCI_ED_SET_FA(ep->addr) | OHCI_ED_SET_EN(ep->epn) |
	    OHCI_ED_FORMAT_GEN | OHCI_ED_SET_MAXP((udi_ubit32_t)ep->mps);
	if (ep->type != UDI_USB_EP_CONTROL)
		f |= ep->in ? OHCI_ED_DIR_IN : OHCI_ED_DIR_OUT;
	if (ep->speed == UDI_USB_SPEED_LOW)
		f |= OHCI_ED_SPEED;
	wr32(dummy + OHCI_TD_FLAGS, 0);
	wr32(dummy + OHCI_TD_CBP, 0);
	wr32(dummy + OHCI_TD_NEXTTD, 0);
	wr32(dummy + OHCI_TD_BE, 0);
	wr32(ed + OHCI_ED_FLAGS, f);
	wr32(ed + OHCI_ED_TAILP, slot_bus(rd, (udi_ubit16_t)(ep->ed + 1)));
	wr32(ed + OHCI_ED_HEADP, slot_bus(rd, (udi_ubit16_t)(ep->ed + 1)));
	wr32(ed + OHCI_ED_NEXTED, rd32(slot_va(rd, sk) + OHCI_ED_NEXTED));
	slot_bar(rd, ep->ed);
	wr32(slot_va(rd, sk) + OHCI_ED_NEXTED, slot_bus(rd, ep->ed));
	slot_bar(rd, sk);
	ep->next = rd->cls_first[ep->cls];
	rd->cls_first[ep->cls] = ei;
}

/*
 * Cf. ohci_close_pipe / ohci_rem_ed: the predecessor skips the ED, which
 * gets sKip; the controller may still hold it (HcControlCurrentED etc.)
 * until the end of the frame, so ED and dummy go into quarantine with
 * their links intact.  A sweep publishes the writes.
 */
static void
ed_unlink(ohci_rdata_t *rd, udi_ubit8_t ei)
{
	ohci_ep_t *ep = &rd->ep[ei];
	udi_ubit16_t prev = cls_skel(ep->cls);
	udi_ubit8_t *pp = &rd->cls_first[ep->cls], *ed = slot_va(rd, ep->ed);

	while (*pp != ei) {
		udi_assert(*pp != OHCI_NONE);
		prev = rd->ep[*pp].ed;
		pp = &rd->ep[*pp].next;
	}
	*pp = ep->next;
	wr32(ed + OHCI_ED_FLAGS, rd32(ed + OHCI_ED_FLAGS) | OHCI_ED_SKIP);
	slot_bar(rd, ep->ed);
	wr32(slot_va(rd, prev) + OHCI_ED_NEXTED, rd32(ed + OHCI_ED_NEXTED));
	slot_bar(rd, prev);
	map_set(rd->qd[0], ep->ed, 2);
	sweep_req(rd);
}

/* ---- transfers ---------------------------------------------------------- */

static ohci_ep_t *
ep_of_handle(ohci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	for (i = 0; h != 0 && i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN && rd->ep[i].cid == h)
			return &rd->ep[i];
	return NULL;
}

/* an EP_OPEN's client-chosen handle is usable: non-zero, not in use */
static udi_boolean_t
cid_free(ohci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	if (h == 0)
		return FALSE;
	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].cid == h)
			return FALSE;
	return TRUE;
}

/* the endpoint an EP_OPEN in progress (EP_OPENING) belongs to */
static ohci_ep_t *
ep_of_open_cb(ohci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	unsigned i;

	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING && rd->ep[i].ep_cb == cb)
			return &rd->ep[i];
	return NULL;
}

static ohci_xfer_t *
xfer_of(ohci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < OHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL && UDI_GCB(rd->xf[i].cb) == gcb)
			return &rd->xf[i];
	return NULL;
}

/* cf. ohci_softintr's mapping of the condition code */
static udi_ubit8_t
cc_result(udi_ubit8_t cc)
{
	switch (cc) {
	case OHCI_CC_STALL:
		return UDI_USB_STALL;
	case OHCI_CC_DATA_OVERRUN:
		return UDI_USB_BABBLE;
	case OHCI_CC_BUFFER_OVERRUN:
	case OHCI_CC_BUFFER_UNDERRUN:
		return UDI_USB_DATABUF;
	case OHCI_CC_CRC:
	case OHCI_CC_BIT_STUFFING:
	case OHCI_CC_DATA_TOGGLE_MISMATCH:
	case OHCI_CC_DEVICE_NOT_RESPONDING:
	case OHCI_CC_PID_CHECK_FAILURE:
	case OHCI_CC_UNEXPECTED_PID:
		return UDI_USB_TIMEOUT;
	default:
		return UDI_USB_ERROR;
	}
}

static void start_sync_done(udi_cb_t *gcb);

/*
 * Build the next chunk of x.  Cf. ohci_alloc_std_chain +
 * ohci_device_request + ohci_device_{bulk,intr}_start.  FALSE: no
 * descriptor or bounce memory now (retried later).  TRUE: the chunk is
 * built and goes live through start_sync_done (XS_START).
 */
static udi_boolean_t
chunk_start(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	ohci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit32_t data, nslot, nbb, f, i;
	udi_boolean_t ctl = ep->type == UDI_USB_EP_CONTROL;
	udi_boolean_t setup = ctl && x->phase == X_SETUP;
	udi_boolean_t status, dtd;
	udi_ubit16_t s, b = 0, td;
	udi_ubit8_t *p;
	int r;

	if (x->phase == X_STATUS) {
		data = 0;
		dtd = FALSE;
		status = TRUE;
	} else {
		data = cb->length - x->off;
		if (data > OHCI_CHUNK_MAX)
			data = OHCI_CHUNK_MAX;
		dtd = data > 0 || !ctl;		/* bulk/intr: may be a ZLP */
		status = ctl && x->off + data >= cb->length;
	}
	nslot = (setup ? 2 : 0) + (dtd ? 1 : 0) + (status ? 1 : 0);
	nbb = (data + OHCI_BB_BLOCK - 1) / OHCI_BB_BLOCK;
	r = map_alloc(rd->dmap, OHCI_NDESC_PAGES, OHCI_SLOTS_PER_PAGE, nslot);
	if (r < 0)
		return FALSE;
	s = (udi_ubit16_t)r;
	if (nbb > 0) {
		r = map_alloc(rd->bmap, OHCI_NBB_PAGES, OHCI_BB_PER_PAGE, nbb);
		if (r < 0) {
			map_clear(rd->dmap, s, nslot);
			return FALSE;
		}
		b = (udi_ubit16_t)r;
	}
	x->c_slot = s;
	x->c_nslot = (udi_ubit16_t)nslot;
	x->c_td = (udi_ubit16_t)(s + (setup ? 1 : 0));
	x->c_ntd = (udi_ubit16_t)(nslot - (setup ? 1 : 0));
	x->c_bb = b;
	x->c_nbb = (udi_ubit16_t)nbb;
	x->c_len = data;
	x->c_setup = setup;
	x->c_data = dtd;
	x->c_status = status;
	x->c_actual = 0;
	x->c_cc = 0;
	x->c_short = x->c_stdone = x->c_clean = FALSE;

	if (!x->in && data > 0)
		udi_buf_read(cb->data_buf, x->off, data, bb_va(rd, b));

	td = x->c_td;
	if (setup) {
		/* the 8-byte SETUP packet lives in the run's first slot */
		p = slot_va(rd, s);
		udi_memcpy(p, cb->setup, 8);
		udi_memset(p + 8, 0, 8);
	}
	for (i = 0; i < x->c_ntd; i++, td++) {
		p = slot_va(rd, td);
		f = OHCI_TD_NOCC | OHCI_TD_NOINTR;
		if (setup && i == 0) {
			f |= OHCI_TD_SETUP | OHCI_TD_TOGGLE_0;
			wr32(p + OHCI_TD_CBP, slot_bus(rd, s));
			wr32(p + OHCI_TD_BE, slot_bus(rd, s) + 7);
		} else if (status && i == x->c_ntd - 1U) {
			/* status stage: opposite direction, DATA1, no data */
			f |= OHCI_TD_TOGGLE_1 | (cb->length > 0 && x->in
						 ? OHCI_TD_OUT : OHCI_TD_IN);
			wr32(p + OHCI_TD_CBP, 0);
			wr32(p + OHCI_TD_BE, 0);
		} else {
			/* data: the toggle carry; rounding: short is fine */
			f |= OHCI_TD_TOGGLE_CARRY | OHCI_TD_R |
			     (x->in ? OHCI_TD_IN : OHCI_TD_OUT);
			wr32(p + OHCI_TD_CBP, data > 0 ? bb_bus(rd, b) : 0);
			wr32(p + OHCI_TD_BE, data > 0 ? bb_bus(rd, b) +
			     data - 1 : 0);
		}
		if (i == x->c_ntd - 1U) {
			f = (f & ~(udi_ubit32_t)OHCI_TD_INTR_MASK) |
			    OHCI_TD_SET_DI(0);
			wr32(p + OHCI_TD_NEXTTD,
			     slot_bus(rd, (udi_ubit16_t)(ep->ed + 1)));
		} else
			wr32(p + OHCI_TD_NEXTTD,
			     slot_bus(rd, (udi_ubit16_t)(td + 1)));
		wr32(p + OHCI_TD_FLAGS, f);
	}
	if (setup)
		x->phase = X_DATA;
	DPRINTF(("ohci: ep %d.%d chunk off %d len %d tds %d%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)x->off, (int)data,
		 (int)x->c_ntd, setup ? " setup" : "",
		 status ? " status" : ""));
	slot_bar(rd, s);
	x->state = XS_START;
	x->sstep = 0;
	/* OUT data, then the TDs, reach memory before HeadP points there */
	if (nbb > 0 && !x->in)
		udi_dma_sync(start_sync_done, UDI_GCB(cb), bb_pg(rd, b)->dmah,
			     (b % OHCI_BB_PER_PAGE) * OHCI_BB_BLOCK, data,
			     UDI_DMA_OUT);
	else
		start_sync_done(UDI_GCB(cb));
	return TRUE;
}

/* the chunk went live: list filled */
static void
chunk_live(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	ohci_ep_t *ep = &rd->ep[x->ep];

	x->state = XS_ACTIVE;
	if (ep->cls == CLS_CTRL)
		kick_req(rd, OHCI_CLF);
	else if (ep->cls == CLS_BULK)
		kick_req(rd, OHCI_BLF);
}

static void chunk_kill(ohci_rdata_t *rd, ohci_xfer_t *x);

/*
 * The steps of a chunk going live, each after a udi_dma_sync on the
 * client's xfer cb (which may call back before it returns):
 *   0  OUT data synced (or none): sync the TD run
 *   1  TDs synced: HeadP -> first TD (with the toggle carry), sync it
 *   2  HeadP synced: active; kick the list
 * An abort meanwhile (abort_res) ends the transfer here instead.
 */
static void
start_sync_done(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_xfer_t *x = xfer_of(rd, gcb);
	ohci_ep_t *ep;
	ohci_page_t *pg;
	udi_ubit8_t *ed;
	udi_ubit8_t res;

	udi_assert(x != NULL && x->state == XS_START);
	ep = &rd->ep[x->ep];
	if (x->abort_res && x->sstep < 2) {
		/* the controller never saw the chunk */
		res = x->abort_res;
		chunk_free(rd, x);
		x->state = XS_QUEUED;
		xfer_finish(rd, x, res);
		unbind_continue(rd);
		return;
	}
	switch (x->sstep++) {
	case 0:
		pg = slot_pg(rd, x->c_slot);
		udi_dma_sync(start_sync_done, gcb, pg->dmah,
			     (x->c_slot % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT,
			     (udi_size_t)x->c_nslot * OHCI_SLOT, UDI_DMA_OUT);
		return;
	case 1:
		ed = slot_va(rd, ep->ed);
		wr32(ed + OHCI_ED_HEADP, slot_bus(rd, x->c_td) |
		     (ep->toggle ? OHCI_TOGGLECARRY : 0));
		slot_bar(rd, ep->ed);
		pg = slot_pg(rd, ep->ed);
		udi_dma_sync(start_sync_done, gcb, pg->dmah,
			     (ep->ed % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT,
			     OHCI_SLOT, UDI_DMA_OUT);
		return;
	default:
		chunk_live(rd, x);
		if (x->abort_res) {
			/* aborted while HeadP went out: take it back */
			res = x->abort_res;
			chunk_kill(rd, x);
			xfer_finish(rd, x, res);
			unbind_continue(rd);
		}
		return;
	}
}

/*
 * Has the chunk stopped?  HeadP back on the dummy: the controller retired
 * every TD (it writes HeadP after the TD); Halted: a TD failed.
 */
static udi_boolean_t
chunk_stopped(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	ohci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit32_t h = rd32(slot_va(rd, ep->ed) + OHCI_ED_HEADP);

	return (h & OHCI_HALTED) ||
	       (h & OHCI_HEADMASK) == slot_bus(rd, (udi_ubit16_t)(ep->ed + 1));
}

/*
 * Cf. ohci_softintr (non-isochronous part): actual length, condition code
 * and the next data toggle from the retired TDs.  A halted ED gets its
 * HeadP back on the dummy (not Halted, the carry kept); the chunk goes
 * into quarantine.
 */
static void
chunk_eval(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	ohci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit8_t *ed = slot_va(rd, ep->ed), *p;
	udi_ubit32_t dummy = slot_bus(rd, (udi_ubit16_t)(ep->ed + 1));
	udi_ubit32_t h = rd32(ed + OHCI_ED_HEADP), f, cbp, n;
	udi_ubit16_t i, last = (udi_ubit16_t)(x->c_td + x->c_ntd - 1);
	udi_ubit8_t cc;
	udi_boolean_t all = TRUE;

	for (i = x->c_td; ; i++) {
		p = slot_va(rd, i);
		f = rd32(p + OHCI_TD_FLAGS);
		cc = (udi_ubit8_t)OHCI_TD_GET_CC(f);
		if ((cc & OHCI_CC_NOT_ACCESSED_MASK) == OHCI_CC_NOT_ACCESSED) {
			all = FALSE;		/* never reached */
			break;
		}
		if (x->c_setup && i == x->c_td) {
			/* SETUP */
		} else if (x->c_status && i == last) {
			if (cc == OHCI_CC_NO_ERROR)
				x->c_stdone = TRUE;
		} else {
			/* the data TD: CBP 0 = everything moved */
			cbp = rd32(p + OHCI_TD_CBP);
			n = x->c_len;
			if (cbp != 0 && x->c_len > 0)
				n = x->c_len - (rd32(p + OHCI_TD_BE) - cbp + 1);
			if (n > x->c_len)	/* babble guard */
				n = x->c_len;
			x->c_actual = n;
			if (n < x->c_len && (cc == OHCI_CC_NO_ERROR ||
					     cc == OHCI_CC_DATA_UNDERRUN))
				x->c_short = TRUE;
			if (cc == OHCI_CC_DATA_UNDERRUN)
				cc = OHCI_CC_NO_ERROR;
		}
		if (cc != OHCI_CC_NO_ERROR) {
			x->c_cc = cc;
			break;
		}
		if (i == last)
			break;
	}
	ep->toggle = (h & OHCI_TOGGLECARRY) ? 1 : 0;
	x->c_frame = hcca_frame(rd);	/* (chunk_eval runs after a sweep) */
	x->c_clean = all && x->c_cc == 0 && !(h & OHCI_HALTED) &&
		     (h & OHCI_HEADMASK) == dummy;
	if (h & OHCI_HALTED) {
		/* the controller stopped on a failed TD: skip the rest */
		wr32(ed + OHCI_ED_HEADP, dummy | (h & OHCI_TOGGLECARRY));
		slot_bar(rd, ep->ed);
		sweep_req(rd);
		if (x->c_cc == 0)
			x->c_cc = OHCI_CC_NOT_ACCESSED;	/* halted, no CC */
	}
	DPRINTF(("ohci: ep %d.%d chunk done act %d cc %d%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)x->c_actual, (int)x->c_cc,
		 x->c_short ? " short" : "", x->c_clean ? " clean" : ""));
}

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_xfer_t *x = xfer_of(rd, gcb);

	udi_assert(x != NULL && x->state == XS_COPY);
	x->cb->data_buf = new_buf;
	x->state = XS_QUEUED;
	chunk_after(rd, x);
	unbind_continue(rd);
}

/* the IN data is synced: copy it out */
static void
copy_synced(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_xfer_t *x = xfer_of(rd, gcb);
	udi_usbhc_xfer_cb_t *cb;
	udi_buf_t *dst;
	udi_size_t dlen = 0;

	udi_assert(x != NULL && x->state == XS_COPY);
	cb = x->cb;
	dst = cb->data_buf;
	if (dst != NULL && dst->buf_size > x->off) {
		dlen = dst->buf_size - x->off;
		if (dlen > x->c_actual)
			dlen = x->c_actual;
	}
	udi_buf_write(copy_done, gcb, bb_va(rd, x->c_bb), x->c_actual,
		      dst, dst != NULL ? x->off : 0, dlen, rd->buf_path);
}

/* the chunk of x has stopped: evaluate, copy IN data out, go on */
static void
chunk_done(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	chunk_eval(rd, x);
	if (!x->in || x->c_actual == 0) {
		x->state = XS_QUEUED;
		chunk_after(rd, x);
		return;
	}
	x->state = XS_COPY;
	udi_dma_sync(copy_synced, UDI_GCB(x->cb), bb_pg(rd, x->c_bb)->dmah,
		     (x->c_bb % OHCI_BB_PER_PAGE) * OHCI_BB_BLOCK, x->c_actual,
		     UDI_DMA_IN);
}

static void
xq_remove(ohci_ep_t *ep, ohci_rdata_t *rd, udi_ubit8_t xi)
{
	udi_ubit8_t *pp = &ep->qhead, prev = OHCI_NONE;

	while (*pp != xi) {
		udi_assert(*pp != OHCI_NONE);
		prev = *pp;
		pp = &rd->xf[*pp].next;
	}
	*pp = rd->xf[xi].next;
	if (ep->qtail == xi)
		ep->qtail = prev;
}

/* a transfer whose cb is in an asynchronous service call */
static udi_boolean_t
xs_busy(ohci_xfer_t *x)
{
	return x->state == XS_COPY || x->state == XS_START;
}

static udi_boolean_t
ep_busy(ohci_rdata_t *rd, ohci_ep_t *ep)
{
	udi_ubit8_t xi;

	for (xi = ep->qhead; xi != OHCI_NONE; xi = rd->xf[xi].next)
		if (xs_busy(&rd->xf[xi]))
			return TRUE;
	return FALSE;
}

/* an ABORT or CLOSE that waited for async work: finish it */
static void
ep_cb_maybe_done(ohci_rdata_t *rd, udi_ubit8_t ei)
{
	ohci_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	if (cb == NULL || ep->state == EP_OPENING || ep_busy(rd, ep))
		return;
	ep->ep_cb = NULL;
	if (ep->state == EP_CLOSING && ep->qhead == OHCI_NONE)
		ep->state = EP_FREE;
	udi_usbhc_ep_ack(cb, UDI_OK);
}

/* complete x with result and ack it to the client */
static void
xfer_finish(ohci_rdata_t *rd, ohci_xfer_t *x, udi_ubit8_t result)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit8_t ei = x->ep;

	udi_assert(x->state == XS_QUEUED && x->c_nslot == 0);
	xq_remove(&rd->ep[ei], rd, (udi_ubit8_t)(x - rd->xf));
	cb->result = result;
	cb->actual = x->off;
	x->cb = NULL;
	x->state = XS_FREE;
	DPRINTF(("ohci: xfer done result %d actual %d\n", (int)result,
		 (int)cb->actual));
	ep_kick(rd, ei);
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
	ep_cb_maybe_done(rd, ei);
}

/* the stopped chunk is evaluated (and copied): free it and go on */
static void
chunk_after(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_boolean_t ctl = rd->ep[x->ep].type == UDI_USB_EP_CONTROL;
	udi_boolean_t sok = (cb->flags & UDI_USBHC_XFER_SHORT_OK) != 0;
	udi_ubit8_t fin = OHCI_NONE;	/* NONE: go on with x */

	if (x->c_clean)
		chunk_fq(rd, x);	/* reusable two frames on */
	else
		chunk_quarantine(rd, x);
	x->off += x->c_actual;
	if (x->c_short)
		x->short_seen = TRUE;
	if (x->abort_res)
		fin = x->abort_res;
	else if (x->c_cc)
		fin = cc_result(x->c_cc);
	else if (x->c_status && x->c_stdone)
		fin = x->short_seen && !sok ? UDI_USB_SHORT : UDI_USB_OK;
	else if (x->c_short) {
		/* short IN: the data stage is over */
		if (ctl)
			x->phase = X_STATUS;
		else
			fin = sok ? UDI_USB_OK : UDI_USB_SHORT;
	} else if (x->off < cb->length)
		x->phase = X_DATA;
	else if (ctl)
		x->phase = X_STATUS;
	else
		fin = UDI_USB_OK;
	if (fin != OHCI_NONE)
		xfer_finish(rd, x, fin);	/* kicks the next transfer */
	else
		ep_kick(rd, x->ep);
}

/*
 * Take an active chunk off the hardware.  Cf. ohci_abort_xfer step 1:
 * sKip on the ED; the controller lets go of it by the end of the frame,
 * so the endpoint stays quiet for OHCI_QUIET_TICKS and its chunk memory
 * goes into quarantine; then (scan_all) HeadP goes back to the dummy and
 * sKip off (steps 3 and 4).
 */
static void
chunk_kill(ohci_rdata_t *rd, ohci_xfer_t *x)
{
	ohci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit8_t *ed = slot_va(rd, ep->ed);

	wr32(ed + OHCI_ED_FLAGS, rd32(ed + OHCI_ED_FLAGS) | OHCI_ED_SKIP);
	slot_bar(rd, ep->ed);
	chunk_quarantine(rd, x);
	ep->quiet = TRUE;
	ep->quiet_until = rd->now + OHCI_QUIET_TICKS;
	x->state = XS_QUEUED;
	sweep_req(rd);
}

/* abort one transfer with result res (ABORTED, TIMEOUT, ERROR) */
static void
xfer_abort(ohci_rdata_t *rd, ohci_xfer_t *x, udi_ubit8_t res)
{
	if (xs_busy(x)) {
		if (!x->abort_res)
			x->abort_res = res;	/* finishes in the callback */
		return;
	}
	if (x->state == XS_ACTIVE)
		chunk_kill(rd, x);
	xfer_finish(rd, x, res);
}

/*
 * Abort every transfer queued on the endpoint.  The queue is detached
 * first, so transfers the client submits from its ack handler are not
 * swept up.  A transfer in an async call stays (it ends in its callback);
 * TRUE if there is one.
 */
static udi_boolean_t
ep_abort_all(ohci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	ohci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list = OHCI_NONE, *lp = &list, xi, nxt;
	ohci_xfer_t *x;

	xi = ep->qhead;
	ep->qhead = ep->qtail = OHCI_NONE;
	for (; xi != OHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = OHCI_NONE;
		if (xs_busy(x)) {
			if (!x->abort_res)
				x->abort_res = res;
			if (ep->qtail != OHCI_NONE)
				rd->xf[ep->qtail].next = xi;
			else
				ep->qhead = xi;
			ep->qtail = xi;
		} else {
			*lp = xi;
			lp = &x->next;
		}
	}
	while ((xi = list) != OHCI_NONE) {
		x = &rd->xf[xi];
		list = x->next;
		if (x->state == XS_ACTIVE)
			chunk_kill(rd, x);
		/* back on the queue alone so xfer_finish can take it off */
		x->next = ep->qhead;
		ep->qhead = xi;
		if (ep->qtail == OHCI_NONE)
			ep->qtail = xi;
		xfer_finish(rd, x, res);
	}
	return ep_busy(rd, ep);
}

/* start the head transfer's next chunk if the endpoint can take one */
static void
ep_kick(ohci_rdata_t *rd, udi_ubit8_t ei)
{
	ohci_ep_t *ep = &rd->ep[ei];
	ohci_xfer_t *x;

	if (ep->state != EP_OPEN || ep->quiet || ep->qhead == OHCI_NONE ||
	    rd->dead || !rd->hc_running)
		return;
	x = &rd->xf[ep->qhead];
	if (x->state != XS_QUEUED || x->abort_res)
		return;
	if (!chunk_start(rd, x))
		rd->starved = TRUE;
}

static void
kick_all(ohci_rdata_t *rd)
{
	udi_ubit8_t i;

	rd->starved = FALSE;
	for (i = 0; i < OHCI_NEP; i++)
		ep_kick(rd, i);
}

/*
 * Cf. ohci_softintr: after a sweep, look at every endpoint: a quiet one
 * whose time is up gets HeadP back on its dummy and sKip off; an active
 * chunk that stopped is evaluated.
 */
static void
scan_all(ohci_rdata_t *rd)
{
	udi_ubit8_t i, *ed;
	udi_ubit32_t h;
	ohci_ep_t *ep;
	ohci_xfer_t *x;

	if (!rd->hc_running || rd->dead)
		return;
	fq_age(rd);
	for (i = 0; i < OHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (!ep->quiet || !tick_reached(rd, ep->quiet_until))
			continue;
		ep->quiet = FALSE;
		if (ep->state != EP_OPEN)
			continue;
		ed = slot_va(rd, ep->ed);
		h = rd32(ed + OHCI_ED_HEADP);
		ep->toggle = (h & OHCI_TOGGLECARRY) ? 1 : 0;
		wr32(ed + OHCI_ED_HEADP,
		     slot_bus(rd, (udi_ubit16_t)(ep->ed + 1)) |
		     (h & OHCI_TOGGLECARRY));
		slot_bar(rd, ep->ed);
		wr32(ed + OHCI_ED_FLAGS, rd32(ed + OHCI_ED_FLAGS) &
		     ~(udi_ubit32_t)OHCI_ED_SKIP);
		slot_bar(rd, ep->ed);
		sweep_req(rd);
		rd->starved = TRUE;
	}
	for (i = 0; i < OHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->state != EP_OPEN || ep->qhead == OHCI_NONE)
			continue;
		x = &rd->xf[ep->qhead];
		if (x->state == XS_ACTIVE && chunk_stopped(rd, x))
			chunk_done(rd, x);
	}
	if (rd->starved)
		kick_all(rd);
}

/* ---- CTRL engine: bring-up (cf. ohci_init) ------------------------------- */

static void
init_done(ohci_rdata_t *rd, udi_status_t st)
{
	rd->cop = C_NONE;
	if (st != UDI_OK)
		udi_debug_printf("ohci: controller bring-up failed (step %d)\n",
				 (int)rd->cstep);
	if (rd->init_for_bind)
		bind_finish(rd, st);
	else
		attach_continue(rd, st);
	ctrl_sched(rd);
}

/* no more than there are registers for */
static udi_ubit8_t
port_count(const ohci_rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t max = (rd->map_len - OHCI_RH_PORT_STATUS(1)) / 4;

	if (max > OHCI_MAX_PORTS)
		max = OHCI_MAX_PORTS;
	return (udi_ubit8_t)(n > max ? max : n);
}

static void
init_step(ohci_rdata_t *rd, udi_status_t st)
{
	ohci_eng_t *e = &rd->eng;
	udi_ubit32_t v, ival, ctl, rwc;
	udi_ubit8_t i, n;

	if (st != UDI_OK) {
		init_done(rd, st);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		/* HCCA and skeleton EDs, made visible to the controller */
		rd->hc_running = FALSE;
		sched_init(rd);
		eng_sync(e, rd, ctrl_step);
		break;
	case 1:
		/* values the reset loses; SMM ownership (cf. ohci_handover) */
		s_begin(e);
		rd->e_tmp[0] = R32(e, OHCI_REVISION);
		rd->e_tmp[1] = R32(e, OHCI_CONTROL);
		rd->e_tmp[2] = R32(e, OHCI_FM_INTERVAL);
		rd->e_tmp[3] = R32(e, OHCI_RH_DESCRIPTOR_A);
		rd->e_tmp[4] = R32(e, OHCI_RH_DESCRIPTOR_B);
		eng_run(e, rd->mmio, 0, ctrl_step);
		break;
	case 2:
		v = s_val(e, rd->e_tmp[0]);
		rd->ctl0 = s_val(e, rd->e_tmp[1]);
		rd->fmi0 = s_val(e, rd->e_tmp[2]);
		rd->desca = s_val(e, rd->e_tmp[3]);
		rd->descb = s_val(e, rd->e_tmp[4]);
		udi_debug_printf("ohci: OHCI %d.%d%s, %d ports, control "
				 "0x%08x\n", (int)OHCI_REV_HI(v),
				 (int)OHCI_REV_LO(v), OHCI_REV_LEGACY(v) ?
				 " (legacy support)" : "",
				 (int)OHCI_GET_NDP(rd->desca),
				 (udi_ubit32_t)rd->ctl0);
		if (v == 0xFFFFFFFFUL || OHCI_REV_HI(v) != 1 ||
		    OHCI_REV_LO(v) != 0) {
			udi_debug_printf("ohci: unsupported revision 0x%x\n",
					 (udi_ubit32_t)v);
			init_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		n = (udi_ubit8_t)OHCI_GET_NDP(rd->desca);
		rd->nports = port_count(rd, n);
		if (rd->nports == 0)
			rd->nports = 1;	/* AMD756: NDP read 0 at first */
		s_begin(e);
		if (rd->ctl0 & OHCI_IR) {
			/* SMM active: request the ownership change */
			udi_debug_printf("ohci: SMM owns the controller: "
					 "ownership change\n");
			W32(e, OHCI_INTERRUPT_ENABLE, OHCI_OC | OHCI_MIE);
			W32(e, OHCI_COMMAND_STATUS, OHCI_OCR);
			WAIT(e, OHCI_SMM_MS);
			W32(e, OHCI_INTERRUPT_DISABLE, OHCI_MIE);
		}
		/* a USB bus reset, then HCR (cf. ohci_init) */
		rwc = rd->ctl0 & OHCI_RWC;
		W32(e, OHCI_INTERRUPT_DISABLE, OHCI_ALL_INTRS | OHCI_MIE);
		W32(e, OHCI_CONTROL, OHCI_HCFS_RESET | rwc);
		WAIT(e, OHCI_BUS_RESET_MS);
		W32(e, OHCI_COMMAND_STATUS, OHCI_HCR);
		POLL(e, OHCI_COMMAND_STATUS, OHCI_HCR, 0);
		/* SUSPEND now: 2 ms to go operational; no WAIT until then */
		W32(e, OHCI_HCCA, slot_bus(rd, SK_HCCA));
		W32(e, OHCI_CONTROL_HEAD_ED, slot_bus(rd, SK_CTRL));
		W32(e, OHCI_BULK_HEAD_ED, slot_bus(rd, SK_BULK));
		W32(e, OHCI_INTERRUPT_DISABLE, OHCI_ALL_INTRS | OHCI_MIE);
		ctl = OHCI_PLE | OHCI_CLE | OHCI_BLE | OHCI_RATIO_1_4 |
		      OHCI_HCFS_OPERATIONAL | rwc;
		W32(e, OHCI_CONTROL, ctl);
		/* registers the controller ignores while suspended; FIT
		   toggles from its reset value 0 */
		ival = OHCI_GET_IVAL(rd->fmi0);
		if (ival < 11000 || ival > 13000)
			ival = 11999;		/* a 1 ms frame */
		W32(e, OHCI_FM_INTERVAL, OHCI_FIT | OHCI_FSMPS(ival) | ival);
		W32(e, OHCI_PERIODIC_START, OHCI_PERIODIC(ival));
		/* the No OverCurrent Protection fiddle (chip bug), power */
		W32(e, OHCI_RH_DESCRIPTOR_A, rd->desca | OHCI_NOCP);
		W32(e, OHCI_RH_STATUS, OHCI_LPSC);	/* SetGlobalPower */
		WAIT(e, OHCI_ENABLE_POWER_DELAY);
		W32(e, OHCI_RH_DESCRIPTOR_A, rd->desca);
		W32(e, OHCI_RH_DESCRIPTOR_B, rd->descb);
		for (i = 0; i < rd->nports; i++)	/* per-port switching */
			W32(e, OHCI_RH_PORT_STATUS(i + 1), OHCI_PS_PPS);
		v = OHCI_GET_POTPGT(rd->desca) * 2;
		WAIT(e, v < 20 ? 20 : v);
		W32(e, OHCI_INTERRUPT_STATUS, OHCI_ALL_INTRS);
		W32(e, OHCI_INTERRUPT_ENABLE, OHCI_INTRS | OHCI_MIE);
		rd->e_tmp[0] = R32(e, OHCI_CONTROL);
		rd->e_tmp[1] = R32(e, OHCI_RH_DESCRIPTOR_A);
		rd->e_tmp[2] = R32(e, OHCI_FM_INTERVAL);
		eng_run(e, rd->mmio, OHCI_HCR_MS, ctrl_step);
		break;
	default:
		v = s_val(e, rd->e_tmp[0]);
		if ((v & OHCI_HCFS_MASK) != OHCI_HCFS_OPERATIONAL) {
			udi_debug_printf("ohci: cannot start (control "
					 "0x%08x)\n", (udi_ubit32_t)v);
			init_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		n = (udi_ubit8_t)OHCI_GET_NDP(s_val(e, rd->e_tmp[1]));
		if (n > 0)
			rd->nports = port_count(rd, n);
		rd->hc_running = TRUE;
		rd->dead = FALSE;
		udi_debug_printf("ohci: operational, %d ports, frame interval "
				 "%d, %s port power\n", (int)rd->nports,
				 (int)OHCI_GET_IVAL(s_val(e, rd->e_tmp[2])),
				 (rd->desca & OHCI_NPS) ? "no" :
				 (rd->desca & OHCI_PSM) ? "per-port" :
				 "ganged");
		init_done(rd, UDI_OK);
		break;
	}
}

/* ---- CTRL engine: stop --------------------------------------------------- */

static void
stop_step(ohci_rdata_t *rd, udi_status_t st)
{
	ohci_eng_t *e = &rd->eng;

	if (rd->cstep++ == 0) {
		/* cf. ohci_detach / ohci_activate: interrupts off, reset
		   state: the controller stops all list processing */
		s_begin(e);
		W32(e, OHCI_INTERRUPT_DISABLE, OHCI_ALL_INTRS | OHCI_MIE);
		W32(e, OHCI_CONTROL, OHCI_HCFS_RESET);
		WAIT(e, OHCI_STOP_MS);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("ohci: cannot stop the controller\n");
	rd->cop = C_NONE;
	rd->hc_running = FALSE;
	rd->stopping = FALSE;
	q_flush(rd);
	unbind_continue(rd);
	if (rd->tear == TEAR_STOP) {
		rd->tear = TEAR_WAIT;
		teardown_step(rd);	/* the bridge unbind goes on */
		return;
	}
	ctrl_sched(rd);
}

/* ---- CTRL engine: root ports (cf. ohci_root_ctrl_start) ----------------- */

static void
ps_bits(ohci_rdata_t *rd, udi_ubit32_t x, udi_ubit32_t *status,
	udi_ubit32_t *change)
{
	udi_ubit32_t s = 0, c = 0;

	if ((x & OHCI_PS_PPS) || (rd->desca & OHCI_NPS))
		s |= UDI_USBHC_PS_POWER;
	if (x & OHCI_PS_CCS)
		s |= UDI_USBHC_PS_CONNECT;
	if (x & OHCI_PS_CSC)
		c |= UDI_USBHC_PS_CONNECT;
	if (x & OHCI_PS_PES)
		s |= UDI_USBHC_PS_ENABLE;
	if (x & OHCI_PS_PESC)
		c |= UDI_USBHC_PS_ENABLE;
	if (x & OHCI_PS_POCI)
		s |= UDI_USBHC_PS_OVERCURRENT;
	if (x & OHCI_PS_OCIC)
		c |= UDI_USBHC_PS_OVERCURRENT;
	if (x & OHCI_PS_PSS)
		s |= UDI_USBHC_PS_SUSPEND;
	if (x & OHCI_PS_PRS)
		s |= UDI_USBHC_PS_RESET;
	if ((x & OHCI_PS_LSDA) && (x & OHCI_PS_CCS))
		s |= UDI_USBHC_PS_LOW_SPEED;
	*status = s;
	*change = c;
}

static void
ps_map(ohci_rdata_t *rd, udi_ubit32_t x, udi_usbhc_port_cb_t *cb)
{
	ps_bits(rd, x, &cb->status, &cb->change);
	cb->speed = (cb->status & UDI_USBHC_PS_LOW_SPEED) ?
		UDI_USB_SPEED_LOW : UDI_USB_SPEED_FULL;
	cb->link_state = !(x & OHCI_PS_PES) ? UDI_USBHC_LINK_DISABLED :
		(x & OHCI_PS_PSS) ? UDI_USBHC_LINK_U3 : UDI_USBHC_LINK_U0;
	cb->proto = 2;
}

/* steps of a port request (rd->cstep) */
#define P_START		0
#define P_READ		1	/* HcRhPortStatus read */
#define P_DONE		2

static void
port_step(ohci_rdata_t *rd, udi_status_t st)
{
	ohci_eng_t *e = &rd->eng;
	udi_usbhc_port_cb_t *cb = rd->port_cb;
	udi_ubit32_t reg = OHCI_RH_PORT_STATUS(cb->port), x, c;
	int k;

	if (st == UDI_OK && rd->cstep == P_START) {
		rd->cstep = P_READ;
		s_begin(e);
		rd->e_tmp[0] = R32(e, reg);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (st == UDI_OK && rd->cstep == P_READ) {
		x = s_val(e, rd->e_tmp[0]);
		rd->cstep = P_DONE;
		s_begin(e);
		switch (cb->op) {
		case UDI_USBHC_PORT_RESET:
			if (!(x & OHCI_PS_CCS))
				break;
			/*
			 * SetPortReset: the controller times a 10 ms reset
			 * and sets PRSC.  Three of them back to back give
			 * the 50 ms USB 2.0 7.1.7.5 wants on a root port
			 * (OpenBSD loops on USB_PORT_ROOT_RESET_DELAY).
			 */
			for (k = 0; k < 3; k++) {
				W32(e, reg, OHCI_PS_PRS);
				WAIT(e, OHCI_PORT_RESET_MS);
				POLL(e, reg, OHCI_PS_PRS, 0);
				W32(e, reg, OHCI_PS_PRSC);
			}
			break;
		case UDI_USBHC_PORT_DISABLE:
			W32(e, reg, OHCI_PS_CCS);	/* ClearPortEnable */
			break;
		case UDI_USBHC_PORT_POWER_ON:
			W32(e, reg, OHCI_PS_PPS);	/* SetPortPower */
			break;
		case UDI_USBHC_PORT_POWER_OFF:
			if (rd->desca & OHCI_PSM)
				W32(e, reg, OHCI_PS_LSDA); /* ClearPortPower */
			break;
		case UDI_USBHC_PORT_CLEAR_CHANGE:
			c = 0;
			if (cb->change & UDI_USBHC_PS_CONNECT)
				c |= OHCI_PS_CSC;
			if (cb->change & UDI_USBHC_PS_ENABLE)
				c |= OHCI_PS_PESC;
			if (cb->change & UDI_USBHC_PS_OVERCURRENT)
				c |= OHCI_PS_OCIC;
			if (c)
				W32(e, reg, c);
			break;
		default:	/* STATUS, RELEASE: just read */
			break;
		}
		rd->e_tmp[0] = R32(e, reg);
		eng_run(e, rd->mmio, OHCI_PORT_PRS_MS, ctrl_step);
		return;
	}
	x = st == UDI_OK ? s_val(e, rd->e_tmp[0]) : 0;
	if (st != UDI_OK)
		udi_debug_printf("ohci: port %d request %d failed (%s)\n",
				 (int)cb->port, (int)cb->op, e->timed_out ?
				 "timed out" : "register access");
	if (st == UDI_OK && ((cb->op == UDI_USBHC_PORT_POWER_OFF &&
			      !(rd->desca & OHCI_PSM)) ||
			     cb->op == UDI_USBHC_PORT_RELEASE))
		st = UDI_STAT_NOT_SUPPORTED;
	else if (st == UDI_OK && cb->op > UDI_USBHC_PORT_RELEASE)
		st = UDI_STAT_NOT_SUPPORTED;	/* incl. 0.91's new ops */
	rd->portsc[cb->port - 1] = x;
	ps_map(rd, x, cb);
	rd->port_cb = NULL;
	rd->cop = C_NONE;
	udi_usbhc_port_ack(cb, st);
	unbind_continue(rd);		/* it may have waited for this */
	ctrl_sched(rd);
}

/* ---- CTRL engine: the root hub poll (cf. ohci_rhsc) --------------------- */

static void
port_events(ohci_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev;
	udi_ubit32_t s, c;
	int p;

	for (p = 0; p < rd->nports; p++) {
		ps_bits(rd, rd->portsc[p], &s, &c);
		if (!rd->bound || c == 0 || (ev = rd->ev_cb[p]) == NULL ||
		    rd->ev_busy[p])
			continue;
		rd->ev_busy[p] = TRUE;
		ev->event = UDI_USBHC_EV_PORT_CHANGE;
		ev->port = (udi_ubit8_t)(p + 1);
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

static void
poll_step(ohci_rdata_t *rd, udi_status_t st)
{
	ohci_eng_t *e = &rd->eng;
	udi_ubit32_t ctl, sts;
	udi_ubit8_t i;

	if (rd->cstep++ == 0) {
		s_begin(e);
		rd->e_tmp[0] = R32(e, OHCI_CONTROL);
		rd->e_tmp[1] = R32(e, OHCI_INTERRUPT_STATUS);
		for (i = 0; i < rd->nports; i++)
			rd->e_tmp[2 + i] = R32(e, OHCI_RH_PORT_STATUS(i + 1));
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	if (st == UDI_OK) {
		ctl = s_val(e, rd->e_tmp[0]);
		sts = s_val(e, rd->e_tmp[1]);
		for (i = 0; i < rd->nports; i++)
			rd->portsc[i] = s_val(e, rd->e_tmp[2 + i]);
		if (rd->hc_running && !rd->dead && !rd->stopping &&
		    (ctl == 0xFFFFFFFFUL || (sts & OHCI_UE) ||
		     (ctl & OHCI_HCFS_MASK) != OHCI_HCFS_OPERATIONAL)) {
			hc_error(rd, ctl == 0xFFFFFFFFUL ? ctl : sts);
			ctrl_sched(rd);
			return;
		}
		port_events(rd);
	}
	ctrl_sched(rd);
}

/* ---- CTRL engine: scheduling --------------------------------------------- */

static void
ctrl_step(ohci_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_INIT:	init_step(rd, st); break;
	case C_STOP:	stop_step(rd, st); break;
	case C_POLL:	poll_step(rd, st); break;
	case C_PORT:	port_step(rd, st); break;
	default:	udi_assert(0);
	}
}

static void
ctrl_start(ohci_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL operation, if the engine is free. */
static void
ctrl_sched(ohci_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng.busy || rd->eng.gcb == NULL)
		return;
	if (rd->tear >= TEAR_WAIT) {
		tear_check(rd);		/* nothing new while tearing down */
		return;
	}
	if (rd->want_stop) {
		rd->want_stop = FALSE;
		if (rd->hc_running) {
			rd->stopping = TRUE;
			ctrl_start(rd, C_STOP);
			return;
		}
		rd->cop = C_STOP;
		rd->cstep = 1;
		stop_step(rd, UDI_OK);		/* already stopped */
	} else if (rd->want_init) {
		rd->want_init = FALSE;
		ctrl_start(rd, C_INIT);
	} else if (rd->pq_n > 0) {
		rd->port_cb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % OHCI_NPORTQ);
		rd->pq_n--;
		ctrl_start(rd, C_PORT);
	} else if (rd->want_poll && rd->hc_running) {
		rd->want_poll = FALSE;
		ctrl_start(rd, C_POLL);
	}
}

/* ---- errors, events ------------------------------------------------------ */

/* Unrecoverable error / not operational / gone: stop, fail, tell usbd. */
static void
hc_error(ohci_rdata_t *rd, udi_ubit32_t why)
{
	udi_usbhc_event_cb_t *ev;
	udi_ubit8_t i;

	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("ohci: host controller %s (0x%08x), stopped\n",
			 why == 0xFFFFFFFFUL ? "gone" : (why & OHCI_UE) ?
			 "unrecoverable error" : "not operational",
			 (udi_ubit32_t)why);
	rd->want_stop = TRUE;
	ctrl_sched(rd);
	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN)
			(void)ep_abort_all(rd, i, UDI_USB_ERROR);
	if (rd->bound && (ev = rd->ev_cb[OHCI_EV_ERR]) != NULL &&
	    !rd->ev_busy[OHCI_EV_ERR]) {
		rd->ev_busy[OHCI_EV_ERR] = TRUE;
		ev->event = UDI_USBHC_EV_HC_ERROR;
		ev->port = 0;
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

/* ---- timer and interrupts ----------------------------------------------- */

static void
ohci_tick(void *context, udi_ubit32_t nmissed)
{
	ohci_rdata_t *rd = context;
	ohci_xfer_t *x;
	unsigned i;

	rd->now += 1 + nmissed;
	if (rd->hc_running && !rd->dead) {
		for (i = 0; i < OHCI_NXFER; i++) {	/* timeouts */
			x = &rd->xf[i];
			if (x->cb != NULL && x->timed &&
			    tick_reached(rd, x->deadline)) {
				x->timed = FALSE;
				DPRINTF(("ohci: transfer timed out\n"));
				xfer_abort(rd, x, UDI_USB_TIMEOUT);
			}
		}
		sweep_req(rd);		/* the interrupt safety net */
	}
	q_age(rd);
	if (rd->starved)
		kick_all(rd);
	if (++rd->poll_ticks >= OHCI_POLL_TICKS) {
		rd->poll_ticks = 0;
		rd->want_poll = TRUE;
		ctrl_sched(rd);
	}
}

static void
ohci_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	if (rd->hc_running && !rd->dead && !rd->stopping) {
		if (r & OHCI_UE)
			hc_error(rd, r);
		else if (r & OHCI_WDH)
			sweep_req(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
ohci_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_usbhc provider ---------------------------------------------------- */

static void
bind_finish(ohci_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_bind_cb_t *cb = rd->bind_cb;

	rd->bind_cb = NULL;
	rd->init_for_bind = FALSE;
	if (cb == NULL)
		return;
	cb->meta_version = UDI_USBHC_VERSION_CURRENT;
	cb->max_req = OHCI_NXFER;
	cb->n_ind = OHCI_NEV;
	cb->instance_flags = 0;
	cb->hc_type = UDI_USBHC_OHCI;
	cb->n_ports = rd->nports;
	cb->speeds = (1U << UDI_USB_SPEED_LOW) | (1U << UDI_USB_SPEED_FULL);
	cb->hc_flags = 0;
	cb->max_xfer = OHCI_MAX_XFER;
	cb->max_ctrl = OHCI_MAX_CTRL;
	cb->max_isoc_pkts = 0;		/* no isochronous transfers */
	cb->hci_version = 0x0100;	/* HcRevision 1.0 (OHCI 1.0a) */
	cb->max_devices = 127;
	cb->reserved = 0;
	if (st == UDI_OK)
		rd->bound = TRUE;
	udi_usbhc_bind_ack(cb, st);
	if (st == UDI_OK) {
		rd->want_poll = TRUE;	/* report what is already plugged in */
		ctrl_sched(rd);
	}
}

static void bind_ev_next(ohci_rdata_t *rd, udi_cb_t *gcb);

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ohci_rdata_t *rd = gcb->context;
	unsigned i;

	new_cb->context = rd;
	for (i = 0; i < OHCI_NEV; i++)
		if (rd->ev_cb[i] == NULL && (i < rd->nports ||
					     i == OHCI_EV_ERR)) {
			rd->ev_cb[i] = UDI_MCB(new_cb, udi_usbhc_event_cb_t);
			rd->ev_busy[i] = FALSE;
			break;
		}
	bind_ev_next(rd, gcb);
}

/* allocate the event cbs still missing, then (re)start and bind_ack */
static void
bind_ev_next(ohci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < OHCI_NEV; i++)
		if (rd->ev_cb[i] == NULL && (i < rd->nports ||
					     i == OHCI_EV_ERR)) {
			udi_cb_alloc(bind_ev_got, gcb, OHCI_CB_EVENT,
				     rd->hc_ch);
			return;
		}
	if (!rd->hc_running || rd->dead) {
		/* rebind after an unbind or an error: bring it up again */
		rd->init_for_bind = TRUE;
		rd->want_init = TRUE;
		ctrl_sched(rd);
		return;
	}
	bind_finish(rd, UDI_OK);
}

static void
ohci_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	ohci_rdata_t *rd = gcb->context;

	if (cb->meta_version != UDI_USBHC_VERSION_CURRENT) {
		udi_debug_printf("ohci: udi_usbhc 0x%x client refused (0x%x)\n",
				 (unsigned)cb->meta_version,
				 (unsigned)UDI_USBHC_VERSION_CURRENT);
		cb->meta_version = UDI_USBHC_VERSION_CURRENT;
		udi_usbhc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->bound || rd->bind_cb != NULL || rd->unbind_cb != NULL) {
		udi_usbhc_bind_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->hc_ch = gcb->channel;
	rd->bind_cb = cb;
	bind_ev_next(rd, gcb);
}

static void
unbind_continue(ohci_rdata_t *rd)
{
	udi_usbhc_bind_cb_t *cb = rd->unbind_cb;
	udi_usbhc_ep_cb_t *ecb;
	unsigned i;

	if (cb == NULL || rd->hc_running || rd->stopping ||
	    rd->cop == C_STOP || rd->cop == C_PORT || rd->port_cb != NULL)
		return;			/* (a port op is acked before us) */
	for (i = 0; i < OHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL)
			return;			/* async work still in flight */
	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING)
			return;			/* its sync still in flight */
	q_flush(rd);
	for (i = 0; i < OHCI_NEP; i++) {
		ecb = rd->ep[i].ep_cb;
		rd->ep[i].ep_cb = NULL;
		rd->ep[i].state = EP_FREE;
		rd->ep[i].quiet = FALSE;
		if (ecb != NULL)
			udi_usbhc_ep_ack(ecb, UDI_OK);
	}
	for (i = 0; i < OHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	rd->unbind_cb = NULL;
	udi_usbhc_unbind_ack(cb);
}

static void
ohci_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_usbhc_port_cb_t *pcb;
	udi_ubit8_t i;

	rd->bound = FALSE;
	rd->unbind_cb = cb;
	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN) {
			rd->ep[i].state = EP_CLOSING;
			ed_unlink(rd, i);
			(void)ep_abort_all(rd, i, UDI_USB_ABORTED);
		}
	while (rd->pq_n > 0) {
		pcb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % OHCI_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, UDI_STAT_TERMINATED);
	}
	rd->want_stop = TRUE;
	ctrl_sched(rd);
	unbind_continue(rd);
}

static void
ohci_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->port < 1 || cb->port > rd->nports) {
		cb->status = cb->change = 0;
		udi_usbhc_port_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->pq_n == OHCI_NPORTQ || rd->unbind_cb != NULL) {
		ps_map(rd, rd->portsc[cb->port - 1], cb);
		udi_usbhc_port_ack(cb, rd->unbind_cb != NULL
				   ? UDI_STAT_TERMINATED
				   : UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->portq[(rd->pq_head + rd->pq_n) % OHCI_NPORTQ] = cb;
	rd->pq_n++;
	ctrl_sched(rd);
}

/* the new ED is synced: the endpoint is open */
static void
ep_open_synced(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	udi_usbhc_ep_cb_t *cb = UDI_MCB(gcb, udi_usbhc_ep_cb_t);
	ohci_ep_t *ep = ep_of_open_cb(rd, cb);

	udi_assert(ep != NULL);
	ep->ep_cb = NULL;
	if (rd->unbind_cb != NULL) {
		/* unbound meanwhile: the endpoint never opened */
		ep->state = EP_FREE;
		udi_usbhc_ep_ack(cb, UDI_STAT_TERMINATED);
		unbind_continue(rd);
		return;
	}
	ep->state = EP_OPEN;
	udi_usbhc_ep_ack(cb, UDI_OK);
}

static void
ep_open_skel_synced(udi_cb_t *gcb)
{
	ohci_rdata_t *rd = gcb->context;
	udi_usbhc_ep_cb_t *cb = UDI_MCB(gcb, udi_usbhc_ep_cb_t);
	ohci_ep_t *ep = ep_of_open_cb(rd, cb);
	udi_ubit16_t sk = cls_skel(ep->cls);

	udi_dma_sync(ep_open_synced, gcb, slot_pg(rd, sk)->dmah,
		     (sk % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT, OHCI_SLOT,
		     UDI_DMA_OUT);
}

/* cf. ohci_open: an ED (and its dummy TD) linked after the skeleton;
   acked once both are synced (UDI_OK).  Otherwise the status to ack. */
static udi_status_t
ep_open(ohci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	ohci_ep_t *ep;
	udi_ubit8_t cls, i;
	int s;

	switch (cb->ep_type) {
	case UDI_USB_EP_CONTROL:
		cls = CLS_CTRL;
		break;
	case UDI_USB_EP_BULK:
		cls = CLS_BULK;
		break;
	case UDI_USB_EP_INTR:
		cls = CLS_INTR;
		break;
	default:			/* isochronous: not supported */
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (cb->speed > UDI_USB_SPEED_FULL || cb->max_packet == 0 ||
	    cb->max_packet > 64 || cb->dev_addr > 127 ||
	    (cb->speed == UDI_USB_SPEED_LOW && cb->max_packet > 8))
		return UDI_STAT_NOT_SUPPORTED;
	if (rd->dead || !rd->hc_running || !rd->bound)
		return UDI_STAT_HW_PROBLEM;
	for (i = 0; i < OHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == OHCI_NEP ||
	    (s = map_alloc(rd->dmap, OHCI_NDESC_PAGES, OHCI_SLOTS_PER_PAGE,
			   2)) < 0)
		return UDI_STAT_RESOURCE_UNAVAIL;
	ep = &rd->ep[i];
	ep->state = EP_OPENING;
	ep->cid = cb->ep_handle;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = cb->ep_type;
	ep->speed = cb->speed;
	ep->cls = cls;
	ep->mps = cb->max_packet;
	ep->toggle = 0;
	ep->qhead = ep->qtail = OHCI_NONE;
	ep->quiet = FALSE;
	ep->ep_cb = cb;
	ep->ed = (udi_ubit16_t)s;
	ed_link(rd, i);
	DPRINTF(("ohci: open ep %d.%d type %d mps %d -> 0x%x\n",
		 (int)ep->addr, (int)ep->epn, (int)ep->type, (int)ep->mps,
		 (unsigned)cb->ep_handle));
	/* ED and dummy (one run, one page), then the skeleton's link */
	udi_dma_sync(ep_open_skel_synced, UDI_GCB(cb), slot_pg(rd, ep->ed)->dmah,
		     (ep->ed % OHCI_SLOTS_PER_PAGE) * OHCI_SLOT, 2 * OHCI_SLOT,
		     UDI_DMA_OUT);
	return UDI_OK;
}

static void
ohci_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	ohci_ep_t *ep;
	udi_ubit8_t ei;

	if (cb->op == UDI_USBHC_EP_OPEN) {
		udi_status_t st;

		if (!cid_free(rd, cb->ep_handle)) {
			udi_usbhc_ep_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		if ((st = ep_open(rd, cb)) != UDI_OK)
			udi_usbhc_ep_ack(cb, st);
		return;
	}
	if (cb->op > UDI_USBHC_EP_RESET) {	/* incl. the F_SLOTS ops */
		udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	ep = ep_of_handle(rd, cb->ep_handle);
	if (ep == NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	ei = (udi_ubit8_t)(ep - rd->ep);
	switch (cb->op) {
	case UDI_USBHC_EP_RESET:
		/* the next chunk's HeadP write carries it */
		ep->toggle = 0;
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	case UDI_USBHC_EP_CLOSE:
	case UDI_USBHC_EP_ABORT:
		if (ep->ep_cb != NULL) {
			udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE) {
			ep->state = EP_CLOSING;		/* no new transfers */
			ed_unlink(rd, ei);
		}
		/* every transfer is acked before the ep_cb */
		if (ep_abort_all(rd, ei, UDI_USB_ABORTED)) {
			ep->ep_cb = cb;		/* acked after the callback */
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE && ep->qhead == OHCI_NONE) {
			ep->state = EP_FREE;
			ep->quiet = FALSE;
		}
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
}

static void
ohci_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	ohci_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	ohci_xfer_t *x = NULL;
	udi_ubit8_t ei, xi = 0, res = UDI_USB_OK;
	udi_boolean_t ctl;

	cb->actual = 0;
	if (ep == NULL || !rd->bound)
		res = UDI_USB_ERROR;
	else if (rd->dead || !rd->hc_running)
		res = UDI_USB_ERROR;
	else {
		ctl = ep->type == UDI_USB_EP_CONTROL;
		if (ctl && !(cb->flags & UDI_USBHC_XFER_SETUP))
			res = UDI_USB_ERROR;
		else if (cb->length > (ctl ? OHCI_MAX_CTRL : OHCI_MAX_XFER))
			res = UDI_USB_ERROR;	/* above the bind ack's limit */
		else if (!(ctl ? (cb->flags & UDI_USBHC_XFER_IN) : ep->in) &&
			 cb->length > 0 && (cb->data_buf == NULL ||
					    cb->data_buf->buf_size < cb->length))
			res = UDI_USB_ERROR;	/* OUT without the data */
	}
	if (res == UDI_USB_OK) {
		for (xi = 0; xi < OHCI_NXFER; xi++)
			if (rd->xf[xi].cb == NULL)
				break;
		if (xi == OHCI_NXFER)
			res = UDI_USB_NO_RESOURCES;
		else
			x = &rd->xf[xi];
	}
	if (res != UDI_USB_OK) {
		cb->result = res;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	ei = (udi_ubit8_t)(ep - rd->ep);
	udi_memset(x, 0, sizeof *x);
	x->cb = cb;
	x->ep = ei;
	x->next = OHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->type == UDI_USB_EP_CONTROL
		? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
	x->phase = ep->type == UDI_USB_EP_CONTROL ? X_SETUP : X_DATA;
	if (cb->timeout_ms) {
		x->timed = TRUE;
		x->deadline = rd->now + 1 +
			(cb->timeout_ms + OHCI_TICK_MS - 1) / OHCI_TICK_MS;
	}
	if (ep->qtail != OHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	ep_kick(rd, ei);
}

static void
ohci_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	unsigned i;

	for (i = 0; i < OHCI_NEV; i++)
		if (rd->ev_cb[i] == cb)
			break;
	if (i == OHCI_NEV) {
		udi_cb_free(UDI_GCB(cb));	/* not ours (any more) */
		return;
	}
	rd->ev_busy[i] = FALSE;
	if (!rd->bound && rd->bind_cb == NULL) {
		rd->ev_cb[i] = NULL;
		udi_cb_free(UDI_GCB(cb));
	}
	/* a change still pending is reported again by the next poll */
}

static void
ohci_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;
	ohci_xfer_t *x;

	if (cb->event == UDI_CHANNEL_OP_ABORTED &&
	    (x = xfer_of(rd, cb->params.orig_cb)) != NULL)
		xfer_abort(rd, x, UDI_USB_ABORTED);
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void
ohci_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
ohci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "usbhc_type");
		UDI_ATTR32_SET(a->attr_value, UDI_USBHC_OHCI);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "identifier", "ohci");
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OHCI_OPS_HC);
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
 * UDI_DMGMT_UNBIND (the usbhc child is gone already): stop the tick,
 * halt the controller (no DMA into our pages after they are gone), wait
 * for the engines, detach the interrupt, unbind from the bus, free
 * everything (DMA pages, PIO handles, memory, cbs, constraints, buffer
 * path), then ack.  As drivers/udi_sun8i_emac and udi_uart16550.
 */
static void
teardown_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
free_all(ohci_rdata_t *rd)
{
	unsigned i;

	for (i = 0; i < OHCI_NPAGE; i++)
		if (rd->pg[i].va != NULL) {
			udi_dma_free(rd->pg[i].dmah);
			rd->pg[i].va = NULL;
		}
	/* (the preprocessing handle went to the bridge with
	   udi_intr_attach_req: not ours to unmap after that) */
	if (!UDI_HANDLE_IS_NULL(rd->mmio, udi_pio_handle_t))
		udi_pio_unmap(rd->mmio);
	if (!UDI_HANDLE_IS_NULL(rd->kick, udi_pio_handle_t))
		udi_pio_unmap(rd->kick);
	if (!UDI_HANDLE_IS_NULL(rd->isr, udi_pio_handle_t) &&
	    !rd->isr_given)
		udi_pio_unmap(rd->isr);
	rd->mmio = rd->kick = rd->isr = UDI_NULL_PIO_HANDLE;
	if (!UDI_HANDLE_IS_NULL(rd->constraints, udi_dma_constraints_t))
		udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	for (i = 0; i < OHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	if (rd->eng.mem != NULL)
		udi_mem_free(rd->eng.mem);
	if (rd->kick_mem != NULL)
		udi_mem_free(rd->kick_mem);
	if (rd->ep != NULL)
		udi_mem_free(rd->ep);
	if (rd->xf != NULL)
		udi_mem_free(rd->xf);
	rd->eng.mem = rd->kick_mem = NULL;
	rd->ep = NULL;
	rd->xf = NULL;
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->sweep_gcb != NULL)
		udi_cb_free(rd->sweep_gcb);
	if (rd->kick_gcb != NULL)
		udi_cb_free(rd->kick_gcb);
	if (rd->eng.gcb != NULL)
		udi_cb_free(rd->eng.gcb);
	rd->tick_gcb = rd->sweep_gcb = rd->kick_gcb = rd->eng.gcb = NULL;
}

static void
teardown_step(ohci_rdata_t *rd)
{
	udi_mgmt_cb_t *m;

	switch (rd->tear) {
	case TEAR_WAIT:
		/* the CTRL engine, the sweep and the kick idle */
		if (rd->cop != C_NONE || rd->eng.busy || rd->sweep_busy ||
		    rd->kick_busy)
			return;			/* their ends call again */
		rd->tear = TEAR_DETACH;
		if (rd->intr_attached) {
			udi_cb_alloc(teardown_detach, rd->bind_gcb,
				     OHCI_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		/* FALLTHROUGH */
	case TEAR_DETACH:
		rd->tear = TEAR_UNBIND;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TEAR_FREE:
		free_all(rd);
		m = rd->dmgmt_cb;
		rd->dmgmt_cb = NULL;
		rd->tear = TEAR_DONE;
		udi_debug_printf("ohci: unbound, everything freed\n");
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* an engine finished: a teardown may wait for that */
static void
tear_check(ohci_rdata_t *rd)
{
	if (rd->tear == TEAR_WAIT)
		teardown_step(rd);
}

static void
ohci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_usbhc 0.91 "Power": no suspend yet, keep us running */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (mgmt_op == UDI_DMGMT_UNBIND && rd->tear == TEAR_NONE &&
	    rd->bind_gcb == NULL)	/* the bridge refused us */
		free_all(rd);
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->dmgmt_cb != NULL ||
	    rd->tear != TEAR_NONE || rd->bind_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->dmgmt_cb = cb;
	if (rd->tick_gcb != NULL && rd->attached) {
		udi_timer_cancel(rd->tick_gcb);
		rd->attached = FALSE;
	}
	if (rd->hc_running || rd->cop == C_STOP) {
		rd->tear = TEAR_STOP;	/* stop_step goes on */
		rd->want_stop = TRUE;
		ctrl_sched(rd);
		return;
	}
	rd->tear = TEAR_WAIT;
	teardown_step(rd);
}

static void
ohci_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_size_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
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
bind_fail(ohci_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

/* allocate the endpoint and transfer tables, then bind to the bridge */
static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	ohci_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);

	if (mem != NULL) {
		if (rd->ep == NULL)
			rd->ep = mem;
		else
			rd->xf = mem;
	}
	if (rd->ep == NULL)
		udi_mem_alloc(tables_alloc, gcb, OHCI_NEP * sizeof (ohci_ep_t),
			      0);
	else if (rd->xf == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      OHCI_NXFER * sizeof (ohci_xfer_t), 0);
	else
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
}

static void
ohci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		tables_alloc(UDI_GCB(cb), NULL);
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
ohci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, OHCI_CB_GCB, UDI_NULL_CHANNEL);
}

/* four general cbs: CTRL engine, tick, sweep, kick */
static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ohci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->eng.gcb = new_cb;
		break;
	case 1:
		rd->tick_gcb = new_cb;
		break;
	case 2:
		rd->sweep_gcb = new_cb;
		break;
	default:
		rd->kick_gcb = new_cb;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, OHCI_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ohci_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ohci_rdata_t *rd = gcb->context;

	if (rd->init_i++ == 0) {
		rd->eng.mem = mem;
		udi_mem_alloc(bind_mem_got, gcb, 16, UDI_MEM_MOVABLE);
		return;
	}
	rd->kick_mem = mem;
	rd->init_i = 0;
	/* some device trees give no more registers than there are ports
	   (460EX: 0x60); PCI has no such attribute */
	rd->map_len = OHCI_MAP_LEN;
	udi_instance_attr_get(bind_size_got, gcb, "plat_reg0_size", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bind_size_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ohci_rdata_t *rd = gcb->context;
	udi_ubit32_t v;

	if (type == UDI_ATTR_UBIT32 && len == 4) {
		v = UDI_ATTR32_GET(rd->attr);
		if (v < rd->map_len)
			rd->map_len = v & ~(udi_ubit32_t)3;
	}
	if (rd->map_len < OHCI_MIN_LEN) {
		udi_debug_printf("ohci: %d bytes of registers are too few\n",
				 (int)rd->map_len);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* register set 0: PCI BAR 0, or the platform node's reg[0] */
	udi_pio_map(bind_pio_got, gcb, 0, 0, rd->map_len, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ohci_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* pages: HCCA 256 */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->mmio = h;
		udi_pio_map(bind_pio_got, gcb, 0, 0, rd->map_len, isr_list,
			    NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 1:
		rd->isr = h;
		udi_pio_map(bind_pio_got, gcb, 0, 0, rd->map_len, kick_list,
			    NELEM(kick_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	default:
		rd->kick = h;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	ohci_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, OHCI_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ohci_rdata_t *rd = gcb->context;
	ohci_page_t *g = &rd->pg[rd->init_i];

	(void)gap; (void)must_swap;
	g->va = mem;			/* free_all's, whatever it is */
	g->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < OHCI_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr &
	     (OHCI_HCCA_ALIGN - 1)) != 0) {
		udi_debug_printf("ohci: DMA page %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < OHCI_NPAGE) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, OHCI_PAGE, 0);
		return;
	}
	/* controller bring-up on the CTRL engine; continues below */
	rd->init_for_bind = FALSE;
	rd->want_init = TRUE;
	ctrl_sched(rd);
}

static void
attach_continue(ohci_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
#ifdef OHCI_NO_INTR
	/* test knob: no interrupt attachment at all (the tick polls) */
	bind_event_cb(rd->bind_gcb, NULL);
	return;
#endif
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, OHCI_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	ohci_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, OHCI_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ohci_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;		/* PCI INTx, or the node's irq[0] */
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
ohci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still finds every completion: run polled */
		udi_debug_printf("ohci: no interrupt (%d), polling\n", (int)st);
		udi_channel_close(rd->intr_channel);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr_given = TRUE;		/* the bridge's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, OHCI_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ohci_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < OHCI_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, OHCI_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	t.seconds = OHCI_TICK_MS / 1000;
	t.nanoseconds = (OHCI_TICK_MS % 1000) * 1000000UL;
	rd->attached = TRUE;
	udi_timer_start_repeating(ohci_tick, rd->tick_gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

static void
ohci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->tear != TEAR_UNBIND)
		return;
	rd->bind_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	rd->tear = TEAR_FREE;
	teardown_step(rd);
}

static void
ohci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ohci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	/* the event cbs came back with the detach; the channel we
	   spawned for them is ours to close */
	udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->tear = TEAR_DETACH;
	teardown_step(rd);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t ohci_mgmt_ops = {
	ohci_usage_ind,
	ohci_enumerate_req,
	ohci_devmgmt_req,
	ohci_final_cleanup_req
};
static udi_bus_device_ops_t ohci_bus_dev_ops = {
	ohci_bus_channel_event_ind,
	ohci_bus_bind_ack,
	ohci_bus_unbind_ack,
	ohci_intr_attach_ack,
	ohci_intr_detach_ack
};
static udi_intr_handler_ops_t ohci_intr_ops = {
	ohci_intr_channel_event_ind,
	ohci_intr_event_ind
};
static udi_usbhc_provider_ops_t ohci_hc_ops = {
	ohci_hc_channel_event_ind,
	ohci_hc_bind_req,
	ohci_hc_unbind_req,
	ohci_hc_port_req,
	ohci_hc_ep_req,
	ohci_hc_xfer_req,
	ohci_hc_event_res
};

static udi_ubit8_t ohci_flags_8[8] = { 0 };

static udi_primary_init_t ohci_primary_init = {
	&ohci_mgmt_ops,
	ohci_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (ohci_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t ohci_ops_init_list[] = {
	{ OHCI_OPS_DEV, OHCI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ohci_bus_dev_ops, ohci_flags_8 },
	{ OHCI_OPS_HC, OHCI_META_HC, UDI_USBHC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ohci_hc_ops, ohci_flags_8 },
	{ OHCI_OPS_IRQ, OHCI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ohci_intr_ops, ohci_flags_8 },
	{ 0 }
};

static udi_cb_init_t ohci_cb_init_list[] = {
	{ OHCI_CB_BUS_BIND, OHCI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ OHCI_CB_INTR, OHCI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ OHCI_CB_INTR_EVENT, OHCI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ OHCI_CB_EVENT, OHCI_META_HC, UDI_USBHC_EVENT_CB_NUM, 0, 0, NULL },
	{ OHCI_CB_INTR_DETACH, OHCI_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t ohci_gcb_init_list[] = {
	{ OHCI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ohci_primary_init,
	NULL,			/* secondary regions */
	ohci_ops_init_list,
	ohci_cb_init_list,
	ohci_gcb_init_list,
	NULL			/* cb_select_list */
};
