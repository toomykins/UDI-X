/*
 * drivers/udi_uhci/uhci.c -- UDI 1.01 PCI driver for Intel UHCI USB 1.1
 * host controllers (PIIX3, ICH7, ICH9 and compatibles).  It is the
 * provider side of the udi_usbhc metalanguage (meta/usbhc); the USB bus
 * driver udi_usbd binds to it as its child.
 *
 * A port of OpenBSD's uhci(4) (sys/dev/usb/uhci.c rev 1.156, fetched at
 * the sys/dev/usb commit a4690fe69398) to UDI.  What was ported and what
 * is new is listed in PROVENANCE.md; functions that follow an OpenBSD
 * routine say so ("port of uhci_xxx").  Strict ISO C90, one region.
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
 * UDI port: Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 *
 * Structure
 *
 *   Registers (I/O BAR 4, 32 bytes) and PCI config space go through one
 *   PIO trans list, the "register script" interpreter of udi_atl1e
 *   (vm_list), here with 16-bit reads, polls and read-modify-writes: the
 *   region builds a script of 16-byte entries {op, offset, a, b} and runs
 *   it with one udi_pio_trans.  A WAIT entry ends the trans; the region
 *   sleeps with a UDI timer and resumes (the original host's PIO DELAY is a no-op,
 *   so millisecond waits must be timers).  One engine (CTRL) runs the
 *   scripts, one at a time: bring-up, stop, root-port requests and the
 *   100 ms port poll.  The transfer path touches no register at all: it
 *   only builds TDs in DMA memory and links them under a QH.
 *
 *   Interrupts: the preprocessing list (isr_list) reads USBSTS, returns
 *   UNCLAIMED when none of USBINT/USBEI/RD/HSE/HCPE is set (the line can
 *   be shared with an EHCI), else writes them back (W1C) and hands
 *   USBSTS & 0x3F to the region as intr_result.  A repeating timer
 *   (UHCI_TICK_MS) is the safety net: it scans for finished TDs, so the
 *   driver also works when no interrupt ever arrives.
 *
 *   Schedule (simplified from OpenBSD's, see PROVENANCE.md): all 1024
 *   frame-list entries point at one skeleton interrupt QH, so interrupt
 *   endpoints are polled every frame.  The skeleton chain is
 *
 *     frame[*] -> INTR -> (interrupt ep QHs) -> LSCTL -> (LS control QHs)
 *              -> FSCTL -> (FS control QHs) -> BULK -> (bulk QHs)
 *              -> LAST (elink: an inactive dummy TD; hlink: T)
 *
 *   Every open endpoint owns one QH, linked right after its class's
 *   skeleton QH from EP_OPEN to EP_CLOSE; elink is T while it is idle.
 *   No bandwidth-reclamation loop: TDs carry VF (depth first), so a QH
 *   moves as many packets per frame as the frame has room for.
 *
 *   DMA memory (every udi_dma_mem_alloc is one 4 KiB page below 4 GiB):
 *     page 0                   frame list (1024 x 4 bytes, 4 KiB aligned)
 *     pages 1..UHCI_NDESC_PAGES     16-byte descriptor slots (TDs, QHs,
 *                              8-byte SETUP packets); slots 0-5 hold the
 *                              skeleton QHs and the dummy TD
 *     next UHCI_NBB_PAGES pages     bounce buffers in 512-byte blocks
 *
 *   Transfers: one transfer per endpoint is on the hardware at a time
 *   (later ones queue, so they complete in order).  A transfer is moved
 *   in chunks of at most 4 KiB / 64 TDs; each chunk gets a contiguous run
 *   of descriptor slots and of bounce blocks, both inside one page.  OUT
 *   data is copied in with udi_buf_read before the TDs go live; IN data
 *   is copied out with udi_buf_write after the chunk stopped.
 *
 *   Reuse safety: a chunk that ended cleanly (every TD retired and the HC
 *   itself wrote T into the QH element link) is freed at once.  Anything
 *   else (short packet, error, abort, timeout, a closed QH) goes into
 *   quarantine: three generations of bitmaps aged by the timer, so the
 *   memory is reused no sooner than two full ticks later (OpenBSD waits
 *   UHCI_QH_REMOVE_DELAY / 2 ms for the same reason).  After an abort of
 *   TDs that were still active the endpoint also stays quiet for two
 *   ticks before its QH gets a new chain.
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

#include "uhci_hw.h"

#ifdef UHCI_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define UHCI_META_BUS		1
#define UHCI_META_HC		2

#define UHCI_OPS_DEV		1
#define UHCI_OPS_HC		2
#define UHCI_OPS_IRQ		3

#define UHCI_CB_BUS_BIND	1
#define UHCI_CB_INTR		2
#define UHCI_CB_INTR_EVENT	3
#define UHCI_CB_EVENT		4
#define UHCI_CB_GCB		5
#define UHCI_CB_INTR_DETACH	6

/* ---- tunables ---------------------------------------------------------- */

#ifndef UHCI_TICK_MS
#define UHCI_TICK_MS		10	/* scan / timeout / quarantine tick */
#endif
#define UHCI_POLL_TICKS		((100 + UHCI_TICK_MS - 1) / UHCI_TICK_MS)

#define UHCI_NPORT		2
#define UHCI_PAGE		4096
#define UHCI_NDESC_PAGES	3
#define UHCI_SLOT		16
#define UHCI_SLOTS_PER_PAGE	(UHCI_PAGE / UHCI_SLOT)
#define UHCI_NSLOT		(UHCI_NDESC_PAGES * UHCI_SLOTS_PER_PAGE)
#define UHCI_NBB_PAGES		8
#define UHCI_BB_BLOCK		512
#define UHCI_BB_PER_PAGE	(UHCI_PAGE / UHCI_BB_BLOCK)
#define UHCI_NBB		(UHCI_NBB_PAGES * UHCI_BB_PER_PAGE)
#define UHCI_PG_FL		0
#define UHCI_PG_DESC		1
#define UHCI_PG_BB		(UHCI_PG_DESC + UHCI_NDESC_PAGES)
#define UHCI_NPAGE		(UHCI_PG_BB + UHCI_NBB_PAGES)
#define UHCI_DMAP_WORDS		(UHCI_NSLOT / 32)
#define UHCI_BMAP_WORDS		((UHCI_NBB + 31) / 32)

#define UHCI_CHUNK_MAX		UHCI_PAGE	/* data bytes per chunk */
#define UHCI_CHUNK_TDS		64		/* data TDs per chunk */

#define UHCI_NEP		32
#define UHCI_NXFER		64
/* udi_usbhc limits stated in the bind ack: transfers
   are cut into chunks, so these are policy, not hardware limits */
#define UHCI_MAX_XFER		0x100000UL	/* 1 MiB per call */
#define UHCI_MAX_CTRL		0xFFFFU		/* any wLength */
#define UHCI_MAX_ISOC_PKTS	1024
#define UHCI_NPORTQ		8
#define UHCI_NONE		0xFF
#define UHCI_NUM_INTR_EVENT_CBS	4
#define UHCI_NEV		(UHCI_NPORT + 1)	/* port events + HC error */
#define UHCI_EV_ERR		UHCI_NPORT

/* times (ms) */
#define UHCI_GRESET_MS		50	/* Design Guide: >= 10 ms */
#define UHCI_HCRESET_MS		10	/* budget for HCRESET to clear */
#define UHCI_PORT_RESET_MS	60	/* USB 2.0 7.1.7.5: root port >= 50 ms */
#define UHCI_PORT_SETTLE1_MS	50	/* first enable check (OpenBSD note) */
#define UHCI_PORT_SETTLE_MS	10
#define UHCI_PORT_TRIES		10

/* skeleton descriptor slots (also the class numbers for 0..3) */
#define SK_INTR			0
#define SK_LSCTL		1
#define SK_FSCTL		2
#define SK_BULK			3
#define SK_LAST			4
#define SK_DUMMY		5
#define SK_N			6
#define UHCI_NCLS		4

/* ---- the register-script interpreter (after udi_atl1e) ---------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R16		4
#define OP_POLL16	5
#define OP_RMW16	6
#define OP_WAIT		7

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	48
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
/* Rd := Rs */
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
 * Label 0 runs the script in mem; internal branch targets use 8 and up.
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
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
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R16: entry.a = [off] */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL16: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B2, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW16: [off] = [off] & a | b */
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B2, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B2, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing (port of the register half of uhci_intr1).
 * Label 0 arms (touches nothing, raises no event); labels 1-3 (normal,
 * flow-controlled, overrun) read USBSTS.  0xFFFF (device gone) and no
 * pending W1C bit are UNCLAIMED.  HCH alone (bit 5, not W1C, raises no
 * interrupt) does not claim: the line may belong to the EHCI.  Else the
 * W1C bits are written back and USBSTS & 0x3F is the intr_result.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, UHCI_STS },
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B2, 1 },
	{ UDI_PIO_CSKIP + R1, B2, UDI_PIO_NZ }, BR(9),	/* 0xFFFF: gone */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, UHCI_STS_W1C },
	SKIPNZ(R1), BR(9),				/* not ours */
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B2, UHCI_STS },	/* W1C */
	MOV(R2, R0), { UDI_PIO_AND_IMM + R2, B4, UHCI_STS_ALLINTRS },
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0	/* scripts, port waits */
#define ENG_TICK	1	/* the repeating timer (no scripts) */
#define ENG_N		2

struct uhci_rdata;
typedef void uhci_done_t(struct uhci_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	uhci_done_t	*done;
} uhci_eng_t;

/* CTRL engine operations */
#define C_NONE		0
#define C_INIT		1
#define C_STOP		2
#define C_POLL		3
#define C_PORT		4
#define C_FRAME		5	/* read FRNUM, schedule isochronous */

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} uhci_page_t;

/* endpoint states */
#define EP_FREE		0
#define EP_OPEN		1
#define EP_CLOSING	2	/* QH unlinked; waits for a copy in flight */
#define EP_OPENING	3	/* isochronous: ring memory being allocated */

typedef struct {
	udi_ubit8_t	state;
	udi_ubit32_t	cid;		/* the client's ep_handle (X4) */
	udi_ubit8_t	addr, epn, type, speed, in, cls;
	udi_ubit8_t	toggle;		/* next data PID (bulk, interrupt) */
	udi_ubit8_t	next;		/* class chain */
	udi_ubit8_t	qhead, qtail;	/* transfer queue (xfer indices) */
	udi_boolean_t	quiet;		/* no new chain before quiet_until */
	udi_ubit16_t	mps;
	udi_ubit16_t	qh;		/* descriptor slot */
	udi_ubit32_t	quiet_until;
	udi_usbhc_ep_cb_t *ep_cb;	/* ABORT/CLOSE waiting for a copy;
					   isochronous OPEN in progress */
	struct uhci_iso	*iso;		/* isochronous ring, else NULL */
} uhci_ep_t;

/* transfer states */
#define XS_FREE		0
#define XS_QUEUED	1	/* waiting for its (next) chunk */
#define XS_ACTIVE	2	/* a chunk is on the hardware */
#define XS_COPY		3	/* IN data being copied out */

/* transfer phases */
#define X_SETUP		0	/* control: nothing sent yet */
#define X_DATA		1
#define X_STATUS	2	/* control: only the status stage is left */

typedef struct uhci_xfer_s {
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t	state, phase, ep, next;
	udi_ubit8_t	toggle;		/* control data stage toggle */
	udi_ubit8_t	abort_res;	/* != 0: abort when the copy ends */
	udi_boolean_t	in, short_seen, timed;
	udi_ubit32_t	off;		/* data stage bytes done */
	udi_ubit32_t	deadline;	/* tick (timed) */
	/* the current chunk */
	udi_ubit16_t	c_slot, c_nslot;	/* descriptor slot run */
	udi_ubit16_t	c_td, c_ntd;		/* the TDs within it */
	udi_ubit16_t	c_bb, c_nbb;		/* bounce block run */
	udi_ubit32_t	c_len;			/* data bytes */
	udi_ubit32_t	c_actual;
	udi_ubit32_t	c_err;			/* UHCI_TD_ERROR bits */
	udi_boolean_t	c_setup, c_status;	/* has SETUP / status TD */
	udi_boolean_t	c_short, c_stdone, c_clean;
	/* isochronous */
	udi_boolean_t	i_started;
	udi_ubit16_t	i_sched, i_done;	/* packets linked, copied */
	udi_ubit32_t	i_start;		/* frame of packet 0 */
	udi_ubit32_t	i_fr;			/* of the next to schedule */
	udi_ubit32_t	i_off;			/* its data offset */
} uhci_xfer_t;

/* isochronous rings (see "isochronous" below): an entry is one TD */
#define UHCI_ISO_RING		32	/* entries (frames ahead) */
#define UHCI_ISO_MARGIN		2	/* frames between FRNUM and the
					   first one linked */
#define UHCI_ISO_BLOCK		1024	/* bounce bytes an entry */
#define UHCI_ISO_PER_PAGE	(UHCI_PAGE / UHCI_ISO_BLOCK)
#define UHCI_ISO_PAGES		(UHCI_ISO_RING / UHCI_ISO_PER_PAGE)
#define UHCI_ISO_BUDGET		1200	/* periodic bytes a frame: 80 % of
					   1500, less overhead */
#define UHCI_ISO_AHEAD		1000	/* explicit start: frames ahead */

#define IR_FREE		0
#define IR_LINKED	1
#define IR_DONE		2
#define IR_HOLD		3

typedef struct {
	udi_ubit8_t	state, xi;
	udi_boolean_t	last;
	udi_ubit16_t	slot, pkt, len;
	udi_ubit32_t	frame;		/* 32-bit frame number */
	udi_ubit32_t	off;		/* data_buf offset */
} uhci_iso_fr_t;

typedef struct uhci_iso {
	uhci_iso_fr_t	fr[UHCI_ISO_RING];
	uhci_page_t	pg[UHCI_ISO_PAGES];
	udi_ubit8_t	rec[UDI_USB_ISOC_REC];
	udi_ubit8_t	head, n, ncp, copy_k;
	udi_boolean_t	copying, next_valid;
	udi_ubit16_t	npg, nslot;
	udi_ubit32_t	ival;		/* frames between packets */
	udi_ubit32_t	next_fr;	/* ASAP: after the last packet */
	udi_ubit32_t	bw;		/* bytes a frame reserved */
} uhci_iso_t;

typedef struct uhci_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_cb_t	*active_cb;	/* parent channel event */
	udi_pio_handle_t io;		/* BAR4 */
	udi_pio_handle_t isr;		/* BAR4, interrupt preprocessing */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;	/* for IN buffers we allocate */
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	uhci_eng_t	eng;
	udi_cb_t	*tick_gcb;
	uhci_page_t	pg[UHCI_NPAGE];

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_boolean_t	want_init, want_stop, want_poll;
	udi_boolean_t	init_for_bind;	/* INIT finishes a usbhc bind */
	udi_ubit16_t	e_tmp[4];	/* script entry indices of reads */
	udi_usbhc_port_cb_t *port_cb;	/* in progress */
	udi_usbhc_port_cb_t *portq[UHCI_NPORTQ];
	udi_ubit8_t	pq_head, pq_n;
	udi_ubit8_t	port_tries;
	udi_ubit16_t	portsc[UHCI_NPORT];
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting for the stop */
	udi_mgmt_cb_t	*detach_mgmt;	/* UNBIND, acked when all is freed */
	udi_boolean_t	intr_on;	/* interrupt attached */
	udi_boolean_t	ticking;	/* tick_gcb's timer runs */
	udi_boolean_t	have_path;	/* buf_path allocated */

	/* controller */
	udi_boolean_t	hc_running, dead, stopping;
	udi_boolean_t	started;	/* reset or run, not halted since */
	udi_ubit32_t	now;		/* ticks */
	udi_ubit8_t	poll_ticks;
	udi_boolean_t	starved;	/* a chunk waits for memory */

	/* isochronous: FRNUM extended to 32 bits (frames) */
	udi_boolean_t	want_frame, fr_seen;
	udi_ubit32_t	fr, fr_tick, iso_bw;

	/* usbhc child */
	udi_channel_t	hc_ch;
	udi_boolean_t	bound;
	udi_usbhc_bind_cb_t *bind_cb;	/* bind or unbind in progress */
	udi_usbhc_bind_cb_t *unbind_cb;
	udi_usbhc_event_cb_t *ev_cb[UHCI_NEV];
	udi_boolean_t	ev_busy[UHCI_NEV];

	/* descriptor and bounce memory */
	udi_ubit32_t	dmap[UHCI_DMAP_WORDS];
	udi_ubit32_t	bmap[UHCI_BMAP_WORDS];
	udi_ubit32_t	qd[3][UHCI_DMAP_WORDS];	/* quarantine generations */
	udi_ubit32_t	qb[3][UHCI_BMAP_WORDS];
	udi_ubit8_t	cls_first[UHCI_NCLS];

	/* allocated at bind: rdata must stay under UDI_MIN_ALLOC_LIMIT */
	uhci_ep_t	*ep;		/* [UHCI_NEP] */
	uhci_xfer_t	*xf;		/* [UHCI_NXFER] */
} uhci_rdata_t;

static void ctrl_sched(uhci_rdata_t *rd);
static void ctrl_step(uhci_rdata_t *rd, udi_status_t st);
static void hc_error(uhci_rdata_t *rd, udi_ubit16_t sts);
static void ep_kick(uhci_rdata_t *rd, udi_ubit8_t ei);
static void kick_all(uhci_rdata_t *rd);
static void chunk_after(uhci_rdata_t *rd, uhci_xfer_t *x);
static void unbind_continue(uhci_rdata_t *rd);
static void unbind_finish(uhci_rdata_t *rd, udi_mgmt_cb_t *m);
static void free_all(uhci_rdata_t *rd);
static void attach_continue(uhci_rdata_t *rd, udi_status_t st);
static void bind_finish(uhci_rdata_t *rd, udi_status_t st);
static udi_boolean_t iso_abort_all(uhci_rdata_t *rd, udi_ubit8_t ei,
				   udi_ubit8_t res);
static void iso_xfer_abort(uhci_rdata_t *rd, struct uhci_xfer_s *x,
			   udi_ubit8_t res);
static void iso_close_maybe(uhci_rdata_t *rd, udi_ubit8_t ei);
static void iso_run(uhci_rdata_t *rd, udi_boolean_t fresh);

/* ---- little-endian DMA access ------------------------------------------ */

/*
 * Descriptor words are shared with the controller, which reads and
 * writes them as whole 32-bit words.  Every access is therefore one
 * aligned 32-bit load or store (never four byte accesses, which could
 * tear a link pointer or a status word), with the byte order fixed by
 * going through a byte array.
 */
typedef union {
	udi_ubit32_t	w;
	udi_ubit8_t	b[4];
} uhci_le32_t;

static udi_ubit32_t
rd32(const void *p)
{
	uhci_le32_t u;

	u.w = *(const volatile udi_ubit32_t *)p;
	return (udi_ubit32_t)u.b[0] | ((udi_ubit32_t)u.b[1] << 8) |
	       ((udi_ubit32_t)u.b[2] << 16) | ((udi_ubit32_t)u.b[3] << 24);
}

static void
wr32(void *p, udi_ubit32_t v)
{
	uhci_le32_t u;

	u.b[0] = (udi_ubit8_t)(v & 0xFF);
	u.b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	u.b[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	u.b[3] = (udi_ubit8_t)((v >> 24) & 0xFF);
	*(volatile udi_ubit32_t *)p = u.w;
}

static udi_boolean_t
tick_reached(uhci_rdata_t *rd, udi_ubit32_t t)
{
	return (rd->now - t) < 0x80000000UL;
}

/* ---- descriptor slots and bounce blocks --------------------------------- */

static udi_ubit8_t *
slot_va(uhci_rdata_t *rd, udi_ubit16_t s)
{
	return (udi_ubit8_t *)rd->pg[UHCI_PG_DESC + s / UHCI_SLOTS_PER_PAGE].va
	       + (s % UHCI_SLOTS_PER_PAGE) * UHCI_SLOT;
}

static udi_ubit32_t
slot_bus(uhci_rdata_t *rd, udi_ubit16_t s)
{
	return rd->pg[UHCI_PG_DESC + s / UHCI_SLOTS_PER_PAGE].bus +
	       (udi_ubit32_t)(s % UHCI_SLOTS_PER_PAGE) * UHCI_SLOT;
}

static void
slot_bar(uhci_rdata_t *rd, udi_ubit16_t s)
{
	udi_dma_mem_barrier(rd->pg[UHCI_PG_DESC + s / UHCI_SLOTS_PER_PAGE].dmah);
}

static udi_ubit8_t *
bb_va(uhci_rdata_t *rd, udi_ubit16_t b)
{
	return (udi_ubit8_t *)rd->pg[UHCI_PG_BB + b / UHCI_BB_PER_PAGE].va +
	       (b % UHCI_BB_PER_PAGE) * UHCI_BB_BLOCK;
}

static udi_ubit32_t
bb_bus(uhci_rdata_t *rd, udi_ubit16_t b)
{
	return rd->pg[UHCI_PG_BB + b / UHCI_BB_PER_PAGE].bus +
	       (udi_ubit32_t)(b % UHCI_BB_PER_PAGE) * UHCI_BB_BLOCK;
}

static void
bb_bar(uhci_rdata_t *rd, udi_ubit16_t b)
{
	udi_dma_mem_barrier(rd->pg[UHCI_PG_BB + b / UHCI_BB_PER_PAGE].dmah);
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
chunk_free(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	map_clear(rd->dmap, x->c_slot, x->c_nslot);
	if (x->c_nbb)
		map_clear(rd->bmap, x->c_bb, x->c_nbb);
	x->c_nslot = x->c_nbb = 0;
}

/* chunk memory into quarantine: reusable two full ticks from now */
static void
chunk_quarantine(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	map_set(rd->qd[0], x->c_slot, x->c_nslot);
	if (x->c_nbb)
		map_set(rd->qb[0], x->c_bb, x->c_nbb);
	x->c_nslot = x->c_nbb = 0;
}

/* once per tick: the oldest generation becomes free */
static void
q_age(uhci_rdata_t *rd)
{
	unsigned w;
	udi_boolean_t any = FALSE;

	for (w = 0; w < UHCI_DMAP_WORDS; w++) {
		any |= rd->qd[2][w] != 0;
		rd->dmap[w] &= ~rd->qd[2][w];
		rd->qd[2][w] = rd->qd[1][w];
		rd->qd[1][w] = rd->qd[0][w];
		rd->qd[0][w] = 0;
	}
	for (w = 0; w < UHCI_BMAP_WORDS; w++) {
		any |= rd->qb[2][w] != 0;
		rd->bmap[w] &= ~rd->qb[2][w];
		rd->qb[2][w] = rd->qb[1][w];
		rd->qb[1][w] = rd->qb[0][w];
		rd->qb[0][w] = 0;
	}
	if (any)
		rd->starved = TRUE;	/* let waiting chunks retry */
}

/* the controller is halted: nothing it saw can be in use */
static void
q_flush(uhci_rdata_t *rd)
{
	unsigned g, w;

	for (g = 0; g < 3; g++) {
		for (w = 0; w < UHCI_DMAP_WORDS; w++) {
			rd->dmap[w] &= ~rd->qd[g][w];
			rd->qd[g][w] = 0;
		}
		for (w = 0; w < UHCI_BMAP_WORDS; w++) {
			rd->bmap[w] &= ~rd->qb[g][w];
			rd->qb[g][w] = 0;
		}
	}
}

/* ---- script building and running (udi_atl1e's engine) ------------------ */

static void
s_begin(uhci_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(uhci_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define W16(e, o, v)	s_op((e), OP_W16, (o), (v), 0)
#define W8(e, o, v)	s_op((e), OP_W8, (o), (v), 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL16(e, o, m, x) s_op((e), OP_POLL16, (o), (m), (x))
#define RMW16(e, o, and, or) s_op((e), OP_RMW16, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value an R16 entry read */
static udi_ubit16_t
s_val(uhci_eng_t *e, udi_ubit16_t i)
{
	return (udi_ubit16_t)(e->mem[VM_HDR / 4 + 4 * i + 2] & 0xFFFF);
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_eng_t *e = &rd->eng;

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(uhci_eng_t *e, udi_ubit32_t ms)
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
	uhci_rdata_t *rd = gcb->context;
	uhci_eng_t *e = &rd->eng;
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
	if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("uhci: register script failed (%d) at "
				 "entry %d\n", (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(uhci_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	uhci_done_t *done)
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

/* ---- schedule ---------------------------------------------------------- */

/*
 * Port of the skeleton part of uhci_init: the dummy TD hanging from the
 * last QH (a PIIX bug makes it run berserk otherwise), the bulk, control
 * and interrupt skeleton QHs, and the frame list.  OpenBSD's 128 virtual
 * frames with one interrupt QH each are reduced to one interrupt QH.
 * Only called while the controller is stopped and nothing is open.
 */
static void
sched_init(uhci_rdata_t *rd)
{
	udi_ubit8_t *fl = rd->pg[UHCI_PG_FL].va;
	udi_ubit8_t *p;
	unsigned i;

	udi_memset(rd->dmap, 0, sizeof rd->dmap);
	udi_memset(rd->bmap, 0, sizeof rd->bmap);
	udi_memset(rd->qd, 0, sizeof rd->qd);
	udi_memset(rd->qb, 0, sizeof rd->qb);
	for (i = 0; i < UHCI_NDESC_PAGES; i++)
		udi_memset(rd->pg[UHCI_PG_DESC + i].va, 0, UHCI_PAGE);
	i = (unsigned)map_alloc(rd->dmap, UHCI_NDESC_PAGES,
				UHCI_SLOTS_PER_PAGE, SK_N);
	udi_assert(i == 0);

	p = slot_va(rd, SK_DUMMY);
	wr32(p + UHCI_TD_LINK, UHCI_PTR_T);
	wr32(p + UHCI_TD_STATUS, 0);		/* inactive */
	wr32(p + UHCI_TD_TOKEN, 0);
	wr32(p + UHCI_TD_BUFFER, 0);

	p = slot_va(rd, SK_LAST);
	wr32(p + UHCI_QH_HLINK, UHCI_PTR_T);	/* end of QH chain */
	wr32(p + UHCI_QH_ELINK, slot_bus(rd, SK_DUMMY) | UHCI_PTR_TD);
	for (i = SK_BULK + 1; i-- > 0;) {	/* BULK, FSCTL, LSCTL, INTR */
		p = slot_va(rd, (udi_ubit16_t)i);
		wr32(p + UHCI_QH_HLINK,
		     slot_bus(rd, (udi_ubit16_t)(i + 1)) | UHCI_PTR_QH);
		wr32(p + UHCI_QH_ELINK, UHCI_PTR_T);
	}
	for (i = 0; i < UHCI_NCLS; i++)
		rd->cls_first[i] = UHCI_NONE;
	for (i = 0; i < UHCI_FRAMELIST_COUNT; i++)
		wr32(fl + 4 * i, slot_bus(rd, SK_INTR) | UHCI_PTR_QH);
	udi_dma_mem_barrier(rd->pg[UHCI_PG_FL].dmah);
	slot_bar(rd, 0);
}

/* port of uhci_add_intr / uhci_add_*_ctrl / uhci_add_bulk */
static void
qh_link(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t *sk = slot_va(rd, ep->cls);
	udi_ubit8_t *qh = slot_va(rd, ep->qh);

	wr32(qh + UHCI_QH_ELINK, UHCI_PTR_T);
	wr32(qh + UHCI_QH_HLINK, rd32(sk + UHCI_QH_HLINK));
	slot_bar(rd, ep->qh);
	wr32(sk + UHCI_QH_HLINK, slot_bus(rd, ep->qh) | UHCI_PTR_QH);
	slot_bar(rd, ep->cls);
	ep->next = rd->cls_first[ep->cls];
	rd->cls_first[ep->cls] = ei;
}

/*
 * Port of uhci_remove_intr / uhci_remove_*_ctrl / uhci_remove_bulk: the
 * predecessor skips the QH; the QH itself goes into quarantine instead
 * of OpenBSD's delay(UHCI_QH_REMOVE_DELAY).
 */
static void
qh_unlink(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_ubit16_t prev = ep->cls;
	udi_ubit8_t *pp = &rd->cls_first[ep->cls];

	while (*pp != ei) {
		udi_assert(*pp != UHCI_NONE);
		prev = rd->ep[*pp].qh;
		pp = &rd->ep[*pp].next;
	}
	*pp = ep->next;
	wr32(slot_va(rd, ep->qh) + UHCI_QH_ELINK, UHCI_PTR_T);
	wr32(slot_va(rd, prev) + UHCI_QH_HLINK,
	     rd32(slot_va(rd, ep->qh) + UHCI_QH_HLINK));
	slot_bar(rd, prev);
	map_set(rd->qd[0], ep->qh, 1);
}

/* ---- transfers ---------------------------------------------------------- */

static uhci_ep_t *
ep_of_handle(uhci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	for (i = 0; h != 0 && i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN && rd->ep[i].cid == h)
			return &rd->ep[i];
	return NULL;
}

/* an EP_OPEN's client-chosen handle is usable: non-zero, not in use */
static udi_boolean_t
cid_free(uhci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	if (h == 0)
		return FALSE;
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].cid == h)
			return FALSE;
	return TRUE;
}

static uhci_xfer_t *
xfer_of(uhci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < UHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL && UDI_GCB(rd->xf[i].cb) == gcb)
			return &rd->xf[i];
	return NULL;
}

static udi_ubit8_t
td_result(udi_ubit32_t err)
{
	if (err & UHCI_TD_BABBLE)
		return UDI_USB_BABBLE;
	if (err & UHCI_TD_DBUFFER)
		return UDI_USB_DATABUF;
	if (err & (UHCI_TD_CRCTO | UHCI_TD_BITSTUFF))
		return UDI_USB_TIMEOUT;
	if (err & UHCI_TD_STALLED)
		return UDI_USB_STALL;
	return UDI_USB_ERROR;
}

/*
 * Build the next chunk of x and hang it under the endpoint's QH.  Port
 * of uhci_alloc_std_chain + uhci_device_request + uhci_device_*_start.
 * FALSE: no descriptor or bounce memory now (retried later).
 */
static udi_boolean_t
chunk_start(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	uhci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit32_t mps = ep->mps, data, maxc, l, i, ndata, nslot, nbb;
	udi_ubit32_t base, tok, st;
	udi_boolean_t ctl = ep->type == UDI_USB_EP_CONTROL;
	udi_boolean_t setup = ctl && x->phase == X_SETUP;
	udi_boolean_t status;
	udi_ubit8_t tog, *p;
	udi_ubit16_t s, b = 0, td;
	int r;

	if (x->phase == X_STATUS) {
		data = ndata = 0;
		status = TRUE;
	} else {
		maxc = UHCI_CHUNK_TDS * mps;
		if (maxc > UHCI_CHUNK_MAX)
			maxc = UHCI_CHUNK_MAX;
		data = cb->length - x->off;
		if (data > maxc)
			data = maxc;
		ndata = (data + mps - 1) / mps;
		if (!ctl && ndata == 0)
			ndata = 1;		/* zero-length packet */
		status = ctl && x->off + data >= cb->length;
	}
	nslot = (setup ? 2 : 0) + ndata + (status ? 1 : 0);
	nbb = (data + UHCI_BB_BLOCK - 1) / UHCI_BB_BLOCK;
	r = map_alloc(rd->dmap, UHCI_NDESC_PAGES, UHCI_SLOTS_PER_PAGE, nslot);
	if (r < 0)
		return FALSE;
	s = (udi_ubit16_t)r;
	if (nbb > 0) {
		r = map_alloc(rd->bmap, UHCI_NBB_PAGES, UHCI_BB_PER_PAGE, nbb);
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
	x->c_status = status;
	x->c_actual = x->c_err = 0;
	x->c_short = x->c_stdone = x->c_clean = FALSE;

	if (!x->in && data > 0) {
		udi_buf_read(cb->data_buf, x->off, data, bb_va(rd, b));
		bb_bar(rd, b);
	}

	base = UHCI_TD_ZERO_ACTLEN(UHCI_TD_SET_ERRCNT(3) | UHCI_TD_ACTIVE);
	if (ep->speed == UDI_USB_SPEED_LOW)
		base |= UHCI_TD_LS;
	td = x->c_td;
	if (setup) {
		/* the 8-byte SETUP packet lives in the run's first slot */
		p = slot_va(rd, s);
		udi_memcpy(p, cb->setup, 8);
		udi_memset(p + 8, 0, 8);
		x->toggle = 1;			/* data stage starts DATA1 */
	}
	tog = ctl ? x->toggle : ep->toggle;
	for (i = 0; i < x->c_ntd; i++, td++) {
		p = slot_va(rd, td);
		st = base;
		if (setup && i == 0) {
			tok = UHCI_TD_SETUP(8, ep->epn, ep->addr);
			wr32(p + UHCI_TD_BUFFER, slot_bus(rd, s));
		} else if (status && i == x->c_ntd - 1U) {
			/* status stage: opposite direction, DATA1, no data */
			tok = cb->length > 0 && x->in
				? UHCI_TD_OUT(0, ep->epn, ep->addr, 1)
				: UHCI_TD_IN(0, ep->epn, ep->addr, 1);
			wr32(p + UHCI_TD_BUFFER, 0);
		} else {
			l = (i - (setup ? 1 : 0)) * mps;
			wr32(p + UHCI_TD_BUFFER, data > l ? bb_bus(rd, b) + l : 0);
			l = data > l ? data - l : 0;
			if (l > mps)
				l = mps;
			if (x->in) {
				tok = UHCI_TD_IN(l, ep->epn, ep->addr, tog);
				st |= UHCI_TD_SPD;	/* stop on short */
			} else
				tok = UHCI_TD_OUT(l, ep->epn, ep->addr, tog);
			tog ^= 1;
		}
		if (i == x->c_ntd - 1U) {
			st |= UHCI_TD_IOC;
			wr32(p + UHCI_TD_LINK, UHCI_PTR_T);
		} else
			wr32(p + UHCI_TD_LINK, slot_bus(rd, (udi_ubit16_t)(td + 1))
			     | UHCI_PTR_VF | UHCI_PTR_TD);
		wr32(p + UHCI_TD_TOKEN, tok);
		wr32(p + UHCI_TD_STATUS, st);
	}
	if (setup)
		x->phase = X_DATA;
	DPRINTF(("uhci: ep %d.%d chunk off %d len %d tds %d%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)x->off, (int)data,
		 (int)x->c_ntd, setup ? " setup" : "", status ? " status" : ""));
	/* TDs (and OUT data) before the QH points at them */
	slot_bar(rd, s);
	slot_bar(rd, (udi_ubit16_t)(s + nslot - 1));
	wr32(slot_va(rd, ep->qh) + UHCI_QH_ELINK,
	     slot_bus(rd, x->c_td) | UHCI_PTR_TD);
	slot_bar(rd, ep->qh);
	x->state = XS_ACTIVE;
	return TRUE;
}

/*
 * Port of uhci_check_intr: has the chunk stopped?  Done when the last TD
 * retired, or an earlier one retired with an error or short (SPD).
 * OpenBSD only looks for STALLED here; any error bit ends the chunk
 * because the controller stops the queue on all of them.
 */
static udi_boolean_t
chunk_stopped(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	udi_ubit16_t i, last = (udi_ubit16_t)(x->c_td + x->c_ntd - 1);
	udi_ubit32_t st, tok;

	slot_bar(rd, x->c_td);
	slot_bar(rd, last);
	if (!(rd32(slot_va(rd, last) + UHCI_TD_STATUS) & UHCI_TD_ACTIVE))
		return TRUE;
	for (i = x->c_td; i != last; i++) {
		st = rd32(slot_va(rd, i) + UHCI_TD_STATUS);
		if (st & UHCI_TD_ACTIVE)
			return FALSE;
		if (st & UHCI_TD_ERROR)
			return TRUE;
		tok = rd32(slot_va(rd, i) + UHCI_TD_TOKEN);
		if ((st & UHCI_TD_SPD) &&
		    UHCI_TD_GET_ACTLEN(st) < UHCI_TD_GET_MAXLEN(tok))
			return TRUE;
	}
	return FALSE;
}

/*
 * Port of uhci_idone (non-isochronous part): actual length, status and
 * the next data toggle from the retired TDs.  Then take the chunk off
 * the QH.  Clean: every TD retired without error or short packet and
 * the controller itself advanced the QH element link to T -- it has
 * finished with the chunk and its memory can be reused at once.
 */
static void
chunk_eval(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	uhci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit16_t i, last = (udi_ubit16_t)(x->c_td + x->c_ntd - 1);
	udi_ubit32_t st, tok, status = 0, n, el, actlen = 0;
	udi_boolean_t all = TRUE;
	udi_ubit8_t *qh = slot_va(rd, ep->qh);

	slot_bar(rd, x->c_td);
	slot_bar(rd, last);
	for (i = x->c_td; ; i++) {
		st = rd32(slot_va(rd, i) + UHCI_TD_STATUS);
		if (st & UHCI_TD_ACTIVE) {
			all = FALSE;
			break;
		}
		tok = rd32(slot_va(rd, i) + UHCI_TD_TOKEN);
		status = st;
		if (UHCI_TD_GET_PID(tok) == UHCI_TD_PID_SETUP) {
			/*
			 * OpenBSD drops CRCTO when a SETUP TD shows STALLED
			 * or NAK ("UHCI will report CRCTO in addition to a
			 * STALL or NAK for a SETUP transaction", Design Guide
			 * 3.2.2) and so reports a STALL.  Deviation: a
			 * device must ACK every SETUP, and STALLED is also
			 * what the controller sets when the error counter
			 * runs out, so CRCTO stays and a SETUP nobody
			 * answers (no device at that address) maps to
			 * UDI_USB_TIMEOUT rather than UDI_USB_STALL.
			 */
		} else if (x->c_status && i == last) {
			if (!(st & UHCI_TD_ERROR))
				x->c_stdone = TRUE;
		} else {
			n = UHCI_TD_GET_ACTLEN(st);
			actlen += n;
			if (!(st & UHCI_TD_ERROR)) {
				if (ep->type == UDI_USB_EP_CONTROL)
					x->toggle = (udi_ubit8_t)
						(UHCI_TD_GET_DT(tok) ^ 1);
				else
					ep->toggle = (udi_ubit8_t)
						(UHCI_TD_GET_DT(tok) ^ 1);
				if (n < UHCI_TD_GET_MAXLEN(tok))
					x->c_short = TRUE;
			}
		}
		if (i == last)
			break;
	}
	x->c_err = status & UHCI_TD_ERROR;
	if (x->c_err)
		x->c_short = FALSE;
	if (actlen > x->c_len)		/* babble guard: never past chunk */
		actlen = x->c_len;
	x->c_actual = actlen;

	el = rd32(qh + UHCI_QH_ELINK);
	x->c_clean = all && !x->c_err && !x->c_short && (el & UHCI_PTR_T);
	if (!(el & UHCI_PTR_T)) {
		/*
		 * Stopped on a retired TD (short, error) or, rarely, seen
		 * between the TD write-back and the QH advance.  The
		 * controller writes nothing more there; it only reads.
		 */
		wr32(qh + UHCI_QH_ELINK, UHCI_PTR_T);
		slot_bar(rd, ep->qh);
		if (all && !x->c_err && !x->c_short) {
			/* the advance is still to come: let it land on T */
			ep->quiet = TRUE;
			ep->quiet_until = rd->now + 2;
		}
	}
	DPRINTF(("uhci: ep %d.%d chunk done act %d err 0x%x%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)actlen, (unsigned)x->c_err,
		 x->c_short ? " short" : "", x->c_clean ? " clean" : ""));
}

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_xfer_t *x = xfer_of(rd, gcb);

	udi_assert(x != NULL && x->state == XS_COPY);
	x->cb->data_buf = new_buf;
	x->state = XS_QUEUED;
	chunk_after(rd, x);
	unbind_continue(rd);
}

/* the chunk of x has stopped: evaluate, copy IN data out, go on */
static void
chunk_done(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_buf_t *dst = cb->data_buf;
	udi_size_t dlen = 0;

	chunk_eval(rd, x);
	if (!x->in || x->c_actual == 0) {
		x->state = XS_QUEUED;
		chunk_after(rd, x);
		return;
	}
	bb_bar(rd, x->c_bb);
	if (dst != NULL && dst->buf_size > x->off) {
		dlen = dst->buf_size - x->off;
		if (dlen > x->c_actual)
			dlen = x->c_actual;
	}
	x->state = XS_COPY;
	udi_buf_write(copy_done, UDI_GCB(cb), bb_va(rd, x->c_bb), x->c_actual,
		      dst, dst != NULL ? x->off : 0, dlen, rd->buf_path);
}

static void
xq_remove(uhci_ep_t *ep, uhci_rdata_t *rd, udi_ubit8_t xi)
{
	udi_ubit8_t *pp = &ep->qhead, prev = UHCI_NONE;

	while (*pp != xi) {
		udi_assert(*pp != UHCI_NONE);
		prev = *pp;
		pp = &rd->xf[*pp].next;
	}
	*pp = rd->xf[xi].next;
	if (ep->qtail == xi)
		ep->qtail = prev;
}

static udi_boolean_t
ep_copying(uhci_rdata_t *rd, uhci_ep_t *ep)
{
	udi_ubit8_t xi;

	for (xi = ep->qhead; xi != UHCI_NONE; xi = rd->xf[xi].next)
		if (rd->xf[xi].state == XS_COPY)
			return TRUE;
	return FALSE;
}

/* an ABORT or CLOSE that waited for a copy: finish it */
static void
ep_cb_maybe_done(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	if (cb == NULL || ep_copying(rd, ep))
		return;
	if (ep->type == UDI_USB_EP_ISOC && ep->state == EP_CLOSING) {
		iso_close_maybe(rd, ei);	/* once the ring drained */
		return;
	}
	ep->ep_cb = NULL;
	if (ep->state == EP_CLOSING && ep->qhead == UHCI_NONE)
		ep->state = EP_FREE;
	udi_usbhc_ep_ack(cb, UDI_OK);
}

/* complete x with result and ack it to the client */
static void
xfer_finish(uhci_rdata_t *rd, uhci_xfer_t *x, udi_ubit8_t result)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit8_t ei = x->ep;

	udi_assert(x->state == XS_QUEUED && x->c_nslot == 0);
	xq_remove(&rd->ep[ei], rd, (udi_ubit8_t)(x - rd->xf));
	cb->result = result;
	cb->actual = x->off;
	x->cb = NULL;
	x->state = XS_FREE;
	DPRINTF(("uhci: xfer done result %d actual %d\n", (int)result,
		 (int)cb->actual));
	ep_kick(rd, ei);
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
	ep_cb_maybe_done(rd, ei);
}

/* the stopped chunk is evaluated (and copied): free it and go on */
static void
chunk_after(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_boolean_t ctl = rd->ep[x->ep].type == UDI_USB_EP_CONTROL;
	udi_boolean_t kick = FALSE;
	udi_ubit8_t res, fin = UHCI_NONE;	/* NONE: go on with x */

	if (x->c_clean) {
		chunk_free(rd, x);
		kick = rd->starved;	/* only once x's state is final */
	} else
		chunk_quarantine(rd, x);
	x->off += x->c_actual;
	res = x->short_seen && !(cb->flags & UDI_USBHC_XFER_SHORT_OK)
		? UDI_USB_SHORT : UDI_USB_OK;
	if (x->abort_res)
		fin = x->abort_res;
	else if (x->c_err)
		fin = td_result(x->c_err);
	else if (x->c_status && x->c_stdone)
		fin = res;
	else if (x->c_short) {
		/* short IN: the data stage is over */
		x->short_seen = TRUE;
		if (ctl)
			x->phase = X_STATUS;
		else
			fin = (cb->flags & UDI_USBHC_XFER_SHORT_OK)
				? UDI_USB_OK : UDI_USB_SHORT;
	} else if (x->off < cb->length)
		x->phase = X_DATA;
	else if (ctl)
		x->phase = X_STATUS;
	else
		fin = res;
	if (fin != UHCI_NONE)
		xfer_finish(rd, x, fin);	/* kicks the next transfer */
	else
		ep_kick(rd, x->ep);
	if (kick)
		kick_all(rd);
}

/*
 * Take an active chunk off the hardware.  Port of step 1 of
 * uhci_abort_xfer: clear ACTIVE and IOC in every TD so the controller
 * stops at the first one it fetches, then T into the QH element.  It may
 * still be inside one transaction and write the QH element afterwards,
 * so the endpoint stays quiet for two ticks (step 2, OpenBSD's 2 ms
 * sleep) and the chunk memory goes into quarantine.
 */
static void
chunk_kill(uhci_rdata_t *rd, uhci_xfer_t *x)
{
	uhci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit16_t i, last = (udi_ubit16_t)(x->c_td + x->c_ntd - 1);
	udi_ubit32_t st, tok;
	udi_ubit8_t *p;

	slot_bar(rd, x->c_td);
	for (i = x->c_td; ; i++) {
		p = slot_va(rd, i);
		st = rd32(p + UHCI_TD_STATUS);
		tok = rd32(p + UHCI_TD_TOKEN);
		if (!(st & (UHCI_TD_ACTIVE | UHCI_TD_ERROR)) &&
		    UHCI_TD_GET_PID(tok) != UHCI_TD_PID_SETUP &&
		    ep->type != UDI_USB_EP_CONTROL)
			ep->toggle = (udi_ubit8_t)(UHCI_TD_GET_DT(tok) ^ 1);
		wr32(p + UHCI_TD_STATUS, st & ~(UHCI_TD_ACTIVE | UHCI_TD_IOC));
		if (i == last)
			break;
	}
	slot_bar(rd, x->c_td);
	slot_bar(rd, last);
	wr32(slot_va(rd, ep->qh) + UHCI_QH_ELINK, UHCI_PTR_T);
	slot_bar(rd, ep->qh);
	chunk_quarantine(rd, x);
	ep->quiet = TRUE;
	ep->quiet_until = rd->now + 2;
	x->state = XS_QUEUED;
}

/* abort one transfer with result res (ABORTED, TIMEOUT, ERROR) */
static void
xfer_abort(uhci_rdata_t *rd, uhci_xfer_t *x, udi_ubit8_t res)
{
	if (rd->ep[x->ep].type == UDI_USB_EP_ISOC) {
		iso_xfer_abort(rd, x, res);
		return;
	}
	if (x->state == XS_COPY) {
		if (!x->abort_res)
			x->abort_res = res;	/* finishes in copy_done */
		return;
	}
	if (x->state == XS_ACTIVE)
		chunk_kill(rd, x);
	xfer_finish(rd, x, res);
}

/*
 * Abort every transfer queued on the endpoint.  The queue is detached
 * first, so transfers the client submits from its ack handler are not
 * swept up.  A transfer whose IN copy is in flight stays (it ends in
 * copy_done); TRUE if there is one.
 */
static udi_boolean_t
ep_abort_all(uhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list = UHCI_NONE, *lp = &list, xi, nxt;
	uhci_xfer_t *x;

	if (ep->type == UDI_USB_EP_ISOC)
		return iso_abort_all(rd, ei, res);
	/* split: copying transfers stay on the endpoint */
	xi = ep->qhead;
	ep->qhead = ep->qtail = UHCI_NONE;
	for (; xi != UHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = UHCI_NONE;
		if (x->state == XS_COPY) {
			if (!x->abort_res)
				x->abort_res = res;
			if (ep->qtail != UHCI_NONE)
				rd->xf[ep->qtail].next = xi;
			else
				ep->qhead = xi;
			ep->qtail = xi;
		} else {
			*lp = xi;
			lp = &x->next;
		}
	}
	while ((xi = list) != UHCI_NONE) {
		x = &rd->xf[xi];
		list = x->next;
		if (x->state == XS_ACTIVE)
			chunk_kill(rd, x);
		/* back on the queue alone so xfer_finish can take it off */
		x->next = ep->qhead;
		ep->qhead = xi;
		if (ep->qtail == UHCI_NONE)
			ep->qtail = xi;
		xfer_finish(rd, x, res);
	}
	return ep_copying(rd, ep);
}

/* start the head transfer's next chunk if the endpoint can take one */
static void
ep_kick(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	uhci_xfer_t *x;

	if (ep->state != EP_OPEN || ep->quiet || ep->qhead == UHCI_NONE ||
	    ep->type == UDI_USB_EP_ISOC || rd->dead || !rd->hc_running)
		return;			/* (isochronous: the ring, C_FRAME) */
	x = &rd->xf[ep->qhead];
	if (x->state != XS_QUEUED || x->abort_res)
		return;
	if (!chunk_start(rd, x))
		rd->starved = TRUE;
}

static void
kick_all(uhci_rdata_t *rd)
{
	udi_ubit8_t i;

	rd->starved = FALSE;
	for (i = 0; i < UHCI_NEP; i++)
		ep_kick(rd, i);
}

/* port of uhci_softintr: look at every endpoint's active chunk */
static void
scan_all(uhci_rdata_t *rd)
{
	udi_ubit8_t i;
	uhci_ep_t *ep;
	uhci_xfer_t *x;

	for (i = 0; i < UHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->state != EP_OPEN || ep->qhead == UHCI_NONE)
			continue;
		x = &rd->xf[ep->qhead];
		if (x->state == XS_ACTIVE && chunk_stopped(rd, x))
			chunk_done(rd, x);
	}
	iso_run(rd, FALSE);
}

/* ---- isochronous (full speed: isochronous TDs) ------
 *
 * Not in OpenBSD's uhci.c port: written from the UHCI Design Guide 1.1
 * (§3.2, §3.4.1) after udi_ehci's iTD rings.  Every open isochronous
 * endpoint owns a ring of UHCI_ISO_RING entries, allocated at EP_OPEN:
 * one TD (IOS: executed once in its frame, never retried) and one
 * 1 KiB bounce block each.  An entry is one packet: packets go one per
 * service interval (bInterval b: 2^(b-1) frames).  A linked entry's TD
 * sits at the head of frame-list element (frame % 1024), in front of the
 * interrupt skeleton QH: isochronous TDs come first in a frame.
 *
 * Time: the CTRL engine reads FRNUM (C_FRAME); fr extends it to 32
 * bits.  Entries are linked only right after a read, from
 * UHCI_ISO_MARGIN to UHCI_ISO_RING frames ahead.  An entry is done when
 * its TD is no longer Active, or FRNUM is past its frame (still Active:
 * MISSED).  Done entries are unlinked and copied out in order (record,
 * then IN data); an entry is reused only once FRNUM is past its frame.
 * Frame numbers in the udi_usbhc cbs are microframes: frame << 3.
 */

static void iso_copy(uhci_rdata_t *rd, udi_ubit8_t ei);

#define ISO_CP(iso) (&(iso)->fr[((iso)->head + (iso)->ncp) % UHCI_ISO_RING])

static udi_boolean_t
fr_before(udi_ubit32_t a, udi_ubit32_t b)
{
	return (a - b) >= 0x80000000UL;		/* a < b, modulo 2^32 */
}

/* a FRNUM value read (11 bits): extend it */
static void
iso_frnum(uhci_rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit8_t i;

	udi_ubit32_t est, d;

	v &= 0x7FF;
	if (!rd->fr_seen) {
		rd->fr = v;
		rd->fr_seen = TRUE;
	} else {
		/* never backwards; after a long gap the tick count (10
		   frames a tick) says how many 2 s wraps passed */
		est = rd->fr + (rd->now - rd->fr_tick) * 10;
		d = (v - est) & 0x7FF;
		est = d < 1024 ? est + d : est - (0x800 - d);
		while (fr_before(est, rd->fr))
			est += 0x800;
		if (rd->now - rd->fr_tick > 100)
			for (i = 0; i < UHCI_NEP; i++)
				if (rd->ep[i].iso != NULL)
					rd->ep[i].iso->next_valid = FALSE;
		rd->fr = est;
	}
	rd->fr_tick = rd->now;
}

static udi_ubit16_t
slot_of_bus(uhci_rdata_t *rd, udi_ubit32_t bus)
{
	udi_ubit32_t d;
	unsigned i;

	for (i = 0; i < UHCI_NDESC_PAGES; i++) {
		d = bus - rd->pg[UHCI_PG_DESC + i].bus;
		if (d < UHCI_PAGE)
			return (udi_ubit16_t)(i * UHCI_SLOTS_PER_PAGE +
					      d / UHCI_SLOT);
	}
	return 0xFFFF;
}

static void
itd_link(uhci_rdata_t *rd, udi_ubit16_t slot, udi_ubit32_t frame)
{
	udi_ubit8_t *e = (udi_ubit8_t *)rd->pg[UHCI_PG_FL].va +
		4 * (frame % UHCI_FRAMELIST_COUNT);

	wr32(slot_va(rd, slot) + UHCI_TD_LINK, rd32(e));
	slot_bar(rd, slot);
	wr32(e, slot_bus(rd, slot) | UHCI_PTR_TD);
	udi_dma_mem_barrier(rd->pg[UHCI_PG_FL].dmah);
}

static void
itd_unlink(uhci_rdata_t *rd, udi_ubit16_t slot, udi_ubit32_t frame)
{
	udi_ubit8_t *p = (udi_ubit8_t *)rd->pg[UHCI_PG_FL].va +
		4 * (frame % UHCI_FRAMELIST_COUNT);
	udi_ubit32_t me = slot_bus(rd, slot), l;
	udi_ubit16_t ps = 0xFFFF;
	unsigned guard;

	for (guard = 0; guard < UHCI_NSLOT; guard++) {
		l = rd32(p);
		if (l & (UHCI_PTR_T | UHCI_PTR_QH))
			break;			/* reached the QHs */
		if ((l & ~(udi_ubit32_t)0xF) == me) {
			wr32(p, rd32(slot_va(rd, slot) + UHCI_TD_LINK));
			if (ps == 0xFFFF)
				udi_dma_mem_barrier(rd->pg[UHCI_PG_FL].dmah);
			else
				slot_bar(rd, ps);
			return;
		}
		ps = slot_of_bus(rd, l & ~(udi_ubit32_t)0xF);
		if (ps == 0xFFFF)
			break;
		p = slot_va(rd, ps) + UHCI_TD_LINK;
	}
	udi_debug_printf("uhci: isochronous TD %d not in frame %d\n",
			 (int)slot, (int)(frame % UHCI_FRAMELIST_COUNT));
}

static udi_ubit8_t *
iso_bb_va(uhci_iso_t *iso, unsigned e)
{
	return (udi_ubit8_t *)iso->pg[e / UHCI_ISO_PER_PAGE].va +
		(e % UHCI_ISO_PER_PAGE) * UHCI_ISO_BLOCK;
}

static udi_ubit32_t
iso_bb_bus(uhci_iso_t *iso, unsigned e)
{
	return iso->pg[e / UHCI_ISO_PER_PAGE].bus +
		(udi_ubit32_t)(e % UHCI_ISO_PER_PAGE) * UHCI_ISO_BLOCK;
}

static udi_ubit16_t
iso_plen(udi_usbhc_xfer_cb_t *cb, udi_ubit32_t i)
{
	udi_ubit8_t b[2];

	udi_buf_read(cb->pkt_buf, i * UDI_USB_ISOC_REC, 2, b);
	return (udi_ubit16_t)(b[0] | (b[1] << 8));
}

static void
iso_xfer_done(uhci_rdata_t *rd, uhci_xfer_t *x, udi_ubit8_t res)
{
	x->cb->frame = (x->i_start << 3) & UDI_USBHC_FRAME_MASK;
	x->state = XS_QUEUED;
	xfer_finish(rd, x, res);
}

/* link entries for the queued transfers: right after a FRNUM read only */
static void
iso_sched(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	uhci_iso_t *iso = ep->iso;
	udi_ubit32_t thr = rd->fr + UHCI_ISO_MARGIN;
	udi_ubit32_t lim = thr + UHCI_ISO_RING, d;
	udi_ubit8_t xi, nxt;
	unsigned e;
	uhci_iso_fr_t *f;
	uhci_xfer_t *x;
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t *td;

	for (xi = ep->qhead; xi != UHCI_NONE && iso->n < UHCI_ISO_RING;
	     xi = nxt) {
		x = &rd->xf[xi];
		cb = x->cb;
		nxt = x->next;
		if (x->abort_res || x->i_sched == cb->n_pkts)
			continue;
		if (!x->i_started) {
			if (cb->flags & UDI_USBHC_XFER_ASAP) {
				x->i_start = iso->next_valid &&
					!fr_before(iso->next_fr, thr) ?
					iso->next_fr : thr;
			} else {
				d = ((cb->frame >> 3) - rd->fr) & 0x7FF;
				x->i_start = rd->fr + d;
				if (d >= UHCI_ISO_AHEAD ||
				    fr_before(x->i_start, thr) ||
				    (iso->next_valid &&
				     fr_before(x->i_start, iso->next_fr))) {
					x->i_start = cb->frame >> 3;
					iso_xfer_done(rd, x, UDI_USB_MISSED);
					continue;
				}
			}
			x->i_started = TRUE;
			x->i_fr = x->i_start;
			x->i_off = 0;
		}
		if (!fr_before(x->i_fr, lim))
			break;
		e = (iso->head + iso->n) % UHCI_ISO_RING;
		f = &iso->fr[e];
		udi_assert(f->state == IR_FREE);
		f->xi = xi;
		f->frame = x->i_fr;
		f->pkt = x->i_sched;
		f->off = x->i_off;
		f->len = iso_plen(cb, x->i_sched);
		x->i_sched++;
		x->i_fr += iso->ival;
		x->i_off += f->len;
		f->last = x->i_sched == cb->n_pkts;
		iso->next_fr = x->i_fr;
		iso->next_valid = TRUE;

		td = slot_va(rd, f->slot);
		wr32(td + UHCI_TD_STATUS, UHCI_TD_ACTIVE | UHCI_TD_IOS |
		     UHCI_TD_ZERO_ACTLEN(0) |
		     (f->last || (f->pkt & 7) == 7 ? UHCI_TD_IOC : 0));
		wr32(td + UHCI_TD_TOKEN, UHCI_TD_SET_MAXLEN(f->len) |
		     UHCI_TD_SET_ENDPT(ep->epn) | UHCI_TD_SET_DEVADDR(ep->addr) |
		     (ep->in ? UHCI_TD_PID_IN : UHCI_TD_PID_OUT));
		wr32(td + UHCI_TD_BUFFER, iso_bb_bus(iso, e));
		if (!ep->in && f->len > 0) {
			udi_buf_read(cb->data_buf, f->off, f->len,
				     iso_bb_va(iso, e));
			udi_dma_mem_barrier(iso->pg[e / UHCI_ISO_PER_PAGE].dmah);
		}
		slot_bar(rd, f->slot);
		if (fr_before(f->frame, thr))
			f->state = IR_DONE;	/* fell behind: MISSED */
		else {
			itd_link(rd, f->slot, f->frame);
			f->state = IR_LINKED;
		}
		iso->n++;
		if (!f->last)
			nxt = xi;
	}
}

/* unlink the done entries, free the held ones whose frame is over */
static void
iso_reap(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_iso_t *iso = rd->ep[ei].iso;
	udi_boolean_t gone = !rd->hc_running;
	uhci_iso_fr_t *f;
	udi_ubit8_t i;

	for (i = 0; i < iso->n; i++) {
		f = &iso->fr[(iso->head + i) % UHCI_ISO_RING];
		if (f->state != IR_LINKED)
			continue;
		slot_bar(rd, f->slot);
		if (gone || (rd->fr_seen && fr_before(f->frame, rd->fr)) ||
		    !(rd32(slot_va(rd, f->slot) + UHCI_TD_STATUS) &
		      UHCI_TD_ACTIVE)) {
			if (!gone)
				itd_unlink(rd, f->slot, f->frame);
			f->state = IR_DONE;
		}
	}
	/* entries dropped by an abort, right after the copied ones */
	while (!iso->copying && iso->ncp < iso->n &&
	       ISO_CP(iso)->state == IR_HOLD)
		iso->ncp++;
	while (iso->ncp > 0) {
		f = &iso->fr[iso->head];
		udi_assert(f->state == IR_HOLD);
		if (!gone && !(rd->fr_seen && fr_before(f->frame, rd->fr)))
			break;
		f->state = IR_FREE;
		iso->head = (udi_ubit8_t)((iso->head + 1) % UHCI_ISO_RING);
		iso->n--;
		iso->ncp--;
	}
	iso_copy(rd, ei);
}

static void iso_copy_done(udi_cb_t *gcb, udi_buf_t *new_buf);
static void iso_close_maybe(uhci_rdata_t *rd, udi_ubit8_t ei);

static void
iso_entry_out(uhci_rdata_t *rd, udi_ubit8_t ei, uhci_iso_fr_t *f)
{
	uhci_iso_t *iso = rd->ep[ei].iso;
	uhci_xfer_t *x = &rd->xf[f->xi];

	f->state = IR_HOLD;
	iso->ncp++;
	iso->copying = FALSE;
	x->i_done++;
	x->state = XS_QUEUED;
	if (x->abort_res)
		iso_xfer_done(rd, x, x->abort_res);
	else if (f->last)
		iso_xfer_done(rd, x, UDI_USB_OK);
}

/* step 0: the record; step 1: the IN data */
static void
iso_copy_step(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	uhci_iso_t *iso = ep->iso;
	uhci_iso_fr_t *f = ISO_CP(iso);
	unsigned e = (unsigned)(f - iso->fr);
	uhci_xfer_t *x = &rd->xf[f->xi];
	udi_usbhc_xfer_cb_t *cb = x->cb;

	if (iso->copy_k == 0) {
		udi_buf_write(iso_copy_done, UDI_GCB(cb), iso->rec,
			      UDI_USB_ISOC_REC, cb->pkt_buf,
			      (udi_size_t)f->pkt * UDI_USB_ISOC_REC,
			      UDI_USB_ISOC_REC, rd->buf_path);
		return;
	}
	if (iso->copy_k > 1 || !ep->in || f->len == 0 || x->abort_res) {
		iso_entry_out(rd, ei, f);
		iso_copy(rd, ei);
		iso_close_maybe(rd, ei);
		unbind_continue(rd);	/* it waits for copies */
		return;
	}
	udi_dma_mem_barrier(iso->pg[e / UHCI_ISO_PER_PAGE].dmah);
	udi_buf_write(iso_copy_done, UDI_GCB(cb), iso_bb_va(iso, e), f->len,
		      cb->data_buf, f->off, f->len, rd->buf_path);
}

static void
iso_copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_xfer_t *x = xfer_of(rd, gcb);
	uhci_iso_t *iso;

	udi_assert(x != NULL && x->state == XS_COPY);
	iso = rd->ep[x->ep].iso;
	if (iso->copy_k == 0)
		x->cb->pkt_buf = new_buf;
	else
		x->cb->data_buf = new_buf;
	iso->copy_k++;
	iso_copy_step(rd, x->ep);
}

static void
iso_copy(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	uhci_iso_t *iso = ep->iso;
	uhci_iso_fr_t *f;
	uhci_xfer_t *x;
	udi_ubit32_t t, act = 0;
	udi_ubit8_t res, *r = iso->rec;

	if (iso->copying)
		return;
	while (iso->ncp < iso->n && ISO_CP(iso)->state == IR_HOLD)
		iso->ncp++;
	if (iso->ncp == iso->n)
		return;
	f = ISO_CP(iso);
	if (f->state != IR_DONE)
		return;
	x = &rd->xf[f->xi];
	slot_bar(rd, f->slot);
	t = rd32(slot_va(rd, f->slot) + UHCI_TD_STATUS);
	if (t & UHCI_TD_ACTIVE)
		res = UDI_USB_MISSED;
	else {
		res = (t & UHCI_TD_ERROR) ? td_result(t & UHCI_TD_ERROR)
					  : UDI_USB_OK;
		act = UHCI_TD_GET_ACTLEN(t);
		if (!ep->in && res != UDI_USB_OK)
			act = 0;
		if (act > f->len)
			act = f->len;
	}
	x->off += act;
	r[0] = (udi_ubit8_t)(f->len & 0xFF);
	r[1] = (udi_ubit8_t)(f->len >> 8);
	r[2] = (udi_ubit8_t)(act & 0xFF);
	r[3] = (udi_ubit8_t)(act >> 8);
	r[4] = res;
	r[5] = r[6] = r[7] = 0;
	iso->copying = TRUE;
	iso->copy_k = 0;
	x->state = XS_COPY;
	iso_copy_step(rd, ei);
}

static void
iso_free(uhci_rdata_t *rd, uhci_ep_t *ep)
{
	uhci_iso_t *iso = ep->iso;
	unsigned i;

	if (iso == NULL)
		return;
	for (i = 0; i < iso->npg; i++)
		udi_dma_free(iso->pg[i].dmah);
	for (i = 0; i < iso->nslot; i++)
		map_clear(rd->dmap, iso->fr[i].slot, 1);
	rd->iso_bw -= iso->bw;
	udi_mem_free(iso);
	ep->iso = NULL;
}

static void
iso_close_maybe(uhci_rdata_t *rd, udi_ubit8_t ei)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	if (ep->state != EP_CLOSING || ep->iso == NULL ||
	    ep->iso->n > 0 || ep->iso->copying || ep->qhead != UHCI_NONE)
		return;
	iso_free(rd, ep);
	ep->state = EP_FREE;
	ep->ep_cb = NULL;
	if (cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_OK);
	}
}

static void
iso_drop(uhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t xi)
{
	uhci_iso_t *iso = rd->ep[ei].iso;
	uhci_iso_fr_t *f;
	udi_ubit8_t i;

	for (i = 0; i < iso->n; i++) {
		f = &iso->fr[(iso->head + i) % UHCI_ISO_RING];
		if ((xi != UHCI_NONE && f->xi != xi) || f->state == IR_HOLD ||
		    f->state == IR_FREE ||
		    (iso->copying && f == ISO_CP(iso)))
			continue;
		if (f->state == IR_LINKED && rd->hc_running)
			itd_unlink(rd, f->slot, f->frame);
		f->state = IR_HOLD;
	}
	if (xi == UHCI_NONE)
		iso->next_valid = FALSE;
}

static void
iso_xfer_abort(uhci_rdata_t *rd, uhci_xfer_t *x, udi_ubit8_t res)
{
	iso_drop(rd, x->ep, (udi_ubit8_t)(x - rd->xf));
	if (x->state == XS_COPY) {
		if (!x->abort_res)
			x->abort_res = res;
		return;
	}
	iso_xfer_done(rd, x, res);
	rd->want_frame = TRUE;
}

static udi_boolean_t
iso_abort_all(uhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list, xi, nxt;
	uhci_xfer_t *x;

	iso_drop(rd, ei, UHCI_NONE);
	list = ep->qhead;
	ep->qhead = ep->qtail = UHCI_NONE;
	for (xi = list; xi != UHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = UHCI_NONE;
		if (ep->qtail != UHCI_NONE)
			rd->xf[ep->qtail].next = xi;
		else
			ep->qhead = xi;
		ep->qtail = xi;
		if (x->state == XS_COPY) {
			if (!x->abort_res)
				x->abort_res = res;
			continue;
		}
		iso_xfer_done(rd, x, res);
	}
	rd->want_frame = TRUE;
	return ep_copying(rd, ep);
}

static void
iso_run(uhci_rdata_t *rd, udi_boolean_t fresh)
{
	udi_ubit8_t i;
	uhci_ep_t *ep;

	for (i = 0; i < UHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->iso == NULL || ep->state == EP_OPENING)
			continue;
		iso_reap(rd, i);
		if (ep->iso == NULL)
			continue;
		if (fresh && ep->state == EP_OPEN && rd->hc_running &&
		    !rd->dead)
			iso_sched(rd, i);
		else if (ep->qhead != UHCI_NONE &&
			 ep->iso->n < UHCI_ISO_RING)
			rd->want_frame = TRUE;
		iso_close_maybe(rd, i);
	}
	if (rd->want_frame)
		ctrl_sched(rd);
}

static void
frame_step(uhci_rdata_t *rd, udi_status_t st)
{
	uhci_eng_t *e = &rd->eng;

	if (rd->cstep++ == 0) {
		s_begin(e);
		rd->e_tmp[0] = R16(e, UHCI_FRNUM);
		eng_run(e, rd->io, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	if (st == UDI_OK && rd->hc_running && !rd->dead) {
		iso_frnum(rd, s_val(e, rd->e_tmp[0]));
		iso_run(rd, TRUE);
	}
	ctrl_sched(rd);
}

/* ---- isochronous: open, transfers ---------------------------------------- */

static uhci_ep_t *
ep_opening(uhci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING &&
		    UDI_GCB(rd->ep[i].ep_cb) == gcb)
			return &rd->ep[i];
	return NULL;
}

static void
iso_open_end(uhci_rdata_t *rd, uhci_ep_t *ep, udi_status_t st)
{
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	ep->ep_cb = NULL;
	if (st == UDI_OK && (rd->dead || !rd->hc_running || !rd->bound))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK) {
		if (ep->iso == NULL)
			rd->iso_bw -= cb->ep_handle;
		iso_free(rd, ep);
		ep->state = EP_FREE;
		cb->ep_handle = ep->cid;
		udi_debug_printf("uhci: isochronous ep %d.%d not opened "
				 "(%d)\n", (int)ep->addr, (int)ep->epn,
				 (int)st);
	} else {
		ep->state = EP_OPEN;
		cb->ep_handle = ep->cid;
		DPRINTF(("uhci: open isoc ep %d.%d mps %d ival %d -> 0x%x\n",
			 (int)ep->addr, (int)ep->epn, (int)ep->mps,
			 (int)ep->iso->ival, (unsigned)cb->ep_handle));
	}
	udi_usbhc_ep_ack(cb, st);
	unbind_continue(rd);
}

static void
iso_open_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_ep_t *ep = ep_opening(rd, gcb);
	uhci_iso_t *iso;
	uhci_page_t *g;

	(void)gap; (void)must_swap;
	udi_assert(ep != NULL);
	iso = ep->iso;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < UHCI_PAGE) {
		if (mem != NULL)
			udi_dma_free(h);
		iso_open_end(rd, ep, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g = &iso->pg[iso->npg++];
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (iso->npg < UHCI_ISO_PAGES && rd->unbind_cb == NULL) {
		udi_dma_mem_alloc(iso_open_dma, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, UHCI_PAGE, 0);
		return;
	}
	iso_open_end(rd, ep, rd->unbind_cb == NULL ? UDI_OK
		     : UDI_STAT_ABORTED);
}

static void
iso_open_mem(udi_cb_t *gcb, void *mem)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_ep_t *ep = ep_opening(rd, gcb);
	udi_usbhc_ep_cb_t *cb = UDI_MCB(gcb, udi_usbhc_ep_cb_t);
	uhci_iso_t *iso = mem;
	int s;

	udi_assert(ep != NULL);
	ep->iso = iso;
	iso->bw = cb->ep_handle;
	iso->ival = (udi_ubit32_t)1 << (cb->interval - 1);
	for (iso->nslot = 0; iso->nslot < UHCI_ISO_RING; iso->nslot++) {
		s = map_alloc(rd->dmap, UHCI_NDESC_PAGES, UHCI_SLOTS_PER_PAGE,
			      1);
		if (s < 0) {
			iso_open_end(rd, ep, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		iso->fr[iso->nslot].slot = (udi_ubit16_t)s;
		iso->fr[iso->nslot].state = IR_FREE;
	}
	udi_dma_mem_alloc(iso_open_dma, gcb, rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, UHCI_PAGE, 0);
}

static void
iso_open(uhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	uhci_ep_t *ep;
	udi_ubit32_t mps = cb->max_packet & 0x7FF, load = 0;
	udi_ubit32_t cid = cb->ep_handle;
	udi_ubit8_t i;

	if (cb->speed != UDI_USB_SPEED_FULL || mps == 0 || mps > 1023 ||
	    (cb->max_packet & 0x1800) || cb->interval < 1 ||
	    cb->interval > 16 || cb->dev_addr > 127) {
		udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->dead || !rd->hc_running || rd->unbind_cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* every frame polls every interrupt QH: count them all */
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE &&
		    rd->ep[i].type == UDI_USB_EP_INTR)
			load += rd->ep[i].mps;
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == UHCI_NEP || rd->iso_bw + mps + load > UHCI_ISO_BUDGET) {
		udi_debug_printf("uhci: isochronous ep %d.%d: %d bytes a "
				 "frame refused (%d reserved)\n",
				 (int)cb->dev_addr, (int)(cb->ep_addr & 0xF),
				 (int)mps, (int)(rd->iso_bw + load));
		udi_usbhc_ep_ack(cb, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->iso_bw += mps;
	ep = &rd->ep[i];
	udi_memset(ep, 0, sizeof *ep);
	ep->cid = cid;
	ep->state = EP_OPENING;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = UDI_USB_EP_ISOC;
	ep->speed = cb->speed;
	ep->mps = (udi_ubit16_t)mps;
	ep->qhead = ep->qtail = UHCI_NONE;
	ep->next = UHCI_NONE;
	ep->ep_cb = cb;
	cb->ep_handle = mps;		/* carried to iso_open_mem */
	udi_mem_alloc(iso_open_mem, UDI_GCB(cb), sizeof (uhci_iso_t), 0);
}

static void
iso_ep_req(uhci_rdata_t *rd, udi_ubit8_t ei, udi_usbhc_ep_cb_t *cb)
{
	uhci_ep_t *ep = &rd->ep[ei];
	udi_boolean_t copying;

	if (cb->op == UDI_USBHC_EP_RESET) {
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
	if (ep->ep_cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
		return;
	}
	if (cb->op == UDI_USBHC_EP_CLOSE)
		ep->state = EP_CLOSING;
	copying = iso_abort_all(rd, ei, UDI_USB_ABORTED);
	if (cb->op == UDI_USBHC_EP_CLOSE) {
		ep->ep_cb = cb;
		iso_reap(rd, ei);
		iso_close_maybe(rd, ei);
		ctrl_sched(rd);
		return;
	}
	if (copying) {
		ep->ep_cb = cb;
		return;
	}
	udi_usbhc_ep_ack(cb, UDI_OK);
	ctrl_sched(rd);
}

static void
iso_xfer_req(uhci_rdata_t *rd, uhci_ep_t *ep, udi_usbhc_xfer_cb_t *cb)
{
	udi_ubit8_t b[64], xi, res = UDI_USB_OK;
	udi_ubit32_t i, k, n, sum = 0, l;
	uhci_xfer_t *x;

	cb->actual = 0;
	if (cb->n_pkts > UHCI_MAX_ISOC_PKTS || cb->length > UHCI_MAX_XFER)
		res = UDI_USB_ERROR;
	if (cb->n_pkts > 0 && (cb->pkt_buf == NULL ||
	    cb->pkt_buf->buf_size < (udi_size_t)cb->n_pkts *
	    UDI_USB_ISOC_REC))
		res = UDI_USB_ERROR;
	for (i = 0; i < cb->n_pkts && res == UDI_USB_OK; i += n) {
		n = cb->n_pkts - i;
		if (n > 8)
			n = 8;
		udi_buf_read(cb->pkt_buf, i * UDI_USB_ISOC_REC,
			     n * UDI_USB_ISOC_REC, b);
		for (k = 0; k < n; k++) {
			l = b[k * UDI_USB_ISOC_REC] |
				((udi_ubit32_t)b[k * UDI_USB_ISOC_REC + 1]
				 << 8);
			if (l > ep->mps)
				res = UDI_USB_ERROR;
			sum += l;
		}
	}
	if (res == UDI_USB_OK && (sum != cb->length || (sum > 0 &&
	    (cb->data_buf == NULL || cb->data_buf->buf_size < sum))))
		res = UDI_USB_ERROR;
	for (xi = 0; res == UDI_USB_OK && xi < UHCI_NXFER; xi++)
		if (rd->xf[xi].cb == NULL)
			break;
	if (res == UDI_USB_OK && xi == UHCI_NXFER)
		res = UDI_USB_NO_RESOURCES;
	if (res != UDI_USB_OK || cb->n_pkts == 0) {
		cb->result = res;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	x = &rd->xf[xi];
	udi_memset(x, 0, sizeof *x);
	x->cb = cb;
	x->ep = (udi_ubit8_t)(ep - rd->ep);
	x->next = UHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->in;
	if (ep->qtail != UHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	rd->want_frame = TRUE;
	ctrl_sched(rd);
}

/* ---- CTRL engine: bring-up (port of uhci_init / uhci_reset / uhci_run) -- */

static void
init_done(uhci_rdata_t *rd, udi_status_t st)
{
	rd->cop = C_NONE;
	if (st != UDI_OK)
		udi_debug_printf("uhci: controller bring-up failed (step %d)\n",
				 (int)rd->cstep);
	if (rd->init_for_bind)
		bind_finish(rd, st);
	else
		attach_continue(rd, st);
	ctrl_sched(rd);
}

static void
init_step(uhci_rdata_t *rd, udi_status_t st)
{
	uhci_eng_t *e = &rd->eng;
	udi_ubit16_t sts;

	if (st != UDI_OK) {
		init_done(rd, st);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		/* take the controller from the BIOS: no SMI, no traps */
		s_begin(e);
		W16(e, UHCI_PCI_LEGSUP, UHCI_LEGSUP_INIT);
		RMW16(e, UHCI_PCI_COMMAND, 0xFFFF,
		      UHCI_PCI_CMD_IO | UHCI_PCI_CMD_MASTER);
		eng_run(e, rd->cfg, 0, ctrl_step);
		break;
	case 1:
		rd->hc_running = FALSE;
		rd->started = TRUE;
		sched_init(rd);
		s_begin(e);
		W16(e, UHCI_INTR, 0);			/* disable interrupts */
		W16(e, UHCI_CMD, 0);
		W16(e, UHCI_CMD, UHCI_CMD_GRESET);	/* global reset */
		WAIT(e, UHCI_GRESET_MS);
		W16(e, UHCI_CMD, 0);
		WAIT(e, 10);
		W16(e, UHCI_CMD, UHCI_CMD_HCRESET);	/* uhci_reset */
		WAIT(e, 1);
		POLL16(e, UHCI_CMD, UHCI_CMD_HCRESET, 0);
		W16(e, UHCI_INTR, 0);
		W16(e, UHCI_STS, UHCI_STS_W1C);
		W32(e, UHCI_FLBASEADDR, rd->pg[UHCI_PG_FL].bus);
		W16(e, UHCI_FRNUM, 0);
		W8(e, UHCI_SOF, UHCI_SOF_DEFAULT);
		W16(e, UHCI_INTR, UHCI_INTR_TOCRCIE | UHCI_INTR_RIE |
		    UHCI_INTR_IOCE | UHCI_INTR_SPIE);
		W16(e, UHCI_CMD, UHCI_CMD_RS | UHCI_CMD_CF | UHCI_CMD_MAXP);
		WAIT(e, 2);				/* uhci_run */
		rd->e_tmp[0] = R16(e, UHCI_STS);
		rd->e_tmp[1] = R16(e, UHCI_PORTSC1);
		rd->e_tmp[2] = R16(e, UHCI_PORTSC2);
		eng_run(e, rd->io, UHCI_HCRESET_MS, ctrl_step);
		break;
	case 2:
		sts = s_val(e, rd->e_tmp[0]);
		rd->portsc[0] = s_val(e, rd->e_tmp[1]);
		rd->portsc[1] = s_val(e, rd->e_tmp[2]);
		if (sts & (UHCI_STS_HCH | UHCI_STS_HSE | UHCI_STS_HCPE)) {
			udi_debug_printf("uhci: cannot start (status 0x%04x)\n",
					 (unsigned)sts);
			init_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->hc_running = TRUE;
		rd->dead = FALSE;
		/* route the interrupt to the PIC/APIC */
		s_begin(e);
		W16(e, UHCI_PCI_LEGSUP, UHCI_LEGSUP_USBPIRQDEN);
		eng_run(e, rd->cfg, 0, ctrl_step);
		break;
	default:
		udi_debug_printf("uhci: io BAR4, %d ports\n", UHCI_NPORT);
		init_done(rd, UDI_OK);
		break;
	}
}

/* ---- CTRL engine: stop --------------------------------------------------- */

static void
stop_step(uhci_rdata_t *rd, udi_status_t st)
{
	uhci_eng_t *e = &rd->eng;
	udi_mgmt_cb_t *m;

	if (rd->cstep++ == 0) {
		s_begin(e);
		W16(e, UHCI_INTR, 0);
		W16(e, UHCI_CMD, 0);			/* uhci_run(sc, 0) */
		POLL16(e, UHCI_STS, UHCI_STS_HCH, UHCI_STS_HCH);
		eng_run(e, rd->io, 10, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("uhci: cannot stop the controller\n");
	rd->cop = C_NONE;
	rd->hc_running = rd->started = FALSE;
	rd->stopping = FALSE;
	q_flush(rd);
	iso_run(rd, FALSE);		/* halted: rings drain at once */
	unbind_continue(rd);
	if ((m = rd->dmgmt_cb) != NULL) {
		rd->dmgmt_cb = NULL;
		unbind_finish(rd, m);
		return;
	}
	ctrl_sched(rd);
}

/* ---- CTRL engine: root ports (port of uhci_root_ctrl_start / portreset) -- */

static void
ps_map(udi_ubit16_t x, udi_usbhc_port_cb_t *cb)
{
	udi_ubit32_t s = UDI_USBHC_PS_POWER, c = 0;	/* no power switch */

	if (x & UHCI_PORTSC_CCS)
		s |= UDI_USBHC_PS_CONNECT;
	if (x & UHCI_PORTSC_CSC)
		c |= UDI_USBHC_PS_CONNECT;
	if (x & UHCI_PORTSC_PE)
		s |= UDI_USBHC_PS_ENABLE;
	if (x & UHCI_PORTSC_POEDC)
		c |= UDI_USBHC_PS_ENABLE;
	if (x & UHCI_PORTSC_OCI)
		s |= UDI_USBHC_PS_OVERCURRENT;
	if (x & UHCI_PORTSC_OCIC)
		c |= UDI_USBHC_PS_OVERCURRENT;
	if (x & UHCI_PORTSC_SUSP)
		s |= UDI_USBHC_PS_SUSPEND;
	if (x & UHCI_PORTSC_PR)
		s |= UDI_USBHC_PS_RESET;
	if ((x & UHCI_PORTSC_LSDA) && (x & UHCI_PORTSC_CCS))
		s |= UDI_USBHC_PS_LOW_SPEED;
	cb->status = s;
	cb->change = c;
	cb->speed = (s & UDI_USBHC_PS_LOW_SPEED) ? UDI_USB_SPEED_LOW :
		UDI_USB_SPEED_FULL;
	cb->link_state = !(x & UHCI_PORTSC_PE) ? UDI_USBHC_LINK_DISABLED :
		(x & UHCI_PORTSC_SUSP) ? UDI_USBHC_LINK_U3 : UDI_USBHC_LINK_U0;
	cb->proto = 2;
}

static void
port_step(uhci_rdata_t *rd, udi_status_t st)
{
	uhci_eng_t *e = &rd->eng;
	udi_usbhc_port_cb_t *cb = rd->port_cb;
	udi_ubit32_t reg = UHCI_PORTSC1 + 2U * (cb->port - 1U);
	udi_ubit16_t x, bits;

	if (rd->cstep++ == 0) {
		s_begin(e);
		switch (cb->op) {
		case UDI_USBHC_PORT_RESET:
			/* uhci_portreset: PR >= 50 ms, release, enable */
			RMW16(e, reg, UHCI_PORTSC_RWMASK, UHCI_PORTSC_PR);
			WAIT(e, UHCI_PORT_RESET_MS);
			RMW16(e, reg, UHCI_PORTSC_RWMASK & ~UHCI_PORTSC_PR, 0);
			WAIT(e, 1);
			RMW16(e, reg, UHCI_PORTSC_RWMASK, UHCI_PORTSC_PE);
			WAIT(e, UHCI_PORT_SETTLE1_MS);
			rd->port_tries = UHCI_PORT_TRIES;
			break;
		case UDI_USBHC_PORT_DISABLE:
			RMW16(e, reg, UHCI_PORTSC_RWMASK & ~UHCI_PORTSC_PE, 0);
			break;
		case UDI_USBHC_PORT_CLEAR_CHANGE:
			bits = 0;
			if (cb->change & UDI_USBHC_PS_CONNECT)
				bits |= UHCI_PORTSC_CSC;
			if (cb->change & UDI_USBHC_PS_ENABLE)
				bits |= UHCI_PORTSC_POEDC;
			if (cb->change & UDI_USBHC_PS_OVERCURRENT)
				bits |= UHCI_PORTSC_OCIC;
			if (bits)
				RMW16(e, reg, UHCI_PORTSC_RWMASK, bits);
			break;
		default:	/* STATUS, POWER_ON/OFF, RELEASE: just read */
			break;
		}
		rd->e_tmp[0] = R16(e, reg);
		eng_run(e, rd->io, 0, ctrl_step);
		return;
	}
	x = st == UDI_OK ? s_val(e, rd->e_tmp[0]) : 0;
	if (st == UDI_OK && cb->op == UDI_USBHC_PORT_RESET &&
	    (x & UHCI_PORTSC_CCS) &&
	    ((x & (UHCI_PORTSC_POEDC | UHCI_PORTSC_CSC)) ||
	     !(x & UHCI_PORTSC_PE))) {
		/*
		 * uhci_portreset's loop.  On the VT83C572 the port cannot
		 * be enabled until the outstanding "port enable change" and
		 * "connection status change" events have been reset.  No
		 * CCS: nothing (left) to enable; the reset is done.
		 */
		if (--rd->port_tries > 0) {
			s_begin(e);
			if (x & (UHCI_PORTSC_POEDC | UHCI_PORTSC_CSC))
				W16(e, reg, URWMASK(x) | (x & (UHCI_PORTSC_POEDC
							 | UHCI_PORTSC_CSC)));
			else
				W16(e, reg, URWMASK(x) | UHCI_PORTSC_PE);
			WAIT(e, UHCI_PORT_SETTLE_MS);
			rd->e_tmp[0] = R16(e, reg);
			eng_run(e, rd->io, 0, ctrl_step);
			return;
		}
		udi_debug_printf("uhci: port %d reset: not enabled (0x%04x)\n",
				 (int)cb->port, (unsigned)x);
		st = UDI_STAT_TIMEOUT;
	}
	if (st == UDI_OK) {
		if (cb->op == UDI_USBHC_PORT_POWER_OFF ||
		    cb->op == UDI_USBHC_PORT_RELEASE)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (cb->op > UDI_USBHC_PORT_RELEASE)
			st = UDI_STAT_NOT_SUPPORTED;	/* incl. 0.91's new ops */
	}
	rd->portsc[cb->port - 1] = x;
	ps_map(x, cb);
	rd->port_cb = NULL;
	rd->cop = C_NONE;
	udi_usbhc_port_ack(cb, st);
	ctrl_sched(rd);
}

/* ---- CTRL engine: the root hub poll (port of uhci_poll_hub) ------------- */

static void
port_events(uhci_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev;
	int p;

	for (p = 0; p < UHCI_NPORT; p++) {
		if (!rd->bound || !(rd->portsc[p] & UHCI_PORTSC_CHANGES) ||
		    (ev = rd->ev_cb[p]) == NULL || rd->ev_busy[p])
			continue;
		rd->ev_busy[p] = TRUE;
		ev->event = UDI_USBHC_EV_PORT_CHANGE;
		ev->port = (udi_ubit8_t)(p + 1);
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

static void
poll_step(uhci_rdata_t *rd, udi_status_t st)
{
	uhci_eng_t *e = &rd->eng;
	udi_ubit16_t sts;

	if (rd->cstep++ == 0) {
		s_begin(e);
		rd->e_tmp[0] = R16(e, UHCI_PORTSC1);
		rd->e_tmp[1] = R16(e, UHCI_PORTSC2);
		rd->e_tmp[2] = R16(e, UHCI_STS);
		eng_run(e, rd->io, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	if (st == UDI_OK) {
		rd->portsc[0] = s_val(e, rd->e_tmp[0]);
		rd->portsc[1] = s_val(e, rd->e_tmp[1]);
		sts = s_val(e, rd->e_tmp[2]);
		if (rd->hc_running && !rd->dead && !rd->stopping &&
		    (sts & (UHCI_STS_HSE | UHCI_STS_HCPE | UHCI_STS_HCH)))
			hc_error(rd, sts);
		port_events(rd);
	}
	ctrl_sched(rd);
}

/* ---- CTRL engine: scheduling --------------------------------------------- */

static void
ctrl_step(uhci_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_INIT:	init_step(rd, st); break;
	case C_STOP:	stop_step(rd, st); break;
	case C_POLL:	poll_step(rd, st); break;
	case C_PORT:	port_step(rd, st); break;
	case C_FRAME:	frame_step(rd, st); break;
	default:	udi_assert(0);
	}
}

static void
ctrl_start(uhci_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL operation, if the engine is free. */
static void
ctrl_sched(uhci_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng.busy || rd->eng.gcb == NULL)
		return;
	if (rd->want_stop) {
		rd->want_stop = FALSE;
		if (rd->started) {
			rd->stopping = TRUE;
			ctrl_start(rd, C_STOP);
			return;
		}
		rd->cop = C_STOP;
		rd->cstep = 1;
		stop_step(rd, UDI_OK);		/* already stopped */
	} else if (rd->dmgmt_cb != NULL || rd->detach_mgmt != NULL) {
		return;		/* UNBIND frees what a script would use */
	} else if (rd->want_init) {
		rd->want_init = FALSE;
		ctrl_start(rd, C_INIT);
	} else if (rd->want_frame && rd->hc_running && !rd->dead) {
		rd->want_frame = FALSE;
		ctrl_start(rd, C_FRAME);
	} else if (rd->pq_n > 0) {
		rd->port_cb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % UHCI_NPORTQ);
		rd->pq_n--;
		ctrl_start(rd, C_PORT);
	} else if (rd->want_poll) {
		rd->want_poll = FALSE;
		ctrl_start(rd, C_POLL);
	}
}

/* ---- errors, events ------------------------------------------------------ */

/* Host system error / process error / halted: stop, fail, tell usbd. */
static void
hc_error(uhci_rdata_t *rd, udi_ubit16_t sts)
{
	udi_usbhc_event_cb_t *ev;
	udi_ubit8_t i;

	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("uhci: host controller %s (status 0x%04x), stopped\n",
			 (sts & UHCI_STS_HSE) ? "system error" :
			 (sts & UHCI_STS_HCPE) ? "process error" : "halted",
			 (unsigned)sts);
	rd->want_stop = TRUE;
	ctrl_sched(rd);
	if (rd->ep == NULL)
		return;			/* that finished an UNBIND */
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN)
			(void)ep_abort_all(rd, i, UDI_USB_ERROR);
	if (rd->bound && (ev = rd->ev_cb[UHCI_EV_ERR]) != NULL &&
	    !rd->ev_busy[UHCI_EV_ERR]) {
		rd->ev_busy[UHCI_EV_ERR] = TRUE;
		ev->event = UDI_USBHC_EV_HC_ERROR;
		ev->port = 0;
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

/* ---- timer and interrupts ----------------------------------------------- */

static void
uhci_tick(void *context, udi_ubit32_t nmissed)
{
	uhci_rdata_t *rd = context;
	uhci_xfer_t *x;
	uhci_ep_t *ep;
	unsigned i;

	rd->now += 1 + nmissed;
	if (rd->hc_running && !rd->dead) {
		scan_all(rd);			/* the interrupt safety net */
		for (i = 0; i < UHCI_NXFER; i++) {	/* timeouts */
			x = &rd->xf[i];
			if (x->cb != NULL && x->timed &&
			    tick_reached(rd, x->deadline)) {
				x->timed = FALSE;
				DPRINTF(("uhci: transfer timed out\n"));
				xfer_abort(rd, x, UDI_USB_TIMEOUT);
			}
		}
	}
	q_age(rd);
	for (i = 0; i < UHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->quiet && tick_reached(rd, ep->quiet_until)) {
			/* the controller may have written a stale element */
			ep->quiet = FALSE;
			if (ep->state == EP_OPEN) {
				wr32(slot_va(rd, ep->qh) + UHCI_QH_ELINK,
				     UHCI_PTR_T);
				slot_bar(rd, ep->qh);
				rd->starved = TRUE;
			}
		}
	}
	if (rd->starved)
		kick_all(rd);
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].iso != NULL &&
		    (rd->ep[i].iso->n > 0 || rd->ep[i].qhead != UHCI_NONE))
			rd->want_frame = TRUE;	/* isochronous: read FRNUM */
	if (++rd->poll_ticks >= UHCI_POLL_TICKS) {
		rd->poll_ticks = 0;
		rd->want_poll = TRUE;
	}
	if (rd->want_poll || rd->want_frame)
		ctrl_sched(rd);
}

static void
uhci_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	if (rd->hc_running && !rd->dead && !rd->stopping) {
		if (r & (UHCI_STS_HSE | UHCI_STS_HCPE))
			hc_error(rd, r);
		else if (r & (UHCI_STS_USBINT | UHCI_STS_USBEI))
			scan_all(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
uhci_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_usbhc provider ---------------------------------------------------- */

static void
bind_finish(uhci_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_bind_cb_t *cb = rd->bind_cb;

	rd->bind_cb = NULL;
	rd->init_for_bind = FALSE;
	if (cb == NULL)
		return;
	cb->meta_version = UDI_USBHC_VERSION_CURRENT;
	cb->max_req = UHCI_NXFER;
	cb->n_ind = UHCI_NEV;
	cb->instance_flags = 0;
	cb->hc_type = UDI_USBHC_UHCI;
	cb->n_ports = UHCI_NPORT;
	cb->speeds = (1U << UDI_USB_SPEED_LOW) | (1U << UDI_USB_SPEED_FULL);
	cb->hc_flags = 0;
	cb->max_xfer = UHCI_MAX_XFER;
	cb->max_ctrl = UHCI_MAX_CTRL;
	cb->max_isoc_pkts = UHCI_MAX_ISOC_PKTS;
	cb->hci_version = 0;		/* UHCI has no HCIVERSION */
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

static void bind_ev_next(uhci_rdata_t *rd, udi_cb_t *gcb);

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhci_rdata_t *rd = gcb->context;
	unsigned i;

	new_cb->context = rd;
	for (i = 0; i < UHCI_NEV; i++)
		if (rd->ev_cb[i] == NULL) {
			rd->ev_cb[i] = UDI_MCB(new_cb, udi_usbhc_event_cb_t);
			rd->ev_busy[i] = FALSE;
			break;
		}
	bind_ev_next(rd, gcb);
}

/* allocate the event cbs still missing, then (re)start and bind_ack */
static void
bind_ev_next(uhci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < UHCI_NEV; i++)
		if (rd->ev_cb[i] == NULL) {
			udi_cb_alloc(bind_ev_got, gcb, UHCI_CB_EVENT,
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
uhci_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	uhci_rdata_t *rd = gcb->context;

	if (cb->meta_version != UDI_USBHC_VERSION_CURRENT) {
		udi_debug_printf("uhci: udi_usbhc 0x%x client refused (0x%x)\n",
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
unbind_continue(uhci_rdata_t *rd)
{
	udi_usbhc_bind_cb_t *cb = rd->unbind_cb;
	udi_usbhc_ep_cb_t *ecb;
	unsigned i;

	if (cb == NULL || rd->hc_running || rd->stopping ||
	    rd->cop == C_STOP)
		return;
	for (i = 0; i < UHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL)
			return;			/* a copy is still in flight */
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING)
			return;			/* ring being allocated */
	q_flush(rd);
	for (i = 0; i < UHCI_NEP; i++) {
		iso_free(rd, &rd->ep[i]);
		ecb = rd->ep[i].ep_cb;
		rd->ep[i].ep_cb = NULL;
		rd->ep[i].state = EP_FREE;
		if (ecb != NULL) {
			udi_usbhc_ep_ack(ecb, UDI_OK);
		}
	}
	for (i = 0; i < UHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	rd->unbind_cb = NULL;
	udi_usbhc_unbind_ack(cb);
}

static void
uhci_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_usbhc_port_cb_t *pcb;
	udi_ubit8_t i;

	rd->bound = FALSE;
	rd->unbind_cb = cb;
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN) {
			rd->ep[i].state = EP_CLOSING;
			if (rd->ep[i].type != UDI_USB_EP_ISOC)
				qh_unlink(rd, i);
			(void)ep_abort_all(rd, i, UDI_USB_ABORTED);
		}
	while (rd->pq_n > 0) {
		pcb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % UHCI_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, UDI_STAT_ABORTED);
	}
	rd->want_stop = TRUE;
	ctrl_sched(rd);
	unbind_continue(rd);
}

static void
uhci_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->port < 1 || cb->port > UHCI_NPORT) {
		cb->status = cb->change = 0;
		udi_usbhc_port_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->pq_n == UHCI_NPORTQ || rd->unbind_cb != NULL) {
		ps_map(rd->portsc[cb->port - 1], cb);
		udi_usbhc_port_ack(cb, rd->unbind_cb != NULL
				   ? UDI_STAT_TERMINATED
				   : UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->portq[(rd->pq_head + rd->pq_n) % UHCI_NPORTQ] = cb;
	rd->pq_n++;
	ctrl_sched(rd);
}

static udi_status_t
ep_open(uhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	uhci_ep_t *ep;
	udi_ubit8_t cls, i;
	int s;

	switch (cb->ep_type) {
	case UDI_USB_EP_CONTROL:
		cls = cb->speed == UDI_USB_SPEED_LOW ? SK_LSCTL : SK_FSCTL;
		break;
	case UDI_USB_EP_BULK:
		cls = SK_BULK;
		break;
	case UDI_USB_EP_INTR:
		cls = SK_INTR;
		break;
	default:			/* isochronous: not yet */
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (cb->speed > UDI_USB_SPEED_FULL || cb->max_packet == 0 ||
	    cb->max_packet > 64 || cb->dev_addr > 127 ||
	    (cb->speed == UDI_USB_SPEED_LOW && cb->max_packet > 8)) {
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->dead || !rd->hc_running) {
		return UDI_STAT_HW_PROBLEM;
	}
	for (i = 0; i < UHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == UHCI_NEP ||
	    (s = map_alloc(rd->dmap, UHCI_NDESC_PAGES, UHCI_SLOTS_PER_PAGE,
			   1)) < 0) {
		return UDI_STAT_RESOURCE_UNAVAIL;
	}
	ep = &rd->ep[i];
	ep->state = EP_OPEN;
	ep->cid = cb->ep_handle;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = cb->ep_type;
	ep->speed = cb->speed;
	ep->cls = cls;
	ep->mps = cb->max_packet;
	ep->toggle = 0;
	ep->qhead = ep->qtail = UHCI_NONE;
	ep->quiet = FALSE;
	ep->ep_cb = NULL;
	ep->qh = (udi_ubit16_t)s;
	qh_link(rd, i);
	DPRINTF(("uhci: open ep %d.%d type %d mps %d -> 0x%x\n",
		 (int)ep->addr, (int)ep->epn, (int)ep->type, (int)ep->mps,
		 (unsigned)cb->ep_handle));
	return UDI_OK;
}

static void
uhci_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	uhci_ep_t *ep;
	udi_ubit8_t ei;

	if (cb->op == UDI_USBHC_EP_OPEN) {
		if (!cid_free(rd, cb->ep_handle)) {
			udi_usbhc_ep_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		if (cb->ep_type == UDI_USB_EP_ISOC) {
			iso_open(rd, cb);	/* acks when allocated */
			return;
		}
		udi_usbhc_ep_ack(cb, ep_open(rd, cb));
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
	if (ep->type == UDI_USB_EP_ISOC) {
		iso_ep_req(rd, ei, cb);
		return;
	}
	switch (cb->op) {
	case UDI_USBHC_EP_RESET:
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
			qh_unlink(rd, ei);
		}
		/* every transfer is acked before the ep_cb */
		if (ep_abort_all(rd, ei, UDI_USB_ABORTED)) {
			ep->ep_cb = cb;		/* acked after the copy */
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE && ep->qhead == UHCI_NONE)
			ep->state = EP_FREE;
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
}

static void
uhci_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	uhci_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	uhci_xfer_t *x = NULL;
	udi_ubit8_t ei, xi = 0, res = UDI_USB_OK;
	udi_boolean_t ctl;

	cb->actual = 0;
	if (ep == NULL || !rd->bound)
		res = UDI_USB_ERROR;
	else if (rd->dead || !rd->hc_running)
		res = UDI_USB_ERROR;
	else if (ep->type == UDI_USB_EP_ISOC) {
		iso_xfer_req(rd, ep, cb);
		return;
	} else {
		ctl = ep->type == UDI_USB_EP_CONTROL;
		if (ctl && !(cb->flags & UDI_USBHC_XFER_SETUP))
			res = UDI_USB_ERROR;
		else if (cb->length > (ctl ? UHCI_MAX_CTRL : UHCI_MAX_XFER))
			res = UDI_USB_ERROR;	/* above the bind ack's limit */
		else if (!(ctl ? (cb->flags & UDI_USBHC_XFER_IN) : ep->in) &&
			 cb->length > 0 && (cb->data_buf == NULL ||
					    cb->data_buf->buf_size < cb->length))
			res = UDI_USB_ERROR;	/* OUT without the data */
	}
	if (res == UDI_USB_OK) {
		for (xi = 0; xi < UHCI_NXFER; xi++)
			if (rd->xf[xi].cb == NULL)
				break;
		if (xi == UHCI_NXFER)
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
	x->next = UHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->type == UDI_USB_EP_CONTROL
		? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
	x->phase = ep->type == UDI_USB_EP_CONTROL ? X_SETUP : X_DATA;
	if (cb->timeout_ms) {
		x->timed = TRUE;
		x->deadline = rd->now + 1 +
			(cb->timeout_ms + UHCI_TICK_MS - 1) / UHCI_TICK_MS;
	}
	if (ep->qtail != UHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	ep_kick(rd, ei);
}

static void
uhci_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	unsigned i;

	for (i = 0; i < UHCI_NEV; i++)
		if (rd->ev_cb[i] == cb)
			break;
	if (i == UHCI_NEV) {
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
uhci_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	uhci_xfer_t *x;

	if (cb->event == UDI_CHANNEL_OP_ABORTED &&
	    (x = xfer_of(rd, cb->params.orig_cb)) != NULL)
		xfer_abort(rd, x, UDI_USB_ABORTED);
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void
uhci_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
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
uhci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "usbhc_type");
		UDI_ATTR32_SET(a->attr_value, UDI_USBHC_UHCI);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "identifier", "uhci");
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UHCI_OPS_HC);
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

static void
uhci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_UNBIND && rd->dmgmt_cb == NULL &&
	    rd->detach_mgmt == NULL) {
		if (rd->bind_gcb == NULL) {	/* the bridge refused us */
			free_all(rd);
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		/* halted or not, this waits until the CTRL engine is idle:
		   no DMA into our pages after they are gone */
		rd->dmgmt_cb = cb;
		rd->want_init = FALSE;
		rd->want_stop = TRUE;
		ctrl_sched(rd);
		return;
	}
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_usbhc 0.91 "Power": no suspend yet, keep us running */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
uhci_final_cleanup_req(udi_mgmt_cb_t *cb)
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

/* The MA answers with UDI_DMGMT_UNBIND, which frees what there is. */
static void
bind_fail(uhci_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

/* allocate the endpoint and transfer tables, then bind to the bridge */
static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	uhci_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);

	if (mem != NULL) {
		if (rd->ep == NULL)
			rd->ep = mem;
		else
			rd->xf = mem;
	}
	if (rd->ep == NULL)
		udi_mem_alloc(tables_alloc, gcb, UHCI_NEP * sizeof (uhci_ep_t),
			      0);
	else if (rd->xf == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      UHCI_NXFER * sizeof (uhci_xfer_t), 0);
	else
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
}

static void
uhci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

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
uhci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, UHCI_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == ENG_CTRL) {
		rd->eng.gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, UHCI_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	uhci_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	uhci_rdata_t *rd = gcb->context;

	rd->eng.mem = mem;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_4, 0, UHCI_IO_SIZE,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	uhci_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* frame list */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->io = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_4, 0, UHCI_IO_SIZE,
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
	uhci_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, UHCI_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	uhci_rdata_t *rd = gcb->context;
	uhci_page_t *g = &rd->pg[rd->init_i];

	(void)gap; (void)must_swap;
	g->va = mem;			/* free_all's, whatever it is */
	g->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < UHCI_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr &
	     (UHCI_FRAMELIST_ALIGN - 1)) != 0) {
		udi_debug_printf("uhci: DMA page %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < UHCI_NPAGE) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, UHCI_PAGE, 0);
		return;
	}
	/* controller bring-up on the CTRL engine; continues below */
	rd->init_for_bind = FALSE;
	rd->want_init = TRUE;
	ctrl_sched(rd);
}

static void
attach_continue(uhci_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, UHCI_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	uhci_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, UHCI_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhci_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
uhci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still finds every completion: run polled */
		udi_debug_printf("uhci: no interrupt (%d), polling\n", (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_on = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, UHCI_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhci_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < UHCI_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, UHCI_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	t.seconds = UHCI_TICK_MS / 1000;
	t.nanoseconds = (UHCI_TICK_MS % 1000) * 1000000UL;
	rd->ticking = TRUE;
	udi_timer_start_repeating(uhci_tick, rd->tick_gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

/*
 * UNBIND, the controller halted and the CTRL engine idle: end the tick,
 * detach the interrupt, unbind from the bridge, free everything, ack.
 * Without the detach the bridge mapper keeps running isr_list for every
 * interrupt on a line that others share, with a handle that is freed with
 * this region.  As drivers/udi_em.
 */
static void
unbind_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
unbind_finish(uhci_rdata_t *rd, udi_mgmt_cb_t *m)
{
	/* the repeating tick must not outlive the region */
	if (rd->ticking)
		udi_timer_cancel(rd->tick_gcb);
	rd->ticking = FALSE;
	rd->detach_mgmt = m;
	if (rd->intr_on)
		udi_cb_alloc(unbind_detach, rd->bind_gcb, UHCI_CB_INTR_DETACH,
			     rd->bind_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

static void
uhci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_on = FALSE;	/* the event cbs came back with the detach */
	udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

/* What the bind got as far as allocating. */
static void
free_all(uhci_rdata_t *rd)
{
	unsigned i;

	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	/* left over if the child's bind failed */
	for (i = 0; i < UHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	for (i = 0; i < UHCI_NPAGE; i++)
		if (rd->pg[i].va != NULL) {
			udi_dma_free(rd->pg[i].dmah);
			rd->pg[i].va = NULL;
		}
	if (!UDI_HANDLE_IS_NULL(rd->constraints, udi_dma_constraints_t))
		udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	if (!UDI_HANDLE_IS_NULL(rd->io, udi_pio_handle_t))
		udi_pio_unmap(rd->io);
	if (!UDI_HANDLE_IS_NULL(rd->isr, udi_pio_handle_t))
		udi_pio_unmap(rd->isr);
	if (!UDI_HANDLE_IS_NULL(rd->cfg, udi_pio_handle_t))
		udi_pio_unmap(rd->cfg);
	rd->io = rd->isr = rd->cfg = UDI_NULL_PIO_HANDLE;
	/* (udi_mem_free and udi_cb_free ignore NULL) */
	udi_mem_free(rd->eng.mem);
	rd->eng.mem = NULL;
	udi_cb_free(rd->eng.gcb);
	rd->eng.gcb = NULL;		/* ctrl_sched: nothing runs now */
	udi_cb_free(rd->tick_gcb);
	rd->tick_gcb = NULL;
	udi_mem_free(rd->ep);
	udi_mem_free(rd->xf);
	rd->ep = NULL;
	rd->xf = NULL;
}

static void
uhci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	uhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->detach_mgmt;

	rd->detach_mgmt = NULL;
	rd->bind_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	free_all(rd);
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t uhci_mgmt_ops = {
	uhci_usage_ind,
	uhci_enumerate_req,
	uhci_devmgmt_req,
	uhci_final_cleanup_req
};
static udi_bus_device_ops_t uhci_bus_dev_ops = {
	uhci_bus_channel_event_ind,
	uhci_bus_bind_ack,
	uhci_bus_unbind_ack,
	uhci_intr_attach_ack,
	uhci_intr_detach_ack
};
static udi_intr_handler_ops_t uhci_intr_ops = {
	uhci_intr_channel_event_ind,
	uhci_intr_event_ind
};
static udi_usbhc_provider_ops_t uhci_hc_ops = {
	uhci_hc_channel_event_ind,
	uhci_hc_bind_req,
	uhci_hc_unbind_req,
	uhci_hc_port_req,
	uhci_hc_ep_req,
	uhci_hc_xfer_req,
	uhci_hc_event_res
};

static udi_ubit8_t uhci_flags_8[8] = { 0 };

static udi_primary_init_t uhci_primary_init = {
	&uhci_mgmt_ops,
	uhci_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (uhci_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t uhci_ops_init_list[] = {
	{ UHCI_OPS_DEV, UHCI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uhci_bus_dev_ops, uhci_flags_8 },
	{ UHCI_OPS_HC, UHCI_META_HC, UDI_USBHC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uhci_hc_ops, uhci_flags_8 },
	{ UHCI_OPS_IRQ, UHCI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uhci_intr_ops, uhci_flags_8 },
	{ 0 }
};

static udi_cb_init_t uhci_cb_init_list[] = {
	{ UHCI_CB_BUS_BIND, UHCI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ UHCI_CB_INTR, UHCI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ UHCI_CB_INTR_EVENT, UHCI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ UHCI_CB_EVENT, UHCI_META_HC, UDI_USBHC_EVENT_CB_NUM, 0, 0, NULL },
	{ UHCI_CB_INTR_DETACH, UHCI_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0,
	  0, NULL },
	{ 0 }
};

static udi_gcb_init_t uhci_gcb_init_list[] = {
	{ UHCI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&uhci_primary_init,
	NULL,			/* secondary regions */
	uhci_ops_init_list,
	uhci_cb_init_list,
	uhci_gcb_init_list,
	NULL			/* cb_select_list */
};
