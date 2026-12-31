/*
 * drivers/udi_dwc2/dwc2.c -- UDI 1.01 driver for the Synopsys DesignWare
 * Hi-Speed USB 2.0 On-The-Go controller ("DWC2", "dwc_otg") in host mode:
 * the only USB of the Raspberry Pi 1 (BCM2835, "brcm,bcm2835-usb"), also
 * on the RK3328 and many other SoCs ("snps,dwc2").  Provider of the
 * udi_usbhc metalanguage; udi_usbd binds to it as its child.  Strict ISO
 * C90, one region.
 *
 * Provenance (PROVENANCE.md): the register definitions are OpenBSD's
 * sys/dev/usb/dwc2/dwc2_hw.h (Synopsys, dual BSD-3-clause / GPL-2; used
 * here under the BSD terms), unchanged.  The host-channel programming and
 * the channel-halt decision table (dwc2_hc_init, dwc2_hc_start_transfer,
 * dwc2_hc_chhltd_intr_dma: which HCINT cause wins, how many bytes and
 * packets a halted channel moved, XactErr retries, split start/complete
 * sequencing, odd/even frame for periodic transfers) are ported from
 * OpenBSD's dwc2_hcd.c / dwc2_hcdintr.c (same dual licence) into UDI's
 * asynchronous model; the UDI skeleton (register-script engine, bind,
 * bounce pages, the udi_usbhc provider side) is this tree's udi_xhci /
 * udi_uhci (BSD-3).  No Linux code.
 *
 * Model:
 *   - Buffer DMA mode only (GHWCFG2 OTG_ARCH "internal DMA"; slave and
 *     descriptor DMA are not supported).  Each host channel owns one 4 KiB
 *     bounce page (the original host's DMA objects are one page); a stage moves at most a
 *     page per channel run, a split transfer one packet per run.
 *   - One root port (HPRT0).  Port change bits are latched in software
 *     and cleared in the controller at once, so PRTINT never stays
 *     asserted; udi_usbd's CLEAR_CHANGE clears the latch.
 *   - Interrupts: the preprocessing list claims (GINTSTS & GINTMSK) != 0
 *     and clears GINTMSK; the region reads GINTSTS, HPRT0,
 *     HAINT, then HCINT/HCTSIZ of each channel HAINT names (HCINT cleared
 *     by writing back what was read), decides, and the last register
 *     script of every service pass programs channels, halts channels and
 *     restores GINTMSK.  A 2 ms tick drives periodic polling,
 *     timeouts and (every 100 ms) a safety scan.
 *   - Control: SETUP, DATA (in page-sized runs), STATUS stages, each a
 *     channel run.  Bulk/interrupt: data toggles kept per endpoint from
 *     the packets each run moved.  Interrupt endpoints: one run per
 *     service interval; a NAK (or an incomplete periodic transaction)
 *     gives the channel back until the next interval.  Bulk/control NAKs
 *     are retried by the core itself (DMA mode).
 *   - Split transactions (a LS/FS device behind a high-speed hub: the Pi
 *     1 Model B/B+ keyboard behind the LAN951x hub): SSPLIT, then CSPLIT
 *     until data, NYET retried (3 NYETs on a periodic endpoint restart the
 *     split next interval), NAK restarts the SSPLIT (later), one packet a
 *     run, XactPos "all".  There is no microframe budget/scheduler: an
 *     interrupt split is started in the next (micro)frame and its CSPLIT
 *     in the one after (QEMU does not emulate split transactions).
 *   - Errors: STALL, babble, AHB error end the transfer; XactErr is
 *     retried twice (three tries, as the core counts); aborts, timeouts and
 *     closes halt the channel (ChDis) and finish when ChHltd comes.
 *   - Not done: isochronous endpoints (EP_OPEN refuses them), high-
 *     bandwidth HS interrupt endpoints (Mult > 1), PING protocol control,
 *     suspend/resume, OTG/device mode, the BCM2835 FIQ, power domains (the
 *     firmware leaves the Pi's USB powered: tier-1 resources).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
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

#include "dwc2_hw.h"

#ifdef DWC2_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

/* ---- configuration ----------------------------------------------------- */

#define DW_META_BUS		1
#define DW_META_HC		2

#define DW_OPS_DEV		1
#define DW_OPS_HC		2
#define DW_OPS_IRQ		3

#define DW_CB_BUS_BIND		1
#define DW_CB_INTR		2
#define DW_CB_INTR_EVENT	3
#define DW_CB_EVENT		4
#define DW_CB_GCB		5
#define DW_CB_DETACH		6

#define DW_REGSET		UDI_PCI_BAR_0	/* platform: reg[0] */
#define DW_REG_SIZE		0x1000	/* core + host + PCGCTL; no FIFOs */

#define DW_PAGE			4096u
#define DW_MAXCH		16	/* host channels we use, at most */
#define DW_NEP			32
#define DW_NXFER		48
/* udi_usbhc limits stated in the bind ack: transfers
   are cut into packets, so these are policy, not hardware limits */
#define DW_MAX_XFER		0x100000UL	/* 1 MiB */
#define DW_MAX_CTRL		0xFFFFU		/* any wLength */
#define DW_NPORTQ		4
#define DW_NONE			0xFF
#define DW_NUM_INTR_EVENT_CBS	4

#define DW_TICK_MS		2
#define DW_SCAN_MS		100	/* safety scan without interrupts */
#define DW_RESET_MS		1000	/* core soft reset budget */
#define DW_HOSTMODE_MS		100	/* force host mode to take effect */
#define DW_PORT_RESET_MS	60	/* USB 2.0 7.1.7.5: >= 50 ms */
#define DW_PORT_RECOVERY_MS	20
#define DW_XACT_TRIES		3
#define DW_NYET_MAX		3

/* GAHBCFG: buffer DMA, INCR4 bursts (the bcm2835 value of the BSDs) */
#define DW_AHBCFG		(GAHBCFG_DMA_EN | \
				 (GAHBCFG_HBSTLEN_INCR4 << \
				  GAHBCFG_HBSTLEN_SHIFT))
/* the interrupts we take */
#define DW_GINTMSK		(GINTSTS_PRTINT | GINTSTS_HCHINT | \
				 GINTSTS_DISCONNINT)
/* HPRT0 bits a read-modify-write must not write back as read */
#define DW_HPRT_W1C		(HPRT0_ENA | HPRT0_CONNDET | HPRT0_ENACHG | \
				 HPRT0_OVRCURRCHG)

/* ---- the register-script interpreter (udi_atl1e's, as in udi_xhci) ----- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8
#define OP_RCLR		9	/* entry.a = [off]; [off] = entry.a (W1C) */
#define OP_ENCH		10	/* [off] = a | (ODDFRM if HFNUM is even) */
#define OP_HALT		11	/* if [off] has ChEna: [off] |= ChEna|ChDis */

#define VM_HDR		16
#define VM_MAXENT	200
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	200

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
 * R0 op, R1 register offset, R2 a, R3 b, R4/R5 scratch.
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
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(30),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(31),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(33),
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
	LABEL(30),				/* RCLR: read, write back */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(31),				/* ENCH: odd/even frame */
	IMM(R4, HFNUM), IMM(R5, 0),
	{ UDI_PIO_IN_IND + R5, B4, R4 },
	{ UDI_PIO_AND_IMM + R5, B4, 1 },
	SKIPZ(R5), BR(32),			/* odd now: next is even */
	IMM(R5, 0x2000), { UDI_PIO_SHIFT_LEFT + R5, B4, 16 },	/* ODDFRM */
	{ UDI_PIO_OR + R2, B4, R5 },
	LABEL(32),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(33),				/* HALT: only if enabled */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	MOV(R5, R4), { UDI_PIO_SHIFT_RIGHT + R5, B4, 31 },
	SKIPNZ(R5), BR(8),
	IMM(R5, 0xC000), { UDI_PIO_SHIFT_LEFT + R5, B4, 16 },	/* ChEna|ChDis */
	{ UDI_PIO_OR + R4, B4, R5 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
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
 * Interrupt preprocessing.  Label 0 arms.  Labels 1-3: GINTSTS all ones
 * (device gone) or (GINTSTS & GINTMSK) == 0 is UNCLAIMED; else GINTMSK
 * is cleared (the level drops; the region unmasks again at the end of its
 * service pass) and the event is delivered.  GINTMSK, not GAHBCFG's
 * GlblIntrEn: QEMU 8.2's DWC2 re-evaluates its IRQ line when GINTMSK is
 * written but not when GlblIntrEn is turned off.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R1, GINTSTS), IMM(R0, 0),
	{ UDI_PIO_IN_IND + R0, B4, R1 },
	MOV(R2, R0), ADDI(R2, 1),
	SKIPNZ(R2), BR(9),				/* ~0: gone */
	IMM(R1, GINTMSK), IMM(R3, 0),
	{ UDI_PIO_IN_IND + R3, B4, R1 },
	{ UDI_PIO_AND + R0, B4, R3 },
	SKIPNZ(R0), BR(9),				/* not ours */
	IMM(R1, GINTMSK), IMM(R3, 0),
	{ UDI_PIO_OUT_IND + R3, B4, R1 },		/* all masked */
	IMM(R0, 1),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

struct dw_rdata;
typedef void dw_done_t(struct dw_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;
	udi_ubit16_t	n;
	udi_boolean_t	busy;
	udi_pio_handle_t pio;
	udi_ubit32_t	poll_ms;
	dw_done_t	*done;
} dw_eng_t;

/* endpoint states */
#define EP_FREE		0
#define EP_OPEN		1
#define EP_CLOSING	2

typedef struct {
	udi_ubit8_t	state;
	udi_ubit32_t	cid;		/* the client's ep_handle (X4) */
	udi_ubit8_t	addr, epn, in, type, speed;
	udi_ubit8_t	tt_hub, tt_port;
	udi_ubit8_t	toggle;		/* next DATA0/1 (bulk, interrupt) */
	udi_ubit8_t	chan;		/* channel while a stage runs */
	udi_ubit8_t	qhead, qtail;	/* transfers */
	udi_boolean_t	waiting;	/* periodic: until .due */
	udi_boolean_t	aborting;	/* ep_abort_all running: no sched */
	udi_ubit16_t	mps;
	udi_ubit16_t	ival_ms;	/* interrupt: service interval */
	udi_ubit32_t	due;		/* rd->now_ms */
	udi_usbhc_ep_cb_t *ep_cb;	/* ABORT/CLOSE waiting */
} dw_ep_t;

/* control phases */
#define X_SETUP		0
#define X_DATA		1
#define X_STATUS	2

typedef struct {
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t	ep, next, phase;
	udi_boolean_t	in;		/* data stage direction */
	udi_boolean_t	timed;
	udi_ubit8_t	short_res;	/* control: SHORT after the status */
	udi_ubit32_t	done;		/* data bytes moved */
	udi_ubit32_t	deadline;	/* rd->now_ms */
} dw_xfer_t;

/* channel states */
#define CH_FREE		0
#define CH_PREP		1	/* OUT data being synced */
#define CH_PROGRAM	2	/* to be written by the next script */
#define CH_RUN		3	/* enabled in the controller */
#define CH_HALTING	4	/* ChDis written */
#define CH_POST		5	/* halted: data being synced/copied out */

/* outcomes of a halted run */
#define O_RUN_DONE	0
#define O_RETRY_NOW	1
#define O_RETRY_LATER	2
#define O_CSPLIT	3
#define O_FAIL		4

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	ep, xi;
	udi_ubit8_t	in, pid;
	udi_ubit8_t	split;		/* 0, 1 start, 2 complete */
	udi_ubit8_t	errs, nyets;
	udi_ubit8_t	kill;		/* 0, or the UDI_USB_* to end with */
	udi_ubit8_t	outcome, res;	/* after a halt */
	udi_boolean_t	halt_wanted;
	udi_ubit32_t	halt_at;	/* rd->now_ms when ChDis went out */
	udi_ubit16_t	pkts;		/* programmed */
	udi_ubit32_t	len;		/* programmed (IN: rounded up) */
	udi_ubit32_t	want;		/* bytes the stage wants this run */
	udi_ubit32_t	moved;		/* bytes this run moved */
	udi_ubit32_t	hcchar, hcsplt, hctsiz;
	udi_cb_t	*gcb;		/* syncs and copies */
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} dw_chan_t;

/* engine jobs */
#define J_NONE		0
#define J_PROBE		1
#define J_INIT		2
#define J_STOP		3
#define J_PORT		4
#define J_SVC_A		5	/* GINTSTS, HPRT0, HAINT */
#define J_SVC_B		6	/* HCINT, HCTSIZ of halted channels */
#define J_SVC_C		7	/* program, halt, clear, re-enable */

typedef struct dw_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* the parent bind channel event */
	udi_cb_t	*bind_gcb;	/* the bus bind cb, kept */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_pio_handle_t mmio, isr;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_spawned;
	udi_channel_t	hc_ch;
	dw_eng_t	eng;
	udi_cb_t	*tick_gcb;
	udi_ubit8_t	job;
	udi_ubit8_t	init_i;
	udi_ubit8_t	nch;
	udi_ubit8_t	n_intr_event_cb;
	udi_boolean_t	attached;	/* bus bound, tables live */
	udi_boolean_t	hc_running;
	udi_boolean_t	dead;
	udi_boolean_t	bound;		/* udi_usbd bound */
	udi_boolean_t	have_intr;
	udi_boolean_t	want_scan, want_c, want_stop;
	udi_boolean_t	hs_phy;
	udi_boolean_t	deferring;	/* results being processed: no job */
	udi_ubit8_t	rr;		/* scheduling round robin */
	udi_ubit16_t	e_r[8];		/* read entries of the current job */
	udi_ubit32_t	snpsid, hwcfg2, hwcfg3, hwcfg4, gusbcfg;
	udi_ubit32_t	gintsts, haint, hprt;
	udi_ubit32_t	now_ms, last_scan;
	udi_ubit32_t	pchange;	/* latched port changes (PS_*) */
	udi_ubit32_t	hprt_clear;	/* W1C bits to clear in HPRT0 */
	udi_ubit32_t	gints_clear;
	udi_ubit32_t	to_park;	/* channels halted early */
	/* root port requests */
	udi_usbhc_port_cb_t *portq[DW_NPORTQ];
	udi_ubit8_t	pq_head, pq_n;
	udi_usbhc_port_cb_t *port_cb;	/* running */
	udi_boolean_t	port_reset_done;
	/* udi_usbhc */
	udi_usbhc_bind_cb_t *bind_cb, *unbind_cb;
	udi_usbhc_event_cb_t *ev_cb;
	udi_boolean_t	ev_busy;
	udi_mgmt_cb_t	*dmgmt_cb;
	udi_ubit8_t	td;		/* teardown step */
	dw_ep_t		*ep;
	dw_xfer_t	*xf;
	dw_chan_t	ch[DW_MAXCH];
} dw_rdata_t;

/* teardown steps */
#define TD_NONE		0
#define TD_STOP		1
#define TD_DETACH	2
#define TD_UNBIND	3
#define TD_FREE		4

static void eng_next(dw_rdata_t *rd);
static void svc_kick(dw_rdata_t *rd);
static void sched(dw_rdata_t *rd);
static void chan_decide(dw_rdata_t *rd, udi_ubit8_t ci);
static void ep_maybe_idle(dw_rdata_t *rd, udi_ubit8_t ei);
static void unbind_continue(dw_rdata_t *rd);
static void td_step(dw_rdata_t *rd);
static void port_events(dw_rdata_t *rd);

/* ---- script building and running ---------------------------------------- */

static void
s_begin(dw_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(dw_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define RCLR(e, o)	s_op((e), OP_RCLR, (o), 0, 0)
#define ENCH(e, o, v)	s_op((e), OP_ENCH, (o), (v), 0)
#define HALT(e, o)	s_op((e), OP_HALT, (o), 0, 0)

static udi_ubit32_t
s_val(dw_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	dw_rdata_t *rd = gcb->context;

	udi_pio_trans(eng_trans_done, gcb, rd->eng.pio, 0, NULL, rd->eng.mem);
}

static void
eng_wait(dw_eng_t *e, udi_ubit32_t ms)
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
	dw_rdata_t *rd = gcb->context;
	dw_eng_t *e = &rd->eng;
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (e->poll_ms > 0) {
			e->poll_ms--;
			e->mem[0] -= 16;		/* re-run that poll */
			eng_wait(e, 1);
			return;
		}
		pc = e->mem[0];			/* past the poll's entry */
		udi_debug_printf("dwc2: register 0x%x never became ready\n",
				 (unsigned)e->mem[pc / 4 - 3]);
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("dwc2: register script failed (%d) at entry "
				 "%d\n", (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

static void
eng_run(dw_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	dw_done_t *done)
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

/* ---- little helpers ------------------------------------------------------ */

/* the bind ack's description of this HC (udi_usbhc 0.91) */
static void
bind_fill(udi_usbhc_bind_cb_t *cb)
{
	cb->meta_version = UDI_USBHC_VERSION_CURRENT;
	cb->max_req = DW_NXFER;
	cb->n_ind = 1;			/* the port event */
	cb->instance_flags = 0;
	cb->hc_type = UDI_USBHC_DWC2;
	cb->n_ports = 1;
	cb->speeds = (1U << UDI_USB_SPEED_LOW) | (1U << UDI_USB_SPEED_FULL) |
		     (1U << UDI_USB_SPEED_HIGH);
	cb->hc_flags = 0;
	cb->max_xfer = DW_MAX_XFER;
	cb->max_ctrl = DW_MAX_CTRL;
	cb->max_isoc_pkts = 0;		/* no isochronous transfers */
	cb->hci_version = 0;		/* GSNPSID is not an HCI version */
	cb->max_devices = 127;
	cb->reserved = 0;
}

static dw_ep_t *
ep_of_handle(dw_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	for (i = 0; rd->ep != NULL && h != 0 && i < DW_NEP; i++)
		if (rd->ep[i].state == EP_OPEN && rd->ep[i].cid == h)
			return &rd->ep[i];
	return NULL;
}

/* an EP_OPEN's client-chosen handle is usable: non-zero, not in use */
static udi_boolean_t
cid_free(dw_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	if (h == 0 || rd->ep == NULL)
		return h != 0;
	for (i = 0; i < DW_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].cid == h)
			return FALSE;
	return TRUE;
}

static udi_boolean_t
periodic(dw_ep_t *ep)
{
	return ep->type == UDI_USB_EP_INTR;
}

static udi_boolean_t
time_reached(dw_rdata_t *rd, udi_ubit32_t t)
{
	return (udi_sbit32_t)(rd->now_ms - t) >= 0;
}

/* the 8 udi_usbhc speed bits of a port */
static void
ps_map(dw_rdata_t *rd, udi_ubit32_t x, udi_usbhc_port_cb_t *cb)
{
	udi_ubit32_t s = 0;

	if (x & HPRT0_CONNSTS) {
		s |= UDI_USBHC_PS_CONNECT;
		switch ((x & HPRT0_SPD_MASK) >> HPRT0_SPD_SHIFT) {
		case HPRT0_SPD_LOW_SPEED:
			s |= UDI_USBHC_PS_LOW_SPEED;
			break;
		case HPRT0_SPD_HIGH_SPEED:
			if (x & HPRT0_ENA)
				s |= UDI_USBHC_PS_HIGH_SPEED;
			break;
		default:
			break;
		}
	}
	if (x & HPRT0_ENA)
		s |= UDI_USBHC_PS_ENABLE;
	if (x & HPRT0_SUSP)
		s |= UDI_USBHC_PS_SUSPEND;
	if (x & HPRT0_OVRCURRACT)
		s |= UDI_USBHC_PS_OVERCURRENT;
	if (x & HPRT0_RST)
		s |= UDI_USBHC_PS_RESET;
	if (x & HPRT0_PWR)
		s |= UDI_USBHC_PS_POWER;
	cb->status = s;
	cb->change = rd->pchange;
	cb->speed = (s & UDI_USBHC_PS_LOW_SPEED) ? UDI_USB_SPEED_LOW :
		(s & UDI_USBHC_PS_HIGH_SPEED) ? UDI_USB_SPEED_HIGH :
		UDI_USB_SPEED_FULL;
	cb->link_state = !(x & HPRT0_ENA) ? UDI_USBHC_LINK_DISABLED :
		(x & HPRT0_SUSP) ? UDI_USBHC_LINK_U3 : UDI_USBHC_LINK_U0;
	cb->proto = 2;
}

/* latch the change bits of an HPRT0 value; they are cleared in the C job */
static void
port_latch(dw_rdata_t *rd, udi_ubit32_t x)
{
	if (x == 0xFFFFFFFFUL)
		return;
	/* a change bit still waiting for its clear was latched already
	 * (and may have been consumed, as the reset's own ENACHG is) */
	x &= ~rd->hprt_clear;
	if (x & HPRT0_CONNDET)
		rd->pchange |= UDI_USBHC_PS_CONNECT;
	if (x & HPRT0_ENACHG)
		rd->pchange |= UDI_USBHC_PS_ENABLE;
	if (x & HPRT0_OVRCURRCHG)
		rd->pchange |= UDI_USBHC_PS_OVERCURRENT;
	rd->hprt_clear |= x & (HPRT0_CONNDET | HPRT0_ENACHG |
			       HPRT0_OVRCURRCHG);
	rd->hprt = x & ~(udi_ubit32_t)(HPRT0_CONNDET | HPRT0_ENACHG |
				       HPRT0_OVRCURRCHG);
	if (rd->hprt_clear)
		rd->want_c = TRUE;
}

/* ---- transfers: queue, completion ------------------------------------- */

static void
xq_remove(dw_rdata_t *rd, dw_ep_t *ep, udi_ubit8_t xi)
{
	udi_ubit8_t *pp = &ep->qhead, prev = DW_NONE;

	while (*pp != DW_NONE && *pp != xi) {
		prev = *pp;
		pp = &rd->xf[*pp].next;
	}
	if (*pp == DW_NONE)
		return;
	*pp = rd->xf[xi].next;
	if (ep->qtail == xi)
		ep->qtail = prev;
}

/* ack transfer xi with result res; its channel (if any) is not touched */
static void
xfer_finish(dw_rdata_t *rd, udi_ubit8_t xi, udi_ubit8_t res)
{
	dw_xfer_t *x = &rd->xf[xi];
	dw_ep_t *ep = &rd->ep[x->ep];
	udi_usbhc_xfer_cb_t *cb = x->cb;

	xq_remove(rd, ep, xi);
	x->cb = NULL;
	cb->result = res;
	cb->actual = x->done;
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
}

/* give the channel back; the endpoint may start its next transfer */
static void
chan_release(dw_rdata_t *rd, udi_ubit8_t ci)
{
	dw_chan_t *c = &rd->ch[ci];

	if (c->ep != DW_NONE && rd->ep[c->ep].chan == ci)
		rd->ep[c->ep].chan = DW_NONE;
	c->state = CH_FREE;
	c->ep = c->xi = DW_NONE;
	c->kill = 0;
	c->halt_wanted = FALSE;
}

/*
 * End the transfer on channel ci with res: a running channel is halted
 * (the ack comes with ChHltd), a channel never written is released now;
 * one syncing or copying sees .kill when that finishes.
 */
static void
chan_kill(dw_rdata_t *rd, udi_ubit8_t ci, udi_ubit8_t res)
{
	dw_chan_t *c = &rd->ch[ci];
	udi_ubit8_t ei = c->ep;

	if (c->kill == 0)
		c->kill = res;
	if (c->state == CH_RUN) {
		c->halt_wanted = TRUE;
		rd->want_c = TRUE;
	} else if (c->state == CH_PROGRAM) {
		if (c->xi != DW_NONE && rd->xf[c->xi].cb != NULL)
			xfer_finish(rd, c->xi, c->kill);
		chan_release(rd, ci);
		ep_maybe_idle(rd, ei);
		sched(rd);
	}
	svc_kick(rd);
}

/*
 * End every transfer of an endpoint with res.  A transfer on a running
 * channel is killed (the channel is halted; it is acked when ChHltd
 * comes).  The queue is taken first: the acks may queue new transfers
 * (they stay), and nothing is scheduled on the endpoint meanwhile.
 * Returns TRUE if one is still on a channel.
 */
static udi_boolean_t
ep_abort_all(dw_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	dw_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t xi, busy_xi = DW_NONE, list[DW_NXFER];
	unsigned n = 0, k;

	ep->aborting = TRUE;
	if (ep->chan != DW_NONE)
		busy_xi = rd->ch[ep->chan].xi;
	for (xi = ep->qhead; xi != DW_NONE && n < DW_NXFER;
	     xi = rd->xf[xi].next)
		if (xi != busy_xi)
			list[n++] = xi;
	ep->waiting = FALSE;
	for (k = 0; k < n; k++)
		if (rd->xf[list[k]].cb != NULL && rd->xf[list[k]].ep == ei)
			xfer_finish(rd, list[k], res);
	if (ep->chan != DW_NONE)
		chan_kill(rd, ep->chan, res);
	ep->aborting = FALSE;
	svc_kick(rd);
	return ep->chan != DW_NONE;
}

/* an endpoint whose ABORT/CLOSE waited may now be acked */
static void
ep_maybe_idle(dw_rdata_t *rd, udi_ubit8_t ei)
{
	dw_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *ecb = ep->ep_cb;

	if (ecb == NULL || ep->chan != DW_NONE) {
		if (ep->chan == DW_NONE) {
			unbind_continue(rd);
			if (rd->td == TD_STOP)
				td_step(rd);
		}
		svc_kick(rd);
		return;
	}
	ep->ep_cb = NULL;
	if (ecb->op == UDI_USBHC_EP_CLOSE)
		ep->state = EP_FREE;
	udi_usbhc_ep_ack(ecb, UDI_OK);
	unbind_continue(rd);
	if (rd->td == TD_STOP)
		td_step(rd);
}

/* ---- channel programming ------------------------------------------------ */

static void chan_prep_synced(udi_cb_t *gcb);

/*
 * Set up the next run of the stage the endpoint's head transfer is in, on
 * channel ci (already assigned).  OUT data is copied into the bounce page
 * and synced; the channel then waits for the C job to write it.
 */
static void
chan_setup(dw_rdata_t *rd, udi_ubit8_t ci)
{
	dw_chan_t *c = &rd->ch[ci];
	dw_ep_t *ep = &rd->ep[c->ep];
	dw_xfer_t *x = &rd->xf[c->xi];
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit32_t want, pkts, len, cap, type;
	udi_ubit8_t pid, in;

	switch (x->phase) {
	case X_SETUP:
		in = FALSE;
		pid = TSIZ_SC_MC_PID_SETUP;
		want = 8;
		udi_memcpy(c->va, cb->setup, 8);
		break;
	case X_STATUS:
		in = cb->length == 0 ? TRUE : !x->in;
		pid = TSIZ_SC_MC_PID_DATA1;
		want = 0;
		break;
	default:
		in = x->in;
		pid = ep->toggle ? TSIZ_SC_MC_PID_DATA1 : TSIZ_SC_MC_PID_DATA0;
		want = cb->length - x->done;
		if (want > DW_PAGE)
			want = DW_PAGE;
		if ((ep->tt_hub != 0 || periodic(ep)) && want > ep->mps)
			want = ep->mps;		/* a split, or one packet per
						   interval */
		if (!in && want > 0)
			udi_buf_read(cb->data_buf, x->done, want, c->va);
		break;
	}
	pkts = want == 0 ? 1 : (want + ep->mps - 1) / ep->mps;
	len = want;
	if (in && want > 0) {
		/* IN: whole packets; never past the page */
		cap = DW_PAGE / ep->mps;
		if (pkts > cap) {
			pkts = cap;
			want = pkts * ep->mps;
		}
		len = pkts * ep->mps;
	}
	c->in = in;
	c->pid = pid;
	c->pkts = (udi_ubit16_t)pkts;
	c->len = len;
	c->want = want;
	c->moved = 0;
	c->res = UDI_USB_OK;
	type = ep->type == UDI_USB_EP_CONTROL ? 0 :
	       ep->type == UDI_USB_EP_BULK ? 2 : 3;
	c->hcchar = ((udi_ubit32_t)ep->mps << HCCHAR_MPS_SHIFT) |
		((udi_ubit32_t)ep->epn << HCCHAR_EPNUM_SHIFT) |
		(in ? HCCHAR_EPDIR : 0) |
		(ep->speed == UDI_USB_SPEED_LOW ? HCCHAR_LSPDDEV : 0) |
		(type << HCCHAR_EPTYPE_SHIFT) |
		(1UL << HCCHAR_MULTICNT_SHIFT) |
		((udi_ubit32_t)ep->addr << HCCHAR_DEVADDR_SHIFT) |
		HCCHAR_CHENA;
	c->hcsplt = 0;
	if (ep->tt_hub != 0) {
		if (c->split == 0)
			c->split = 1;
		c->hcsplt = HCSPLT_SPLTENA |
			((udi_ubit32_t)HCSPLT_XACTPOS_ALL <<
			 HCSPLT_XACTPOS_SHIFT) |
			((udi_ubit32_t)ep->tt_hub << HCSPLT_HUBADDR_SHIFT) |
			((udi_ubit32_t)ep->tt_port << HCSPLT_PRTADDR_SHIFT) |
			(c->split == 2 ? HCSPLT_COMPSPLT : 0);
	} else
		c->split = 0;
	c->hctsiz = (len << TSIZ_XFERSIZE_SHIFT) |
		(pkts << TSIZ_PKTCNT_SHIFT) |
		((udi_ubit32_t)pid << TSIZ_SC_MC_PID_SHIFT);
	c->state = CH_PREP;
	if (!in && want > 0)
		udi_dma_sync(chan_prep_synced, c->gcb, c->dmah, 0, want,
			     UDI_DMA_OUT);
	else if (x->phase == X_SETUP)
		udi_dma_sync(chan_prep_synced, c->gcb, c->dmah, 0, 8,
			     UDI_DMA_OUT);
	else
		chan_prep_synced(c->gcb);
}

static udi_ubit8_t
chan_of_gcb(dw_rdata_t *rd, udi_cb_t *gcb)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->nch; i++)
		if (rd->ch[i].gcb == gcb)
			return i;
	return DW_NONE;
}

static void
chan_prep_synced(udi_cb_t *gcb)
{
	dw_rdata_t *rd = gcb->context;
	udi_ubit8_t ci = chan_of_gcb(rd, gcb);
	dw_chan_t *c = &rd->ch[ci];

	if (c->kill) {
		/* aborted while syncing: never started */
		udi_ubit8_t ei = c->ep;

		if (c->xi != DW_NONE && rd->xf[c->xi].cb != NULL)
			xfer_finish(rd, c->xi, c->kill);
		chan_release(rd, ci);
		ep_maybe_idle(rd, ei);
		sched(rd);
		svc_kick(rd);
		return;
	}
	c->state = CH_PROGRAM;
	rd->want_c = TRUE;
	svc_kick(rd);
}

/*
 * Leave nothing to do in a channel halted before its transfer was done.
 * That means nothing to a real core.  QEMU 8.2 only reports the halt, goes
 * on with the transfer and its DMA from what the registers hold, and stops
 * with an assertion if the device goes away meanwhile.  An empty interrupt
 * transfer ends at its next attempt, whatever the device answers.
 */
static void
park(dw_eng_t *e, udi_ubit8_t ci)
{
	W32(e, HCTSIZ(ci), 0);
	RMW(e, HCCHAR(ci), ~(udi_ubit32_t)(HCCHAR_CHENA | HCCHAR_CHDIS |
	    HCCHAR_EPTYPE_MASK), 3UL << HCCHAR_EPTYPE_SHIFT);
}

/* the C job's part for a channel to start */
static void
chan_write(dw_rdata_t *rd, udi_ubit8_t ci)
{
	dw_eng_t *e = &rd->eng;
	dw_chan_t *c = &rd->ch[ci];
	dw_ep_t *ep = &rd->ep[c->ep];

	W32(e, HCINT(ci), 0xFFFFFFFFUL);
	W32(e, HCINTMSK(ci), HCINTMSK_CHHLTD | HCINTMSK_AHBERR);
	W32(e, HCSPLT(ci), c->hcsplt);
	W32(e, HCTSIZ(ci), c->hctsiz);
	W32(e, HCDMA(ci), c->bus);
	/* periodic transfers run in the frame of their ODDFRM bit */
	if (periodic(ep) || c->split == 2)
		ENCH(e, HCCHAR(ci), c->hcchar);
	else
		W32(e, HCCHAR(ci), c->hcchar);
	c->state = CH_RUN;
}

/* ---- channel halt: what happened (dwc2_hc_chhltd_intr_dma) -------------- */

static void chan_post_synced(udi_cb_t *gcb);
static void chan_copied(udi_cb_t *gcb, udi_buf_t *new_buf);

static void
chan_halted(dw_rdata_t *rd, udi_ubit8_t ci, udi_ubit32_t hcint,
	    udi_ubit32_t hctsiz)
{
	dw_chan_t *c = &rd->ch[ci];
	dw_ep_t *ep = &rd->ep[c->ep];
	udi_ubit32_t left_len, left_pkts, pkts_done, bytes;

	if (hcint == 0xFFFFFFFFUL)
		hcint = HCINTMSK_CHHLTD | HCINTMSK_XACTERR;	/* gone */
	left_len = (hctsiz & TSIZ_XFERSIZE_MASK) >> TSIZ_XFERSIZE_SHIFT;
	left_pkts = (hctsiz & TSIZ_PKTCNT_MASK) >> TSIZ_PKTCNT_SHIFT;
	if (left_len > c->len)
		left_len = c->len;
	if (left_pkts > c->pkts)
		left_pkts = c->pkts;
	pkts_done = c->pkts - left_pkts;
	/* dwc2_get_actual_xfer_length */
	if (hcint & HCINTMSK_XFERCOMPL) {
		if (c->in) {
			bytes = c->len - left_len;
			if (bytes == 0 && pkts_done == 0)
				pkts_done = 1;		/* a zero-length packet */
		} else {
			bytes = c->want;
			pkts_done = c->pkts;
		}
	} else if (c->in)
		bytes = c->len - left_len;
	else
		bytes = pkts_done * ep->mps;
	if (bytes > c->want)
		bytes = c->want;
	if (c->split == 1)
		bytes = pkts_done = 0;	/* a start split moves no data */
	c->moved = bytes;
	c->outcome = O_FAIL;
	c->res = UDI_USB_ERROR;
	if (c->kill) {
		c->res = c->kill;
	} else if (hcint & HCINTMSK_XFERCOMPL) {
		c->outcome = O_RUN_DONE;
		c->res = UDI_USB_OK;
		c->errs = 0;
	} else if (hcint & HCINTMSK_STALL) {
		c->res = UDI_USB_STALL;
	} else if (hcint & (HCINTMSK_XACTERR | HCINTMSK_DATATGLERR)) {
		if (++c->errs < DW_XACT_TRIES) {
			c->outcome = O_RETRY_NOW;
			if (c->split)
				c->split = 1;	/* the split starts over */
		} else
			c->res = UDI_USB_TIMEOUT;
	} else if (hcint & HCINTMSK_BBLERR) {
		c->res = UDI_USB_BABBLE;
	} else if (hcint & HCINTMSK_AHBERR) {
		c->res = UDI_USB_DATABUF;
	} else if (hcint & HCINTMSK_FRMOVRUN) {
		c->outcome = periodic(ep) ? O_RETRY_LATER : O_RETRY_NOW;
		if (c->split)
			c->split = 1;
	} else if (hcint & HCINTMSK_NYET) {
		if (c->split == 2) {
			if (periodic(ep) && ++c->nyets > DW_NYET_MAX) {
				c->split = 1;
				c->outcome = O_RETRY_LATER;
			} else
				c->outcome = O_CSPLIT;
		} else
			c->outcome = O_RETRY_NOW;	/* HS OUT: rewind */
	} else if (hcint & HCINTMSK_NAK) {
		if (c->split)
			c->split = 1;
		c->outcome = periodic(ep) || c->split ? O_RETRY_LATER :
			     O_RETRY_NOW;
	} else if (hcint & HCINTMSK_ACK) {
		if (c->split == 1) {
			c->split = 2;
			c->nyets = 0;
			c->outcome = O_CSPLIT;
		} else
			c->outcome = O_RETRY_NOW;
	} else if (periodic(ep)) {
		/* halted in its frame with no other cause: incomplete */
		c->outcome = O_RETRY_LATER;
		if (c->split)
			c->split = 1;
	}
	if (c->outcome == O_RUN_DONE && c->split == 2)
		c->split = 1;		/* the next packet starts a split */
	/* the data toggle follows the packets that went through */
	if (ep->type != UDI_USB_EP_CONTROL ||
	    rd->xf[c->xi].phase == X_DATA)
		if (pkts_done & 1)
			ep->toggle ^= 1;
	if (c->res == UDI_USB_STALL)
		ep->toggle = 0;
	DPRINTF(("dwc2: ch%d halted hcint 0x%x tsiz 0x%x -> %d/%d bytes %d\n",
		 (int)ci, (unsigned)hcint, (unsigned)hctsiz, (int)c->outcome,
		 (int)c->res, (int)bytes));
	if (c->state == CH_HALTING)
		rd->to_park |= 1UL << ci;
	c->state = CH_POST;
	if (c->in && bytes > 0 && rd->xf[c->xi].phase == X_DATA)
		udi_dma_sync(chan_post_synced, c->gcb, c->dmah, 0, bytes,
			     UDI_DMA_IN);
	else
		chan_decide(rd, ci);
}

static void
chan_post_synced(udi_cb_t *gcb)
{
	dw_rdata_t *rd = gcb->context;
	udi_ubit8_t ci = chan_of_gcb(rd, gcb);
	dw_chan_t *c = &rd->ch[ci];
	dw_xfer_t *x = &rd->xf[c->xi];
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_size_t sz = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_size_t dl;

	/* the HC writes [done, done + moved) of the transfer's buffer */
	dl = x->done < sz ? sz - x->done : 0;
	if (dl > c->moved)
		dl = c->moved;
	udi_buf_write(chan_copied, gcb, c->va, c->moved, cb->data_buf,
		      x->done, dl, rd->buf_path);
}

static void
chan_copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	dw_rdata_t *rd = gcb->context;
	udi_ubit8_t ci = chan_of_gcb(rd, gcb);
	dw_chan_t *c = &rd->ch[ci];

	if (c->xi != DW_NONE && rd->xf[c->xi].cb != NULL)
		rd->xf[c->xi].cb->data_buf = new_buf;
	chan_decide(rd, ci);
}

/* act on a halted run (its IN data, if any, is in the transfer's buffer) */
static void
chan_decide(dw_rdata_t *rd, udi_ubit8_t ci)
{
	dw_chan_t *c = &rd->ch[ci];
	udi_ubit8_t ei = c->ep, xi = c->xi;
	dw_ep_t *ep = &rd->ep[ei];
	dw_xfer_t *x = &rd->xf[xi];
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_boolean_t last;

	if (x->phase == X_DATA)
		x->done += c->moved;
	if (c->kill && c->outcome != O_FAIL)
		c->outcome = O_FAIL, c->res = c->kill;
	switch (c->outcome) {
	case O_RUN_DONE:
		break;
	case O_CSPLIT:
	case O_RETRY_NOW:
		chan_setup(rd, ci);
		return;
	case O_RETRY_LATER:
		/* give the channel back until the next interval */
		ep->waiting = TRUE;
		ep->due = rd->now_ms + (periodic(ep) ? ep->ival_ms : 1);
		chan_release(rd, ci);
		ep_maybe_idle(rd, ei);
		sched(rd);
		return;
	default:
		if (cb != NULL)
			xfer_finish(rd, xi, c->res);
		chan_release(rd, ci);
		ep_maybe_idle(rd, ei);
		sched(rd);
		return;
	}
	/* a run completed */
	switch (x->phase) {
	case X_SETUP:
		x->phase = cb->length > 0 ? X_DATA : X_STATUS;
		ep->toggle = 1;		/* the data stage starts with DATA1 */
		chan_setup(rd, ci);
		return;
	case X_DATA:
		last = x->done >= cb->length || c->moved < c->want ||
		       (c->in && c->moved % ep->mps != 0);
		if (!last) {
			chan_setup(rd, ci);
			return;
		}
		if (x->done < cb->length &&
		    !(cb->flags & UDI_USBHC_XFER_SHORT_OK))
			x->short_res = UDI_USB_SHORT;
		if (ep->type == UDI_USB_EP_CONTROL) {
			x->phase = X_STATUS;
			chan_setup(rd, ci);
			return;
		}
		break;
	default:			/* status stage done */
		break;
	}
	xfer_finish(rd, xi, x->short_res ? x->short_res : UDI_USB_OK);
	chan_release(rd, ci);
	ep_maybe_idle(rd, ei);
	if (periodic(ep)) {
		/* the next poll waits for the next interval */
		ep->waiting = TRUE;
		ep->due = rd->now_ms + ep->ival_ms;
	}
	sched(rd);
}

/* ---- scheduling ---------------------------------------------------------- */

/* give free channels to endpoints with work */
static void
sched(dw_rdata_t *rd)
{
	udi_ubit8_t ei, ci;
	unsigned k;

	if (!rd->hc_running || rd->dead || rd->ep == NULL)
		return;
	for (k = 0; k < DW_NEP; k++) {
		dw_ep_t *ep;

		ei = (udi_ubit8_t)((rd->rr + k) % DW_NEP);
		ep = &rd->ep[ei];
		if (ep->state == EP_FREE || ep->chan != DW_NONE ||
		    ep->qhead == DW_NONE || ep->ep_cb != NULL ||
		    ep->aborting || ep->state == EP_CLOSING)
			continue;
		if (ep->waiting && !time_reached(rd, ep->due))
			continue;
		for (ci = 0; ci < rd->nch; ci++)
			if (rd->ch[ci].state == CH_FREE)
				break;
		if (ci == rd->nch)
			break;
		ep->waiting = FALSE;
		ep->chan = ci;
		rd->ch[ci].ep = ei;
		rd->ch[ci].xi = ep->qhead;
		rd->ch[ci].errs = 0;
		rd->ch[ci].nyets = 0;
		rd->ch[ci].split = 0;
		rd->ch[ci].kill = 0;
		rd->ch[ci].halt_wanted = FALSE;
		chan_setup(rd, ci);
	}
	rd->rr = (udi_ubit8_t)((rd->rr + 1) % DW_NEP);
}

/* ---- the service loop: A (status), B (channels), C (writes) ----------- */

static void svc_done(dw_rdata_t *rd, udi_status_t st);
static void hc_gone(dw_rdata_t *rd);

static void
svc_kick(dw_rdata_t *rd)
{
	if (rd->eng.busy || rd->eng.mem == NULL)
		return;
	eng_next(rd);
}

static void
svc_start_a(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;

	rd->want_scan = FALSE;
	rd->last_scan = rd->now_ms;
	rd->job = J_SVC_A;
	s_begin(e);
	rd->e_r[0] = R32(e, GINTSTS);
	rd->e_r[1] = R32(e, HPRT0);
	rd->e_r[2] = R32(e, HAINT);
	eng_run(e, rd->mmio, 0, svc_done);
}

static void
svc_start_c(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;
	udi_ubit8_t ci;

	rd->want_c = FALSE;
	rd->job = J_SVC_C;
	s_begin(e);
	if (rd->gints_clear) {
		W32(e, GINTSTS, rd->gints_clear);
		rd->gints_clear = 0;
	}
	if (rd->hprt_clear) {
		RMW(e, HPRT0, ~(udi_ubit32_t)DW_HPRT_W1C, rd->hprt_clear);
		rd->hprt_clear = 0;
	}
	for (ci = 0; ci < rd->nch; ci++) {
		dw_chan_t *c = &rd->ch[ci];

		if (rd->to_park & (1UL << ci))
			park(e, ci);
		if (c->state == CH_PROGRAM && !c->kill)
			chan_write(rd, ci);
		else if (c->state == CH_RUN && c->halt_wanted) {
			HALT(e, HCCHAR(ci));
			c->state = CH_HALTING;
			c->halt_at = rd->now_ms;
			c->halt_wanted = FALSE;
		}
	}
	rd->to_park = 0;
	if (rd->have_intr)
		W32(e, GINTMSK, DW_GINTMSK);
	eng_run(e, rd->mmio, 0, svc_done);
}

static void
svc_done(dw_rdata_t *rd, udi_status_t st)
{
	dw_eng_t *e = &rd->eng;
	udi_ubit8_t ci, n;
	udi_ubit32_t hcint[DW_MAXCH], tsiz[DW_MAXCH], got = 0;

	if (st != UDI_OK) {
		/* the registers cannot be reached: trying again without end
		 * would not help */
		udi_debug_printf("dwc2: service script failed (%d); dead\n",
				 (int)st);
		rd->job = J_NONE;
		rd->dead = TRUE;
		hc_gone(rd);
		eng_next(rd);
		return;
	}
	switch (rd->job) {
	case J_SVC_A:
		rd->job = J_NONE;
		rd->gintsts = s_val(e, rd->e_r[0]);
		if (rd->gintsts == 0xFFFFFFFFUL) {
			/* the controller is gone (hot unplug of a card) */
			if (!rd->dead)
				udi_debug_printf("dwc2: controller reads all "
						 "ones; dead\n");
			rd->dead = TRUE;
			hc_gone(rd);
			eng_next(rd);
			return;
		}
		rd->haint = s_val(e, rd->e_r[2]);
		port_latch(rd, s_val(e, rd->e_r[1]));
		/* W1C bits of GINTSTS we do not otherwise service */
		rd->gints_clear = rd->gintsts & (GINTSTS_DISCONNINT |
					GINTSTS_SOF | GINTSTS_MODEMIS);
		rd->want_c = TRUE;	/* at least: interrupts on again */
		/* channels HAINT names, and every halting one (a lost
		 * interrupt must not leave it stuck) */
		s_begin(e);
		n = 0;
		for (ci = 0; ci < rd->nch; ci++) {
			dw_chan_t *c = &rd->ch[ci];

			if (c->state == CH_HALTING ||
			    ((rd->haint & (1UL << ci)) && c->state == CH_RUN)) {
				RCLR(e, HCINT(ci));
				R32(e, HCTSIZ(ci));
				n++;
			} else if (rd->haint & (1UL << ci))
				W32(e, HCINT(ci), 0xFFFFFFFFUL);  /* stale */
		}
		if (e->n > 0) {
			rd->job = J_SVC_B;
			eng_run(e, rd->mmio, 0, svc_done);
		}
		rd->deferring = TRUE;
		port_events(rd);	/* may bring a port request */
		rd->deferring = FALSE;
		eng_next(rd);
		return;
	case J_SVC_B:
		rd->job = J_NONE;
		/* take the values out first: acks below may start jobs */
		for (n = 0; n + 1 < e->n; n++) {
			udi_ubit32_t *w = e->mem + VM_HDR / 4 + 4 * n;

			if (w[0] != OP_RCLR)
				continue;
			ci = (udi_ubit8_t)((w[1] - HCINT(0)) / 0x20);
			if (ci >= rd->nch)
				continue;
			hcint[ci] = w[2];
			tsiz[ci] = s_val(e, (udi_ubit16_t)(n + 1));
			got |= 1UL << ci;
		}
		rd->deferring = TRUE;
		for (ci = 0; ci < rd->nch; ci++) {
			dw_chan_t *c = &rd->ch[ci];

			if (!(got & (1UL << ci)) || (c->state != CH_RUN &&
			    c->state != CH_HALTING))
				continue;
			if (hcint[ci] & HCINTMSK_CHHLTD)
				chan_halted(rd, ci, hcint[ci], tsiz[ci]);
			else if (hcint[ci] & HCINTMSK_AHBERR)
				/* the core does not halt it by itself */
				chan_kill(rd, ci, UDI_USB_DATABUF);
		}
		rd->want_c = TRUE;
		sched(rd);
		rd->deferring = FALSE;
		eng_next(rd);
		return;
	case J_SVC_C:
	default:
		rd->job = J_NONE;
		eng_next(rd);
		return;
	}
}

/* answer the port requests that have not begun */
static void
portq_flush(dw_rdata_t *rd, udi_status_t st)
{
	while (rd->pq_n > 0) {
		udi_usbhc_port_cb_t *pcb = rd->portq[rd->pq_head];

		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % DW_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, st);
	}
}

/* the controller is gone: every request ends, waiting ABORT/CLOSEs go */
static void
hc_gone(dw_rdata_t *rd)
{
	udi_ubit8_t ci, ei;

	rd->deferring = TRUE;
	portq_flush(rd, UDI_STAT_HW_PROBLEM);
	for (ci = 0; ci < rd->nch; ci++) {
		dw_chan_t *c = &rd->ch[ci];

		if (c->state == CH_PROGRAM || c->state == CH_RUN ||
		    c->state == CH_HALTING) {
			ei = c->ep;
			if (c->xi != DW_NONE && rd->xf[c->xi].cb != NULL)
				xfer_finish(rd, c->xi, UDI_USB_NO_DEVICE);
			chan_release(rd, ci);
			ep_maybe_idle(rd, ei);
		} else if (c->state != CH_FREE && c->kill == 0)
			c->kill = UDI_USB_NO_DEVICE;
	}
	for (ei = 0; ei < DW_NEP; ei++)
		if (rd->ep[ei].state != EP_FREE)
			(void)ep_abort_all(rd, ei, UDI_USB_NO_DEVICE);
	rd->deferring = FALSE;
}

/* ---- root port ----------------------------------------------------------- */

static void
port_events(dw_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev = rd->ev_cb;

	if (!rd->bound || rd->pchange == 0 || ev == NULL || rd->ev_busy)
		return;
	rd->ev_busy = TRUE;
	ev->event = UDI_USBHC_EV_PORT_CHANGE;
	ev->port = 1;
	ev->reserved = 0;
	udi_usbhc_event_ind(ev);
}

static void
port_done(dw_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_port_cb_t *cb = rd->port_cb;
	dw_eng_t *e = &rd->eng;

	rd->job = J_NONE;
	rd->port_cb = NULL;
	if (st == UDI_OK)
		port_latch(rd, s_val(e, rd->e_r[0]));
	if (st == UDI_OK && (cb->op == UDI_USBHC_PORT_RELEASE ||
			     cb->op > UDI_USBHC_PORT_RELEASE))
		st = cb->op == UDI_USBHC_PORT_RELEASE ? UDI_STAT_NOT_SUPPORTED
						      : UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK && cb->op == UDI_USBHC_PORT_RESET &&
	    (rd->hprt & HPRT0_CONNSTS) && !(rd->hprt & HPRT0_ENA))
		st = UDI_STAT_TIMEOUT;	/* the port did not enable */
	/* the reset's own enable change is not news to udi_usbd */
	if (cb->op == UDI_USBHC_PORT_RESET)
		rd->pchange &= ~(udi_ubit32_t)UDI_USBHC_PS_ENABLE;
	ps_map(rd, rd->hprt, cb);
	udi_usbhc_port_ack(cb, st);
	unbind_continue(rd);
	eng_next(rd);
}

static void
port_start(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;
	udi_usbhc_port_cb_t *cb = rd->portq[rd->pq_head];
	udi_ubit32_t keep = ~(udi_ubit32_t)DW_HPRT_W1C;

	rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % DW_NPORTQ);
	rd->pq_n--;
	if (cb->op == UDI_USBHC_PORT_CLEAR_CHANGE) {
		rd->pchange &= ~cb->change;
		ps_map(rd, rd->hprt, cb);
		udi_usbhc_port_ack(cb, UDI_OK);
		eng_next(rd);
		return;
	}
	rd->port_cb = cb;
	rd->job = J_PORT;
	s_begin(e);
	switch (cb->op) {
	case UDI_USBHC_PORT_RESET:
		RMW(e, HPRT0, keep, HPRT0_RST);
		WAIT(e, DW_PORT_RESET_MS);
		RMW(e, HPRT0, keep & ~(udi_ubit32_t)HPRT0_RST, 0);
		WAIT(e, DW_PORT_RECOVERY_MS);
		break;
	case UDI_USBHC_PORT_DISABLE:
		RMW(e, HPRT0, keep, HPRT0_ENA);		/* W1C: disables */
		break;
	case UDI_USBHC_PORT_POWER_ON:
		RMW(e, HPRT0, keep, HPRT0_PWR);
		break;
	case UDI_USBHC_PORT_POWER_OFF:
		RMW(e, HPRT0, keep & ~(udi_ubit32_t)HPRT0_PWR, 0);
		break;
	default:
		break;
	}
	rd->e_r[0] = R32(e, HPRT0);
	eng_run(e, rd->mmio, 0, port_done);
}

/* ---- bring-up and stop ----------------------------------------------------- */

static void init_done(dw_rdata_t *rd, udi_status_t st);
static void bind_after_probe(dw_rdata_t *rd, udi_status_t st);

static void
probe_start(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;

	rd->job = J_PROBE;
	s_begin(e);
	rd->e_r[0] = R32(e, GSNPSID);
	rd->e_r[1] = R32(e, GHWCFG2);
	rd->e_r[2] = R32(e, GHWCFG3);
	rd->e_r[3] = R32(e, GHWCFG4);
	rd->e_r[4] = R32(e, GUSBCFG);
	eng_run(e, rd->mmio, 0, bind_after_probe);
}

static void
init_start(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;
	udi_ubit32_t depth, rx, np, p, u, hcfg;
	udi_ubit8_t ci;

	rd->job = J_INIT;
	s_begin(e);
	/* dwc2_core_init: interrupts off, core soft reset */
	W32(e, GAHBCFG, 0);
	W32(e, GINTMSK, 0);
	POLL(e, GRSTCTL, GRSTCTL_AHBIDLE, GRSTCTL_AHBIDLE);
	W32(e, GRSTCTL, GRSTCTL_CSFTRST);
	POLL(e, GRSTCTL, GRSTCTL_CSFTRST, 0);
	POLL(e, GRSTCTL, GRSTCTL_AHBIDLE, GRSTCTL_AHBIDLE);
	WAIT(e, 10);
	/* PHY interface and host mode (dwc2_phy_init, dwc2_force_mode) */
	u = rd->gusbcfg & ~(udi_ubit32_t)(GUSBCFG_FORCEDEVMODE |
		GUSBCFG_FORCEHOSTMODE | GUSBCFG_PHYIF16 |
		GUSBCFG_USBTRDTIM_MASK | GUSBCFG_HNPCAP | GUSBCFG_SRPCAP);
	if (((rd->hwcfg4 & GHWCFG4_UTMI_PHY_DATA_WIDTH_MASK) >>
	     GHWCFG4_UTMI_PHY_DATA_WIDTH_SHIFT) ==
	    GHWCFG4_UTMI_PHY_DATA_WIDTH_16)
		u |= GUSBCFG_PHYIF16 | (5UL << GUSBCFG_USBTRDTIM_SHIFT);
	else
		u |= 9UL << GUSBCFG_USBTRDTIM_SHIFT;
	u |= GUSBCFG_FORCEHOSTMODE;
	W32(e, GUSBCFG, u);
	WAIT(e, DW_HOSTMODE_MS);
	/* without host mode end here, with the interrupt still off */
	POLL(e, GINTSTS, GINTSTS_CURMODE_HOST, GINTSTS_CURMODE_HOST);
	W32(e, PCGCTL, 0);
	/* host init (dwc2_core_host_init) */
	hcfg = rd->hs_phy ? HCFG_FSLSPCLKSEL_30_60_MHZ : HCFG_FSLSPCLKSEL_48_MHZ;
	W32(e, HCFG, hcfg << HCFG_FSLSPCLKSEL_SHIFT);
	/* FIFOs: the bcm2835 sizes of the BSDs, else shares of the RAM */
	depth = (rd->hwcfg3 & GHWCFG3_DFIFO_DEPTH_MASK) >>
		GHWCFG3_DFIFO_DEPTH_SHIFT;
	if (depth >= 774 + 256 + 512) {
		rx = 774;
		np = 256;
		p = 512;
	} else {
		rx = depth / 2;
		np = depth / 4;
		p = depth - rx - np;
	}
	W32(e, GRXFSIZ, rx);
	W32(e, GNPTXFSIZ, (np << FIFOSIZE_DEPTH_SHIFT) | rx);
	W32(e, HPTXFSIZ, (p << FIFOSIZE_DEPTH_SHIFT) | (rx + np));
	W32(e, GRSTCTL, GRSTCTL_TXFFLSH | GRSTCTL_TXFNUM(0x10));
	POLL(e, GRSTCTL, GRSTCTL_TXFFLSH, 0);
	W32(e, GRSTCTL, GRSTCTL_RXFFLSH);
	POLL(e, GRSTCTL, GRSTCTL_RXFFLSH, 0);
	for (ci = 0; ci < rd->nch; ci++) {
		W32(e, HCINTMSK(ci), 0);
		W32(e, HCINT(ci), 0xFFFFFFFFUL);
	}
	W32(e, GINTSTS, 0xFFFFFFFFUL);
	W32(e, HAINTMSK, (1UL << rd->nch) - 1);
	W32(e, GINTMSK, DW_GINTMSK);
	RMW(e, HPRT0, ~(udi_ubit32_t)DW_HPRT_W1C, HPRT0_PWR);
	W32(e, GAHBCFG, DW_AHBCFG |
	    (rd->have_intr ? GAHBCFG_GLBL_INTR_EN : 0));
	rd->e_r[0] = R32(e, HPRT0);
	eng_run(e, rd->mmio, DW_RESET_MS, init_done);
}

static void
stop_done(dw_rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t ci;

	(void)st;
	rd->job = J_NONE;
	rd->hc_running = FALSE;
	/* nothing runs now: every channel's transfer ends */
	for (ci = 0; ci < rd->nch; ci++) {
		dw_chan_t *c = &rd->ch[ci];

		if (c->state == CH_RUN || c->state == CH_HALTING ||
		    c->state == CH_PROGRAM) {
			udi_ubit8_t ei = c->ep;

			if (c->xi != DW_NONE && rd->xf[c->xi].cb != NULL)
				xfer_finish(rd, c->xi, c->kill ? c->kill :
					    UDI_USB_ABORTED);
			chan_release(rd, ci);
			ep_maybe_idle(rd, ei);
		}
	}
	unbind_continue(rd);
	td_step(rd);
	eng_next(rd);
}

static void
stop_start(dw_rdata_t *rd)
{
	dw_eng_t *e = &rd->eng;
	udi_ubit8_t ci;

	rd->want_stop = FALSE;
	rd->job = J_STOP;
	s_begin(e);
	/* still in DMA mode: without it software has to take the halts out
	 * of the receive FIFO, and nobody does */
	W32(e, GAHBCFG, DW_AHBCFG);
	W32(e, GINTMSK, 0);
	for (ci = 0; ci < rd->nch; ci++)
		HALT(e, HCCHAR(ci));
	WAIT(e, 2);
	for (ci = 0; ci < rd->nch; ci++)
		park(e, ci);
	WAIT(e, 2);
	W32(e, GAHBCFG, 0);
	RMW(e, HPRT0, ~(udi_ubit32_t)(DW_HPRT_W1C | HPRT0_PWR), 0);
	W32(e, GINTSTS, 0xFFFFFFFFUL);
	for (ci = 0; ci < rd->nch; ci++)
		W32(e, HCINT(ci), 0xFFFFFFFFUL);
	eng_run(e, rd->mmio, 0, stop_done);
}

/* the engine is free: run the most urgent job */
static void
eng_next(dw_rdata_t *rd)
{
	udi_ubit8_t ci;

	if (rd->eng.busy || rd->deferring || rd->job != J_NONE)
		return;
	if (rd->want_stop && rd->hc_running) {
		/* wait for syncs/copies in flight before stopping */
		for (ci = 0; ci < rd->nch; ci++)
			if (rd->ch[ci].state == CH_PREP ||
			    rd->ch[ci].state == CH_POST)
				return;
		stop_start(rd);
		return;
	}
	if (!rd->hc_running || rd->dead)
		return;
	if (rd->pq_n > 0 && rd->port_cb == NULL) {
		port_start(rd);
		return;
	}
	if (rd->want_scan) {
		svc_start_a(rd);
		return;
	}
	if (rd->want_c) {
		svc_start_c(rd);
		return;
	}
}

static void bind_attach(dw_rdata_t *rd);

static void
init_done(dw_rdata_t *rd, udi_status_t st)
{
	dw_eng_t *e = &rd->eng;

	rd->job = J_NONE;
	if (st != UDI_OK) {
		udi_debug_printf("dwc2: bring-up failed (%d)\n", (int)st);
		rd->dead = TRUE;
	} else {
		rd->hc_running = TRUE;
		rd->dead = FALSE;
		port_latch(rd, s_val(e, rd->e_r[0]));
		/* a device already there counts as a connect change */
		if (rd->hprt & HPRT0_CONNSTS)
			rd->pchange |= UDI_USBHC_PS_CONNECT;
	}
	if (!rd->attached) {
		bind_attach(rd);	/* the first bring-up, at bind */
		return;
	}
	/* a rebind of udi_usbd after an unbind */
	if (rd->bind_cb != NULL) {
		udi_usbhc_bind_cb_t *cb = rd->bind_cb;

		rd->bind_cb = NULL;
		bind_fill(cb);
		if (st == UDI_OK)
			rd->bound = TRUE;
		udi_usbhc_bind_ack(cb, st);
		port_events(rd);
	}
	eng_next(rd);
}

/* ---- the tick ------------------------------------------------------------- */

static void
dw_tick(void *context, udi_ubit32_t nmissed)
{
	dw_rdata_t *rd = context;
	udi_ubit8_t i;

	rd->now_ms += DW_TICK_MS * (nmissed + 1);
	if (!rd->hc_running || rd->dead || rd->ep == NULL)
		return;
	/* transfer timeouts */
	for (i = 0; i < DW_NXFER; i++) {
		dw_xfer_t *x = &rd->xf[i];
		dw_ep_t *ep;

		if (x->cb == NULL || !x->timed ||
		    !time_reached(rd, x->deadline))
			continue;
		x->timed = FALSE;
		ep = &rd->ep[x->ep];
		if (ep->chan != DW_NONE && rd->ch[ep->chan].xi == i) {
			chan_kill(rd, ep->chan, UDI_USB_TIMEOUT);
			continue;
		}
		xfer_finish(rd, i, UDI_USB_TIMEOUT);
	}
	/* a halt that never completes (port gone under an enabled
	 * channel): the channel counts as halted after 100 ms */
	for (i = 0; i < rd->nch; i++) {
		dw_chan_t *c = &rd->ch[i];

		if (c->state == CH_HALTING &&
		    (udi_ubit32_t)(rd->now_ms - c->halt_at) >= DW_SCAN_MS) {
			udi_debug_printf("dwc2: ch%d never halted\n", (int)i);
			chan_halted(rd, (udi_ubit8_t)i,
				    HCINTMSK_CHHLTD | HCINTMSK_XACTERR,
				    c->hctsiz);
		}
	}
	/* periodic endpoints whose interval came round */
	for (i = 0; i < DW_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].waiting &&
		    rd->ep[i].qhead != DW_NONE &&
		    time_reached(rd, rd->ep[i].due)) {
			sched(rd);
			break;
		}
	if (!rd->have_intr ||
	    (udi_ubit32_t)(rd->now_ms - rd->last_scan) >= DW_SCAN_MS)
		rd->want_scan = TRUE;
	if (!rd->have_intr) {
		/* polled: scan only while something can happen */
		udi_boolean_t busy = rd->pq_n > 0 || rd->pchange != 0;

		for (i = 0; i < rd->nch && !busy; i++)
			busy = rd->ch[i].state != CH_FREE;
		if (!busy && (udi_ubit32_t)(rd->now_ms - rd->last_scan) <
		    DW_SCAN_MS)
			rd->want_scan = FALSE;
	}
	svc_kick(rd);
}

/* ---- interrupts -------------------------------------------------------------- */

static void
dw_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	if (rd->hc_running && !rd->dead) {
		rd->want_scan = TRUE;
		svc_kick(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
dw_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_usbhc provider ---------------------------------------------------- */

static void
dw_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_USBHC_VERSION_CURRENT) {
		udi_debug_printf("dwc2: udi_usbhc 0x%x client refused (0x%x)\n",
				 (unsigned)cb->meta_version,
				 (unsigned)UDI_USBHC_VERSION_CURRENT);
		cb->meta_version = UDI_USBHC_VERSION_CURRENT;
		udi_usbhc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->bound || rd->bind_cb != NULL || rd->unbind_cb != NULL ||
	    rd->ev_cb == NULL) {
		udi_usbhc_bind_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->hc_ch = UDI_GCB(cb)->channel;
	UDI_GCB(rd->ev_cb)->channel = rd->hc_ch;
	if (!rd->hc_running || rd->dead) {
		/* brought down by an earlier failure: up again */
		if (rd->eng.busy || rd->job != J_NONE) {
			udi_usbhc_bind_ack(cb, UDI_STAT_BUSY);
			return;
		}
		rd->bind_cb = cb;
		rd->dead = FALSE;
		init_start(rd);
		return;
	}
	bind_fill(cb);
	rd->bound = TRUE;
	/* report what is already plugged in (an unbind forgot changes) */
	if (rd->hprt & HPRT0_CONNSTS)
		rd->pchange |= UDI_USBHC_PS_CONNECT;
	udi_usbhc_bind_ack(cb, UDI_OK);
	rd->want_scan = TRUE;
	port_events(rd);
	svc_kick(rd);
}

static void
unbind_continue(dw_rdata_t *rd)
{
	udi_usbhc_bind_cb_t *cb = rd->unbind_cb;
	udi_ubit8_t i;

	if (cb == NULL)
		return;
	for (i = 0; i < rd->nch; i++)
		if (rd->ch[i].state != CH_FREE)
			return;
	for (i = 0; i < DW_NXFER; i++)
		if (rd->xf[i].cb != NULL)
			return;
	if (rd->ev_busy || rd->port_cb != NULL || rd->job == J_PORT)
		return;
	for (i = 0; i < DW_NEP; i++) {
		udi_usbhc_ep_cb_t *ecb = rd->ep[i].ep_cb;

		rd->ep[i].ep_cb = NULL;
		rd->ep[i].state = EP_FREE;
		rd->ep[i].qhead = rd->ep[i].qtail = DW_NONE;
		if (ecb != NULL)
			udi_usbhc_ep_ack(ecb, UDI_OK);
	}
	rd->unbind_cb = NULL;
	udi_usbhc_unbind_ack(cb);
}

static void
dw_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	rd->bound = FALSE;
	rd->unbind_cb = cb;
	portq_flush(rd, UDI_STAT_TERMINATED);	/* before the unbind's ack */
	for (i = 0; i < DW_NEP; i++)
		if (rd->ep[i].state != EP_FREE) {
			rd->ep[i].state = EP_CLOSING;
			(void)ep_abort_all(rd, i, UDI_USB_ABORTED);
		}
	rd->pchange = 0;
	unbind_continue(rd);
}

static void
dw_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->port != 1) {
		cb->status = cb->change = 0;
		udi_usbhc_port_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->pq_n == DW_NPORTQ || rd->unbind_cb != NULL ||
	    !rd->hc_running || rd->dead) {
		ps_map(rd, rd->hprt, cb);
		udi_usbhc_port_ack(cb, rd->unbind_cb != NULL ?
				   UDI_STAT_TERMINATED :
				   rd->pq_n == DW_NPORTQ ?
				   UDI_STAT_RESOURCE_UNAVAIL :
				   UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->portq[(rd->pq_head + rd->pq_n) % DW_NPORTQ] = cb;
	rd->pq_n++;
	svc_kick(rd);
}

static udi_status_t
ep_open(dw_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	dw_ep_t *ep;
	udi_ubit8_t i;
	udi_ubit16_t mps = (udi_ubit16_t)(cb->max_packet & 0x7FF);
	udi_ubit32_t iv;

	if (cb->ep_type == UDI_USB_EP_ISOC ||
	    (cb->max_packet & 0x1800) != 0 ||	/* high bandwidth */
	    cb->speed > UDI_USB_SPEED_HIGH || mps == 0 ||
	    cb->dev_addr > 127 ||
	    (cb->speed == UDI_USB_SPEED_LOW && mps > 8))
		return UDI_STAT_NOT_SUPPORTED;
	if (rd->dead || !rd->hc_running)
		return UDI_STAT_HW_PROBLEM;
	for (i = 0; i < DW_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == DW_NEP)
		return UDI_STAT_RESOURCE_UNAVAIL;
	ep = &rd->ep[i];
	ep->state = EP_OPEN;
	ep->cid = cb->ep_handle;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = cb->ep_type;
	ep->speed = cb->speed;
	ep->mps = mps;
	ep->toggle = 0;
	ep->chan = DW_NONE;
	ep->qhead = ep->qtail = DW_NONE;
	ep->waiting = FALSE;
	ep->ep_cb = NULL;
	/* split transactions: a LS/FS device behind a high-speed hub */
	if (cb->speed != UDI_USB_SPEED_HIGH && cb->tt_hub != 0) {
		ep->tt_hub = cb->tt_hub;
		ep->tt_port = cb->tt_port;
	} else
		ep->tt_hub = ep->tt_port = 0;
	/* interrupt service interval in ms */
	iv = cb->interval ? cb->interval : 1;
	if (cb->speed == UDI_USB_SPEED_HIGH) {
		if (iv > 16)
			iv = 16;
		iv = (1UL << (iv - 1)) / 8;	/* microframes -> ms */
	}
	if (iv == 0)
		iv = 1;
	ep->ival_ms = (udi_ubit16_t)iv;
	ep->due = rd->now_ms;
	DPRINTF(("dwc2: open ep %d.%d%s type %d mps %d speed %d tt %d/%d\n",
		 (int)ep->addr, (int)ep->epn, ep->in ? "in" : "out",
		 (int)ep->type, (int)ep->mps, (int)ep->speed,
		 (int)ep->tt_hub, (int)ep->tt_port));
	return UDI_OK;
}

static void
dw_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;
	dw_ep_t *ep;
	udi_ubit8_t ei;

	if (cb->op == UDI_USBHC_EP_OPEN) {
		udi_usbhc_ep_ack(cb, cid_free(rd, cb->ep_handle) ?
				 ep_open(rd, cb) : UDI_STAT_NOT_UNDERSTOOD);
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
		ep->toggle = 0;
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	default:		/* CLOSE, ABORT */
		if (ep->ep_cb != NULL) {
			udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE)
			ep->state = EP_CLOSING;
		if (ep_abort_all(rd, ei, UDI_USB_ABORTED)) {
			ep->ep_cb = cb;		/* acked when it halts */
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE)
			ep->state = EP_FREE;
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
}

static void
dw_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;
	dw_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	dw_xfer_t *x = NULL;
	udi_ubit8_t ei, xi = 0, res = UDI_USB_OK;
	udi_boolean_t ctl = FALSE, in;

	cb->actual = 0;
	if (ep == NULL || !rd->bound)
		res = UDI_USB_ERROR;
	else if (rd->dead || !rd->hc_running)
		res = UDI_USB_ERROR;
	else {
		ctl = ep->type == UDI_USB_EP_CONTROL;
		in = ctl ? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
		if (ctl && !(cb->flags & UDI_USBHC_XFER_SETUP))
			res = UDI_USB_ERROR;
		else if (cb->length > (ctl ? DW_MAX_CTRL : DW_MAX_XFER))
			res = UDI_USB_ERROR;	/* above the bind ack's limit */
		else if (!in && cb->length > 0 && (cb->data_buf == NULL ||
			 cb->data_buf->buf_size < cb->length))
			res = UDI_USB_ERROR;	/* OUT without the data */
	}
	if (res == UDI_USB_OK) {
		for (xi = 0; xi < DW_NXFER; xi++)
			if (rd->xf[xi].cb == NULL)
				break;
		if (xi == DW_NXFER)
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
	x->next = DW_NONE;
	x->in = ctl ? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
	x->phase = ctl ? X_SETUP : X_DATA;
	if (cb->timeout_ms) {
		x->timed = TRUE;
		x->deadline = rd->now_ms + cb->timeout_ms + DW_TICK_MS;
	}
	if (ep->qtail != DW_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	sched(rd);
	svc_kick(rd);
}

static void
dw_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb != rd->ev_cb) {
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	rd->ev_busy = FALSE;
	unbind_continue(rd);
	if (rd->td == TD_STOP)
		td_step(rd);
	else
		port_events(rd);	/* a change that came meanwhile */
}

static void
dw_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t xi;

	if (cb->event == UDI_CHANNEL_OP_ABORTED && rd->xf != NULL)
		for (xi = 0; xi < DW_NXFER; xi++)
			if (rd->xf[xi].cb != NULL &&
			    UDI_GCB(rd->xf[xi].cb) == cb->params.orig_cb) {
				dw_ep_t *ep = &rd->ep[rd->xf[xi].ep];

				if (ep->chan != DW_NONE &&
				    rd->ch[ep->chan].xi == xi) {
					chan_kill(rd, ep->chan,
						  UDI_USB_ABORTED);
				} else
					xfer_finish(rd, xi, UDI_USB_ABORTED);
				break;
			}
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void
dw_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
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
dw_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "usbhc_type");
		UDI_ATTR32_SET(a->attr_value, UDI_USBHC_DWC2);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "identifier", "dwc2");
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, DW_OPS_HC);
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
 * UNBIND from the bridge: the tick off, the controller stopped (no DMA
 * into our pages any more), the interrupt detached, the bus unbound,
 * then everything we allocated freed.  The management agent also sends
 * it after a failed bind: then only what is there goes.
 */
static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
dw_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->td = TD_UNBIND;
	td_step(rd);
}

static void
td_free(dw_rdata_t *rd)
{
	unsigned i;

	for (i = 0; i < DW_MAXCH; i++) {
		if (rd->ch[i].va != NULL)
			udi_dma_free(rd->ch[i].dmah);
		rd->ch[i].va = NULL;
		if (rd->ch[i].gcb != NULL)
			udi_cb_free(rd->ch[i].gcb);
		rd->ch[i].gcb = NULL;
	}
	if (rd->ev_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ev_cb));
	rd->ev_cb = NULL;
	/* the environment closes only bind channels by itself */
	if (rd->intr_spawned)
		udi_channel_close(rd->intr_channel);
	rd->intr_spawned = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	/* rd->isr is null once the environment has it */
	udi_pio_unmap(rd->mmio);
	udi_pio_unmap(rd->isr);
	rd->mmio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->eng.mem != NULL)
		udi_mem_free(rd->eng.mem);
	rd->eng.mem = NULL;
	if (rd->eng.gcb != NULL)
		udi_cb_free(rd->eng.gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->eng.gcb = rd->tick_gcb = NULL;
	if (rd->bind_gcb != NULL) {
		udi_dma_constraints_free(rd->constraints);
		udi_cb_free(rd->bind_gcb);
	}
	rd->bind_gcb = NULL;
	if (rd->ep != NULL)
		udi_mem_free(rd->ep);
	if (rd->xf != NULL)
		udi_mem_free(rd->xf);
	rd->ep = NULL;
	rd->xf = NULL;
}

static void
td_step(dw_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	unsigned i;

	switch (rd->td) {
	case TD_STOP:
		if (rd->hc_running || rd->eng.busy || rd->ev_busy ||
		    rd->port_cb != NULL)
			return;
		for (i = 0; i < rd->nch; i++)
			if (rd->ch[i].state != CH_FREE)
				return;
		for (i = 0; i < DW_NXFER; i++)
			if (rd->xf[i].cb != NULL)
				return;
		if (rd->bind_gcb == NULL) {	/* no bus */
			rd->td = TD_FREE;
			td_step(rd);
			return;
		}
		if (rd->have_intr) {
			rd->td = TD_DETACH;
			udi_cb_alloc(td_detach_cb, rd->bind_gcb, DW_CB_DETACH,
				     rd->bind_gcb->channel);
			return;
		}
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td = TD_FREE;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TD_FREE:
		td_free(rd);
		m = rd->dmgmt_cb;
		rd->dmgmt_cb = NULL;
		rd->td = TD_NONE;
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
dw_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_usbhc 0.91 "Power": no suspend yet, keep us running */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->dmgmt_cb != NULL ||
	    rd->ep == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->attached)
		udi_timer_cancel(rd->tick_gcb);
	rd->attached = FALSE;
	rd->dmgmt_cb = cb;
	portq_flush(rd, UDI_STAT_TERMINATED);
	rd->bound = FALSE;
	rd->td = TD_STOP;
	if (rd->hc_running) {
		rd->want_stop = TRUE;
		svc_kick(rd);
	}
	td_step(rd);
}

static void
dw_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_chgcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(dw_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	dw_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);
	udi_ubit8_t i;

	if (mem != NULL) {
		if (rd->ep == NULL) {
			rd->ep = mem;
			for (i = 0; i < DW_NEP; i++) {
				rd->ep[i].state = EP_FREE;
				rd->ep[i].chan = DW_NONE;
				rd->ep[i].qhead = rd->ep[i].qtail = DW_NONE;
			}
		} else
			rd->xf = mem;
	}
	if (rd->ep == NULL)
		udi_mem_alloc(tables_alloc, gcb, DW_NEP * sizeof (dw_ep_t), 0);
	else if (rd->xf == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      DW_NXFER * sizeof (dw_xfer_t), 0);
	else
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
}

static void
dw_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->mmio = rd->isr = UDI_NULL_PIO_HANDLE;
		for (i = 0; i < DW_MAXCH; i++) {
			rd->ch[i].state = CH_FREE;
			rd->ch[i].ep = rd->ch[i].xi = DW_NONE;
		}
		tables_alloc(UDI_GCB(cb), NULL);
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
dw_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, DW_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	dw_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->eng.gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, DW_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	dw_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	dw_rdata_t *rd = gcb->context;

	rd->eng.mem = mem;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, DW_REGSET, 0, DW_REG_SIZE,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	dw_rdata_t *rd = gcb->context;

	if (rd->init_i++ == 0) {
		rd->mmio = h;
		udi_pio_map(bind_pio_got, gcb, DW_REGSET, 0, DW_REG_SIZE,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	}
	rd->isr = h;
	probe_start(rd);
}

/* identify the core (dwc2_get_hwparams) */
static void
bind_after_probe(dw_rdata_t *rd, udi_status_t st)
{
	dw_eng_t *e = &rd->eng;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};
	udi_ubit32_t arch, hs;

	rd->job = J_NONE;
	rd->snpsid = s_val(e, rd->e_r[0]);
	rd->hwcfg2 = s_val(e, rd->e_r[1]);
	rd->hwcfg3 = s_val(e, rd->e_r[2]);
	rd->hwcfg4 = s_val(e, rd->e_r[3]);
	rd->gusbcfg = s_val(e, rd->e_r[4]);
	arch = (rd->hwcfg2 & GHWCFG2_ARCHITECTURE_MASK) >>
	       GHWCFG2_ARCHITECTURE_SHIFT;
	hs = (rd->hwcfg2 & GHWCFG2_HS_PHY_TYPE_MASK) >>
	     GHWCFG2_HS_PHY_TYPE_SHIFT;
	if (st != UDI_OK || (rd->snpsid & 0xFFFFF000UL) < 0x4F542000UL ||
	    (rd->snpsid & 0xFFFFF000UL) > 0x4F544FFFUL) {
		udi_debug_printf("dwc2: no DWC2 core here (GSNPSID 0x%08x)\n",
				 (unsigned)rd->snpsid);
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (arch != GHWCFG2_INT_DMA_ARCH) {
		udi_debug_printf("dwc2: core without internal DMA (arch %d): "
				 "not supported\n", (int)arch);
		bind_fail(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->nch = (udi_ubit8_t)(((rd->hwcfg2 & GHWCFG2_NUM_HOST_CHAN_MASK) >>
				 GHWCFG2_NUM_HOST_CHAN_SHIFT) + 1);
	if (rd->nch > DW_MAXCH)
		rd->nch = DW_MAXCH;
	rd->hs_phy = hs != GHWCFG2_HS_PHY_TYPE_NOT_SUPPORTED;
	udi_debug_printf("dwc2: core %x.%03x, %d host channels, FIFO %d words, "
			 "%s PHY\n", (unsigned)((rd->snpsid >> 12) & 0xF),
			 (unsigned)(rd->snpsid & 0xFFF), (int)rd->nch,
			 (int)((rd->hwcfg3 & GHWCFG3_DFIFO_DEPTH_MASK) >>
			       GHWCFG3_DFIFO_DEPTH_SHIFT),
			 hs == GHWCFG2_HS_PHY_TYPE_ULPI ? "ULPI" :
			 rd->hs_phy ? "UTMI+" : "FS");
	if (hs == GHWCFG2_HS_PHY_TYPE_ULPI)
		rd->gusbcfg |= GUSBCFG_ULPI_UTMI_SEL;
	else if (rd->hs_phy)
		rd->gusbcfg &= ~(udi_ubit32_t)GUSBCFG_ULPI_UTMI_SEL;
	udi_dma_constraints_attr_set(bind_constraints, rd->bind_gcb,
				     rd->constraints, attrs, NELEM(attrs), 0);
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	dw_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, DW_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	dw_rdata_t *rd = gcb->context;
	dw_chan_t *c = &rd->ch[rd->init_i];

	(void)gap;
	(void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < DW_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & 3) != 0) {
		udi_debug_printf("dwc2: DMA page %d unusable\n",
				 (int)rd->init_i);
		if (mem != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	c->va = mem;
	c->dmah = h;
	c->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < rd->nch) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, DW_PAGE, 0);
		return;
	}
	rd->init_i = 0;
	udi_cb_alloc(bind_chgcb_got, gcb, DW_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_chgcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	dw_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->ch[rd->init_i].gcb = new_cb;
	if (++rd->init_i < rd->nch) {
		udi_cb_alloc(bind_chgcb_got, gcb, DW_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	/* the interrupt first (bring-up enables it when attached) */
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, DW_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	dw_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	rd->intr_spawned = TRUE;
	udi_cb_alloc(bind_intr_attach, gcb, DW_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	dw_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
dw_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still finds every completion: run polled */
		udi_debug_printf("dwc2: no interrupt (%d), polling\n", (int)st);
		rd->have_intr = FALSE;
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->have_intr = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the environment's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, DW_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	dw_rdata_t *rd = gcb->context;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < DW_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, DW_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	/* the udi_usbhc port-change event cb (its channel set at bind) */
	udi_cb_alloc(bind_ev_got, gcb, DW_CB_EVENT, UDI_NULL_CHANNEL);
}

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	dw_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->ev_cb = UDI_MCB(new_cb, udi_usbhc_event_cb_t);
	rd->ev_busy = FALSE;
	init_start(rd);
}

/* the first bring-up finished: start the tick, the bind is complete */
static void
bind_attach(dw_rdata_t *rd)
{
	udi_time_t t;

	if (!rd->hc_running) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);	/* UNBIND comes next */
		return;
	}
	rd->attached = TRUE;
	t.seconds = 0;
	t.nanoseconds = DW_TICK_MS * 1000000UL;
	udi_timer_start_repeating(dw_tick, rd->tick_gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

static void
dw_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	dw_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->td == TD_FREE)
		td_step(rd);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t dw_mgmt_ops = {
	dw_usage_ind,
	dw_enumerate_req,
	dw_devmgmt_req,
	dw_final_cleanup_req
};
static udi_bus_device_ops_t dw_bus_dev_ops = {
	dw_bus_channel_event_ind,
	dw_bus_bind_ack,
	dw_bus_unbind_ack,
	dw_intr_attach_ack,
	dw_intr_detach_ack
};
static udi_intr_handler_ops_t dw_intr_ops = {
	dw_intr_channel_event_ind,
	dw_intr_event_ind
};
static udi_usbhc_provider_ops_t dw_hc_ops = {
	dw_hc_channel_event_ind,
	dw_hc_bind_req,
	dw_hc_unbind_req,
	dw_hc_port_req,
	dw_hc_ep_req,
	dw_hc_xfer_req,
	dw_hc_event_res
};

static udi_ubit8_t dw_flags_8[8] = { 0 };

static udi_primary_init_t dw_primary_init = {
	&dw_mgmt_ops,
	dw_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (dw_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t dw_ops_init_list[] = {
	{ DW_OPS_DEV, DW_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&dw_bus_dev_ops, dw_flags_8 },
	{ DW_OPS_HC, DW_META_HC, UDI_USBHC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&dw_hc_ops, dw_flags_8 },
	{ DW_OPS_IRQ, DW_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&dw_intr_ops, dw_flags_8 },
	{ 0 }
};

static udi_cb_init_t dw_cb_init_list[] = {
	{ DW_CB_BUS_BIND, DW_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ DW_CB_INTR, DW_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ DW_CB_INTR_EVENT, DW_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ DW_CB_EVENT, DW_META_HC, UDI_USBHC_EVENT_CB_NUM, 0, 0, NULL },
	{ DW_CB_DETACH, DW_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t dw_gcb_init_list[] = {
	{ DW_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&dw_primary_init,
	NULL,			/* secondary regions */
	dw_ops_init_list,
	dw_cb_init_list,
	dw_gcb_init_list,
	NULL			/* cb_select_list */
};
