/*
 * drivers/udi_hda/hda.c -- UDI driver for Intel High Definition Audio
 * controllers and their codecs (first target: ICH7 8086:27d8 on the
 * EeePC 901).  Provider of udi_x_audio (meta/audio) to one child per
 * audio function group.  See udi_x_audio.h.
 *
 * Written from the public Intel High Definition Audio Specification
 * rev 1.0a only (section numbers are its own); no code from other HDA
 * drivers was copied or translated.  Strict ISO C90, one region.
 *
 * Layers inside the region
 *   registers   one generic PIO trans list (vm_list), a small "register
 *               script" interpreter, as in drivers/udi_atl1e: the region
 *               builds scripts of {op, offset, a, b} and runs each with
 *               one udi_pio_trans.  Waits and timed-out polls come back
 *               to the region and resume from a UDI timer.  Three engines
 *               (own gcb + script memory): CMD (verb transport), SD
 *               (stream descriptors), MISC (reset, set-up, teardown).
 *   verbs       batches of up to VB_MAX verbs; CORB/RIRB (§4.4.1) by
 *               default, the immediate command interface (§4.4.3) as a
 *               fallback (codec never answers through the RIRB) or by
 *               quirk.  Responses are matched per codec address, in
 *               order; unsolicited ones (jack events) are split off.
 *   jobs        everything that talks to a codec is a job on one queue
 *               (bring-up, control get/set, jack sense, stream ops), so
 *               verb batches never interleave.
 *   codec       discovery, widget-graph parse, path finding, controls,
 *               quirks (a data table, plus overrides in instance
 *               attributes %hda_pincfg, %hda_verbs, %hda_quirks).
 *   streams     message per period (udi_x_audio): one DMA page per
 *               period, one BDL entry (IOC) each; the client's buffers
 *               are copied in (playback) or out (capture).
 *
 * Interrupts: a preprocessing list clears RIRBSTS/CORBSTS and every
 * SDnSTS with its bit in INTSTS, and folds into the 16-bit result:
 * RIRBWP (7:0), RIRB response (8), RIRB overrun (9), a stream IOC (10),
 * a stream error (11), the index of the last errored stream (15:12).
 * It repeats until INTSTS is 0, so the level line drops at once (no
 * gating) and there is nothing to ungate.  A timer still polls the RIRB
 * while a batch is out, so the driver also works with no interrupt
 * delivery at all.
 *
 * HDA_PROBE_ONLY=1 builds the read-only probe for the first run on new
 * hardware: controller reset, then Get verbs only (immediate command
 * interface first, so no DMA unless that fails), a full dump of the
 * codecs and the paths the driver would use, and no children.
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

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>

#include "hda_hw.h"

#ifndef HDA_PROBE_ONLY
#define HDA_PROBE_ONLY		0
#endif
/* build-time overrides, used when the instance attribute is absent (an
 * OS with no attribute store) */
#ifndef HDA_PINCFG
#define HDA_PINCFG		""
#endif
#ifndef HDA_VERBS
#define HDA_VERBS		""
#endif
#ifndef HDA_QUIRKS
#define HDA_QUIRKS		""
#endif
/* volume controls start here (1/256 dB), clamped to the amp's range: a
 * first metal run must not start loud */
#ifndef HDA_INIT_DB
#define HDA_INIT_DB		(-20 * 256)
#endif
#ifndef HDA_DEBUG
#define HDA_DEBUG		0
#endif

#if HDA_DEBUG
#define DPRINTF(args)	udi_debug_printf args
#else
#define DPRINTF(args)	((void)0)
#endif

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define HDA_META_BUS	1
#define HDA_META_AUDIO	2

#define HDA_OPS_DEV	1
#define HDA_OPS_AUDIO	2
#define HDA_OPS_IRQ	3

#define HDA_CB_BUS_BIND		1
#define HDA_CB_INTR		2
#define HDA_CB_INTR_EVENT	3
#define HDA_CB_EVENT		4	/* udi_x_audio event cbs */
#define HDA_CB_GCB		5
#define HDA_CB_INTR_DETACH	6

/* ---- sizes ------------------------------------------------------------ */

#define HDA_PAGE		4096
#define HDA_CORB_OFF		0	/* in the control page */
#define HDA_RIRB_OFF		1024
#define HDA_DPL_OFF		3072	/* 8 bytes per stream descriptor */

#define HDA_MAX_CODECS		4	/* SDI lines we look at */
#define HDA_MAX_FUNCS		2	/* audio function groups (children) */
#define HDA_MAX_W		48	/* widgets per AFG */
#define HDA_MAX_CONN		16	/* connection list entries kept */
#define HDA_MAX_PATH		10	/* path depth */
#define HDA_MAX_EP		8
#define HDA_MAX_TERM		16
#define HDA_MAX_CTL		40
#define HDA_MAX_STREAMS		4
#define HDA_MAX_PERIODS		16
#define HDA_MIN_PERIODS		2
#define HDA_PERIOD_ALIGN	128	/* BDL buffer alignment (§3.6.3) */
#define HDA_N_EVENT_CBS		8
#define HDA_EVQ			24	/* events waiting for a cb */
#define HDA_NUM_INTR_EVENT_CBS	4
#define HDA_JOBQ		32
#define HDA_MAX_REQ		16	/* bind_ack max_req: requests per
					   function channel (two functions
					   share HDA_JOBQ) */
#define HDA_CLOCK_DOMAIN	1	/* endpoint clock_domain: one per
					   controller */
#define HDA_TICK_MS		1000	/* jack poll, housekeeping */
#define HDA_VERB_POLL_MS	2	/* RIRB poll while a batch is out */
#define HDA_VERB_TIMEOUT_MS	200
#define HDA_N_ATTR		6	/* child enumeration attributes */
#define HDA_ATTR_LEN		128	/* override strings */

/* ---- the register-script interpreter (as drivers/udi_atl1e) ------------ */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL32	5	/* ([off] & a) == b, else retry from a timer */
#define OP_RMW32	6	/* [off] = [off] & a | b */
#define OP_WAIT		7	/* a ms */
#define OP_R16		8
#define OP_R8		9
#define OP_POLL16	10
#define OP_POLL8	11
#define OP_TRY16	12	/* as POLL16, but go on when it times out */
#define OP_RMW8		13

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	128
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	64	/* register reads per poll round */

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/*
 * Labels 1..7 are start labels (only 0 is used); internal branch targets
 * use 8 and up.  R7 = pc (byte offset of the next entry in mem), R6 =
 * mem address, R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll
 * counter.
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
	SKIPNZ(R0), BR(20),			/* 0 END */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),	/* 1 W32 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),	/* 2 W16 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),	/* 3 W8 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),	/* 4 R32 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),	/* 5 POLL32 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),	/* 6 RMW32 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),	/* 7 WAIT */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),	/* 8 R16 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(30),	/* 9 R8 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(31),	/* 10 POLL16 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(32),	/* 11 POLL8 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(33),	/* 12 TRY16 */
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(36),	/* 13 RMW8 */
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(30),				/* R8 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL32 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	BR(35),
	LABEL(31),				/* POLL16 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(37),
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B2, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(37),
	BR(35),
	LABEL(32),				/* POLL8 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(38),
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B1, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(38),
	BR(35),
	LABEL(33),				/* TRY16 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(34),
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B2, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(34),
	BR(8),					/* gave up: go on */
	LABEL(35),				/* poll ran out */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW32 */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(36),				/* RMW8 */
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B1, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B1, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Interrupt preprocessing.  INTSTS 0 is not ours.  Otherwise: acknowledge
 * RIRBSTS and CORBSTS when CIS is set, acknowledge each SDnSTS whose SIS
 * bit is set (30 at most), and fold everything into the result (see the
 * top of the file).  Then look again: a stream may have finished a period
 * meanwhile.  The line has stayed high for that one, and an interrupt
 * controller that latches edges, or MSI, does not report it.
 *   R0 INTSTS (shifted), R1 scratch, R2 status byte, R3 result,
 *   R4 SDnSTS offset, R5 streams left, R6 stream index, R7 rounds left
 */
#define ISR_ROUNDS	4	/* a bit that stays set must not hold us */
#define IR_RIRBWP	0x00FF
#define IR_RIRB		0x0100
#define IR_RIRB_OVR	0x0200
#define IR_IOC		0x0400
#define IR_SDERR	0x0800
#define IR_ERRSD(r)	(((r) >> 12) & 0xF)

static udi_pio_trans_t isr_list[] = {
	/* 0: arming; touches nothing, raises no event */
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),		/* normal, flow-ctl, overrun */
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, HDA_INTSTS },
	SKIPNZ(R0), BR(9),			/* nothing: not ours */
	IMM(R3, 0), IMM(R7, ISR_ROUNDS),
	LABEL(16),
	MOV(R1, R0), SHR(R1, 30), ANDI(R1, 1),
	SKIPNZ(R1), BR(10),			/* no CIS */
	IMM(R2, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R2, B1, HDA_RIRBSTS },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B1, HDA_RIRBSTS },
	ANDI(R2, 0x05), SHL(R2, 8),		/* RINTFL -> 8, OIS -> 10 */
	MOV(R1, R2), ANDI(R1, 0x0400), SHR(R1, 1),	/* OIS -> 9 */
	ANDI(R2, 0x0100), OR(R2, R1), OR(R3, R2),
	IMM(R2, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R2, B1, HDA_CORBSTS },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B1, HDA_CORBSTS },
	LABEL(10),
	IMM(R2, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R2, B2, HDA_RIRBWP },
	ANDI(R2, 0xFF), ANDI(R3, 0xFF00), OR(R3, R2),
	IMM(R4, HDA_SD(0) + HDA_SD_STS), IMM(R5, 30), IMM(R6, 0),
	LABEL(11),
	MOV(R1, R0), ANDI(R1, 1),
	SKIPNZ(R1), BR(12),
	IMM(R2, 0),
	{ UDI_PIO_IN_IND + R2, B1, R4 },
	{ UDI_PIO_OUT_IND + R2, B1, R4 },	/* W1C what was set */
	MOV(R1, R2), ANDI(R1, HDA_SDSTS_BCIS),
	SKIPZ(R1), BR(13),
	LABEL(14),
	MOV(R1, R2), ANDI(R1, HDA_SDSTS_FIFOE | HDA_SDSTS_DESE),
	SKIPZ(R1), BR(15),
	BR(12),
	LABEL(13),
	IMM(R1, IR_IOC), OR(R3, R1), BR(14),
	LABEL(15),
	ANDI(R3, 0x0FFF), IMM(R1, IR_SDERR), OR(R3, R1),
	MOV(R1, R6), ANDI(R1, 0xF), SHL(R1, 12), OR(R3, R1),
	LABEL(12),
	SHR(R0, 1), ADDI(R4, 0x20), ADDI(R6, 1),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(11),
	ADDI(R7, MINUS(1)), SKIPNZ(R7), BR(17),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, HDA_INTSTS },
	SKIPZ(R0), BR(16),
	LABEL(17),
	{ UDI_PIO_END, B2, R3 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

struct hda_rdata;
typedef void hda_done_t(struct hda_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	hda_done_t	*done;
} hda_eng_t;

#define ENG_CMD		0	/* verb transport */
#define ENG_SD		1	/* stream descriptors */
#define ENG_MISC	2	/* reset, set-up, LPIB reads, teardown */
#define ENG_N		3

#define G_VTIMER	0	/* RIRB poll / verb timeout */
#define G_TICK		1	/* repeating housekeeping tick */
#define G_ALLOC		2	/* event cb and stream DMA allocations */
#define G_N		3

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} hda_page_t;

/* a widget of an audio function group */
typedef struct {
	udi_ubit8_t	nid;
	udi_ubit8_t	type;		/* WT_* */
	udi_ubit8_t	nconn;		/* entries kept in conn[] */
	udi_ubit8_t	conn_len;	/* as the codec reports it */
	udi_ubit32_t	caps;		/* widget capabilities */
	udi_ubit32_t	pincap;
	udi_ubit32_t	defcfg;		/* after overrides */
	udi_ubit32_t	defcfg_hw;	/* as read */
	udi_ubit32_t	ampin, ampout;	/* own or the AFG's */
	udi_ubit32_t	pcm, fmts;	/* converters: own or the AFG's */
	udi_ubit8_t	conn[HDA_MAX_CONN];
	udi_ubit8_t	conn_long;
	udi_ubit8_t	used_out;	/* on an output path */
	udi_ubit8_t	used_in;
	udi_ubit8_t	nraw;		/* list entries read so far */
	udi_ubit32_t	outmask;	/* mixer: inputs our output paths use */
	udi_ubit32_t	selmask;	/* mixer: inputs selected for capture */
} hda_w_t;

/* terminal mute realisations */
#define MK_NONE		0
#define MK_AMP		1	/* an amp with mute: (nid, dir, index) */
#define MK_PINCTL	2	/* the pin's out enable */

typedef struct {
	udi_ubit8_t	dir;		/* UDI_X_AUDIO_DIR_* */
	udi_ubit8_t	pin;		/* nid */
	udi_ubit8_t	loc;
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_TF_* (PRESENT live) */
	udi_ubit16_t	usage;
	udi_ubit16_t	jack_ctl;
	udi_ubit16_t	mute_ctl;
	udi_ubit16_t	group;
	udi_ubit8_t	seq;
	udi_ubit8_t	ep;		/* endpoint index */
	udi_ubit8_t	plen;		/* path: path[0] converter .. pin */
	udi_ubit8_t	hp;		/* a headphone (auto-mute source) */
	udi_ubit8_t	path[HDA_MAX_PATH];
	udi_ubit8_t	cidx[HDA_MAX_PATH];	/* see path_program */
	udi_ubit32_t	color;
	udi_ubit32_t	endpoints;	/* mask of endpoint ids */
	udi_ubit8_t	pinctl;		/* value when enabled */
	udi_ubit8_t	mute_kind;	/* MK_* */
	udi_ubit8_t	mute_nid, mute_dir, mute_idx;
	udi_ubit8_t	unsol;		/* jack events by unsolicited resp. */
	udi_boolean_t	present;
	udi_boolean_t	user_mute;
	udi_boolean_t	auto_muted;
	udi_boolean_t	eff_mute;	/* what is programmed */
	udi_ubit8_t	automute_ctl_on;	/* hp: its AUTO_MUTE value */
} hda_term_t;

typedef struct {
	udi_ubit8_t	dir;
	udi_ubit8_t	conv;		/* converter nid */
	udi_ubit8_t	excl;
	udi_ubit8_t	ch_max;
	udi_ubit32_t	terminals;	/* mask of terminal ids */
	udi_ubit32_t	rates, formats;
	udi_ubit16_t	hw_delay;
	udi_ubit8_t	sel;		/* capture: selected terminal id */
	udi_ubit8_t	stream;		/* open stream index + 1, or 0 */
	udi_ubit16_t	sel_ctl;	/* INPUT_SELECT control or NONE */
} hda_ep_t;

/* control realisations */
#define K_AMP		1	/* VOLUME/BOOST: gain of (nid, dir, idx|all) */
#define K_MUTE		2	/* terminal MUTE */
#define K_AMPMUTE	3	/* endpoint MUTE on an amp */
#define K_JACK		4
#define K_AUTOMUTE	5
#define K_INSEL		6
#define K_VREF		7

typedef struct {
	udi_ubit16_t	usage;
	udi_ubit16_t	target;
	udi_ubit8_t	tkind;
	udi_ubit8_t	type;
	udi_ubit8_t	flags;
	udi_ubit8_t	nval;
	udi_sbit32_t	min, max, step;
	udi_sbit32_t	val[2];
	udi_ubit8_t	kind;		/* K_* */
	udi_ubit8_t	nid;
	udi_ubit8_t	adir;		/* amp: 1 output, 0 input */
	udi_ubit8_t	aidx;		/* amp index, or 0xFF: every input */
	udi_ubit32_t	ampcap;
} hda_ctl_t;

/* the child channel's state */
#define CH_NONE		0
#define CH_BOUND	1
#define CH_UNBINDING	2

typedef struct {
	udi_ubit8_t	event;
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_EVF_COALESCED */
	udi_ubit16_t	id;
	udi_sbit32_t	v0, v1;
} hda_evrec_t;

typedef struct {
	udi_ubit8_t	index;		/* in rd->func[] (the child ID) */
	udi_ubit8_t	codec;		/* SDI address */
	udi_ubit8_t	nid;		/* AFG */
	udi_ubit8_t	wstart, nw;
	udi_ubit32_t	vid, rev, ssid;
	udi_ubit32_t	afgcap, pcm, fmts, ampin, ampout, pwr, gpiocnt;
	udi_ubit8_t	gpio_mask, gpio_dir, gpio_data;
	udi_ubit32_t	qflags;
	hda_w_t		*w;		/* HDA_MAX_W, its own allocation */
	udi_ubit8_t	n_ep, n_term, n_ctl;
	hda_ep_t	ep[HDA_MAX_EP];
	hda_term_t	t[HDA_MAX_TERM];
	hda_ctl_t	c[HDA_MAX_CTL];
	/* child */
	udi_ubit8_t	child;		/* CH_* */
	udi_channel_t	chan;
	udi_x_audio_bind_cb_t *bind_cb;	/* bind_req being answered */
	udi_x_audio_bind_cb_t *unbind_cb;
	udi_x_audio_event_cb_t *ev_free[HDA_N_EVENT_CBS];
	udi_ubit8_t	n_ev_free, n_ev;
	hda_evrec_t	evq[HDA_EVQ];
	udi_ubit8_t	evq_head, evq_n;
	udi_ubit32_t	ev_dropped;
	udi_boolean_t	ev_overflow;	/* next event carries EVF_OVERFLOW */
} hda_func_t;

/* stream slot states */
#define SL_SPARE	0	/* silence; may still take data */
#define SL_DATA		1	/* client data (capture: being filled) */
#define SL_COMMIT	2	/* silence, committed: will play as is */
#define SL_GAP		3	/* capture: frames before it were lost */

#define S_FREE		0
#define S_OPEN		1	/* stopped */
#define S_RUNNING	2
#define HDA_SQ		32	/* data cbs queued per stream */

typedef struct {
	udi_ubit8_t	state;		/* S_* */
	udi_ubit8_t	func, ep, dir;
	udi_ubit8_t	sd, tag;
	udi_ubit8_t	channels, format;
	udi_ubit16_t	flags;		/* UDI_X_AUDIO_SF_* */
	udi_ubit16_t	fmtword;
	udi_ubit32_t	rate;
	udi_ubit32_t	period_frames, period_bytes, frame_bytes;
	udi_ubit16_t	periods;
	udi_ubit16_t	fifos;
	udi_ubit8_t	n_pages;	/* allocated: slot pages + BDL */
	hda_page_t	bdl;
	hda_page_t	slot[HDA_MAX_PERIODS];
	udi_x_audio_data_cb_t *slot_cb[HDA_MAX_PERIODS];
	udi_ubit8_t	slot_state[HDA_MAX_PERIODS];
	udi_ubit8_t	done_slot;	/* next slot to complete */
	udi_ubit8_t	base;		/* slot of the BDL's first entry */
	udi_boolean_t	halted;		/* stopped: START begins a new BDL */
	udi_x_audio_data_cb_t *q[HDA_SQ];
	udi_ubit8_t	q_head, q_n;
	udi_ubit32_t	pos_hi, pos_lo;	/* frames of completed periods */
	udi_ubit32_t	xruns;
	udi_boolean_t	discont;	/* next ack carries DF_DISCONT */
	udi_boolean_t	draining;
	udi_boolean_t	drain_ready;	/* everything played: stop queued */
	udi_boolean_t	last_seen;	/* a DF_LAST buffer was queued */
	udi_x_audio_stream_cb_t *wait_cb;	/* DRAIN waiting */
	udi_x_audio_stream_cb_t *open_cb;	/* OPEN while allocating */
	/* capture copy-out (udi_buf_write is asynchronous) */
	udi_ubit8_t	cap_q[HDA_MAX_PERIODS];
	udi_ubit8_t	cap_head, cap_n;
	udi_boolean_t	cap_busy;
	udi_boolean_t	closing;	/* a close waits for cap_busy */
	udi_x_audio_data_cb_t *cap_cb;
	udi_ubit32_t	lpib;		/* last position read (bytes) */
} hda_stream_t;

/* verb batches */
#define VB_MAX		64
#define VB_IMM_CHUNK	16

typedef struct {
	udi_ubit16_t	n, got;
	udi_ubit16_t	imm_next;	/* immediate mode: next verb to send */
	udi_ubit16_t	imm_chunk;	/* verbs in the running chunk */
	udi_ubit16_t	imm_e[VB_IMM_CHUNK][2];	/* ICIS, IRII entries */
	udi_boolean_t	busy;
	udi_boolean_t	bell;		/* CORBWP still to write */
	udi_ubit32_t	waited_ms;
	void		(*done)(struct hda_rdata *rd);
	udi_ubit32_t	verb[VB_MAX];
	udi_ubit32_t	resp[VB_MAX];
	udi_ubit8_t	ok[VB_MAX];
} hda_vb_t;

/* teardown steps (teardown_step) */
#define TD_JOBS		0
#define TD_STREAMS	1
#define TD_QUIESCE	2
#define TD_DETACH	3
#define TD_UNBIND	4
#define TD_FREE		5

/* jobs */
#define J_BRINGUP	1
#define J_CTL		2	/* ptr: control cb */
#define J_JACK		3	/* arg: function; sense its jacks */
#define J_STREAM	4	/* ptr: stream cb */

typedef struct {
	udi_ubit8_t	kind;
	udi_ubit8_t	arg;
	void		*ptr;
} hda_job_t;

/* quirk flags */
#define Q_LPIB		0x0001	/* position from LPIB, not the DMA buffer */
#define Q_NO_UNSOL	0x0002	/* poll jacks */
#define Q_SINGLE_CMD	0x0004	/* immediate command interface only */
#define Q_EAPD_INVERT	0x0008
#define Q_NO_MSI	0x0010	/* (no MSI support yet: recorded only) */
#define Q_NO_AUTOMUTE	0x0020	/* AUTO_MUTE starts off */

typedef struct hda_rdata {
	udi_cb_t	*active_cb;	/* parent bind: the channel event */
	udi_cb_t	*bind_gcb;
	udi_pio_handle_t vm;		/* BAR0 */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	init_i;
	hda_eng_t	eng[ENG_N];
	udi_cb_t	*g[G_N];
	hda_page_t	ctl;		/* CORB, RIRB, DMA position buffer */
	udi_boolean_t	have_ctl;
	/* PCI and controller */
	udi_ubit32_t	pci_id, pci_ssid, pci_class, pci_cmd;
	udi_ubit16_t	gcap;
	udi_ubit8_t	vmaj, vmin, iss, oss, bss;
	udi_ubit16_t	statests;
	udi_ubit8_t	corbsize_reg, rirbsize_reg;
	udi_ubit16_t	corb_n, rirb_n, corb_wp, rirb_rp;
	udi_boolean_t	imm;		/* immediate command interface */
	udi_boolean_t	corb_up;	/* CORB/RIRB running */
	udi_boolean_t	imm_failed, corb_failed;
	udi_ubit32_t	qflags;		/* controller quirks */
	udi_ubit32_t	probe_mask;
	udi_ubit16_t	e_tmp[24];	/* script entries to read back */
	/* codecs and functions */
	udi_ubit8_t	nfunc;
	hda_func_t	*func[HDA_MAX_FUNCS];	/* allocated at bind */
	/* verbs and jobs */
	hda_vb_t	vb;
	udi_boolean_t	vtimer_busy;
	hda_job_t	jq[HDA_JOBQ];
	udi_ubit8_t	jq_head, jq_n;
	udi_boolean_t	job_busy;
	udi_ubit8_t	bu_step, bu_codec, bu_fn;
	udi_ubit16_t	bu_cur, bu_cur2;
	udi_ubit8_t	vt_f[VB_MAX], vt_w[VB_MAX], vt_k[VB_MAX];	/* what
							   each verb asks */
	udi_ubit32_t	codec_vid[HDA_MAX_CODECS];
	udi_ubit32_t	codec_rev[HDA_MAX_CODECS];
	udi_ubit32_t	codec_sub[HDA_MAX_CODECS];
	udi_ubit16_t	codec_ok;	/* codecs that answered */
	udi_ubit16_t	stale[16];	/* answers still owed by a codec to
					   a batch that timed out */
	udi_boolean_t	bu_retry;	/* transport switched once */
	udi_ubit8_t	rs_step;	/* controller reset */
	hda_done_t	*rs_done;
	udi_ubit32_t	cfgdump[64];	/* probe: PCI configuration space */
	udi_ubit8_t	js_step;	/* job sub-step */
	udi_ubit16_t	js_mask;	/* J_JACK: terminals sensed */
	/* streams */
	hda_stream_t	*st;		/* HDA_MAX_STREAMS, allocated */
	udi_ubit32_t	sd_busy;
	udi_ubit16_t	tag_busy[2];
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_boolean_t	svc_pending;	/* LPIB read wanted while busy */
	/* overrides (instance attributes, else HDA_PINCFG etc.) */
	char		a_pincfg[HDA_ATTR_LEN];
	char		a_verbs[HDA_ATTR_LEN];
	char		a_quirks[HDA_ATTR_LEN];
	/* state */
	udi_boolean_t	up;		/* bring-up done */
	udi_boolean_t	tick_on;
	udi_ubit8_t	enum_pos;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_ubit8_t	td_step;
	/* counters */
	udi_ubit32_t	n_verbs, n_unsol, n_timeouts, n_intr, n_sderr;
} hda_rdata_t;

/* child channel context: starts like udi_child_chan_context_t */
typedef struct {
	hda_rdata_t	*rd;
	udi_ubit32_t	child_ID;
} hda_chan_t;

static void job_next(hda_rdata_t *rd);
static void job_done(hda_rdata_t *rd);
static void bringup_step(hda_rdata_t *rd);
static void bind_after_bringup(hda_rdata_t *rd, udi_status_t st);
static void unsol_handle(hda_rdata_t *rd, udi_ubit8_t codec,
			 udi_ubit32_t resp);
static void stream_service(hda_rdata_t *rd);
static void teardown_step(hda_rdata_t *rd);

/* ---- little-endian helpers ---------------------------------------------- */

static udi_ubit32_t
get_le32(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8) |
	       ((udi_ubit32_t)b[2] << 16) | ((udi_ubit32_t)b[3] << 24);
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
s_begin(hda_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(hda_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define R8(e, o)	s_op((e), OP_R8, (o), 0, 0)
#define POLL32(e, o, m, x) s_op((e), OP_POLL32, (o), (m), (x))
#define POLL16(e, o, m, x) s_op((e), OP_POLL16, (o), (m), (x))
#define POLL8(e, o, m, x) s_op((e), OP_POLL8, (o), (m), (x))
#define TRY16(e, o, m, x) s_op((e), OP_TRY16, (o), (m), (x))
#define RMW32(e, o, and, or) s_op((e), OP_RMW32, (o), (and), (or))
#define RMW8(e, o, and, or) s_op((e), OP_RMW8, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

static udi_ubit32_t
s_val(hda_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static hda_eng_t *
eng_of(hda_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_N; i++)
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
	hda_rdata_t *rd = gcb->context;
	hda_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(hda_eng_t *e, udi_ubit32_t ms)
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
	hda_rdata_t *rd = gcb->context;
	hda_eng_t *e = eng_of(rd, gcb);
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
		udi_debug_printf("hda: script failed (%d) at entry %d\n",
				 (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(hda_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	hda_done_t *done)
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

/* ---- the verb layer --------------------------------------------------- */

#define VERB12(c, n, v, p) (((udi_ubit32_t)(c) << 28) | \
			    ((udi_ubit32_t)(n) << 20) | \
			    ((udi_ubit32_t)(v) << 8) | ((p) & 0xFF))
#define VERB4(c, n, v, p)  (((udi_ubit32_t)(c) << 28) | \
			    ((udi_ubit32_t)(n) << 20) | \
			    ((udi_ubit32_t)(v) << 16) | ((p) & 0xFFFF))

static void
vb_reset(hda_rdata_t *rd)
{
	udi_assert(!rd->vb.busy);
	rd->vb.n = 0;
	rd->vb.got = 0;
}

static int
vb_room(hda_rdata_t *rd, int n)
{
	return rd->vb.n + n <= VB_MAX;
}

static udi_ubit16_t
vb_raw(hda_rdata_t *rd, udi_ubit32_t verb)
{
	if (rd->vb.n == VB_MAX) {
		/* a bug in a caller's budget: drop it, loudly */
		udi_debug_printf("hda: verb batch full, %08x dropped\n",
				 (unsigned)verb);
		return VB_MAX - 1;
	}
	rd->vb.verb[rd->vb.n] = verb;
	rd->vb.resp[rd->vb.n] = 0;
	rd->vb.ok[rd->vb.n] = 0;
	return rd->vb.n++;
}

static udi_ubit16_t
vb_add(hda_rdata_t *rd, udi_ubit8_t c, udi_ubit8_t nid, udi_ubit32_t verb,
       udi_ubit32_t payload)
{
	return vb_raw(rd, VERB12(c, nid, verb, payload));
}

static udi_ubit16_t
vb_add4(hda_rdata_t *rd, udi_ubit8_t c, udi_ubit8_t nid, udi_ubit32_t verb,
	udi_ubit32_t payload)
{
	return vb_raw(rd, VERB4(c, nid, verb, payload));
}

#define vb_param(rd, c, nid, p)	vb_add((rd), (c), (nid), V_GET_PARAM, (p))

static udi_ubit32_t
vb_resp(hda_rdata_t *rd, udi_ubit16_t i)
{
	return rd->vb.ok[i] ? rd->vb.resp[i] : 0;
}

static void vb_complete(hda_rdata_t *rd);
static void vb_imm_chunk(hda_rdata_t *rd);
static void vb_corb_send(hda_rdata_t *rd);

/* send the batch; done(rd) when every verb is answered or timed out */
static void
vb_send(hda_rdata_t *rd, void (*done)(hda_rdata_t *rd))
{
	rd->vb.busy = TRUE;
	rd->vb.done = done;
	rd->vb.got = 0;
	rd->vb.waited_ms = 0;
	rd->vb.bell = FALSE;
	rd->n_verbs += rd->vb.n;
	if (rd->vb.n == 0) {
		vb_complete(rd);
		return;
	}
	if (rd->imm) {
		rd->vb.imm_next = 0;
		vb_imm_chunk(rd);
	} else
		vb_corb_send(rd);
}

static void
vb_complete(hda_rdata_t *rd)
{
	if (rd->vtimer_busy) {
		udi_timer_cancel(rd->g[G_VTIMER]);
		rd->vtimer_busy = FALSE;
	}
	rd->vb.busy = FALSE;
	rd->vb.done(rd);
}

/* -- immediate command interface (§4.4.3) -- */

static void
vb_imm_done(hda_rdata_t *rd, udi_status_t st)
{
	hda_eng_t *e = &rd->eng[ENG_CMD];
	udi_ubit16_t i, k;

	for (k = 0; k < rd->vb.imm_chunk; k++) {
		i = rd->vb.imm_next + k;
		if (st == UDI_OK &&
		    (s_val(e, rd->vb.imm_e[k][0]) & HDA_ICIS_IRV)) {
			rd->vb.resp[i] = s_val(e, rd->vb.imm_e[k][1]);
			rd->vb.ok[i] = 1;
			rd->vb.got++;
		}
	}
	if (st != UDI_OK) {
		/* the codec stopped answering: the rest fails too */
		rd->n_timeouts++;
		if (rd->vb.got == 0 && !rd->corb_failed && !rd->corb_up &&
		    !(rd->qflags & Q_SINGLE_CMD)) {
			/* never answered: let the caller fall back */
			rd->imm_failed = TRUE;
		}
		udi_debug_printf("hda: immediate command %08x: no answer\n",
				 (unsigned)rd->vb.verb[rd->vb.imm_next]);
		vb_complete(rd);
		return;
	}
	rd->vb.imm_next += rd->vb.imm_chunk;
	if (rd->vb.imm_next < rd->vb.n) {
		vb_imm_chunk(rd);
		return;
	}
	vb_complete(rd);
}

static void
vb_imm_chunk(hda_rdata_t *rd)
{
	hda_eng_t *e = &rd->eng[ENG_CMD];
	udi_ubit16_t k, n = rd->vb.n - rd->vb.imm_next;

	if (n > VB_IMM_CHUNK)
		n = VB_IMM_CHUNK;
	rd->vb.imm_chunk = n;
	s_begin(e);
	for (k = 0; k < n; k++) {
		W16(e, HDA_ICIS, HDA_ICIS_IRV);		/* clear IRV */
		W32(e, HDA_ICOI, rd->vb.verb[rd->vb.imm_next + k]);
		W16(e, HDA_ICIS, HDA_ICIS_ICB);
		POLL16(e, HDA_ICIS, HDA_ICIS_ICB, 0);
		rd->vb.imm_e[k][0] = R16(e, HDA_ICIS);
		rd->vb.imm_e[k][1] = R32(e, HDA_IRII);
	}
	eng_run(e, rd->vm, HDA_VERB_TIMEOUT_MS, vb_imm_done);
}

/* -- CORB / RIRB (§4.4.1) -- */

static void vb_vtimer(udi_cb_t *gcb);

static void
vtimer_arm(hda_rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = HDA_VERB_POLL_MS * 1000000UL;
	rd->vtimer_busy = TRUE;
	udi_timer_start(vb_vtimer, rd->g[G_VTIMER], t);
}

static void
vb_doorbell_done(hda_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("hda: CORBWP write failed\n");
	/* responses arrive by interrupt or by the poll timer */
	if (rd->vb.busy && !rd->vtimer_busy)
		vtimer_arm(rd);
}

static void
vb_corb_send(hda_rdata_t *rd)
{
	hda_eng_t *e = &rd->eng[ENG_CMD];
	udi_ubit8_t *corb = (udi_ubit8_t *)rd->ctl.va + HDA_CORB_OFF;
	udi_ubit16_t i;

	for (i = 0; i < rd->vb.n; i++) {
		rd->corb_wp = (udi_ubit16_t)((rd->corb_wp + 1) % rd->corb_n);
		put_le32(corb + 4 * rd->corb_wp, rd->vb.verb[i]);
	}
	udi_dma_mem_barrier(rd->ctl.dmah);
	if (e->busy) {
		/* a RIRBWP read is running: the timer rings later */
		if (!rd->vtimer_busy)
			vtimer_arm(rd);
		/* the doorbell goes out from the timer (see vb_vtimer) */
		rd->vb.bell = TRUE;
		return;
	}
	rd->vb.bell = FALSE;
	s_begin(e);
	W16(e, HDA_CORBWP, rd->corb_wp);
	eng_run(e, rd->vm, 0, vb_doorbell_done);
}

/* take the RIRB entries up to wp (unsolicited ones are split off) */
static void
rirb_drain(hda_rdata_t *rd, udi_ubit16_t wp)
{
	udi_ubit8_t *rirb = (udi_ubit8_t *)rd->ctl.va + HDA_RIRB_OFF;
	udi_ubit32_t resp, ex;
	udi_ubit16_t i;
	udi_ubit8_t c;

	if (!rd->corb_up)
		return;
	wp %= rd->rirb_n;
	if (wp == rd->rirb_rp)
		return;
	/*
	 * The write pointer comes from two places (the interrupt's read and
	 * the poll timer's), and their results can reach the region in the
	 * other order: an older value than what was drained already would
	 * look like a whole lap.  Accept only what can be new: the answers
	 * still owed, plus room for unsolicited responses.
	 */
	{
		udi_ubit32_t d = (udi_ubit32_t)((wp + rd->rirb_n - rd->rirb_rp) %
						rd->rirb_n), owed = 32;

		if (rd->vb.busy)
			owed += (udi_ubit32_t)(rd->vb.n - rd->vb.got);
		for (i = 0; i < 16; i++)
			owed += rd->stale[i];
		if (d > owed)
			return;		/* a stale snapshot */
	}
	udi_dma_mem_barrier(rd->ctl.dmah);
	while (rd->rirb_rp != wp) {
		rd->rirb_rp = (udi_ubit16_t)((rd->rirb_rp + 1) % rd->rirb_n);
		resp = get_le32(rirb + 8 * rd->rirb_rp);
		ex = get_le32(rirb + 8 * rd->rirb_rp + 4);
		c = (udi_ubit8_t)(ex & HDA_RIRB_EX_CODEC);
		if (ex & HDA_RIRB_EX_UNSOL) {
			rd->n_unsol++;
			unsol_handle(rd, c, resp);
			continue;
		}
		if (rd->stale[c] > 0) {
			rd->stale[c]--;		/* late answer to a timeout */
			continue;
		}
		if (!rd->vb.busy)
			continue;
		for (i = 0; i < rd->vb.n; i++)
			if (!rd->vb.ok[i] && (rd->vb.verb[i] >> 28) == c)
				break;
		if (i == rd->vb.n)
			continue;
		rd->vb.resp[i] = resp;
		rd->vb.ok[i] = 1;
		rd->vb.got++;
	}
	if (rd->vb.busy && rd->vb.got == rd->vb.n && !rd->vb.bell)
		vb_complete(rd);
}

static void
vb_rirbwp_done(hda_rdata_t *rd, udi_status_t st)
{
	hda_eng_t *e = &rd->eng[ENG_CMD];

	if (st == UDI_OK)
		rirb_drain(rd, (udi_ubit16_t)(s_val(e, rd->e_tmp[23]) & 0xFF));
	if (rd->vb.busy && !rd->vtimer_busy)
		vtimer_arm(rd);
}

static void
vb_vtimer(udi_cb_t *gcb)
{
	hda_rdata_t *rd = gcb->context;
	hda_eng_t *e = &rd->eng[ENG_CMD];

	rd->vtimer_busy = FALSE;
	if (!rd->vb.busy || rd->imm)
		return;
	rd->vb.waited_ms += HDA_VERB_POLL_MS;
	if (rd->vb.waited_ms >= HDA_VERB_TIMEOUT_MS) {
		rd->n_timeouts++;
		udi_debug_printf("hda: %d of %d verbs unanswered (first "
				 "%08x)\n", (int)(rd->vb.n - rd->vb.got),
				 (int)rd->vb.n, (unsigned)rd->vb.verb[0]);
		if (rd->vb.got == 0 && !rd->imm_failed) {
			rd->corb_failed = TRUE;	/* caller may fall back */
		} else {
			udi_ubit16_t k;

			/* a late answer must not shift the next batch */
			for (k = 0; k < rd->vb.n; k++)
				if (!rd->vb.ok[k])
					rd->stale[rd->vb.verb[k] >> 28]++;
		}
		rd->vb.bell = FALSE;
		vb_complete(rd);
		return;
	}
	if (e->busy) {
		vtimer_arm(rd);
		return;
	}
	s_begin(e);
	if (rd->vb.bell) {
		/* the doorbell that could not go out at once */
		rd->vb.bell = FALSE;
		W16(e, HDA_CORBWP, rd->corb_wp);
	}
	rd->e_tmp[23] = R16(e, HDA_RIRBWP);
	eng_run(e, rd->vm, 0, vb_rirbwp_done);
}

/* ---- quirks ----------------------------------------
 *
 * One text format serves the built-in table and the instance-attribute
 * overrides, so an override tried on a machine can be pasted into the
 * table unchanged:
 *   pincfg  "0x12=0x90a60130,0x1b=0x411111f0"   (nid=default config)
 *   verbs   "0x20:0x500:0x07,0x20:0x4:0x3030"   (nid:verb:payload; a
 *           verb above 0xF is a 12-bit verb with an 8-bit payload, else
 *           a 4-bit verb with a 16-bit payload); sent after every reset
 *   quirks  "lpib,no_unsol,single_cmd,eapd_invert,no_msi,no_automute,
 *           probe_mask=0x1,gpio=MASK:DIR:DATA"
 * Entries match on the codec vendor:device and, optionally, the codec
 * subsystem ID (verb F20) or the PCI subsystem ID.  Every matching entry
 * applies, in table order; the attributes apply last.
 */
typedef struct {
	udi_ubit32_t	vid, vid_mask;		/* codec vendor:device */
	udi_ubit32_t	ssid, ssid_mask;	/* codec subsystem (F20) */
	udi_ubit32_t	pci_ssid, pci_mask;	/* PCI subsystem:vendor */
	const char	*pincfg;
	const char	*verbs;
	const char	*quirks;
	const char	*name;
} hda_quirk_t;

static const hda_quirk_t hda_quirk_table[] = {
	/*
	 * The host model's codec (0x4b580001,
	 * no real vendor): exercises the table path and the AFG GPIO
	 * programming.  Real entries (the EeePC 901 first) are written only
	 * from a read-only probe of the machine.
	 */
	{ 0x4b580001, 0xFFFFFFFF, 0, 0, 0, 0,
	  "", "", "gpio=0x01:0x01:0x01", "Test codec" },
	{ 0, 0, 0, 0, 0, 0, NULL, NULL, NULL, NULL }
};

/* parse a number (0x hex or decimal) at *pp; 0 if none */
static int
p_num(const char **pp, udi_ubit32_t *v)
{
	const char *p = *pp;
	udi_ubit32_t x = 0;
	int base = 10, n = 0, d;

	while (*p == ' ')
		p++;
	if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
		base = 16;
		p += 2;
	}
	for (;; p++, n++) {
		if (*p >= '0' && *p <= '9')
			d = *p - '0';
		else if (base == 16 && *p >= 'a' && *p <= 'f')
			d = *p - 'a' + 10;
		else if (base == 16 && *p >= 'A' && *p <= 'F')
			d = *p - 'A' + 10;
		else
			break;
		x = x * (udi_ubit32_t)base + (udi_ubit32_t)d;
	}
	*pp = p;
	*v = x;
	return n > 0;
}

/* compare a keyword at p (ends at ',', '=' or NUL) */
static int
p_word(const char *p, const char *w)
{
	while (*w != '\0' && *p == *w) {
		p++;
		w++;
	}
	return *w == '\0' && (*p == '\0' || *p == ',' || *p == '=');
}

static const char *
p_skip(const char *p)
{
	while (*p != '\0' && *p != ',')
		p++;
	return *p == ',' ? p + 1 : p;
}

static void
quirk_flags(hda_rdata_t *rd, hda_func_t *fn, const char *p)
{
	static const struct { const char *name; udi_ubit32_t flag; } f[] = {
		{ "lpib", Q_LPIB }, { "no_unsol", Q_NO_UNSOL },
		{ "single_cmd", Q_SINGLE_CMD },
		{ "eapd_invert", Q_EAPD_INVERT }, { "no_msi", Q_NO_MSI },
		{ "no_automute", Q_NO_AUTOMUTE }
	};
	udi_ubit32_t a, b, c;
	const char *q;
	unsigned i;

	while (p != NULL && *p != '\0') {
		while (*p == ' ')
			p++;
		for (i = 0; i < NELEM(f); i++)
			if (p_word(p, f[i].name)) {
				/* controller flags go to the controller */
				if (fn != NULL && !(f[i].flag & (Q_LPIB |
				    Q_SINGLE_CMD | Q_NO_MSI)))
					fn->qflags |= f[i].flag;
				else
					rd->qflags |= f[i].flag;
			}
		if (p_word(p, "probe_mask")) {
			q = p + 11;
			if (p_num(&q, &a))
				rd->probe_mask = a;
		}
		if (p_word(p, "gpio") && fn != NULL) {
			q = p + 5;
			if (p_num(&q, &a) && *q++ == ':' && p_num(&q, &b) &&
			    *q++ == ':' && p_num(&q, &c)) {
				fn->gpio_mask = (udi_ubit8_t)a;
				fn->gpio_dir = (udi_ubit8_t)b;
				fn->gpio_data = (udi_ubit8_t)c;
			}
		}
		p = p_skip(p);
	}
}

static hda_w_t *w_of(hda_func_t *fn, udi_ubit32_t nid);

static void
quirk_pincfg(hda_func_t *fn, const char *p)
{
	udi_ubit32_t nid, v;
	hda_w_t *w;

	while (p != NULL && *p != '\0') {
		if (p_num(&p, &nid) && *p++ == '=' && p_num(&p, &v)) {
			w = w_of(fn, nid);
			if (w != NULL && w->type == WT_PIN) {
				udi_debug_printf("hda: codec %d nid 0x%02x "
						 "config 0x%08x -> 0x%08x\n",
						 (int)fn->codec, (int)nid,
						 (unsigned)w->defcfg,
						 (unsigned)v);
				w->defcfg = v;
			}
		}
		p = p_skip(p);
	}
}

/* add the verbs of a "nid:verb:payload,..." list to the batch */
static void
quirk_verbs(hda_rdata_t *rd, hda_func_t *fn, const char *p)
{
	udi_ubit32_t nid, v, pl;

	while (p != NULL && *p != '\0' && vb_room(rd, 1)) {
		if (p_num(&p, &nid) && *p++ == ':' && p_num(&p, &v) &&
		    *p++ == ':' && p_num(&p, &pl) && nid < 0x80) {
			if (v > 0xF)
				vb_add(rd, fn->codec, (udi_ubit8_t)nid,
				       v & 0xFFF, pl);
			else
				vb_add4(rd, fn->codec, (udi_ubit8_t)nid, v,
					pl);
		}
		p = p_skip(p);
	}
}

static int
quirk_match(const hda_quirk_t *q, hda_rdata_t *rd, hda_func_t *fn)
{
	return (fn->vid & q->vid_mask) == (q->vid & q->vid_mask) &&
	       (fn->ssid & q->ssid_mask) == (q->ssid & q->ssid_mask) &&
	       (rd->pci_ssid & q->pci_mask) == (q->pci_ssid & q->pci_mask);
}

/* the function's quirks once its vendor and subsystem are known */
static void
quirk_func_flags(hda_rdata_t *rd, hda_func_t *fn)
{
	const hda_quirk_t *q;

	for (q = hda_quirk_table; q->name != NULL; q++)
		if (quirk_match(q, rd, fn)) {
			udi_debug_printf("hda: codec %d: quirk \"%s\"\n",
					 (int)fn->codec, q->name);
			quirk_flags(rd, fn, q->quirks);
		}
	quirk_flags(rd, fn, rd->a_quirks);
}

static void
quirk_func_pincfg(hda_rdata_t *rd, hda_func_t *fn)
{
	const hda_quirk_t *q;

	for (q = hda_quirk_table; q->name != NULL; q++)
		if (quirk_match(q, rd, fn))
			quirk_pincfg(fn, q->pincfg);
	quirk_pincfg(fn, rd->a_pincfg);
}

static void
quirk_func_verbs(hda_rdata_t *rd, hda_func_t *fn)
{
	const hda_quirk_t *q;

	for (q = hda_quirk_table; q->name != NULL; q++)
		if (quirk_match(q, rd, fn))
			quirk_verbs(rd, fn, q->verbs);
	quirk_verbs(rd, fn, rd->a_verbs);
}

/* ---- events to the client --------------------------------------------- */

static void
ev_flush(hda_func_t *fn)
{
	udi_x_audio_event_cb_t *cb;
	hda_evrec_t *e;

	while (fn->child == CH_BOUND && fn->evq_n > 0 && fn->n_ev_free > 0) {
		e = &fn->evq[fn->evq_head];
		fn->evq_head = (udi_ubit8_t)((fn->evq_head + 1) % HDA_EVQ);
		fn->evq_n--;
		cb = fn->ev_free[--fn->n_ev_free];
		cb->event = e->event;
		cb->flags = e->flags;
		if (fn->ev_overflow) {
			cb->flags |= UDI_X_AUDIO_EVF_OVERFLOW;
			fn->ev_overflow = FALSE;
		}
		cb->id = e->id;
		cb->value[0] = e->v0;
		cb->value[1] = e->v1;
		cb->time.sec = cb->time.nsec = 0;	/* no env clock yet */
		udi_x_audio_event_ind(cb);
	}
}

static void
ev_post(hda_func_t *fn, udi_ubit8_t event, udi_ubit16_t id, udi_sbit32_t v0,
	udi_sbit32_t v1)
{
	hda_evrec_t *e;
	int i;

	if (fn->child != CH_BOUND)
		return;
	/*
	 * Coalesce while waiting for an event cb: a
	 * queued event of the same kind and id takes the new value (state
	 * events) or the sum (XRUN), so the latest state always arrives.
	 */
	for (i = 0; i < fn->evq_n; i++) {
		e = &fn->evq[(fn->evq_head + i) % HDA_EVQ];
		if (e->event != event || e->id != id ||
		    event == UDI_X_AUDIO_EV_STREAM_ERROR)
			continue;
		if (event == UDI_X_AUDIO_EV_XRUN)
			e->v0 += v0;
		else {
			e->v0 = v0;
			e->v1 = v1;
		}
		e->flags |= UDI_X_AUDIO_EVF_COALESCED;
		return;
	}
	if (fn->evq_n == HDA_EVQ) {
		fn->ev_dropped++;
		fn->ev_overflow = TRUE;
		return;
	}
	e = &fn->evq[(fn->evq_head + fn->evq_n) % HDA_EVQ];
	fn->evq_n++;
	e->flags = 0;
	e->event = event;
	e->id = id;
	e->v0 = v0;
	e->v1 = v1;
	ev_flush(fn);
}

/* ---- jobs --------------------------------------------------------------- */

static int
job_push(hda_rdata_t *rd, udi_ubit8_t kind, udi_ubit8_t arg, void *ptr)
{
	hda_job_t *j;

	if (rd->jq_n == HDA_JOBQ)
		return 0;
	j = &rd->jq[(rd->jq_head + rd->jq_n) % HDA_JOBQ];
	rd->jq_n++;
	j->kind = kind;
	j->arg = arg;
	j->ptr = ptr;
	job_next(rd);
	return 1;
}

static hda_job_t *
job_cur(hda_rdata_t *rd)
{
	return &rd->jq[rd->jq_head];
}

static void ctl_job(hda_rdata_t *rd);
static void jack_job(hda_rdata_t *rd);
static void stream_job(hda_rdata_t *rd);

static void
job_next(hda_rdata_t *rd)
{
	if (rd->jq_n == 0 && !rd->job_busy && !rd->vb.busy &&
	    rd->unbind_mgmt != NULL && rd->td_step == 0)
		teardown_step(rd);	/* TD_JOBS: the queue is empty */
	if (rd->job_busy || rd->jq_n == 0 || rd->vb.busy)
		return;
	rd->job_busy = TRUE;
	rd->js_step = 0;
	switch (job_cur(rd)->kind) {
	case J_BRINGUP:
		bringup_step(rd);
		break;
	case J_CTL:
		ctl_job(rd);
		break;
	case J_JACK:
		jack_job(rd);
		break;
	case J_STREAM:
		stream_job(rd);
		break;
	default:
		job_done(rd);
		break;
	}
}

static void
job_done(hda_rdata_t *rd)
{
	rd->jq_head = (udi_ubit8_t)((rd->jq_head + 1) % HDA_JOBQ);
	rd->jq_n--;
	rd->job_busy = FALSE;
	job_next(rd);
}

/* ---- functions, widgets ------------------------------------------------- */

static hda_w_t *
w_of(hda_func_t *fn, udi_ubit32_t nid)
{
	if (nid < fn->wstart || nid >= (udi_ubit32_t)fn->wstart + fn->nw)
		return NULL;
	return &fn->w[nid - fn->wstart];
}

/* the function a jack tag (708) belongs to: tag = fn << 4 | (term + 1) */
static void
unsol_handle(hda_rdata_t *rd, udi_ubit8_t codec, udi_ubit32_t resp)
{
	udi_ubit8_t tag = (udi_ubit8_t)(resp >> 26);
	udi_ubit8_t f = tag >> 4, t = (tag & 0xF);
	hda_func_t *fn;
	hda_job_t *j;
	int i;

	if (f >= rd->nfunc || t == 0 || rd->func[f]->codec != codec ||
	    t > rd->func[f]->n_term) {
		DPRINTF(("hda: stray unsolicited response %08x codec %d\n",
			 (unsigned)resp, (int)codec));
		return;
	}
	fn = rd->func[f];
	DPRINTF(("hda: jack event: codec %d terminal %d\n", (int)codec,
		 (int)t - 1));
	/* one sense job per function is enough (it reads every jack) */
	for (i = rd->job_busy ? 1 : 0; i < rd->jq_n; i++) {
		j = &rd->jq[(rd->jq_head + i) % HDA_JOBQ];
		if (j->kind == J_JACK && j->arg == f)
			return;
	}
	(void)fn;
	(void)job_push(rd, J_JACK, f, NULL);
}

/* ---- controller reset and the command transport (§4.2, §4.4) ----------- */

/* the probe's PCI view: identity, BARs, the capability list, TCSEL */
static void
probe_dump_pci(hda_rdata_t *rd)
{
	udi_ubit32_t *c = rd->cfgdump;
	udi_ubit8_t p;
	int i, n;

	for (i = 0; i < 64; i += 4)
		udi_debug_printf("hda-probe: cfg %02x: %08x %08x %08x %08x\n",
				 i * 4, (unsigned)c[i], (unsigned)c[i + 1],
				 (unsigned)c[i + 2], (unsigned)c[i + 3]);
	udi_debug_printf("hda-probe: class %06x rev %02x BAR0 %08x %08x "
			 "irq pin %d line %d\n", (unsigned)(c[2] >> 8),
			 (unsigned)(c[2] & 0xFF), (unsigned)c[4],
			 (unsigned)c[5], (int)((c[15] >> 8) & 0xFF),
			 (int)(c[15] & 0xFF));
	/* ICH7 TCSEL is config byte 0x44 (bits 2:0): read, never written */
	udi_debug_printf("hda-probe: byte 0x44 (TCSEL on ICH) %02x\n",
			 (unsigned)(c[0x44 / 4] & 0xFF));
	p = (udi_ubit8_t)(c[0x34 / 4] & 0xFC);	/* status bit 4 says if */
	for (n = 0; p >= 0x40 && n < 16; n++) {
		udi_ubit32_t v = c[p / 4];

		udi_debug_printf("hda-probe: capability at %02x: id %02x "
				 "(%s) %08x\n", (int)p, (int)(v & 0xFF),
				 (v & 0xFF) == 0x01 ? "PM" :
				 (v & 0xFF) == 0x05 ? "MSI" :
				 (v & 0xFF) == 0x10 ? "PCIe" :
				 (v & 0xFF) == 0x09 ? "vendor" : "?",
				 (unsigned)v);
		p = (udi_ubit8_t)((v >> 8) & 0xFC);
	}
}

static void
ctrl_reset_step(hda_rdata_t *rd, udi_status_t st)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];
	udi_ubit32_t gctl;
	int s, nsd;

	if (st != UDI_OK) {
		udi_debug_printf("hda: controller reset failed at step %d\n",
				 (int)rd->rs_step);
		rd->rs_done(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->rs_step++) {
	case 0:
		/* PCI configuration space (all of it: the probe dumps it).
		 * The command register is the PCI binding's: on the original host it
		 * enables decode and bus mastering when the BAR is mapped, so the driver never writes it. */
		s_begin(e);
		for (s = 0; s < 64; s++)
			(void)R32(e, 4 * s);
		eng_run(e, rd->cfg, 0, ctrl_reset_step);
		return;
	case 1:
		for (s = 0; s < 64; s++)
			rd->cfgdump[s] = s_val(e, (udi_ubit16_t)s);
		rd->pci_id = rd->cfgdump[0];
		rd->pci_class = rd->cfgdump[2];
		rd->pci_ssid = rd->cfgdump[11];
		rd->pci_cmd = rd->cfgdump[1] & 0xFFFF;
		if (HDA_PROBE_ONLY)
			probe_dump_pci(rd);
		/* FALLTHROUGH */
	case 2:
		rd->rs_step = 3;
		s_begin(e);
		rd->e_tmp[0] = R32(e, HDA_GCTL);
		rd->e_tmp[1] = R32(e, HDA_GCAP);	/* GCAP, VMIN, VMAJ */
		eng_run(e, rd->vm, 0, ctrl_reset_step);
		return;
	case 3:
		gctl = s_val(e, rd->e_tmp[0]);
		rd->gcap = (udi_ubit16_t)(s_val(e, rd->e_tmp[1]) & 0xFFFF);
		rd->vmin = (udi_ubit8_t)(s_val(e, rd->e_tmp[1]) >> 16);
		rd->vmaj = (udi_ubit8_t)(s_val(e, rd->e_tmp[1]) >> 24);
		rd->oss = (udi_ubit8_t)((rd->gcap >> 12) & 0xF);
		rd->iss = (udi_ubit8_t)((rd->gcap >> 8) & 0xF);
		rd->bss = (udi_ubit8_t)((rd->gcap >> 3) & 0x1F);
		nsd = rd->iss + rd->oss + rd->bss;
		if (nsd > 30)
			nsd = 30;
		s_begin(e);
		if (gctl & HDA_GCTL_CRST) {
			/* out of reset (BIOS): stop every DMA engine first */
			W32(e, HDA_INTCTL, 0);
			for (s = 0; s < nsd; s++)
				W8(e, HDA_SD(s) + HDA_SD_CTL0, 0);
			W8(e, HDA_CORBCTL, 0);
			W8(e, HDA_RIRBCTL, 0);
			POLL8(e, HDA_CORBCTL, HDA_CORBCTL_RUN, 0);
			POLL8(e, HDA_RIRBCTL, HDA_RIRBCTL_DMAEN, 0);
			W32(e, HDA_DPLBASE, 0);
		}
		/* §4.2.2: CRST low at least 100 us, then high; codecs ask
		 * for enumeration (STATESTS) within 521 us */
		W32(e, HDA_GCTL, 0);
		POLL32(e, HDA_GCTL, HDA_GCTL_CRST, 0);
		WAIT(e, 1);
		W32(e, HDA_GCTL, HDA_GCTL_CRST);
		POLL32(e, HDA_GCTL, HDA_GCTL_CRST, HDA_GCTL_CRST);
		WAIT(e, 2);
		rd->e_tmp[0] = R16(e, HDA_STATESTS);
		rd->e_tmp[1] = R8(e, HDA_CORBSIZE);
		rd->e_tmp[2] = R8(e, HDA_RIRBSIZE);
		eng_run(e, rd->vm, 100, ctrl_reset_step);
		return;
	default:
		rd->statests = (udi_ubit16_t)(s_val(e, rd->e_tmp[0]) & 0x7FFF);
		rd->corbsize_reg = (udi_ubit8_t)s_val(e, rd->e_tmp[1]);
		rd->rirbsize_reg = (udi_ubit8_t)s_val(e, rd->e_tmp[2]);
		udi_debug_printf("hda: %04x:%04x ssid %04x:%04x HDA %d.%d "
				 "GCAP %04x (%d/%d/%d%s) codecs %x\n",
				 (unsigned)(rd->pci_id & 0xFFFF),
				 (unsigned)(rd->pci_id >> 16),
				 (unsigned)(rd->pci_ssid & 0xFFFF),
				 (unsigned)(rd->pci_ssid >> 16),
				 (int)rd->vmaj, (int)rd->vmin,
				 (unsigned)rd->gcap, (int)rd->iss,
				 (int)rd->oss, (int)rd->bss,
				 (rd->gcap & 1) ? " 64OK" : "",
				 (unsigned)rd->statests);
		rd->rs_done(rd, UDI_OK);
		return;
	}
}

/* the position buffer, interrupts and unsolicited responses (not in the
 * probe, which enables nothing).  Stream interrupt enables are set per
 * stream; a running stream keeps its bit across a transport switch. */
static void
s_ctrl_enable(hda_rdata_t *rd, hda_eng_t *e)
{
	if (HDA_PROBE_ONLY)
		return;
	W32(e, HDA_DPLBASE, (rd->ctl.bus + HDA_DPL_OFF) | HDA_DPLBASE_EN);
	W32(e, HDA_DPUBASE, 0);
	RMW32(e, HDA_INTCTL, 0x3FFFFFFFU, HDA_INTCTL_GIE |
	      (rd->imm ? 0 : HDA_INTCTL_CIE));
	if (!rd->imm)
		RMW32(e, HDA_GCTL, 0xFFFFFFFFU, HDA_GCTL_UNSOL);
}

/* CORB/RIRB on, interrupts on (§4.4.1.3, §4.4.2) */
static void
cmd_setup(hda_rdata_t *rd, hda_done_t *done)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];
	udi_ubit8_t csz, rsz;

	/* sizes: 256 entries if the controller can, else 16, else 2 */
	if (rd->corbsize_reg & 0x40) {
		csz = 2; rd->corb_n = 256;
	} else if (rd->corbsize_reg & 0x20) {
		csz = 1; rd->corb_n = 16;
	} else {
		csz = 0; rd->corb_n = 2;
	}
	if (rd->rirbsize_reg & 0x40) {
		rsz = 2; rd->rirb_n = 256;
	} else if (rd->rirbsize_reg & 0x20) {
		rsz = 1; rd->rirb_n = 16;
	} else {
		rsz = 0; rd->rirb_n = 2;
	}
	rd->imm = FALSE;
	s_begin(e);
	W8(e, HDA_CORBCTL, 0);
	W8(e, HDA_RIRBCTL, 0);
	POLL8(e, HDA_CORBCTL, HDA_CORBCTL_RUN, 0);
	POLL8(e, HDA_RIRBCTL, HDA_RIRBCTL_DMAEN, 0);
	W32(e, HDA_CORBLBASE, rd->ctl.bus + HDA_CORB_OFF);
	W32(e, HDA_CORBUBASE, 0);
	W8(e, HDA_CORBSIZE, csz);
	/* §3.3.21: CORBRPRST must read back 1, then 0 */
	W16(e, HDA_CORBRP, HDA_CORBRP_RST);
	TRY16(e, HDA_CORBRP, HDA_CORBRP_RST, HDA_CORBRP_RST);
	W16(e, HDA_CORBRP, 0);
	TRY16(e, HDA_CORBRP, HDA_CORBRP_RST, 0);
	W16(e, HDA_CORBWP, 0);
	W32(e, HDA_RIRBLBASE, rd->ctl.bus + HDA_RIRB_OFF);
	W32(e, HDA_RIRBUBASE, 0);
	W8(e, HDA_RIRBSIZE, rsz);
	W16(e, HDA_RIRBWP, HDA_RIRBWP_RST);
	W16(e, HDA_RINTCNT, 1);
	W8(e, HDA_RIRBSTS, HDA_RIRBSTS_RINTFL | HDA_RIRBSTS_OIS);
	W8(e, HDA_RIRBCTL, HDA_RIRBCTL_DMAEN | HDA_RIRBCTL_RINTCTL |
	   HDA_RIRBCTL_OIC);
	W8(e, HDA_CORBCTL, HDA_CORBCTL_RUN);
	s_ctrl_enable(rd, e);
	rd->corb_wp = 0;
	rd->rirb_rp = 0;
	udi_memset(rd->stale, 0, sizeof rd->stale);
	rd->corb_up = TRUE;
	rd->imm = FALSE;
	eng_run(e, rd->vm, 100, done);
}

/* CORB/RIRB off: the immediate command interface from now on */
static void
imm_setup(hda_rdata_t *rd, hda_done_t *done)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];

	s_begin(e);
	if (rd->corb_up) {
		W8(e, HDA_CORBCTL, 0);
		W8(e, HDA_RIRBCTL, 0);
		POLL8(e, HDA_CORBCTL, HDA_CORBCTL_RUN, 0);
		POLL8(e, HDA_RIRBCTL, HDA_RIRBCTL_DMAEN, 0);
	}
	W16(e, HDA_ICIS, HDA_ICIS_IRV);
	rd->corb_up = FALSE;
	rd->imm = TRUE;
	s_ctrl_enable(rd, e);
	eng_run(e, rd->vm, 100, done);
}

/* ---- bring-up: discovery and parse (§7.3.4) ------------------------------ */

#define BU_ROOT		0
#define BU_FG		1
#define BU_AFG		2
#define BU_WCAPS	3
#define BU_WDETAIL	4
#define BU_CONN		5
#define BU_PARSE	6
#define BU_PROG		7
#define BU_SENSE	8
#define BU_AUTOMUTE	9
#define BU_DONE		10

/* verb tags (vt_k) */
#define VK_CONNLEN	1
#define VK_PINCAP	2
#define VK_DEFCFG	3
#define VK_AMPIN	4
#define VK_AMPOUT	5
#define VK_PCM		6
#define VK_FMTS		7
#define VK_CONN		8	/* vt_f fn, vt_w widget; cursor in bu_cur2 */

static void bu_collect(hda_rdata_t *rd);
static void bu_transport(hda_rdata_t *rd, udi_status_t st);
static void parse_func(hda_rdata_t *rd, hda_func_t *fn);
static void dump_func(hda_rdata_t *rd, hda_func_t *fn);
static int prog_func(hda_rdata_t *rd, hda_func_t *fn, udi_ubit16_t *cur);
static int sense_func(hda_rdata_t *rd, hda_func_t *fn, udi_ubit16_t mask);
static void sense_collect(hda_rdata_t *rd, hda_func_t *fn, int notify);
static udi_ubit32_t automute_eval(hda_func_t *fn);
static void mutes_emit(hda_rdata_t *rd, hda_func_t *fn, udi_ubit32_t changed);

/* flat widget cursor over every function: bu_fn, bu_cur */
static hda_w_t *
bu_widget(hda_rdata_t *rd)
{
	while (rd->bu_fn < rd->nfunc) {
		if (rd->bu_cur < rd->func[rd->bu_fn]->nw)
			return &rd->func[rd->bu_fn]->w[rd->bu_cur];
		rd->bu_fn++;
		rd->bu_cur = 0;
	}
	return NULL;
}

static void
vt(hda_rdata_t *rd, udi_ubit16_t i, udi_ubit8_t f, udi_ubit8_t w,
   udi_ubit8_t k)
{
	rd->vt_f[i] = f;
	rd->vt_w[i] = w;
	rd->vt_k[i] = k;
}

static void
bringup_step(hda_rdata_t *rd)
{
	hda_func_t *fn;
	hda_w_t *w;
	udi_ubit16_t i;
	udi_ubit8_t c, n, k;

	vb_reset(rd);
	switch (rd->bu_step) {
	case BU_ROOT:
		for (c = 0; c < HDA_MAX_CODECS; c++)
			if ((rd->statests & rd->probe_mask) & (1U << c)) {
				vb_param(rd, c, 0, P_VENDOR_ID);
				vb_param(rd, c, 0, P_REVISION_ID);
				vb_param(rd, c, 0, P_SUBNODES);
			}
		break;
	case BU_FG:
		for (c = 0; c < HDA_MAX_CODECS; c++) {
			if (!(rd->codec_ok & (1U << c)))
				continue;
			k = (udi_ubit8_t)((rd->codec_sub[c] >> 16) & 0xFF);
			n = (udi_ubit8_t)(rd->codec_sub[c] & 0xFF);
			for (; n > 0 && vb_room(rd, 2); n--, k++) {
				i = vb_param(rd, c, k, P_FG_TYPE);
				vt(rd, i, c, k, 0);
				vb_param(rd, c, k, P_SUBNODES);
			}
		}
		break;
	case BU_AFG:
		for (i = 0; i < rd->nfunc; i++) {
			fn = rd->func[i];
			vb_add(rd, fn->codec, fn->nid, V_GET_SUBSYSTEM, 0);
			vb_param(rd, fn->codec, fn->nid, P_AFG_CAPS);
			vb_param(rd, fn->codec, fn->nid, P_PCM);
			vb_param(rd, fn->codec, fn->nid, P_STREAM_FORMATS);
			vb_param(rd, fn->codec, fn->nid, P_AMP_IN);
			vb_param(rd, fn->codec, fn->nid, P_AMP_OUT);
			vb_param(rd, fn->codec, fn->nid, P_POWER_STATES);
			vb_param(rd, fn->codec, fn->nid, P_GPIO_COUNT);
		}
		break;
	case BU_WCAPS:
		while ((w = bu_widget(rd)) != NULL && vb_room(rd, 1)) {
			i = vb_param(rd, rd->func[rd->bu_fn]->codec, w->nid,
				     P_WIDGET_CAPS);
			vt(rd, i, rd->bu_fn, (udi_ubit8_t)rd->bu_cur, 0);
			rd->bu_cur++;
		}
		break;
	case BU_WDETAIL:
		while ((w = bu_widget(rd)) != NULL && vb_room(rd, 6)) {
			fn = rd->func[rd->bu_fn];
			c = fn->codec;
			n = (udi_ubit8_t)rd->bu_cur;
			if (w->caps & WC_CONN_LIST)
				vt(rd, vb_param(rd, c, w->nid, P_CONN_LEN),
				   rd->bu_fn, n, VK_CONNLEN);
			if (w->type == WT_PIN) {
				vt(rd, vb_param(rd, c, w->nid, P_PIN_CAPS),
				   rd->bu_fn, n, VK_PINCAP);
				vt(rd, vb_add(rd, c, w->nid, V_GET_CFG_DEFAULT,
					      0), rd->bu_fn, n, VK_DEFCFG);
			}
			if ((w->caps & WC_AMP_OVR) && (w->caps & WC_IN_AMP))
				vt(rd, vb_param(rd, c, w->nid, P_AMP_IN),
				   rd->bu_fn, n, VK_AMPIN);
			if ((w->caps & WC_AMP_OVR) && (w->caps & WC_OUT_AMP))
				vt(rd, vb_param(rd, c, w->nid, P_AMP_OUT),
				   rd->bu_fn, n, VK_AMPOUT);
			if ((w->type == WT_AUDIO_OUT ||
			     w->type == WT_AUDIO_IN) &&
			    (w->caps & WC_FMT_OVR)) {
				vt(rd, vb_param(rd, c, w->nid, P_PCM),
				   rd->bu_fn, n, VK_PCM);
				vt(rd, vb_param(rd, c, w->nid,
						P_STREAM_FORMATS),
				   rd->bu_fn, n, VK_FMTS);
			}
			rd->bu_cur++;
		}
		break;
	case BU_CONN:
		/* bu_cur2: next list index of the current widget */
		while ((w = bu_widget(rd)) != NULL && vb_room(rd, 1)) {
			if (rd->bu_cur2 >= w->conn_len ||
			    rd->bu_cur2 >= HDA_MAX_CONN + 4) {
				rd->bu_cur++;
				rd->bu_cur2 = 0;
				continue;
			}
			i = vb_add(rd, rd->func[rd->bu_fn]->codec, w->nid,
				   V_GET_CONN_LIST, rd->bu_cur2);
			vt(rd, i, rd->bu_fn, (udi_ubit8_t)rd->bu_cur,
			   VK_CONN);
			rd->bu_cur2 = (udi_ubit16_t)(rd->bu_cur2 +
						     (w->conn_long ? 2 : 4));
		}
		break;
	case BU_PARSE:
		for (i = 0; i < rd->nfunc; i++) {
			parse_func(rd, rd->func[i]);
			dump_func(rd, rd->func[i]);
		}
		if (HDA_PROBE_ONLY) {
			rd->bu_step = BU_DONE;
			bringup_step(rd);
			return;
		}
		rd->bu_step = BU_PROG;
		rd->bu_fn = 0;
		rd->bu_cur = 0;
		bringup_step(rd);
		return;
	case BU_PROG:
		while (rd->bu_fn < rd->nfunc &&
		       prog_func(rd, rd->func[rd->bu_fn], &rd->bu_cur)) {
			rd->bu_fn++;
			rd->bu_cur = 0;
		}
		if (rd->bu_fn == rd->nfunc && rd->vb.n == 0) {
			rd->bu_step = BU_SENSE;
			rd->bu_fn = 0;
			bringup_step(rd);
			return;
		}
		break;
	case BU_SENSE:
		while (rd->bu_fn < rd->nfunc &&
		       !sense_func(rd, rd->func[rd->bu_fn], 0xFFFF))
			rd->bu_fn++;
		if (rd->bu_fn == rd->nfunc) {
			rd->bu_step = BU_AUTOMUTE;
			bringup_step(rd);
			return;
		}
		break;
	case BU_AUTOMUTE:
		/* the jacks as found at boot: a headphone already in mutes */
		for (i = 0; i < rd->nfunc; i++)
			mutes_emit(rd, rd->func[i], automute_eval(rd->func[i]));
		rd->bu_step = BU_DONE;
		break;
	default:	/* BU_DONE */
		rd->up = TRUE;
		job_done(rd);
		bind_after_bringup(rd, UDI_OK);
		return;
	}
	vb_send(rd, bu_collect);
}

static void
bu_collect(hda_rdata_t *rd)
{
	hda_func_t *fn;
	hda_w_t *w;
	udi_ubit32_t r, sub;
	udi_ubit16_t i, j;
	udi_ubit8_t c, k, e, n, step, lo, hi, prev;

	switch (rd->bu_step) {
	case BU_ROOT:
		if (rd->vb.got == 0 && rd->vb.n > 0 && !rd->bu_retry) {
			/* the transport never answered: try the other one */
			rd->bu_retry = TRUE;
			if (!rd->imm) {
				udi_debug_printf("hda: no answer through the "
						 "CORB: immediate commands\n");
				imm_setup(rd, bu_transport);
			} else {
				udi_debug_printf("hda: no answer through the "
						 "immediate interface: CORB/RIRB "
						 "(command DMA on)\n");
				cmd_setup(rd, bu_transport);
			}
			return;
		}
		i = 0;
		for (c = 0; c < HDA_MAX_CODECS; c++) {
			if (!((rd->statests & rd->probe_mask) & (1U << c)))
				continue;
			if (rd->vb.ok[i] && rd->vb.resp[i] != 0xFFFFFFFFU &&
			    rd->vb.resp[i] != 0) {
				rd->codec_ok |= (udi_ubit16_t)(1U << c);
				rd->codec_vid[c] = rd->vb.resp[i];
				rd->codec_rev[c] = vb_resp(rd, i + 1);
				rd->codec_sub[c] = vb_resp(rd, i + 2);
				udi_debug_printf("hda: codec %d: %04x:%04x "
						 "rev 0x%08x\n", (int)c,
						 (unsigned)(rd->codec_vid[c] >>
							    16),
						 (unsigned)(rd->codec_vid[c] &
							    0xFFFF),
						 (unsigned)rd->codec_rev[c]);
			} else
				udi_debug_printf("hda: codec %d does not "
						 "answer\n", (int)c);
			i += 3;
		}
		rd->bu_step = BU_FG;
		break;
	case BU_FG:
		for (i = 0; i < rd->vb.n; i += 2) {
			r = vb_resp(rd, i);
			sub = vb_resp(rd, i + 1);
			c = rd->vt_f[i];
			udi_debug_printf("hda: codec %d node 0x%02x: function "
					 "group type %d%s\n", (int)c,
					 (int)rd->vt_w[i], (int)(r & 0xFF),
					 (r & 0xFF) == 1 ? " (audio)" :
					 (r & 0xFF) == 2 ? " (modem)" : "");
			if ((r & 0xFF) != 1 || rd->nfunc == HDA_MAX_FUNCS)
				continue;
			fn = rd->func[rd->nfunc];
			w = fn->w;
			udi_memset(fn, 0, sizeof *fn);
			udi_memset(w, 0, HDA_MAX_W * sizeof *w);
			fn->w = w;
			fn->index = rd->nfunc++;
			fn->codec = c;
			fn->nid = rd->vt_w[i];
			fn->vid = rd->codec_vid[c];
			fn->rev = rd->codec_rev[c];
			fn->wstart = (udi_ubit8_t)((sub >> 16) & 0xFF);
			n = (udi_ubit8_t)(sub & 0xFF);
			if (n > HDA_MAX_W) {
				udi_debug_printf("hda: %d widgets, %d kept\n",
						 (int)n, HDA_MAX_W);
				n = HDA_MAX_W;
			}
			fn->nw = n;
			for (j = 0; j < n; j++)
				fn->w[j].nid = (udi_ubit8_t)(fn->wstart + j);
		}
		rd->bu_step = BU_AFG;
		break;
	case BU_AFG:
		for (i = 0; i < rd->nfunc; i++) {
			fn = rd->func[i];
			j = (udi_ubit16_t)(8 * i);
			fn->ssid = vb_resp(rd, j);
			fn->afgcap = vb_resp(rd, j + 1);
			fn->pcm = vb_resp(rd, j + 2);
			fn->fmts = vb_resp(rd, j + 3);
			fn->ampin = vb_resp(rd, j + 4);
			fn->ampout = vb_resp(rd, j + 5);
			fn->pwr = vb_resp(rd, j + 6);
			fn->gpiocnt = vb_resp(rd, j + 7);
			quirk_func_flags(rd, fn);
		}
		rd->bu_step = BU_WCAPS;
		rd->bu_fn = 0;
		rd->bu_cur = 0;
		break;
	case BU_WCAPS:
		for (i = 0; i < rd->vb.n; i++) {
			fn = rd->func[rd->vt_f[i]];
			w = &fn->w[rd->vt_w[i]];
			w->caps = vb_resp(rd, i);
			w->type = (udi_ubit8_t)WC_TYPE(w->caps);
			w->ampin = fn->ampin;
			w->ampout = fn->ampout;
			w->pcm = fn->pcm;
			w->fmts = fn->fmts;
		}
		if (bu_widget(rd) == NULL) {
			rd->bu_step = BU_WDETAIL;
			rd->bu_fn = 0;
			rd->bu_cur = 0;
		}
		break;
	case BU_WDETAIL:
		for (i = 0; i < rd->vb.n; i++) {
			w = &rd->func[rd->vt_f[i]]->w[rd->vt_w[i]];
			r = vb_resp(rd, i);
			switch (rd->vt_k[i]) {
			case VK_CONNLEN:
				w->conn_long = (udi_ubit8_t)((r >> 7) & 1);
				w->conn_len = (udi_ubit8_t)(r & 0x7F);
				break;
			case VK_PINCAP: w->pincap = r; break;
			case VK_DEFCFG: w->defcfg = w->defcfg_hw = r; break;
			case VK_AMPIN: w->ampin = r; break;
			case VK_AMPOUT: w->ampout = r; break;
			case VK_PCM: w->pcm = r; break;
			case VK_FMTS: w->fmts = r; break;
			}
		}
		if (bu_widget(rd) == NULL) {
			rd->bu_step = BU_CONN;
			rd->bu_fn = 0;
			rd->bu_cur = 0;
			rd->bu_cur2 = 0;
		}
		break;
	case BU_CONN:
		for (i = 0; i < rd->vb.n; i++) {
			w = &rd->func[rd->vt_f[i]]->w[rd->vt_w[i]];
			r = vb_resp(rd, i);
			e = w->conn_long ? 2 : 4;
			step = w->conn_long ? 16 : 8;
			for (k = 0; k < e && w->nraw < w->conn_len; k++) {
				udi_ubit32_t v = (r >> (k * step)) &
						 (w->conn_long ? 0xFFFF : 0xFF);
				udi_ubit32_t range = w->conn_long ? 0x8000 : 0x80;

				w->nraw++;
				if ((v & range) && w->nconn > 0) {
					/* a range from the previous entry */
					prev = w->conn[w->nconn - 1];
					hi = (udi_ubit8_t)(v & ~range);
					for (lo = (udi_ubit8_t)(prev + 1);
					     lo <= hi && lo > prev &&
					     w->nconn < HDA_MAX_CONN; lo++)
						w->conn[w->nconn++] = lo;
					continue;
				}
				if (w->nconn < HDA_MAX_CONN)
					w->conn[w->nconn++] =
						(udi_ubit8_t)(v & 0xFF);
			}
		}
		if (bu_widget(rd) == NULL) {
			rd->bu_step = BU_PARSE;
		}
		break;
	case BU_PROG:
		break;		/* bringup_step goes on with the cursor */
	case BU_SENSE:
		sense_collect(rd, rd->func[rd->bu_fn], 0);
		rd->bu_fn++;
		break;
	case BU_DONE:
		break;		/* the boot-time mutes are in */
	}
	bringup_step(rd);
}

static void
bu_transport(hda_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("hda: command transport switch failed\n");
	rd->bu_step = BU_ROOT;
	bringup_step(rd);
}

/* ---- parse: terminals, paths, endpoints, controls -- */

static udi_ubit16_t
term_usage(udi_ubit32_t cfg)
{
	switch (CD_DEVICE(cfg)) {
	case CD_DEV_LINE_OUT:	return UDI_X_AUDIO_TT_LINE;
	case CD_DEV_SPEAKER:	return UDI_X_AUDIO_TT_SPEAKER;
	case CD_DEV_HP_OUT:	return UDI_X_AUDIO_TT_HEADPHONES;
	case CD_DEV_CD:		return UDI_X_AUDIO_TT_CD;
	case CD_DEV_LINE_IN:	return UDI_X_AUDIO_TT_LINE;
	case CD_DEV_AUX:	return UDI_X_AUDIO_TT_LEGACY;
	case CD_DEV_MIC_IN:
		return CD_PORT(cfg) == CD_PORT_FIXED ?
			UDI_X_AUDIO_TT_MIC_ARRAY : UDI_X_AUDIO_TT_MIC;
	default:		return UDI_X_AUDIO_TT_UNDEFINED;
	}
}

static udi_ubit8_t
term_loc(udi_ubit32_t cfg)
{
	udi_ubit8_t l = (udi_ubit8_t)CD_LOCATION(cfg);
	udi_ubit8_t gross = (udi_ubit8_t)((l >> 4) & 3), geo = l & 0xF;

	if (geo > 6) {
		/* special values (§7.3.3.31): 0x37/0x38 mobile lid inside/
		 * outside; the rest (rear panel, drive bay, riser, HDMI...)
		 * has no meta equivalent */
		if (l == 0x37 || l == 0x38)
			return UDI_X_AUDIO_LOC_INTERNAL | UDI_X_AUDIO_LOC_LID;
		return (udi_ubit8_t)((gross << 4) | UDI_X_AUDIO_LOC_ANY);
	}
	return (udi_ubit8_t)((gross << 4) | geo);
}

static udi_ubit32_t
term_color(udi_ubit32_t cfg)
{
	static const udi_ubit32_t rgb[16] = {
		0xFFFFFFFFUL, 0x000000UL, 0x808080UL, 0x0000FFUL,
		0x00FF00UL, 0xFF0000UL, 0xFFA500UL, 0xFFFF00UL,
		0x800080UL, 0xFFC0CBUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL,
		0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFUL, 0xFFFFFFFFUL
	};

	return rgb[CD_COLOR(cfg)];
}

/* a pin's role: 1 output, 2 input, 0 not used by this driver */
static int
pin_role(hda_w_t *w)
{
	udi_ubit32_t c = w->defcfg;

	if (w->type != WT_PIN || CD_PORT(c) == CD_PORT_NONE)
		return 0;
	if ((w->caps & WC_DIGITAL) || (w->pincap & (PC_HDMI | PC_DP)))
		return 0;			/* S/PDIF, HDMI: not yet */
	switch (CD_DEVICE(c)) {
	case CD_DEV_LINE_OUT: case CD_DEV_SPEAKER: case CD_DEV_HP_OUT:
		return (w->pincap & PC_OUT) ? 1 : 0;
	case CD_DEV_CD: case CD_DEV_LINE_IN: case CD_DEV_AUX:
	case CD_DEV_MIC_IN:
		return (w->pincap & PC_IN) ? 2 : 0;
	default:
		return 0;
	}
}

/* sort key: association, then sequence; association 0 and 15 last */
static udi_ubit16_t
pin_key(hda_w_t *w)
{
	udi_ubit16_t a = (udi_ubit16_t)CD_ASSOC(w->defcfg);

	if (a == 0 || a == 0xF)
		return (udi_ubit16_t)(0x1000 + w->nid);
	return (udi_ubit16_t)((a << 8) | (CD_SEQ(w->defcfg) << 4));
}

static int
on_stack(const udi_ubit8_t *st, int depth, udi_ubit8_t nid)
{
	int k;

	for (k = 0; k <= depth; k++)
		if (st[k] == nid)
			return 1;
	return 0;
}

/*
 * Depth-first from a pin back to an audio output converter.  mode 0: a
 * converter no output path uses yet; 1: exactly `want`; 2: any.
 * st[0] is the pin; cs[d] is the index in conn(st[d]) that selects
 * st[d + 1].  Returns the path length.
 */
static int
dfs_out(hda_func_t *fn, udi_ubit8_t nid, int depth, udi_ubit8_t *st,
	udi_ubit8_t *cs, int mode, udi_ubit8_t want)
{
	hda_w_t *w = w_of(fn, nid), *x;
	int j, r;

	if (w == NULL)
		return 0;
	st[depth] = nid;
	if (depth > 0 && w->type == WT_AUDIO_OUT) {
		if (w->caps & WC_DIGITAL)
			return 0;
		if ((mode == 0 && w->used_out) || (mode == 1 && nid != want))
			return 0;
		return depth + 1;
	}
	if (depth > 0 && w->type != WT_MIXER && w->type != WT_SELECTOR)
		return 0;
	if (depth + 1 >= HDA_MAX_PATH)
		return 0;
	for (j = 0; j < w->nconn; j++) {
		x = w_of(fn, w->conn[j]);
		if (x == NULL || on_stack(st, depth, w->conn[j]))
			continue;
		cs[depth] = (udi_ubit8_t)j;
		r = dfs_out(fn, w->conn[j], depth + 1, st, cs, mode, want);
		if (r)
			return r;
	}
	return 0;
}

/* Depth-first from an input converter to the pin `want`; st[0] the
 * converter; cs[d] the index in conn(st[d]) that selects st[d + 1]. */
static int
dfs_in(hda_func_t *fn, udi_ubit8_t nid, int depth, udi_ubit8_t *st,
       udi_ubit8_t *cs, udi_ubit8_t want)
{
	hda_w_t *w = w_of(fn, nid);
	int j, r;

	if (w == NULL)
		return 0;
	st[depth] = nid;
	if (depth > 0 && nid == want)
		return depth + 1;
	if (depth > 0 && w->type != WT_MIXER && w->type != WT_SELECTOR)
		return 0;
	if (depth + 1 >= HDA_MAX_PATH)
		return 0;
	for (j = 0; j < w->nconn; j++) {
		if (on_stack(st, depth, w->conn[j]))
			continue;
		cs[depth] = (udi_ubit8_t)j;
		r = dfs_in(fn, w->conn[j], depth + 1, st, cs, want);
		if (r)
			return r;
	}
	return 0;
}

static hda_ep_t *
ep_get(hda_func_t *fn, udi_ubit8_t dir, udi_ubit8_t conv)
{
	hda_w_t *w = w_of(fn, conv);
	hda_ep_t *e;
	udi_ubit32_t delay;
	int i;

	for (i = 0; i < fn->n_ep; i++)
		if (fn->ep[i].conv == conv)
			return &fn->ep[i];
	if (fn->n_ep == HDA_MAX_EP)
		return NULL;
	e = &fn->ep[fn->n_ep++];
	udi_memset(e, 0, sizeof *e);
	e->dir = dir;
	e->conv = conv;
	e->sel_ctl = UDI_X_AUDIO_NONE;
	e->ch_max = (udi_ubit8_t)(((w->caps & WC_STEREO) ? 2 : 1) +
				  2 * WC_CHAN_EXT(w->caps));
	/* first milestone: S16 at 44.1 and 48 kHz */
	if ((w->fmts & 1) && (w->pcm & PCM_B16)) {
		e->formats = 1UL << UDI_X_AUDIO_FMT_S16;
		e->rates = w->pcm & (PCM_R44100 | PCM_R48000);
	}
	delay = dir == UDI_X_AUDIO_DIR_PLAYBACK ? (fn->afgcap & 0xF) :
		((fn->afgcap >> 8) & 0xF);
	if (WC_DELAY(w->caps))
		delay = WC_DELAY(w->caps);
	e->hw_delay = (udi_ubit16_t)delay;	/* + FIFO at OPEN */
	return e;
}

static void
term_new(hda_func_t *fn, hda_w_t *pin, udi_ubit8_t dir, int len,
	 const udi_ubit8_t *path, const udi_ubit8_t *cidx, hda_ep_t *e)
{
	hda_term_t *t = &fn->t[fn->n_term];
	udi_ubit32_t c = pin->defcfg;
	int i;

	udi_memset(t, 0, sizeof *t);
	t->dir = dir;
	t->pin = pin->nid;
	t->usage = term_usage(c);
	t->loc = term_loc(c);
	t->color = term_color(c);
	t->group = (udi_ubit16_t)(CD_ASSOC(c) == 0xF ? 0 : CD_ASSOC(c));
	t->seq = (udi_ubit8_t)CD_SEQ(c);
	t->jack_ctl = UDI_X_AUDIO_NONE;
	t->mute_ctl = UDI_X_AUDIO_NONE;
	if (CD_PORT(c) == CD_PORT_FIXED)
		t->flags |= UDI_X_AUDIO_TF_FIXED | UDI_X_AUDIO_TF_PRESENT;
	else if ((pin->pincap & PC_PRESENCE) && !(CD_MISC(c) & 1))
		t->flags |= UDI_X_AUDIO_TF_JACK_DETECT;
	else
		t->flags |= UDI_X_AUDIO_TF_PRESENT;	/* cannot tell */
	t->present = (t->flags & UDI_X_AUDIO_TF_PRESENT) != 0;
	if (dir == UDI_X_AUDIO_DIR_PLAYBACK) {
		t->pinctl = PINCTL_OUT_EN;
		if (pin->pincap & PC_HP_DRIVE) {
			t->flags |= UDI_X_AUDIO_TF_HP_DRIVE;
			if (t->usage == UDI_X_AUDIO_TT_HEADPHONES)
				t->pinctl |= PINCTL_HP_EN;
		}
		t->hp = t->usage == UDI_X_AUDIO_TT_HEADPHONES &&
			(t->flags & UDI_X_AUDIO_TF_JACK_DETECT);
	} else
		t->pinctl = PINCTL_IN_EN;
	t->plen = (udi_ubit8_t)len;
	for (i = 0; i < len; i++) {
		t->path[i] = path[i];
		t->cidx[i] = cidx[i];
	}
	t->ep = (udi_ubit8_t)(e - fn->ep);
	t->endpoints = 1UL << t->ep;
	e->terminals |= 1UL << fn->n_term;
	fn->n_term++;
}

static void
parse_terminals(hda_func_t *fn)
{
	udi_ubit8_t order[HDA_MAX_W], st[HDA_MAX_PATH], cs[HDA_MAX_PATH];
	udi_ubit8_t path[HDA_MAX_PATH], cidx[HDA_MAX_PATH];
	int n = 0, i, j, k, len, role;
	hda_w_t *w, *a;
	hda_ep_t *e;
	udi_ubit8_t tmp;

	/* pins in (association, sequence) order */
	for (i = 0; i < fn->nw; i++)
		if (pin_role(&fn->w[i]))
			order[n++] = (udi_ubit8_t)i;
	for (i = 1; i < n; i++)
		for (j = i; j > 0 && pin_key(&fn->w[order[j - 1]]) >
			    pin_key(&fn->w[order[j]]); j--) {
			tmp = order[j];
			order[j] = order[j - 1];
			order[j - 1] = tmp;
		}
	/* outputs (§3.2 step 3) */
	for (i = 0; i < n && fn->n_term < HDA_MAX_TERM; i++) {
		w = &fn->w[order[i]];
		if (pin_role(w) != 1)
			continue;
		len = dfs_out(fn, w->nid, 0, st, cs, 0, 0);
		if (len == 0 && CD_ASSOC(w->defcfg) != 0xF) {
			/* share the converter of its association's first */
			for (k = 0; k < fn->n_term; k++)
				if (fn->t[k].dir == UDI_X_AUDIO_DIR_PLAYBACK &&
				    fn->t[k].group == CD_ASSOC(w->defcfg)) {
					len = dfs_out(fn, w->nid, 0, st, cs, 1,
						      fn->t[k].path[0]);
					break;
				}
		}
		if (len == 0)
			len = dfs_out(fn, w->nid, 0, st, cs, 2, 0);
		if (len == 0) {
			udi_debug_printf("hda: pin 0x%02x: no path to an "
					 "output converter\n", (int)w->nid);
			continue;
		}
		/* converter first; cidx[i] selects path[i - 1] in path[i] */
		for (k = 0; k < len; k++) {
			path[k] = st[len - 1 - k];
			cidx[k] = (udi_ubit8_t)(k > 0 ? cs[len - 1 - k] : 0);
			a = w_of(fn, path[k]);
			a->used_out = 1;
			if (k > 0 && a->type == WT_MIXER)
				a->outmask |= 1UL << cidx[k];
		}
		e = ep_get(fn, UDI_X_AUDIO_DIR_PLAYBACK, path[0]);
		if (e == NULL)
			continue;
		term_new(fn, w, UDI_X_AUDIO_DIR_PLAYBACK, len, path, cidx, e);
	}
	/* inputs (§3.2 step 4): each pin goes to the first converter
	 * that reaches it */
	for (j = 0; j < fn->nw; j++) {
		a = &fn->w[j];
		if (a->type != WT_AUDIO_IN || (a->caps & WC_DIGITAL))
			continue;
		e = NULL;
		for (i = 0; i < n && fn->n_term < HDA_MAX_TERM; i++) {
			w = &fn->w[order[i]];
			role = pin_role(w);
			if (role != 2 || w->used_in)
				continue;
			len = dfs_in(fn, a->nid, 0, st, cs, w->nid);
			if (len == 0)
				continue;
			if (e == NULL)
				e = ep_get(fn, UDI_X_AUDIO_DIR_CAPTURE, a->nid);
			if (e == NULL)
				break;
			for (k = 0; k < len; k++) {
				path[k] = st[k];
				cidx[k] = (udi_ubit8_t)(k < len - 1 ? cs[k] :
							0);
				w_of(fn, path[k])->used_in = 1;
			}
			term_new(fn, w, UDI_X_AUDIO_DIR_CAPTURE, len, path,
				 cidx, e);
			if (e->terminals == (1UL << (fn->n_term - 1)))
				e->sel = (udi_ubit8_t)(fn->n_term - 1);
		}
	}
}

/* ---- amps -------------------------------------------------------------- */

typedef struct {
	udi_ubit8_t	nid, dir, idx;
} hda_amp_t;

#define AMP_MAX		(2 * HDA_MAX_PATH)

/* the amps on a terminal's path, converter side first */
static int
path_amps(hda_func_t *fn, hda_term_t *t, hda_amp_t *a)
{
	hda_w_t *w;
	int i, n = 0;

	for (i = 0; i < t->plen; i++) {
		w = w_of(fn, t->path[i]);
		if (t->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
			if (i > 0 && (w->caps & WC_IN_AMP)) {
				a[n].nid = w->nid; a[n].dir = 0;
				a[n++].idx = t->cidx[i];
			}
			if (w->caps & WC_OUT_AMP) {
				a[n].nid = w->nid; a[n].dir = 1;
				a[n++].idx = 0;
			}
		} else {
			if (i > 0 && (w->caps & WC_OUT_AMP)) {
				a[n].nid = w->nid; a[n].dir = 1;
				a[n++].idx = 0;
			}
			if (w->caps & WC_IN_AMP) {
				a[n].nid = w->nid; a[n].dir = 0;
				a[n++].idx = (udi_ubit8_t)(i < t->plen - 1 ?
							   t->cidx[i] : 0);
			}
		}
	}
	return n;
}

static udi_ubit32_t
amp_cap(hda_func_t *fn, udi_ubit8_t nid, udi_ubit8_t dir)
{
	hda_w_t *w = w_of(fn, nid);

	return dir ? w->ampout : w->ampin;
}

static udi_sbit32_t
amp_step(udi_ubit32_t cap)
{
	return (udi_sbit32_t)((AC_STEPSIZE(cap) + 1) * 64);
}

static int
amp_in(const hda_amp_t *list, int n, const hda_amp_t *x, int any_idx)
{
	int i;

	for (i = 0; i < n; i++)
		if (list[i].nid == x->nid && list[i].dir == x->dir &&
		    (any_idx || list[i].idx == x->idx))
			return 1;
	return 0;
}

static hda_ctl_t *
ctl_new(hda_func_t *fn, udi_ubit16_t usage, udi_ubit8_t tkind,
	udi_ubit16_t target, udi_ubit8_t type, udi_ubit8_t flags,
	udi_ubit8_t kind)
{
	hda_ctl_t *c;

	if (fn->n_ctl == HDA_MAX_CTL)
		return NULL;
	c = &fn->c[fn->n_ctl++];
	udi_memset(c, 0, sizeof *c);
	c->usage = usage;
	c->tkind = tkind;
	c->target = target;
	c->type = type;
	c->flags = flags;
	c->kind = kind;
	c->nval = 1;
	c->max = 1;
	c->step = 1;
	return c;
}

static udi_sbit32_t
db_round(udi_sbit32_t v, udi_sbit32_t min, udi_sbit32_t max,
	 udi_sbit32_t step)
{
	udi_sbit32_t n;

	if (v < min)
		v = min;
	if (v > max)
		v = max;
	n = (v - min + step / 2) / step;
	return min + n * step;
}

/* a gain control on amp a */
static hda_ctl_t *
ctl_amp(hda_func_t *fn, udi_ubit16_t usage, udi_ubit8_t tkind,
	udi_ubit16_t target, const hda_amp_t *a, udi_ubit8_t aidx,
	udi_sbit32_t init)
{
	udi_ubit32_t cap = amp_cap(fn, a->nid, a->dir);
	hda_w_t *w = w_of(fn, a->nid);
	hda_ctl_t *c;
	udi_sbit32_t st = amp_step(cap);

	c = ctl_new(fn, usage, tkind, target, UDI_X_AUDIO_CT_DB,
		    UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE, K_AMP);
	if (c == NULL)
		return NULL;
	c->nid = a->nid;
	c->adir = a->dir;
	c->aidx = aidx;
	c->ampcap = cap;
	c->step = st;
	c->min = -(udi_sbit32_t)AC_OFFSET(cap) * st;
	c->max = ((udi_sbit32_t)AC_NSTEPS(cap) -
		  (udi_sbit32_t)AC_OFFSET(cap)) * st;
	if (w->caps & WC_STEREO) {
		c->nval = 2;
		c->flags |= UDI_X_AUDIO_CF_PER_CHANNEL;
	}
	c->val[0] = c->val[1] = db_round(init, c->min, c->max, c->step);
	return c;
}

static void
parse_controls(hda_func_t *fn)
{
	hda_amp_t am[HDA_MAX_TERM][AMP_MAX];
	int na[HDA_MAX_TERM];
	hda_ep_t *e;
	hda_term_t *t;
	hda_ctl_t *c;
	hda_w_t *pw;
	udi_ubit32_t cap, vr;
	int i, j, k, x, ok, first, out, found;

	for (i = 0; i < fn->n_term; i++)
		na[i] = path_amps(fn, &fn->t[i], am[i]);
	for (x = 0; x < fn->n_ep; x++) {
		e = &fn->ep[x];
		out = e->dir == UDI_X_AUDIO_DIR_PLAYBACK;
		first = -1;
		for (i = 0; i < fn->n_term; i++)
			if (e->terminals & (1UL << i)) {
				first = i;
				break;
			}
		if (first < 0)
			continue;
		/* VOLUME: the first stepped amp every terminal shares */
		found = 0;
		for (k = 0; k < na[first] && !found; k++) {
			cap = amp_cap(fn, am[first][k].nid, am[first][k].dir);
			if (AC_NSTEPS(cap) == 0)
				continue;
			ok = 1;
			for (i = first + 1; i < fn->n_term; i++)
				if ((e->terminals & (1UL << i)) &&
				    !amp_in(am[i], na[i], &am[first][k], !out))
					ok = 0;
			if (!ok)
				continue;
			found = 1;
			c = ctl_amp(fn, UDI_X_AUDIO_CU_VOLUME,
				    UDI_X_AUDIO_TGT_ENDPOINT, (udi_ubit16_t)x,
				    &am[first][k],
				    (udi_ubit8_t)(out || am[first][k].dir ?
						  am[first][k].idx : 0xFF),
				    out ? HDA_INIT_DB : 0);
			if (c != NULL && !out && (cap & AC_MUTE)) {
				/* capture: a mute on the same amp */
				hda_ctl_t *m = ctl_new(fn, UDI_X_AUDIO_CU_MUTE,
					UDI_X_AUDIO_TGT_ENDPOINT,
					(udi_ubit16_t)x, UDI_X_AUDIO_CT_BOOL,
					UDI_X_AUDIO_CF_READ |
					UDI_X_AUDIO_CF_WRITE, K_AMPMUTE);
				if (m != NULL) {
					m->nid = c->nid;
					m->adir = c->adir;
					m->aidx = c->aidx;
					m->ampcap = cap;
				}
			}
		}
		if (!found)
			/* per terminal: the first stepped amp of each */
			for (i = 0; i < fn->n_term; i++) {
				if (!(e->terminals & (1UL << i)))
					continue;
				for (k = 0; k < na[i]; k++)
					if (AC_NSTEPS(amp_cap(fn, am[i][k].nid,
							am[i][k].dir))) {
						ctl_amp(fn,
						    UDI_X_AUDIO_CU_VOLUME,
						    UDI_X_AUDIO_TGT_TERMINAL,
						    (udi_ubit16_t)i, &am[i][k],
						    am[i][k].idx,
						    out ? HDA_INIT_DB : 0);
						break;
					}
			}
		/* INPUT_SELECT */
		if (!out && (e->terminals & (e->terminals - 1))) {
			c = ctl_new(fn, UDI_X_AUDIO_CU_INPUT_SELECT,
				    UDI_X_AUDIO_TGT_ENDPOINT, (udi_ubit16_t)x,
				    UDI_X_AUDIO_CT_ENUM,
				    UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE,
				    K_INSEL);
			if (c != NULL) {
				c->max = 31;
				c->val[0] = e->sel;
				e->sel_ctl = (udi_ubit16_t)(c - fn->c);
			}
		}
	}
	for (i = 0; i < fn->n_term; i++) {
		t = &fn->t[i];
		pw = w_of(fn, t->pin);
		if (t->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
			/* MUTE: the last mute-capable amp no other output
			 * terminal shares, else the pin's out enable */
			t->mute_kind = MK_PINCTL;
			for (k = na[i] - 1; k >= 0; k--) {
				cap = amp_cap(fn, am[i][k].nid, am[i][k].dir);
				if (!(cap & AC_MUTE))
					continue;
				ok = 1;
				for (j = 0; j < fn->n_term; j++)
					if (j != i && fn->t[j].dir ==
					    UDI_X_AUDIO_DIR_PLAYBACK &&
					    amp_in(am[j], na[j], &am[i][k], 0))
						ok = 0;
				if (ok) {
					t->mute_kind = MK_AMP;
					t->mute_nid = am[i][k].nid;
					t->mute_dir = am[i][k].dir;
					t->mute_idx = am[i][k].idx;
					break;
				}
			}
			c = ctl_new(fn, UDI_X_AUDIO_CU_MUTE,
				    UDI_X_AUDIO_TGT_TERMINAL, (udi_ubit16_t)i,
				    UDI_X_AUDIO_CT_BOOL, UDI_X_AUDIO_CF_READ |
				    UDI_X_AUDIO_CF_WRITE | UDI_X_AUDIO_CF_EVENT,
				    K_MUTE);
			if (c != NULL)
				t->mute_ctl = (udi_ubit16_t)(c - fn->c);
		} else {
			/* BOOST: the pin's input amp */
			if ((pw->caps & WC_IN_AMP) &&
			    AC_NSTEPS(pw->ampin)) {
				hda_amp_t b;

				b.nid = pw->nid;
				b.dir = 0;
				b.idx = 0;
				for (j = 0; j < fn->n_ctl; j++)
					if (fn->c[j].kind == K_AMP &&
					    fn->c[j].nid == b.nid &&
					    fn->c[j].adir == 0)
						break;
				if (j == fn->n_ctl)
					ctl_amp(fn, UDI_X_AUDIO_CU_BOOST,
						UDI_X_AUDIO_TGT_TERMINAL,
						(udi_ubit16_t)i, &b, 0, 0);
			}
			/* MIC_BIAS: VRef levels beyond Hi-Z */
			vr = PC_VREF(pw->pincap);
			if (vr & 0x36) {
				c = ctl_new(fn, UDI_X_AUDIO_CU_MIC_BIAS,
					    UDI_X_AUDIO_TGT_TERMINAL,
					    (udi_ubit16_t)i,
					    UDI_X_AUDIO_CT_ENUM,
					    UDI_X_AUDIO_CF_READ |
					    UDI_X_AUDIO_CF_WRITE, K_VREF);
				if (c != NULL) {
					c->max = 4;
					c->nid = pw->nid;
					c->ampcap = vr;
					if (t->usage != UDI_X_AUDIO_TT_MIC &&
					    t->usage != UDI_X_AUDIO_TT_MIC_ARRAY)
						c->val[0] = 0;
					else if (vr & 0x10)
						c->val[0] = 3;	/* 80% */
					else if (vr & 0x02)
						c->val[0] = 1;	/* 50% */
					else if (vr & 0x20)
						c->val[0] = 4;
					else
						c->val[0] = 0;
				}
			}
		}
		if (t->flags & UDI_X_AUDIO_TF_JACK_DETECT) {
			c = ctl_new(fn, UDI_X_AUDIO_CU_JACK_PRESENT,
				    UDI_X_AUDIO_TGT_TERMINAL, (udi_ubit16_t)i,
				    UDI_X_AUDIO_CT_BOOL, UDI_X_AUDIO_CF_READ |
				    UDI_X_AUDIO_CF_EVENT, K_JACK);
			if (c != NULL)
				t->jack_ctl = (udi_ubit16_t)(c - fn->c);
		}
		if (t->hp) {
			c = ctl_new(fn, UDI_X_AUDIO_CU_AUTO_MUTE,
				    UDI_X_AUDIO_TGT_TERMINAL, (udi_ubit16_t)i,
				    UDI_X_AUDIO_CT_BOOL, UDI_X_AUDIO_CF_READ |
				    UDI_X_AUDIO_CF_WRITE, K_AUTOMUTE);
			t->automute_ctl_on = (udi_ubit8_t)!(fn->qflags &
							   Q_NO_AUTOMUTE);
			if (c != NULL)
				c->val[0] = t->automute_ctl_on;
		}
	}
}

/* capture selection: which mixer inputs are open */
static void
sel_masks(hda_func_t *fn)
{
	hda_term_t *t;
	hda_w_t *w;
	int i, k;

	for (i = 0; i < fn->nw; i++)
		fn->w[i].selmask = 0;
	for (i = 0; i < fn->n_term; i++) {
		t = &fn->t[i];
		if (t->dir != UDI_X_AUDIO_DIR_CAPTURE ||
		    fn->ep[t->ep].sel != i)
			continue;
		for (k = 0; k < t->plen - 1; k++) {
			w = w_of(fn, t->path[k]);
			if (w->type == WT_MIXER)
				w->selmask |= 1UL << t->cidx[k];
		}
	}
}

static void
parse_func(hda_rdata_t *rd, hda_func_t *fn)
{
	hda_ep_t *e;
	int i;

	(void)rd;
	quirk_func_pincfg(rd, fn);
	parse_terminals(fn);
	parse_controls(fn);
	sel_masks(fn);
	/* every endpoint's terminal range must fit the 32-bit masks */
	for (i = 0; i < fn->n_ep; i++) {
		e = &fn->ep[i];
		if (e->formats == 0)
			udi_debug_printf("hda: codec %d: converter 0x%02x "
					 "offers no S16 at 44.1/48 kHz\n",
					 (int)fn->codec, (int)e->conv);
	}
}

/* ---- dump (always a summary; HDA_PROBE_ONLY: everything) ---------------- */

static const char *
wtype_name(udi_ubit8_t t)
{
	static const char *n[16] = {
		"audio-out", "audio-in", "mixer", "selector", "pin", "power",
		"volume-knob", "beep", "?8", "?9", "?a", "?b", "?c", "?d",
		"?e", "vendor"
	};

	return n[t & 0xF];
}

static void
dump_func(hda_rdata_t *rd, hda_func_t *fn)
{
	hda_w_t *w;
	hda_term_t *t;
	hda_ep_t *e;
	hda_ctl_t *c;
	int i, k;

	udi_debug_printf("hda: codec %d AFG 0x%02x: %04x:%04x rev 0x%08x "
			 "subsystem 0x%08x, widgets 0x%02x..0x%02x\n",
			 (int)fn->codec, (int)fn->nid,
			 (unsigned)(fn->vid >> 16), (unsigned)(fn->vid & 0xFFFF),
			 (unsigned)fn->rev, (unsigned)fn->ssid,
			 (int)fn->wstart, (int)(fn->wstart + fn->nw - 1));
	if (HDA_PROBE_ONLY) {
		/* (the env's debug printf cuts a call at ~96 bytes) */
		udi_debug_printf("hda-probe: afg caps 0x%08x pcm 0x%08x "
				 "formats 0x%08x\n", (unsigned)fn->afgcap,
				 (unsigned)fn->pcm, (unsigned)fn->fmts);
		udi_debug_printf("hda-probe: afg amp-in 0x%08x amp-out "
				 "0x%08x power 0x%08x gpio 0x%08x\n",
				 (unsigned)fn->ampin, (unsigned)fn->ampout,
				 (unsigned)fn->pwr, (unsigned)fn->gpiocnt);
		for (i = 0; i < fn->nw; i++) {
			w = &fn->w[i];
			udi_debug_printf("hda-probe: nid 0x%02x %-11s caps "
					 "0x%08x", (int)w->nid,
					 wtype_name(w->type),
					 (unsigned)w->caps);
			if (w->type == WT_PIN)
				udi_debug_printf(" pincap 0x%08x config "
						 "0x%08x", (unsigned)w->pincap,
						 (unsigned)w->defcfg_hw);
			if (w->caps & WC_IN_AMP)
				udi_debug_printf(" amp-in 0x%08x",
						 (unsigned)w->ampin);
			if (w->caps & WC_OUT_AMP)
				udi_debug_printf(" amp-out 0x%08x",
						 (unsigned)w->ampout);
			if (w->type == WT_AUDIO_OUT || w->type == WT_AUDIO_IN)
				udi_debug_printf(" pcm 0x%08x fmt 0x%08x",
						 (unsigned)w->pcm,
						 (unsigned)w->fmts);
			if (w->conn_len) {
				udi_debug_printf(" conn(%d):", (int)w->conn_len);
				for (k = 0; k < w->nconn; k++)
					udi_debug_printf(" %02x",
							 (int)w->conn[k]);
			}
			udi_debug_printf("\n");
		}
	}
	for (i = 0; i < fn->n_ep; i++) {
		e = &fn->ep[i];
		udi_debug_printf("hda: endpoint %d: %s converter 0x%02x, "
				 "terminals 0x%x, %d ch, rates 0x%x, delay "
				 "%d\n", i, e->dir ? "capture" : "playback",
				 (int)e->conv, (unsigned)e->terminals,
				 (int)e->ch_max, (unsigned)e->rates,
				 (int)e->hw_delay);
	}
	for (i = 0; i < fn->n_term; i++) {
		t = &fn->t[i];
		udi_debug_printf("hda: terminal %d: pin 0x%02x usage 0x%04x "
				 "loc 0x%02x group %d.%d flags 0x%x path",
				 i, (int)t->pin, (unsigned)t->usage,
				 (int)t->loc, (int)t->group, (int)t->seq,
				 (unsigned)t->flags);
		for (k = 0; k < t->plen; k++)
			udi_debug_printf(" %02x[%d]", (int)t->path[k],
					 (int)t->cidx[k]);
		udi_debug_printf("\n");
	}
	if (HDA_PROBE_ONLY)
		for (i = 0; i < fn->n_ctl; i++) {
			c = &fn->c[i];
			udi_debug_printf("hda-probe: control %d: usage %d "
					 "target %d.%d nid 0x%02x %s idx %d "
					 "range %d..%d step %d\n", i,
					 (int)c->usage, (int)c->tkind,
					 (int)c->target, (int)c->nid,
					 c->adir ? "out" : "in", (int)c->aidx,
					 (int)c->min, (int)c->max,
					 (int)c->step);
		}
	(void)rd;
}

/* ---- programming --------------------------------------------------------- */

/* the gain and mute an amp should have now */
static void
amp_state(hda_func_t *fn, udi_ubit8_t nid, udi_ubit8_t dir, udi_ubit8_t idx,
	  int ch, udi_ubit32_t *gain, int *mute)
{
	hda_w_t *w = w_of(fn, nid);
	udi_ubit32_t cap = dir ? w->ampout : w->ampin;
	hda_ctl_t *c;
	hda_term_t *t;
	udi_sbit32_t g;
	int i;

	*gain = AC_OFFSET(cap);
	*mute = 0;
	if (!dir && w->type == WT_MIXER &&
	    !((w->outmask | w->selmask) & (1UL << idx)))
		*mute = 1;		/* a mixer input nobody uses */
	for (i = 0; i < fn->n_ctl; i++) {
		c = &fn->c[i];
		if (c->nid != nid || c->adir != dir ||
		    (c->aidx != idx && c->aidx != 0xFF))
			continue;
		if (c->kind == K_AMP) {
			g = (udi_sbit32_t)AC_OFFSET(cap) +
			    c->val[ch < c->nval ? ch : 0] / c->step;
			if (g < 0)
				g = 0;
			if (g > (udi_sbit32_t)AC_NSTEPS(cap))
				g = (udi_sbit32_t)AC_NSTEPS(cap);
			*gain = (udi_ubit32_t)g;
		} else if (c->kind == K_AMPMUTE && c->val[0])
			*mute = 1;
	}
	for (i = 0; i < fn->n_term; i++) {
		t = &fn->t[i];
		if (t->mute_kind == MK_AMP && t->mute_nid == nid &&
		    t->mute_dir == dir && t->mute_idx == idx && t->eff_mute)
			*mute = 1;
	}
	if (!(cap & AC_MUTE))
		*mute = 0;
}

static void
amp_emit(hda_rdata_t *rd, hda_func_t *fn, udi_ubit8_t nid, udi_ubit8_t dir,
	 udi_ubit8_t idx)
{
	hda_w_t *w = w_of(fn, nid);
	udi_ubit32_t gl, gr, base;
	int ml, mr;

	if (w == NULL || !(w->caps & (dir ? WC_OUT_AMP : WC_IN_AMP)))
		return;
	amp_state(fn, nid, dir, idx, 0, &gl, &ml);
	amp_state(fn, nid, dir, idx, 1, &gr, &mr);
	base = (dir ? AMP_SET_OUT : AMP_SET_IN) | AMP_SET_INDEX(idx);
	if (!(w->caps & WC_STEREO) || (gl == gr && ml == mr))
		vb_add4(rd, fn->codec, nid, V4_SET_AMP, base | AMP_SET_LEFT |
			AMP_SET_RIGHT | gl | (ml ? AMP_MUTE : 0));
	else {
		vb_add4(rd, fn->codec, nid, V4_SET_AMP, base | AMP_SET_LEFT |
			gl | (ml ? AMP_MUTE : 0));
		vb_add4(rd, fn->codec, nid, V4_SET_AMP, base | AMP_SET_RIGHT |
			gr | (mr ? AMP_MUTE : 0));
	}
}

static udi_ubit8_t
vref_bits(udi_sbit32_t v)
{
	static const udi_ubit8_t b[5] = { 0, 1, 2, 4, 5 };

	return b[v < 0 || v > 4 ? 0 : v];
}

static udi_ubit8_t
pinctl_now(hda_func_t *fn, hda_term_t *t)
{
	udi_ubit8_t v = t->pinctl;
	int i;

	if (t->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
		if (t->mute_kind == MK_PINCTL && t->eff_mute)
			v &= (udi_ubit8_t)~(PINCTL_OUT_EN | PINCTL_HP_EN);
		return v;
	}
	for (i = 0; i < fn->n_ctl; i++)
		if (fn->c[i].kind == K_VREF && fn->c[i].nid == t->pin)
			v |= vref_bits(fn->c[i].val[0]);
	return v;
}

/* a terminal's mute realisation */
static void
mute_emit(hda_rdata_t *rd, hda_func_t *fn, hda_term_t *t)
{
	if (t->mute_kind == MK_AMP)
		amp_emit(rd, fn, t->mute_nid, t->mute_dir, t->mute_idx);
	else if (t->mute_kind == MK_PINCTL)
		vb_add(rd, fn->codec, t->pin, V_SET_PIN_CTL,
		       pinctl_now(fn, t));
}

/* verbs a terminal's path needs (at most about 3 per path widget plus
 * the inputs of its mixers) */
static void
path_emit(hda_rdata_t *rd, hda_func_t *fn, hda_term_t *t, int powered)
{
	hda_w_t *w;
	int i, j, out = t->dir == UDI_X_AUDIO_DIR_PLAYBACK;
	int sel = !out && fn->ep[t->ep].sel == (t - fn->t);

	for (i = 0; i < t->plen; i++) {
		w = w_of(fn, t->path[i]);
		if (powered && i > 0 && (w->caps & WC_POWER_CNTRL))
			vb_add(rd, fn->codec, w->nid, V_SET_POWER, 0);
		if (w->type == WT_MIXER) {
			for (j = 0; j < w->nconn; j++)
				amp_emit(rd, fn, w->nid, 0, (udi_ubit8_t)j);
		} else if (w->nconn > 1 && (out ? i > 0 : i < t->plen - 1) &&
			   (out || sel))
			vb_add(rd, fn->codec, w->nid, V_SET_CONN_SEL,
			       t->cidx[i]);
		if (w->type != WT_MIXER) {
			if (w->type == WT_AUDIO_IN)
				for (j = 0; j < (w->nconn ? w->nconn : 1); j++)
					amp_emit(rd, fn, w->nid, 0,
						 (udi_ubit8_t)j);
			else if (i > 0 && out)
				amp_emit(rd, fn, w->nid, 0, t->cidx[i]);
			else if (w->type == WT_PIN && !out)
				amp_emit(rd, fn, w->nid, 0, 0);
		}
		amp_emit(rd, fn, w->nid, 1, 0);
	}
	w = w_of(fn, t->pin);
	vb_add(rd, fn->codec, t->pin, V_SET_PIN_CTL, pinctl_now(fn, t));
	if (out && (w->pincap & PC_EAPD))
		vb_add(rd, fn->codec, t->pin, V_SET_EAPD,
		       (fn->qflags & Q_EAPD_INVERT) ? 0 : 0x02);
}

#define PROG_ROOM	56	/* verbs one item may need */

/*
 * Program function fn from item *cur on, while the batch has room.
 * Items: 0 AFG power, GPIO, quirk verbs; 1..n_term the paths; then the
 * jack unsolicited enables and the converters' power-down.  1 when
 * every item is in a batch.
 */
static int
prog_func(hda_rdata_t *rd, hda_func_t *fn, udi_ubit16_t *cur)
{
	hda_term_t *t;
	hda_w_t *w;
	int i;

	for (;; (*cur)++) {
		if (!vb_room(rd, PROG_ROOM))
			return 0;
		if (*cur == 0) {
			vb_add(rd, fn->codec, fn->nid, V_SET_POWER, 0);
			if (fn->gpio_mask) {
				vb_add(rd, fn->codec, fn->nid, V_SET_GPIO_MASK,
				       fn->gpio_mask);
				vb_add(rd, fn->codec, fn->nid, V_SET_GPIO_DIR,
				       fn->gpio_dir);
				vb_add(rd, fn->codec, fn->nid, V_SET_GPIO_DATA,
				       fn->gpio_data);
			}
			quirk_func_verbs(rd, fn);
		} else if (*cur <= fn->n_term) {
			t = &fn->t[*cur - 1];
			path_emit(rd, fn, t, 1);
		} else if (*cur == fn->n_term + 1) {
			for (i = 0; i < fn->n_term && i < 15; i++) {
				t = &fn->t[i];
				w = w_of(fn, t->pin);
				if (!(t->flags & UDI_X_AUDIO_TF_JACK_DETECT) ||
				    !(w->caps & WC_UNSOL) ||
				    (fn->qflags & Q_NO_UNSOL) || !rd->corb_up)
					continue;
				t->unsol = 1;
				vb_add(rd, fn->codec, t->pin, V_SET_UNSOL,
				       0x80 | (fn->index << 4) |
				       (i + 1));
			}
			for (i = 0; i < fn->n_ep; i++) {
				w = w_of(fn, fn->ep[i].conv);
				if (w->caps & WC_POWER_CNTRL)
					vb_add(rd, fn->codec, w->nid,
					       V_SET_POWER, 3);
			}
		} else
			return 1;
	}
}

/* ---- jacks and auto-mute ------------------------------------------------- */

/* Pin Sense for the jack terminals in mask; 1 if any verb was added */
static int
sense_func(hda_rdata_t *rd, hda_func_t *fn, udi_ubit16_t mask)
{
	hda_term_t *t;
	udi_ubit16_t v;
	int i, any = 0;

	for (i = 0; i < fn->n_term; i++) {
		t = &fn->t[i];
		if (!(t->flags & UDI_X_AUDIO_TF_JACK_DETECT) ||
		    !(mask & (1U << i)) || !vb_room(rd, 2))
			continue;
		if (w_of(fn, t->pin)->pincap & PC_TRIGGER) {
			v = vb_add(rd, fn->codec, t->pin, V_EXEC_PIN_SENSE, 0);
			vt(rd, v, 0, (udi_ubit8_t)i, 0);
		}
		v = vb_add(rd, fn->codec, t->pin, V_GET_PIN_SENSE, 0);
		vt(rd, v, 0, (udi_ubit8_t)i, 1);
		any = 1;
	}
	return any;
}

/* recompute auto-mute; the terminals whose effective mute changed */
static udi_ubit32_t
automute_eval(hda_func_t *fn)
{
	hda_term_t *o, *h;
	udi_ubit32_t changed = 0;
	int i, j, k, am, alone;

	for (i = 0; i < fn->n_term; i++) {
		o = &fn->t[i];
		if (o->dir != UDI_X_AUDIO_DIR_PLAYBACK)
			continue;
		am = 0;
		for (j = 0; j < fn->n_term && !o->hp; j++) {
			h = &fn->t[j];
			if (j == i || !h->hp || !h->present ||
			    !h->automute_ctl_on)
				continue;
			alone = 1;
			for (k = 0; k < fn->n_term; k++)
				if (k != j && fn->t[k].group == h->group &&
				    fn->t[k].dir == UDI_X_AUDIO_DIR_PLAYBACK)
					alone = 0;
			if ((h->group != 0 && o->group == h->group) ||
			    ((alone || h->group == 0) &&
			     (o->flags & UDI_X_AUDIO_TF_FIXED)))
				am = 1;
		}
		o->auto_muted = (udi_boolean_t)am;
		if ((o->user_mute || am) != o->eff_mute) {
			o->eff_mute = (udi_boolean_t)(o->user_mute || am);
			changed |= 1UL << i;
		}
	}
	return changed;
}

static void
sense_collect(hda_rdata_t *rd, hda_func_t *fn, int notify)
{
	hda_term_t *t;
	udi_ubit16_t i;
	udi_boolean_t p;

	for (i = 0; i < rd->vb.n; i++) {
		if (rd->vt_k[i] != 1 || !rd->vb.ok[i])
			continue;
		t = &fn->t[rd->vt_w[i]];
		p = (rd->vb.resp[i] & 0x80000000UL) != 0;
		if (p == t->present)
			continue;
		t->present = p;
		if (p)
			t->flags |= UDI_X_AUDIO_TF_PRESENT;
		else
			t->flags &= (udi_ubit8_t)~UDI_X_AUDIO_TF_PRESENT;
		DPRINTF(("hda: terminal %d %s\n", (int)rd->vt_w[i],
			 p ? "plugged" : "unplugged"));
		if (notify && t->jack_ctl != UDI_X_AUDIO_NONE)
			ev_post(fn, UDI_X_AUDIO_EV_JACK, t->jack_ctl, p, 0);
	}
}

/* emit the mute of each terminal in changed */
static void
mutes_emit(hda_rdata_t *rd, hda_func_t *fn, udi_ubit32_t changed)
{
	int i;

	for (i = 0; i < fn->n_term; i++)
		if (changed & (1UL << i))
			mute_emit(rd, fn, &fn->t[i]);
}

/* EV_CONTROL for each terminal in changed (once its verbs are done) */
static void
mutes_notify(hda_func_t *fn, udi_ubit32_t changed)
{
	int i;

	for (i = 0; i < fn->n_term; i++)
		if ((changed & (1UL << i)) &&
		    fn->t[i].mute_ctl != UDI_X_AUDIO_NONE)
			ev_post(fn, UDI_X_AUDIO_EV_CONTROL, fn->t[i].mute_ctl,
				fn->t[i].eff_mute, 0);
}

static void jack_job_collect(hda_rdata_t *rd);

/* J_JACK: sense every jack of the function, report, auto-mute */
static void
jack_job(hda_rdata_t *rd)
{
	hda_func_t *fn = rd->func[job_cur(rd)->arg];

	vb_reset(rd);
	if (rd->js_step == 0) {
		if (!rd->up || !sense_func(rd, fn, 0xFFFF)) {
			job_done(rd);
			return;
		}
	} else {
		rd->js_mask = (udi_ubit16_t)automute_eval(fn);
		mutes_emit(rd, fn, rd->js_mask);
		if (rd->vb.n == 0) {
			job_done(rd);
			return;
		}
	}
	vb_send(rd, jack_job_collect);
}

static void
jack_job_collect(hda_rdata_t *rd)
{
	hda_func_t *fn = rd->func[job_cur(rd)->arg];

	if (rd->js_step++ == 0) {
		sense_collect(rd, fn, 1);
		jack_job(rd);
		return;
	}
	mutes_notify(fn, rd->js_mask);
	job_done(rd);
}

/* ---- control requests (J_CTL) -------------------------------------------- */

static void ctl_job_done(hda_rdata_t *rd);

static hda_func_t *func_of_cb(udi_cb_t *gcb);

static void
ctl_ack(udi_x_audio_control_cb_t *cb, udi_status_t status)
{
	udi_x_audio_control_ack(cb, status);
}

static void
ctl_fill_info(hda_func_t *fn, udi_x_audio_control_cb_t *cb)
{
	hda_ctl_t *c = &fn->c[cb->id];
	int i;

	cb->usage = c->usage;
	cb->target_kind = c->tkind;
	cb->type = c->type;
	cb->target = c->target;
	cb->flags = c->flags;
	cb->n_values = c->nval;
	cb->min = c->min;
	cb->max = c->max;
	cb->step = c->step;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = i < c->nval ? c->val[i] : 0;
}

/* the value a GET reports (MUTE: the effective state) */
static void
ctl_fill_value(hda_func_t *fn, udi_x_audio_control_cb_t *cb)
{
	hda_ctl_t *c = &fn->c[cb->id];
	int i;

	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = i < c->nval ? c->val[i] : 0;
	if (c->kind == K_MUTE)
		cb->value[0] = fn->t[c->target].eff_mute;
	if (c->kind == K_JACK)
		cb->value[0] = fn->t[c->target].present;
}

static void
ctl_job(hda_rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb = job_cur(rd)->ptr;
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_ctl_t *c = &fn->c[cb->id];
	hda_term_t *t;
	hda_ep_t *e;
	udi_sbit32_t v;
	udi_ubit32_t changed;
	int i, mute_term = -1;

	vb_reset(rd);
	rd->js_mask = 0;
	if (cb->op == UDI_X_AUDIO_CTL_GET) {
		if (c->kind == K_JACK && !fn->t[c->target].unsol) {
			/* polled jack: read it now */
			sense_func(rd, fn, (udi_ubit16_t)(1U << c->target));
			vb_send(rd, ctl_job_done);
			return;
		}
		ctl_fill_value(fn, cb);
		ctl_ack(cb, UDI_OK);
		job_done(rd);
		return;
	}
	/* SET: validate, store, emit */
	switch (c->kind) {
	case K_AMP:
		for (i = 0; i < c->nval; i++)
			c->val[i] = db_round(cb->value[(c->flags &
				UDI_X_AUDIO_CF_PER_CHANNEL) ? i : 0],
				c->min, c->max, c->step);
		if (c->aidx == 0xFF) {
			hda_w_t *w = w_of(fn, c->nid);

			for (i = 0; i < (w->nconn ? w->nconn : 1); i++)
				amp_emit(rd, fn, c->nid, c->adir,
					 (udi_ubit8_t)i);
		} else
			amp_emit(rd, fn, c->nid, c->adir, c->aidx);
		break;
	case K_AMPMUTE:
		c->val[0] = cb->value[0] != 0;
		if (c->aidx == 0xFF) {
			hda_w_t *w = w_of(fn, c->nid);

			for (i = 0; i < (w->nconn ? w->nconn : 1); i++)
				amp_emit(rd, fn, c->nid, c->adir,
					 (udi_ubit8_t)i);
		} else
			amp_emit(rd, fn, c->nid, c->adir, c->aidx);
		break;
	case K_MUTE:
		t = &fn->t[c->target];
		t->user_mute = cb->value[0] != 0;
		c->val[0] = t->user_mute;
		mute_term = c->target;
		mutes_emit(rd, fn, automute_eval(fn));
		break;
	case K_AUTOMUTE:
		t = &fn->t[c->target];
		t->automute_ctl_on = (udi_ubit8_t)(cb->value[0] != 0);
		c->val[0] = t->automute_ctl_on;
		changed = automute_eval(fn);
		rd->js_mask = (udi_ubit16_t)changed;
		mutes_emit(rd, fn, changed);
		break;
	case K_VREF:
		v = cb->value[0];
		if (v < 0 || v > 4 || !(c->ampcap & (1U << vref_bits(v))) ||
		    (v == 0 && !(c->ampcap & 1))) {
			ctl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			job_done(rd);
			return;
		}
		c->val[0] = v;
		for (i = 0; i < fn->n_term; i++)
			if (fn->t[i].pin == c->nid)
				vb_add(rd, fn->codec, c->nid, V_SET_PIN_CTL,
				       pinctl_now(fn, &fn->t[i]));
		break;
	case K_INSEL:
		v = cb->value[0];
		e = &fn->ep[c->target];
		if (v < 0 || v > 31 || !(e->terminals & (1UL << v))) {
			ctl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			job_done(rd);
			return;
		}
		e->sel = (udi_ubit8_t)v;
		c->val[0] = v;
		sel_masks(fn);
		/* the selected path: its selectors, and its mixers' inputs
		 * (the others' are closed by the new masks) */
		path_emit(rd, fn, &fn->t[v], 0);
		break;
	default:
		ctl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);	/* read-only */
		job_done(rd);
		return;
	}
	(void)mute_term;
	ctl_fill_value(fn, cb);
	vb_send(rd, ctl_job_done);
}

static void
ctl_job_done(hda_rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb = job_cur(rd)->ptr;
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));

	if (cb->op == UDI_X_AUDIO_CTL_GET)
		sense_collect(rd, fn, 1);
	ctl_fill_value(fn, cb);
	ctl_ack(cb, rd->vb.got == rd->vb.n ? UDI_OK :
		UDI_STAT_HW_PROBLEM);
	/* the mutes AUTO_MUTE changed, now that they are in the codec */
	mutes_notify(fn, rd->js_mask);
	job_done(rd);
}

/* ---- streams ------------------------------------------------------------- */

#define ST_ID(rd, st)	((udi_ubit16_t)((st) - (rd)->st))

static hda_stream_t *
stream_of(hda_rdata_t *rd, hda_func_t *fn, udi_ubit16_t id)
{
	hda_stream_t *st;

	if (id >= HDA_MAX_STREAMS)
		return NULL;
	st = &rd->st[id];
	if (st->state == S_FREE || rd->func[st->func] != fn)
		return NULL;
	return st;
}

static void
pos_add(hda_stream_t *st, udi_ubit32_t frames)
{
	udi_ubit32_t lo = st->pos_lo + frames;

	if (lo < st->pos_lo)
		st->pos_hi++;
	st->pos_lo = lo;
}

/* hardware position in the ring, bytes */
static udi_ubit32_t
hw_pos(hda_rdata_t *rd, hda_stream_t *st)
{
	udi_ubit32_t p;

	if (rd->qflags & Q_LPIB)
		p = st->lpib;
	else {
		udi_dma_mem_barrier(rd->ctl.dmah);
		p = get_le32((udi_ubit8_t *)rd->ctl.va + HDA_DPL_OFF +
			     8 * st->sd);
	}
	return p % (st->period_bytes * st->periods);
}

/* the slot the hardware is at */
static int
hw_slot(hda_rdata_t *rd, hda_stream_t *st)
{
	return (int)((hw_pos(rd, st) / st->period_bytes + st->base) %
		     st->periods);
}

/* frames since the first START, at the hardware position */
static void
pos_now(hda_rdata_t *rd, hda_stream_t *st, udi_ubit32_t *hi, udi_ubit32_t *lo)
{
	udi_ubit32_t in = 0, p, l;

	if (st->state == S_RUNNING) {
		p = hw_pos(rd, st);
		if ((p / st->period_bytes + st->base) % st->periods ==
		    st->done_slot)
			in = (p % st->period_bytes) / st->frame_bytes;
	}
	l = st->pos_lo + in;
	*hi = st->pos_hi + (l < st->pos_lo ? 1 : 0);
	*lo = l;
}

static void
silence(hda_stream_t *st, int slot)
{
	udi_memset(st->slot[slot].va, st->format == UDI_X_AUDIO_FMT_U8 ?
		   0x80 : 0, st->period_bytes);
}

static void
data_ack(hda_rdata_t *rd, hda_stream_t *st, udi_x_audio_data_cb_t *cb,
	 udi_status_t status, udi_ubit32_t frames)
{
	cb->frames = frames;
	cb->flags = 0;
	if (status == UDI_OK && st != NULL && st->discont) {
		cb->flags |= UDI_X_AUDIO_DF_DISCONT;
		st->discont = FALSE;
	}
	if (st != NULL) {
		cb->dir = st->dir;
		pos_now(rd, st, &cb->pos_hi, &cb->pos_lo);
	}
	cb->pos_time.sec = cb->pos_time.nsec = 0;	/* no env clock yet */
	udi_x_audio_data_ack(cb, status);
}

/* playback: copy the oldest queued buffer into slot */
static void
slot_fill(hda_stream_t *st, int slot)
{
	udi_x_audio_data_cb_t *cb = st->q[st->q_head];
	udi_size_t n = cb->buf != NULL ? cb->buf->buf_size : 0;

	st->q_head = (udi_ubit8_t)((st->q_head + 1) % HDA_SQ);
	st->q_n--;
	if (n > st->period_bytes)
		n = st->period_bytes;
	silence(st, slot);
	if (n > 0)
		udi_buf_read(cb->buf, 0, n, st->slot[slot].va);
	cb->frames = (udi_ubit32_t)(n / st->frame_bytes);
	st->slot_cb[slot] = cb;
	st->slot_state[slot] = SL_DATA;
}

/* playback: queued buffers into SPARE slots, in play order, from the
 * slot after the next one (the next one is committed at each IOC) */
static void
play_fill(hda_stream_t *st, int from)
{
	int k, s;

	for (k = from; k < st->periods && st->q_n > 0; k++) {
		s = (st->done_slot + k) % st->periods;
		if (st->slot_state[s] == SL_SPARE)
			slot_fill(st, s);
	}
}

/* does the ring still hold client data? */
static int
ring_data(hda_stream_t *st)
{
	int i;

	for (i = 0; i < st->periods; i++)
		if (st->slot_state[i] == SL_DATA)
			return 1;
	return 0;
}

static void cap_kick(hda_rdata_t *rd, hda_stream_t *st);
static void fclose_go(hda_rdata_t *rd, udi_status_t status);
static void stream_job_go(hda_rdata_t *rd, udi_status_t st);
static void stream_ack(hda_rdata_t *rd, udi_x_audio_stream_cb_t *cb,
		       hda_stream_t *st, udi_status_t status);
static void drain_check(hda_rdata_t *rd, hda_stream_t *st);

static void
stream_xrun(hda_rdata_t *rd, hda_stream_t *st)
{
	st->xruns++;
	ev_post(rd->func[st->func], UDI_X_AUDIO_EV_XRUN, ST_ID(rd, st),
		(udi_sbit32_t)st->period_frames, 0);
}

/* the periods the hardware finished since the last look */
static void
stream_advance(hda_rdata_t *rd, hda_stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	int cur, s, next;

	cur = hw_slot(rd, st);
	while (st->done_slot != cur) {
		s = st->done_slot;
		pos_add(st, st->period_frames);
		if (st->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
			cb = st->slot_cb[s];
			st->slot_cb[s] = NULL;
			st->slot_state[s] = SL_SPARE;
			silence(st, s);
			if (cb != NULL)
				data_ack(rd, st, cb, UDI_OK, cb->frames);
		} else {
			if (st->cap_n > 0 && st->cap_n >= st->periods - 1 -
			    (st->cap_busy ? 1 : 0)) {
				/* copy-out fell behind: the hardware is about
				 * to write over the oldest finished period */
				st->slot_state[st->cap_q[st->cap_head]] =
					SL_SPARE;
				st->cap_head = (udi_ubit8_t)((st->cap_head + 1) %
							     st->periods);
				st->cap_n--;
				/* the gap is before the next one, not before
				 * one that is being copied out */
				st->slot_state[st->cap_n > 0 ?
					       st->cap_q[st->cap_head] : s] =
					SL_GAP;
				stream_xrun(rd, st);
			}
			st->cap_q[(st->cap_head + st->cap_n) % st->periods] =
				(udi_ubit8_t)s;
			st->cap_n++;
		}
		st->done_slot = (udi_ubit8_t)((s + 1) % st->periods);
	}
	if (st->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
		/* commit the next slot: data, or silence (an underrun) */
		next = (cur + 1) % st->periods;
		if (st->slot_state[next] == SL_SPARE) {
			if (st->q_n > 0)
				slot_fill(st, next);
			else {
				st->slot_state[next] = SL_COMMIT;
				if (!st->draining && !st->last_seen) {
					st->discont = TRUE;
					stream_xrun(rd, st);
				}
			}
		}
		play_fill(st, 2);
		drain_check(rd, st);
	} else
		cap_kick(rd, st);
}

/*
 * The hardware has stopped, probably inside a period.  The model in QEMU
 * starts over at the first BDL entry when RUN is set again, other
 * controllers may go on where they were.  So START always sets up the
 * descriptor anew, and begins at the next period: this one ends here.  Its
 * buffer goes back with the frames that were played.  For capture the
 * frames are dropped and the slot is used again.  Even if there are none,
 * what the codec hears until the next START is lost, so the slot is marked.
 */
static void
stream_halt(hda_rdata_t *rd, hda_stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t in;
	int i, s;

	stream_advance(rd, st);
	in = (hw_pos(rd, st) % st->period_bytes) / st->frame_bytes;
	st->state = S_OPEN;
	st->halted = TRUE;
	pos_add(st, in);
	if (st->dir != UDI_X_AUDIO_DIR_PLAYBACK) {
		if (st->pos_hi != 0 || st->pos_lo != 0)
			st->slot_state[st->done_slot] = SL_GAP;
		return;
	}
	if (in > 0) {
		s = st->done_slot;
		cb = st->slot_cb[s];
		st->slot_cb[s] = NULL;
		st->slot_state[s] = SL_SPARE;
		silence(st, s);
		st->done_slot = (udi_ubit8_t)((s + 1) % st->periods);
		if (cb != NULL)
			data_ack(rd, st, cb, UDI_OK, in < cb->frames ? in :
				 cb->frames);
	}
	/* committed silence can take data again, unless data follows it */
	if (ring_data(st))
		return;
	for (i = 0; i < st->periods; i++)
		st->slot_state[i] = SL_SPARE;
}

static void
stream_service(hda_rdata_t *rd)
{
	int i;

	for (i = 0; i < HDA_MAX_STREAMS; i++)
		if (rd->st[i].state == S_RUNNING)
			stream_advance(rd, &rd->st[i]);
}

static void
lpib_done(hda_rdata_t *rd, udi_status_t st)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];
	int i;

	for (i = 0; i < HDA_MAX_STREAMS; i++)
		if (st == UDI_OK && rd->st[i].state == S_RUNNING)
			rd->st[i].lpib = s_val(e, rd->e_tmp[4 + i]);
	stream_service(rd);
	if (rd->unbind_mgmt != NULL) {
		rd->svc_pending = FALSE;
		if (rd->td_step <= TD_STREAMS)
			teardown_step(rd);
		return;
	}
	if (rd->svc_pending) {
		rd->svc_pending = FALSE;
		/* once more: an IOC came while we read */
		s_begin(e);
		for (i = 0; i < HDA_MAX_STREAMS; i++)
			rd->e_tmp[4 + i] = R32(e, HDA_SD(rd->st[i].sd) +
					       HDA_SD_LPIB);
		eng_run(e, rd->vm, 0, lpib_done);
	}
}

/* an IOC (or the tick): look at every running stream */
static void
service_kick(hda_rdata_t *rd)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];
	int i;

	if (!(rd->qflags & Q_LPIB)) {
		stream_service(rd);
		return;
	}
	if (e->busy) {
		rd->svc_pending = TRUE;
		return;
	}
	s_begin(e);
	for (i = 0; i < HDA_MAX_STREAMS; i++)
		rd->e_tmp[4 + i] = R32(e, HDA_SD(rd->st[i].sd) + HDA_SD_LPIB);
	eng_run(e, rd->vm, 0, lpib_done);
}

/* -- capture copy-out -- */

static void
cap_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_x_audio_data_cb_t *cb = UDI_MCB(gcb, udi_x_audio_data_cb_t);
	hda_rdata_t *rd = ((hda_chan_t *)gcb->context)->rd;
	hda_stream_t *st = &rd->st[cb->stream];

	cb->buf = new_buf;
	st->cap_busy = FALSE;
	st->cap_cb = NULL;
	data_ack(rd, st, cb, UDI_OK, st->period_frames);
	if (st->closing) {
		/* a FLUSH, CLOSE or unbind waited for this copy */
		st->closing = FALSE;
		if (job_cur(rd)->kind == J_STREAM && job_cur(rd)->arg == 2)
			fclose_go(rd, UDI_OK);
		else
			stream_job_go(rd, UDI_OK);
		return;
	}
	cap_kick(rd, st);
}

static void
cap_kick(hda_rdata_t *rd, hda_stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	int s;

	(void)rd;
	if (st->cap_busy || st->cap_n == 0 || st->q_n == 0)
		return;
	cb = st->q[st->q_head];
	st->q_head = (udi_ubit8_t)((st->q_head + 1) % HDA_SQ);
	st->q_n--;
	s = st->cap_q[st->cap_head];
	st->cap_head = (udi_ubit8_t)((st->cap_head + 1) % st->periods);
	st->cap_n--;
	if (st->slot_state[s] == SL_GAP) {
		st->slot_state[s] = SL_SPARE;
		st->discont = TRUE;
	}
	st->cap_busy = TRUE;
	st->cap_cb = cb;
	udi_dma_mem_barrier(st->slot[s].dmah);
	udi_buf_write(cap_done, UDI_GCB(cb), st->slot[s].va, st->period_bytes,
		      cb->buf, 0, cb->buf != NULL ? cb->buf->buf_size : 0,
		      rd->buf_path);
}

/* a DRAIN still waiting ends with result (STOP, FLUSH, CLOSE came) */
static void
drain_cancel(hda_rdata_t *rd, hda_stream_t *st, udi_status_t result)
{
	udi_x_audio_stream_cb_t *w = st->wait_cb;
	hda_job_t *j;
	int i;

	st->draining = FALSE;
	st->drain_ready = FALSE;
	if (w == NULL)
		return;
	st->wait_cb = NULL;
	/* its queued completion job must not touch the cb again */
	for (i = 0; i < rd->jq_n; i++) {
		j = &rd->jq[(rd->jq_head + i) % HDA_JOBQ];
		if (j->kind == J_STREAM && j->arg == 1 && j->ptr == w &&
		    !(i == 0 && rd->job_busy))
			j->kind = 0;
	}
	stream_ack(rd, w, st, result);
}

static void
drain_check(hda_rdata_t *rd, hda_stream_t *st)
{
	if (!st->draining || st->drain_ready || st->q_n > 0 || ring_data(st))
		return;
	/* everything was played: the DRAIN's stop runs as a job */
	st->drain_ready = TRUE;
	if (!job_push(rd, J_STREAM, 1, st->wait_cb))
		udi_debug_printf("hda: job queue full: drain stuck\n");
}

/* -- the stream job: one op at a time, serialised with all verbs -- */

#define SJ_ALLOC	0
#define SJ_VERBS	1
#define SJ_SD		2
#define SJ_ACK		3

static void stream_job_go(hda_rdata_t *rd, udi_status_t st);
static void stream_verbs_done(hda_rdata_t *rd);

static void
stream_ack(hda_rdata_t *rd, udi_x_audio_stream_cb_t *cb, hda_stream_t *st,
	   udi_status_t status)
{
	if (st != NULL) {
		pos_now(rd, st, &cb->pos_hi, &cb->pos_lo);
		cb->xruns = st->xruns;
	} else {
		cb->pos_hi = cb->pos_lo = 0;
		cb->xruns = 0;
	}
	/* no env clock yet (META_CATALOGUE.md 1.6); no mapped ring */
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	udi_x_audio_stream_ack(cb, status);
}

/* return every data cb the stream holds: ABORTED (FLUSH, CLOSE) or
 * TERMINATED (the client unbinds, or the region goes) */
static void
stream_abort_data(hda_rdata_t *rd, hda_stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	udi_status_t why = UDI_STAT_ABORTED;
	int i;

	if (rd->unbind_mgmt != NULL ||
	    rd->func[st->func]->child == CH_UNBINDING)
		why = UDI_STAT_TERMINATED;

	for (i = 0; i < st->periods; i++) {
		cb = st->slot_cb[i];
		st->slot_cb[i] = NULL;
		st->slot_state[i] = SL_SPARE;
		if (st->slot[i].va != NULL)
			silence(st, i);
		if (cb != NULL)
			data_ack(rd, st, cb, why, 0);
	}
	while (st->q_n > 0) {
		cb = st->q[st->q_head];
		st->q_head = (udi_ubit8_t)((st->q_head + 1) % HDA_SQ);
		st->q_n--;
		data_ack(rd, st, cb, why, 0);
	}
	st->cap_n = 0;
	st->cap_head = 0;
	st->last_seen = FALSE;
}

/* the ring as the hardware sees it, from the next slot to complete on */
static void
bdl_build(hda_stream_t *st)
{
	udi_ubit8_t *b = st->bdl.va;
	int i;

	st->base = st->done_slot;
	udi_memset(b, 0, HDA_BDLE_SIZE * st->periods);
	for (i = 0; i < st->periods; i++) {
		put_le32(b + HDA_BDLE_SIZE * i,
			 st->slot[(st->base + i) % st->periods].bus);
		put_le32(b + HDA_BDLE_SIZE * i + 4, 0);
		put_le32(b + HDA_BDLE_SIZE * i + 8, st->period_bytes);
		put_le32(b + HDA_BDLE_SIZE * i + 12, HDA_BDLE_IOC);
	}
	udi_dma_mem_barrier(st->bdl.dmah);
}

/* SD reset and programming (§3.3.35-§3.3.44; the stream is stopped) */
static void
s_sd_setup(hda_rdata_t *rd, hda_eng_t *e, hda_stream_t *st)
{
	udi_ubit32_t sd = HDA_SD(st->sd);

	W8(e, sd + HDA_SD_CTL0, HDA_SDCTL_SRST);
	POLL8(e, sd + HDA_SD_CTL0, HDA_SDCTL_SRST, HDA_SDCTL_SRST);
	W8(e, sd + HDA_SD_CTL0, 0);
	POLL8(e, sd + HDA_SD_CTL0, HDA_SDCTL_SRST, 0);
	W8(e, sd + HDA_SD_STS, HDA_SDSTS_BCIS | HDA_SDSTS_FIFOE |
	   HDA_SDSTS_DESE);
	W32(e, sd + HDA_SD_CBL, st->period_bytes * st->periods);
	W16(e, sd + HDA_SD_LVI, st->periods - 1U);
	W16(e, sd + HDA_SD_FMT, st->fmtword);
	W32(e, sd + HDA_SD_BDPL, st->bdl.bus);
	W32(e, sd + HDA_SD_BDPU, 0);
	W8(e, sd + HDA_SD_CTL2, (udi_ubit32_t)st->tag << 4);
	rd->e_tmp[8] = R16(e, sd + HDA_SD_FIFOS);
	st->done_slot = st->base;
	st->halted = FALSE;
	st->lpib = 0;
	/* The controller writes the position only while the stream runs.  Until
	 * then the entry holds where the descriptor's last stream stopped. */
	put_le32((udi_ubit8_t *)rd->ctl.va + HDA_DPL_OFF + 8 * st->sd, 0);
	udi_dma_mem_barrier(rd->ctl.dmah);
}

static void
s_sd_stop(hda_rdata_t *rd, hda_eng_t *e, hda_stream_t *st)
{
	udi_ubit32_t sd = HDA_SD(st->sd);

	W8(e, sd + HDA_SD_CTL0, 0);
	POLL8(e, sd + HDA_SD_CTL0, HDA_SDCTL_RUN, 0);
	rd->e_tmp[9] = R32(e, sd + HDA_SD_LPIB);
	W8(e, sd + HDA_SD_STS, HDA_SDSTS_BCIS | HDA_SDSTS_FIFOE |
	   HDA_SDSTS_DESE);
	RMW32(e, HDA_INTCTL, ~(1UL << st->sd), 0);
}

static void stream_abort_data(hda_rdata_t *rd, hda_stream_t *st);

static void
stream_free(hda_rdata_t *rd, hda_stream_t *st)
{
	int i;

	/* data that came in while a CLOSE ran is answered, not lost */
	stream_abort_data(rd, st);

	for (i = 0; i < st->periods; i++)
		if (st->slot[i].va != NULL) {
			udi_dma_free(st->slot[i].dmah);
			st->slot[i].va = NULL;
		}
	if (st->bdl.va != NULL) {
		udi_dma_free(st->bdl.dmah);
		st->bdl.va = NULL;
	}
	rd->sd_busy &= ~(1UL << st->sd);
	rd->tag_busy[st->dir] &= (udi_ubit16_t)~(1U << st->tag);
	if (rd->func[st->func]->ep[st->ep].stream == ST_ID(rd, st) + 1)
		rd->func[st->func]->ep[st->ep].stream = 0;
	st->state = S_FREE;
}

/* the next DMA piece of a stream: a period buffer, then the BDL */
static udi_size_t
stream_page_size(hda_stream_t *st)
{
	if (st->n_pages < st->periods)
		return st->period_bytes;
	return (HDA_BDLE_SIZE * st->periods + HDA_PERIOD_ALIGN - 1) &
	       ~(udi_size_t)(HDA_PERIOD_ALIGN - 1);
}

static void
stream_alloc_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
		 udi_size_t gap, udi_boolean_t single, udi_scgth_t *sg,
		 udi_boolean_t must_swap)
{
	hda_rdata_t *rd = gcb->context;
	udi_x_audio_stream_cb_t *cb = job_cur(rd)->ptr;
	hda_stream_t *st = &rd->st[cb->stream];
	hda_page_t *pg;

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < stream_page_size(st) ||
	    (sg->scgth_elements.el32p[0].block_busaddr &
	     (HDA_PERIOD_ALIGN - 1))) {
		if (mem != NULL)
			udi_dma_free(h);
		udi_debug_printf("hda: stream DMA memory unusable\n");
		stream_free(rd, st);
		stream_ack(rd, cb, NULL, UDI_STAT_RESOURCE_UNAVAIL);
		job_done(rd);
		return;
	}
	pg = st->n_pages < st->periods ? &st->slot[st->n_pages] : &st->bdl;
	pg->va = mem;
	pg->dmah = h;
	pg->bus = sg->scgth_elements.el32p[0].block_busaddr;
	st->n_pages++;
	stream_job_go(rd, UDI_OK);
}

/* the stream op of the current job; js_step is its step */
static void
stream_job_go(hda_rdata_t *rd, udi_status_t status)
{
	hda_job_t *j = job_cur(rd);
	udi_x_audio_stream_cb_t *cb = j->ptr;
	hda_stream_t *st = &rd->st[cb->stream];
	hda_func_t *fn = rd->func[st->func];
	hda_eng_t *e = &rd->eng[ENG_SD];
	hda_w_t *cw = w_of(fn, fn->ep[st->ep].conv);
	int i;

	if (status != UDI_OK) {
		udi_debug_printf("hda: stream %d: register script failed\n",
				 (int)cb->stream);
		if (cb->op == UDI_X_AUDIO_ST_OPEN) {
			/* no handle for the client: nothing may stay held */
			stream_free(rd, st);
			stream_ack(rd, cb, NULL, UDI_STAT_HW_PROBLEM);
		} else {
			/* a START that follows has to set it up again */
			if (st->state == S_OPEN)
				st->halted = TRUE;
			stream_ack(rd, cb, st, UDI_STAT_HW_PROBLEM);
		}
		job_done(rd);
		return;
	}
	switch (cb->op) {
	case UDI_X_AUDIO_ST_OPEN:
		switch (rd->js_step) {
		case SJ_ALLOC:
			if (st->n_pages <= st->periods) {
				udi_dma_mem_alloc(stream_alloc_got,
					rd->g[G_ALLOC], rd->constraints,
					UDI_DMA_IN | UDI_DMA_OUT |
					UDI_DMA_LITTLE_ENDIAN, 1,
					stream_page_size(st), 0);
				return;
			}
			rd->js_step = SJ_VERBS;
			for (i = 0; i < st->periods; i++)
				silence(st, i);
			bdl_build(st);
			vb_reset(rd);
			if (cw->caps & WC_POWER_CNTRL)
				vb_add(rd, fn->codec, cw->nid, V_SET_POWER, 0);
			vb_add(rd, fn->codec, cw->nid, V_SET_CONV,
			       (udi_ubit32_t)st->tag << 4);
			vb_add4(rd, fn->codec, cw->nid, V4_SET_FORMAT,
				st->fmtword);
			vb_send(rd, stream_verbs_done);
			return;
		case SJ_VERBS:
			rd->js_step = SJ_SD;
			s_begin(e);
			s_sd_setup(rd, e, st);
			eng_run(e, rd->vm, 50, stream_job_go);
			return;
		default:
			st->fifos = (udi_ubit16_t)s_val(e, rd->e_tmp[8]);
			/* the codec's delay is after the position point;
			 * the FIFO read-ahead is before it (transfer) */
			cb->hw_delay = fn->ep[st->ep].hw_delay;
			cb->transfer_frames = (st->fifos + st->frame_bytes -
					       1) / st->frame_bytes;
			st->state = S_OPEN;
			stream_ack(rd, cb, st, UDI_OK);
			job_done(rd);
			return;
		}
	case UDI_X_AUDIO_ST_START:
		if (rd->js_step == 0) {
			if (st->state != S_OPEN) {
				stream_ack(rd, cb, st, UDI_STAT_INVALID_STATE);
				job_done(rd);
				return;
			}
			if (st->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
				/* the last buffer may wait in the ring */
				if (st->q_n == 0 && !ring_data(st))
					st->last_seen = FALSE;
				/* the first two slots are committed now */
				for (i = 0; i < 2; i++) {
					int s = (st->done_slot + i) %
						st->periods;

					if (st->slot_state[s] != SL_SPARE)
						continue;
					if (st->q_n > 0)
						slot_fill(st, s);
					else
						st->slot_state[s] = SL_COMMIT;
				}
				play_fill(st, 2);
				udi_dma_mem_barrier(st->slot[0].dmah);
			}
			rd->js_step = 1;
			s_begin(e);
			if (st->halted) {
				bdl_build(st);
				s_sd_setup(rd, e, st);
			}
			W8(e, HDA_SD(st->sd) + HDA_SD_STS, HDA_SDSTS_BCIS |
			   HDA_SDSTS_FIFOE | HDA_SDSTS_DESE);
			RMW32(e, HDA_INTCTL, 0xFFFFFFFFU, 1UL << st->sd);
			W8(e, HDA_SD(st->sd) + HDA_SD_CTL0, HDA_SDCTL_IOCE |
			   HDA_SDCTL_FEIE | HDA_SDCTL_DEIE | HDA_SDCTL_RUN);
			eng_run(e, rd->vm, 50, stream_job_go);
			return;
		}
		st->state = S_RUNNING;
		stream_ack(rd, cb, st, UDI_OK);
		job_done(rd);
		return;
	case UDI_X_AUDIO_ST_STOP:
	case UDI_X_AUDIO_ST_DRAIN:
		if (rd->js_step == 0) {
			if (st->state != S_RUNNING) {
				if (cb->op == UDI_X_AUDIO_ST_DRAIN)
					st->draining = FALSE;
				stream_ack(rd, cb, st, cb->op ==
					   UDI_X_AUDIO_ST_STOP ?
					   UDI_STAT_INVALID_STATE :
					   UDI_OK);
				job_done(rd);
				return;
			}
			if (cb->op == UDI_X_AUDIO_ST_DRAIN && j->arg == 1 &&
			    st->wait_cb != cb) {
				job_done(rd);	/* cancelled meanwhile */
				return;
			}
			if (cb->op == UDI_X_AUDIO_ST_STOP)
				drain_cancel(rd, st, UDI_STAT_ABORTED);
			if (cb->op == UDI_X_AUDIO_ST_DRAIN && j->arg == 0 &&
			    st->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
				/* the request: wait for the ring to empty
				 * (capture has nothing to drain: it stops) */
				if (st->draining) {
					stream_ack(rd, cb, st,
						   UDI_STAT_INVALID_STATE);
					job_done(rd);
					return;
				}
				st->draining = TRUE;
				st->drain_ready = FALSE;
				st->wait_cb = cb;
				job_done(rd);
				drain_check(rd, st);
				return;
			}
			rd->js_step = 1;
			s_begin(e);
			s_sd_stop(rd, e, st);
			eng_run(e, rd->vm, 50, stream_job_go);
			return;
		}
		if (rd->qflags & Q_LPIB)
			st->lpib = s_val(e, rd->e_tmp[9]);
		stream_halt(rd, st);
		if (cb->op == UDI_X_AUDIO_ST_DRAIN) {
			st->draining = FALSE;
			st->drain_ready = FALSE;
			st->wait_cb = NULL;
			st->last_seen = FALSE;	/* the DF_LAST was played */
		}
		stream_ack(rd, cb, st, UDI_OK);
		job_done(rd);
		return;
	case UDI_X_AUDIO_ST_FLUSH:
	case UDI_X_AUDIO_ST_CLOSE:
		switch (rd->js_step) {
		case 0:
			rd->js_step = 1;
			if (st->state == S_RUNNING) {
				s_begin(e);
				s_sd_stop(rd, e, st);
				eng_run(e, rd->vm, 50, stream_job_go);
				return;
			}
			/* FALLTHROUGH */
		case 1:
			st->state = S_OPEN;
			if (st->cap_busy) {
				st->closing = TRUE;	/* cap_done resumes */
				return;
			}
			drain_cancel(rd, st, UDI_STAT_ABORTED);
			stream_abort_data(rd, st);
			if (cb->op == UDI_X_AUDIO_ST_FLUSH) {
				/* from the ring's start again, position 0 */
				rd->js_step = 3;
				st->pos_hi = st->pos_lo = 0;
				st->discont = FALSE;
				s_begin(e);
				s_sd_setup(rd, e, st);
				eng_run(e, rd->vm, 50, stream_job_go);
				return;
			}
			rd->js_step = 2;
			vb_reset(rd);
			vb_add(rd, fn->codec, cw->nid, V_SET_CONV, 0);
			if (cw->caps & WC_POWER_CNTRL)
				vb_add(rd, fn->codec, cw->nid, V_SET_POWER, 3);
			vb_send(rd, stream_verbs_done);
			return;
		case 2:
			/* CLOSE: the descriptor back in reset */
			rd->js_step = 3;
			s_begin(e);
			W8(e, HDA_SD(st->sd) + HDA_SD_CTL0, HDA_SDCTL_SRST);
			POLL8(e, HDA_SD(st->sd) + HDA_SD_CTL0,
			      HDA_SDCTL_SRST, HDA_SDCTL_SRST);
			W8(e, HDA_SD(st->sd) + HDA_SD_CTL0, 0);
			POLL8(e, HDA_SD(st->sd) + HDA_SD_CTL0,
			      HDA_SDCTL_SRST, 0);
			eng_run(e, rd->vm, 50, stream_job_go);
			return;
		default:
			if (cb->op == UDI_X_AUDIO_ST_CLOSE) {
				stream_free(rd, st);
				stream_ack(rd, cb, NULL, UDI_OK);
			} else
				stream_ack(rd, cb, st, UDI_OK);
			job_done(rd);
			return;
		}
	default:
		stream_ack(rd, cb, st, UDI_STAT_NOT_UNDERSTOOD);
		job_done(rd);
		return;
	}
}

static void
stream_verbs_done(hda_rdata_t *rd)
{
	if (rd->vb.got != rd->vb.n)
		udi_debug_printf("hda: converter verbs unanswered\n");
	stream_job_go(rd, UDI_OK);
}

static void
stream_job(hda_rdata_t *rd)
{
	if (job_cur(rd)->arg == 2)
		fclose_go(rd, UDI_OK);	/* ptr is a function */
	else
		stream_job_go(rd, UDI_OK);
}

/* ---- udi_x_audio provider ops (child channels) ------------------------- */

static hda_func_t *
func_of_cb(udi_cb_t *gcb)
{
	hda_chan_t *ch = gcb->context;

	return ch->rd->func[ch->child_ID];
}

static hda_rdata_t *
rd_of_cb(udi_cb_t *gcb)
{
	return ((hda_chan_t *)gcb->context)->rd;
}

static void
hda_au_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	hda_func_t *fn = func_of_cb(gcb);
	udi_x_audio_bind_cb_t *b = UDI_MCB(gcb, udi_x_audio_bind_cb_t);
	int i;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		fn->ev_free[fn->n_ev_free++] = UDI_MCB(new_cb,
						       udi_x_audio_event_cb_t);
		fn->n_ev++;
	}
	if (fn->n_ev < HDA_N_EVENT_CBS) {
		udi_cb_alloc(ev_got, gcb, HDA_CB_EVENT, fn->chan);
		return;
	}
	fn->bind_cb = NULL;
	b->meta_version = UDI_X_AUDIO_VERSION;
	b->max_req = HDA_MAX_REQ;
	b->n_ind = HDA_N_EVENT_CBS;
	b->instance_flags = 0;		/* PCI function: not removable */
	b->bus_type = UDI_X_AUDIO_BUS_HDA;
	b->reserved[0] = b->reserved[1] = b->reserved[2] = 0;
	b->function_id = fn->vid;
	b->function_rev = fn->rev;
	b->subsystem_id = fn->ssid;
	b->n_endpoints = fn->n_ep;
	b->n_terminals = fn->n_term;
	b->n_controls = fn->n_ctl;
	b->flags = 0;
	for (i = 0; i < fn->n_term; i++)
		if (fn->t[i].hp)
			b->flags |= UDI_X_AUDIO_FF_AUTO_MUTE;
	fn->evq_n = 0;
	fn->child = CH_BOUND;
	udi_debug_printf("hda: codec %d function bound: %d endpoints, %d "
			 "terminals, %d controls\n", (int)fn->codec,
			 (int)fn->n_ep, (int)fn->n_term, (int)fn->n_ctl);
	udi_x_audio_bind_ack(b, UDI_OK);
}

static void
hda_au_bind_req(udi_x_audio_bind_cb_t *cb)
{
	hda_chan_t *ch = UDI_GCB(cb)->context;
	hda_rdata_t *rd = ch->rd;
	hda_func_t *fn;

	if (ch->child_ID >= rd->nfunc || !rd->up ||
	    rd->unbind_mgmt != NULL ||
	    rd->func[ch->child_ID]->child != CH_NONE) {
		udi_x_audio_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (cb->meta_version != UDI_X_AUDIO_VERSION) {
		cb->meta_version = UDI_X_AUDIO_VERSION;
		udi_x_audio_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	fn = rd->func[ch->child_ID];
	fn->chan = UDI_GCB(cb)->channel;
	fn->bind_cb = cb;
	fn->n_ev = fn->n_ev_free = 0;
	ev_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(hda_rdata_t *rd, hda_func_t *fn)
{
	udi_x_audio_bind_cb_t *cb = fn->unbind_cb;
	int i;

	if (cb == NULL || fn->n_ev_free < fn->n_ev)
		return;
	for (i = 0; i < HDA_MAX_STREAMS; i++)
		if (rd->st[i].state != S_FREE &&
		    rd->func[rd->st[i].func] == fn)
			return;
	fn->unbind_cb = NULL;
	while (fn->n_ev_free > 0)
		udi_cb_free(UDI_GCB(fn->ev_free[--fn->n_ev_free]));
	fn->n_ev = 0;
	fn->child = CH_NONE;
	udi_x_audio_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

/*
 * J_STREAM with arg 2 and ptr = the function: close every stream the
 * function still has (an unbinding client, or the region's teardown):
 * stop, abort the data, converter off, descriptor reset, free.
 */
static void fclose_go(hda_rdata_t *rd, udi_status_t status);

static void
fclose_verbs(hda_rdata_t *rd)
{
	fclose_go(rd, UDI_OK);
}

static void
fclose_go(hda_rdata_t *rd, udi_status_t status)
{
	hda_func_t *fn = job_cur(rd)->ptr;
	hda_eng_t *e = &rd->eng[ENG_SD];
	hda_stream_t *st = NULL;
	hda_w_t *cw;
	int i;

	(void)status;
	for (i = 0; i < HDA_MAX_STREAMS; i++)
		if (rd->st[i].state != S_FREE && rd->func[rd->st[i].func] ==
		    fn) {
			st = &rd->st[i];
			break;
		}
	if (st == NULL) {
		job_done(rd);
		child_unbind_try(rd, fn);
		if (rd->unbind_mgmt != NULL && rd->td_step == TD_STREAMS)
			teardown_step(rd);
		return;
	}
	cw = w_of(fn, fn->ep[st->ep].conv);
	switch (rd->js_step) {
	case 0:
		rd->js_step = 1;
		s_begin(e);
		s_sd_stop(rd, e, st);
		W8(e, HDA_SD(st->sd) + HDA_SD_CTL0, HDA_SDCTL_SRST);
		POLL8(e, HDA_SD(st->sd) + HDA_SD_CTL0, HDA_SDCTL_SRST,
		      HDA_SDCTL_SRST);
		W8(e, HDA_SD(st->sd) + HDA_SD_CTL0, 0);
		POLL8(e, HDA_SD(st->sd) + HDA_SD_CTL0, HDA_SDCTL_SRST, 0);
		eng_run(e, rd->vm, 50, fclose_go);
		return;
	case 1:
		st->state = S_OPEN;
		if (st->cap_busy) {
			st->closing = TRUE;	/* cap_done resumes */
			return;
		}
		rd->js_step = 2;
		drain_cancel(rd, st, UDI_STAT_TERMINATED);
		stream_abort_data(rd, st);
		vb_reset(rd);
		vb_add(rd, fn->codec, cw->nid, V_SET_CONV, 0);
		if (cw->caps & WC_POWER_CNTRL)
			vb_add(rd, fn->codec, cw->nid, V_SET_POWER, 3);
		vb_send(rd, fclose_verbs);
		return;
	default:
		stream_free(rd, st);
		rd->js_step = 0;
		fclose_go(rd, UDI_OK);
		return;
	}
}

static void
hda_au_unbind_req(udi_x_audio_bind_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_rdata_t *rd = rd_of_cb(UDI_GCB(cb));

	if (fn->child != CH_BOUND) {
		udi_x_audio_unbind_ack(cb);
		return;
	}
	fn->child = CH_UNBINDING;
	fn->unbind_cb = cb;
	if (!job_push(rd, J_STREAM, 2, fn))
		udi_debug_printf("hda: job queue full at unbind\n");
}

static void
hda_au_endpoint_req(udi_x_audio_endpoint_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_ep_t *e;
	udi_ubit32_t fb;
	int i;

	if (cb->id >= fn->n_ep) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	e = &fn->ep[cb->id];
	fb = 2UL * e->ch_max;		/* S16 frames */
	cb->direction = e->dir;
	cb->formats = e->formats;
	cb->valid_bits_max = 16;
	cb->channels_min = e->ch_max;
	cb->channels_max = e->ch_max;
	cb->excl_group = e->excl;
	cb->n_fmtsets = 0;
	cb->rates = e->rates;
	cb->rate_min = cb->rate_max = 0;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	if (e->ch_max == 1)
		cb->chmap[0] = UDI_X_AUDIO_CH_MONO;
	else {
		cb->chmap[0] = UDI_X_AUDIO_CH_FL;
		cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	}
	cb->terminals = e->terminals;
	cb->period_min = HDA_PERIOD_ALIGN * 2 / fb;
	cb->period_max = HDA_PAGE / fb;
	cb->period_align = HDA_PERIOD_ALIGN;
	cb->periods_max = HDA_MAX_PERIODS;
	cb->ep_flags = 0;
	cb->hw_delay = e->hw_delay;
	cb->ext_delay_ns = 0;
	/* every converter of a controller runs off the link's BCLK */
	cb->clock_domain = HDA_CLOCK_DOMAIN;
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

static void
hda_au_terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_term_t *t;

	if (cb->id >= fn->n_term) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	t = &fn->t[cb->id];
	cb->direction = t->dir;
	cb->usage = t->usage;
	cb->location = t->loc;
	cb->flags = t->flags;
	cb->color = t->color;
	cb->jack_control = t->jack_ctl;
	cb->group = t->group;
	cb->sequence = t->seq;
	cb->endpoints = t->endpoints;
	cb->sink_id = 0;	/* no link to udi_x_display yet */
	udi_x_audio_terminal_ack(cb, UDI_OK);
}

static void
hda_au_control_req(udi_x_audio_control_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_rdata_t *rd = rd_of_cb(UDI_GCB(cb));

	if (fn->child != CH_BOUND) {
		ctl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->op > UDI_X_AUDIO_CTL_SET) {
		ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* every udi_hda control has at most UDI_X_AUDIO_CH_MAX values */
	if (cb->id >= fn->n_ctl ||
	    (cb->op != UDI_X_AUDIO_CTL_INFO && cb->first_channel != 0)) {
		ctl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == UDI_X_AUDIO_CTL_INFO) {
		ctl_fill_info(fn, cb);
		ctl_fill_value(fn, cb);
		ctl_ack(cb, UDI_OK);
		return;
	}
	if (!job_push(rd, J_CTL, 0, cb))
		ctl_ack(cb, UDI_STAT_BUSY);
}

static udi_ubit16_t
fmt_word(udi_ubit32_t rate, udi_ubit8_t ch)
{
	udi_ubit16_t f = (udi_ubit16_t)(HDA_FMT_BITS_16 | (ch - 1));

	if (rate == 44100)
		f |= HDA_FMT_BASE_441;
	return f;
}

static void
hda_au_stream_req(udi_x_audio_stream_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_rdata_t *rd = rd_of_cb(UDI_GCB(cb));
	hda_stream_t *st;
	hda_ep_t *e;
	udi_ubit32_t pb;
	int i, sd, sd0, sdn, tag;

	if (fn->child != CH_BOUND) {
		stream_ack(rd, cb, NULL, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->op != UDI_X_AUDIO_ST_OPEN) {
		if (cb->op > UDI_X_AUDIO_ST_CLOSE) {
			/* START_LINKED (no SSYNC support yet), unknown ops */
			stream_ack(rd, cb, NULL, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		st = stream_of(rd, fn, cb->stream);
		if (st == NULL || st->state == S_FREE) {
			stream_ack(rd, cb, NULL, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		if (cb->op == UDI_X_AUDIO_ST_POSITION) {
			if (st->state == S_RUNNING)
				stream_advance(rd, st);
			stream_ack(rd, cb, st, UDI_OK);
			return;
		}
		if (!job_push(rd, J_STREAM, 0, cb))
			stream_ack(rd, cb, st, UDI_STAT_BUSY);
		return;
	}
	/* OPEN: everything checked here, the rest is a job */
	if (cb->endpoint >= fn->n_ep) {
		stream_ack(rd, cb, NULL, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	e = &fn->ep[cb->endpoint];
	if (e->stream != 0) {
		stream_ack(rd, cb, NULL, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (cb->format != UDI_X_AUDIO_FMT_S16 ||
	    !(e->formats & (1UL << cb->format)) ||
	    cb->channels != e->ch_max ||
	    !((cb->rate == 44100 && (e->rates & UDI_X_AUDIO_RATE_44100)) ||
	      (cb->rate == 48000 && (e->rates & UDI_X_AUDIO_RATE_48000))) ||
	    (cb->flags & ~UDI_X_AUDIO_SF_NO_PERIOD_ACK)) {
		/* XRUN_STOP, MAPPED_RING and unknown flags */
		stream_ack(rd, cb, NULL, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	pb = cb->period_frames > HDA_PAGE ? 0 :
	     cb->period_frames * 2UL * cb->channels;
	if (cb->period_frames == 0 || pb == 0 || pb % HDA_PERIOD_ALIGN != 0 ||
	    pb > HDA_PAGE || cb->periods < HDA_MIN_PERIODS ||
	    cb->periods > HDA_MAX_PERIODS) {
		stream_ack(rd, cb, NULL, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = 0; i < HDA_MAX_STREAMS; i++)
		if (rd->st[i].state == S_FREE)
			break;
	if (e->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
		sd0 = rd->iss;
		sdn = rd->oss;
	} else {
		sd0 = 0;
		sdn = rd->iss;
	}
	for (sd = sd0; sd < sd0 + sdn; sd++)
		if (!(rd->sd_busy & (1UL << sd)))
			break;
	for (tag = 1; tag < 16; tag++)
		if (!(rd->tag_busy[e->dir] & (1U << tag)))
			break;
	if (i == HDA_MAX_STREAMS || sd == sd0 + sdn || tag == 16) {
		stream_ack(rd, cb, NULL, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	st = &rd->st[i];
	udi_memset(st, 0, sizeof *st);
	st->state = S_OPEN;		/* reserved; usable after the job */
	st->func = (udi_ubit8_t)fn->index;
	st->ep = (udi_ubit8_t)cb->endpoint;
	st->dir = e->dir;
	st->sd = (udi_ubit8_t)sd;
	st->tag = (udi_ubit8_t)tag;
	st->channels = cb->channels;
	st->format = cb->format;
	st->flags = cb->flags;
	st->rate = cb->rate;
	st->fmtword = fmt_word(cb->rate, cb->channels);
	st->period_frames = cb->period_frames;
	st->frame_bytes = 2UL * cb->channels;
	st->period_bytes = pb;
	st->periods = cb->periods;
	rd->sd_busy |= 1UL << sd;
	rd->tag_busy[e->dir] |= (udi_ubit16_t)(1U << tag);
	e->stream = (udi_ubit8_t)(i + 1);
	cb->stream = (udi_ubit16_t)i;
	cb->valid_bits = 0;
	if (!job_push(rd, J_STREAM, 0, cb)) {
		stream_free(rd, st);
		stream_ack(rd, cb, NULL, UDI_STAT_BUSY);
	}
}

static void
hda_au_data_req(udi_x_audio_data_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_rdata_t *rd = rd_of_cb(UDI_GCB(cb));
	hda_stream_t *st = stream_of(rd, fn, cb->stream);
	udi_size_t n;

	if (st == NULL || st->n_pages <= st->periods ||
	    fn->child != CH_BOUND || st->draining) {
		data_ack(rd, NULL, cb, st != NULL && st->draining ?
			 UDI_STAT_INVALID_STATE : UDI_STAT_NOT_UNDERSTOOD, 0);
		return;
	}
	if (cb->dir != st->dir) {
		data_ack(rd, NULL, cb, UDI_STAT_NOT_UNDERSTOOD, 0);
		return;
	}
	if (st->q_n == HDA_SQ) {
		data_ack(rd, NULL, cb, UDI_STAT_BUSY, 0);
		return;
	}
	if (st->dir == UDI_X_AUDIO_DIR_PLAYBACK) {
		n = cb->buf != NULL ? cb->buf->buf_size : 0;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? n > st->period_bytes ||
		    n % st->frame_bytes : n != st->period_bytes) {
			data_ack(rd, NULL, cb, UDI_STAT_NOT_UNDERSTOOD, 0);
			return;
		}
		if (cb->flags & UDI_X_AUDIO_DF_LAST)
			st->last_seen = TRUE;
	}
	st->q[(st->q_head + st->q_n) % HDA_SQ] = cb;
	st->q_n++;
	if (st->state != S_RUNNING)
		return;
	if (st->dir == UDI_X_AUDIO_DIR_PLAYBACK)
		play_fill(st, 2);
	else
		cap_kick(rd, st);
}

static void
hda_au_event_res(udi_x_audio_event_cb_t *cb)
{
	hda_func_t *fn = func_of_cb(UDI_GCB(cb));
	hda_rdata_t *rd = rd_of_cb(UDI_GCB(cb));

	if (fn->n_ev_free < HDA_N_EVENT_CBS)
		fn->ev_free[fn->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (fn->child == CH_UNBINDING) {
		child_unbind_try(rd, fn);
		return;
	}
	ev_flush(fn);
}

/* ---- interrupts and the tick ------------------------------------------- */

static void
hda_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;
	int i;

	(void)flags;
	rd->n_intr++;
	if (rd->corb_up)
		rirb_drain(rd, (udi_ubit16_t)(r & IR_RIRBWP));
	if (r & IR_RIRB_OVR)
		udi_debug_printf("hda: RIRB overrun\n");
	if (r & IR_SDERR) {
		rd->n_sderr++;
		for (i = 0; i < HDA_MAX_STREAMS; i++)
			if (rd->st[i].state == S_RUNNING &&
			    rd->st[i].sd == IR_ERRSD(r)) {
				udi_debug_printf("hda: stream %d: FIFO or "
						 "descriptor error\n", i);
				ev_post(rd->func[rd->st[i].func],
					UDI_X_AUDIO_EV_STREAM_ERROR,
					(udi_ubit16_t)i, UDI_STAT_HW_PROBLEM,
					UDI_X_AUDIO_SE_HW);
			}
	}
	if (r & IR_IOC)
		service_kick(rd);
	udi_intr_event_rdy(cb);
}

static void
hda_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
hda_tick(void *context, udi_ubit32_t nmissed)
{
	hda_rdata_t *rd = context;
	hda_func_t *fn;
	hda_job_t *j;
	int f, i, poll, queued;

	(void)nmissed;
	if (!rd->up || rd->unbind_mgmt != NULL)
		return;
	for (f = 0; f < rd->nfunc; f++) {
		fn = rd->func[f];
		poll = 0;
		for (i = 0; i < fn->n_term; i++)
			if ((fn->t[i].flags & UDI_X_AUDIO_TF_JACK_DETECT) &&
			    !fn->t[i].unsol)
				poll = 1;
		queued = 0;
		for (i = 0; i < rd->jq_n; i++) {
			j = &rd->jq[(rd->jq_head + i) % HDA_JOBQ];
			if (j->kind == J_JACK && j->arg == f)
				queued = 1;
		}
		if (poll && !queued)
			(void)job_push(rd, J_JACK, (udi_ubit8_t)f, NULL);
		ev_flush(fn);
	}
	/* a safety net for lost IOC interrupts */
	service_kick(rd);
}

/* ---- enumeration and management ----------------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
hda_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	hda_func_t *fn;
	char s[16];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (HDA_PROBE_ONLY || rd->enum_pos >= rd->nfunc ||
		    rd->unbind_mgmt != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		fn = rd->func[rd->enum_pos];
		attr32(a++, "audio_function_id", fn->vid);
		attr32(a++, "audio_subsystem_id", fn->ssid);
		attr32(a++, "audio_locator",
		       ((udi_ubit32_t)fn->codec << 8) | fn->nid);
		attr32(a++, "audio_bus_type", UDI_X_AUDIO_BUS_HDA);
		udi_snprintf(s, sizeof s, "%08x", (unsigned)fn->vid);
		attrstr(a++, "identifier", s);
		udi_snprintf(s, sizeof s, "%d.%d", (int)fn->codec,
			     (int)fn->nid);
		attrstr(a++, "address_locator", s);
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, HDA_OPS_AUDIO);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
hda_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

/*
 * UDI_DMGMT_UNBIND (children are gone): wait for the job queue, close
 * what is left, quiesce the controller (interrupts off, every DMA engine
 * stopped, link in reset), detach the interrupt, unbind from the bus,
 * free everything, ack.
 */

static void td_script_done(hda_rdata_t *rd, udi_status_t st);
static void td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
teardown_step(hda_rdata_t *rd)
{
	hda_eng_t *e = &rd->eng[ENG_MISC];
	udi_mgmt_cb_t *m;
	int i, nsd;

	switch (rd->td_step) {
	case TD_JOBS:
		if (rd->job_busy || rd->jq_n > 0 || rd->vb.busy)
			return;		/* job_next calls again */
		rd->td_step = TD_STREAMS;
		/* FALLTHROUGH */
	case TD_STREAMS:
		for (i = 0; i < rd->nfunc; i++)
			if (rd->func[i]->child != CH_NONE)
				return;	/* its unbind ends with us again */
		for (i = 0; i < HDA_MAX_STREAMS; i++)
			if (rd->st[i].state != S_FREE) {
				(void)job_push(rd, J_STREAM, 2,
					       rd->func[rd->st[i].func]);
				return;
			}
		if (rd->tick_on) {
			udi_timer_cancel(rd->g[G_TICK]);
			rd->tick_on = FALSE;
		}
		if (rd->vtimer_busy) {
			udi_timer_cancel(rd->g[G_VTIMER]);
			rd->vtimer_busy = FALSE;
		}
		if (e->busy)
			return;		/* lpib_done calls again */
		rd->td_step = TD_QUIESCE;
		s_begin(e);
		nsd = rd->iss + rd->oss + rd->bss;
		W32(e, HDA_INTCTL, 0);
		for (i = 0; i < nsd && i < 30; i++)
			W8(e, HDA_SD(i) + HDA_SD_CTL0, 0);
		W8(e, HDA_CORBCTL, 0);
		W8(e, HDA_RIRBCTL, 0);
		POLL8(e, HDA_CORBCTL, HDA_CORBCTL_RUN, 0);
		POLL8(e, HDA_RIRBCTL, HDA_RIRBCTL_DMAEN, 0);
		W32(e, HDA_DPLBASE, 0);
		W32(e, HDA_GCTL, 0);
		rd->corb_up = FALSE;
		eng_run(e, rd->vm, 50, td_script_done);
		return;
	case TD_DETACH:
		if (rd->intr_attached) {
			udi_cb_alloc(td_detach_cb, rd->g[G_ALLOC],
				     HDA_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		rd->td_step = TD_UNBIND;
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td_step = TD_FREE;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TD_FREE:
		if (rd->have_ctl) {
			udi_dma_free(rd->ctl.dmah);
			rd->have_ctl = FALSE;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		/* (the preprocessing handle went to the bridge with
		 * udi_intr_attach_req: not ours to unmap) */
		udi_pio_unmap(rd->vm);
		udi_pio_unmap(rd->cfg);
		udi_dma_constraints_free(rd->constraints);
		for (i = 0; i < ENG_N; i++) {
			if (rd->eng[i].mem != NULL)
				udi_mem_free(rd->eng[i].mem);
			rd->eng[i].mem = NULL;
		}
		for (i = 0; i < HDA_MAX_FUNCS; i++)
			if (rd->func[i] != NULL) {
				if (rd->func[i]->w != NULL)
					udi_mem_free(rd->func[i]->w);
				udi_mem_free(rd->func[i]);
				rd->func[i] = NULL;
			}
		if (rd->st != NULL)
			udi_mem_free(rd->st);
		rd->st = NULL;
		rd->nfunc = 0;
		for (i = 0; i < ENG_N; i++)
			if (rd->eng[i].gcb != NULL) {
				udi_cb_free(rd->eng[i].gcb);
				rd->eng[i].gcb = NULL;
			}
		for (i = 0; i < G_N; i++)
			if (rd->g[i] != NULL) {
				udi_cb_free(rd->g[i]);
				rd->g[i] = NULL;
			}
		udi_cb_free(rd->bind_gcb);	/* ours since the bind */
		rd->bind_gcb = NULL;
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_debug_printf("hda: unbound (%u verbs, %u unsolicited, "
				 "%u interrupts, %u timeouts)\n",
				 (unsigned)rd->n_verbs, (unsigned)rd->n_unsol,
				 (unsigned)rd->n_intr, (unsigned)rd->n_timeouts);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
td_script_done(hda_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("hda: quiesce failed\n");
	rd->td_step = TD_DETACH;
	teardown_step(rd);
}

static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	(void)gcb;
	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
hda_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	rd->td_step = TD_UNBIND;
	teardown_step(rd);
}

static void
hda_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	(void)cb;
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

static void
hda_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("hda: unbind\n");
	rd->unbind_mgmt = cb;
	rd->td_step = TD_JOBS;
	teardown_step(rd);
}

static void
hda_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ---------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_reset_done(hda_rdata_t *rd, udi_status_t st);
static void bind_cmd_done(hda_rdata_t *rd, udi_status_t st);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_start_bringup(hda_rdata_t *rd);

static void
bind_after_bringup(hda_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *a = rd->active_cb;
	udi_time_t t;

	if (a == NULL)
		return;
	rd->active_cb = NULL;
	if (st == UDI_OK && !rd->tick_on && !HDA_PROBE_ONLY) {
		t.seconds = HDA_TICK_MS / 1000;
		t.nanoseconds = (HDA_TICK_MS % 1000) * 1000000UL;
		rd->tick_on = TRUE;
		udi_timer_start_repeating(hda_tick, rd->g[G_TICK], t);
	}
	if (HDA_PROBE_ONLY)
		udi_debug_printf("hda-probe: done (%u verbs, %s, %d "
				 "functions); nothing enabled\n",
				 (unsigned)rd->n_verbs,
				 rd->imm ? "immediate commands" : "CORB/RIRB",
				 (int)rd->nfunc);
	udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t), st);
}

static void
hda_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
hda_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		 udi_ubit8_t endianness, udi_status_t st)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_after_bringup(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->probe_mask = 0x7FFF;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, HDA_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	hda_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i < ENG_N)
		rd->eng[rd->init_i].gcb = new_cb;
	else
		rd->g[rd->init_i - ENG_N] = new_cb;
	if (++rd->init_i < ENG_N + G_N) {
		udi_cb_alloc(bind_gcb_got, gcb, HDA_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	hda_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

/*
 * Region memory beyond the region data, each piece within UDI's minimum
 * allocation guarantee (UDI_MIN_ALLOC_LIMIT): the engines' scripts, the
 * functions, their widget tables, the streams.
 */
#define MEM_FUNC	ENG_N
#define MEM_W		(MEM_FUNC + HDA_MAX_FUNCS)
#define MEM_ST		(MEM_W + HDA_MAX_FUNCS)
#define MEM_N		(MEM_ST + 1)

typedef char hda_rdata_fits[sizeof (hda_rdata_t) <= UDI_MIN_ALLOC_LIMIT ?
			    1 : -1];
typedef char hda_func_fits[sizeof (hda_func_t) <= UDI_MIN_ALLOC_LIMIT ?
			   1 : -1];
typedef char hda_w_fits[HDA_MAX_W * sizeof (hda_w_t) <= UDI_MIN_ALLOC_LIMIT ?
			1 : -1];
typedef char hda_st_fits[HDA_MAX_STREAMS * sizeof (hda_stream_t) <=
			 UDI_MIN_ALLOC_LIMIT ? 1 : -1];

static udi_size_t
mem_size(int i)
{
	if (i < MEM_FUNC)
		return VM_MEMSIZE;
	if (i < MEM_W)
		return sizeof (hda_func_t);
	if (i < MEM_ST)
		return HDA_MAX_W * sizeof (hda_w_t);
	return HDA_MAX_STREAMS * sizeof (hda_stream_t);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	hda_rdata_t *rd = gcb->context;
	int i = rd->init_i++;

	if (i < MEM_FUNC)
		rd->eng[i].mem = mem;
	else if (i < MEM_W)
		rd->func[i - MEM_FUNC] = mem;
	else if (i < MEM_ST)
		rd->func[i - MEM_W]->w = mem;
	else
		rd->st = mem;
	if (rd->init_i < MEM_N) {
		udi_mem_alloc(bind_mem_got, gcb, mem_size(rd->init_i),
			      rd->init_i < MEM_FUNC ? UDI_MEM_MOVABLE : 0);
		return;
	}
	rd->init_i = 0;
	udi_instance_attr_get(bind_attr_got, gcb, "%hda_pincfg", 0,
			      rd->a_pincfg, HDA_ATTR_LEN - 1);
}

static void
attr_default(char *dst, udi_instance_attr_type_t type, udi_size_t len,
	     const char *dflt)
{
	if (type == UDI_ATTR_STRING && len > 0 && len < HDA_ATTR_LEN) {
		dst[len] = '\0';
		return;
	}
	udi_strncpy(dst, dflt, HDA_ATTR_LEN - 1);
	dst[HDA_ATTR_LEN - 1] = '\0';
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	hda_rdata_t *rd = gcb->context;

	switch (rd->init_i++) {
	case 0:
		attr_default(rd->a_pincfg, type, len, HDA_PINCFG);
		udi_instance_attr_get(bind_attr_got, gcb, "%hda_verbs", 0,
				      rd->a_verbs, HDA_ATTR_LEN - 1);
		return;
	case 1:
		attr_default(rd->a_verbs, type, len, HDA_VERBS);
		udi_instance_attr_get(bind_attr_got, gcb, "%hda_quirks", 0,
				      rd->a_quirks, HDA_ATTR_LEN - 1);
		return;
	default:
		attr_default(rd->a_quirks, type, len, HDA_QUIRKS);
		quirk_flags(rd, NULL, rd->a_quirks);
		if (rd->a_pincfg[0] || rd->a_verbs[0] || rd->a_quirks[0])
			udi_debug_printf("hda: overrides: pincfg \"%s\" verbs "
					 "\"%s\" quirks \"%s\"\n",
					 rd->a_pincfg, rd->a_verbs,
					 rd->a_quirks);
		rd->init_i = 0;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x1000,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	}
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	hda_rdata_t *rd = gcb->context;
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
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, 0x1000,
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
	hda_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_after_bringup(rd, st);
		return;
	}
	rd->constraints = c;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, HDA_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	hda_rdata_t *rd = gcb->context;

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < HDA_PAGE) {
		udi_debug_printf("hda: DMA page unusable\n");
		if (mem != NULL)
			udi_dma_free(h);
		bind_after_bringup(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->ctl.va = mem;
	rd->ctl.dmah = h;
	rd->ctl.bus = sg->scgth_elements.el32p[0].block_busaddr;
	rd->have_ctl = TRUE;
	udi_memset(mem, 0, HDA_PAGE);
	udi_dma_mem_barrier(h);
	rd->rs_step = 0;
	rd->rs_done = bind_reset_done;
	ctrl_reset_step(rd, UDI_OK);
}

static void
bind_reset_done(hda_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_after_bringup(rd, st);
		return;
	}
	if (HDA_PROBE_ONLY || (rd->qflags & Q_SINGLE_CMD))
		imm_setup(rd, bind_cmd_done);
	else
		cmd_setup(rd, bind_cmd_done);
}

static void
bind_cmd_done(hda_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_after_bringup(rd, st);
		return;
	}
	if (HDA_PROBE_ONLY) {
		bind_start_bringup(rd);
		return;
	}
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, HDA_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	hda_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, HDA_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	hda_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
hda_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	hda_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_after_bringup(rd, st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, HDA_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	hda_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_event_cb < HDA_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(bind_event_cb, gcb, HDA_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	bind_start_bringup(rd);
}

static void
bind_start_bringup(hda_rdata_t *rd)
{
	rd->bu_step = BU_ROOT;
	if (!job_push(rd, J_BRINGUP, 0, NULL))
		bind_after_bringup(rd, UDI_STAT_RESOURCE_UNAVAIL);
}

/* ---- tables ---------------------------------------------------------------- */

static udi_mgmt_ops_t hda_mgmt_ops = {
	hda_usage_ind,
	hda_enumerate_req,
	hda_devmgmt_req,
	hda_final_cleanup_req
};
static udi_bus_device_ops_t hda_bus_dev_ops = {
	hda_bus_channel_event_ind,
	hda_bus_bind_ack,
	hda_bus_unbind_ack,
	hda_intr_attach_ack,
	hda_intr_detach_ack
};
static udi_intr_handler_ops_t hda_intr_ops = {
	hda_intr_channel_event_ind,
	hda_intr_event_ind
};
static udi_x_audio_provider_ops_t hda_audio_ops = {
	hda_au_channel_event_ind,
	hda_au_bind_req,
	hda_au_unbind_req,
	hda_au_endpoint_req,
	hda_au_terminal_req,
	hda_au_control_req,
	hda_au_stream_req,
	hda_au_data_req,
	hda_au_event_res
};

static udi_ubit8_t hda_flags_8[8] = { 0 };

static udi_primary_init_t hda_primary_init = {
	&hda_mgmt_ops,
	hda_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	HDA_N_ATTR,		/* enumeration attr list length */
	sizeof (hda_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t hda_ops_init_list[] = {
	{ HDA_OPS_DEV, HDA_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&hda_bus_dev_ops, hda_flags_8 },
	{ HDA_OPS_AUDIO, HDA_META_AUDIO, UDI_X_AUDIO_PROVIDER_OPS_NUM,
	  sizeof (hda_chan_t), (udi_ops_vector_t *)&hda_audio_ops,
	  hda_flags_8 },
	{ HDA_OPS_IRQ, HDA_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&hda_intr_ops, hda_flags_8 },
	{ 0 }
};

static udi_cb_init_t hda_cb_init_list[] = {
	{ HDA_CB_BUS_BIND, HDA_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ HDA_CB_INTR, HDA_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ HDA_CB_INTR_EVENT, HDA_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ HDA_CB_EVENT, HDA_META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ HDA_CB_INTR_DETACH, HDA_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t hda_gcb_init_list[] = {
	{ HDA_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&hda_primary_init,
	NULL,			/* secondary regions */
	hda_ops_init_list,
	hda_cb_init_list,
	hda_gcb_init_list,
	NULL			/* cb_select_list */
};
