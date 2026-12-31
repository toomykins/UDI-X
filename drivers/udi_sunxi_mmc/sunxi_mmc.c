/*
 * drivers/udi_sunxi_mmc/sunxi_mmc.c -- UDI driver for the Allwinner
 * SD/MMC host controller ("sunxi-mmc": A10, A13, A20, the H3, whose
 * device tree calls its MMC0..2 "allwinner,sun7i-a20-mmc", and the A64 and
 * R40), as a udi_x_mmc provider (meta/mmc/udi_x_mmc.h, 0.9 draft).  First target:
 * the H3 MMC0 (microSD slot) of the Orange Pi PC, QEMU `orangepi-pc'.
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h): register
 *         set 0 = the node's first `reg' entry, interrupt 0 = its first
 *         interrupt; attributes plat_reg0_size, plat_clock_frequency
 *         (the module clock; 24 MHz when absent, see below), compatible.
 * Child:  one slot (mmc_kind "slot", mmc_slot 0, mmc_removable TRUE).
 *
 * Controller programming follows NetBSD's sys/arch/arm/sunxi/sunxi_mmc.c
 * (rev 1.50) and OpenBSD's sys/dev/fdt/sximmc.c (rev 1.15), both by
 * Jared McNeill (BSD 2-clause notice below; PROVENANCE.md): the reset
 * (GCTRL soft/FIFO/DMA reset, wait for the bits to clear, TIMEOUT all
 * ones, interrupts cleared, INTEN), the card clock change through the
 * "update clock" command (CMD START | UPCLK_ONLY | WAIT_PRE_OVER, wait
 * for START to clear) with the card clock gated off around a divider
 * change, the CMD register flags per response type (SEND_INIT_SEQ on
 * CMD0), BLKSZ/BYTECNT, the internal DMA controller set-up
 * (chained descriptors, FD/LD/ER/DIC/CH/OWN, DLBA, FTRGLEVEL, GCTRL
 * DMAEN + DMARESET, DMAC soft reset then IDMA_ON | FIX_BURST, IDIE RX
 * for reads), the 136-bit response layout (RESP3 = bits 127..96), the
 * error recovery (DMA + FIFO reset, wait, update clock) and the FIFO
 * register for PIO (OpenBSD: 0x100 on A10/A13/A20, 0x200 on A31 and
 * later).  The UDI structure (asynchronous register scripts, timers
 * instead of delay(), bounce pages, the metalanguage) is this port's.
 *
 * What the hardware cannot tell us, and what we assume:
 * - Module clock.  Card clock = module clock / (2 * CLKDIV), CLKDIV 0
 *   bypasses.  Neither BSD driver divides (they set the CCU's MMC clock
 *   to the card rate and leave CLKDIV 0); a UDI driver cannot reach the
 *   CCU (no clock service bound), so it divides the
 *   module clock it is given: plat_clock_frequency, else 24 MHz (the
 *   H3 CCU's MMC clocks reset to OSC24M).  f_max is min(50 MHz, module
 *   clock).  Open item: on real boards the platform must leave CLK_MMC0
 *   enabled at a known rate (and the attribute is the first `clocks'
 *   entry, "ahb", on sunxi nodes: the bus must report the "mmc" one).
 * - A64 and R40 ("new timing" mode, see s_timing()).  The delay chain is
 *   set to zero, as NetBSD does, and not tuned: at most 50 MHz.
 * - Card detect.  Neither BSD driver uses the RINT card insert/remove
 *   bits (30/31; defined in NetBSD's header but never unmasked) nor
 *   documents their wiring: both use the board's cd-gpios (H3 boards:
 *   PF6), which this driver cannot see.  So: no CAP_CD, ST_PRESENT
 *   always set, slot_gen stays 1; a missing card shows as command
 *   timeouts.  No write-protect input either (no CAP_WP).
 * - Removable, 4-bit: DT `non-removable' and `bus-width' are not passed
 *   as attributes; MMC0 is a 4-bit microSD slot.
 * - Power: the slot supply is a board regulator; POWER_ON/OFF record
 *   the state and gate the card clock (OCR 3.2-3.4 V, 3.3 V signalling).
 *
 * Transfers: the internal DMA controller by default (one descriptor per
 * 4 KiB bounce page, SX_NDATA pages = 64 KiB, the data copied in with
 * udi_buf_read and out with udi_buf_write; the original host's DMA objects are one
 * page each); -DSUNXI_FORCE_PIO moves the data through the FIFO register
 * (GCTRL ACCESS_BY_AHB) with bounded trans-list loops into the same
 * pages.  On A20 in PIO mode build with -DSUNXI_A20_FIFO=0x100 (the
 * "allwinner,sun7i-a20-mmc" string is shared by the A20, FIFO 0x100,
 * and the H3, FIFO 0x200; OpenBSD tells them apart by the root node).
 *
 * Interrupts: the preprocessing list reads MINT and IDST & IDIE; if
 * either is set it masks IMASK and IDIE (the line drops) and hands the
 * bits up as a hint.  The region's poll script then reads RINT and IDST
 * and clears what it read (write 1 to clear), so each status bit is
 * seen exactly once, by the region, and a late event can never complete
 * the wrong command; it re-arms IMASK/IDIE.  A 10 ms tick (100 ms idle)
 * runs the same poll, so the driver also works with polled or absent
 * interrupts.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 * Portions (the controller programming listed above):
 * Copyright (c) 2014-2017 Jared McNeill <jmcneill@invisible.ca>
 * All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_mmc.h>
#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION 0x091
#endif
#include <udi_x_platform.h>
#include "sunxi_mmc_reg.h"

#define SX_META_BUS	1	/* udi_bridge: parent */
#define SX_META_MMC	2	/* udi_x_mmc: child (we provide) */

#define SX_OPS_BUS	1
#define SX_OPS_MMC	2
#define SX_OPS_IRQ	3

#define SX_CB_BIND	1
#define SX_CB_GCB	2
#define SX_CB_INTR	3
#define SX_CB_INTR_EVENT 4
#define SX_CB_DETACH	5
#define SX_CB_EVENT	6

#define SX_SCRATCH	16	/* SX_CB_GCB: FIFO trans parameters */
#define SX_PAGE		4096
#define SX_NDATA	16	/* data pages: 64 KiB per command */
#define SX_MAXBYTES	(SX_NDATA * SX_PAGE)
#define SX_BLKLEN	512	/* max_blk_len */
#define SX_MAXBLOCKS	(SX_MAXBYTES / SX_BLKLEN)
#define SX_QD		4	/* cmd_reqs outstanding (max_req) */
#define SX_Q		8	/* queue: cmds, ios and internal ops */
#define SX_TICK_ACTIVE	10	/* ms */
#define SX_TICK_IDLE	100
#define SX_DEF_CLK	24000000UL
#define SX_FMAX		50000000UL
#define SX_N_EVENT	4	/* interrupt event cbs */
#define SX_OCR		0x00300000UL	/* 3.2-3.3, 3.3-3.4 V */
#define SX_FIFO_SPIN	64	/* STATUS reads on an empty/full FIFO */

#ifndef SUNXI_A20_FIFO
#define SUNXI_A20_FIFO	SUNXI_MMC_FIFO_A31	/* the H3 */
#endif

/* RINT bits that end a command with an error (bit 9, the data timeout,
   is also BOOT_START, which NetBSD leaves out; no boot mode here) */
#define SX_INT_ERR	(SUNXI_MMC_INT_ERROR | SUNXI_MMC_INT_DATA_TIMEOUT)
#define SX_UPCLK	(SUNXI_MMC_CMD_START | SUNXI_MMC_CMD_UPCLK_ONLY | \
			 SUNXI_MMC_CMD_WAIT_PRE_OVER)

/* ---- the register-script interpreter (udi_atl1e's, as in udi_ehci) ----- */

#define OP_END		0
#define OP_W32		1
#define OP_R32		2
#define OP_POLL		3	/* ([off] & a) == b, budget poll_ms */
#define OP_RMW		4	/* [off] = [off] & a | b */
#define OP_WAIT		5	/* a ms */
#define OP_RCLR		6	/* a = [off]; [off] = a (write 1 to clear) */

#define VM_HDR		16
#define VM_MAXENT	40
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	200

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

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
#define LDS(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + (ra), B4, (rd) }
#define STS(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
#define INI(rd, ro)	{ UDI_PIO_IN_IND + (rd), B4, (ro) }
#define OUTI(rs, ro)	{ UDI_PIO_OUT_IND + (rs), B4, (ro) }
#define IND(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (off) }
#define OUTD(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (off) }

#define FIFO_RD1	INI(R0, R1), STM(R7, R0), ADDI(R7, 4)
#define FIFO_RD8	FIFO_RD1, FIFO_RD1, FIFO_RD1, FIFO_RD1, \
			FIFO_RD1, FIFO_RD1, FIFO_RD1, FIFO_RD1
#define FIFO_WR1	LDM(R7, R0), OUTI(R0, R1), ADDI(R7, 4)
#define FIFO_WR8	FIFO_WR1, FIFO_WR1, FIFO_WR1, FIFO_WR1, \
			FIFO_WR1, FIFO_WR1, FIFO_WR1, FIFO_WR1

/*
 * Label 0: the script interpreter.  R7 = pc (byte offset in mem), R6 =
 * mem address, R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll
 * counter.  Entries are 16 bytes {op, offset, a, b}; reads store into a.
 *
 * Labels 1 and 2: PIO through the FIFO, mem = a data page, parameters
 * in the cb's scratch: [0] byte offset in mem, [4] words to move, [8]
 * the FIFO register's offset, [12] how many times an empty (read) or
 * full (write) FIFO may be seen before giving up.  [0] and [4] are
 * updated: the words moved are the difference.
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
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	OUTI(R2, R1), BR(8),
	LABEL(22),				/* R32: entry.a = [off] */
	INI(R2, R1), STM(R6, R2), BR(8),
	LABEL(23),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	INI(R4, R1),
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(24),				/* RMW */
	INI(R4, R1),
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	OUTI(R4, R1), BR(8),
	LABEL(25),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(26),				/* RCLR */
	INI(R2, R1), OUTI(R2, R1), STM(R6, R2), BR(8),
	LABEL(20),				/* END */
	ENDI(VM_DONE),

	LABEL(1),				/* FIFO -> mem */
	IMM(R6, 0), LDS(R6, R7),
	IMM(R6, 4), LDS(R6, R5),
	IMM(R6, 8), LDS(R6, R1),
	IMM(R6, 12), LDS(R6, R4),
	IMM(R2, SUNXI_MMC_STATUS),
	LABEL(31),
	SKIPNZ(R5), BR(39),
	INI(R3, R2),
	/* RX above its watermark (FTRGLEVEL RX_TL 7): 8 words are there */
	MOV(R0, R3),
	{ UDI_PIO_AND_IMM + R0, B4, SUNXI_MMC_STATUS_RXWL_FLAG },
	SKIPNZ(R0), BR(35),
	MOV(R0, R5), ADDI(R0, MINUS(8)),
	{ UDI_PIO_CSKIP + R0, B4, UDI_PIO_NNEG }, BR(35),
	FIFO_RD8,
	ADDI(R5, MINUS(8)), BR(31),
	LABEL(35),
	{ UDI_PIO_AND_IMM + R3, B4, SUNXI_MMC_STATUS_FIFO_EMPTY },
	SKIPZ(R3), BR(32),
	INI(R0, R1),
	STM(R7, R0),
	ADDI(R7, 4), ADDI(R5, MINUS(1)), BR(31),
	LABEL(32),
	ADDI(R4, MINUS(1)), SKIPZ(R4), BR(31),
	LABEL(39),
	IMM(R6, 0), STS(R6, R7), IMM(R6, 4), STS(R6, R5),
	ENDI(0),

	LABEL(2),				/* mem -> FIFO */
	IMM(R6, 0), LDS(R6, R7),
	IMM(R6, 4), LDS(R6, R5),
	IMM(R6, 8), LDS(R6, R1),
	IMM(R6, 12), LDS(R6, R4),
	IMM(R2, SUNXI_MMC_STATUS),
	LABEL(33),
	SKIPNZ(R5), BR(38),
	INI(R3, R2),
	/* TX at or below its watermark (TX_TL 8): room for 8 words */
	MOV(R0, R3),
	{ UDI_PIO_AND_IMM + R0, B4, SUNXI_MMC_STATUS_TXWL_FLAG },
	SKIPNZ(R0), BR(36),
	MOV(R0, R5), ADDI(R0, MINUS(8)),
	{ UDI_PIO_CSKIP + R0, B4, UDI_PIO_NNEG }, BR(36),
	FIFO_WR8,
	ADDI(R5, MINUS(8)), BR(33),
	LABEL(36),
	{ UDI_PIO_AND_IMM + R3, B4, SUNXI_MMC_STATUS_FIFO_FULL },
	SKIPZ(R3), BR(34),
	LDM(R7, R0),
	OUTI(R0, R1),
	ADDI(R7, 4), ADDI(R5, MINUS(1)), BR(33),
	LABEL(34),
	ADDI(R4, MINUS(1)), SKIPZ(R4), BR(33),
	LABEL(38),
	IMM(R6, 0), STS(R6, R7), IMM(R6, 4), STS(R6, R5),
	ENDI(0)
};

#define L_FIFO_READ	1
#define L_FIFO_WRITE	2

/*
 * Interrupt preprocessing.  Label 0 arms (no event).  Labels 1-3: MINT
 * (RINT & IMASK) and IDST & IDIE; both zero -> UNCLAIMED.  Otherwise
 * IMASK = IDIE = 0, which drops the line, and the result is MINT bits
 * 15..1 with bit 0 = "IDMAC status pending": a hint; the region reads
 * and clears RINT/IDST itself and re-arms the masks.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IND(R0, SUNXI_MMC_MINT),
	IND(R1, SUNXI_MMC_IDST),
	IND(R2, SUNXI_MMC_IDIE),
	{ UDI_PIO_AND + R1, B4, R2 },
	MOV(R3, R0),
	{ UDI_PIO_OR + R3, B4, R1 },
	SKIPNZ(R3), BR(9),
	IMM(R4, 0),
	OUTD(R4, SUNXI_MMC_IMASK),
	OUTD(R4, SUNXI_MMC_IDIE),
	{ UDI_PIO_AND_IMM + R0, B4, 0xFFFE },
	SKIPZ(R1),
	{ UDI_PIO_OR_IMM + R0, B4, 1 },
	{ UDI_PIO_END, UDI_PIO_2BYTE, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

struct sx_rdata;

typedef struct {
	struct sx_rdata	*rd;
	udi_ubit32_t	child_ID;
} sx_chan_t;

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t h;
} sx_page_t;

/* queued operations */
#define K_CMD		1
#define K_IOS		2
#define K_BIND		3	/* child bind: power off, then bind_ack */
#define K_UNBIND	4	/* child unbind: power off, then unbind_ack */

typedef struct {
	udi_ubit8_t	kind;
	void		*cb;
} sx_q_t;

/* child */
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* commands of one cmd_req */
#define SUB_SBC		0
#define SUB_MAIN	1
#define SUB_STOP	2

/* phases of the engine */
enum {
	PH_IDLE,
	PH_BIND_RESET_W,		/* parent bind: controller reset */
	PH_OFF, PH_OFF_W,		/* child bind / unbind: power off */
	PH_IOS, PH_IOS_W, PH_IOS_FIX_W,
	PH_C_START, PH_C_SYNC, PH_C_SYNC_W, PH_C_ISSUE, PH_C_ISSUE_W,
	PH_C_WAIT, PH_C_POLL_W, PH_C_FIFO_W, PH_C_BUSY, PH_C_BUSY_W,
	PH_C_RESET, PH_C_RESET_W, PH_C_FULL_W, PH_C_CLEAN, PH_C_CLEAN_W,
	PH_C_SYNCIN, PH_C_SYNCIN_W, PH_C_COPY, PH_C_COPY_W, PH_C_FINISH,
	PH_TD_RESET, PH_TD_RESET_W, PH_TD_DETACH_W, PH_TD_FREE, PH_DEAD
};

typedef struct sx_rdata {
	udi_init_context_t init_context;

	/* parent, bind */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t pio, isr;
	udi_cb_t	*eng_gcb, *tick_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		n_event;
	int		init_i;
	udi_boolean_t	bound;
	udi_ubit8_t	attr[64];

	/* configuration */
	udi_ubit32_t	mod_hz;		/* module clock */
	udi_boolean_t	mod_assumed;
	udi_ubit32_t	fifo_off;
	udi_boolean_t	a64;		/* new timings, DATA0 mask */
	udi_ubit32_t	reg_size;
	udi_boolean_t	use_dma;
	char		compat[40];
	sx_page_t	pg[SX_NDATA + 1];	/* data pages, descriptors */
	int		npg;

	/* the script engine */
	udi_ubit32_t	*vm;
	udi_ubit16_t	vm_n;
	udi_ubit32_t	poll_ms;
	udi_boolean_t	timed_out;
	udi_boolean_t	wait;		/* an async call is outstanding */
	udi_status_t	ast;		/* its status */
	int		ph;
	udi_boolean_t	in_adv, again;

	/* hardware shadow */
	udi_ubit32_t	gctl;		/* GCTRL base value */
	udi_ubit32_t	clkcr;
	udi_ubit32_t	width_reg;
	udi_ubit32_t	imask, idie;

	/* slot */
	udi_boolean_t	power;
	udi_ubit8_t	bus_width, timing;
	udi_ubit32_t	clock_hz;
	udi_boolean_t	need_init;	/* 80 clocks before the next command */
	udi_ubit32_t	slot_gen;
	int		child;
	udi_x_mmc_event_cb_t *ev_cb;

	/* the queue */
	sx_q_t		q[SX_Q];
	int		qh, qn;
	int		ncmd;		/* cmd_reqs received, not acked */
	sx_q_t		cur;

	/* ios in progress */
	udi_ubit32_t	n_clkcr, n_hz, n_width;
	udi_boolean_t	n_power;

	/* the command in progress */
	int		sub;
	udi_status_t	st;
	udi_ubit32_t	cmdval;
	udi_ubit32_t	xbytes;
	int		nused;		/* data pages used */
	int		si;		/* sync / copy index */
	udi_boolean_t	autostop, need_stop, stop_sent, full_reset;
	udi_ubit32_t	err_mask;	/* RINT errors this command honours */
	udi_boolean_t	cmd_done, resp_got, main_resp;
	udi_ubit32_t	rint, idst, rint_main;
	udi_ubit32_t	resp[4];
	udi_ubit32_t	stop_resp;
	int		left_ms;
	udi_ubit32_t	busy_ms;
	udi_ubit32_t	pio_pos;
	udi_boolean_t	fifo_stalled;
	udi_ubit32_t	fifo_words;	/* words asked of the last FIFO trans */
	udi_buf_t	*nbuf;		/* READ: the buffer being built */
	udi_ubit16_t	pi_rint, pi_idst, pi_status, pi_resp;

	/* wake-ups */
	udi_boolean_t	hint, tick_due, tick_armed;
	udi_ubit32_t	tick_ms;
	udi_ubit32_t	hint_bits;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
} sx_rdata_t;

static void adv(sx_rdata_t *rd);
static void tick_arm(sx_rdata_t *rd);

/* ---- helpers ------------------------------------------------------------------ */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
scratch_put(udi_cb_t *gcb, int i, udi_ubit32_t v)
{
	udi_memcpy((udi_ubit8_t *)gcb->scratch + 4 * i, &v, 4);
}

static udi_ubit32_t
scratch_get(udi_cb_t *gcb, int i)
{
	udi_ubit32_t v;

	udi_memcpy(&v, (udi_ubit8_t *)gcb->scratch + 4 * i, 4);
	return v;
}

static udi_ubit8_t
slot_state(sx_rdata_t *rd)
{
	return (udi_ubit8_t)(UDI_X_MMC_ST_PRESENT |
			     (rd->power ? UDI_X_MMC_ST_POWERED : 0));
}

static udi_ubit32_t
f_max(sx_rdata_t *rd)
{
	return rd->mod_hz < SX_FMAX ? rd->mod_hz : SX_FMAX;
}

static udi_ubit32_t
f_min(sx_rdata_t *rd)
{
	return (rd->mod_hz + 509) / 510;	/* CLKDIV 255 */
}

/* the CLKDIV for `want' Hz (<= f_max) and the rate it gives */
static udi_ubit32_t
clk_div(sx_rdata_t *rd, udi_ubit32_t want, udi_ubit32_t *hz)
{
	udi_ubit32_t div;

	if (want >= rd->mod_hz) {
		*hz = rd->mod_hz;
		return 0;
	}
	div = (rd->mod_hz + 2 * want - 1) / (2 * want);
	if (div > 255)
		div = 255;
	*hz = rd->mod_hz / (2 * div);
	return div;
}

/* ---- the script engine ------------------------------------------------------------ */

static void
s_begin(sx_rdata_t *rd)
{
	rd->vm_n = 0;
}

static udi_ubit16_t
s_op(sx_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(rd->vm_n < VM_MAXENT - 1);
	w = rd->vm + VM_HDR / 4 + 4 * rd->vm_n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return rd->vm_n++;
}

#define W32(rd, o, v)	s_op((rd), OP_W32, (o), (v), 0)
#define R32(rd, o)	s_op((rd), OP_R32, (o), 0, 0)
#define RCLR(rd, o)	s_op((rd), OP_RCLR, (o), 0, 0)
#define POLL(rd, o, m, x) s_op((rd), OP_POLL, (o), (m), (x))
#define RMW(rd, o, a, b) s_op((rd), OP_RMW, (o), (a), (b))
#define WAITMS(rd, ms)	s_op((rd), OP_WAIT, 0, (ms), 0)

static udi_ubit32_t
s_val(sx_rdata_t *rd, udi_ubit16_t i)
{
	return rd->vm[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;

	udi_pio_trans(eng_trans_done, gcb, rd->pio, 0, NULL, rd->vm);
}

static void
eng_wait(sx_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, rd->eng_gcb, t);
}

static void
async_done(sx_rdata_t *rd, udi_status_t st)
{
	rd->wait = FALSE;
	rd->ast = st;
	adv(rd);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	sx_rdata_t *rd = gcb->context;
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = rd->vm[0];
		eng_wait(rd, rd->vm[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (rd->poll_ms > 0) {
			rd->poll_ms--;
			rd->vm[0] -= 16;		/* re-run that poll */
			eng_wait(rd, 1);
			return;
		}
		rd->timed_out = TRUE;
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("sunxi: register script failed (%d)\n",
				 (int)result);
		st = UDI_STAT_HW_PROBLEM;
	}
	async_done(rd, st);
}

/* run the built script; the phase moves on at async_done */
static void
eng_run(sx_rdata_t *rd, udi_ubit32_t poll_ms, int next_ph)
{
	s_op(rd, OP_END, 0, 0, 0);
	rd->vm[0] = VM_HDR;
	rd->vm[1] = 0;
	rd->vm[2] = VM_POLL_LOOPS;
	rd->vm[3] = 0;
	rd->timed_out = FALSE;
	rd->poll_ms = poll_ms;
	rd->wait = TRUE;
	rd->ph = next_ph;
	udi_pio_trans(eng_trans_done, rd->eng_gcb, rd->pio, 0, NULL, rd->vm);
}

/*
 * Set CLKCR and update the card clock: CMD START | UPCLK_ONLY |
 * WAIT_PRE_OVER, START clears.  The A64's controller waits for a card that
 * holds DATA0 low before it changes the clock, and a card without a clock
 * never lets go: DATA0 is masked meanwhile.
 */
static void
s_upclk(sx_rdata_t *rd, udi_ubit32_t clkcr)
{
	W32(rd, SUNXI_MMC_CLKCR, clkcr |
	    (rd->a64 ? SUNXI_MMC_CLKCR_MASK_DATA0 : 0));
	W32(rd, SUNXI_MMC_CMD, SX_UPCLK);
	POLL(rd, SUNXI_MMC_CMD, SUNXI_MMC_CMD_START, 0);
	if (rd->a64)
		W32(rd, SUNXI_MMC_CLKCR, clkcr);
}

/*
 * The A64's sample point comes from the controller ("new timing" mode and
 * its delay chain), not from the clock phases in the CCU.
 */
static void
s_timing(sx_rdata_t *rd)
{
	if (!rd->a64)
		return;
	RMW(rd, SUNXI_MMC_NTSR, 0xFFFFFFFFUL, SUNXI_MMC_NTSR_MODE_SELECT);
	W32(rd, SUNXI_MMC_SAMP_DL, SUNXI_MMC_SAMP_DL_SW_EN);
}

/* the whole controller: soft reset, then every register we own */
static void
s_reinit(sx_rdata_t *rd)
{
	RMW(rd, SUNXI_MMC_GCTRL, 0xFFFFFFFFUL, SUNXI_MMC_GCTRL_RESET);
	POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_RESET, 0);
	W32(rd, SUNXI_MMC_TIMEOUT, 0xFFFFFFFFUL);
	W32(rd, SUNXI_MMC_IMASK, 0);
	W32(rd, SUNXI_MMC_RINT, 0xFFFFFFFFUL);
	W32(rd, SUNXI_MMC_DMAC, 0);
	W32(rd, SUNXI_MMC_IDIE, 0);
	W32(rd, SUNXI_MMC_IDST, 0x3FF);
	W32(rd, SUNXI_MMC_GCTRL, rd->gctl);
	W32(rd, SUNXI_MMC_FTRGLEVEL, SUNXI_MMC_FTRGLEVEL_A20);
	W32(rd, SUNXI_MMC_WIDTH, rd->width_reg);
	s_timing(rd);
	if (rd->clkcr & SUNXI_MMC_CLKCR_CARDCLKON)
		s_upclk(rd, rd->clkcr);
	else
		W32(rd, SUNXI_MMC_CLKCR, rd->clkcr);
	rd->imask = rd->idie = 0;
}

/* ---- tick and interrupts --------------------------------------------------------- */

static udi_boolean_t
cmd_active(sx_rdata_t *rd)
{
	return rd->cur.kind == K_CMD;
}

static void
tick(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;

	rd->tick_armed = FALSE;
	if (rd->ph >= PH_TD_RESET_W)
		return;
	if (cmd_active(rd)) {
		rd->left_ms -= (int)rd->tick_ms;
		rd->tick_due = TRUE;
	}
	tick_arm(rd);
	adv(rd);
}

static void
tick_arm(sx_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_armed || rd->ph >= PH_TD_RESET_W)
		return;
	rd->tick_ms = cmd_active(rd) ? SX_TICK_ACTIVE : SX_TICK_IDLE;
	t.seconds = 0;
	t.nanoseconds = rd->tick_ms * 1000000UL;
	rd->tick_armed = TRUE;
	udi_timer_start(tick, rd->tick_gcb, t);
}

static void
sx_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->hint_bits |= cb->intr_result;
	udi_intr_event_rdy(cb);
	rd->hint = TRUE;
	adv(rd);
}

static void
sx_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- the queue ------------------------------------------------------------------- */

static udi_boolean_t
q_put(sx_rdata_t *rd, udi_ubit8_t kind, void *cb)
{
	if (rd->qn == SX_Q)
		return FALSE;
	rd->q[(rd->qh + rd->qn) % SX_Q].kind = kind;
	rd->q[(rd->qh + rd->qn) % SX_Q].cb = cb;
	rd->qn++;
	return TRUE;
}

static void
cmd_fields_clear(udi_x_mmc_cmd_cb_t *cb)
{
	cb->resp[0] = cb->resp[1] = cb->resp[2] = cb->resp[3] = 0;
	cb->done = 0;
	cb->stop_resp = 0;
	cb->detail = 0;
}

static void
cmd_fail(sx_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb, udi_status_t st)
{
	cmd_fields_clear(cb);
	rd->ncmd--;
	udi_x_mmc_cmd_ack(cb, st);
}

static void
ios_ack(sx_rdata_t *rd, udi_x_mmc_ios_cb_t *cb, udi_status_t st)
{
	cb->clock = rd->clock_hz;
	cb->state = slot_state(rd);
	cb->slot_gen = rd->slot_gen;
	udi_x_mmc_ios_ack(cb, st);
}

/* the queued cmd and ios requests fail TERMINATED (child unbinding) */
static void
q_purge(sx_rdata_t *rd)
{
	int n = rd->qn, i;
	sx_q_t e;

	for (i = 0; i < n; i++) {
		e = rd->q[rd->qh];
		rd->qh = (rd->qh + 1) % SX_Q;
		rd->qn--;
		if (e.kind == K_CMD)
			cmd_fail(rd, e.cb, UDI_STAT_TERMINATED);
		else if (e.kind == K_IOS)
			ios_ack(rd, e.cb, UDI_STAT_TERMINATED);
		else
			q_put(rd, e.kind, e.cb);
	}
}

/* ---- commands --------------------------------------------------------------------- */

static udi_x_mmc_cmd_cb_t *
cur_cmd(sx_rdata_t *rd)
{
	return (udi_x_mmc_cmd_cb_t *)rd->cur.cb;
}

/* validation at the head of the queue */
static udi_status_t
cmd_check(sx_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb)
{
	if (cb->slot_gen != 0 && cb->slot_gen != rd->slot_gen)
		return UDI_X_MMC_STAT_CARD_CHANGED;
	if (!rd->power || rd->clock_hz == 0)
		return UDI_STAT_INVALID_STATE;
	/* malformed (or beyond the bind ack's limits): NOT_UNDERSTOOD; a
	 * response type this host lacks: NOT_SUPPORTED (META_CATALOGUE.md
	 * 1.3) */
	if (cb->opcode > 63 || cb->data > UDI_X_MMC_DATA_WRITE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->resp_type > UDI_X_MMC_RSP_R7)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data != UDI_X_MMC_DATA_NONE) {
		if (cb->blksz == 0 || cb->blksz > SX_BLKLEN ||
		    cb->blocks == 0 || cb->blocks > SX_MAXBLOCKS ||
		    cb->resp_type == UDI_X_MMC_RSP_NONE)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (cb->data == UDI_X_MMC_DATA_WRITE &&
		    (cb->data_buf == NULL || cb->data_buf->buf_size !=
		     (udi_size_t)cb->blocks * cb->blksz))
			return UDI_STAT_NOT_UNDERSTOOD;
	}
	return UDI_OK;
}

static udi_ubit32_t
resp_flags(udi_ubit8_t type)
{
	switch (type) {
	case UDI_X_MMC_RSP_NONE:
		return 0;
	case UDI_X_MMC_RSP_R2:
		return SUNXI_MMC_CMD_RSP_EXP | SUNXI_MMC_CMD_LONG_RSP |
			SUNXI_MMC_CMD_CHECK_RSP_CRC;
	case UDI_X_MMC_RSP_R3:
		return SUNXI_MMC_CMD_RSP_EXP;
	default:		/* R1, R1b, R6, R7 */
		return SUNXI_MMC_CMD_RSP_EXP | SUNXI_MMC_CMD_CHECK_RSP_CRC;
	}
}

static udi_ubit32_t
page_len(sx_rdata_t *rd, int i)
{
	udi_ubit32_t off = (udi_ubit32_t)i * SX_PAGE;

	return rd->xbytes - off < SX_PAGE ? rd->xbytes - off : SX_PAGE;
}

/* set up the command at the head of the queue; FALSE: acked already */
static udi_boolean_t
c_start(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_status_t st = cmd_check(rd, cb);
	udi_ubit8_t *d;
	udi_ubit32_t len, cfg, dbus;
	int i;

	if (st != UDI_OK) {
		rd->cur.kind = 0;
		cmd_fail(rd, cb, st);
		return FALSE;
	}
	rd->st = UDI_OK;
	rd->need_stop = rd->stop_sent = rd->full_reset = FALSE;
	rd->stop_resp = 0;
	rd->rint_main = 0;
	rd->main_resp = FALSE;
	rd->resp[0] = rd->resp[1] = rd->resp[2] = rd->resp[3] = 0;
	rd->nbuf = NULL;
	rd->xbytes = 0;
	rd->nused = 0;
	rd->autostop = FALSE;
	if (cb->data == UDI_X_MMC_DATA_NONE)
		return TRUE;
	rd->xbytes = cb->blocks * cb->blksz;
	rd->nused = (int)((rd->xbytes + SX_PAGE - 1) / SX_PAGE);
	/*
	 * DATA_F_STOP: CMD12 is sent by the driver after the data, not by
	 * the controller's auto-stop: neither BSD driver nor the register
	 * map says where the auto-stop response lands, and stop_resp must
	 * carry CMD12's card status.
	 */
	rd->autostop = FALSE;
	if (cb->data == UDI_X_MMC_DATA_WRITE) {
		for (i = 0; i < rd->nused; i++)
			udi_buf_read(cb->data_buf, (udi_size_t)i * SX_PAGE,
				     page_len(rd, i), rd->pg[i].va);
	} else if (cb->data_buf != NULL) {
		/* READ: a new buffer is built from the pages */
		udi_buf_free(cb->data_buf);
		cb->data_buf = NULL;
	}
	if (!rd->use_dma)
		return TRUE;
	/* one descriptor per page (NetBSD sunxi_mmc_dma_prepare) */
	d = rd->pg[SX_NDATA].va;
	dbus = rd->pg[SX_NDATA].bus;
	for (i = 0; i < rd->nused; i++, d += SUNXI_MMC_IDMA_DESC_SIZE) {
		len = page_len(rd, i);
		cfg = SUNXI_MMC_IDMA_CONFIG_CH | SUNXI_MMC_IDMA_CONFIG_OWN;
		if (i == 0)
			cfg |= SUNXI_MMC_IDMA_CONFIG_FD;
		if (i == rd->nused - 1) {
			cfg |= SUNXI_MMC_IDMA_CONFIG_LD |
				SUNXI_MMC_IDMA_CONFIG_ER;
			put32(d + 12, 0);
		} else {
			cfg |= SUNXI_MMC_IDMA_CONFIG_DIC;
			put32(d + 12, dbus + (udi_ubit32_t)(i + 1) *
			      SUNXI_MMC_IDMA_DESC_SIZE);
		}
		put32(d, cfg);
		put32(d + 4, len);
		put32(d + 8, rd->pg[i].bus);
	}
	return TRUE;
}

static void
sync_done(udi_cb_t *gcb)
{
	async_done(gcb->context, UDI_OK);
}

/* IMASK for the command in flight */
static udi_ubit32_t
c_imask(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_ubit32_t m = SUNXI_MMC_INT_CMD_DONE | rd->err_mask;

	if (rd->sub != SUB_MAIN || cb->data == UDI_X_MMC_DATA_NONE)
		return m;
	m |= rd->autostop ? SUNXI_MMC_INT_AUTO_CMD_DONE :
		SUNXI_MMC_INT_DATA_OVER;
	if (!rd->use_dma && rd->pio_pos < rd->xbytes)
		m |= cb->data == UDI_X_MMC_DATA_READ ?
			SUNXI_MMC_INT_RX_DATA_REQ : SUNXI_MMC_INT_TX_DATA_REQ;
	return m;
}

/* issue rd->sub (NetBSD sunxi_mmc_exec_command's register writes) */
static void
c_issue(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_ubit32_t cmd, arg, ms;
	udi_boolean_t data = FALSE, rd_dir = FALSE;

	rd->cmd_done = rd->resp_got = FALSE;
	rd->rint = rd->idst = 0;
	rd->hint = rd->tick_due = FALSE;
	rd->fifo_stalled = FALSE;
	rd->pio_pos = 0;
	switch (rd->sub) {
	case SUB_SBC:
		cmd = resp_flags(UDI_X_MMC_RSP_R1) | 23;
		arg = cb->sbc_arg;
		rd->left_ms = 1000;
		break;
	case SUB_STOP:
		cmd = resp_flags(UDI_X_MMC_RSP_R1B) |
			SUNXI_MMC_CMD_STOP_ABORT_CMD | 12;
		arg = 0;
		rd->left_ms = 1000;
		break;
	default:
		cmd = resp_flags(cb->resp_type) | cb->opcode;
		arg = cb->arg;
		ms = cb->timeout_ms;
		if (ms == 0)
			ms = (cb->data == UDI_X_MMC_DATA_WRITE ||
			      cb->resp_type == UDI_X_MMC_RSP_R1B) ? 3000 : 1000;
		if (cb->data != UDI_X_MMC_DATA_NONE) {
			data = TRUE;
			rd_dir = cb->data == UDI_X_MMC_DATA_READ;
			cmd |= SUNXI_MMC_CMD_DATA_EXP |
				SUNXI_MMC_CMD_WAIT_PRE_OVER;
			if (!rd_dir)
				cmd |= SUNXI_MMC_CMD_WRITE;
			if (rd->autostop)
				cmd |= SUNXI_MMC_CMD_SEND_AUTO_STOP;
			/* plus the transfer at the clock and width set */
			ms += rd->xbytes * 8UL / (rd->clock_hz / 1000 *
			      rd->bus_width + 1) + 1;
		}
		rd->left_ms = (int)(ms > 0x7FFFFFFFUL ? 0x7FFFFFFFUL : ms);
		break;
	}
	/*
	 * TIMEOUT is all ones: the hardware data timeout is 0xFFFFFF card
	 * clocks (0.34 s at 50 MHz), shorter than write busy and than the
	 * time the client allows.  When it is, RINT bit 9 is masked and
	 * ignored and left_ms alone bounds the command.
	 */
	rd->err_mask = SX_INT_ERR;
	if (rd->clock_hz >= 1000 && (udi_ubit32_t)rd->left_ms >
	    0xFFFFFFUL / (rd->clock_hz / 1000))
		rd->err_mask &= ~SUNXI_MMC_INT_DATA_TIMEOUT;
	if (rd->need_init || (cmd & SUNXI_MMC_CMD_INDEX) == 0)
		cmd |= SUNXI_MMC_CMD_SEND_INIT_SEQ;
	rd->need_init = FALSE;
	rd->cmdval = cmd;
	rd->imask = c_imask(rd);
	rd->idie = (data && rd_dir && rd->use_dma) ?
		SUNXI_MMC_IDST_RECEIVE_INT : 0;

	s_begin(rd);
	POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_RESET, 0);
	W32(rd, SUNXI_MMC_IMASK, rd->imask);
	W32(rd, SUNXI_MMC_RINT, 0xFFFFFFFFUL);
	W32(rd, SUNXI_MMC_IDST, 0x3FF);
	if (data) {
		W32(rd, SUNXI_MMC_BLKSZ, cb->blksz);
		W32(rd, SUNXI_MMC_BYTECNT, rd->xbytes);
	}
	W32(rd, SUNXI_MMC_ARG, arg);
	if (data && rd->use_dma) {
		W32(rd, SUNXI_MMC_DLBA, rd->pg[SX_NDATA].bus);
		W32(rd, SUNXI_MMC_FTRGLEVEL, SUNXI_MMC_FTRGLEVEL_A20);
		W32(rd, SUNXI_MMC_GCTRL, rd->gctl | SUNXI_MMC_GCTRL_DMAEN);
		W32(rd, SUNXI_MMC_GCTRL, rd->gctl | SUNXI_MMC_GCTRL_DMAEN |
		    SUNXI_MMC_GCTRL_DMARESET);
		POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_DMARESET, 0);
		W32(rd, SUNXI_MMC_DMAC, SUNXI_MMC_DMAC_SOFTRESET);
		W32(rd, SUNXI_MMC_IDIE, rd->idie);
		W32(rd, SUNXI_MMC_DMAC, SUNXI_MMC_DMAC_IDMA_ON |
		    SUNXI_MMC_DMAC_FIX_BURST);
	}
	W32(rd, SUNXI_MMC_CMD, SUNXI_MMC_CMD_START | cmd);
	eng_run(rd, 20, PH_C_ISSUE_W);
}

/* read and clear the status; re-arm the masks the ISR dropped */
static void
c_poll(sx_rdata_t *rd)
{
	rd->hint = rd->tick_due = FALSE;
	rd->fifo_stalled = FALSE;
	rd->imask = c_imask(rd);
	s_begin(rd);
	rd->pi_rint = RCLR(rd, SUNXI_MMC_RINT);
	rd->pi_idst = RCLR(rd, SUNXI_MMC_IDST);
	rd->pi_status = R32(rd, SUNXI_MMC_STATUS);
	rd->pi_resp = 0xFFFF;
	if (!rd->resp_got) {
		rd->pi_resp = R32(rd, SUNXI_MMC_RESP0);
		R32(rd, SUNXI_MMC_RESP1);
		R32(rd, SUNXI_MMC_RESP2);
		R32(rd, SUNXI_MMC_RESP3);
	}
	W32(rd, SUNXI_MMC_IMASK, rd->imask);
	W32(rd, SUNXI_MMC_IDIE, rd->idie);
	eng_run(rd, 0, PH_C_POLL_W);
}

/* move FIFO words (PIO) for the page under pio_pos */
static void fifo_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		      udi_ubit16_t result);

static void
c_fifo(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	int i = (int)(rd->pio_pos / SX_PAGE);
	udi_ubit32_t off = rd->pio_pos % SX_PAGE;
	udi_ubit32_t n = page_len(rd, i) - off;

	rd->fifo_words = (n + 3) / 4;
	scratch_put(rd->eng_gcb, 0, off);
	scratch_put(rd->eng_gcb, 1, rd->fifo_words);
	scratch_put(rd->eng_gcb, 2, rd->fifo_off);
	scratch_put(rd->eng_gcb, 3, SX_FIFO_SPIN);
	rd->wait = TRUE;
	rd->ph = PH_C_FIFO_W;
	udi_pio_trans(fifo_done, rd->eng_gcb, rd->pio,
		      cb->data == UDI_X_MMC_DATA_READ ? L_FIFO_READ :
		      L_FIFO_WRITE, NULL, rd->pg[i].va);
}

static void
fifo_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	sx_rdata_t *rd = gcb->context;
	udi_ubit32_t moved = rd->fifo_words - scratch_get(gcb, 1);

	(void)buf; (void)result;
	if (moved == 0)
		rd->fifo_stalled = TRUE;
	rd->pio_pos += moved * 4;
	if (rd->pio_pos > rd->xbytes)
		rd->pio_pos = rd->xbytes;
	async_done(rd, st);
}

static udi_status_t
rint_status(udi_ubit32_t r, udi_ubit32_t idst, udi_ubit32_t mask)
{
	r &= mask;
	if (r & SUNXI_MMC_INT_RESP_TIMEOUT)
		return UDI_X_MMC_STAT_CMD_TIMEOUT;
	if (r & SUNXI_MMC_INT_RESP_CRC_ERR)
		return UDI_X_MMC_STAT_CMD_CRC;
	if (r & SUNXI_MMC_INT_RESP_ERR)
		return UDI_X_MMC_STAT_CMD_ERROR;
	if (r & SUNXI_MMC_INT_DATA_CRC_ERR)
		return UDI_X_MMC_STAT_DATA_CRC;
	if (r & SUNXI_MMC_INT_DATA_TIMEOUT)
		return UDI_X_MMC_STAT_DATA_TIMEOUT;
	if (r & SUNXI_MMC_INT_HW_LOCKED)
		return UDI_STAT_HW_PROBLEM;
	if (r & SX_INT_ERR)
		return UDI_X_MMC_STAT_DATA_ERROR;
	if (idst & SUNXI_MMC_IDST_ERROR)
		return UDI_X_MMC_STAT_DATA_ERROR;
	return UDI_OK;
}

/* an error in rd->sub: record it, then recover */
static void
c_error(sx_rdata_t *rd, udi_status_t st, udi_boolean_t data_phase)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);

	if (rd->st == UDI_OK)
		rd->st = st;
	if (rd->sub == SUB_MAIN && data_phase && !rd->stop_sent &&
	    (cb->data_flags & UDI_X_MMC_DATA_F_STOP))
		rd->need_stop = TRUE;
	if (st == UDI_STAT_HW_PROBLEM)
		rd->full_reset = TRUE;
	if (cb->data != UDI_X_MMC_DATA_NONE || st == UDI_STAT_HW_PROBLEM ||
	    st == UDI_X_MMC_STAT_DATA_TIMEOUT)
		udi_debug_printf("sunxi: CMD%u (sub %d) failed: status 0x%x, "
				 "RINT 0x%08x IDST 0x%08x\n",
				 (unsigned)cb->opcode, rd->sub,
				 (unsigned)st, (unsigned)rd->rint,
				 (unsigned)rd->idst);
	rd->ph = PH_C_RESET;
}

/* what the last poll found */
static void
c_eval(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_ubit32_t r;
	udi_status_t st;
	udi_boolean_t data = rd->sub == SUB_MAIN &&
		cb->data != UDI_X_MMC_DATA_NONE;
	udi_boolean_t over;
	int k;

	rd->rint |= s_val(rd, rd->pi_rint);
	rd->idst |= s_val(rd, rd->pi_idst);
	r = rd->rint;
	if (rd->sub == SUB_MAIN)
		rd->rint_main = r;
	if ((r & SUNXI_MMC_INT_CMD_DONE) && !rd->resp_got &&
	    rd->pi_resp != 0xFFFF) {
		rd->resp_got = TRUE;
		if (rd->sub == SUB_MAIN) {
			rd->main_resp = TRUE;
			for (k = 0; k < 4; k++)
				rd->resp[k] = s_val(rd,
					(udi_ubit16_t)(rd->pi_resp + k));
		} else if (rd->sub == SUB_STOP)
			rd->stop_resp = s_val(rd, rd->pi_resp);
	}
	if (r & SUNXI_MMC_INT_CMD_DONE)
		rd->cmd_done = TRUE;
	st = rint_status(r, data && rd->use_dma ? rd->idst : 0, rd->err_mask);
	if (st != UDI_OK) {
		c_error(rd, st, data && !(r & SUNXI_MMC_INT_CMD_ERROR));
		return;
	}
	over = FALSE;
	if (rd->cmd_done) {
		if (!data)
			over = TRUE;
		else if (r & (rd->autostop ? SUNXI_MMC_INT_AUTO_CMD_DONE :
			      SUNXI_MMC_INT_DATA_OVER)) {
			over = TRUE;
			if (rd->use_dma && cb->data == UDI_X_MMC_DATA_READ &&
			    !(rd->idst & SUNXI_MMC_IDST_RECEIVE_INT))
				over = FALSE;
			if (!rd->use_dma && rd->pio_pos < rd->xbytes)
				over = FALSE;
		}
	}
	if (over) {
		if (rd->sub == SUB_SBC) {
			rd->sub = SUB_MAIN;
			rd->ph = PH_C_ISSUE;
			return;
		}
		if (rd->sub == SUB_MAIN && data && !rd->stop_sent &&
		    (cb->data_flags & UDI_X_MMC_DATA_F_STOP)) {
			rd->stop_sent = TRUE;
			rd->sub = SUB_STOP;
			rd->ph = PH_C_ISSUE;
			return;
		}
		if (rd->sub == SUB_STOP ||
		    cb->resp_type == UDI_X_MMC_RSP_R1B ||
		    cb->data == UDI_X_MMC_DATA_WRITE) {
			rd->busy_ms = cb->timeout_ms != 0 ? cb->timeout_ms :
				3000;
			rd->ph = PH_C_BUSY;
			return;
		}
		rd->ph = PH_C_CLEAN;
		return;
	}
	if (rd->left_ms <= 0) {
		/* no CMD_DONE at all: the controller did not run it */
		if (!rd->cmd_done)
			c_error(rd, UDI_STAT_HW_PROBLEM, FALSE);
		else
			c_error(rd, UDI_X_MMC_STAT_DATA_TIMEOUT, data);
		return;
	}
	rd->ph = PH_C_WAIT;
}

/* the response in the metalanguage's layout */
static void
c_finish(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_status_t st = rd->st;

	cmd_fields_clear(cb);
	if (rd->main_resp) {
		if (cb->resp_type == UDI_X_MMC_RSP_R2) {
			cb->resp[0] = rd->resp[3];
			cb->resp[1] = rd->resp[2];
			cb->resp[2] = rd->resp[1];
			cb->resp[3] = rd->resp[0] & 0xFFFFFF00UL;
		} else if (cb->resp_type != UDI_X_MMC_RSP_NONE) {
			cb->resp[0] = rd->resp[0];
		}
	}
	if (st == UDI_OK && cb->data != UDI_X_MMC_DATA_NONE)
		cb->done = cb->blocks;
	cb->stop_resp = rd->stop_resp;
	cb->detail = rd->rint_main;
	if (cb->data == UDI_X_MMC_DATA_READ) {
		cb->data_buf = rd->nbuf;
		rd->nbuf = NULL;
	}
	rd->cur.kind = 0;
	rd->ph = PH_IDLE;
	rd->ncmd--;
	udi_x_mmc_cmd_ack(cb, st);
}

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	sx_rdata_t *rd = gcb->context;

	rd->nbuf = new_buf;
	rd->si++;
	async_done(rd, UDI_OK);
}

/* the steps of a command */
static void
c_step(sx_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_boolean_t reading = cb->data == UDI_X_MMC_DATA_READ;

	switch (rd->ph) {
	case PH_C_START:
		if (!c_start(rd)) {
			rd->ph = PH_IDLE;
			break;
		}
		tick_arm(rd);
		rd->si = 0;
		rd->ph = PH_C_SYNC;
		break;
	case PH_C_SYNC:
		/* the descriptors and data pages to the device */
		if (!rd->use_dma || rd->si > rd->nused || rd->nused == 0) {
			rd->sub = (cb->data != UDI_X_MMC_DATA_NONE &&
				   (cb->data_flags &
				    UDI_X_MMC_DATA_F_SET_COUNT)) ?
				SUB_SBC : SUB_MAIN;
			rd->ph = PH_C_ISSUE;
			break;
		}
		rd->wait = TRUE;
		rd->ph = PH_C_SYNC_W;
		if (rd->si == rd->nused)
			udi_dma_sync(sync_done, rd->eng_gcb,
				     rd->pg[SX_NDATA].h, 0,
				     (udi_size_t)rd->nused *
				     SUNXI_MMC_IDMA_DESC_SIZE, UDI_DMA_OUT);
		else
			udi_dma_sync(sync_done, rd->eng_gcb, rd->pg[rd->si].h,
				     0, page_len(rd, rd->si), UDI_DMA_OUT);
		return;
	case PH_C_SYNC_W:
		rd->si++;
		rd->ph = PH_C_SYNC;
		break;
	case PH_C_ISSUE:
		c_issue(rd);
		return;
	case PH_C_ISSUE_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, UDI_STAT_HW_PROBLEM, FALSE);
			break;
		}
		rd->hint = TRUE;	/* look once at once: often done */
		rd->ph = PH_C_WAIT;
		break;
	case PH_C_WAIT:
		if (rd->hint || rd->tick_due || rd->left_ms <= 0) {
			c_poll(rd);
			return;
		}
		if (!rd->use_dma && rd->sub == SUB_MAIN &&
		    cb->data != UDI_X_MMC_DATA_NONE &&
		    rd->pio_pos < rd->xbytes && !rd->fifo_stalled &&
		    (!reading || rd->cmd_done)) {
			c_fifo(rd);
			return;
		}
		return;		/* until a hint or the tick */
	case PH_C_FIFO_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, UDI_STAT_HW_PROBLEM, TRUE);
			break;
		}
		if (rd->pio_pos >= rd->xbytes)
			rd->hint = TRUE;	/* look for DATA_OVER now */
		rd->ph = PH_C_WAIT;
		break;
	case PH_C_POLL_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, UDI_STAT_HW_PROBLEM, FALSE);
			break;
		}
		c_eval(rd);
		break;
	case PH_C_BUSY:
		/* R1b / write: the card holds DAT0 low while busy */
		s_begin(rd);
		POLL(rd, SUNXI_MMC_STATUS, SUNXI_MMC_STATUS_CARD_DATA_BUSY, 0);
		eng_run(rd, rd->busy_ms, PH_C_BUSY_W);
		return;
	case PH_C_BUSY_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, rd->timed_out ?
				UDI_X_MMC_STAT_DATA_TIMEOUT :
				UDI_STAT_HW_PROBLEM, FALSE);
			break;
		}
		rd->ph = PH_C_CLEAN;
		break;
	case PH_C_RESET:
		/* after an error: DMA + FIFO reset, update clock (NetBSD) */
		s_begin(rd);
		if (rd->full_reset) {
			s_reinit(rd);
			eng_run(rd, 100, PH_C_FULL_W);
			return;
		}
		W32(rd, SUNXI_MMC_IMASK, 0);
		W32(rd, SUNXI_MMC_IDIE, 0);
		W32(rd, SUNXI_MMC_DMAC, 0);
		W32(rd, SUNXI_MMC_GCTRL, rd->gctl | SUNXI_MMC_GCTRL_DMARESET |
		    SUNXI_MMC_GCTRL_FIFORESET);
		POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_RESET, 0);
		if (rd->clkcr & SUNXI_MMC_CLKCR_CARDCLKON)
			s_upclk(rd, rd->clkcr);
		W32(rd, SUNXI_MMC_RINT, 0xFFFFFFFFUL);
		W32(rd, SUNXI_MMC_IDST, 0x3FF);
		rd->imask = rd->idie = 0;
		eng_run(rd, 100, PH_C_RESET_W);
		return;
	case PH_C_RESET_W:
		if (rd->ast != UDI_OK) {
			udi_debug_printf("sunxi: FIFO/DMA reset failed: full "
					 "controller reset\n");
			if (rd->st == UDI_OK)
				rd->st = UDI_STAT_HW_PROBLEM;
			rd->full_reset = TRUE;
			rd->ph = PH_C_RESET;
			break;
		}
		/* FALLTHROUGH */
	case PH_C_FULL_W:
		if (rd->ph == PH_C_FULL_W && rd->ast != UDI_OK) {
			udi_debug_printf("sunxi: controller reset failed\n");
			rd->need_stop = FALSE;
		}
		rd->full_reset = FALSE;
		if (rd->need_stop) {
			rd->need_stop = FALSE;
			rd->stop_sent = TRUE;
			rd->sub = SUB_STOP;
			rd->ph = PH_C_ISSUE;
			break;
		}
		rd->ph = PH_C_CLEAN;
		break;
	case PH_C_CLEAN:
		/* NetBSD: interrupts off, status cleared, FIFO reset */
		s_begin(rd);
		W32(rd, SUNXI_MMC_IMASK, 0);
		W32(rd, SUNXI_MMC_IDIE, 0);
		W32(rd, SUNXI_MMC_DMAC, 0);
		W32(rd, SUNXI_MMC_RINT, 0xFFFFFFFFUL);
		W32(rd, SUNXI_MMC_IDST, 0x3FF);
		W32(rd, SUNXI_MMC_GCTRL, rd->gctl | SUNXI_MMC_GCTRL_FIFORESET);
		POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_RESET, 0);
		rd->imask = rd->idie = 0;
		eng_run(rd, 20, PH_C_CLEAN_W);
		return;
	case PH_C_CLEAN_W:
		if (rd->ast != UDI_OK && rd->st == UDI_OK)
			rd->st = UDI_STAT_HW_PROBLEM;
		rd->si = 0;
		rd->ph = reading ? PH_C_SYNCIN : PH_C_FINISH;
		break;
	case PH_C_SYNCIN:
		if (!rd->use_dma || rd->si >= rd->nused) {
			rd->si = 0;
			rd->ph = PH_C_COPY;
			break;
		}
		rd->wait = TRUE;
		rd->ph = PH_C_SYNCIN_W;
		udi_dma_sync(sync_done, rd->eng_gcb, rd->pg[rd->si].h, 0,
			     page_len(rd, rd->si), UDI_DMA_IN);
		return;
	case PH_C_SYNCIN_W:
		rd->si++;
		rd->ph = PH_C_SYNCIN;
		break;
	case PH_C_COPY:
		/* READ: the whole transfer into a new buffer, page by page */
		if (rd->si >= rd->nused) {
			rd->ph = PH_C_FINISH;
			break;
		}
		rd->wait = TRUE;
		rd->ph = PH_C_COPY_W;
		udi_buf_write(copy_done, rd->eng_gcb, rd->pg[rd->si].va,
			      page_len(rd, rd->si), rd->nbuf,
			      (udi_size_t)rd->si * SX_PAGE, 0, rd->path);
		return;
	case PH_C_COPY_W:
		rd->ph = PH_C_COPY;
		break;
	case PH_C_FINISH:
		c_finish(rd);
		break;
	default:
		return;
	}
	rd->again = TRUE;
}

/* ---- ios and power off ------------------------------------------------------------- */

/* the card clock off (and its update), as NetBSD sunxi_mmc_bus_clock */
static void
s_clock_off(sx_rdata_t *rd)
{
	if (rd->clkcr & SUNXI_MMC_CLKCR_CARDCLKON)
		s_upclk(rd, rd->clkcr & ~SUNXI_MMC_CLKCR_CARDCLKON);
}

static void
power_off_state(sx_rdata_t *rd)
{
	rd->power = FALSE;
	rd->clkcr &= ~SUNXI_MMC_CLKCR_CARDCLKON;
	rd->clock_hz = 0;
	rd->bus_width = 1;
	rd->width_reg = SUNXI_MMC_WIDTH_1;
	rd->timing = UDI_X_MMC_TIMING_LEGACY;
	rd->need_init = FALSE;
}

/* validate and script an ios_req; FALSE: acked already */
static udi_boolean_t
ios_start(sx_rdata_t *rd, udi_x_mmc_ios_cb_t *cb)
{
	udi_ubit32_t want, div, hz;
	udi_boolean_t on;

	if (cb->power > UDI_X_MMC_POWER_ON) {
		ios_ack(rd, cb, UDI_STAT_NOT_SUPPORTED);
		return FALSE;
	}
	on = cb->power == UDI_X_MMC_POWER_ON;
	if (on && ((cb->vdd != 20 && cb->vdd != 21) ||
		   (cb->bus_width != 1 && cb->bus_width != 4) ||
		   cb->timing > UDI_X_MMC_TIMING_MMC_HS ||
		   cb->signal != UDI_X_MMC_SIGNAL_330 ||
		   (cb->clock != 0 && cb->clock < f_min(rd)))) {
		ios_ack(rd, cb, UDI_STAT_NOT_SUPPORTED);
		return FALSE;
	}
	want = on ? cb->clock : 0;
	if (want > f_max(rd))
		want = f_max(rd);
	div = 0;
	hz = 0;
	if (want != 0)
		div = clk_div(rd, want, &hz);
	rd->n_power = on;
	rd->n_hz = hz;
	rd->n_width = on && cb->bus_width == 4 ? SUNXI_MMC_WIDTH_4 :
		SUNXI_MMC_WIDTH_1;
	rd->n_clkcr = (rd->clkcr & ~(SUNXI_MMC_CLKCR_DIV |
		       SUNXI_MMC_CLKCR_CARDCLKON)) | div |
		(hz != 0 ? SUNXI_MMC_CLKCR_CARDCLKON : 0);

	s_begin(rd);
	if (on && !rd->power)
		WAITMS(rd, 10);		/* supply ramp (OpenBSD: 10 ms) */
	if (rd->n_width != rd->width_reg)
		W32(rd, SUNXI_MMC_WIDTH, rd->n_width);
	if (rd->n_clkcr != rd->clkcr) {
		s_clock_off(rd);
		if (hz != 0) {
			s_timing(rd);
			s_upclk(rd, rd->n_clkcr & ~SUNXI_MMC_CLKCR_CARDCLKON);
			s_upclk(rd, rd->n_clkcr);
		}
	}
	eng_run(rd, 1000, PH_IOS_W);
	return TRUE;
}

static void
ios_step(sx_rdata_t *rd)
{
	udi_x_mmc_ios_cb_t *cb = rd->cur.cb;

	switch (rd->ph) {
	case PH_IOS:
		if (!ios_start(rd, cb)) {
			rd->cur.kind = 0;
			rd->ph = PH_IDLE;
			break;
		}
		return;
	case PH_IOS_W:
		if (rd->ast != UDI_OK) {
			udi_debug_printf("sunxi: clock update timed out "
					 "(module clock %u Hz): controller "
					 "reset\n", (unsigned)rd->mod_hz);
			power_off_state(rd);
			s_begin(rd);
			s_reinit(rd);
			eng_run(rd, 100, PH_IOS_FIX_W);
			return;
		}
		if (rd->n_power && !rd->power)
			rd->need_init = TRUE;	/* 80 clocks first */
		if (!rd->n_power)
			power_off_state(rd);
		else {
			if (rd->n_hz != rd->clock_hz ||
			    rd->n_width != rd->width_reg)
				udi_debug_printf("sunxi: card clock %u Hz "
					"(divider %u), %u-bit bus\n",
					(unsigned)rd->n_hz,
					(unsigned)(rd->n_clkcr &
					SUNXI_MMC_CLKCR_DIV),
					(unsigned)cb->bus_width);
			rd->power = TRUE;
			rd->clkcr = rd->n_clkcr;
			rd->clock_hz = rd->n_hz;
			rd->width_reg = rd->n_width;
			rd->bus_width = cb->bus_width;
			rd->timing = cb->timing;
		}
		rd->cur.kind = 0;
		rd->ph = PH_IDLE;
		ios_ack(rd, cb, UDI_OK);
		break;
	case PH_IOS_FIX_W:
		rd->cur.kind = 0;
		rd->ph = PH_IDLE;
		ios_ack(rd, cb, UDI_STAT_HW_PROBLEM);
		break;
	default:
		return;
	}
	rd->again = TRUE;
}

static void
fill_info(sx_rdata_t *rd, udi_x_mmc_info_cb_t *cb)
{
	cb->slot = 0;
	cb->state = slot_state(rd);
	cb->caps = UDI_X_MMC_CAP_4BIT | UDI_X_MMC_CAP_SD_HS |
		UDI_X_MMC_CAP_MMC_HS |
		UDI_X_MMC_CAP_SET_COUNT;
	cb->ocr_avail = SX_OCR;
	cb->f_min = f_min(rd);
	cb->f_max = f_max(rd);
	cb->max_blocks = SX_MAXBLOCKS;
	cb->max_blk_len = SX_BLKLEN;
	cb->slot_gen = rd->slot_gen;
	cb->meta_version = UDI_X_MMC_VERSION;
	cb->max_req = SX_QD;
	cb->n_ind = (cb->caps & UDI_X_MMC_CAP_CD) ? 1 : 0;
	cb->instance_flags = (cb->caps & UDI_X_MMC_CAP_NONREMOVABLE) ? 0 :
		UDI_X_INST_REMOVABLE;
	cb->reserved = cb->reserved2 = 0;
}

/* child bind / unbind: the slot powered off, clock stopped */
static void
off_step(sx_rdata_t *rd)
{
	udi_x_mmc_info_cb_t *cb = rd->cur.cb;

	switch (rd->ph) {
	case PH_OFF:
		s_begin(rd);
		s_clock_off(rd);
		W32(rd, SUNXI_MMC_WIDTH, SUNXI_MMC_WIDTH_1);
		eng_run(rd, 100, PH_OFF_W);
		return;
	case PH_OFF_W:
		if (rd->ast != UDI_OK)
			udi_debug_printf("sunxi: clock stop timed out\n");
		power_off_state(rd);
		rd->ph = PH_IDLE;
		if (rd->cur.kind == K_BIND) {
			rd->cur.kind = 0;
			rd->child = C_BOUND;
			fill_info(rd, cb);
			udi_debug_printf("sunxi: slot 0 bound: caps 0x%x, "
					 "f_min %u Hz, f_max %u Hz, %u x %u "
					 "bytes\n", (unsigned)cb->caps,
					 (unsigned)cb->f_min,
					 (unsigned)cb->f_max,
					 (unsigned)cb->max_blocks,
					 (unsigned)cb->max_blk_len);
			udi_x_mmc_bind_ack(cb, UDI_OK);
		} else {
			rd->cur.kind = 0;
			if (rd->ev_cb != NULL) {
				udi_cb_free(UDI_GCB(rd->ev_cb));
				rd->ev_cb = NULL;
			}
			rd->child = C_NONE;
			udi_x_mmc_unbind_ack(cb);
		}
		break;
	default:
		return;
	}
	rd->again = TRUE;
}

/* ---- teardown ----------------------------------------------------------------------- */

static void
free_all(sx_rdata_t *rd)
{
	int i;

	for (i = 0; i < SX_NDATA + 1; i++)
		if (rd->pg[i].h != UDI_NULL_DMA_HANDLE) {
			udi_dma_free(rd->pg[i].h);
			rd->pg[i].h = UDI_NULL_DMA_HANDLE;
			rd->pg[i].va = NULL;
		}
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	rd->isr = rd->pio = UDI_NULL_PIO_HANDLE;
	if (rd->vm != NULL)
		udi_mem_free(rd->vm);
	rd->vm = NULL;
	if (rd->eng_gcb != NULL)
		udi_cb_free(rd->eng_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->eng_gcb = rd->tick_gcb = NULL;
	if (rd->ev_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ev_cb));
	rd->ev_cb = NULL;
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
sx_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	async_done(rd, UDI_OK);
}

static void
td_step(sx_rdata_t *rd)
{
	udi_bus_bind_cb_t *b;

	switch (rd->ph) {
	case PH_TD_RESET:
		/* the controller reset, card clock off, interrupts off */
		s_begin(rd);
		s_clock_off(rd);
		RMW(rd, SUNXI_MMC_GCTRL, 0xFFFFFFFFUL, SUNXI_MMC_GCTRL_RESET);
		POLL(rd, SUNXI_MMC_GCTRL, SUNXI_MMC_GCTRL_RESET, 0);
		W32(rd, SUNXI_MMC_IMASK, 0);
		W32(rd, SUNXI_MMC_IDIE, 0);
		W32(rd, SUNXI_MMC_DMAC, 0);
		W32(rd, SUNXI_MMC_RINT, 0xFFFFFFFFUL);
		W32(rd, SUNXI_MMC_IDST, 0x3FF);
		W32(rd, SUNXI_MMC_GCTRL, 0);
		eng_run(rd, 100, PH_TD_RESET_W);
		return;
	case PH_TD_RESET_W:
		if (rd->ast != UDI_OK)
			udi_debug_printf("sunxi: reset at unbind timed out\n");
		if (rd->tick_armed) {
			udi_timer_cancel(rd->tick_gcb);
			rd->tick_armed = FALSE;
		}
		if (rd->intr_attached) {
			rd->wait = TRUE;
			rd->ph = PH_TD_DETACH_W;
			udi_cb_alloc(detach_got, rd->tick_gcb, SX_CB_DETACH,
				     UDI_GCB(rd->bind_cb)->channel);
			return;
		}
		rd->ph = PH_TD_FREE;
		break;
	case PH_TD_DETACH_W:
		rd->ph = PH_TD_FREE;
		break;
	case PH_TD_FREE:
		free_all(rd);
		rd->bound = FALSE;
		rd->ph = PH_DEAD;
		b = rd->bind_cb;
		rd->bind_cb = NULL;
		udi_debug_printf("sunxi: unbound\n");
		udi_bus_unbind_req(b);
		return;
	default:
		return;
	}
	rd->again = TRUE;
}

/* ---- the engine's main step ------------------------------------------------------- */

static void bind_reset_done(sx_rdata_t *rd);

static void
step(sx_rdata_t *rd)
{
	if (rd->wait || rd->ph == PH_DEAD)
		return;
	if (rd->ph == PH_BIND_RESET_W) {
		bind_reset_done(rd);
		return;
	}
	if (rd->ph >= PH_TD_RESET) {
		td_step(rd);
		return;
	}
	if (rd->ph == PH_IDLE) {
		if (rd->qn > 0) {
			rd->cur = rd->q[rd->qh];
			rd->qh = (rd->qh + 1) % SX_Q;
			rd->qn--;
			switch (rd->cur.kind) {
			case K_CMD:
				rd->ph = PH_C_START;
				break;
			case K_IOS:
				rd->ph = PH_IOS;
				break;
			default:
				rd->ph = PH_OFF;
				break;
			}
			rd->again = TRUE;
			return;
		}
		if (rd->unbind_mgmt != NULL && rd->child == C_NONE &&
		    rd->bound) {
			rd->ph = PH_TD_RESET;
			rd->again = TRUE;
		}
		return;
	}
	switch (rd->cur.kind) {
	case K_CMD:
		c_step(rd);
		break;
	case K_IOS:
		ios_step(rd);
		break;
	default:
		off_step(rd);
		break;
	}
}

/*
 * The trampoline: async calls may call back before they return; the
 * callback then only flags `again' and this loop carries on.
 */
static void
adv(sx_rdata_t *rd)
{
	if (rd->in_adv) {
		rd->again = TRUE;
		return;
	}
	rd->in_adv = TRUE;
	do {
		rd->again = FALSE;
		step(rd);
	} while (rd->again);
	rd->in_adv = FALSE;
}

/* ---- udi_x_mmc provider ops ----------------------------------------------------------- */

static void
sx_mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static sx_rdata_t *
rd_of(udi_cb_t *gcb)
{
	return ((sx_chan_t *)gcb->context)->rd;
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = rd_of(gcb);

	new_cb->context = gcb->context;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_mmc_event_cb_t);
	q_put(rd, K_BIND, UDI_MCB(gcb, udi_x_mmc_info_cb_t));
	adv(rd);
}

static void
sx_bind_req(udi_x_mmc_info_cb_t *cb)
{
	sx_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_MMC_VERSION) {
		cb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL ||
	    rd->qn == SX_Q) {
		cb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->slot_gen = 1;
	udi_cb_alloc(ev_got, UDI_GCB(cb), SX_CB_EVENT, UDI_GCB(cb)->channel);
}

static void
sx_unbind_req(udi_x_mmc_info_cb_t *cb)
{
	sx_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND) {
		udi_x_mmc_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	q_purge(rd);
	q_put(rd, K_UNBIND, cb);	/* room: the purge emptied it */
	adv(rd);
}

static void
sx_cmd_req(udi_x_mmc_cmd_cb_t *cb)
{
	sx_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND) {
		cmd_fields_clear(cb);
		udi_x_mmc_cmd_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->ncmd >= SX_QD || rd->qn == SX_Q) {
		cmd_fields_clear(cb);
		udi_x_mmc_cmd_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->ncmd++;
	q_put(rd, K_CMD, cb);
	adv(rd);
}

static void
sx_ios_req(udi_x_mmc_ios_cb_t *cb)
{
	sx_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND) {
		ios_ack(rd, cb, UDI_STAT_TERMINATED);
		return;
	}
	if (!q_put(rd, K_IOS, cb)) {
		ios_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	adv(rd);
}

static void
sx_event_res(udi_x_mmc_event_cb_t *cb)
{
	sx_rdata_t *rd = rd_of(UDI_GCB(cb));

	/* never sent (no card detect); kept if it comes anyway */
	if (rd->ev_cb == NULL)
		rd->ev_cb = cb;
	else
		udi_cb_free(UDI_GCB(cb));
}

/* ---- parent (platform bus) bind ------------------------------------------------------ */

static void
bind_fail(sx_rdata_t *rd, const char *why)
{
	udi_cb_t *ac = rd->active_cb;

	udi_debug_printf("sunxi: bind failed: %s\n", why);
	rd->active_cb = NULL;
	free_all(rd);
	udi_channel_event_complete(UDI_MCB(ac, udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
}

static void
sx_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->active_cb = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bind_cb);
}

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_vm_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
sx_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)endianness;
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	for (i = 0; i < SX_NDATA + 1; i++)
		rd->pg[i].h = UDI_NULL_DMA_HANDLE;
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (st != UDI_OK) {
		bind_fail(rd, "bus bind");
		return;
	}
#ifdef SUNXI_FORCE_PIO
	rd->use_dma = FALSE;
#else
	rd->use_dma = TRUE;
#endif
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, UDI_GCB(cb), SX_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->eng_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, SX_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

/* the platform attributes read, in order (udi_x_platform.h) */
static const char *const plat_attr_names[] = {
	"bus_type", "compatible", "plat_reg0_size", "plat_clock_frequency"
};

static void
bind_attr_next(udi_cb_t *gcb)
{
	sx_rdata_t *rd = gcb->context;

	udi_memset(rd->attr, 0, sizeof (rd->attr));
	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr) - 1);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sx_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->mod_hz = SX_DEF_CLK;
	rd->mod_assumed = TRUE;
	rd->reg_size = 0x1000;
	rd->compat[0] = 0;
	rd->init_i = 0;
	bind_attr_next(gcb);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sx_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->init_i) {
	case 0:
		if (type != UDI_ATTR_STRING ||
		    udi_strcmp((char *)rd->attr, UDI_X_PLAT_BUS_TYPE) != 0) {
			bind_fail(rd, "not on a platform bus");
			return;
		}
		break;
	case 1:
		if (type == UDI_ATTR_STRING)
			udi_strncpy(rd->compat, (char *)rd->attr,
				    sizeof (rd->compat) - 1);
		rd->compat[sizeof (rd->compat) - 1] = 0;
		break;
	case 2:
		if (type == UDI_ATTR_UBIT32)
			rd->reg_size = v;
		break;
	default:
		if (type == UDI_ATTR_UBIT32 && v >= 1000000UL &&
		    v <= 1200000000UL) {
			rd->mod_hz = v;
			rd->mod_assumed = FALSE;
		}
		break;
	}
	if (++rd->init_i < (int)NELEM(plat_attr_names)) {
		bind_attr_next(gcb);
		return;
	}
	rd->fifo_off = (udi_strcmp(rd->compat, "allwinner,sun4i-a10-mmc") == 0 ||
			udi_strcmp(rd->compat, "allwinner,sun5i-a13-mmc") == 0) ?
		SUNXI_MMC_FIFO_A10 : SUNXI_A20_FIFO;
	if (udi_strcmp(rd->compat, "allwinner,sun50i-a64-mmc") == 0 ||
	    udi_strcmp(rd->compat, "allwinner,sun8i-r40-mmc") == 0) {
		rd->a64 = TRUE;
		rd->fifo_off = SUNXI_MMC_FIFO_A31;
	}
	if (f_min(rd) > 400000UL) {
		udi_debug_printf("sunxi: module clock %u Hz: lowest card "
				 "clock %u Hz > 400 kHz\n",
				 (unsigned)rd->mod_hz, (unsigned)f_min(rd));
		bind_fail(rd, "module clock too fast for 400 kHz");
		return;
	}
	if (rd->reg_size < rd->fifo_off + 4) {
		bind_fail(rd, "register set too small");
		return;
	}
	udi_mem_alloc(bind_vm_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_vm_got(udi_cb_t *gcb, void *mem)
{
	sx_rdata_t *rd = gcb->context;

	rd->vm = mem;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, 0, 0, rd->fifo_off + 4, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sx_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* pages */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	if (rd->init_i++ == 0) {
		rd->pio = h;
		udi_pio_map(bind_pio_got, gcb, 0, 0, rd->fifo_off + 4,
			    isr_list, NELEM(isr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	rd->isr = h;
	rd->have_constraints = FALSE;	/* attr_set consumes them */
	udi_dma_constraints_attr_set(bind_constraints, gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	sx_rdata_t *rd = gcb->context;

	rd->constraints = c;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints");
		return;
	}
	rd->npg = SX_NDATA + (rd->use_dma ? 1 : 0);
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, SX_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	sx_rdata_t *rd = gcb->context;
	sx_page_t *g = &rd->pg[rd->init_i == SX_NDATA ? SX_NDATA :
			       rd->init_i];

	(void)gap; (void)must_swap;
	g->h = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < SX_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & (SX_PAGE - 1)) != 0) {
		bind_fail(rd, "DMA page unusable");
		return;
	}
	g->va = mem;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < rd->npg) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, SX_PAGE, 0);
		return;
	}
	/* the controller: reset, registers, card clock off */
	rd->gctl = SUNXI_MMC_GCTRL_INTEN |
		(rd->use_dma ? 0 : SUNXI_MMC_GCTRL_ACCESS_BY_AHB);
	power_off_state(rd);
	rd->clkcr = 0;
	s_begin(rd);
	s_reinit(rd);
	rd->init_i = R32(rd, SUNXI_MMC_GCTRL);
	R32(rd, SUNXI_MMC_STATUS);
	eng_run(rd, 100, PH_BIND_RESET_W);
}

static void
bind_reset_done(sx_rdata_t *rd)
{
	udi_ubit16_t i = (udi_ubit16_t)rd->init_i;

	if (rd->ast != UDI_OK) {
		rd->ph = PH_IDLE;
		bind_fail(rd, "controller reset timed out");
		return;
	}
	rd->ph = PH_IDLE;
	/* (udi_debug_printf lines are short: keep each under 80) */
	udi_debug_printf("sunxi: %s, module clock %u Hz%s\n",
			 rd->compat[0] ? rd->compat : "?",
			 (unsigned)rd->mod_hz,
			 rd->mod_assumed ? " (assumed)" : "");
	udi_debug_printf("sunxi: transfers by %s, FIFO at 0x%x\n",
			 rd->use_dma ? "IDMAC DMA" : "PIO", (unsigned)rd->fifo_off);
	udi_debug_printf("sunxi: reset: GCTRL 0x%08x STATUS 0x%08x\n",
			 (unsigned)s_val(rd, i),
			 (unsigned)s_val(rd, (udi_ubit16_t)(i + 1)));
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, SX_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	sx_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, SX_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
sx_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("sunxi: interrupt attach failed (%d): "
				 "polling\n", (int)st);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_event_cb(rd->active_cb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_event = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, SX_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sx_rdata_t *rd = gcb->context;
	udi_cb_t *ac;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_event < SX_N_EVENT) {
			udi_cb_alloc(bind_event_cb, gcb, SX_CB_INTR_EVENT,
				     rd->intr_chan);
			return;
		}
	}
	rd->bound = TRUE;
	rd->slot_gen = 1;
	tick_arm(rd);
	ac = rd->active_cb;
	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ac, udi_channel_event_cb_t),
				   UDI_OK);
}

static void
sx_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------- */

static void
sx_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
sx_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attr_str(a++, UDI_X_MMC_A_KIND, UDI_X_MMC_KIND_SLOT);
			udi_strcpy(a->attr_name, UDI_X_MMC_A_SLOT);
			UDI_ATTR32_SET(a->attr_value, 0);
			a->attr_length = 4;
			a->attr_type = UDI_ATTR_UBIT32;
			a++;
			udi_strcpy(a->attr_name, UDI_X_MMC_A_REMOVABLE);
			a->attr_value[0] = 1;
			a->attr_length = 1;
			a->attr_type = UDI_ATTR_BOOLEAN;
			a++;
			attr_str(a++, "identifier", "mmc-slot");
			attr_str(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SX_OPS_MMC);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
sx_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	adv(rd);
}

static void
sx_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sx_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->tick_armed && rd->tick_gcb != NULL) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_armed = FALSE;
	}
	free_all(rd);
	if (rd->bind_cb != NULL) {
		/* a failed bind: the bus bind cb is still ours */
		udi_cb_free(UDI_GCB(rd->bind_cb));
		rd->bind_cb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t sx_mgmt_ops = {
	sx_usage_ind,
	sx_enumerate_req,
	sx_devmgmt_req,
	sx_final_cleanup_req
};

static udi_bus_device_ops_t sx_bus_ops = {
	sx_bus_channel_event_ind,
	sx_bus_bind_ack,
	sx_bus_unbind_ack,
	sx_intr_attach_ack,
	sx_intr_detach_ack
};

static udi_intr_handler_ops_t sx_intr_ops = {
	sx_intr_channel_event_ind,
	sx_intr_event_ind
};

static udi_x_mmc_provider_ops_t sx_mmc_ops = {
	sx_mmc_channel_event_ind,
	sx_bind_req,
	sx_unbind_req,
	sx_cmd_req,
	sx_ios_req,
	sx_event_res
};

static udi_ubit8_t sx_flags[6] = { 0 };

static udi_primary_init_t sx_primary_init = {
	&sx_mgmt_ops,
	sx_flags,
	0,
	5,			/* enumeration attrs */
	sizeof (sx_rdata_t),
	0,
	0
};

static udi_ops_init_t sx_ops_init_list[] = {
	{ SX_OPS_BUS, SX_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_bus_ops, sx_flags },
	{ SX_OPS_MMC, SX_META_MMC, UDI_X_MMC_PROVIDER_OPS_NUM,
	  sizeof (sx_chan_t), (udi_ops_vector_t *)&sx_mmc_ops, sx_flags },
	{ SX_OPS_IRQ, SX_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sx_intr_ops, sx_flags },
	{ 0 }
};

static udi_cb_init_t sx_cb_init_list[] = {
	{ SX_CB_BIND, SX_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SX_CB_GCB, 0, 0, SX_SCRATCH, 0, NULL },
	{ SX_CB_INTR, SX_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ SX_CB_INTR_EVENT, SX_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SX_CB_DETACH, SX_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ SX_CB_EVENT, SX_META_MMC, UDI_X_MMC_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sx_primary_init,
	NULL,
	sx_ops_init_list,
	sx_cb_init_list,
	NULL,
	NULL
};
