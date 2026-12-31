/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_sdhost -- UDI driver for the "SDHOST" SD card
 * controller of the Broadcom BCM2835, BCM2836 and BCM2837 (Raspberry Pi 0 to
 * 3), as a udi_x_mmc provider (meta/mmc/udi_x_mmc.h, 0.9 draft).
 *
 * Parent: the platform bus. Register set 0, interrupt 0, plat_reg0_size and
 *         plat_clock_frequency (the core clock, which the card clock divides).
 * Child:  one slot (mmc_kind "slot", mmc_slot 0, mmc_removable TRUE).
 *
 * What the driver cannot see:
 * - Pins. GPIO 48 to 53 must select this controller (alternate function 0)
 *   before the bind. Otherwise each command times out, as in an empty slot.
 * - A card detect or write protect line. The slot always reports a card, and
 *   a missing one shows as command timeouts.
 *
 * Data moves by programmed I/O. The 16-word FIFO can be served by the SoC's
 * DMA controller too, but no metalanguage gives a driver a channel of it.
 * A whole transfer is held in memory chunks, so the FIFO loop never waits for
 * a buffer.
 *
 * Interrupts: there is none for the end of a command. The driver looks at the
 * command register, at first in a short loop and then every millisecond.
 * BUSY tells the end of an R1b command, BLOCK the end of the last block of a
 * write, and DATA that the FIFO can be served. DATA has no status bit of its
 * own, it is the state of the FIFO, so the interrupt handler disables it. The
 * driver enables it again when it finds nothing to move. A timer runs while a
 * command does, so that a lost interrupt only costs time.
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
#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_mmc.h>
#include <udi_x_platform.h>
#include "bcm2835_sdhost_reg.h"

#define SH_META_BUS	1	/* udi_bridge: parent */
#define SH_META_MMC	2	/* udi_x_mmc: child (we provide) */

#define SH_OPS_BUS	1
#define SH_OPS_MMC	2
#define SH_OPS_IRQ	3

#define SH_CB_BIND	1
#define SH_CB_GCB	2
#define SH_CB_INTR	3
#define SH_CB_INTR_EVENT 4
#define SH_CB_DETACH	5

#define SH_SCRATCH	12	/* SH_CB_GCB: parameters of the FIFO lists */
#define SH_CHUNK	3584	/* below UDI_MIN_ALLOC_LIMIT; 7 blocks */
#define SH_BLKLEN	512	/* max_blk_len */
#define SH_MAXBLOCKS	128
#define SH_NCHUNK	19	/* >= SH_MAXBLOCKS * SH_BLKLEN / SH_CHUNK */
#define SH_QD		4	/* cmd_reqs outstanding (max_req) */
#define SH_Q		8	/* queue: cmds, ios and internal ops */
#define SH_TICK_FAST	1	/* ms: the first SH_N_FAST after progress */
#define SH_TICK_SLOW	10	/* ms */
#define SH_N_FAST	10
#define SH_CMD_MS	100	/* the longest command without data or busy */
#define SH_DEF_CLK	400000000UL
#define SH_FMAX		50000000UL
#define SH_N_EVENT	4	/* interrupt event cbs */
#define SH_OCR		0x00300000UL	/* 3.2-3.3, 3.3-3.4 V */
#define SH_FIFO_SPIN	64	/* looks at an empty or full FIFO */

#define SH_HSTS_ERR	(SDH_HSTS_DATA_TOUT | SDH_HSTS_CMD_TOUT | \
			 SDH_HSTS_CRC16 | SDH_HSTS_CRC7 | SDH_HSTS_FIFO)
#define SH_HSTS_INTR	(SDH_HSTS_BUSY | SDH_HSTS_BLOCK | SDH_HSTS_SDIO | \
			 SDH_HSTS_DATA)
#define SH_HSTS_ALL	(SH_HSTS_ERR | SH_HSTS_INTR)
#define SH_HCFG_EN	(SDH_HCFG_BUSY_EN | SDH_HCFG_BLOCK_EN | \
			 SDH_HCFG_SDIO_EN | SDH_HCFG_DATA_EN)

/* ---- register scripts ------------------------------------------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_R32		2
#define OP_POLL		3	/* ([off] & a) == b, budget poll_ms */
#define OP_RMW		4	/* [off] = [off] & a | b */
#define OP_WAIT		5	/* a ms */
#define OP_RCLR		6	/* a = [off]; [off] = a (write 1 to clear) */
#define OP_DRAIN	7	/* empty the FIFO */

#define VM_HDR		16
#define VM_MAXENT	32
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	64	/* some microseconds */
#define VM_DRAIN_LOOPS	64

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2
#define VM_BAD		3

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define AND(rd, rs)	{ UDI_PIO_AND + (rd), B4, (rs) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define SUB(rd, rs)	{ UDI_PIO_SUB + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define ENDI(v)		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
#define INI(rd, ro)	{ UDI_PIO_IN_IND + (rd), B4, (ro) }
#define OUTI(rs, ro)	{ UDI_PIO_OUT_IND + (rs), B4, (ro) }
#define IND(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (off) }
#define OUTD(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (off) }

/*
 * Label 0: the script interpreter. Entries are 16 bytes {op, offset, a, b};
 * reads store into a. R7 = pc (byte offset in mem), R6 = mem address, R0 op,
 * R1 register offset, R2 a, R3 b, R4 data, R5 loop counter.
 *
 * Labels 1 and 2: the FIFO from and to mem, a data chunk. In the cb's scratch:
 * [0] byte offset in mem, [4] words to move, [8] how often the FIFO may be
 * found empty (read) or full (write). The list updates [0] and [4]. R3 is how
 * many words the FIFO has, or has room for.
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
	ENDI(VM_BAD),
	LABEL(21),				/* W32 */
	OUTI(R2, R1), BR(8),
	LABEL(22),				/* R32 */
	INI(R2, R1), STM(R6, R2), BR(8),
	LABEL(23),				/* POLL */
	IMM(R5, VM_POLL_LOOPS),
	LABEL(28),
	INI(R4, R1),
	AND(R4, R2),
	SUB(R4, R3),
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(24),				/* RMW */
	INI(R4, R1),
	AND(R4, R2),
	OR(R4, R3),
	OUTI(R4, R1), BR(8),
	LABEL(25),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(26),				/* RCLR */
	INI(R2, R1), OUTI(R2, R1), STM(R6, R2), BR(8),
	LABEL(27),				/* DRAIN */
	IMM(R5, VM_DRAIN_LOOPS),
	LABEL(29),
	IND(R4, SDH_EDM), SHR(R4, SDH_EDM_COUNT_SHIFT),
	ANDI(R4, SDH_EDM_COUNT_MASK),
	SKIPNZ(R4), BR(8),
	IND(R4, SDH_DATA),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(29),
	ENDI(VM_BAD),
	LABEL(20),				/* END */
	ENDI(VM_DONE),

	LABEL(1),				/* FIFO -> mem */
	IMM(R6, 0), LDS(R6, R7),
	IMM(R6, 4), LDS(R6, R5),
	IMM(R6, 8), LDS(R6, R4),
	LABEL(31),
	SKIPNZ(R5), BR(39),
	IND(R3, SDH_EDM), SHR(R3, SDH_EDM_COUNT_SHIFT),
	ANDI(R3, SDH_EDM_COUNT_MASK),
	SKIPNZ(R3), BR(33),
	LABEL(32),
	IND(R0, SDH_DATA), STM(R7, R0), ADDI(R7, 4),
	ADDI(R5, MINUS(1)), SKIPNZ(R5), BR(39),
	ADDI(R3, MINUS(1)), SKIPZ(R3), BR(32),
	BR(31),
	LABEL(33),
	ADDI(R4, MINUS(1)), SKIPZ(R4), BR(31),
	LABEL(39),
	IMM(R6, 0), STS(R6, R7), IMM(R6, 4), STS(R6, R5),
	ENDI(0),

	LABEL(2),				/* mem -> FIFO */
	IMM(R6, 0), LDS(R6, R7),
	IMM(R6, 4), LDS(R6, R5),
	IMM(R6, 8), LDS(R6, R4),
	LABEL(34),
	SKIPNZ(R5), BR(39),
	IND(R0, SDH_EDM), SHR(R0, SDH_EDM_COUNT_SHIFT),
	ANDI(R0, SDH_EDM_COUNT_MASK),
	IMM(R3, SDH_FIFO_WORDS), SUB(R3, R0),
	SKIPNNEG(R3), BR(36),
	SKIPNZ(R3), BR(36),
	LABEL(35),
	LDM(R7, R0), OUTD(R0, SDH_DATA), ADDI(R7, 4),
	ADDI(R5, MINUS(1)), SKIPNZ(R5), BR(39),
	ADDI(R3, MINUS(1)), SKIPZ(R3), BR(35),
	BR(34),
	LABEL(36),
	ADDI(R4, MINUS(1)), SKIPZ(R4), BR(34),
	BR(39)
};

#define L_FIFO_READ	1
#define L_FIFO_WRITE	2

/*
 * Interrupt preprocessing. Label 0 arms (no event). Labels 1-3: the status
 * bits that interrupt are cleared and handed up. The error bits stay for the
 * region. DATA would come back at once while the FIFO is ready, so it is also
 * disabled. The rest of the configuration must be kept, and only the register
 * knows it. A model that does not read it back returns 0, without WIDE_INT,
 * which the driver always sets: then it is left alone.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IND(R0, SDH_HSTS),
	MOV(R1, R0), ADDI(R1, 1), SKIPNZ(R1), BR(9),	/* no controller */
	MOV(R1, R0), ANDI(R1, SH_HSTS_INTR),
	SKIPNZ(R1), BR(9),
	MOV(R2, R1), ANDI(R2, SDH_HSTS_DATA | SDH_HSTS_SDIO),
	SKIPNZ(R2), BR(5),
	IND(R2, SDH_HCFG),
	MOV(R3, R2), ANDI(R3, SDH_HCFG_WIDE_INT),
	SKIPNZ(R3), BR(5),
	ANDI(R2, 0xFFFF & ~(SDH_HCFG_DATA_EN | SDH_HCFG_SDIO_EN)),
	OUTD(R2, SDH_HCFG),
	LABEL(5),
	OUTD(R1, SDH_HSTS),
	{ UDI_PIO_END, UDI_PIO_2BYTE, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

struct sh_rdata;

typedef struct {
	struct sh_rdata	*rd;
	udi_ubit32_t	child_ID;
} sh_chan_t;

/* queued operations */
#define K_CMD		1
#define K_IOS		2
#define K_BIND		3	/* child bind: power off, then bind_ack */
#define K_UNBIND	4	/* child unbind: power off, then unbind_ack */

typedef struct {
	udi_ubit8_t	kind;
	void		*cb;
} sh_q_t;

/* child */
enum { C_NONE, C_BOUND, C_UNBINDING };

/* commands of one cmd_req */
#define SUB_SBC		0
#define SUB_MAIN	1
#define SUB_STOP	2

/* phases of the engine */
enum {
	PH_IDLE,
	PH_BIND_W,			/* parent bind: controller reset */
	PH_OFF, PH_OFF_W,		/* child bind / unbind: power off */
	PH_IOS, PH_IOS_W,
	PH_C_START, PH_C_ISSUE, PH_C_ISSUE_W,
	PH_C_WAIT, PH_C_LOOK_W, PH_C_FIFO, PH_C_FIFO_W,
	PH_C_RESET, PH_C_RESET_W, PH_C_FORCE_W, PH_C_FULL, PH_C_FULL_W,
	PH_C_CLEAN, PH_C_CLEAN_W, PH_C_COPY, PH_C_COPY_W, PH_C_FINISH,
	PH_TD_RESET, PH_TD_RESET_W, PH_TD_DETACH_W, PH_TD_FREE, PH_DEAD
};

typedef struct sh_rdata {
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
	udi_ubit32_t	core_hz;
	udi_boolean_t	core_assumed;
	udi_ubit32_t	reg_size;
	udi_ubit32_t	*chunk[SH_NCHUNK];

	/* the script engine */
	udi_ubit32_t	*vm;
	udi_ubit16_t	vm_n;
	udi_ubit32_t	poll_ms;
	udi_boolean_t	wait;		/* an async call is outstanding */
	udi_status_t	ast;		/* its status */
	int		ph;
	udi_boolean_t	in_adv, again;

	/* slot */
	udi_ubit32_t	hcfg;		/* HCFG without interrupt enables */
	udi_ubit32_t	cdiv;
	udi_boolean_t	power;
	udi_ubit8_t	bus_width;
	udi_ubit32_t	clock_hz;
	udi_ubit32_t	slot_gen;
	int		child;

	/* the queue */
	sh_q_t		q[SH_Q];
	int		qh, qn;
	int		ncmd;		/* cmd_reqs received, not acked */
	sh_q_t		cur;

	/* ios in progress */
	udi_ubit32_t	n_hcfg, n_cdiv, n_hz;
	udi_boolean_t	n_power;

	/* the command in progress */
	int		sub;
	udi_status_t	st;
	udi_ubit32_t	xbytes, pos;	/* to move, moved */
	udi_boolean_t	busy;		/* sub waits for the end of busy */
	udi_boolean_t	cmd_done;	/* sub was answered */
	udi_boolean_t	need_stop, main_resp;
	udi_ubit32_t	hsts, hsts_main;
	udi_ubit32_t	edm;		/* as last seen */
	udi_ubit32_t	resp[4];
	udi_ubit32_t	stop_resp;
	udi_ubit32_t	left_ms;
	udi_ubit32_t	fifo_words;	/* asked of the last FIFO list */
	int		ci;		/* copy index */
	udi_buf_t	*nbuf;		/* READ: the buffer being built */
	udi_ubit16_t	pi_cmd, pi_edm, pi_hsts, pi_resp;

	/* wake-ups */
	udi_boolean_t	look, looked_again, tick_armed;
	udi_boolean_t	abort;		/* the child is unbinding */
	udi_ubit32_t	tick_ms;
	int		n_tick;		/* since the last progress */
	udi_ubit32_t	hint;		/* status bits the ISR cleared */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
} sh_rdata_t;

static void adv(sh_rdata_t *rd);
static void tick_arm(sh_rdata_t *rd);

/* ---- helpers ------------------------------------------------------------------ */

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

/*
 * The FIFO's first byte on the card is the low byte of the word. The FIFO
 * lists move words in the byte order of the CPU, so turn them into bytes in
 * card order, or back. This changes nothing on a little-endian CPU.
 */
static void
words_to_bytes(udi_ubit32_t *w, udi_ubit32_t len)
{
	udi_ubit8_t *p = (udi_ubit8_t *)w;
	udi_ubit32_t i, v;

	for (i = 0; i < len / 4; i++, p += 4) {
		v = w[i];
		p[0] = (udi_ubit8_t)v;
		p[1] = (udi_ubit8_t)(v >> 8);
		p[2] = (udi_ubit8_t)(v >> 16);
		p[3] = (udi_ubit8_t)(v >> 24);
	}
}

static void
bytes_to_words(udi_ubit32_t *w, udi_ubit32_t len)
{
	const udi_ubit8_t *p = (const udi_ubit8_t *)w;
	udi_ubit32_t i;

	for (i = 0; i < len / 4; i++, p += 4)
		w[i] = (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
			(udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

static udi_ubit8_t
slot_state(sh_rdata_t *rd)
{
	return (udi_ubit8_t)(UDI_X_MMC_ST_PRESENT |
			     (rd->power ? UDI_X_MMC_ST_POWERED : 0));
}

static udi_ubit32_t
f_max(sh_rdata_t *rd)
{
	return rd->core_hz / 2 < SH_FMAX ? rd->core_hz / 2 : SH_FMAX;
}

static udi_ubit32_t
f_min(sh_rdata_t *rd)
{
	return rd->core_hz / (SDH_CDIV_MAX + 2) + 1;
}

/* CDIV for at most `want' Hz (f_min..f_max), and the rate it gives */
static udi_ubit32_t
clk_div(sh_rdata_t *rd, udi_ubit32_t want, udi_ubit32_t *hz)
{
	udi_ubit32_t div = (rd->core_hz + want - 1) / want;

	if (div < 2)
		div = 2;
	if (div > SDH_CDIV_MAX + 2)
		div = SDH_CDIV_MAX + 2;
	*hz = rd->core_hz / div;
	return div - 2;
}

/* ---- the script engine ------------------------------------------------------------ */

static void
s_begin(sh_rdata_t *rd)
{
	rd->vm_n = 0;
}

static udi_ubit16_t
s_op(sh_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(rd->vm_n < VM_MAXENT);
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
#define DRAIN(rd)	s_op((rd), OP_DRAIN, 0, 0, 0)

static udi_ubit32_t
s_val(sh_rdata_t *rd, udi_ubit16_t i)
{
	return rd->vm[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	sh_rdata_t *rd = gcb->context;

	udi_pio_trans(eng_trans_done, gcb, rd->pio, 0, NULL, rd->vm);
}

static void
eng_wait(sh_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, rd->eng_gcb, t);
}

static void
async_done(sh_rdata_t *rd, udi_status_t st)
{
	rd->wait = FALSE;
	rd->ast = st;
	adv(rd);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	sh_rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		eng_wait(rd, rd->vm[rd->vm[0] / 4 - 2]);  /* that entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (rd->poll_ms > 0) {
			rd->poll_ms--;
			rd->vm[0] -= 16;		/* re-run that poll */
			eng_wait(rd, 1);
			return;
		}
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result != VM_DONE) {
		st = UDI_STAT_HW_PROBLEM;
	}
	async_done(rd, st);
}

/* run the built script; the phase moves on at async_done */
static void
eng_run(sh_rdata_t *rd, udi_ubit32_t poll_ms, int next_ph)
{
	s_op(rd, OP_END, 0, 0, 0);
	rd->vm[0] = VM_HDR;
	rd->poll_ms = poll_ms;
	rd->wait = TRUE;
	rd->ph = next_ph;
	udi_pio_trans(eng_trans_done, rd->eng_gcb, rd->pio, 0, NULL, rd->vm);
}

/*
 * The controller's reset is a power cycle: everything to its reset value,
 * supply off, FIFO thresholds, supply on if the slot has power.
 */
static void
s_reset(sh_rdata_t *rd)
{
	W32(rd, SDH_VDD, 0);
	W32(rd, SDH_CMD, 0);
	W32(rd, SDH_ARG, 0);
	W32(rd, SDH_TOUT, SDH_TOUT_RESET);
	W32(rd, SDH_CDIV, SDH_CDIV_MAX);
	W32(rd, SDH_HCFG, 0);
	W32(rd, SDH_HBCT, 0);
	W32(rd, SDH_HBLC, 0);
	W32(rd, SDH_HSTS, SH_HSTS_ALL);
	/* 4 words both ways: a full FIFO is not reliable */
	RMW(rd, SDH_EDM, ~(SDH_EDM_THR_MASK << SDH_EDM_RD_THR_SHIFT |
			   SDH_EDM_THR_MASK << SDH_EDM_WR_THR_SHIFT |
			   SDH_EDM_FORCE_DATA) & 0xFFFFFFFFUL,
	    4UL << SDH_EDM_RD_THR_SHIFT | 4UL << SDH_EDM_WR_THR_SHIFT);
	WAITMS(rd, 20);
}

static void
s_power_on(sh_rdata_t *rd, udi_ubit32_t hcfg, udi_ubit32_t cdiv)
{
	W32(rd, SDH_VDD, SDH_VDD_ON);
	WAITMS(rd, 20);
	W32(rd, SDH_HCFG, hcfg);
	W32(rd, SDH_CDIV, cdiv);
	WAITMS(rd, 2);			/* 74 card clocks before CMD0 */
}

/* ---- tick and interrupts --------------------------------------------------------- */

static udi_boolean_t
cmd_active(sh_rdata_t *rd)
{
	return rd->cur.kind == K_CMD;
}

static void
tick(udi_cb_t *gcb)
{
	sh_rdata_t *rd = gcb->context;

	rd->tick_armed = FALSE;
	if (!cmd_active(rd))
		return;
	rd->left_ms -= rd->left_ms < rd->tick_ms ? rd->left_ms : rd->tick_ms;
	rd->n_tick++;
	rd->look = TRUE;
	rd->looked_again = FALSE;
	tick_arm(rd);
	adv(rd);
}

static void
tick_arm(sh_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_armed)
		return;
	rd->tick_ms = rd->n_tick < SH_N_FAST ? SH_TICK_FAST : SH_TICK_SLOW;
	t.seconds = 0;
	t.nanoseconds = rd->tick_ms * 1000000UL;
	rd->tick_armed = TRUE;
	udi_timer_start(tick, rd->tick_gcb, t);
}

static void
sh_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->hint |= cb->intr_result;
	udi_intr_event_rdy(cb);
	rd->look = TRUE;
	adv(rd);
}

static void
sh_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- the queue ------------------------------------------------------------------- */

static udi_boolean_t
q_put(sh_rdata_t *rd, udi_ubit8_t kind, void *cb)
{
	int i = (rd->qh + rd->qn) % SH_Q;

	if (rd->qn == SH_Q)
		return FALSE;
	rd->q[i].kind = kind;
	rd->q[i].cb = cb;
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
cmd_fail(sh_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb, udi_status_t st)
{
	cmd_fields_clear(cb);
	rd->ncmd--;
	udi_x_mmc_cmd_ack(cb, st);
}

static void
ios_ack(sh_rdata_t *rd, udi_x_mmc_ios_cb_t *cb, udi_status_t st)
{
	cb->clock = rd->clock_hz;
	cb->state = slot_state(rd);
	cb->slot_gen = rd->slot_gen;
	udi_x_mmc_ios_ack(cb, st);
}

/* the child unbinds: what it has queued ends here */
static void
q_purge(sh_rdata_t *rd)
{
	sh_q_t e;

	while (rd->qn > 0) {
		e = rd->q[rd->qh];
		rd->qh = (rd->qh + 1) % SH_Q;
		rd->qn--;
		if (e.kind == K_CMD)
			cmd_fail(rd, e.cb, UDI_STAT_TERMINATED);
		else
			ios_ack(rd, e.cb, UDI_STAT_TERMINATED);
	}
}

/* ---- commands --------------------------------------------------------------------- */

static udi_x_mmc_cmd_cb_t *
cur_cmd(sh_rdata_t *rd)
{
	return (udi_x_mmc_cmd_cb_t *)rd->cur.cb;
}

/* validation at the head of the queue */
static udi_status_t
cmd_check(sh_rdata_t *rd, udi_x_mmc_cmd_cb_t *cb)
{
	if (cb->slot_gen != 0 && cb->slot_gen != rd->slot_gen)
		return UDI_X_MMC_STAT_CARD_CHANGED;
	if (!rd->power || rd->clock_hz == 0)
		return UDI_STAT_INVALID_STATE;
	if (cb->opcode > 63 || cb->data > UDI_X_MMC_DATA_WRITE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->resp_type > UDI_X_MMC_RSP_R7)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data != UDI_X_MMC_DATA_NONE) {
		if (cb->blksz == 0 || cb->blksz > SH_BLKLEN ||
		    cb->blocks == 0 || cb->blocks > SH_MAXBLOCKS ||
		    cb->resp_type == UDI_X_MMC_RSP_NONE)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (cb->data == UDI_X_MMC_DATA_WRITE &&
		    (cb->data_buf == NULL || cb->data_buf->buf_size !=
		     (udi_size_t)cb->blocks * cb->blksz))
			return UDI_STAT_NOT_UNDERSTOOD;
		/* the FIFO takes whole words */
		if (cb->blksz % 4 != 0)
			return UDI_STAT_NOT_SUPPORTED;
	}
	return UDI_OK;
}

static udi_ubit32_t
chunk_len(sh_rdata_t *rd, int i)
{
	udi_ubit32_t off = (udi_ubit32_t)i * SH_CHUNK;

	return rd->xbytes - off < SH_CHUNK ? rd->xbytes - off : SH_CHUNK;
}

/* set up the command at the head of the queue; FALSE: acked already */
static udi_boolean_t
c_start(sh_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_status_t st = cmd_check(rd, cb);
	int i;

	if (st != UDI_OK) {
		rd->cur.kind = 0;
		cmd_fail(rd, cb, st);
		return FALSE;
	}
	rd->st = UDI_OK;
	rd->need_stop = FALSE;
	rd->main_resp = FALSE;
	rd->hsts_main = 0;
	rd->stop_resp = 0;
	rd->nbuf = NULL;
	rd->xbytes = 0;
	rd->sub = SUB_MAIN;
	if (cb->data == UDI_X_MMC_DATA_NONE)
		return TRUE;
	rd->xbytes = cb->blocks * cb->blksz;
	if (cb->data_flags & UDI_X_MMC_DATA_F_SET_COUNT)
		rd->sub = SUB_SBC;
	if (cb->data == UDI_X_MMC_DATA_WRITE) {
		for (i = 0; (udi_ubit32_t)i * SH_CHUNK < rd->xbytes; i++) {
			udi_buf_read(cb->data_buf, (udi_size_t)i * SH_CHUNK,
				     chunk_len(rd, i), rd->chunk[i]);
			bytes_to_words(rd->chunk[i], chunk_len(rd, i));
		}
	} else if (cb->data_buf != NULL) {
		/* READ: a new buffer is built from the chunks */
		udi_buf_free(cb->data_buf);
		cb->data_buf = NULL;
	}
	return TRUE;
}

static udi_boolean_t
has_data(sh_rdata_t *rd)
{
	return rd->sub == SUB_MAIN && rd->xbytes != 0;
}

/* issue rd->sub */
static void
c_issue(sh_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_ubit32_t cmd, arg, ms, tout, en = 0;
	udi_ubit8_t rsp;

	rd->pos = 0;
	rd->cmd_done = FALSE;
	rd->hsts = rd->hint = 0;
	rd->look = rd->looked_again = FALSE;
	rd->n_tick = 0;
	switch (rd->sub) {
	case SUB_SBC:
		cmd = 23;
		arg = cb->sbc_arg;
		rsp = UDI_X_MMC_RSP_R1;
		ms = 1000;
		break;
	case SUB_STOP:
		/* after a read the card is not busy */
		cmd = 12;
		arg = 0;
		rsp = cb->data == UDI_X_MMC_DATA_READ ? UDI_X_MMC_RSP_R1 :
			UDI_X_MMC_RSP_R1B;
		ms = 1000;
		break;
	default:
		cmd = cb->opcode;
		arg = cb->arg;
		rsp = cb->resp_type;
		ms = cb->timeout_ms;
		if (ms == 0)
			ms = (cb->data == UDI_X_MMC_DATA_WRITE ||
			      rsp == UDI_X_MMC_RSP_R1B) ? 3000 : 1000;
		if (ms > 3600000UL)
			ms = 3600000UL;
		if (cb->data == UDI_X_MMC_DATA_READ) {
			cmd |= SDH_CMD_READ;
			en = SDH_HCFG_DATA_EN;
		} else if (cb->data == UDI_X_MMC_DATA_WRITE) {
			cmd |= SDH_CMD_WRITE;
		}
		break;
	}
	rd->busy = rsp == UDI_X_MMC_RSP_R1B;
	if (rsp == UDI_X_MMC_RSP_NONE)
		cmd |= SDH_CMD_NO_RESP;
	else if (rsp == UDI_X_MMC_RSP_R2)
		cmd |= SDH_CMD_LONG_RESP;
	else if (rd->busy) {
		cmd |= SDH_CMD_BUSYWAIT;
		en |= SDH_HCFG_BUSY_EN;
	}
	/* The controller's own timeout first, in card clocks, so that the
	 * error comes with a reason. */
	tout = rd->clock_hz / 1000 + 1;
	tout = ms > 0xFFFFFFFFUL / tout ? 0xFFFFFFFFUL : ms * tout;
	rd->left_ms = ms + 100;
	if (has_data(rd))		/* and the time on the wire */
		rd->left_ms += rd->xbytes * 8 /
			(rd->clock_hz / 1000 * rd->bus_width + 1);

	s_begin(rd);
	POLL(rd, SDH_CMD, SDH_CMD_NEW, 0);
	W32(rd, SDH_HCFG, rd->hcfg | en);
	W32(rd, SDH_TOUT, tout);
	if (has_data(rd)) {
		DRAIN(rd);
		W32(rd, SDH_HBCT, cb->blksz);
		W32(rd, SDH_HBLC, cb->blocks);
	}
	W32(rd, SDH_HSTS, SH_HSTS_ALL);
	W32(rd, SDH_ARG, arg);
	W32(rd, SDH_CMD, cmd | SDH_CMD_NEW);
	if (!rd->busy)
		POLL(rd, SDH_CMD, SDH_CMD_NEW, 0);
	eng_run(rd, SH_CMD_MS, PH_C_ISSUE_W);
}

/* enable what the command waits for, then read where it is */
static void
c_look(sh_rdata_t *rd)
{
	udi_ubit32_t en = rd->busy ? SDH_HCFG_BUSY_EN : 0;

	if (has_data(rd))
		en |= rd->pos < rd->xbytes ? SDH_HCFG_DATA_EN :
			SDH_HCFG_BLOCK_EN;
	rd->look = FALSE;
	s_begin(rd);
	W32(rd, SDH_HCFG, rd->hcfg | en);
	rd->pi_cmd = R32(rd, SDH_CMD);
	rd->pi_edm = R32(rd, SDH_EDM);
	rd->pi_hsts = RCLR(rd, SDH_HSTS);
	rd->pi_resp = R32(rd, SDH_RSP0);
	R32(rd, SDH_RSP1);
	R32(rd, SDH_RSP2);
	R32(rd, SDH_RSP3);
	eng_run(rd, 0, PH_C_LOOK_W);
}

static udi_ubit32_t
fifo_count(sh_rdata_t *rd)
{
	return rd->edm >> SDH_EDM_COUNT_SHIFT & SDH_EDM_COUNT_MASK;
}

static udi_boolean_t
fsm_idle(sh_rdata_t *rd)
{
	udi_ubit32_t fsm = rd->edm & SDH_EDM_FSM_MASK;

	return fsm == SDH_FSM_IDENT || fsm == SDH_FSM_DATA;
}

/* all words are moved: has the last block ended? A transfer of several blocks
 * ends in the state that waits for one more. */
static udi_boolean_t
data_ended(sh_rdata_t *rd)
{
	udi_ubit32_t fsm = rd->edm & SDH_EDM_FSM_MASK;

	if (cur_cmd(rd)->data == UDI_X_MMC_DATA_READ)
		return fsm_idle(rd) || fsm == SDH_FSM_READWAIT;
	return fifo_count(rd) == 0 &&
		(fsm_idle(rd) || fsm == SDH_FSM_WRITESTART1);
}

static void
fifo_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	sh_rdata_t *rd = gcb->context;
	udi_ubit32_t moved = rd->fifo_words - scratch_get(gcb, 1);

	(void)buf; (void)result;
	rd->pos += moved * 4;
	if (moved != 0)
		rd->n_tick = 0;
	async_done(rd, st);
}

/* move words of the chunk at pos */
static void
c_fifo(sh_rdata_t *rd)
{
	int i = (int)(rd->pos / SH_CHUNK);
	udi_ubit32_t off = rd->pos % SH_CHUNK;

	rd->fifo_words = (chunk_len(rd, i) - off) / 4;
	scratch_put(rd->eng_gcb, 0, off);
	scratch_put(rd->eng_gcb, 1, rd->fifo_words);
	scratch_put(rd->eng_gcb, 2, SH_FIFO_SPIN);
	rd->wait = TRUE;
	rd->ph = PH_C_FIFO_W;
	udi_pio_trans(fifo_done, rd->eng_gcb, rd->pio,
		      cur_cmd(rd)->data == UDI_X_MMC_DATA_READ ? L_FIFO_READ :
		      L_FIFO_WRITE, NULL, rd->chunk[i]);
}

/* the error in the status bits of rd->sub, if any */
static udi_status_t
hsts_status(sh_rdata_t *rd, udi_boolean_t failed)
{
	udi_ubit32_t h = rd->hsts & SH_HSTS_ERR;

	if (rd->sub == SUB_MAIN && cur_cmd(rd)->resp_type == UDI_X_MMC_RSP_R3 &&
	    h == SDH_HSTS_CRC7)
		return UDI_OK;		/* R3 has ones instead of a CRC */
	if (h & SDH_HSTS_CMD_TOUT)
		return UDI_X_MMC_STAT_CMD_TIMEOUT;
	if (h & SDH_HSTS_CRC7)
		return UDI_X_MMC_STAT_CMD_CRC;
	if (h & SDH_HSTS_CRC16)
		return UDI_X_MMC_STAT_DATA_CRC;
	if (h & SDH_HSTS_DATA_TOUT)
		return UDI_X_MMC_STAT_DATA_TIMEOUT;
	if (h & SDH_HSTS_FIFO)
		return UDI_X_MMC_STAT_DATA_ERROR;
	return failed ? UDI_X_MMC_STAT_CMD_ERROR : UDI_OK;
}

/* an error in rd->sub: record it, then recover */
static void
c_error(sh_rdata_t *rd, udi_status_t st)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);

	if (rd->st == UDI_OK)
		rd->st = st;
	if (has_data(rd) && rd->cmd_done &&
	    (cb->data_flags & UDI_X_MMC_DATA_F_STOP))
		rd->need_stop = TRUE;
	if (st != UDI_STAT_TERMINATED && (has_data(rd) || rd->sub != SUB_MAIN))
		udi_debug_printf("sdhost: CMD%u failed (0x%x): HSTS 0x%x "
				 "EDM 0x%x\n", (unsigned)cb->opcode,
				 (unsigned)st, (unsigned)rd->hsts,
				 (unsigned)rd->edm);
	rd->ph = st == UDI_STAT_HW_PROBLEM ? PH_C_FULL : PH_C_RESET;
}

/* what the last look found */
static void
c_eval(sh_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);
	udi_ubit32_t cmd = s_val(rd, rd->pi_cmd);
	udi_ubit32_t h = s_val(rd, rd->pi_hsts) | rd->hint;
	udi_ubit32_t word;
	udi_status_t st;
	int k;

	rd->hint = 0;
	rd->edm = s_val(rd, rd->pi_edm);
	rd->hsts |= h;
	if (rd->sub == SUB_MAIN)
		rd->hsts_main = rd->hsts;
	if (rd->abort) {
		c_error(rd, UDI_STAT_TERMINATED);
		return;
	}
	st = hsts_status(rd, (cmd & (SDH_CMD_NEW | SDH_CMD_FAIL)) ==
			 SDH_CMD_FAIL && !(rd->hsts & SDH_HSTS_CRC7));
	if (st != UDI_OK) {
		c_error(rd, st);
		return;
	}
	if (!rd->cmd_done && !(cmd & SDH_CMD_NEW)) {
		rd->cmd_done = TRUE;
		if (rd->sub == SUB_MAIN) {
			rd->main_resp = TRUE;
			for (k = 0; k < 4; k++)
				rd->resp[k] = s_val(rd,
					(udi_ubit16_t)(rd->pi_resp + k));
		} else if (rd->sub == SUB_STOP) {
			rd->stop_resp = s_val(rd, rd->pi_resp);
		}
	}
	if (rd->cmd_done && !(rd->busy && !(rd->hsts & SDH_HSTS_BUSY))) {
		if (has_data(rd) && rd->pos < rd->xbytes) {
			word = fifo_count(rd);
			if (cb->data == UDI_X_MMC_DATA_READ ? word != 0 :
			    word < SDH_FIFO_WORDS) {
				rd->ph = PH_C_FIFO;
				return;
			}
		} else if (!has_data(rd) || data_ended(rd)) {
			if (has_data(rd) && fifo_count(rd) != 0) {
				/* A read moved every word and some are left:
				 * it began with words of an earlier one. */
				c_error(rd, UDI_X_MMC_STAT_DATA_ERROR);
				return;
			}
			rd->ph = PH_C_CLEAN;
			if (rd->sub == SUB_SBC) {
				rd->sub = SUB_MAIN;
				rd->ph = PH_C_ISSUE;
			} else if (has_data(rd) &&
				   (cb->data_flags & UDI_X_MMC_DATA_F_STOP)) {
				rd->sub = SUB_STOP;
				rd->ph = PH_C_ISSUE;
			}
			return;
		}
	}
	if (rd->left_ms == 0) {
		/* a command that never ends needs the full reset */
		if (rd->cmd_done || rd->busy)
			c_error(rd, UDI_X_MMC_STAT_DATA_TIMEOUT);
		else
			c_error(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* The end of a block may have come between the reads of EDM and HSTS,
	 * and its interrupt is cleared now. Once per tick, as a stuck bit must
	 * not keep us here. */
	if ((h & (SDH_HSTS_BLOCK | SDH_HSTS_BUSY)) && !rd->looked_again)
		rd->look = rd->looked_again = TRUE;
	rd->ph = PH_C_WAIT;
}

/* the response in the metalanguage's layout */
static void
c_finish(sh_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);

	cmd_fields_clear(cb);
	if (rd->main_resp && cb->resp_type == UDI_X_MMC_RSP_R2) {
		cb->resp[0] = rd->resp[3];
		cb->resp[1] = rd->resp[2];
		cb->resp[2] = rd->resp[1];
		cb->resp[3] = rd->resp[0] & 0xFFFFFF00UL;
	} else if (rd->main_resp && cb->resp_type != UDI_X_MMC_RSP_NONE) {
		cb->resp[0] = rd->resp[0];
	}
	if (rd->st == UDI_OK && rd->xbytes != 0)
		cb->done = cb->blocks;
	cb->stop_resp = rd->stop_resp;
	cb->detail = rd->hsts_main;
	if (cb->data == UDI_X_MMC_DATA_READ) {
		cb->data_buf = rd->nbuf;
		rd->nbuf = NULL;
	}
	rd->cur.kind = 0;
	rd->ph = PH_IDLE;
	rd->ncmd--;
	udi_x_mmc_cmd_ack(cb, rd->st);
}

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	sh_rdata_t *rd = gcb->context;

	rd->nbuf = new_buf;
	rd->ci++;
	async_done(rd, UDI_OK);
}

/* recovery goes on with CMD12, which ends the card's side, or is over */
static void
c_recovered(sh_rdata_t *rd)
{
	rd->ph = PH_C_CLEAN;
	if (rd->need_stop) {
		rd->need_stop = FALSE;
		rd->sub = SUB_STOP;
		/* the stop itself is not cut short */
		rd->abort = FALSE;
		rd->ph = PH_C_ISSUE;
	}
}

/* the steps of a command */
static void
c_step(sh_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *cb = cur_cmd(rd);

	switch (rd->ph) {
	case PH_C_START:
		rd->ph = PH_IDLE;
		if (c_start(rd)) {
			rd->n_tick = 0;
			rd->ph = PH_C_ISSUE;
		}
		break;
	case PH_C_ISSUE:
		c_issue(rd);
		tick_arm(rd);
		return;
	case PH_C_ISSUE_W:
		if (rd->ast != UDI_OK) {
			udi_debug_printf("sdhost: CMD%u (%d) does not start or end\n",
					 (unsigned)cb->opcode, rd->sub);
			c_error(rd, UDI_STAT_HW_PROBLEM);
			break;
		}
		/* The end of busy and the first data take a while and
		 * interrupt. Anything else can go on. */
		if (!rd->busy && !(has_data(rd) &&
				   cb->data == UDI_X_MMC_DATA_READ))
			rd->look = TRUE;
		rd->ph = PH_C_WAIT;
		break;
	case PH_C_WAIT:
		if (rd->look || rd->abort)
			c_look(rd);
		return;		/* until an interrupt or the tick */
	case PH_C_LOOK_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, UDI_STAT_HW_PROBLEM);
			break;
		}
		c_eval(rd);
		break;
	case PH_C_FIFO:
		c_fifo(rd);
		return;
	case PH_C_FIFO_W:
		if (rd->ast != UDI_OK) {
			c_error(rd, UDI_STAT_HW_PROBLEM);
			break;
		}
		if (rd->pos < rd->xbytes && scratch_get(rd->eng_gcb, 1) == 0 &&
		    !rd->abort) {
			rd->ph = PH_C_FIFO;	/* the next chunk */
			break;
		}
		c_look(rd);
		return;
	case PH_C_RESET:
		/* no more data, the FIFO empty */
		s_begin(rd);
		W32(rd, SDH_HCFG, rd->hcfg);
		W32(rd, SDH_HBLC, 0);
		DRAIN(rd);
		/* an interrupt event on its way belongs to this command */
		WAITMS(rd, 1);
		rd->pi_edm = R32(rd, SDH_EDM);
		eng_run(rd, 0, PH_C_RESET_W);
		return;
	case PH_C_RESET_W:
		rd->edm = s_val(rd, rd->pi_edm);
		if (rd->ast != UDI_OK) {
			rd->ph = PH_C_FULL;
			break;
		}
		if (fsm_idle(rd)) {
			c_recovered(rd);
			break;
		}
		s_begin(rd);
		W32(rd, SDH_EDM, rd->edm | SDH_EDM_FORCE_DATA);
		WAITMS(rd, 1);
		rd->pi_edm = R32(rd, SDH_EDM);
		eng_run(rd, 0, PH_C_FORCE_W);
		return;
	case PH_C_FORCE_W:
		rd->edm = s_val(rd, rd->pi_edm);
		if (rd->ast == UDI_OK && fsm_idle(rd))
			c_recovered(rd);
		else
			rd->ph = PH_C_FULL;
		break;
	case PH_C_FULL:
		udi_debug_printf("sdhost: controller reset\n");
		rd->need_stop = FALSE;
		s_begin(rd);
		s_reset(rd);
		DRAIN(rd);
		s_power_on(rd, rd->hcfg, rd->cdiv);
		eng_run(rd, 0, PH_C_FULL_W);
		return;
	case PH_C_FULL_W:
		if (rd->ast != UDI_OK)
			udi_debug_printf("sdhost: the reset failed\n");
		rd->ph = PH_C_FINISH;
		break;
	case PH_C_CLEAN:
		s_begin(rd);
		W32(rd, SDH_HCFG, rd->hcfg);
		W32(rd, SDH_HSTS, SH_HSTS_ALL);
		if (!fsm_idle(rd))
			W32(rd, SDH_EDM, rd->edm | SDH_EDM_FORCE_DATA);
		eng_run(rd, 0, PH_C_CLEAN_W);
		return;
	case PH_C_CLEAN_W:
		if (rd->ast != UDI_OK && rd->st == UDI_OK)
			rd->st = UDI_STAT_HW_PROBLEM;
		rd->ci = 0;
		rd->ph = cb->data == UDI_X_MMC_DATA_READ && rd->st == UDI_OK ?
			PH_C_COPY : PH_C_FINISH;
		break;
	case PH_C_COPY:
		/* READ: the whole transfer into a new buffer */
		if ((udi_ubit32_t)rd->ci * SH_CHUNK >= rd->xbytes) {
			rd->ph = PH_C_FINISH;
			break;
		}
		words_to_bytes(rd->chunk[rd->ci], chunk_len(rd, rd->ci));
		rd->wait = TRUE;
		rd->ph = PH_C_COPY_W;
		udi_buf_write(copy_done, rd->eng_gcb, rd->chunk[rd->ci],
			      chunk_len(rd, rd->ci), rd->nbuf,
			      (udi_size_t)rd->ci * SH_CHUNK, 0, rd->path);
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

static void
power_off_state(sh_rdata_t *rd)
{
	rd->power = FALSE;
	rd->clock_hz = 0;
	rd->bus_width = 1;
	rd->hcfg = SDH_HCFG_WIDE_INT | SDH_HCFG_SLOW;
	rd->cdiv = SDH_CDIV_MAX;
}

/* validate and script an ios_req; FALSE: acked already */
static udi_boolean_t
ios_start(sh_rdata_t *rd, udi_x_mmc_ios_cb_t *cb)
{
	udi_ubit32_t want;
	udi_boolean_t on = cb->power == UDI_X_MMC_POWER_ON;

	if (cb->power > UDI_X_MMC_POWER_ON ||
	    (on && ((cb->vdd != 20 && cb->vdd != 21) ||
		    (cb->bus_width != 1 && cb->bus_width != 4) ||
		    cb->timing > UDI_X_MMC_TIMING_MMC_HS ||
		    cb->signal != UDI_X_MMC_SIGNAL_330 ||
		    (cb->clock != 0 && cb->clock < f_min(rd))))) {
		ios_ack(rd, cb, UDI_STAT_NOT_SUPPORTED);
		return FALSE;
	}
	rd->n_power = on;
	/* the clock cannot stop: slowest instead, and no command is sent */
	rd->n_cdiv = SDH_CDIV_MAX;
	rd->n_hz = 0;
	want = cb->clock < f_max(rd) ? cb->clock : f_max(rd);
	if (on && want != 0)
		rd->n_cdiv = clk_div(rd, want, &rd->n_hz);
	rd->n_hcfg = SDH_HCFG_WIDE_INT | SDH_HCFG_SLOW |
		(on && cb->bus_width == 4 ? SDH_HCFG_WIDE_EXT : 0);

	s_begin(rd);
	if (!on) {
		s_reset(rd);
	} else if (!rd->power) {
		s_power_on(rd, rd->n_hcfg, rd->n_cdiv);
	} else {
		W32(rd, SDH_HCFG, rd->n_hcfg);
		W32(rd, SDH_CDIV, rd->n_cdiv);
	}
	eng_run(rd, 0, PH_IOS_W);
	return TRUE;
}

static void
ios_step(sh_rdata_t *rd)
{
	udi_x_mmc_ios_cb_t *cb = rd->cur.cb;

	switch (rd->ph) {
	case PH_IOS:
		if (ios_start(rd, cb))
			return;
		break;
	case PH_IOS_W:
		if (rd->ast != UDI_OK) {
			power_off_state(rd);
			ios_ack(rd, cb, UDI_STAT_HW_PROBLEM);
			break;
		}
		if (!rd->n_power) {
			power_off_state(rd);
		} else {
			if (rd->n_hz != rd->clock_hz ||
			    cb->bus_width != rd->bus_width)
				udi_debug_printf("sdhost: card clock %u Hz, "
						 "%u-bit bus\n",
						 (unsigned)rd->n_hz,
						 (unsigned)cb->bus_width);
			rd->power = TRUE;
			rd->hcfg = rd->n_hcfg;
			rd->cdiv = rd->n_cdiv;
			rd->clock_hz = rd->n_hz;
			rd->bus_width = cb->bus_width;
		}
		ios_ack(rd, cb, UDI_OK);
		break;
	default:
		return;
	}
	rd->cur.kind = 0;
	rd->ph = PH_IDLE;
	rd->again = TRUE;
}

static void
fill_info(sh_rdata_t *rd, udi_x_mmc_info_cb_t *cb)
{
	cb->meta_version = UDI_X_MMC_VERSION;
	cb->max_req = SH_QD;
	cb->n_ind = 0;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->slot = 0;
	cb->state = slot_state(rd);
	cb->reserved = cb->reserved2 = 0;
	cb->caps = UDI_X_MMC_CAP_4BIT | UDI_X_MMC_CAP_SD_HS |
		UDI_X_MMC_CAP_MMC_HS | UDI_X_MMC_CAP_SET_COUNT |
		UDI_X_MMC_CAP_BUSY_DETECT;
	cb->ocr_avail = SH_OCR;
	cb->f_min = f_min(rd);
	cb->f_max = f_max(rd);
	cb->max_blocks = SH_MAXBLOCKS;
	cb->max_blk_len = SH_BLKLEN;
	cb->slot_gen = rd->slot_gen;
}

/* child bind / unbind: the slot powered off */
static void
off_step(sh_rdata_t *rd)
{
	udi_x_mmc_info_cb_t *cb = rd->cur.cb;
	udi_ubit8_t kind = rd->cur.kind;

	switch (rd->ph) {
	case PH_OFF:
		s_begin(rd);
		s_reset(rd);
		eng_run(rd, 0, PH_OFF_W);
		return;
	case PH_OFF_W:
		power_off_state(rd);
		rd->abort = FALSE;
		rd->cur.kind = 0;
		rd->ph = PH_IDLE;
		if (kind == K_BIND) {
			fill_info(rd, cb);
			udi_x_mmc_bind_ack(cb, UDI_OK);
		} else {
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
free_all(sh_rdata_t *rd)
{
	int i;

	for (i = 0; i < SH_NCHUNK; i++) {
		if (rd->chunk[i] != NULL)
			udi_mem_free(rd->chunk[i]);
		rd->chunk[i] = NULL;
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
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
sh_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	async_done(rd, UDI_OK);
}

static void
td_step(sh_rdata_t *rd)
{
	udi_bus_bind_cb_t *b;

	switch (rd->ph) {
	case PH_TD_RESET:
		s_begin(rd);
		s_reset(rd);
		eng_run(rd, 0, PH_TD_RESET_W);
		return;
	case PH_TD_RESET_W:
		if (rd->tick_armed) {
			udi_timer_cancel(rd->tick_gcb);
			rd->tick_armed = FALSE;
		}
		if (rd->intr_attached) {
			rd->wait = TRUE;
			rd->ph = PH_TD_DETACH_W;
			udi_cb_alloc(detach_got, rd->tick_gcb, SH_CB_DETACH,
				     UDI_GCB(rd->bind_cb)->channel);
			return;
		}
		/* FALLTHROUGH */
	case PH_TD_DETACH_W:
		rd->ph = PH_TD_FREE;
		break;
	case PH_TD_FREE:
		free_all(rd);
		rd->bound = FALSE;
		rd->ph = PH_DEAD;
		b = rd->bind_cb;
		rd->bind_cb = NULL;
		udi_debug_printf("sdhost: unbound\n");
		udi_bus_unbind_req(b);
		return;
	default:
		return;
	}
	rd->again = TRUE;
}

/* ---- the engine's main step ------------------------------------------------------- */

static void bind_reset_done(sh_rdata_t *rd);

static void
step(sh_rdata_t *rd)
{
	if (rd->wait || rd->ph == PH_DEAD)
		return;
	if (rd->ph == PH_BIND_W) {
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
			rd->qh = (rd->qh + 1) % SH_Q;
			rd->qn--;
			rd->ph = rd->cur.kind == K_CMD ? PH_C_START :
				rd->cur.kind == K_IOS ? PH_IOS : PH_OFF;
			rd->again = TRUE;
		} else if (rd->unbind_mgmt != NULL && rd->child == C_NONE &&
			   rd->bound) {
			rd->ph = PH_TD_RESET;
			rd->again = TRUE;
		}
		return;
	}
	if (rd->cur.kind == K_CMD)
		c_step(rd);
	else if (rd->cur.kind == K_IOS)
		ios_step(rd);
	else
		off_step(rd);
}

/*
 * The trampoline: async calls may call back before they return; the
 * callback then only flags `again' and this loop carries on.
 */
static void
adv(sh_rdata_t *rd)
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
sh_mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static sh_rdata_t *
rd_of(udi_cb_t *gcb)
{
	return ((sh_chan_t *)gcb->context)->rd;
}

static void
sh_bind_req(udi_x_mmc_info_cb_t *cb)
{
	sh_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_MMC_VERSION) {
		cb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL ||
	    !q_put(rd, K_BIND, cb)) {
		udi_x_mmc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BOUND;
	rd->slot_gen = 1;
	adv(rd);
}

static void
sh_unbind_req(udi_x_mmc_info_cb_t *cb)
{
	sh_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND) {
		udi_x_mmc_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	q_purge(rd);
	q_put(rd, K_UNBIND, cb);	/* room: the purge emptied it */
	rd->abort = cmd_active(rd);
	adv(rd);
}

static void
sh_cmd_req(udi_x_mmc_cmd_cb_t *cb)
{
	sh_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND || rd->ncmd >= SH_QD ||
	    !q_put(rd, K_CMD, cb)) {
		cmd_fields_clear(cb);
		udi_x_mmc_cmd_ack(cb, rd->child != C_BOUND ?
				  UDI_STAT_TERMINATED : UDI_STAT_BUSY);
		return;
	}
	rd->ncmd++;
	adv(rd);
}

static void
sh_ios_req(udi_x_mmc_ios_cb_t *cb)
{
	sh_rdata_t *rd = rd_of(UDI_GCB(cb));

	if (rd->child != C_BOUND || !q_put(rd, K_IOS, cb)) {
		ios_ack(rd, cb, rd->child != C_BOUND ?
			UDI_STAT_TERMINATED : UDI_STAT_BUSY);
		return;
	}
	adv(rd);
}

static void
sh_event_res(udi_x_mmc_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* none is ever sent */
}

/* ---- parent (platform bus) bind ------------------------------------------------------ */

static void
bind_fail(sh_rdata_t *rd, const char *why)
{
	udi_cb_t *ac = rd->active_cb;

	udi_debug_printf("sdhost: bind failed: %s\n", why);
	rd->active_cb = NULL;
	free_all(rd);
	udi_channel_event_complete(UDI_MCB(ac, udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
}

static void
sh_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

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
static void bind_chunk_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
sh_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (st != UDI_OK) {
		bind_fail(rd, "bus bind");
		return;
	}
	udi_cb_alloc(bind_gcb_got, UDI_GCB(cb), SH_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sh_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->eng_gcb == NULL) {
		rd->eng_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, SH_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

/* the platform attributes read, in order (udi_x_platform.h) */
static const char *const plat_attr_names[] = {
	"plat_reg0_size", "plat_clock_frequency"
};

static void
bind_attr_next(udi_cb_t *gcb)
{
	sh_rdata_t *rd = gcb->context;

	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr));
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sh_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	/* Not told: take the fastest core of these chips. A slower one only
	 * makes the card clock slower than reported. */
	rd->core_hz = SH_DEF_CLK;
	rd->core_assumed = TRUE;
	rd->reg_size = SDH_REG_SIZE;
	rd->init_i = 0;
	bind_attr_next(gcb);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sh_rdata_t *rd = gcb->context;
	udi_ubit32_t v;

	if (type == UDI_ATTR_UBIT32 && len == 4) {
		v = UDI_ATTR32_GET(rd->attr);
		if (rd->init_i == 0) {
			rd->reg_size = v;
		} else if (v != 0) {
			rd->core_hz = v;
			rd->core_assumed = FALSE;
		}
	}
	if (++rd->init_i < (int)NELEM(plat_attr_names)) {
		bind_attr_next(gcb);
		return;
	}
	if (rd->reg_size < SDH_REG_SIZE) {
		bind_fail(rd, "register set too small");
		return;
	}
	/* a card starts at 100 to 400 kHz */
	if (f_min(rd) > 400000UL || f_max(rd) < 400000UL) {
		bind_fail(rd, "no core clock for a card clock of 400 kHz");
		return;
	}
	udi_mem_alloc(bind_vm_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_vm_got(udi_cb_t *gcb, void *mem)
{
	sh_rdata_t *rd = gcb->context;

	rd->vm = mem;
	rd->init_i = 0;
	udi_mem_alloc(bind_chunk_got, gcb, SH_CHUNK, UDI_MEM_MOVABLE);
}

static void
bind_chunk_got(udi_cb_t *gcb, void *mem)
{
	sh_rdata_t *rd = gcb->context;

	rd->chunk[rd->init_i++] = mem;
	if (rd->init_i < SH_NCHUNK) {
		udi_mem_alloc(bind_chunk_got, gcb, SH_CHUNK, UDI_MEM_MOVABLE);
		return;
	}
	udi_pio_map(bind_pio_got, gcb, 0, 0, SDH_REG_SIZE, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sh_rdata_t *rd = gcb->context;

	if (rd->pio == UDI_NULL_PIO_HANDLE) {
		if (h == UDI_NULL_PIO_HANDLE) {
			bind_fail(rd, "register mapping");
			return;
		}
		rd->pio = h;
		/* the same serialization domain: the two lists exclude each
		 * other, so each status bit is seen by exactly one */
		udi_pio_map(bind_pio_got, gcb, 0, 0, SDH_REG_SIZE, isr_list,
			    NELEM(isr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	if (h == UDI_NULL_PIO_HANDLE) {
		bind_fail(rd, "register mapping");
		return;
	}
	rd->isr = h;
	power_off_state(rd);
	s_begin(rd);
	rd->pi_edm = R32(rd, SDH_EDM);
	rd->pi_hsts = R32(rd, SDH_HSTS);
	s_reset(rd);
	DRAIN(rd);
	eng_run(rd, 0, PH_BIND_W);
}

static void
bind_reset_done(sh_rdata_t *rd)
{
	rd->ph = PH_IDLE;
	if (rd->ast != UDI_OK ||
	    (s_val(rd, rd->pi_edm) == 0xFFFFFFFFUL &&
	     s_val(rd, rd->pi_hsts) == 0xFFFFFFFFUL)) {
		bind_fail(rd, "no controller");
		return;
	}
	udi_debug_printf("sdhost: core clock %u Hz%s, card clock %u to %u Hz\n",
			 (unsigned)rd->core_hz,
			 rd->core_assumed ? " (assumed)" : "",
			 (unsigned)f_min(rd), (unsigned)f_max(rd));
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, SH_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	sh_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, SH_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sh_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
bind_done(sh_rdata_t *rd)
{
	udi_cb_t *ac = rd->active_cb;

	rd->bound = TRUE;
	rd->slot_gen = 1;
	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ac, udi_channel_event_cb_t),
				   UDI_OK);
}

static void
sh_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick finds the same bits, only later */
		udi_debug_printf("sdhost: no interrupt (0x%x): polling\n",
				 (unsigned)st);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_done(rd);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_event = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, SH_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sh_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event < SH_N_EVENT) {
		udi_cb_alloc(bind_event_cb, gcb, SH_CB_INTR_EVENT,
			     rd->intr_chan);
		return;
	}
	bind_done(rd);
}

static void
sh_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------- */

static void
sh_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
sh_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;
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
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SH_OPS_MMC);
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
sh_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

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
sh_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sh_rdata_t *rd = UDI_GCB(cb)->context;

	free_all(rd);
	if (rd->bind_cb != NULL) {
		/* a failed bind: the bus bind cb is still ours */
		udi_cb_free(UDI_GCB(rd->bind_cb));
		rd->bind_cb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t sh_mgmt_ops = {
	sh_usage_ind,
	sh_enumerate_req,
	sh_devmgmt_req,
	sh_final_cleanup_req
};

static udi_bus_device_ops_t sh_bus_ops = {
	sh_bus_channel_event_ind,
	sh_bus_bind_ack,
	sh_bus_unbind_ack,
	sh_intr_attach_ack,
	sh_intr_detach_ack
};

static udi_intr_handler_ops_t sh_intr_ops = {
	sh_intr_channel_event_ind,
	sh_intr_event_ind
};

static udi_x_mmc_provider_ops_t sh_mmc_ops = {
	sh_mmc_channel_event_ind,
	sh_bind_req,
	sh_unbind_req,
	sh_cmd_req,
	sh_ios_req,
	sh_event_res
};

static udi_ubit8_t sh_flags[6] = { 0 };

static udi_primary_init_t sh_primary_init = {
	&sh_mgmt_ops,
	sh_flags,
	0,
	5,			/* enumeration attrs */
	sizeof (sh_rdata_t),
	0,
	0
};

static udi_ops_init_t sh_ops_init_list[] = {
	{ SH_OPS_BUS, SH_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sh_bus_ops, sh_flags },
	{ SH_OPS_MMC, SH_META_MMC, UDI_X_MMC_PROVIDER_OPS_NUM,
	  sizeof (sh_chan_t), (udi_ops_vector_t *)&sh_mmc_ops, sh_flags },
	{ SH_OPS_IRQ, SH_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sh_intr_ops, sh_flags },
	{ 0 }
};

static udi_cb_init_t sh_cb_init_list[] = {
	{ SH_CB_BIND, SH_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SH_CB_GCB, 0, 0, SH_SCRATCH, 0, NULL },
	{ SH_CB_INTR, SH_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ SH_CB_INTR_EVENT, SH_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SH_CB_DETACH, SH_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sh_primary_init,
	NULL,
	sh_ops_init_list,
	sh_cb_init_list,
	NULL,
	NULL
};
