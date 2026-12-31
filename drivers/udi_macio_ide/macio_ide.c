/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_macio_ide -- UDI 1.01 driver for the ATA cells of Apple's
 * mac-io chips: Heathrow and Paddington (Power Macintosh G3) and KeyLargo
 * (G4).  Each cell is one ATA channel with its own registers, interrupt and
 * DBDMA channel, and one instance of this driver.  It is a udi_scsi host
 * adapter with a child for each drive, target 0 or 1.
 *
 * drivers/common/sat translates between SCSI and ATA and passes the packets
 * of ATAPI drives on.  This file runs the single ATA commands that come out
 * of it, one at a time:
 *
 *   Engine.  A command is issued and then advances through phases (PH_*)
 *   each time svc() looks at the drive: after an interrupt, on the 10 ms tick
 *   or directly when it may be ready already.  Trans lists wait for BSY to
 *   clear for a bounded number of reads and else return RC_WAIT.  After its
 *   timeout, or if the drive breaks the protocol, a command fails with a
 *   reset of the channel.
 *
 *   DMA.  Disk data, and the blocks read from an ATAPI drive, go through 32
 *   KiB of DMA memory.  One DBDMA command moves all of an ATA command, and a
 *   STOP follows.  (With more of them, QEMU's drives forget an error that is
 *   not in the last one.)  The drive gets its command before the channel
 *   starts.  A transfer counts only if the channel wrote its command back
 *   without a residue.  Multiword DMA only.  PIO, for the rest and without
 *   DMA, uses the buffer behind the parameters of the lists.
 *
 *   Interrupts.  The preprocessing list reads Status, which makes the drive
 *   release its line.  The line is the cell's own.  KeyLargo also has a
 *   register that tells whether the drive asserts it.  The interrupt of the
 *   DBDMA channel is not used: no command asks for it, and the tick notices
 *   a channel that died.
 *
 *   Timing.  Firmware programmed the cell for PIO, and that setting stays.
 *   The driver replaces the one for DMA when it selects a drive.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_scsi.h>
#include "../common/sat/sat.h"
#include "macio_ide_reg.h"

/* ---- indices (udiprops.txt) and limits ---------------------------------- */

#define META_BUS	1
#define META_SCSI	2

#define OPS_BUS		1
#define OPS_SCSI	2
#define OPS_IRQ		3

#define CB_BIND		1
#define CB_INTR		2
#define CB_INTR_EVENT	3
#define CB_GCB		4
#define CB_DETACH	5

#define REGSET_CELL	0
#define REGSET_DBDMA	1

#define N_DRIVES	2
#define TABLE		4096u		/* memory for the DBDMA commands */
#define DATA		32768u		/* and for one transfer */
#define MAX_SECT	(DATA / 512)
#define STAGE		3584u		/* PIO buffer */
#define STAGE_SECT	(STAGE / 512)
#define QLEN		32		/* waiting SCSI requests */
#define N_INTR_EVENT	4
#define N_ATTR		10
#define SPIN		200		/* reads of Status in one list */
#define TICK_MS		10
#define POLL_MS		2		/* the same without an interrupt */
#define DEF_TIMEOUT_MS	10000		/* the client gave none */
#define MAX_TIMEOUT_MS	30000
#define PROBE_TIMEOUT_MS 3000
#define RESET_MS	31000		/* ATA-7: BSY after a reset */
#define STOP_TRIES	50		/* 1 ms apart, for the DBDMA channel */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- parameters and results of the trans lists -------------------------- */

#define M_DEV		0	/* Device register */
#define M_FEAT		4
#define M_CNT		8
#define M_LBAL		12
#define M_LBAM		16
#define M_LBAH		20
#define M_HCNT		24	/* written first for a 48-bit command */
#define M_HLBAL		28
#define M_HLBAM		32
#define M_HLBAH		36
#define M_IS48		40
#define M_CMD		44
#define M_SETTIM	48	/* write M_TIMING */
#define M_TIMING	52
#define M_NBLK		56	/* PIO: sectors left in this run */
#define M_POS		60	/* PIO: offset into this block */
#define M_NWORDS	64	/* RAW */
#define M_RAWDIR	68	/* PIO, RAW: RAW_* */
#define M_SEL		72	/* TFREAD: select M_DEV first */
#define M_CTL		76	/* Device Control */
#define M_STAT		80	/* out: Status, Error and the task file */
#define M_ERR		84
#define M_OCNT		88
#define M_OLBAL		92
#define M_OLBAM		96
#define M_OLBAH		100
#define M_ODEV		104
#define M_TABLE		108	/* bus address of the DBDMA commands */
#define M_FORCE		112	/* stop the channel even if it is active */
#define M_DSTAT		116	/* out: D_STATUS */
#define M_DUMMY		120	/* sink and source of RAW_DRAIN, RAW_PAD */
#define M_PKT		124	/* 12 bytes */
#define M_STAGE		136
#define M_SIZE		(M_STAGE + STAGE)
typedef char mem_fits[M_SIZE <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

#define RAW_IN		0
#define RAW_OUT		1
#define RAW_DRAIN	2	/* in, not stored */
#define RAW_PAD		3	/* out, zeroes */

#define RC_OK		0
#define RC_WAIT		1	/* not yet: look again */
#define RC_ERR		2	/* ERR or DF in Status */
#define RC_NODRQ	3	/* neither BSY nor DRQ */
#define RC_DRQ		4	/* ATAPI: a block of data */
#define RC_PHASE	5	/* ATAPI: wrong interrupt reason */
#define RC_BUSY		6	/* the drive or channel is stuck */

/* ---- trans lists --------------------------------------------------------- */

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
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		ADDI(r, 0xffff)
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
/* the next operation only if r is, or is not, 0 */
#define IFZ(r)		{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IFNZ(r)		{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ENDR(r)		{ UDI_PIO_END, B2, (r) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define IN4(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT4(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IN1(r, reg)	IMM(r, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT1(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* parameters; these use R6 */
#define GET(r, off)	IMM(R6, off), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(off, r)	IMM(R6, off), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PARAM1(off, reg) GET(R1, off), OUT1(R1, reg)
/* R7 words between Data (its offset in R2) and memory at R3 */
#define REPIN(step)	{ UDI_PIO_REP_IN_IND, B2, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, (step), R2, 0, R7) }
#define REPOUT(step)	{ UDI_PIO_REP_OUT_IND, B2, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, (step), R2, 0, R7) }
/* For 400 ns after a write to Device or Command, after the packet and after a
 * block of data, Status may still have its old value.  The read makes sure that
 * the write has arrived, and leaves the interrupt alone.  Uses R1. */
#define SETTLE		IN1(R1, R_CTL), DELAY(1)
/* Status to R0 until none of the bits is set, then go on at label ok; falls
 * through after SPIN reads.  Uses R1, R5 and label again. */
#define AWAIT(bits, again, ok) \
	IMM(R5, SPIN), LABEL(again), IN1(R0, R_STAT), \
	MOV(R1, R0), ANDI(R1, bits), IFZ(R1), BR(ok), \
	DEC(R5), IFNZ(R5), BR(again)

/*
 * The cell.  Status is always read from R_STAT, as only that releases the
 * drive's interrupt.
 */
#define L_ISSUE		1	/* select, timing, task file, command */
#define L_PIO		2	/* M_NBLK sectors, each after !BSY and DRQ:
				   RAW_IN to or RAW_OUT from M_POS */
#define L_CONTROL	3	/* M_CTL to Device Control, then R_TIMING to
				   M_TIMING */
#define L_TFREAD	4	/* Status, Error and the task file */
#define L_PACKET	5	/* the packet, when the drive asks for it */
#define L_ASTEP		6	/* ATAPI: what does the drive want? */
#define L_RAW		7	/* M_NWORDS words of data */

static udi_pio_trans_t cell_list[] = {
	ENDI(RC_OK),

	LABEL(L_ISSUE),
	AWAIT(ST_BSY | ST_DRQ, 10, 11),
	PUT(M_STAT, R0), ENDI(RC_BUSY),
	LABEL(11),
	GET(R1, M_SETTIM), IFZ(R1), BR(12),
	GET(R1, M_TIMING), OUT4(R1, R_TIMING),
	IN4(R1, R_TIMING),			/* it has arrived */
	LABEL(12),
	PARAM1(M_DEV, R_DEV), SETTLE,
	AWAIT(ST_BSY | ST_DRQ, 13, 14),
	PUT(M_STAT, R0), ENDI(RC_BUSY),
	LABEL(14),
	GET(R1, M_IS48), IFZ(R1), BR(15),
	IMM(R1, 0), OUT1(R1, R_ERR),
	PARAM1(M_HCNT, R_CNT), PARAM1(M_HLBAL, R_LBAL),
	PARAM1(M_HLBAM, R_LBAM), PARAM1(M_HLBAH, R_LBAH),
	LABEL(15),
	PARAM1(M_FEAT, R_ERR), PARAM1(M_CNT, R_CNT),
	PARAM1(M_LBAL, R_LBAL), PARAM1(M_LBAM, R_LBAM),
	PARAM1(M_LBAH, R_LBAH), PARAM1(M_CMD, R_STAT), SETTLE,
	ENDI(RC_OK),

	LABEL(L_PIO),
	GET(R4, M_RAWDIR), GET(R3, M_POS), IMM(R0, 0),
	LABEL(21),
	GET(R7, M_NBLK), IFZ(R7), BR(29),
	AWAIT(ST_BSY, 22, 23),
	IMM(R4, RC_WAIT), BR(28),
	LABEL(23),
	MOV(R1, R0), ANDI(R1, ST_ERR | ST_DF), IFNZ(R1), BR(26),
	MOV(R1, R0), ANDI(R1, ST_DRQ), IFZ(R1), BR(27),
	DEC(R7), PUT(M_NBLK, R7),
	IMM(R2, R_DATA), IMM(R7, 256),
	IFNZ(R4), BR(24),
	REPIN(1), BR(25),
	LABEL(24),
	REPOUT(1),
	LABEL(25), SETTLE, ADDI(R3, 512), BR(21),
	LABEL(26), IMM(R4, RC_ERR), BR(28),
	LABEL(27), IMM(R4, RC_NODRQ), BR(28),
	LABEL(29), IMM(R4, RC_OK),
	LABEL(28), PUT(M_POS, R3), PUT(M_STAT, R0), ENDR(R4),

	LABEL(L_TFREAD),
	GET(R1, M_SEL), IFZ(R1), BR(40),
	PARAM1(M_DEV, R_DEV), SETTLE,
	LABEL(40),
	IN1(R0, R_STAT), PUT(M_STAT, R0),
	IN1(R0, R_ERR), PUT(M_ERR, R0),
	IN1(R0, R_CNT), PUT(M_OCNT, R0),
	IN1(R0, R_LBAL), PUT(M_OLBAL, R0),
	IN1(R0, R_LBAM), PUT(M_OLBAM, R0),
	IN1(R0, R_LBAH), PUT(M_OLBAH, R0),
	IN1(R0, R_DEV), PUT(M_ODEV, R0),
	ENDI(RC_OK),

	LABEL(L_PACKET),
	AWAIT(ST_BSY, 50, 51),
	ENDI(RC_WAIT),
	LABEL(51),
	MOV(R1, R0), ANDI(R1, ST_ERR | ST_DF), IFNZ(R1), ENDI(RC_ERR),
	MOV(R1, R0), ANDI(R1, ST_DRQ), IFZ(R1), ENDI(RC_WAIT),
	IN1(R1, R_CNT), ANDI(R1, IR_COD | IR_IO), ADDI(R1, 0x10000L - IR_COD),
	IFNZ(R1), ENDI(RC_PHASE),
	IMM(R3, M_PKT), IMM(R2, R_DATA), IMM(R7, 6), REPOUT(1),
	SETTLE, ENDI(RC_OK),

	LABEL(L_ASTEP),
	IN1(R0, R_STAT), PUT(M_STAT, R0),
	MOV(R1, R0), ANDI(R1, ST_BSY), IFNZ(R1), ENDI(RC_WAIT),
	IN1(R1, R_CNT), PUT(M_OCNT, R1),
	IN1(R1, R_LBAM), PUT(M_OLBAM, R1),
	IN1(R1, R_LBAH), PUT(M_OLBAH, R1),
	IN1(R1, R_ERR), PUT(M_ERR, R1),
	ANDI(R0, ST_DRQ), IFNZ(R0), ENDI(RC_DRQ),
	ENDI(RC_NODRQ),

	LABEL(L_RAW),
	GET(R3, M_POS), GET(R7, M_NWORDS), IMM(R2, R_DATA),
	GET(R1, M_RAWDIR),
	IFZ(R1), BR(70),
	DEC(R1), IFZ(R1), BR(71),
	IMM(R3, M_DUMMY),
	DEC(R1), IFZ(R1), BR(72),
	IMM(R1, 0), PUT(M_DUMMY, R1), REPOUT(0), BR(73),
	LABEL(70), REPIN(1), BR(73),
	LABEL(71), REPOUT(1), BR(73),
	LABEL(72), REPIN(0),
	LABEL(73), SETTLE, ENDI(RC_OK),

	LABEL(L_CONTROL),
	PARAM1(M_CTL, R_CTL),
	IN4(R0, R_TIMING), PUT(M_TIMING, R0),
	ENDI(RC_OK)
};

/*
 * The DBDMA channel.  Clearing RUN stops it.  What it does at that moment it
 * may finish, so ACTIVE can take a while to go.
 */
#define LD_SETUP	1	/* stop, then point it to M_TABLE */
#define LD_START	2
#define LD_FINISH	3	/* D_STATUS to M_DSTAT, then stop; RC_WAIT
				   if it still works and not M_FORCE */
#define LD_LOOK		4	/* D_STATUS to M_DSTAT */

/* R1 := v << 16 | w */
#define CONTROL(v, w)	IMM(R1, v), SHL(R1, 16), IMM(R2, w), \
			{ UDI_PIO_OR + R1, B4, R2 }, OUT4(R1, D_CONTROL)
#define STOP(again, done) \
	CONTROL(DS_RUN | DS_PAUSE | DS_FLUSH | DS_WAKE | DS_DEAD, 0), \
	IMM(R5, SPIN), LABEL(again), \
	IN4(R1, D_STATUS), ANDI(R1, DS_ACTIVE), IFZ(R1), BR(done), \
	DELAY(1), DEC(R5), IFNZ(R5), BR(again), \
	ENDI(RC_BUSY), LABEL(done)

static udi_pio_trans_t dbdma_list[] = {
	ENDI(RC_OK),

	LABEL(LD_SETUP),
	STOP(10, 11),
	IMM(R1, 0), OUT4(R1, D_INTR_SEL), OUT4(R1, D_BRANCH_SEL),
	OUT4(R1, D_WAIT_SEL),
	GET(R1, M_TABLE), OUT4(R1, D_CMDPTR),
	ENDI(RC_OK),

	LABEL(LD_START),
	CONTROL(DS_RUN, DS_RUN),
	ENDI(RC_OK),

	/* The drive is done, so the rest is in the channel's FIFO. */
	LABEL(LD_FINISH),
	IN4(R0, D_STATUS), PUT(M_DSTAT, R0),
	GET(R1, M_FORCE), IFNZ(R1), BR(33),
	MOV(R1, R0), ANDI(R1, DS_ACTIVE), IFZ(R1), BR(33),
	CONTROL(DS_FLUSH, DS_FLUSH),
	IMM(R5, SPIN), LABEL(30),
	IN4(R0, D_STATUS), MOV(R1, R0), ANDI(R1, DS_ACTIVE), IFZ(R1), BR(31),
	DELAY(1), DEC(R5), IFNZ(R5), BR(30),
	ENDI(RC_WAIT),
	LABEL(31), PUT(M_DSTAT, R0),
	LABEL(33),
	STOP(34, 35),
	ENDI(RC_OK),

	LABEL(LD_LOOK),
	IN4(R0, D_STATUS), PUT(M_DSTAT, R0),
	ENDI(RC_OK)
};

/*
 * Interrupt preprocessing.  Label 0 arms.  An interrupt is the drive's if
 * KeyLargo's R_INTR says so, and else if the drive is not busy, as a busy
 * drive asserts none.
 */
#define UNCLAIMED \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, ENDI(0)
#define ARM \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, ENDI(0)

static udi_pio_trans_t intr_list[] = {
	ARM,
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, R_CTL), ANDI(R0, ST_BSY), IFNZ(R0), BR(9),
	IN1(R0, R_STAT), ENDR(R0),
	LABEL(9), UNCLAIMED
};

static udi_pio_trans_t intr_list_kl[] = {
	ARM,
	LABEL(1), LABEL(2), LABEL(3),
	IN4(R0, R_INTR), SHR(R0, INTR_DEVICE_BIT), ANDI(R0, 1),
	IFZ(R0), BR(9),
	IN1(R0, R_STAT), ENDR(R0),
	LABEL(9), UNCLAIMED
};

/* ---- state ---------------------------------------------------------------- */

enum { CHIP_NONE, CHIP_HEATHROW, CHIP_KEYLARGO };
enum { CELL_UNKNOWN, CELL_33, CELL_66 };

/* What svc() does next. */
enum {
	PH_IDLE,
	PH_WAIT,		/* until neither BSY nor DRQ */
	PH_PIO, PH_PACKET, PH_ATAPI,
	PH_PROBE, PH_RESET	/* nothing: these have their own steps */
};

/* The steps of a reset. */
enum { RS_ASSERT, RS_HOLD, RS_RELEASE, RS_SETTLE, RS_POLL, RS_POLLED,
       RS_ENABLE, RS_SETUP };

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t handle;
} dma_mem_t;

typedef struct mide mide_t;
typedef void step_t(mide_t *m, udi_status_t st, udi_ubit16_t rc);

/* starts like udi_child_chan_context_t */
typedef struct {
	mide_t		*m;
	udi_ubit32_t	child_ID;	/* the drive, 0 or 1 */
} child_t;

struct mide {
	udi_init_context_t init_context;

	/* binding */
	udi_channel_event_cb_t *bound_cb;
	udi_bus_bind_cb_t *bus_cb;
	udi_mgmt_cb_t	*unbind_cb;
	udi_cb_t	*tick_cb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t cell, dbdma, intr;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit32_t	count;			/* a step of the bind */
	udi_ubit8_t	attr[64];
	udi_ubit8_t	chip, cell_kind;
	udi_ubit32_t	n_regsets, n_irqs, reg0_size;
	udi_boolean_t	dma_ok;			/* until the bind is over */
	udi_boolean_t	attached;		/* the drives are known */
	udi_ubit8_t	leaving;		/* a step of the unbind */
	udi_boolean_t	detaching, looked_again;

	/* memory */
	udi_ubit32_t	*mem;			/* M_* */
	udi_ubit8_t	*ident;			/* IDENTIFY data */
	dma_mem_t	table, data;

	/* time */
	udi_boolean_t	ticking;
	udi_ubit32_t	now;			/* ms, while it ticks */
	udi_ubit32_t	tick_ms;

	/* the command that runs */
	udi_cb_t	*eng;
	step_t		*next;
	udi_boolean_t	busy;			/* a list, copy or sleep runs */
	udi_boolean_t	kick;			/* and svc() after it */
	udi_ubit8_t	phase;
	sat_req_t	rq;
	udi_boolean_t	have_cmd, timed;
	udi_ubit32_t	deadline;
	udi_boolean_t	dma;			/* it uses the DBDMA channel */
	udi_boolean_t	dma_in;
	udi_ubit32_t	run;			/* PIO: sectors or bytes */
	udi_ubit32_t	excess;			/* ATAPI: words to drain */
	udi_ubit8_t	waits;

	/* a reset, also the one before the drives are looked for */
	udi_boolean_t	in_reset, probing;
	udi_ubit8_t	rs_step, rs_drive;
	udi_ubit8_t	stops;
	udi_boolean_t	dbdma_stuck;
	udi_ubit32_t	rs_deadline;
	sat_cmd_t	rs_cmd;			/* it failed with */
	int		rs_result;		/* this, 0: none */
	unsigned	n_resets;

	/* clients */
	sat_host_t	host;
	sat_dev_t	dev[N_DRIVES];
	udi_scsi_io_cb_t *queue[QLEN];
	udi_ubit8_t	q_head, q_len;
	udi_scsi_bind_cb_t *unbind_wait[N_DRIVES];
	udi_ubit8_t	enum_pos;
};

static void svc(mide_t *m);
static void cmd_start(mide_t *m);
static void next_request(mide_t *m);
static void reset_start(mide_t *m);
static void reset_step(mide_t *m, udi_status_t st, udi_ubit16_t rc);
static void probe_identify(mide_t *m);
static void leave(mide_t *m);
static void tick_run(mide_t *m);

/* ---- small helpers ------------------------------------------------------- */

static void
put_le16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
}

static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	put_le16(p, v);
	put_le16(p + 2, v >> 16);
}

static udi_ubit32_t
get(mide_t *m, udi_ubit32_t off)
{
	return m->mem[off / 4];
}

static void
set(mide_t *m, udi_ubit32_t off, udi_ubit32_t v)
{
	m->mem[off / 4] = v;
}

static udi_ubit8_t *
bytes(mide_t *m, udi_ubit32_t off)
{
	return (udi_ubit8_t *)m->mem + off;
}

/*
 * The data register is little-endian, so a list leaves each word in the
 * CPU's order.  Turn n words into the bytes of the drive, and back.
 */
static void
from_words(udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit16_t w;

	for (; n > 0; n--, p += 2) {
		udi_memcpy(&w, p, 2);
		put_le16(p, w);
	}
}

static void
to_words(udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit16_t w;

	for (; n > 0; n--, p += 2) {
		w = (udi_ubit16_t)(p[0] | p[1] << 8);
		udi_memcpy(p, &w, 2);
	}
}

static const char *
tag(udi_ubit8_t drive)
{
	return drive ? "macio-ide.1" : "macio-ide.0";
}

/* ---- running lists and sleeping -------------------------------------------- */

static void
step_over(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	step_t *next = m->next;

	m->busy = FALSE;
	m->next = NULL;
	next(m, st, rc);
	if (!m->busy && m->kick) {
		m->kick = FALSE;
		svc(m);
	}
	if (!m->busy && m->unbind_cb != NULL)
		leave(m);
}

static void
step_begin(mide_t *m, step_t *next)
{
	udi_assert(!m->busy);
	m->busy = TRUE;
	m->next = next;
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t rc)
{
	(void)buf;
	step_over(gcb->context, st, rc);
}

static void
run_list(mide_t *m, udi_pio_handle_t h, udi_index_t label, step_t *next)
{
	step_begin(m, next);
	udi_pio_trans(trans_done, m->eng, h, label, NULL, m->mem);
}

static void
sleep_done(udi_cb_t *gcb)
{
	step_over(gcb->context, UDI_OK, RC_OK);
}

static void
sleep_ms(mide_t *m, udi_ubit32_t ms, step_t *next)
{
	udi_time_t t;

	step_begin(m, next);
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	udi_timer_start(sleep_done, m->eng, t);
}

static void
put_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	mide_t *m = gcb->context;

	m->rq.c.io->data_buf = new_buf;
	step_over(m, UDI_OK, RC_OK);
}

/* n bytes to offset off of the command's data, as far as there is room */
static void
data_put(mide_t *m, udi_ubit32_t off, const void *src, udi_ubit32_t n,
	 step_t *next)
{
	sat_cmd_t *c = &m->rq.c;

	n = sat_data_room(c, off, n);
	if (n > 0 && c->io != NULL) {
		step_begin(m, next);
		udi_buf_write(put_done, m->eng, src, n, c->io->data_buf,
			      c->boff + off, n, m->path);
		return;
	}
	if (n > 0)
		udi_memcpy(c->kbuf + off, src, n);
	next(m, UDI_OK, RC_OK);
}

/* ---- the end of a command -------------------------------------------------- */

static void
cmd_end(mide_t *m, int result)
{
	m->phase = PH_IDLE;
	m->timed = FALSE;
	if ((result == SAT_A_HWERR || result == SAT_A_DMAERR) && !m->in_reset) {
		/* who knows what the drive is doing */
		m->rs_result = result;
		reset_start(m);
		return;
	}
	m->have_cmd = FALSE;
	m->rq.c.done(&m->rq, result);
}

/* ---- DMA ------------------------------------------------------------------- */

/* the DBDMA command for the data of this ATA command, and a STOP */
static void
dma_prepare(mide_t *m)
{
	sat_cmd_t *c = &m->rq.c;
	udi_ubit8_t *p = m->table.va;

	udi_assert(c->nbytes > 0 && c->nbytes <= DATA);
	if (!m->dma_in) {
		sat_data_get(c, 0, c->nbytes, m->data.va);
		udi_dma_mem_barrier(m->data.handle);
	}
	udi_memset(p, 0, 2 * CMD_SIZE);
	put_le16(p + CMD_COUNT, c->nbytes);
	put_le16(p + CMD_OP, m->dma_in ? OP_INPUT_LAST : OP_OUTPUT_LAST);
	put_le32(p + CMD_ADDR, m->data.bus);
	put_le16(p + CMD_SIZE + CMD_OP, OP_STOP);
	udi_dma_mem_barrier(m->table.handle);
	set(m, M_TABLE, m->table.bus);
	set(m, M_FORCE, 0);
}

/* Has the channel written the command back, with nothing left? */
static udi_boolean_t
dma_complete(mide_t *m)
{
	const udi_ubit8_t *p = m->table.va;

	udi_dma_mem_barrier(m->table.handle);
	return (p[CMD_STATUS] | p[CMD_STATUS + 1]) != 0 &&
		(p[CMD_RESIDUE] | p[CMD_RESIDUE + 1]) == 0;
}

static void
dma_copied(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	m->rq.c.moved = m->rq.c.nbytes;
	m->rq.dev->dma_errs = 0;
	cmd_end(m, SAT_A_OK);
}

static void
dma_failed(mide_t *m, const char *why)
{
	/* sat.c uses PIO after some of these in a row */
	m->rq.dev->dma_errs++;
	udi_debug_printf("%s: DMA error: %s (DBDMA status 0x%04x)\n",
			 tag(m->rq.c.drv), why, (unsigned)get(m, M_DSTAT));
	cmd_end(m, SAT_A_DMAERR);
}

static void
dma_finished(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	sat_cmd_t *c = &m->rq.c;

	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	if (rc == RC_WAIT) {
		m->waits++;		/* svc() comes back */
		return;
	}
	if (rc == RC_BUSY)
		dma_failed(m, "the channel does not stop");
	else if (c->status & (ST_ERR | ST_DF))
		cmd_end(m, SAT_A_ERR);
	else if (get(m, M_DSTAT) & DS_DEAD)
		dma_failed(m, "the channel died");
	else if (!dma_complete(m))
		dma_failed(m, "incomplete");
	else if (m->dma_in) {
		udi_dma_mem_barrier(m->data.handle);
		data_put(m, 0, m->data.va, c->nbytes, dma_copied);
	} else
		dma_copied(m, UDI_OK, RC_OK);
}

static void
dma_looked(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)rc;
	if (st != UDI_OK)
		cmd_end(m, SAT_A_HWERR);
	else if (get(m, M_DSTAT) & DS_DEAD)
		dma_failed(m, "the channel died");
}

static void
dma_started(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)rc;
	if (st != UDI_OK)
		cmd_end(m, SAT_A_HWERR);
	else
		m->phase = PH_WAIT;
}

/* ---- PIO ------------------------------------------------------------------- */

static void
pio_run(mide_t *m)
{
	sat_cmd_t *c = &m->rq.c;
	udi_ubit32_t left = c->nsect - c->moved / 512;

	m->run = left > STAGE_SECT ? STAGE_SECT : left;
	set(m, M_POS, M_STAGE);
	set(m, M_NBLK, m->run);
	set(m, M_RAWDIR, c->proto == SAT_P_PIO_OUT ? RAW_OUT : RAW_IN);
	if (c->proto == SAT_P_PIO_OUT) {
		sat_data_get(c, c->moved, m->run * 512, bytes(m, M_STAGE));
		to_words(bytes(m, M_STAGE), m->run * 256);
	}
}

/* a run of sectors has been moved */
static void
pio_moved(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	sat_cmd_t *c = &m->rq.c;

	(void)st; (void)rc;
	c->moved += m->run * 512;
	if (c->moved < c->nsect * 512)
		pio_run(m);
	else
		m->phase = PH_WAIT;
	/* After the last sector in, no interrupt follows. */
	svc(m);
}

static void
pio_step(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	sat_cmd_t *c = &m->rq.c;

	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_OK:
		if (c->proto == SAT_P_PIO_IN) {
			from_words(bytes(m, M_STAGE), m->run * 256);
			data_put(m, c->moved, bytes(m, M_STAGE), m->run * 512,
				 pio_moved);
		} else
			pio_moved(m, UDI_OK, RC_OK);
		return;
	case RC_ERR:
		m->phase = PH_WAIT;	/* which reads Error */
		svc(m);
		return;
	default:
		cmd_end(m, SAT_A_HWERR);
		return;
	}
}

/* ---- ATAPI ------------------------------------------------------------------- */

static void
atapi_moved(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	m->rq.c.moved += m->run;	/* the next interrupt follows */
}

static void
atapi_block(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	udi_boolean_t in = get(m, M_RAWDIR) == RAW_IN ||
		get(m, M_RAWDIR) == RAW_DRAIN;
	udi_ubit32_t n;

	(void)rc;
	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	if (m->excess > 0) {
		/* more than the drive was allowed to send or ask for */
		set(m, M_NWORDS, m->excess);
		set(m, M_RAWDIR, in ? RAW_DRAIN : RAW_PAD);
		m->excess = 0;
		run_list(m, m->cell, L_RAW, atapi_block);
		return;
	}
	if (!in) {
		atapi_moved(m, UDI_OK, RC_OK);
		return;
	}
	n = m->run > STAGE ? STAGE : m->run;
	from_words(bytes(m, M_STAGE), (n + 1) / 2);
	data_put(m, m->rq.c.moved, bytes(m, M_STAGE), n, atapi_moved);
}

static void
atapi_step(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	sat_cmd_t *c = &m->rq.c;
	udi_ubit32_t reason, words;

	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	if (rc == RC_WAIT)
		return;
	if (rc == RC_NODRQ) {
		c->status = (udi_ubit8_t)get(m, M_STAT);
		c->error = (udi_ubit8_t)get(m, M_ERR);
		cmd_end(m, c->status & (ST_ERR | ST_DF) ? SAT_A_ERR : SAT_A_OK);
		return;
	}
	reason = get(m, M_OCNT);
	m->run = (get(m, M_OLBAM) & 0xff) | (get(m, M_OLBAH) & 0xff) << 8;
	/* Data the wrong way would end in the client's outgoing buffer, or
	 * send its incoming one.  Without a buffer it goes nowhere. */
	if ((reason & IR_COD) || m->run == 0 ||
	    c->dir == (reason & IR_IO ? SAT_DIR_OUT : SAT_DIR_IN)) {
		udi_debug_printf("%s: ATAPI phase error (reason 0x%02x, %u "
				 "bytes)\n", tag(c->drv), (unsigned)reason,
				 (unsigned)m->run);
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	words = (m->run + 1) / 2;
	m->excess = words > STAGE / 2 ? words - STAGE / 2 : 0;
	words -= m->excess;
	set(m, M_POS, M_STAGE);
	set(m, M_NWORDS, words);
	if (reason & IR_IO)
		set(m, M_RAWDIR, RAW_IN);
	else {
		set(m, M_RAWDIR, RAW_OUT);
		udi_memset(bytes(m, M_STAGE), 0, words * 2);
		sat_data_get(c, c->moved, m->run > STAGE ? STAGE : m->run,
			     bytes(m, M_STAGE));
		to_words(bytes(m, M_STAGE), words);
	}
	run_list(m, m->cell, L_RAW, atapi_block);
}

static void
packet_step(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	switch (rc) {
	case RC_WAIT:
		return;
	case RC_OK:
		if (m->dma)
			run_list(m, m->dbdma, LD_START, dma_started);
		else
			m->phase = PH_ATAPI;
		return;
	case RC_ERR:
		m->phase = m->dma ? PH_WAIT : PH_ATAPI;
		svc(m);
		return;
	default:
		cmd_end(m, SAT_A_HWERR);
		return;
	}
}

/* ---- the engine ---------------------------------------------------------------- */

static void
wait_step(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	sat_cmd_t *c = &m->rq.c;
	udi_boolean_t failed;

	(void)rc;
	if (st != UDI_OK) {
		cmd_end(m, SAT_A_HWERR);
		return;
	}
	c->status = (udi_ubit8_t)get(m, M_STAT);
	c->error = (udi_ubit8_t)get(m, M_ERR);
	c->tf[0] = (udi_ubit8_t)get(m, M_OCNT);
	c->tf[1] = (udi_ubit8_t)get(m, M_OLBAL);
	c->tf[2] = (udi_ubit8_t)get(m, M_OLBAM);
	c->tf[3] = (udi_ubit8_t)get(m, M_OLBAH);
	c->tf[4] = (udi_ubit8_t)get(m, M_ODEV);
	failed = (c->status & (ST_ERR | ST_DF)) != 0;
	if ((c->status & ST_BSY) || ((c->status & ST_DRQ) && !failed)) {
		if (m->dma)
			run_list(m, m->dbdma, LD_LOOK, dma_looked);
		return;
	}
	if (m->dma) {
		set(m, M_FORCE, failed || m->waits > 2);
		run_list(m, m->dbdma, LD_FINISH, dma_finished);
	} else if (failed)
		cmd_end(m, SAT_A_ERR);
	else if (c->proto != SAT_P_NODATA && c->moved < c->nsect * 512)
		cmd_end(m, SAT_A_HWERR);
	else
		cmd_end(m, SAT_A_OK);
}

/* one look at the drive */
static void
svc(mide_t *m)
{
	if (m->busy) {
		m->kick = TRUE;
		return;
	}
	switch (m->phase) {
	case PH_WAIT:
		set(m, M_SEL, 0);
		run_list(m, m->cell, L_TFREAD, wait_step);
		return;
	case PH_PIO:
		run_list(m, m->cell, L_PIO, pio_step);
		return;
	case PH_PACKET:
		run_list(m, m->cell, L_PACKET, packet_step);
		return;
	case PH_ATAPI:
		run_list(m, m->cell, L_ASTEP, atapi_step);
		return;
	default:
		return;
	}
}

static void
issued(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	if (st != UDI_OK || rc != RC_OK) {
		/* the drive was not ready for a command */
		reset_start(m);
		return;
	}
	switch (m->rq.c.proto) {
	case SAT_P_PIO_IN:
	case SAT_P_PIO_OUT:
		pio_run(m);
		m->phase = PH_PIO;
		svc(m);			/* the first DRQ has no interrupt */
		return;
	case SAT_P_PACKET:
		m->phase = PH_PACKET;
		svc(m);
		return;
	default:
		if (m->dma)
			run_list(m, m->dbdma, LD_START, dma_started);
		else
			m->phase = PH_WAIT;
		return;
	}
}

static void
dma_set_up(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	if (st != UDI_OK)
		cmd_end(m, SAT_A_HWERR);
	else if (rc != RC_OK)
		dma_failed(m, "the channel does not stop");
	else
		run_list(m, m->cell, L_ISSUE, issued);
}

/* Whole blocks from an ATAPI drive: the one transfer of known length. */
static udi_boolean_t
packet_dma(mide_t *m, const sat_cmd_t *c)
{
	const sat_dev_t *d = m->rq.dev;
	udi_ubit32_t blocks;

	if (!m->host.have_dma || !d->atapi_dma || c->dir != SAT_DIR_IN ||
	    d->dma_errs >= SAT_DMA_ERR_MAX)
		return FALSE;
	if (c->pkt[0] == 0x28)			/* READ(10) */
		blocks = (udi_ubit32_t)c->pkt[7] << 8 | c->pkt[8];
	else if (c->pkt[0] == 0xa8)		/* READ(12) */
		blocks = sat_get_be32(c->pkt + 6);
	else
		return FALSE;
	return blocks > 0 && blocks <= DATA / 2048 &&
		c->nbytes == blocks * 2048;
}

/* the timing for a drive in its mode, from ATA-7's times for that mode */
static udi_ubit32_t
timing(mide_t *m, const sat_dev_t *d)
{
	static const udi_ubit16_t cycle[3] = { 480, 150, 120 };
	static const udi_ubit16_t active[3] = { 215, 80, 70 };
	unsigned mode = d->xfer & 3;
	udi_ubit32_t ns = m->cell_kind == CELL_66 ? T66_CLOCK_NS : T33_CLOCK_NS;
	udi_ubit32_t a, r;

	udi_assert(mode < 3);
	a = (active[mode] + ns - 1) / ns;
	r = (cycle[mode] + ns - 1) / ns - a;
	if (m->cell_kind == CELL_66)
		return (get(m, M_TIMING) & ~T66_DMA_MASK) |
			a << T66_ACCESS_SHIFT | r << T66_RECOVERY_SHIFT;
	return (get(m, M_TIMING) & ~T33_DMA_MASK) |
		a << T33_ACCESS_SHIFT | r << T33_RECOVERY_SHIFT;
}

/* run m->rq.c for m->rq.dev */
static void
cmd_start(mide_t *m)
{
	sat_cmd_t *c = &m->rq.c;

	m->have_cmd = TRUE;
	m->waits = 0;
	m->kick = FALSE;
	c->moved = 0;
	m->timed = TRUE;
	tick_run(m);
	m->deadline = m->now + c->timeout_ms + m->tick_ms;

	set(m, M_IS48, c->is48);
	set(m, M_FEAT, c->feat);
	set(m, M_CMD, c->cmd);
	set(m, M_CNT, c->nsect & 0xff);
	set(m, M_LBAL, c->lba_lo & 0xff);
	set(m, M_LBAM, c->lba_lo >> 8 & 0xff);
	set(m, M_LBAH, c->lba_lo >> 16 & 0xff);
	set(m, M_DEV, 0xe0u | (udi_ubit32_t)c->drv << 4);
	m->dma = c->proto == SAT_P_DMA_IN || c->proto == SAT_P_DMA_OUT;
	m->dma_in = c->proto != SAT_P_DMA_OUT;
	if (c->proto == SAT_P_PACKET) {
		m->dma = packet_dma(m, c);
		set(m, M_FEAT, m->dma);
		set(m, M_CNT, 0);
		set(m, M_LBAL, 0);
		set(m, M_LBAM, STAGE & 0xff);	/* the most in one block */
		set(m, M_LBAH, STAGE >> 8);
		udi_memcpy(bytes(m, M_PKT), c->pkt, 12);
		to_words(bytes(m, M_PKT), 6);
	} else if (c->is48) {
		set(m, M_HCNT, c->nsect >> 8 & 0xff);
		set(m, M_HLBAL, c->lba_lo >> 24);
		set(m, M_HLBAM, c->lba_hi & 0xff);
		set(m, M_HLBAH, c->lba_hi >> 8 & 0xff);
	} else
		set(m, M_DEV, get(m, M_DEV) | (c->lba_lo >> 24 & 0x0f));
	set(m, M_SETTIM, m->rq.dev->xfer != 0);
	if (m->rq.dev->xfer != 0)
		set(m, M_TIMING, timing(m, m->rq.dev));
	if (m->dma) {
		dma_prepare(m);
		run_list(m, m->dbdma, LD_SETUP, dma_set_up);
	} else
		run_list(m, m->cell, L_ISSUE, issued);
}

/* a command of the driver's own */
static void
own_cmd(mide_t *m, udi_ubit8_t drive, udi_ubit8_t proto, udi_ubit8_t cmd,
	udi_ubit32_t timeout_ms, sat_done_t *done)
{
	m->rq.drv = drive;
	m->rq.dev = &m->dev[drive];
	sat_cmd_init(&m->rq, proto, cmd, done);
	m->rq.c.timeout_ms = timeout_ms;
}

/* ---- reset ---------------------------------------------------------------------- */

/*
 * Stop the DBDMA channel, pulse SRST with the interrupt off, and wait for
 * each drive.  At bind, the drives are then identified.  Later they get
 * their transfer mode again, and the command that led here fails.
 */
static void
set_mode_done(sat_req_t *rq, int result)
{
	mide_t *m = rq->port;
	sat_dev_t *d = rq->dev;

	if (result != SAT_A_OK) {
		udi_debug_printf("%s: transfer mode refused: PIO\n",
				 tag(rq->c.drv));
		d->dma = d->atapi_dma = FALSE;
		d->xfer = 0;
	}
	m->rs_drive = (udi_ubit8_t)(rq->c.drv + 1);
	m->phase = PH_RESET;
	reset_step(m, UDI_OK, RC_OK);
}

static void
reset_over(mide_t *m)
{
	int result = m->rs_result;

	m->phase = PH_IDLE;
	m->have_cmd = FALSE;
	m->in_reset = FALSE;
	m->rs_result = 0;
	if (result != 0) {
		m->rq.c = m->rs_cmd;
		m->rq.drv = m->rq.c.drv;
		m->rq.dev = &m->dev[m->rq.drv];
		m->rq.c.done(&m->rq, result);
	}
	next_request(m);
}

static void
reset_step(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	udi_ubit32_t s;
	/* the first one: nothing is known, and no command led here */
	udi_boolean_t first = m->probing && m->rs_result == 0;

	(void)st; (void)rc;
	switch (m->rs_step) {
	case RS_ASSERT:
		m->rs_step = RS_HOLD;
		set(m, M_CTL, DC_NIEN | DC_SRST);
		run_list(m, m->cell, L_CONTROL, reset_step);
		return;
	case RS_HOLD:
		m->rs_step = RS_RELEASE;
		sleep_ms(m, 1, reset_step);	/* at least 5 us */
		return;
	case RS_RELEASE:
		m->rs_step = RS_SETTLE;
		set(m, M_CTL, DC_NIEN);
		run_list(m, m->cell, L_CONTROL, reset_step);
		return;
	case RS_SETTLE:
		m->rs_step = RS_POLL;
		m->rs_drive = 0;
		m->rs_deadline = m->now + RESET_MS;
		sleep_ms(m, 3, reset_step);	/* at least 2 ms */
		return;
	case RS_POLL:
		while (m->rs_drive < N_DRIVES && !first &&
		       m->dev[m->rs_drive].kind == SAT_K_NONE)
			m->rs_drive++;
		if (m->rs_drive < N_DRIVES) {
			m->rs_step = RS_POLLED;
			set(m, M_SEL, 1);
			set(m, M_DEV, 0xa0u | (udi_ubit32_t)m->rs_drive << 4);
			run_list(m, m->cell, L_TFREAD, reset_step);
			return;
		}
		m->rs_step = RS_ENABLE;
		set(m, M_CTL, 0);
		run_list(m, m->cell, L_CONTROL, reset_step);
		return;
	case RS_POLLED:
		m->rs_step = RS_POLL;
		s = get(m, M_STAT);
		/* 0xff: at first, nobody there; later, a drive in trouble */
		if ((s & ST_BSY) && !(first && s == 0xff) &&
		    (udi_sbit32_t)(m->now - m->rs_deadline) < 0) {
			sleep_ms(m, 10, reset_step);
			return;
		}
		if (first) {
			/* the signature after a reset (ATA-7 9.12) */
			udi_ubit32_t sig = get(m, M_OLBAM) |
				get(m, M_OLBAH) << 8;
			sat_dev_t *d = &m->dev[m->rs_drive];

			d->kind = SAT_K_NONE;
			if ((s & ST_BSY) || s == 0x7f)
				;		/* nobody drives the bus */
			else if (sig == 0xeb14 || sig == 0x9669)
				d->kind = SAT_K_ATAPI;
			else if (sig == 0 && s != 0)
				d->kind = SAT_K_ATA;
		}
		m->rs_drive++;
		reset_step(m, UDI_OK, RC_OK);
		return;
	case RS_ENABLE:
		m->rs_drive = 0;
		if (first) {
			m->phase = PH_PROBE;
			m->in_reset = FALSE;
			probe_identify(m);
			return;
		}
		m->rs_step = RS_SETUP;
		/* FALLTHROUGH */
	default:
		while (m->rs_drive < N_DRIVES && m->dev[m->rs_drive].xfer == 0)
			m->rs_drive++;
		if (m->rs_drive == N_DRIVES) {
			if (m->in_reset) {
				reset_over(m);
				return;
			}
			m->probing = FALSE;	/* the end of the bind */
			m->phase = PH_IDLE;
			next_request(m);
			return;
		}
		own_cmd(m, m->rs_drive, SAT_P_NODATA, AC_SET_FEATURES,
			PROBE_TIMEOUT_MS, set_mode_done);
		m->rq.c.feat = SF_XFER_MODE;
		m->rq.c.nsect = m->dev[m->rs_drive].xfer;
		cmd_start(m);
		return;
	}
}

static void reset_stopped(mide_t *m, udi_status_t st, udi_ubit16_t rc);

static void
reset_stop(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)st; (void)rc;
	set(m, M_FORCE, 1);
	run_list(m, m->dbdma, LD_FINISH, reset_stopped);
}

static void
reset_stopped(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)st;
	if (rc == RC_BUSY && ++m->stops < STOP_TRIES) {
		sleep_ms(m, 1, reset_stop);
		return;
	}
	if (rc == RC_BUSY) {
		udi_debug_printf("macio-ide: the DBDMA channel does not stop: "
				 "PIO from now on\n");
		m->dbdma_stuck = TRUE;
		m->host.have_dma = FALSE;
	}
	reset_step(m, UDI_OK, RC_OK);
}

static void
reset_start(mide_t *m)
{
	tick_run(m);
	m->timed = FALSE;
	if (m->in_reset) {
		/* the transfer mode timed out: do without */
		m->have_cmd = FALSE;
		m->rs_step = RS_SETUP;
		set_mode_done(&m->rq, SAT_A_TIMEOUT);
		return;
	}
	if (m->n_resets++ < 8)
		udi_debug_printf("macio-ide: reset (command 0x%02x, phase "
				 "%d)\n", m->have_cmd ? m->rq.c.cmd : 0,
				 m->phase);
	if (m->have_cmd) {
		m->rs_cmd = m->rq.c;
		if (m->rs_result == 0)
			m->rs_result = SAT_A_TIMEOUT;
	}
	m->have_cmd = FALSE;
	m->in_reset = TRUE;
	m->phase = PH_RESET;
	m->rs_step = RS_ASSERT;
	m->stops = 0;
	if (m->host.have_dma)
		reset_stop(m, UDI_OK, RC_OK);
	else
		reset_step(m, UDI_OK, RC_OK);
}

/* ---- the drives, at bind --------------------------------------------------------- */

static void
identified(sat_req_t *rq, int result)
{
	mide_t *m = rq->port;
	sat_dev_t *d = rq->dev;
	udi_ubit32_t modes;
	int mode;

	if (result == SAT_A_ERR && d->kind == SAT_K_ATA &&
	    ((rq->c.tf[2] == 0x14 && rq->c.tf[3] == 0xeb) ||
	     (rq->c.tf[2] == 0x69 && rq->c.tf[3] == 0x96))) {
		d->kind = SAT_K_ATAPI;	/* it says so only now: again */
		probe_identify(m);
		return;
	}
	if (result == SAT_A_OK &&
	    sat_parse_identify(d, m->ident, m->host.have_dma,
			       tag(rq->c.drv))) {
		/* sat.c prefers Ultra DMA; take the best multiword mode */
		modes = m->host.have_dma ? sat_id_word(m->ident, 63) & 7u : 0;
		for (mode = 2; mode >= 0 && !(modes & 1u << mode); mode--)
			;
		d->xfer = (udi_ubit8_t)(mode >= 0 ? 0x20 | mode : 0);
		if (mode < 0)
			d->dma = d->atapi_dma = FALSE;
		d->present = TRUE;
		sat_dev_log(d, tag(rq->c.drv));
	} else {
		udi_debug_printf("%s: no usable drive (%d, status 0x%02x, "
				 "error 0x%02x)\n", tag(rq->c.drv), result,
				 rq->c.status, rq->c.error);
		d->kind = SAT_K_NONE;
	}
	m->rs_drive = (udi_ubit8_t)(rq->c.drv + 1);
	probe_identify(m);
}

/* identify drive m->rs_drive and those after it, then set their modes */
static void
probe_identify(mide_t *m)
{
	udi_channel_event_cb_t *bound = m->bound_cb;

	while (m->rs_drive < N_DRIVES &&
	       m->dev[m->rs_drive].kind == SAT_K_NONE)
		m->rs_drive++;
	if (m->rs_drive < N_DRIVES) {
		own_cmd(m, m->rs_drive, SAT_P_PIO_IN,
			m->dev[m->rs_drive].kind == SAT_K_ATAPI ?
			AC_IDENTIFY_PKT : AC_IDENTIFY, PROBE_TIMEOUT_MS,
			identified);
		m->rq.c.nsect = 1;
		m->rq.c.nbytes = 512;
		m->rq.c.kbuf = m->ident;
		cmd_start(m);
		return;
	}
	udi_debug_printf("macio-ide: %d drive(s), %s, %s\n",
			 m->dev[0].present + m->dev[1].present,
			 m->host.have_dma ? "DBDMA" : "PIO",
			 m->intr_attached ? "interrupt" : "polled");
	m->attached = TRUE;
	m->rs_drive = 0;
	m->rs_step = RS_SETUP;
	reset_step(m, UDI_OK, RC_OK);	/* requests wait for its end */
	m->bound_cb = NULL;
	udi_channel_event_complete(bound, UDI_OK);
}

/* ---- the tick and the interrupt -------------------------------------------------- */

static void
tick(void *context, udi_ubit32_t nmissed)
{
	mide_t *m = context;

	m->now += (1 + nmissed) * m->tick_ms;
	if (m->timed && !m->busy &&
	    (udi_sbit32_t)(m->now - m->deadline) >= 0)
		reset_start(m);
	else if (m->have_cmd)
		svc(m);
	if (!m->have_cmd && !m->in_reset && !m->busy && m->attached) {
		udi_timer_cancel(m->tick_cb);
		m->ticking = FALSE;
		if (m->unbind_cb != NULL)
			leave(m);
	}
}

/* m->now stands still while nothing runs. */
static void
tick_run(mide_t *m)
{
	udi_time_t t;

	if (m->ticking)
		return;
	t.seconds = 0;
	t.nanoseconds = m->tick_ms * 1000000UL;
	m->ticking = TRUE;
	udi_timer_start_repeating(tick, m->tick_cb, t);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	mide_t *m = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	if (m->have_cmd)
		svc(m);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- requests ---------------------------------------------------------------------- */

static void
request_start(sat_req_t *rq)
{
	cmd_start(rq->port);
}

/* a request has been answered */
static void
request_over(sat_req_t *rq)
{
	mide_t *m = rq->port;
	udi_scsi_bind_cb_t *cb = m->unbind_wait[rq->child];

	if (cb != NULL) {
		m->unbind_wait[rq->child] = NULL;
		udi_scsi_unbind_ack(cb);
	}
	next_request(m);
}

static const sat_ops_t sat_ops = { request_start, request_over };

static void
next_request(mide_t *m)
{
	udi_scsi_io_cb_t *io;

	if (m->rq.io != NULL || m->have_cmd || m->busy || m->in_reset ||
	    m->probing || m->phase != PH_IDLE || !m->attached || m->q_len == 0)
		return;
	io = m->queue[m->q_head];
	m->q_head = (udi_ubit8_t)((m->q_head + 1) % QLEN);
	m->q_len--;
	m->rq.child = ((child_t *)UDI_GCB(io)->context)->child_ID;
	m->rq.drv = (udi_ubit8_t)m->rq.child;
	m->rq.dev = &m->dev[m->rq.child];
	sat_exec(&m->rq, io);
}

static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
	      udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
	      udi_ubit16_t aen_buf_size)
{
	child_t *k = UDI_GCB(cb)->context;

	(void)bind_flags; (void)queue_depth; (void)aen_buf_size;
	if (k->child_ID >= N_DRIVES || !k->m->dev[k->child_ID].present) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	k->m->dev[k->child_ID].max_sense = max_sense_len;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/*
 * The client's waiting requests end now.  One that runs ends first, as the
 * drive cannot be told to forget it.  Its timeout limits that.
 */
static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	child_t *k = UDI_GCB(cb)->context;
	mide_t *m = k->m;
	udi_scsi_io_cb_t *io;
	int n;

	for (n = m->q_len; n > 0; n--) {
		io = m->queue[m->q_head];
		m->q_head = (udi_ubit8_t)((m->q_head + 1) % QLEN);
		if (((child_t *)UDI_GCB(io)->context)->child_ID ==
		    k->child_ID) {
			m->q_len--;
			udi_scsi_io_nak(io, UDI_STAT_TERMINATED, 0, UDI_OK,
					NULL);
		} else
			m->queue[(m->q_head + m->q_len - 1) % QLEN] = io;
	}
	if (m->rq.io != NULL && m->rq.child == k->child_ID)
		m->unbind_wait[k->child_ID] = cb;
	else
		udi_scsi_unbind_ack(cb);
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	child_t *k = UDI_GCB(cb)->context;
	mide_t *m = k->m;

	if (!sat_gate(&m->host, &m->dev[k->child_ID], cb))
		return;
	if (m->q_len == QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	m->queue[(m->q_head + m->q_len) % QLEN] = cb;
	m->q_len++;
	next_request(m);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	/* aborts and resets: a command that hangs has its timeout */
	udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- leaving ------------------------------------------------------------------------ */

static void
free_all(mide_t *m)
{
	if (m->ticking)
		udi_timer_cancel(m->tick_cb);
	m->ticking = FALSE;
	if (m->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(m->intr_channel);
	m->intr_channel = UDI_NULL_CHANNEL;
	if (m->cell != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(m->cell);
	if (m->dbdma != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(m->dbdma);
	if (m->intr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(m->intr);
	m->cell = m->dbdma = m->intr = UDI_NULL_PIO_HANDLE;
	/* A channel that never stopped may still write to these. */
	if (!m->dbdma_stuck) {
		if (m->table.handle != UDI_NULL_DMA_HANDLE)
			udi_dma_free(m->table.handle);
		if (m->data.handle != UDI_NULL_DMA_HANDLE)
			udi_dma_free(m->data.handle);
	}
	m->table.handle = m->data.handle = UDI_NULL_DMA_HANDLE;
	if (m->have_constraints)
		udi_dma_constraints_free(m->constraints);
	m->have_constraints = FALSE;
	if (m->have_path)
		udi_buf_path_free(m->path);
	m->have_path = FALSE;
	if (m->mem != NULL)
		udi_mem_free(m->mem);
	if (m->ident != NULL)
		udi_mem_free(m->ident);
	m->mem = NULL;
	m->ident = NULL;
	if (m->eng != NULL)
		udi_cb_free(m->eng);
	if (m->tick_cb != NULL)
		udi_cb_free(m->tick_cb);
	m->eng = m->tick_cb = NULL;
}

/* bus_cb stays until the final cleanup */
static void
bind_fail(mide_t *m, const char *why)
{
	udi_channel_event_cb_t *cb = m->bound_cb;

	udi_debug_printf("macio-ide: not bound: %s\n", why);
	m->bound_cb = NULL;
	free_all(m);
	udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
}

static void
flushed(sat_req_t *rq, int result)
{
	if (result != SAT_A_OK)
		udi_debug_printf("%s: FLUSH CACHE failed (%d)\n",
				 tag(rq->c.drv), result);
	rq->dev->dirty = FALSE;
}

static void
nothing(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	(void)m; (void)st; (void)rc;
}

static void
unstuck(mide_t *m, udi_status_t st, udi_ubit16_t rc)
{
	if (st == UDI_OK && rc == RC_OK)
		m->dbdma_stuck = FALSE;
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * One step of the unbind, called again when the last one is over.  The
 * clients have gone: write back the caches of disks that were written to,
 * switch the drives' interrupt off and give everything back.
 */
static void
leave(mide_t *m)
{
	sat_dev_t *d;

	if (m->busy || m->have_cmd || m->in_reset || m->probing ||
	    m->detaching)
		return;
	for (; m->leaving < N_DRIVES; m->leaving++) {
		d = &m->dev[m->leaving];
		if (!d->present || !d->dirty || !(d->flush || d->flush_ext))
			continue;
		own_cmd(m, m->leaving, SAT_P_NODATA, d->lba48 && d->flush_ext ?
			AC_FLUSH_EXT : AC_FLUSH, MAX_TIMEOUT_MS, flushed);
		cmd_start(m);
		return;
	}
	if (m->dbdma_stuck && !m->looked_again) {
		m->looked_again = TRUE;
		set(m, M_FORCE, 1);
		run_list(m, m->dbdma, LD_FINISH, unstuck);
		return;
	}
	switch (m->leaving) {
	case N_DRIVES:
		m->leaving++;
		set(m, M_CTL, DC_NIEN);
		run_list(m, m->cell, L_CONTROL, nothing);
		return;
	case N_DRIVES + 1:
		m->leaving++;
		if (m->intr_attached) {
			m->detaching = TRUE;
			udi_cb_alloc(got_detach_cb, UDI_GCB(m->bus_cb),
				     CB_DETACH, UDI_GCB(m->bus_cb)->channel);
			return;
		}
		/* FALLTHROUGH */
	case N_DRIVES + 2:
		m->leaving = N_DRIVES + 3;
		free_all(m);
		udi_bus_unbind_req(m->bus_cb);
		return;
	default:
		return;
	}
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	mide_t *m = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	m->intr_attached = FALSE;
	m->detaching = FALSE;
	m->intr = UDI_NULL_PIO_HANDLE;		/* went with the handler */
	leave(m);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	mide_t *m = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *unbind = m->unbind_cb;

	udi_cb_free(UDI_GCB(cb));
	m->bus_cb = NULL;
	m->unbind_cb = NULL;
	udi_devmgmt_ack(unbind, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static udi_instance_attr_list_t *
attr_u32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = 4;
	a->attr_type = UDI_ATTR_UBIT32;
	return a + 1;
}

static udi_instance_attr_list_t *
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s,
	 udi_size_t max)
{
	udi_size_t n = udi_strlen(s);

	if (n > max)
		n = max;
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, s, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	mide_t *m = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t i;
	sat_dev_t *d;
	udi_size_t n;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		m->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (m->enum_pos < N_DRIVES && !m->dev[m->enum_pos].present)
			m->enum_pos++;
		if (m->enum_pos == N_DRIVES) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		i = m->enum_pos++;
		d = &m->dev[i];
		n = udi_strlen(d->fw);
		a = attr_u32(a, "scsi_bus", 0);
		a = attr_u32(a, "scsi_target", i);
		udi_strcpy(a->attr_name, "scsi_lun");
		udi_memset(a->attr_value, 0, 8);
		a->attr_length = 8;
		a->attr_type = UDI_ATTR_ARRAY8;
		a++;
		a = attr_u32(a, "scsi_dev_type", d->pdt);
		a = attr_u32(a, "scsi_dev_pqual", 0);
		a = attr_str(a, "scsi_vendor_id", "ATA", 8);
		a = attr_str(a, "scsi_product_id", d->model, 16);
		a = attr_str(a, "scsi_product_rev", d->fw + (n > 4 ? n - 4 : 0),
			     4);
		a = attr_str(a, "identifier", d->model, 40);
		a = attr_str(a, "address_locator", i ? "1" : "0", 1);
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = i;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* no hot-plug */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_ID)
{
	mide_t *m = UDI_GCB(cb)->context;

	(void)parent_ID;
	if (op != UDI_DMGMT_UNBIND || !m->attached || m->unbind_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	m->unbind_cb = cb;
	leave(m);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	mide_t *m = UDI_GCB(cb)->context;

	if (m->bus_cb != NULL)
		udi_cb_free(UDI_GCB(m->bus_cb));	/* of a failed bind */
	m->bus_cb = NULL;
	udi_final_cleanup_ack(cb);
}

/* ---- binding, in the order of these functions -------------------------------------------- */

static void bind_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_got_path(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_next_attr(mide_t *m);
static void bind_got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_got_mem(udi_cb_t *gcb, void *mem);
static void bind_got_ident(udi_cb_t *gcb, void *mem);
static void bind_got_cell(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_got_timing(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			    udi_ubit16_t rc);
static void bind_got_dbdma(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
				 udi_status_t st);
static void bind_got_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			  udi_size_t gap, udi_boolean_t single, udi_scgth_t *sg,
			  udi_boolean_t must_swap);
static void bind_intr(mide_t *m);
static void bind_got_intr(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_got_channel(udi_cb_t *gcb, udi_channel_t channel);
static void bind_got_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_got_event(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_probe(mide_t *m);

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	mide_t *m = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	m->bound_cb = cb;
	m->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			    udi_bus_bind_cb_t);
	udi_bus_bind_req(m->bus_cb);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	mide_t *m = UDI_GCB(cb)->context;

	(void)endianness;		/* the lists and tables say theirs */
	m->constraints = constraints;
	m->have_constraints = TRUE;
	if (st != UDI_OK) {
		m->have_constraints = FALSE;
		bind_fail(m, "the bus refused");
		return;
	}
	m->host.ops = &sat_ops;
	m->host.name = "macio-ide";
	m->host.max_sect = MAX_SECT;
	m->host.def_timeout_ms = DEF_TIMEOUT_MS;
	m->host.max_timeout_ms = MAX_TIMEOUT_MS;
	m->host.writable = TRUE;
	m->rq.host = &m->host;
	m->rq.port = m;
	udi_cb_alloc(bind_got_cb, UDI_GCB(cb), CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mide_t *m = gcb->context;

	new_cb->context = m;
	if (m->eng == NULL) {
		m->eng = new_cb;
		udi_cb_alloc(bind_got_cb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	m->tick_cb = new_cb;
	udi_buf_path_alloc(bind_got_path, gcb);
}

/* What the bus says about the node.  The first `compatible' that the driver
 * knows decides. */
static const char *const attr_names[] = {
	"plat_nreg", "plat_nirq", "plat_reg0_size", "plat_reg1_size",
	"physical_locator",
	"compatible", "compatible1", "compatible2", "compatible3",
	"compatible4", "compatible5", "compatible6", "compatible7"
};
enum { A_NREG, A_NIRQ, A_REG0, A_REG1, A_PATH, A_COMPATIBLE };

static void
bind_got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	mide_t *m = gcb->context;

	m->path = path;
	m->have_path = TRUE;
	m->host.buf_path = path;
	m->count = 0;
	bind_next_attr(m);
}

static void
bind_next_attr(mide_t *m)
{
	udi_instance_attr_get(bind_got_attr, UDI_GCB(m->bus_cb),
			      attr_names[m->count], 0, m->attr,
			      sizeof (m->attr));
}

/* The last part of the path is "ata-3@20000" or "ata-4@1f000". */
static udi_ubit8_t
cell_from_path(const char *path)
{
	const char *name = path;

	for (; *path != 0; path++)
		if (*path == '/')
			name = path + 1;
	if (udi_strncmp(name, "ata-3", 5) == 0)
		return CELL_33;
	if (udi_strncmp(name, "ata-4", 5) == 0)
		return CELL_66;
	return CELL_UNKNOWN;
}

static void
bind_got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	mide_t *m = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(m->attr) : 0;

	if (type != UDI_ATTR_STRING || len == 0)
		len = 1, m->attr[0] = 0;
	m->attr[len < sizeof (m->attr) ? len : sizeof (m->attr) - 1] = 0;
	switch (m->count) {
	case A_NREG:
		m->n_regsets = v;
		break;
	case A_NIRQ:
		m->n_irqs = v;
		break;
	case A_REG0:
		if (m->n_regsets < 1 || v < IDE_LEN) {
			bind_fail(m, "too few registers");
			return;
		}
		m->reg0_size = v;
		break;
	case A_REG1:
		m->dma_ok = m->n_regsets > REGSET_DBDMA && v >= DBDMA_LEN;
		break;
	case A_PATH:
		m->cell_kind = cell_from_path((const char *)m->attr);
		break;
	default:
		if (udi_strcmp((const char *)m->attr, "heathrow-ata") == 0) {
			m->chip = CHIP_HEATHROW;
			m->cell_kind = CELL_33;
		} else if (udi_strcmp((const char *)m->attr,
				      "keylargo-ata") == 0)
			m->chip = CHIP_KEYLARGO;
		break;
	}
	if (m->chip == CHIP_NONE && ++m->count < NELEM(attr_names)) {
		bind_next_attr(m);
		return;
	}
	if (m->chip == CHIP_NONE) {
		bind_fail(m, "not a known chip");
		return;
	}
	if (m->chip == CHIP_KEYLARGO && m->reg0_size < IDE_LEN_INTR) {
		bind_fail(m, "too few registers");
		return;
	}
	if (m->cell_kind == CELL_UNKNOWN) {
		udi_debug_printf("macio-ide: neither \"ata-3\" nor \"ata-4\": "
				 "DMA timing unknown, PIO only\n");
		m->dma_ok = FALSE;
	}
	udi_mem_alloc(bind_got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_got_mem(udi_cb_t *gcb, void *mem)
{
	mide_t *m = gcb->context;

	m->mem = mem;
	udi_mem_alloc(bind_got_ident, gcb, 512, 0);
}

static void
bind_got_ident(udi_cb_t *gcb, void *mem)
{
	mide_t *m = gcb->context;

	m->ident = mem;
	udi_pio_map(bind_got_cell, gcb, REGSET_CELL, 0, IDE_LEN, cell_list,
		    NELEM(cell_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_got_cell(udi_cb_t *gcb, udi_pio_handle_t h)
{
	mide_t *m = gcb->context;

	m->cell = h;
	if (h == UDI_NULL_PIO_HANDLE) {
		bind_fail(m, "registers not mapped");
		return;
	}
	set(m, M_CTL, DC_NIEN);
	udi_pio_trans(bind_got_timing, gcb, h, L_CONTROL, NULL, m->mem);
}

/* M_TIMING always has the firmware's PIO timing from now on. */
static void
bind_got_timing(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		udi_ubit16_t rc)
{
	mide_t *m = gcb->context;

	(void)buf; (void)rc;
	if (st != UDI_OK) {
		bind_fail(m, "registers not readable");
		return;
	}
	if (!m->dma_ok) {
		bind_intr(m);
		return;
	}
	udi_pio_map(bind_got_dbdma, gcb, REGSET_DBDMA, 0, DBDMA_LEN, dbdma_list,
		    NELEM(dbdma_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_got_dbdma(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 16 }
	};
	mide_t *m = gcb->context;

	m->dbdma = h;
	if (h == UDI_NULL_PIO_HANDLE) {
		bind_fail(m, "DBDMA registers not mapped");
		return;
	}
	udi_dma_constraints_attr_set(bind_got_constraints, gcb, m->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
bind_alloc_dma(mide_t *m)
{
	udi_dma_mem_alloc(bind_got_dma, UDI_GCB(m->bus_cb), m->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
			  m->table.handle == UDI_NULL_DMA_HANDLE ? TABLE : DATA,
			  0);
}

static void
bind_got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	mide_t *m = gcb->context;

	if (st != UDI_OK) {
		bind_fail(m, "no 32-bit DMA");
		return;
	}
	m->constraints = c;
	bind_alloc_dma(m);
}

static void
bind_got_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	      udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	mide_t *m = gcb->context;
	udi_boolean_t first = m->table.handle == UDI_NULL_DMA_HANDLE;
	dma_mem_t *p = first ? &m->table : &m->data;

	(void)gap; (void)must_swap;
	p->handle = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < (first ? TABLE : DATA) ||
	    (sg->scgth_elements.el32p[0].block_busaddr & (CMD_SIZE - 1))) {
		bind_fail(m, "no usable DMA memory");
		return;
	}
	p->va = mem;
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (first) {
		bind_alloc_dma(m);
		return;
	}
	m->host.have_dma = TRUE;
	bind_intr(m);
}

static void
bind_intr(mide_t *m)
{
	udi_cb_t *gcb = UDI_GCB(m->bus_cb);

	if (m->n_irqs == 0)
		bind_probe(m);
	else if (m->chip == CHIP_KEYLARGO)
		udi_pio_map(bind_got_intr, gcb, REGSET_CELL, 0, IDE_LEN_INTR,
			    intr_list_kl, NELEM(intr_list_kl),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_pio_map(bind_got_intr, gcb, REGSET_CELL, 0, IDE_LEN,
			    intr_list, NELEM(intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_got_intr(udi_cb_t *gcb, udi_pio_handle_t h)
{
	mide_t *m = gcb->context;

	m->intr = h;
	if (h == UDI_NULL_PIO_HANDLE) {
		bind_fail(m, "registers not mapped");
		return;
	}
	udi_channel_spawn(bind_got_channel, gcb, gcb->channel, 0, OPS_IRQ, m);
}

static void
bind_got_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	mide_t *m = gcb->context;

	m->intr_channel = channel;
	if (channel == UDI_NULL_CHANNEL) {
		bind_fail(m, "no interrupt channel");
		return;
	}
	udi_cb_alloc(bind_got_attach, gcb, CB_INTR, gcb->channel);
}

static void
bind_got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mide_t *m = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = m;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = m->intr;
	udi_intr_attach_req(a);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	mide_t *m = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("macio-ide: no interrupt (%d)\n", (int)st);
		bind_probe(m);
		return;
	}
	m->intr_attached = TRUE;
	m->count = 0;
	udi_cb_alloc(bind_got_event, UDI_GCB(m->bus_cb), CB_INTR_EVENT,
		     m->intr_channel);
}

static void
bind_got_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mide_t *m = gcb->context;

	new_cb->context = m;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++m->count < N_INTR_EVENT)
		udi_cb_alloc(bind_got_event, gcb, CB_INTR_EVENT,
			     m->intr_channel);
	else
		bind_probe(m);
}

/* The bind ends in probe_identify, also without a drive. */
static void
bind_probe(mide_t *m)
{
	m->tick_ms = m->intr_attached ? TICK_MS : POLL_MS;
	m->probing = TRUE;
	reset_start(m);
}

/* ---- initialisation ------------------------------------------------------------------------ */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};

static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};

static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};

static udi_scsi_hd_ops_t scsi_ops = {
	scsi_channel_event_ind, scsi_bind_req, scsi_unbind_req, scsi_io_req,
	scsi_ctl_req, scsi_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, N_ATTR, sizeof (mide_t), 0, 0
};

static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_SCSI, META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (child_t),
	  (udi_ops_vector_t *)&scsi_ops, op_flags },
	{ OPS_IRQ, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};

static udi_cb_init_t cb_init_list[] = {
	{ CB_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
