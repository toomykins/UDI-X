/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cfiflash/cfiflash.c -- UDI driver for parallel NOR flash with a
 * CFI table and the Intel (0001, 0003) or AMD (0002) command set. A udi_x_blk
 * (draft 0.91) provider: one disk of 512-byte blocks for each register set of
 * its platform bus node. See PROVENANCE.md. One region, strict C90.
 *
 * Flash can clear bits anywhere, and sets them only in a whole erase block. A
 * write that only clears bits is programmed in place. For any other the erase
 * block is read into memory, erased and programmed again, so a loss of power
 * at that time loses the block. Nothing is cached: a write that has ended is
 * in the flash and has been read back.
 *
 * All chips are in array mode, readable as memory, whenever no command runs.
 * One request at a time is under way. Everything the driver does is a chain of
 * steps: a step starts one asynchronous call and names the next step.
 */

#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_X_PLATFORM_VERSION 0x091
#define UDI_X_BLK_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include <udi_x_blk.h>
#include "cfi_hw.h"

/* udiprops.txt */
#define META_BUS	1
#define META_BLK	2
#define OPS_BUS		1
#define OPS_BLK		2
#define CB_BUS_BIND	1
#define CB_EVENT	2
#define CB_WORK		3

#define BLOCK		512
#define CHUNK		2048		/* bytes moved at once; one allocation */
#define SECTOR_MAX	0x80000UL	/* the largest erase block of a bank */
#define CHUNKS		(SECTOR_MAX / CHUNK)
#define REGIONS		4
#define BANKS		UDI_X_PLAT_MAX_REG
#define QUEUE		8		/* requests per bank */
#define PROG_WORDS	16		/* programmed one by one in a trans list */

/* ---- PIO ------------------------------------------------------------------ */

/* words of the control block's scratch space */
#define S_ADDR		0	/* where to write commands and read the status */
#define S_COUNT		1	/* bus words, or pairs */
#define S_DEST		2	/* where the data goes */
#define S_CMD1		3
#define S_CMD2		4
#define S_CMD3		5
#define S_UNLOCK1	6
#define S_UNLOCK2	7
#define S_MASK		8	/* SR_READY or DQ6 of all chips */
#define S_POLLS		9	/* each 10 us */
#define S_CLEAR		10
#define S_READ		11
#define S_STATUS	12	/* out */
#define S_LEFT		13	/* out: words not done, with the busy one */
#define S_PAIR		14	/* address and value, up to six times */
#define S_WORDS		26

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define ALU(op, r, s)	{ UDI_PIO_##op + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* Scratch words. R7 is the address. */
#define LDS(r, w)	IMM(R7, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B4, (r) }
#define STS(w, r)	IMM(R7, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R7, B4, (r) }
#define LDS_NEXT(r)	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }, ADDI(R6, 4)
/* The flash, at the offset in a register */
#define FIN(W, r, at)	{ UDI_PIO_IN_IND + (r), W, (at) }
#define FOUT(W, r, at)	{ UDI_PIO_OUT_IND + (r), W, (at) }
#define PUT(W, w, at)	LDS(R1, w), FOUT(W, R1, at)
/* R3 = 0 if all chips have the bits R2 */
#define READY(W)	FIN(W, R3, R0), ALU(AND, R3, R2), ALU(XOR, R3, R2)
/* R1 = the DQ6 (R3) that differ in two reads, the second of which is R2 */
#define TOGGLES(W) \
	FIN(W, R1, R0), FIN(W, R2, R0), ALU(XOR, R1, R2), ALU(AND, R1, R3)
/* Look at the word at R6 in memory, and pass over it if all bits are set, as
 * programming would do nothing. */
#define MEM_WORD(W, label) \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, W, R3 }, { UDI_PIO_ADD_IMM + R3, W, 1 }, \
	SKIPNZ(R3), BR(label)
/* Wait 10 us, and go back or fall through after S_POLLS (R5) times. */
#define AGAIN(label)	DELAY(10), ADDI(R5, -1), SKIPZ(R5), BR(label)

#define L_READ		1	/* flash to memory */
#define L_WRITE		2	/* a list of command cycles */
#define L_I_BUFFER	3	/* Intel: fill the write buffer and start */
#define L_I_STATUS	4	/* wait, take the status, back to array mode */
#define L_I_WORDS	5	/* program word by word */
#define L_A_WORDS	6	/* AMD: the same */
#define L_A_STATUS	7

/* results */
#define DONE		0
#define BUSY		1	/* and the driver has to come back */
#define GAVE_UP		2

/* W is the width of the data bus, N the same in bytes. */
#define FLASH_LIST(W, N) { \
	LABEL(L_READ), \
	LDS(R0, S_ADDR), LDS(R1, S_COUNT), IMM(R2, 0), \
	{ UDI_PIO_REP_IN_IND, W, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R0, 1, R1) }, \
	ENDI(DONE), \
	\
	LABEL(L_WRITE), \
	LDS(R1, S_COUNT), IMM(R6, S_PAIR * 4), \
	LABEL(20), \
	LDS_NEXT(R0), LDS_NEXT(R2), FOUT(W, R2, R0), \
	ADDI(R1, -1), SKIPZ(R1), BR(20), \
	ENDI(DONE), \
	\
	LABEL(L_I_BUFFER), \
	LDS(R0, S_ADDR), LDS(R2, S_MASK), LDS(R5, S_POLLS), \
	LABEL(30), \
	PUT(W, S_CMD1, R0), READY(W), SKIPNZ(R3), BR(31), \
	AGAIN(30), ENDI(BUSY), \
	LABEL(31), \
	PUT(W, S_CMD2, R0), \
	LDS(R3, S_DEST), LDS(R4, S_COUNT), IMM(R2, 0), \
	{ UDI_PIO_REP_OUT_IND, W, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R3, 1, R4) }, \
	PUT(W, S_CMD3, R0), \
	ENDI(DONE), \
	\
	LABEL(L_I_STATUS), \
	LDS(R0, S_ADDR), LDS(R2, S_MASK), LDS(R5, S_POLLS), \
	LABEL(40), \
	READY(W), SKIPNZ(R3), BR(41), \
	AGAIN(40), ENDI(BUSY), \
	LABEL(41), \
	/* Error bits may come with or after the ready bit. */ \
	PUT(W, S_CMD1, R0), FIN(W, R3, R0), STS(S_STATUS, R3), \
	PUT(W, S_CLEAR, R0), PUT(W, S_READ, R0), \
	ENDI(DONE), \
	\
	LABEL(L_I_WORDS), \
	LDS(R0, S_DEST), LDS(R4, S_COUNT), LDS(R2, S_MASK), IMM(R6, 0), \
	LABEL(50), \
	MEM_WORD(W, 52), \
	PUT(W, S_CMD1, R0), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, W, R1 }, FOUT(W, R1, R0), \
	LDS(R5, S_POLLS), \
	LABEL(51), \
	READY(W), SKIPNZ(R3), BR(52), \
	AGAIN(51), STS(S_LEFT, R4), ENDI(BUSY), \
	LABEL(52), \
	ADDI(R0, N), ADDI(R6, N), ADDI(R4, -1), SKIPZ(R4), BR(50), \
	ENDI(DONE), \
	\
	LABEL(L_A_WORDS), \
	LDS(R0, S_DEST), LDS(R4, S_COUNT), IMM(R6, 0), \
	LABEL(60), \
	MEM_WORD(W, 62), \
	LDS(R3, S_UNLOCK1), PUT(W, S_CMD1, R3), \
	LDS(R3, S_UNLOCK2), PUT(W, S_CMD2, R3), \
	LDS(R3, S_UNLOCK1), PUT(W, S_CMD3, R3), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, W, R1 }, FOUT(W, R1, R0), \
	LDS(R3, S_MASK), LDS(R5, S_POLLS), \
	LABEL(61), \
	TOGGLES(W), SKIPNZ(R1), BR(62), \
	AGAIN(61), STS(S_LEFT, R4), ENDI(BUSY), \
	LABEL(62), \
	ADDI(R0, N), ADDI(R6, N), ADDI(R4, -1), SKIPZ(R4), BR(60), \
	ENDI(DONE), \
	\
	/* DQ5 is one bit below DQ6. A chip may end just as DQ5 is read, so it \
	 * is asked again. */ \
	LABEL(L_A_STATUS), \
	LDS(R0, S_ADDR), LDS(R3, S_MASK), \
	TOGGLES(W), SKIPNZ(R1), BR(71), \
	SHR(R1, 1), ALU(AND, R1, R2), SKIPNZ(R1), BR(70), \
	TOGGLES(W), SKIPNZ(R1), BR(71), STS(S_STATUS, R2), \
	SHR(R1, 1), ALU(AND, R1, R2), SKIPNZ(R1), BR(70), \
	ENDI(GAVE_UP), \
	LABEL(70), \
	ENDI(BUSY), \
	LABEL(71), \
	ENDI(DONE) \
}

static udi_pio_trans_t list_1[] = FLASH_LIST(UDI_PIO_1BYTE, 1);
static udi_pio_trans_t list_2[] = FLASH_LIST(UDI_PIO_2BYTE, 2);
static udi_pio_trans_t list_4[] = FLASH_LIST(UDI_PIO_4BYTE, 4);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

struct rdata;
typedef void step_t(struct rdata *rd);

typedef struct {
	struct rdata	*rd;
	udi_index_t	regset;
	udi_boolean_t	found;
	udi_pio_handle_t regs;
	udi_ubit32_t	window;		/* bytes of the register set */

	/* how the chips are wired */
	udi_ubit8_t	width;		/* of the data bus, in bytes */
	udi_ubit8_t	chips;		/* side by side */
	udi_ubit8_t	step;		/* bytes from one chip word to the next */
	udi_boolean_t	big;		/* the low byte of a chip is the last one */
	udi_boolean_t	byte_mode;	/* a x16 chip on 8 wires, or a x32 on 16 */

	/* what the table says, for all chips together */
	udi_ubit8_t	cmdset;		/* CFI_INTEL_EXT or CFI_AMD */
	udi_ubit32_t	bytes;
	udi_ubit32_t	largest;	/* erase block */
	udi_ubit32_t	buffer;		/* write buffer; 0: none */
	udi_ubit8_t	n_regions;
	struct { udi_ubit32_t blocks, size; } region[REGIONS];
	udi_ubit32_t	prog_polls;
	udi_ubit32_t	prog_ms, erase_ms;	/* time limits */
	udi_ubit32_t	erase_period;		/* ms between two looks */

	/* given up at stuck_at, and not known to be in array mode again */
	udi_boolean_t	stuck;
	udi_ubit32_t	stuck_at;

	/* the child channel */
	udi_boolean_t	bound;
	udi_x_blk_info_cb_t *unbind_cb;
	udi_x_blk_event_cb_t *event_cb;
	udi_x_blk_io_cb_t *q[QUEUE];
	udi_ubit32_t	q_head, q_n;
} bank_t;

typedef struct {
	struct rdata	*rd;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct rdata {
	udi_init_context_t init;
	udi_channel_event_cb_t *bound_cb;
	udi_cb_t	*bus_gcb;	/* also for what the bind allocates */
	udi_cb_t	*gcb;		/* for the steps */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	*mem;		/* CHUNK bytes for trans lists */
	bank_t		*bank[BANKS];
	udi_ubit32_t	n_banks;
	udi_ubit32_t	enum_pos;
	udi_ubit32_t	attr;
	char		attr_name[UDI_MAX_ATTR_NAMELEN];

	/* the chain of steps */
	step_t		*next;
	udi_boolean_t	in_run, again;
	udi_ubit16_t	result;		/* of the last trans list */

	/* probing */
	udi_ubit8_t	p_scale;	/* 1, 2 or 4 bus words per chip word */

	/* the request */
	bank_t		*b;
	udi_ubit32_t	last_bank;
	udi_x_blk_io_cb_t *io;
	udi_ubit32_t	start, pos, end;	/* bytes; up to pos it is done */
	udi_ubit32_t	detail;
	udi_buf_t	*nbuf;		/* what a READ has collected */
	udi_ubit32_t	n;		/* bytes of the step under way */

	/* the erase block being changed */
	udi_ubit32_t	s_base, s_size, s_end;	/* s_end: of the request in it */
	udi_ubit32_t	c, c_from, c_to;	/* chunks */
	udi_boolean_t	differs, must_erase, tried;
	udi_ubit32_t	p, p_end;		/* to be programmed in chunk c */
	udi_ubit8_t	*copy[CHUNKS];	/* what the block shall contain */

	/* a wait for the chips */
	udi_timestamp_t	since;
	udi_ubit32_t	limit_ms, period_ms;
	step_t		*retry, *ready;
} rdata_t;

/* ---- steps -------------------------------------------------------------------- */

/* A callback may come before the call that asked for it has returned. So this
 * is a loop and not a recursion. */
static void
run(rdata_t *rd)
{
	if (rd->in_run) {
		rd->again = TRUE;
		return;
	}
	rd->in_run = TRUE;
	do {
		rd->again = FALSE;
		(*rd->next)(rd);
	} while (rd->again);
	rd->in_run = FALSE;
}

static void
then(rdata_t *rd, step_t *next)
{
	rd->next = next;
	run(rd);
}

static void fail_bus(rdata_t *rd);

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->result = result;
	if (st != UDI_OK) {
		/* rd->mem still has something older. */
		rd->result = GAVE_UP;
		if (rd->io != NULL)
			rd->next = fail_bus;
		else
			udi_memset(rd->mem, 0, CHUNK);	/* no flash */
	}
	run(rd);
}

static void
pio(rdata_t *rd, udi_index_t label, step_t *next)
{
	rd->next = next;
	udi_pio_trans(pio_done, rd->gcb, rd->b->regs, label, NULL, rd->mem);
}

static void
timer_done(udi_cb_t *gcb)
{
	run(gcb->context);
}

static void
pause_ms(rdata_t *rd, udi_ubit32_t ms, step_t *next)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;		/* below 1 s */
	rd->next = next;
	udi_timer_start(timer_done, rd->gcb, t);
}

/* ---- the bus ------------------------------------------------------------------------ */

/*
 * The registers are mapped as little-endian: the lowest byte of a bus word is
 * the one at the lowest address, whatever the CPU and the wiring are. Data is
 * a string of bytes. Commands go to the low byte of each chip.
 */
static void
to_bytes(udi_ubit8_t *mem, udi_ubit32_t n, udi_ubit8_t width)
{
	udi_ubit32_t i, v;

	if (width == 2) {
		for (i = 0; i < n; i += 2) {
			v = *(udi_ubit16_t *)(void *)(mem + i);
			mem[i] = (udi_ubit8_t)v;
			mem[i + 1] = (udi_ubit8_t)(v >> 8);
		}
	} else if (width == 4) {
		for (i = 0; i < n; i += 4) {
			v = *(udi_ubit32_t *)(void *)(mem + i);
			mem[i] = (udi_ubit8_t)v;
			mem[i + 1] = (udi_ubit8_t)(v >> 8);
			mem[i + 2] = (udi_ubit8_t)(v >> 16);
			mem[i + 3] = (udi_ubit8_t)(v >> 24);
		}
	}
}

static void
to_words(udi_ubit8_t *mem, const udi_ubit8_t *from, udi_ubit32_t n, udi_ubit8_t width)
{
	udi_ubit32_t i;

	if (width == 1)
		udi_memcpy(mem, from, n);
	else if (width == 2)
		for (i = 0; i < n; i += 2)
			*(udi_ubit16_t *)(void *)(mem + i) =
				(udi_ubit16_t)(from[i] | from[i + 1] << 8);
	else
		for (i = 0; i < n; i += 4)
			*(udi_ubit32_t *)(void *)(mem + i) =
				from[i] | (udi_ubit32_t)from[i + 1] << 8 |
				(udi_ubit32_t)from[i + 2] << 16 |
				(udi_ubit32_t)from[i + 3] << 24;
}

/* The same value for each chip, as a bus word. */
static udi_ubit32_t
each(const bank_t *b, udi_ubit32_t value)
{
	udi_ubit32_t v = 0, i, chip = b->width / b->chips;

	if (b->big && chip == 2)
		value = (value & 0xFF) << 8 | value >> 8;
	else if (b->big && chip == 4)
		value = (value & 0xFF) << 24 | (value & 0xFF00) << 8 |
			(value >> 8 & 0xFF00) | value >> 24;
	for (i = 0; i < b->chips; i++)
		v |= value << (8 * chip * i);
	return v;
}

/* The status bits that any chip has set. */
static udi_ubit32_t
any(const bank_t *b, udi_ubit32_t word)
{
	udi_ubit32_t v = 0, i, chip = b->width / b->chips;

	for (i = b->big ? chip - 1 : 0; i < b->width; i += chip)
		v |= word >> (8 * i) & 0xFF;
	return v;
}

static void
command(rdata_t *rd, udi_ubit32_t addr, udi_ubit32_t value)
{
	udi_ubit32_t *s = rd->gcb->scratch;

	s[S_PAIR + 2 * s[S_COUNT]] = addr;
	s[S_PAIR + 2 * s[S_COUNT] + 1] = value;
	s[S_COUNT]++;
}

/* Read n bytes at addr into mem. Whoever comes next calls to_bytes(). */
static void
read_flash(rdata_t *rd, udi_ubit32_t addr, udi_ubit32_t n, step_t *next)
{
	udi_ubit32_t *s = rd->gcb->scratch;

	rd->n = n;
	s[S_ADDR] = addr;
	s[S_COUNT] = n / rd->b->width;
	pio(rd, L_READ, next);
}

/* Array mode, from any state. */
static void
reset_flash(rdata_t *rd, udi_ubit32_t addr, step_t *next)
{
	bank_t *b = rd->b;
	udi_ubit32_t *s = rd->gcb->scratch;

	s[S_COUNT] = 0;
	if (b->cmdset == CFI_AMD) {
		command(rd, addr, each(b, AMD_RESET));
	} else if (b->cmdset == CFI_INTEL_EXT) {
		command(rd, addr, each(b, INTEL_CLEAR));
		command(rd, addr, each(b, INTEL_READ));
	} else {			/* not known yet */
		command(rd, addr, AMD_RESET * 0x01010101UL);
		command(rd, addr, INTEL_READ * 0x01010101UL);
	}
	pio(rd, L_WRITE, next);
}

/* ---- waiting for the chips ------------------------------------------------------------- */

static void finish(rdata_t *rd, udi_status_t st);

static void
fail_medium(rdata_t *rd)
{
	finish(rd, UDI_X_BLK_STAT_MEDIUM);
}

static void
fail_timeout(rdata_t *rd)
{
	udi_debug_printf("udi_cfiflash: bank %u is busy for too long at %08x\n",
			 (unsigned)rd->b->regset, (unsigned)rd->s_base);
	finish(rd, UDI_STAT_TIMEOUT);
}

/* The chips may show their status for the data from now on. The next request
 * looks. */
static void
set_stuck(rdata_t *rd)
{
	if (!rd->b->stuck)
		rd->b->stuck_at = rd->pos;	/* in the erase block being changed */
	rd->b->stuck = TRUE;
}

static void
fail_bus(rdata_t *rd)
{
	set_stuck(rd);
	finish(rd, UDI_STAT_HW_PROBLEM);
}

static void
fail_locked(rdata_t *rd)
{
	finish(rd, UDI_X_BLK_STAT_READ_ONLY);
}

/* The last list has found the chips busy. Come back later. */
static void
come_back(rdata_t *rd, step_t *retry)
{
	bank_t *b = rd->b;
	udi_time_t t;

	t = udi_time_since(rd->since);
	if (t.seconds * 1000 + t.nanoseconds / 1000000 > rd->limit_ms) {
		/* Busy chips ignore this. */
		set_stuck(rd);
		((udi_ubit32_t *)rd->gcb->scratch)[S_COUNT] = 0;
		command(rd, rd->s_base,
			each(b, b->cmdset == CFI_AMD ? AMD_RESET : INTEL_READ));
		pio(rd, L_WRITE, fail_timeout);
		return;
	}
	pause_ms(rd, rd->period_ms, retry);
}

static void
status_read(rdata_t *rd)
{
	udi_ubit32_t *s = rd->gcb->scratch, sr;

	if (rd->result == BUSY) {
		come_back(rd, rd->retry);
	} else if (rd->b->cmdset == CFI_AMD) {
		if (rd->result == DONE) {
			then(rd, rd->ready);
			return;
		}
		rd->detail = any(rd->b, s[S_STATUS]);
		reset_flash(rd, rd->s_base, fail_medium);
	} else {
		sr = any(rd->b, s[S_STATUS]);
		if (rd->result == DONE && (sr & SR_ERRORS) == 0) {
			then(rd, rd->ready);
			return;
		}
		rd->detail = sr;
		then(rd, sr & (SR_LOCKED | SR_VPP) ? fail_locked : fail_medium);
	}
}

/* At S_ADDR, up to S_POLLS times. */
static void
ask_status(rdata_t *rd, step_t *next)
{
	bank_t *b = rd->b;
	udi_ubit32_t *s = rd->gcb->scratch;

	if (b->cmdset == CFI_AMD) {
		s[S_MASK] = each(b, DQ6);
		pio(rd, L_A_STATUS, next);
		return;
	}
	s[S_MASK] = each(b, SR_READY);
	s[S_CMD1] = each(b, INTEL_STATUS);
	s[S_CLEAR] = each(b, INTEL_CLEAR);
	s[S_READ] = each(b, INTEL_READ);
	pio(rd, L_I_STATUS, next);
}

static void
read_status(rdata_t *rd)
{
	ask_status(rd, status_read);
}

/* Wait until the chips at addr are ready, and check how it went. */
static void
wait_ready(rdata_t *rd, udi_ubit32_t addr, udi_ubit32_t polls, step_t *ready)
{
	udi_ubit32_t *s = rd->gcb->scratch;

	s[S_ADDR] = addr;
	s[S_POLLS] = polls;
	rd->retry = read_status;
	rd->ready = ready;
	read_status(rd);
}

static void
start_clock(rdata_t *rd, udi_ubit32_t limit_ms, udi_ubit32_t period_ms)
{
	rd->since = udi_time_current();
	rd->limit_ms = limit_ms;
	rd->period_ms = period_ms;
}

/* ---- erasing ------------------------------------------------------------------------------ */

static void
unlock(rdata_t *rd, udi_ubit32_t *first, udi_ubit32_t *second)
{
	const bank_t *b = rd->b;

	if (b->byte_mode) {
		*first = (udi_ubit32_t)AMD_ADDR1_X8 * b->width;
		*second = (udi_ubit32_t)AMD_ADDR2_X8 * b->width;
	} else {
		*first = (udi_ubit32_t)AMD_ADDR1 * b->step;
		*second = (udi_ubit32_t)AMD_ADDR2 * b->step;
	}
}

static void
erase_started(rdata_t *rd)
{
	start_clock(rd, rd->b->erase_ms, rd->b->erase_period);
	wait_ready(rd, rd->s_base, 1, rd->ready);
}

/* Erase the block at s_base, and go on with `ready'. */
static void
erase(rdata_t *rd, step_t *ready)
{
	bank_t *b = rd->b;
	udi_ubit32_t *s = rd->gcb->scratch;
	udi_ubit32_t a1, a2;

	s[S_COUNT] = 0;
	if (b->cmdset == CFI_AMD) {
		unlock(rd, &a1, &a2);
		command(rd, a1, each(b, AMD_UNLOCK1));
		command(rd, a2, each(b, AMD_UNLOCK2));
		command(rd, a1, each(b, AMD_ERASE));
		command(rd, a1, each(b, AMD_UNLOCK1));
		command(rd, a2, each(b, AMD_UNLOCK2));
		command(rd, rd->s_base, each(b, AMD_ERASE_BLOCK));
	} else {
		command(rd, rd->s_base, each(b, INTEL_ERASE));
		command(rd, rd->s_base, each(b, INTEL_CONFIRM));
	}
	rd->ready = ready;
	pio(rd, L_WRITE, erase_started);
}

/* ---- programming --------------------------------------------------------------------------- */

static udi_ubit32_t
chunk_size(const rdata_t *rd)
{
	return rd->s_size < CHUNK ? rd->s_size : CHUNK;
}

static void prog_chunk(rdata_t *rd);
static void prog_read(rdata_t *rd);
static void prog_piece(rdata_t *rd);

static void
piece_done(rdata_t *rd)
{
	rd->p += rd->n;
	then(rd, prog_piece);
}

static void
buffer_sent(rdata_t *rd)
{
	udi_ubit32_t *s = rd->gcb->scratch;

	if (rd->result == BUSY) {		/* it has no buffer free */
		come_back(rd, prog_piece);
		return;
	}
	wait_ready(rd, s[S_ADDR], rd->b->prog_polls, piece_done);
}

static void
words_sent(rdata_t *rd)
{
	udi_ubit32_t *s = rd->gcb->scratch, w = rd->b->width;

	if (rd->result == BUSY)		/* the rest was not sent */
		rd->n -= (s[S_LEFT] - 1) * w;
	else if (rd->b->cmdset == CFI_AMD) {
		then(rd, piece_done);
		return;
	}
	wait_ready(rd, s[S_DEST] + rd->n - w, rd->b->prog_polls, piece_done);
}

/* Program p to p_end of chunk c, as much as goes at once. */
static void
prog_piece(rdata_t *rd)
{
	bank_t *b = rd->b;
	udi_ubit32_t *s = rd->gcb->scratch;
	udi_ubit32_t addr = rd->s_base + rd->c * CHUNK + rd->p;
	udi_ubit32_t n = rd->p_end - rd->p, most;

	if (n == 0) {
		then(rd, prog_read);		/* look at the result */
		return;
	}
	/* A write buffer covers an aligned range. */
	most = b->buffer != 0 ? b->buffer - addr % b->buffer :
	       (udi_ubit32_t)PROG_WORDS * b->width;
	if (n > most)
		n = most;
	if (rd->result != BUSY)			/* else it is a retry */
		start_clock(rd, b->prog_ms, 1);
	rd->n = n;
	to_words(rd->mem, rd->copy[rd->c] + rd->p, n, b->width);
	s[S_DEST] = addr;
	s[S_COUNT] = n / b->width;
	s[S_POLLS] = b->prog_polls;
	if (b->cmdset == CFI_AMD) {
		unlock(rd, &s[S_UNLOCK1], &s[S_UNLOCK2]);
		s[S_CMD1] = each(b, AMD_UNLOCK1);
		s[S_CMD2] = each(b, AMD_UNLOCK2);
		s[S_CMD3] = each(b, AMD_PROGRAM);
		s[S_MASK] = each(b, DQ6);
		pio(rd, L_A_WORDS, words_sent);
		return;
	}
	s[S_MASK] = each(b, SR_READY);
	if (b->buffer != 0) {
		s[S_ADDR] = addr;
		s[S_CMD1] = each(b, INTEL_BUFFER);
		s[S_CMD2] = each(b, s[S_COUNT] - 1);
		s[S_CMD3] = each(b, INTEL_CONFIRM);
		pio(rd, L_I_BUFFER, buffer_sent);
	} else {
		s[S_CMD1] = each(b, INTEL_PROGRAM);
		pio(rd, L_I_WORDS, words_sent);
	}
}

/* Compare chunk c of the flash with the copy, and program what differs. The
 * second time nothing may differ. */
static void
prog_compare(rdata_t *rd)
{
	const udi_ubit8_t *copy = rd->copy[rd->c];
	udi_ubit32_t w = rd->b->width, i, from = rd->n, to = 0;
	udi_boolean_t possible = TRUE;

	to_bytes(rd->mem, rd->n, rd->b->width);
	for (i = 0; i < rd->n; i++) {
		if (rd->mem[i] == copy[i])
			continue;
		if (from == rd->n)
			from = i;
		to = i + 1;
		if (copy[i] & ~rd->mem[i])
			possible = FALSE;
	}
	if (to == 0) {
		rd->c++;
		then(rd, prog_chunk);
		return;
	}
	if (rd->tried || !possible) {
		udi_debug_printf("udi_cfiflash: bank %u: %02x instead of %02x at %08x\n",
				 (unsigned)rd->b->regset, rd->mem[from], copy[from],
				 (unsigned)(rd->s_base + rd->c * CHUNK + from));
		finish(rd, UDI_X_BLK_STAT_MEDIUM);
		return;
	}
	rd->tried = TRUE;
	rd->p = from & ~(w - 1);
	rd->p_end = (to + w - 1) & ~(w - 1);
	rd->result = DONE;
	then(rd, prog_piece);
}

static void
prog_read(rdata_t *rd)
{
	read_flash(rd, rd->s_base + rd->c * CHUNK, chunk_size(rd), prog_compare);
}

static void write_next(rdata_t *rd);

/* Chunks c to c_to of the block shall become as the copy. */
static void
prog_chunk(rdata_t *rd)
{
	if (rd->c == rd->c_to) {
		rd->pos = rd->s_end;
		then(rd, write_next);
		return;
	}
	rd->tried = FALSE;
	prog_read(rd);
}

/* ---- requests ----------------------------------------------------------------------------------- */

static void next_request(rdata_t *rd);

static void
try_unbind(bank_t *b)
{
	udi_x_blk_info_cb_t *cb = b->unbind_cb;

	if (cb == NULL || b->q_n != 0 || (b->rd->io != NULL && b->rd->b == b))
		return;
	b->unbind_cb = NULL;
	b->bound = FALSE;
	udi_cb_free(UDI_GCB(b->event_cb));
	b->event_cb = NULL;
	udi_x_blk_unbind_ack(cb);
}

static void
answer(udi_x_blk_io_cb_t *io, udi_status_t st)
{
	io->done = 0;
	io->detail = 0;
	udi_x_blk_io_ack(io, st);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_x_blk_io_cb_t *io = rd->io;
	bank_t *b = rd->b;

	rd->io = NULL;
	if (io->op == UDI_X_BLK_OP_READ) {
		if (st != UDI_OK) {
			if (rd->nbuf != NULL)
				udi_buf_free(rd->nbuf);
			rd->nbuf = NULL;
			rd->pos = rd->start;
		}
		if (io->data_buf != NULL)
			udi_buf_free(io->data_buf);
		io->data_buf = rd->nbuf;
		rd->nbuf = NULL;
	}
	io->done = (rd->pos - rd->start) / BLOCK;
	io->detail = rd->detail;
	udi_x_blk_io_ack(io, st);
	try_unbind(b);
	then(rd, next_request);
}

/* Has the request ended, or must it? An erase block is always finished. */
static udi_boolean_t
over(rdata_t *rd)
{
	if (rd->pos == rd->end)
		finish(rd, UDI_OK);
	else if (rd->b->unbind_cb != NULL)
		finish(rd, UDI_STAT_TERMINATED);
	else
		return FALSE;
	return TRUE;
}

/* The erase block with byte pos */
static void
find_sector(rdata_t *rd)
{
	const bank_t *b = rd->b;
	udi_ubit32_t base = 0, i;

	for (i = 0; i + 1U < b->n_regions &&
	     rd->pos - base >= b->region[i].blocks * b->region[i].size; i++)
		base += b->region[i].blocks * b->region[i].size;
	rd->s_size = b->region[i].size;
	rd->s_base = base + (rd->pos - base) / rd->s_size * rd->s_size;
	rd->s_end = rd->s_base + rd->s_size;
	if (rd->end < rd->s_end)
		rd->s_end = rd->end;
}

/* READ */

static void read_next(rdata_t *rd);

static void
read_copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	rdata_t *rd = gcb->context;

	rd->nbuf = new_buf;
	rd->pos += rd->n;
	then(rd, read_next);
}

static void
read_got(rdata_t *rd)
{
	to_bytes(rd->mem, rd->n, rd->b->width);
	udi_buf_write(read_copied, rd->gcb, rd->mem, rd->n, rd->nbuf,
		      rd->pos - rd->start, 0, rd->path);
}

static void
read_next(rdata_t *rd)
{
	udi_ubit32_t n = rd->end - rd->pos;

	if (!over(rd))
		read_flash(rd, rd->pos, n < CHUNK ? n : CHUNK, read_got);
}

/* WRITE and WRITE_ZEROES, by erase blocks */

static void load_next(rdata_t *rd);

static void
load_got(rdata_t *rd)
{
	to_bytes(rd->mem, rd->n, rd->b->width);
	udi_memcpy(rd->copy[rd->c], rd->mem, rd->n);
	rd->c++;
	then(rd, load_next);
}

static void
erased(rdata_t *rd)
{
	rd->c = 0;
	rd->c_to = rd->s_size / chunk_size(rd);
	then(rd, prog_chunk);
}

/* The rest of the block has to be kept. */
static void
load_next(rdata_t *rd)
{
	if (rd->c == rd->c_from)
		rd->c = rd->c_to;
	if (rd->c * CHUNK >= rd->s_size) {
		erase(rd, erased);
		return;
	}
	read_flash(rd, rd->s_base + rd->c * CHUNK, chunk_size(rd), load_got);
}

static void scan_next(rdata_t *rd);

static void
scan_got(rdata_t *rd)
{
	udi_ubit8_t *copy = rd->copy[rd->c];
	udi_ubit32_t at = rd->s_base + rd->c * CHUNK;
	udi_ubit32_t from = rd->pos > at ? rd->pos - at : 0;
	udi_ubit32_t to = rd->s_end - at < rd->n ? rd->s_end - at : rd->n;
	udi_ubit32_t i;

	to_bytes(rd->mem, rd->n, rd->b->width);
	udi_memcpy(copy, rd->mem, rd->n);
	if (rd->io->op == UDI_X_BLK_OP_WRITE)
		udi_buf_read(rd->io->data_buf, at + from - rd->start, to - from,
			     copy + from);
	else
		udi_memset(copy + from, 0, to - from);
	for (i = from; i < to; i++) {
		if (copy[i] != rd->mem[i])
			rd->differs = TRUE;
		if (copy[i] & ~rd->mem[i])
			rd->must_erase = TRUE;
	}
	rd->c++;
	then(rd, scan_next);
}

/* Compare what is there with what shall be. */
static void
scan_next(rdata_t *rd)
{
	if (rd->c < rd->c_to) {
		read_flash(rd, rd->s_base + rd->c * CHUNK, chunk_size(rd), scan_got);
	} else if (!rd->differs) {
		rd->pos = rd->s_end;
		then(rd, write_next);
	} else if (rd->must_erase) {
		rd->c = 0;
		then(rd, load_next);
	} else {
		rd->c = rd->c_from;
		then(rd, prog_chunk);
	}
}

static void
write_next(rdata_t *rd)
{
	if (over(rd))
		return;
	find_sector(rd);
	rd->differs = rd->must_erase = FALSE;
	rd->c = rd->c_from = (rd->pos - rd->s_base) / CHUNK;
	rd->c_to = (rd->s_end - rd->s_base + CHUNK - 1) / CHUNK;
	then(rd, scan_next);
}

/* DISCARD erases the blocks that are in the range as a whole. */

static void discard_next(rdata_t *rd);
static void blank_next(rdata_t *rd);

static void
blank_again(rdata_t *rd)
{
	rd->c = 0;
	then(rd, blank_next);
}

static void
blank_got(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->n && rd->mem[i] == 0xFF; i++)
		;
	if (i == rd->n) {
		rd->c++;
		then(rd, blank_next);
	} else if (rd->tried) {
		finish(rd, UDI_X_BLK_STAT_MEDIUM);
	} else {
		rd->tried = TRUE;
		erase(rd, blank_again);
	}
}

static void
blank_next(rdata_t *rd)
{
	if (rd->c * CHUNK < rd->s_size) {
		read_flash(rd, rd->s_base + rd->c * CHUNK, chunk_size(rd), blank_got);
		return;
	}
	rd->pos = rd->s_end;
	then(rd, discard_next);
}

static void
discard_next(rdata_t *rd)
{
	if (over(rd))
		return;
	find_sector(rd);
	if (rd->s_base != rd->pos || rd->s_end - rd->s_base != rd->s_size) {
		rd->pos = rd->s_end;
		then(rd, discard_next);
		return;
	}
	rd->tried = FALSE;
	rd->c = 0;
	then(rd, blank_next);
}

static void
start_request(rdata_t *rd)
{
	switch (rd->io->op) {
	case UDI_X_BLK_OP_READ:
		then(rd, read_next);
		return;
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		then(rd, write_next);
		return;
	case UDI_X_BLK_OP_DISCARD:
		then(rd, discard_next);
		return;
	default:			/* FLUSH: nothing is held back */
		finish(rd, UDI_OK);
		return;
	}
}

/* The chips were given up. Are they ready now? What became of the old command
 * does not matter: its request has failed. */
static void
stuck_looked(rdata_t *rd)
{
	if (rd->result == BUSY) {
		finish(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->b->stuck = FALSE;
	if (rd->result == DONE)
		then(rd, start_request);
	else
		reset_flash(rd, rd->b->stuck_at, start_request);
}

static void
stuck_ask(rdata_t *rd)
{
	udi_ubit32_t *s = rd->gcb->scratch;

	s[S_ADDR] = rd->b->stuck_at;
	s[S_POLLS] = 1;
	ask_status(rd, stuck_looked);
}

static void
stuck_look(rdata_t *rd)
{
	bank_t *b = rd->b;

	if (b->cmdset == CFI_AMD) {
		then(rd, stuck_ask);	/* shows it unasked while busy */
		return;
	}
	((udi_ubit32_t *)rd->gcb->scratch)[S_COUNT] = 0;
	command(rd, b->stuck_at, each(b, INTEL_STATUS));
	pio(rd, L_WRITE, stuck_ask);
}

static void
next_request(rdata_t *rd)
{
	udi_x_blk_io_cb_t *io;
	bank_t *b = NULL;
	udi_ubit32_t i;

	if (rd->io != NULL)
		return;
	for (i = 1; i <= rd->n_banks; i++) {
		b = rd->bank[(rd->last_bank + i) % rd->n_banks];
		if (b->q_n != 0)
			break;
	}
	if (i > rd->n_banks)
		return;
	rd->last_bank = (rd->last_bank + i) % rd->n_banks;
	io = b->q[b->q_head];
	b->q_head = (b->q_head + 1) % QUEUE;
	b->q_n--;
	rd->b = b;
	rd->io = io;
	rd->detail = 0;
	rd->start = rd->pos = io->lba_lo * BLOCK;
	rd->end = rd->start + io->count * BLOCK;
	then(rd, b->stuck && io->op != UDI_X_BLK_OP_FLUSH ?
	     stuck_look : start_request);
}

/* ---- udi_x_blk provider ---------------------------------------------------------------------------- */

static bank_t *
bank_of(udi_cb_t *gcb)
{
	chan_t *ch = gcb->context;

	return ch->rd->bank[ch->child_ID];
}

static udi_ubit8_t
log_2(udi_ubit32_t v)
{
	udi_ubit8_t n = 0;

	while (v >>= 1)
		n++;
	return n;
}

static void
fill_info(const bank_t *b, udi_x_blk_info_cb_t *cb)
{
	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->flags = UDI_X_BLK_F_FUA | UDI_X_BLK_F_DISCARD | UDI_X_BLK_F_WRITE_ZEROES;
	cb->block_size = BLOCK;
	cb->blocks_lo = b->bytes / BLOCK;
	cb->blocks_hi = 0;
	cb->media_gen = 1;
	cb->max_transfer = UDI_X_BLK_MAX_XFER_BYTES / BLOCK;
	cb->opt_transfer = b->largest / BLOCK;
	cb->max_discard = b->bytes / BLOCK;
	cb->discard_gran = b->largest / BLOCK;
	cb->align_offset = 0;
	cb->phys_shift = log_2(b->largest / BLOCK);
	cb->reserved = 0;
	udi_memset(cb->ident, 0, sizeof cb->ident);
	udi_snprintf((char *)cb->ident, sizeof cb->ident, "CFI flash %u",
		     (unsigned)b->regset);
}

static void
blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);
	bank_t *b = bank_of(gcb);

	new_cb->context = gcb->context;
	b->event_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	fill_info(b, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	bank_t *b = bank_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_BLK_VERSION || b->bound) {
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, b->bound ? UDI_STAT_CANNOT_BIND :
				   UDI_STAT_ATTR_MISMATCH);
		return;
	}
	b->bound = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	bank_t *b = bank_of(UDI_GCB(cb));
	udi_x_blk_io_cb_t *io;

	b->unbind_cb = cb;		/* over() ends the one under way */
	while (b->q_n != 0) {
		io = b->q[b->q_head];
		b->q_head = (b->q_head + 1) % QUEUE;
		b->q_n--;
		answer(io, UDI_STAT_TERMINATED);
	}
	try_unbind(b);
}

static void
blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(bank_of(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static udi_status_t
check_request(const bank_t *b, const udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t blocks = b->bytes / BLOCK;
	udi_ubit8_t flags = 0;

	switch (io->op) {
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		flags = UDI_X_BLK_IO_FUA;
		break;
	case UDI_X_BLK_OP_READ:
	case UDI_X_BLK_OP_FLUSH:
	case UDI_X_BLK_OP_DISCARD:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (io->flags & ~flags)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->media_gen > 1)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return io->lba_lo | io->lba_hi | io->count ?
		       UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
	if (io->count == 0 || io->lba_hi != 0 || io->lba_lo >= blocks ||
	    io->count > blocks - io->lba_lo)
		return UDI_X_BLK_STAT_RANGE;
	if ((io->op == UDI_X_BLK_OP_READ || io->op == UDI_X_BLK_OP_WRITE) &&
	    io->count > UDI_X_BLK_MAX_XFER_BYTES / BLOCK)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL ||
	     io->data_buf->buf_size != (udi_size_t)io->count * BLOCK))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
blk_io_req(udi_x_blk_io_cb_t *io)
{
	bank_t *b = bank_of(UDI_GCB(io));
	rdata_t *rd = b->rd;
	udi_status_t st;

	if (b->unbind_cb != NULL)
		st = UDI_STAT_TERMINATED;
	else if (b->q_n + (rd->io != NULL && rd->b == b) >= QUEUE)
		st = UDI_STAT_BUSY;
	else
		st = check_request(b, io);
	if (st != UDI_OK) {
		answer(io, st);
		return;
	}
	b->q[(b->q_head + b->q_n) % QUEUE] = io;
	b->q_n++;
	if (rd->io == NULL)
		then(rd, next_request);
}

/* No event is ever sent: the medium stays. */
static void
blk_event_res(udi_x_blk_event_cb_t *cb)
{
	bank_of(UDI_GCB(cb))->event_cb = cb;
}

/* ---- probing ------------------------------------------------------------------------------------------- */

static void probe_bank(rdata_t *rd);
static void probe_next(rdata_t *rd);

/*
 * Does mem, read from the address of "QRY", have it? The bytes tell how many
 * chips share the bus and at which end their low bytes are.
 */
static udi_boolean_t
match(bank_t *b, const udi_ubit8_t *mem, udi_ubit32_t scale)
{
	static const udi_ubit8_t qry[3] = { 'Q', 'R', 'Y' };
	udi_ubit32_t step = b->width * scale, chip, k, i, lane;
	int big;

	for (chip = 1; chip <= b->width; chip <<= 1)
		for (big = 0; big <= (chip > 1); big++) {
			/* a chip's own word: 1, 2 or 4 bytes */
			if (scale * chip > 4)
				continue;
			lane = big ? chip - 1 : 0;
			for (k = 0; k < 3; k++) {
				for (i = 0; i < b->width; i++)
					if (mem[k * step + i] !=
					    (i % chip == lane ? qry[k] : 0))
						break;
				if (i != b->width)
					break;
			}
			if (k != 3)
				continue;
			b->chips = (udi_ubit8_t)(b->width / chip);
			b->step = (udi_ubit8_t)step;
			b->big = (udi_boolean_t)big;
			b->byte_mode = scale > 1;
			return TRUE;
		}
	return FALSE;
}

static udi_ubit32_t
clamp(udi_ubit32_t v, udi_ubit32_t least, udi_ubit32_t most)
{
	return v < least ? least : v > most ? most : v;
}

/* 2^typical * 2^more, and no more than 2^24 */
static udi_ubit32_t
power(udi_ubit32_t typical, udi_ubit32_t more)
{
	return 1UL << (typical > 24 || more > 24 || typical + more > 24 ? 24 :
		       typical + more);
}

/* Fill in what the table says. Nothing in it is trusted. The reason if this
 * driver cannot use the chips. */
static const char *
read_table(bank_t *b, const udi_ubit8_t *t)
{
	udi_ubit32_t set = t[CFI_CMDSET] | (udi_ubit32_t)t[CFI_CMDSET + 1] << 8;
	udi_ubit32_t pri = t[CFI_PRI] | (udi_ubit32_t)t[CFI_PRI + 1] << 8;
	udi_ubit32_t chip = b->width / b->chips;
	udi_ubit32_t i, k, blocks, size, total = 0, most, n;

	if (set == CFI_INTEL_EXT || set == CFI_INTEL_STD)
		b->cmdset = CFI_INTEL_EXT;
	else if (set == CFI_AMD)
		b->cmdset = CFI_AMD;
	else
		return "unknown command set";
	if (t[CFI_REGIONS] == 0 || t[CFI_REGIONS] > REGIONS)
		return "unusual erase regions";
	b->n_regions = t[CFI_REGIONS];
	b->largest = 0;
	for (i = 0; i < b->n_regions; i++) {
		k = i;
		/* Chips with the small blocks on top list them first as well. */
		if (set == CFI_AMD && pri + AMD_PRI_BOOT < CFI_TABLE &&
		    t[pri] == 'P' && t[pri + 1] == 'R' && t[pri + 2] == 'I' &&
		    (t[pri + AMD_PRI_MAJOR] > '1' || t[pri + AMD_PRI_MINOR] >= '1') &&
		    t[pri + AMD_PRI_BOOT] == AMD_BOOT_TOP)
			k = b->n_regions - 1U - i;
		k = CFI_REGION(k);
		blocks = 1 + (t[k] | (udi_ubit32_t)t[k + 1] << 8);
		size = ((udi_ubit32_t)t[k + 2] << 8 | (udi_ubit32_t)t[k + 3] << 16) *
		       b->chips;
		if (size < BLOCK || size > SECTOR_MAX || (size & (size - 1)) != 0)
			return "unusual erase blocks";
		if (total % size != 0 || blocks > (0x80000000UL - total) / size)
			return "erase regions out of order";
		total += blocks * size;
		b->region[i].blocks = blocks;
		b->region[i].size = size;
		if (size > b->largest)
			b->largest = size;
	}
	/* The size is a power of 2, which a part of a chip may not be. */
	if (total > b->window ||
	    (total != b->window &&
	     (t[CFI_SIZE] > 31 || total / b->chips != 1UL << t[CFI_SIZE])))
		return "a size that does not fit";
	b->bytes = total;

	b->buffer = 0;
	most = 0;
	if (b->cmdset == CFI_INTEL_EXT && t[CFI_BUF + 1] == 0 && t[CFI_BUF] < 16) {
		b->buffer = (1UL << t[CFI_BUF]) * b->chips;
		most = CHUNK;
		/* The count of words is one word of the chip itself. */
		if (chip == 1 && most > 256UL * b->width)
			most = 256UL * b->width;
	}
	if (b->buffer <= b->width)
		b->buffer = 0;
	else if (b->buffer > most)
		b->buffer = most;
	n = b->buffer != 0 ? 1 : 0;
	b->prog_polls = clamp(power(t[CFI_T_WORD + n], 1) / 10, 4, 50);
	b->prog_ms = clamp(power(t[CFI_T_WORD + n], t[CFI_X_WORD + n]) / 1000, 100, 2000);
	b->erase_period = clamp(power(t[CFI_T_ERASE], 0) / 8, 1, 100);
	b->erase_ms = clamp(power(t[CFI_T_ERASE], t[CFI_X_ERASE]), 5000, 30000);
	return NULL;
}

static void
bind_done(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (st != UDI_OK)
		udi_debug_printf("udi_cfiflash: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_done(rd, NULL, UDI_OK);
}

static void
got_copy(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->copy[rd->c++] = mem;
	run(rd);
}

/* Memory for the largest erase block of any bank, in pieces. */
static void
alloc_copy(rdata_t *rd)
{
	udi_ubit32_t i, largest = 0;

	for (i = 0; i < rd->n_banks; i++)
		if (rd->bank[i]->largest > largest)
			largest = rd->bank[i]->largest;
	if (rd->c * CHUNK < largest)
		udi_mem_alloc(got_copy, rd->bus_gcb, CHUNK, UDI_MEM_NOZERO);
	else
		udi_buf_path_alloc(got_path, rd->bus_gcb);
}

/* All register sets have been looked at. Keep those with flash. */
static void
probed_all(rdata_t *rd)
{
	udi_ubit32_t i, n = 0;

	for (i = 0; i < rd->n_banks; i++) {
		if (!rd->bank[i]->found) {
			udi_mem_free(rd->bank[i]);
			continue;
		}
		rd->bank[n++] = rd->bank[i];
	}
	for (i = n; i < rd->n_banks; i++)
		rd->bank[i] = NULL;
	rd->n_banks = n;
	if (n == 0) {
		bind_done(rd, "no flash answers", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->c = 0;
	then(rd, alloc_copy);
}

static void
probe_table_got(rdata_t *rd)
{
	bank_t *b = rd->b;
	udi_ubit8_t table[CFI_TABLE];
	udi_ubit32_t i, k, chip = b->width / b->chips;
	const char *why = NULL;

	to_bytes(rd->mem, rd->n, b->width);
	for (i = 0; i < CFI_TABLE; i++) {
		k = i * b->step + (b->big ? chip - 1 : 0);
		table[i] = rd->mem[k];
		for (; i >= CFI_QRY && i < CFI_REGION(REGIONS) && k < (i * b->step + b->width); k += chip)
			if (rd->mem[k] != table[i])
				why = "the chips side by side differ";
	}
	if (why == NULL)
		why = read_table(b, table);
	if (why != NULL) {
		udi_debug_printf("udi_cfiflash: bank %u: %s\n", (unsigned)b->regset, why);
		b->cmdset = 0;
		b->largest = 0;
	} else {
		b->found = TRUE;
		udi_debug_printf("udi_cfiflash: bank %u: %u KiB, %u x%u in x%u mode, %s-endian, "
				 "command set %u, %u regions, erase %u KiB, buffer %u\n",
				 (unsigned)b->regset, (unsigned)(b->bytes >> 10), b->chips,
				 (unsigned)(8 * b->step / b->chips), (unsigned)(8 * chip),
				 b->big ? "big" : "little", b->cmdset, b->n_regions,
				 (unsigned)(b->largest >> 10), (unsigned)b->buffer);
	}
	reset_flash(rd, 0, probe_bank);
}

static void
probe_table(rdata_t *rd)
{
	read_flash(rd, 0, (udi_ubit32_t)CFI_TABLE * rd->b->step, probe_table_got);
}

static void
probe_answer(rdata_t *rd)
{
	to_bytes(rd->mem, rd->n, rd->b->width);
	if (match(rd->b, rd->mem, rd->p_scale)) {
		probe_table(rd);
		return;
	}
	rd->p_scale <<= 1;
	reset_flash(rd, 0, probe_next);
}

static void
probe_read(rdata_t *rd)
{
	udi_ubit32_t step = (udi_ubit32_t)rd->b->width * rd->p_scale;

	read_flash(rd, CFI_QRY * step, 3 * step, probe_answer);
}

/* What is there in array mode? If that looks like an answer, it proves
 * nothing. */
static void
probe_ask(rdata_t *rd)
{
	bank_t *b = rd->b;
	udi_ubit32_t *s = rd->gcb->scratch;

	to_bytes(rd->mem, rd->n, b->width);
	if (match(b, rd->mem, rd->p_scale)) {
		rd->p_scale <<= 1;
		then(rd, probe_next);
		return;
	}
	s[S_COUNT] = 0;
	command(rd, (udi_ubit32_t)CFI_QUERY_ADDR * b->width * rd->p_scale,
		CFI_QUERY * 0x01010101UL);
	pio(rd, L_WRITE, probe_read);
}

static void
probe_before(rdata_t *rd)
{
	udi_ubit32_t step = (udi_ubit32_t)rd->b->width * rd->p_scale;

	read_flash(rd, CFI_QRY * step, 3 * step, probe_ask);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->b->regs = h;
	rd->p_scale = 1;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		rd->p_scale = 8;	/* no access of this width */
	then(rd, probe_next);
}

/* Try the next width of the data bus: 4, 2 and 1 bytes. The chips on a bus see
 * a wider access as several, and do not take the query then. */
static void
probe_width(rdata_t *rd)
{
	static const struct { udi_pio_trans_t *list; udi_ubit16_t n; } lists[3] = {
		{ list_1, NELEM(list_1) }, { list_2, NELEM(list_2) }, { list_4, NELEM(list_4) }
	};
	bank_t *b = rd->b;
	udi_ubit32_t i;

	udi_pio_unmap(b->regs);
	b->regs = UDI_NULL_PIO_HANDLE;
	b->width = b->width == 0 ? 4 : b->width >> 1;
	if (b->width == 0 || b->window < 4UL * CFI_TABLE * b->width) {
		udi_debug_printf("udi_cfiflash: bank %u: no CFI flash\n",
				 (unsigned)b->regset);
		then(rd, probe_bank);
		return;
	}
	i = b->width >> 1;
	udi_pio_map(got_regs, rd->bus_gcb, b->regset, 0, b->window, lists[i].list,
		    lists[i].n, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
probe_next(rdata_t *rd)
{
	if (rd->p_scale > 4) {
		then(rd, probe_width);
		return;
	}
	reset_flash(rd, 0, probe_before);
}

static void
got_bank(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	bank_t *b = mem;

	rd->bank[rd->n_banks] = b;
	rd->b = b;
	b->rd = rd;
	b->regset = (udi_index_t)rd->n_banks++;
	b->regs = UDI_NULL_PIO_HANDLE;
	b->window = rd->attr;
	then(rd, probe_width);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	/* Integers are little-endian in an attribute buffer. */
	rd->attr = type == UDI_ATTR_UBIT32 && length == 4 ?
		   UDI_ATTR32_GET((udi_ubit8_t *)&rd->attr) : 0;
	if (rd->attr == 0 || rd->n_banks == BANKS)
		probed_all(rd);
	else
		udi_mem_alloc(got_bank, gcb, sizeof (bank_t), 0);
}

/* Look at the next register set. */
static void
probe_bank(rdata_t *rd)
{
	bank_t *b = rd->b;

	if (b != NULL && !b->found) {
		udi_pio_unmap(b->regs);
		b->regs = UDI_NULL_PIO_HANDLE;
	}
	rd->b = NULL;
	udi_snprintf(rd->attr_name, sizeof rd->attr_name, UDI_X_PLAT_A_REG_SIZE,
		     (unsigned)rd->n_banks);
	udi_instance_attr_get(got_attr, rd->bus_gcb, rd->attr_name, 0, &rd->attr,
			      sizeof rd->attr);
}

/* ---- bind and unbind, bus side ------------------------------------------------------------------------------ */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	then(rd, probe_bank);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, CHUNK, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_WORK, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	udi_ubit32_t i;

	for (i = 0; i < CHUNKS; i++)
		if (rd->copy[i] != NULL)
			udi_mem_free(rd->copy[i]);
	for (i = 0; i < rd->n_banks; i++)
		udi_mem_free(rd->bank[i]);
	rd->n_banks = 0;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------------------------------------ */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char number[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos >= rd->n_banks) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		number[0] = (char)('0' + rd->bank[rd->enum_pos]->regset);
		number[1] = 0;
		set_string(a++, "blk_kind", "disk");
		set_string(a++, "identifier", "cfiflash");
		set_string(a++, "address_locator", number);
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_BLK);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the banks never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_bus_bind_cb_t *bus_cb;
	udi_ubit32_t i;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children are gone, and with them all requests. */
	rd->unbind = cb;
	for (i = 0; i < rd->n_banks; i++)
		udi_pio_unmap(rd->bank[i]->regs);
	bus_cb = UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t);
	rd->bus_gcb = NULL;
	udi_bus_unbind_req(bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack,
	udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static udi_x_blk_provider_ops_t blk_ops = {
	blk_channel_event_ind, blk_bind_req, blk_unbind_req, blk_info_req,
	blk_io_req, blk_event_res
};

static const udi_ubit8_t op_flags[6] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_BLK, META_BLK, UDI_X_BLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&blk_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, META_BLK, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_WORK, S_WORDS * 4 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
