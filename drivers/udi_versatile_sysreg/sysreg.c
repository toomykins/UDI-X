/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_versatile_sysreg/sysreg.c -- UDI driver for the system registers
 * of Arm's Integrator/CP, Versatile, RealView, Versatile Express, MPS2 and MPS3
 * boards. A child of the platform bus and a udi_gio provider with the operations
 * in sysreg_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * There is one transaction list. It runs a script of register reads and writes,
 * which each step of a request puts together.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_events.h"
#include "sysreg_gio.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_EVENT	5

/* ---- registers, 32 bits ---------------------------------------------------- */

/* Versatile, RealView, Versatile Express */
#define S_ID		0x00
#define S_SWITCHES	0x04
#define S_LEDS		0x08
#define S_OSC(n)	(0x0C + 4 * (n))	/* 0 to 4. Not on Versatile Express */
#define S_LOCK		0x20			/* the same */
#define S_RESETCTL	0x40			/* the same */
#define S_CARD		0x48
#define S_COUNTER	0x5C
#define S_PROCESSOR	0x84
#define S_CFGDATA	0xA0			/* Versatile Express */
#define S_CFGCTRL	0xA4
#define  CFG_START	0x80000000UL
#define  CFG_WRITE	0x40000000UL
#define  CFG_FUNCTION(n) ((udi_ubit32_t)(n) << 20)
#define  CFG_SITE(n)	((udi_ubit32_t)(n) << 16)
#define S_CFGSTAT	0xA8
#define  CFG_COMPLETE	0x1
#define  CFG_ERROR	0x2
#define  FUNCTION_OFF	8
#define  FUNCTION_RESET	9
#define S_SIZE		0x8C
#define S_SIZE_CFG	0xAC

/* Integrator core module */
#define M_ID		0x00
#define M_PROCESSOR	0x04
#define M_OSC		0x08
#define M_CTRL		0x0C
#define  CTRL_LED	0x1
#define  CTRL_RESET	0x8
#define M_LOCK		0x14
#define M_AUXOSC	0x1C
#define  OSC_BITS	0x7FFFFUL
#define M_COUNTER	0x28
#define M_SIZE		0x40

/* the same offsets on all these */
#define FLAGS_SET(bank)	(0x30 + 8 * (bank))	/* and read */
#define FLAGS_CLEAR(bank) (0x34 + 8 * (bank))

/* Integrator/CP baseboard */
#define C_ID		0x00
#define C_INTREG	0x08
#define  INT_LOCKED	0x1
#define  INT_CARD	0x8	/* one was put in. Write 1 to clear */
#define C_SIZE		0x10

/* Integrator LEDs and switches */
#define D_LEDS		0x04
#define D_SWITCHES	0x08
#define D_SIZE		0x0C

/* MPS2 and MPS3: the block "FPGA system control and I/O" */
#define F_LEDS		0x00
#define F_BUTTONS	0x08
#define F_COUNTER	0x18
#define F_PRESCALE	0x1C	/* clocks in a tick of the counter, less 1 */
#define F_PRESCALER	0x20	/* counts them down */
#define F_SWITCHES	0x28	/* MPS3 */
#define F_SIZE		0x2C

/* MPS2 and MPS3: serial communication controller. Its registers for the clocks
 * are those of Versatile Express, 4 bytes further, but data that is read has a
 * register of its own at S_CFGDATA. */
#define P_LEDS		0x004
#define P_SWITCHES	0x00C	/* MPS2 */
#define P_CFG(reg)	((reg) + 4)
#define P_AID		0xFF8
#define P_ID		0xFFC
#define  P_IMAGE(id)	((id) >> 4 & 0xFFF)	/* the application note */
#define  P_AN536	0x536	/* P_LEDS chooses the memory after a reset */
#define P_SIZE		0x1000

#define UNLOCK		0xA05F
#define REFERENCE	24000000UL	/* Hz, of the counters and oscillators */
#define ARM		0x41		/* the top byte of an ID on Integrators and MPS2 */

/* ---- the kinds of blocks ----------------------------------------------------- */

enum { VERSATILE, REALVIEW_EB, REALVIEW_PBA8, REALVIEW_PBX, EXPRESS, MODULE,
       BASEBOARD, PANEL, FPGAIO, SCC };
#define ON_SYS(b)	((b)->type <= EXPRESS)

typedef struct {
	const char	*compatible;
	int		type;
	udi_ubit32_t	size;
	udi_ubit32_t	features;
	udi_ubit32_t	leds, switches;		/* how many */
	udi_ubit32_t	locked;			/* bit in S_CARD: write protect */
} block_t;

#define ALL_SYS	(SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_SWITCHES | SYSREG_GIO_HAS_FLAGS | \
		 SYSREG_GIO_HAS_COUNTER | SYSREG_GIO_HAS_VALUES | SYSREG_GIO_HAS_RESET | \
		 SYSREG_GIO_HAS_CARD)
static const block_t blocks[] = {
	{ "arm,versatile-sysreg", VERSATILE, S_SIZE, ALL_SYS, 8, 8, 4 },
	{ "arm,realview-eb-syscon", REALVIEW_EB, S_SIZE, ALL_SYS, 8, 8, 4 },
	{ "arm,realview-pba8-syscon", REALVIEW_PBA8, S_SIZE, ALL_SYS, 8, 8, 2 },
	{ "arm,realview-pbx-syscon", REALVIEW_PBX, S_SIZE, ALL_SYS, 8, 8, 2 },
	{ "arm,vexpress-sysreg", EXPRESS, S_SIZE_CFG, ALL_SYS | SYSREG_GIO_HAS_OFF, 8, 8, 2 },
	{ "arm,core-module-integrator", MODULE, M_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_FLAGS | SYSREG_GIO_HAS_COUNTER |
	  SYSREG_GIO_HAS_VALUES | SYSREG_GIO_HAS_RESET, 1, 0, 0 },
	{ "arm,integrator-cp-syscon", BASEBOARD, C_SIZE, 0, 0, 0, 0 },
	{ "arm,integrator-cp-debug", PANEL, D_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_SWITCHES, 4, 4, 0 },
	{ "arm,mps2-fpgaio", FPGAIO, F_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_COUNTER | SYSREG_GIO_HAS_BUTTONS,
	  2, 0, 0 },
	{ "arm,mps3-fpgaio", FPGAIO, F_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_COUNTER | SYSREG_GIO_HAS_BUTTONS |
	  SYSREG_GIO_HAS_SWITCHES, 10, 8, 0 },
	{ "arm,mps2-scc", SCC, P_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_SWITCHES | SYSREG_GIO_HAS_VALUES,
	  8, 8, 0 },
	{ "arm,mps3-scc", SCC, P_SIZE,
	  SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_VALUES, 8, 0, 0 }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- PIO ------------------------------------------------------------------- */

#define SCRIPT_MAX	8
typedef struct {
	udi_ubit32_t	n;
	struct {
		udi_ubit32_t	reg;
		udi_ubit32_t	write;		/* 0: read into value */
		udi_ubit32_t	value;
	} step[SCRIPT_MAX];
} mem_t;

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* CPU register <- memory at an address in a register, and the reverse */
#define LOAD(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define STORE(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }

#define L_SCRIPT	1

static udi_pio_trans_t reg_list[] = {
	LABEL(L_SCRIPT),
	IMM(R4, 0), LOAD(R5, R4), ADDI(R4, 4),
	LABEL(10),
	LOAD(R1, R4), ADDI(R4, 4),
	LOAD(R2, R4), ADDI(R4, 4),
	SKIPZ(R2), BR(11),
	{ UDI_PIO_IN_IND + R3, B4, R1 },
	STORE(R4, R3),
	BR(12),
	LABEL(11),
	LOAD(R3, R4),
	{ UDI_PIO_OUT_IND + R3, B4, R1 },
	LABEL(12),
	{ UDI_PIO_DELAY, 0, 1 },		/* so that a counter moves */
	ADDI(R4, 4),
	ADDI(R5, 0xFFFF),			/* minus 1 */
	SKIPZ(R5), BR(10),
	ENDI(0)
};

/* Interrupt preprocessing for the baseboard of the Integrator/CP */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, C_INTREG },
	/* All ones would be nobody. */
	{ UDI_PIO_AND_IMM + R0, B4, 0x7FF8 }, ADDI(R0, 0xFFF8),
	SKIPZ(R0), BR(9),
	IMM(R0, INT_CARD),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, C_INTREG },
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- state ------------------------------------------------------------------- */

#define END_WAIT_MS	1000	/* for RESET and OFF */
#define CFG_WAITS	500	/* 1 ms each */

/* what the script that ends, or the wait, was for */
enum { NOTHING, PROBE, STATE, LEDS_READ, LEDS_WRITE, FLAGS, FLAGS_WRITE, COUNTER,
       OSC_READ, OSC_OLD, OSC_WRITE, CFG_FREE, CFG_GO, CFG_POLL, CFG_PAUSE, CFG_DATA,
       RESET_READ, RESET_WRITE, RESET_WAIT, RELOCK };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	const block_t	*b;
	plat_dev_kind_t	kind;
	int		doing;
	udi_ubit32_t	id, processor;
	udi_ubit32_t	leds;		/* they do not read back everywhere */
	udi_ubit32_t	new_leds;
	udi_ubit32_t	command;	/* for S_CFGCTRL */
	udi_ubit32_t	new_value;
	udi_ubit32_t	polls;
	udi_ubit8_t	bytes[SYSREG_GIO_INFO_SIZE];
} rdata_t;

static mem_t *
script(rdata_t *rd)
{
	mem_t *m = rd->d.mem;

	m->n = 0;
	return m;
}

static void
add_read(mem_t *m, udi_ubit32_t reg)
{
	m->step[m->n].reg = reg;
	m->step[m->n].write = 0;
	m->step[m->n++].value = 0;
}

static void
add_write(mem_t *m, udi_ubit32_t reg, udi_ubit32_t value)
{
	m->step[m->n].reg = reg;
	m->step[m->n].write = 1;
	m->step[m->n++].value = value;
}

static void
run(rdata_t *rd, int doing)
{
	rd->doing = doing;
	plat_dev_io(&rd->d, L_SCRIPT);
}

static void
pause(rdata_t *rd, int doing, udi_ubit32_t ms)
{
	rd->doing = doing;
	plat_dev_wait(&rd->d, ms);
}

static udi_ubit32_t
result(const rdata_t *rd, unsigned i)
{
	return ((const mem_t *)rd->d.mem)->step[i].value;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
		(udi_ubit32_t)p[3] << 24;
}

/* ---- answers ----------------------------------------------------------------- */

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->doing = NOTHING;
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

static void
reply(rdata_t *rd, udi_size_t size)
{
	rd->doing = NOTHING;
	gio_events_reply(rd, rd->bytes, size, rd->d.path);
}

static void
reply_word(rdata_t *rd, udi_ubit32_t v)
{
	put32(rd->bytes, v);
	reply(rd, 4);
}

/* ---- oscillators ------------------------------------------------------------- */

/*
 * ICS307 on the boards, ICS525 on the core modules: 2 * reference * v / (r * od),
 * where the registers have v - 8, r - 2 and an index for od.
 */
static const udi_ubit8_t od_307[8] = { 10, 2, 8, 4, 5, 7, 3, 6 };
static const udi_ubit8_t od_525[8] = { 10, 2, 8, 4, 5, 7, 9, 6 };
#define V_MIN		8
#define V_MAX		263
#define R_MIN		3
#define R_MAX		65
#define VCO_MIN		10000000UL
#define VCO_MAX		200000000UL	/* at 3.3 V */
#define R_FIXED		24		/* core and memory clock */

static udi_ubit32_t
osc_hz(udi_ubit32_t v, udi_ubit32_t r, udi_ubit32_t od)
{
	udi_ubit32_t d = r * od;

	/* 48 MHz * v does not fit in 32 bits. */
	return 2 * REFERENCE / d * v + 2 * REFERENCE % d * v / d;
}

/* The register for the nearest frequency, or 0. */
static udi_ubit32_t
osc_find(udi_ubit32_t hz)
{
	udi_ubit32_t i, r, v, f, off, best = 0xFFFFFFFFUL, found = 0, od;

	if (hz > VCO_MAX / 2)
		return 0;
	for (i = 0; i < 8; i++) {
		od = od_525[i];
		if (hz * od < VCO_MIN || hz > VCO_MAX / od)
			continue;
		for (r = R_MIN; r <= R_MAX; r++) {
			v = hz / osc_hz(1, r, od);	/* or one more */
			for (f = v + 1; v <= f; v++) {
				if (v < V_MIN || v > V_MAX)
					continue;
				off = osc_hz(v, r, od);
				off = off > hz ? off - hz : hz - off;
				if (off < best) {
					best = off;
					found = i << 16 | (r - 2) << 9 | (v - 8);
				}
			}
		}
	}
	return best <= hz / 100 ? found : 0;
}

static udi_ubit32_t
osc_reg(const rdata_t *rd, udi_ubit32_t n)
{
	if (ON_SYS(rd->b))
		return S_OSC(n);
	return n == SYSREG_GIO_CM_AUX ? M_AUXOSC : M_OSC;
}

static void
osc_answer(rdata_t *rd, udi_ubit32_t n, udi_ubit32_t raw)
{
	const udi_ubit8_t *od = ON_SYS(rd->b) ? od_307 : od_525;
	udi_ubit32_t v = (raw & 0x1FF) + 8, r = (raw >> 9 & 0x7F) + 2;

	/* No oscillator runs with this. QEMU's boards have only zeroes. */
	if (raw == 0 || raw == 0xFFFFFFFFUL)
		finish(rd, UDI_STAT_HW_PROBLEM);
	else if (ON_SYS(rd->b) || n == SYSREG_GIO_CM_AUX) {
		/* Nor at some GHz, which would not fit in 32 bits either. */
		if (v / r >= 0xFFFFFFFFUL / (2 * REFERENCE))
			finish(rd, UDI_STAT_HW_PROBLEM);
		else
			reply_word(rd, osc_hz(v, r, od[raw >> 16 & 7]));
	} else {
		if (n == SYSREG_GIO_CM_MEMORY)
			raw >>= 12;
		reply_word(rd, osc_hz((raw & 0xFF) + 8, R_FIXED, od[raw >> 8 & 7]));
	}
}

/* ---- the configuration controller of Versatile Express, MPS2 and MPS3 ---------- */

static udi_ubit32_t
cfg_reg(const rdata_t *rd, udi_ubit32_t reg)
{
	return rd->b->type == SCC ? P_CFG(reg) : reg;
}

/* command: function, site, number, and CFG_WRITE */
static void
configure(rdata_t *rd, udi_ubit32_t command, udi_ubit32_t value)
{
	rd->command = command;
	rd->new_value = value;
	add_read(script(rd), cfg_reg(rd, S_CFGCTRL));
	run(rd, CFG_FREE);
}

static udi_boolean_t
ends_machine(const rdata_t *rd)
{
	return rd->g.req->op == SYSREG_GIO_OP_RESET || rd->g.req->op == SYSREG_GIO_OP_OFF;
}

static void
configure_step(rdata_t *rd)
{
	mem_t *m = script(rd);
	udi_ubit32_t v = result(rd, 0);

	switch (rd->doing) {
	case CFG_FREE:
		if (v & CFG_START) {
			finish(rd, UDI_STAT_BUSY);
			return;
		}
		add_write(m, cfg_reg(rd, S_CFGDATA), rd->new_value);
		if (rd->b->type != SCC)		/* there the command clears it */
			add_write(m, S_CFGSTAT, 0);
		add_write(m, cfg_reg(rd, S_CFGCTRL), rd->command | CFG_START);
		rd->polls = 0;
		run(rd, CFG_GO);
		return;
	case CFG_GO:
	case CFG_PAUSE:
		add_read(m, cfg_reg(rd, S_CFGSTAT));
		run(rd, CFG_POLL);
		return;
	case CFG_POLL:
		if (v & CFG_ERROR)
			finish(rd, ends_machine(rd) ? UDI_STAT_HW_PROBLEM :
			       UDI_STAT_NOT_UNDERSTOOD);
		else if (!(v & CFG_COMPLETE) && ++rd->polls <= CFG_WAITS)
			pause(rd, CFG_PAUSE, 1);
		else if (!(v & CFG_COMPLETE))
			finish(rd, UDI_STAT_TIMEOUT);
		else if (ends_machine(rd))
			pause(rd, RELOCK, END_WAIT_MS);
		else if (rd->command & CFG_WRITE)
			finish(rd, UDI_OK);
		else {
			add_read(m, S_CFGDATA);
			run(rd, CFG_DATA);
		}
		return;
	default:
		reply_word(rd, v);
	}
}

/* ---- the end of the machine ----------------------------------------------------- */

static void
reset_write(rdata_t *rd)
{
	mem_t *m = script(rd);
	udi_ubit32_t old = result(rd, 0);

	add_write(m, rd->b->type == MODULE ? M_LOCK : S_LOCK, UNLOCK);
	switch (rd->b->type) {
	case VERSATILE:
		add_write(m, S_RESETCTL, (old & ~0x107UL) | 0x105);
		break;
	case REALVIEW_EB:
		add_write(m, S_RESETCTL, 0x08);
		break;
	case REALVIEW_PBA8:		/* needs an edge */
		add_write(m, S_RESETCTL, 0x00);
		add_write(m, S_RESETCTL, 0x04);
		break;
	case REALVIEW_PBX:
		add_write(m, S_RESETCTL, 0xF0);
		add_write(m, S_RESETCTL, 0xF4);
		break;
	default:			/* MODULE */
		add_write(m, M_CTRL, old | CTRL_RESET);
	}
	run(rd, RESET_WRITE);
}

/* ---- requests ----------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->e;
}

static udi_status_t
value_request(rdata_t *rd, udi_ubit32_t lo, udi_ubit32_t hi, udi_boolean_t set)
{
	udi_ubit32_t what = lo >> 16, site = lo >> 12 & 0xF, n = lo & 0xFFF, clocks;

	if (site > SYSREG_GIO_DAUGHTER2 || (!set && hi != 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->b->type == EXPRESS) {
		switch (what) {
		case SYSREG_GIO_CLOCK:
			if (set && hi == 0)
				return UDI_STAT_NOT_UNDERSTOOD;
			break;
		case SYSREG_GIO_VIDEO_SITE:
			if (hi > SYSREG_GIO_DAUGHTER2)
				return UDI_STAT_NOT_UNDERSTOOD;
			break;
		case SYSREG_GIO_VIDEO_MODE:
			if (hi > 4)
				return UDI_STAT_NOT_UNDERSTOOD;
			break;
		case SYSREG_GIO_VOLTAGE:
		case SYSREG_GIO_CURRENT:
		case SYSREG_GIO_TEMPERATURE:
		case SYSREG_GIO_POWER:
			if (set)
				return UDI_STAT_NOT_SUPPORTED;
			break;
		default:
			return UDI_STAT_NOT_UNDERSTOOD;
		}
		configure(rd, (set ? CFG_WRITE : 0) | CFG_FUNCTION(what) |
			  CFG_SITE(site) | n, hi);
		return UDI_OK;
	}
	if (rd->b->type == SCC) {
		if (what != SYSREG_GIO_CLOCK || site != SYSREG_GIO_BOARD || (set && hi == 0))
			return UDI_STAT_NOT_UNDERSTOOD;
		configure(rd, (set ? CFG_WRITE : 0) | CFG_FUNCTION(what) | n, hi);
		return UDI_OK;
	}
	clocks = rd->b->type == MODULE ? 3 : 5;
	if (what != SYSREG_GIO_CLOCK || site != SYSREG_GIO_BOARD || n >= clocks)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (set) {
		if (rd->b->type != MODULE || n != SYSREG_GIO_CM_AUX)
			return UDI_STAT_NOT_SUPPORTED;
		rd->new_value = osc_find(hi);
		if (rd->new_value == 0)
			return UDI_STAT_NOT_UNDERSTOOD;
	}
	add_read(script(rd), osc_reg(rd, n));
	run(rd, set ? OSC_OLD : OSC_READ);
	return UDI_OK;
}

/* The size of data_buf, and the feature. FALSE: no such operation. */
static udi_boolean_t
operation(udi_gio_op_t op, udi_size_t *size, udi_ubit32_t *feature)
{
	static const struct {
		udi_gio_op_t	op;
		udi_ubit8_t	size;
		udi_ubit8_t	feature;
	} table[] = {
		{ SYSREG_GIO_OP_INFO, SYSREG_GIO_INFO_SIZE, 0 },
		{ SYSREG_GIO_OP_STATE, 12, 0 },
		{ SYSREG_GIO_OP_SET_LEDS, 0, SYSREG_GIO_HAS_LEDS },
		{ SYSREG_GIO_OP_FLAGS, 4, SYSREG_GIO_HAS_FLAGS },
		{ SYSREG_GIO_OP_SET_FLAGS, 8, SYSREG_GIO_HAS_FLAGS },
		{ SYSREG_GIO_OP_COUNTER, 8, SYSREG_GIO_HAS_COUNTER },
		{ SYSREG_GIO_OP_VALUE, 4, SYSREG_GIO_HAS_VALUES },
		{ SYSREG_GIO_OP_SET_VALUE, 0, SYSREG_GIO_HAS_VALUES },
		{ SYSREG_GIO_OP_RESET, 0, SYSREG_GIO_HAS_RESET },
		{ SYSREG_GIO_OP_OFF, 0, SYSREG_GIO_HAS_OFF }
	};
	unsigned i;

	for (i = 0; i < NELEM(table); i++)
		if (table[i].op == op) {
			*size = table[i].size;
			*feature = table[i].feature;
			return TRUE;
		}
	return FALSE;
}

static udi_ubit32_t
features(const rdata_t *rd)
{
	udi_ubit32_t f = rd->b->features;

	if (rd->b->type == BASEBOARD && rd->d.n_irq != 0)
		f |= SYSREG_GIO_HAS_EVENTS;
	return f;
}

static void
state_request(rdata_t *rd)
{
	mem_t *m = script(rd);

	switch (rd->b->type) {
	case MODULE:
		add_read(m, M_CTRL);
		break;
	case BASEBOARD:
		add_read(m, C_INTREG);
		break;
	case PANEL:
		add_read(m, D_SWITCHES);
		break;
	case FPGAIO:
		add_read(m, F_BUTTONS);
		if (rd->b->switches != 0)
			add_read(m, F_SWITCHES);
		break;
	case SCC:
		if (rd->b->switches != 0)
			add_read(m, P_SWITCHES);
		else
			add_read(m, P_LEDS);	/* as there has to be something */
		break;
	default:
		add_read(m, S_SWITCHES);
		add_read(m, S_CARD);
	}
	run(rd, STATE);
}

static void
state_answer(rdata_t *rd)
{
	udi_ubit32_t v = result(rd, 0), switches = 0, card = 0;

	switch (rd->b->type) {
	case MODULE:
		rd->leds = v & CTRL_LED;
		break;
	case BASEBOARD:
		if (v & INT_LOCKED)
			card = SYSREG_GIO_CARD_LOCKED;
		break;
	case PANEL:
		switches = v & 0xF;
		break;
	case FPGAIO:
		card = (v & 1 ? SYSREG_GIO_BUTTON(0) : 0) |
			(v & 2 ? SYSREG_GIO_BUTTON(1) : 0);
		if (rd->b->switches != 0)
			switches = result(rd, 1) & 0xFF;
		break;
	case SCC:
		if (rd->b->switches != 0)
			switches = v & 0xFF;
		break;
	default:
		switches = v & 0xFF;
		v = result(rd, 1);
		card = (v & 1 ? SYSREG_GIO_CARD_IN : 0) |
			(v & rd->b->locked ? SYSREG_GIO_CARD_LOCKED : 0);
	}
	put32(rd->bytes, rd->leds);
	put32(rd->bytes + 4, switches);
	put32(rd->bytes + 8, card);
	reply(rd, 12);
}

static udi_ubit32_t
leds_reg(const rdata_t *rd)
{
	switch (rd->b->type) {
	case PANEL:
		return D_LEDS;
	case FPGAIO:
		return F_LEDS;
	case SCC:
		return P_LEDS;
	default:
		return S_LEDS;
	}
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo = params->offset_lo, hi = params->offset_hi, feature, mask, bits;
	udi_size_t size;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	mem_t *m;

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	if (!operation(cb->op, &size, &feature) || (feature & ~rd->b->features) != 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if ((cb->data_buf != NULL ? cb->data_buf->buf_size : 0) != size) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	m = script(rd);
	switch (cb->op) {
	case SYSREG_GIO_OP_SET_LEDS:
		if (lo >> rd->b->leds != 0 || (hi & ~lo) != 0)
			break;
		rd->new_leds = (rd->leds & ~lo) | hi;
		if (rd->b->type == MODULE) {
			/* The LED shares its register with other things. */
			add_read(m, M_CTRL);
			run(rd, LEDS_READ);
			return;
		}
		add_write(m, leds_reg(rd), rd->new_leds);
		run(rd, LEDS_WRITE);
		return;
	case SYSREG_GIO_OP_FLAGS:
		if (lo > 1 || hi != 0)
			break;
		add_read(m, FLAGS_SET(lo));
		run(rd, FLAGS);
		return;
	case SYSREG_GIO_OP_SET_FLAGS:
		if (lo > 1 || hi != 0)
			break;
		udi_buf_read(cb->data_buf, 0, 8, rd->bytes);
		mask = get32(rd->bytes);
		bits = get32(rd->bytes + 4);
		if ((bits & ~mask) != 0)
			break;
		add_write(m, FLAGS_SET(lo), bits);
		add_write(m, FLAGS_CLEAR(lo), mask & ~bits);
		add_read(m, FLAGS_SET(lo));
		rd->new_value = bits;
		rd->command = mask;
		run(rd, FLAGS_WRITE);
		return;
	case SYSREG_GIO_OP_VALUE:
	case SYSREG_GIO_OP_SET_VALUE:
		st = value_request(rd, lo, hi, cb->op == SYSREG_GIO_OP_SET_VALUE);
		if (st == UDI_OK)
			return;
		break;
	default:			/* those without parameters */
		if (lo != 0 || hi != 0)
			break;
		switch (cb->op) {
		case SYSREG_GIO_OP_INFO:
			put32(rd->bytes, features(rd));
			put32(rd->bytes + 4, rd->id);
			put32(rd->bytes + 8, rd->processor);
			put32(rd->bytes + 12, rd->b->leds);
			put32(rd->bytes + 16, rd->b->switches);
			gio_events_reply(rd, rd->bytes, SYSREG_GIO_INFO_SIZE,
					 rd->d.path);
			return;
		case SYSREG_GIO_OP_STATE:
			state_request(rd);
			return;
		case SYSREG_GIO_OP_COUNTER:
			add_read(m, rd->b->type == MODULE ? M_COUNTER :
				 rd->b->type == FPGAIO ? F_COUNTER : S_COUNTER);
			if (rd->b->type == FPGAIO)
				add_read(m, F_PRESCALE);
			run(rd, COUNTER);
			return;
		case SYSREG_GIO_OP_OFF:
			configure(rd, CFG_WRITE | CFG_FUNCTION(FUNCTION_OFF), 0);
			return;
		default:		/* SYSREG_GIO_OP_RESET */
			if (rd->b->type == EXPRESS) {
				configure(rd, CFG_WRITE | CFG_FUNCTION(FUNCTION_RESET), 0);
				return;
			}
			add_read(m, rd->b->type == MODULE ? M_CTRL : S_RESETCTL);
			run(rd, RESET_READ);
			return;
		}
	}
	gio_children_done(&rd->g, st);
}

/* ---- bind ------------------------------------------------------------------------- */

static void
probe(rdata_t *rd)
{
	mem_t *m = script(rd);

	switch (rd->b->type) {
	case MODULE:
		add_read(m, M_ID);
		add_read(m, M_PROCESSOR);
		add_read(m, M_CTRL);
		add_read(m, M_COUNTER);
		add_read(m, M_COUNTER);
		break;
	case BASEBOARD:
		add_read(m, C_ID);
		break;
	case PANEL:
		add_read(m, D_LEDS);
		break;
	case FPGAIO:
		add_read(m, F_LEDS);
		add_read(m, F_COUNTER);
		add_read(m, F_PRESCALER);
		add_read(m, F_COUNTER);
		add_read(m, F_PRESCALER);
		break;
	case SCC:
		add_read(m, P_ID);
		add_read(m, P_AID);
		add_read(m, P_LEDS);
		break;
	default:
		add_read(m, S_ID);
		add_read(m, S_PROCESSOR);
		add_read(m, S_LEDS);
		add_read(m, S_COUNTER);
		add_read(m, S_COUNTER);
	}
	run(rd, PROBE);
}

/* Nothing is written. A counter that moves tells the block from a memory. */
static udi_boolean_t
probed(rdata_t *rd)
{
	udi_ubit32_t v = result(rd, 0);

	if (v == 0xFFFFFFFFUL)
		return FALSE;
	switch (rd->b->type) {
	case PANEL:			/* has no ID */
		rd->leds = v & 0xF;
		return TRUE;
	case BASEBOARD:
		rd->id = v;
		return v >> 24 == ARM;
	case FPGAIO:			/* the same. One of these moves */
		rd->leds = v & ((1UL << rd->b->leds) - 1);
		return result(rd, 1) != result(rd, 3) || result(rd, 2) != result(rd, 4);
	case SCC:
		rd->id = v;
		rd->processor = result(rd, 1);
		rd->leds = result(rd, 2) & 0xFF;
		return v >> 24 == ARM && P_IMAGE(v) != P_AN536;
	case MODULE:
		if (v >> 24 != ARM)
			return FALSE;
		rd->leds = result(rd, 2) & CTRL_LED;
		break;
	default:
		if (v == 0)
			return FALSE;
		rd->leds = result(rd, 2) & 0xFF;
	}
	rd->id = v;
	rd->processor = result(rd, 1);
	return result(rd, 3) != result(rd, 4);
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;
	unsigned i;

	for (i = 0; i < NELEM(blocks); i++)
		if (udi_strcmp(d->compatible, blocks[i].compatible) == 0) {
			rd->b = &blocks[i];
			if (rd->b->type == FPGAIO && d->clock == 0) {
				udi_debug_printf("%s: no plat_clock_frequency\n",
						 d->compatible);
				return NULL;
			}
			rd->kind.regs = reg_list;
			rd->kind.n_regs = NELEM(reg_list);
			rd->kind.size = rd->b->size;
			rd->kind.mem_size = sizeof (mem_t);
			if (rd->b->type == BASEBOARD) {
				rd->kind.intr = intr_list;
				rd->kind.n_intr = NELEM(intr_list);
			}
			return &rd->kind;
		}
	return NULL;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = SYSREG_GIO_INFO_SIZE;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_EVENT;
	probe(rd);
}

/* ---- a script or a wait has ended ----------------------------------------------- */

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t unused)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit32_t n, v;
	mem_t *m;

	(void)unused;
	if (rd->doing == PROBE) {
		rd->doing = NOTHING;
		rd->g.open = st == UDI_OK && probed(rd);
		if (!rd->g.open)
			udi_debug_printf("%s: ID 0x%08x is another device\n",
					 rd->b->compatible, (unsigned)result(rd, 0));
		plat_dev_bound(d, rd->g.open ? UDI_OK : UDI_STAT_CANNOT_BIND);
		return;
	}
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	n = ((udi_gio_rw_params_t *)rd->g.req->tr_params)->offset_lo & 0xFFF;
	v = result(rd, 0);
	switch (rd->doing) {
	case STATE:
		state_answer(rd);
		break;
	case LEDS_READ:
		m = script(rd);
		add_write(m, M_CTRL, (v & ~(udi_ubit32_t)(CTRL_LED | CTRL_RESET)) |
			  rd->new_leds);
		run(rd, LEDS_WRITE);
		break;
	case LEDS_WRITE:
		rd->leds = rd->new_leds;
		finish(rd, UDI_OK);
		break;
	case FLAGS:
		reply_word(rd, v);
		break;
	case FLAGS_WRITE:
		finish(rd, (result(rd, 2) & rd->command) == rd->new_value ?
		       UDI_OK : UDI_STAT_HW_PROBLEM);
		break;
	case COUNTER:
		put32(rd->bytes, v);
		put32(rd->bytes + 4, REFERENCE);
		if (rd->b->type == FPGAIO) {
			v = result(rd, 1);
			put32(rd->bytes + 4, v == 0xFFFFFFFFUL ? 0 :
			      rd->d.clock / (v + 1));
		}
		reply(rd, 8);
		break;
	case OSC_READ:
		osc_answer(rd, n, v);
		break;
	case OSC_OLD:
		m = script(rd);
		add_write(m, M_LOCK, UNLOCK);
		add_write(m, M_AUXOSC, (v & ~OSC_BITS) | rd->new_value);
		add_write(m, M_LOCK, 0);
		add_read(m, M_AUXOSC);
		run(rd, OSC_WRITE);
		break;
	case OSC_WRITE:
		finish(rd, (result(rd, 3) & OSC_BITS) == rd->new_value ?
		       UDI_OK : UDI_STAT_HW_PROBLEM);
		break;
	case RESET_READ:
		reset_write(rd);
		break;
	case RESET_WRITE:
		pause(rd, RESET_WAIT, END_WAIT_MS);
		break;
	case RESET_WAIT:
		m = script(rd);
		add_write(m, rd->b->type == MODULE ? M_LOCK : S_LOCK, 0);
		run(rd, RELOCK);
		break;
	case RELOCK:			/* the machine still runs */
		finish(rd, UDI_STAT_NOT_RESPONDING);
		break;
	default:
		configure_step(rd);
	}
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t unused)
{
	(void)unused;
	gio_events_send(&((rdata_t *)d)->e, SYSREG_GIO_EVENT_CARD);
}

void
gio_events_quiet(void *rdata)
{
	gio_events_stopped(rdata);	/* there is nothing to stop */
}

/* ---- management -------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", SYSREG_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, and so are its requests. */
	rd->g.open = FALSE;
	plat_dev_release(&rd->d, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
