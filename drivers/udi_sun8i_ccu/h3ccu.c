/*
 * drivers/udi_sun8i_ccu/h3ccu.c -- Allwinner H3, R40 and A10 clock
 * control unit: the udi_x_clk and udi_x_reset provider for the SoC's CCU
 * (draft interfaces).
 *
 * Binding: a platform-bus child (meta/platform/udi_x_platform.h) of
 * `allwinner,sun8i-h3-ccu', `allwinner,sun8i-r40-ccu' or
 * `allwinner,sun4i-a10-ccu', register set 0 = the CCU's 1 KiB window.
 * Each SoC has its registers, clocks and resets in a table of its own.
 * This driver is the ONLY writer of CCU registers; every device driver
 * that needs a bus gate, a module clock rate or a soft reset asks it
 * over a channel.
 *
 * Service binding (host harness): the
 * driver enumerates H3_NSLOT "client slot" children per service
 * (identifier "x_clk_slot" / "x_reset_slot", attribute x_res_slot); the
 * OS binds one consumer channel to each and the consumer's attach_req
 * carries its grant (its own index -> CCU clock/reset number).
 *
 * What is driven (the names are the H3's; the others have the same with
 * their own numbers and sources):
 *   - every bus clock gate of BUS_CLK_GATING_REG0..4 and the USB PHY /
 *     OHCI special-clock gates of USBPHY_CFG_REG (enable/disable,
 *     reference counted across channels, get-rate = parent's rate);
 *   - get-rate of hosc, losc, PLL_CPUX, PLL_PERIPH0, CPUX, AXI, AHB1,
 *     AHB2, APB1, APB2 from the register contents;
 *   - the SD/MMC module clocks MMC0..2 (3): gate, get-rate, set-rate
 *     (picks parent hosc or PLL_PERIPH0 and the N/M dividers for the
 *     highest rate not above the request; when it picks the PLL and that
 *     is off, enables it and waits for its lock bit before the clock is
 *     switched over; the A10's PLL6 has no such bit and gets 1 ms);
 *   - every soft reset of BUS_SOFT_RST_REG0..4 and the USB PHY resets
 *     (shared deassert holds, status), except
 *     MBUS and DRAM, which are refused;
 *   - everything else (other PLLs, display/audio/CSI module clocks, the
 *     MMC sample/output phase clocks): UDI_STAT_NOT_SUPPORTED.
 * The provider does not reprogram the clock tree at attach: what the
 * boot firmware (or QEMU's reset values) left is what get-rate reports.
 *
 * Every request runs as: snapshot the registers it may need (one PIO
 * transaction), decide in C, apply up to H3_MAXW read-modify-writes
 * (each its own transaction, which re-reads the register), snapshot
 * again and answer from it.  One request at a time; others wait in a
 * FIFO.  The register set is in one region, so read-modify-writes of
 * registers shared by several gates (BUS_CLK_GATING_REG0 holds 17 of
 * them) never interleave.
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
#define UDI_X_CLK_VERSION	0x091
#define UDI_X_RESET_VERSION	0x091

#include <udi.h>
#include <udi_physio.h>
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "h3ccu_tables.h"
#include "r40ccu_tables.h"
#include "a10ccu_tables.h"

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* udiprops.txt: metas, ops and cb indices */
#define H_META_BUS	1	/* udi_bridge: parent */
#define H_META_CLK	2	/* udi_x_clk: children (we provide) */
#define H_META_RST	3	/* udi_x_reset: children (we provide) */

#define H_OPS_BUS	1
#define H_OPS_CLK	2
#define H_OPS_RST	3

#define H_CB_BIND	1
#define H_CB_GCB	2

#define H_REGSET	0	/* reg[0]: the CCU */
#define H_REGLEN	0x400

#define H3_NSLOT	4	/* consumer slots per service */
/* queued work: requests may use all but the room reserved for the
 * per-slot attach/detach cb, CLOSED event and RELEASE (3 per slot) */
#define H3_NQ		48
#define H3_NQ_REQ	(H3_NQ - 3 * 2 * H3_NSLOT)
#define H3_MAXW		12	/* register writes per request */
#define H3_HOSC_DEFAULT	24000000u
#define H3_LOSC_HZ	32768u
#define H3_LOCK_TRIES	20	/* PLL lock polls, 1 ms apart */
#define H3_MAX_RST	96	/* resets of any SoC */

/* ---- the PIO programs ----------------------------------------------------
 * Driver memory (udi_mem_alloc'd, 8-byte cells):
 *   cell 0 register offset, 1 value, 2 keep mask, 3 set bits,
 *   4.. 4+S_N-1 the snapshot, then S_N entries of the SoC's register list
 *   (offset + 1; 0 leaves the cell of the snapshot alone, at 0).
 * Label 0 snapshots; label 1 is one read-modify-write:
 *   reg = (reg & keep) | set, the result left in cell 1.
 */
#define CELL(n)		((n) * 8)
#define C_OFF		0
#define C_VAL		1
#define C_KEEP		2
#define C_SET		3
#define C_SNAP		4
#define C_REGS		(C_SNAP + S_N)
#define H_MEMSIZE	CELL(C_REGS + S_N)

static udi_pio_trans_t h3_pio[] = {
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R2, UDI_PIO_2BYTE, CELL(C_REGS) },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R3, UDI_PIO_2BYTE, CELL(C_SNAP) },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R5, UDI_PIO_2BYTE, S_N },
	{ UDI_PIO_LABEL, 0, 2 },
	{ UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R2, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_CSKIP + UDI_PIO_R1, UDI_PIO_4BYTE, UDI_PIO_NZ },
	{ UDI_PIO_BRANCH, 0, 3 },		/* the SoC has no such register */
	{ UDI_PIO_ADD_IMM + UDI_PIO_R1, UDI_PIO_4BYTE, 0xFFFF },	/* - 1 */
	{ UDI_PIO_IN_IND + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_STORE + UDI_PIO_MEM + UDI_PIO_R3, UDI_PIO_4BYTE, UDI_PIO_R0 },
	{ UDI_PIO_LABEL, 0, 3 },
	{ UDI_PIO_ADD_IMM + UDI_PIO_R2, UDI_PIO_4BYTE, CELL(1) },
	{ UDI_PIO_ADD_IMM + UDI_PIO_R3, UDI_PIO_4BYTE, CELL(1) },
	{ UDI_PIO_ADD_IMM + UDI_PIO_R5, UDI_PIO_4BYTE, 0xFFFF },
	{ UDI_PIO_CSKIP + UDI_PIO_R5, UDI_PIO_4BYTE, UDI_PIO_Z },
	{ UDI_PIO_BRANCH, 0, 2 },
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 },

	{ UDI_PIO_LABEL, 0, 1 },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, CELL(C_OFF) },
	{ UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_IN_IND + UDI_PIO_R4, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, CELL(C_KEEP) },
	{ UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R5 },
	{ UDI_PIO_AND + UDI_PIO_R4, UDI_PIO_4BYTE, UDI_PIO_R5 },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, CELL(C_SET) },
	{ UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R5 },
	{ UDI_PIO_OR + UDI_PIO_R4, UDI_PIO_4BYTE, UDI_PIO_R5 },
	{ UDI_PIO_OUT_IND + UDI_PIO_R4, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, CELL(C_VAL) },
	{ UDI_PIO_STORE + UDI_PIO_MEM + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R4 },
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }
};

/* ---- the SoCs ----------------------------------------------------------- */

typedef struct {
	const char		*compatible;
	const char		*name;
	const udi_ubit16_t	*regs;		/* S_N entries, see R() */
	const h3_clk_t		*clks;
	const h3_rst_t		*rsts;
	udi_ubit16_t		n_clks, n_rsts;
	udi_ubit8_t		clk_number;	/* the binding's numbers end here */
	udi_ubit8_t		rst_number;
	udi_ubit8_t		periph;		/* the PLL that feeds the bus muxes */
	udi_ubit8_t		mod[2];		/* K_MOD's PLL sources, 1 and 2 */
	udi_ubit8_t		lock;		/* its lock bit; 0: it has none */
	udi_ubit8_t		apb[2];		/* reported at bind */
} h3_soc_t;

#define TABLES(regs, clks, rsts) \
	regs, clks, rsts, NELEM(clks), NELEM(rsts)

static const h3_soc_t h3_socs[] = {
	{ "allwinner,sun4i-a10-ccu", "A10", TABLES(a10_regs, a10_clks, a10_rsts),
	  A10_CLK_NUMBER, A10_RST_NUMBER, A10_CLK_PLL_PERIPH,
	  { A10_CLK_PLL_PERIPH, A10_CLK_PLL_DDR_OTHER }, 0,
	  { A10_CLK_APB0, A10_CLK_APB1 } },
	{ "allwinner,sun8i-r40-ccu", "R40", TABLES(r40_regs, r40_clks, r40_rsts),
	  R40_CLK_NUMBER, R40_RST_NUMBER, R40_CLK_PLL_PERIPH0,
	  { R40_CLK_PLL_PERIPH0_2X, R40_CLK_PLL_PERIPH1_2X }, 28,
	  { R40_CLK_APB1, R40_CLK_APB2 } },
	/* the last one is also the default */
	{ "allwinner,sun8i-h3-ccu", "H3", TABLES(h3_regs, h3_clks, h3_rsts),
	  H3_CLK_NUMBER, H3_RST_NUMBER, H3_CLK_PLL_PERIPH0,
	  { H3_CLK_PLL_PERIPH0, H3_CLK_PLL_PERIPH1 }, 28,
	  { H3_CLK_APB1, H3_CLK_APB2 } }
};

/* ---- state ------------------------------------------------------------- */

/* queued work */
#define Q_CLK_ATTACH	1
#define Q_CLK_DETACH	2
#define Q_CLK_REQ	3
#define Q_RST_ATTACH	4
#define Q_RST_DETACH	5
#define Q_RST_REQ	6
#define Q_CLOSED	7	/* channel_event_ind(CLOSED): release */
#define Q_RELEASE	8	/* enumerate_req(RELEASE): release */

typedef struct {
	udi_cb_t	*cb;
	udi_ubit8_t	kind;		/* Q_* */
	udi_ubit8_t	slot;
} h3_q_t;

/* one consumer channel; slots 0..H3_NSLOT-1 clocks, then resets */
typedef struct {
	udi_ubit8_t	attached;
	udi_ubit8_t	count;
	udi_ubit8_t	held;		/* bit e: entry e held on/deasserted */
	udi_ubit8_t	reserved;
	udi_ubit8_t	idx[UDI_X_RES_MAX_SPEC];	/* consumer index */
	udi_ubit8_t	id[UDI_X_RES_MAX_SPEC];		/* CCU number */
} h3_slot_t;

typedef struct {
	udi_ubit32_t	off, keep, set;
} h3_write_t;

/* engine phases */
#define E_IDLE		0
#define E_SNAP1		1
#define E_WRITE		2
			/* 3: was E_PULSE (0.90 reset PULSE) */
#define E_SNAP2		4
#define E_LOCK		5	/* waiting for a PLL lock bit */

typedef struct {
	udi_init_context_t init_context;
	udi_bus_bind_cb_t *bind_cb;
	udi_cb_t	*active_cb;	/* bus channel_event_ind during bind */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_pio_handle_t pio;
	udi_cb_t	*io_gcb;	/* PIO transactions */
	udi_cb_t	*tmr_gcb;	/* timers */
	udi_ubit32_t	*mem;		/* PIO cells, H_MEMSIZE bytes */
	const h3_soc_t	*soc;
	udi_ubit32_t	hosc;
	udi_ubit8_t	bound;
	udi_ubit8_t	enum_pos;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	/* the request being worked on */
	udi_ubit8_t	phase;
	h3_q_t		cur;
	udi_status_t	status;
	udi_ubit32_t	ans_rate;	/* answer rate override (QUERY) */
	udi_ubit8_t	ans_rate_set;
	udi_ubit8_t	ans_idx;	/* the entry answered about */
	udi_ubit8_t	need_lock;	/* PLL_PERIPH0 enabled by this request */
	h3_write_t	locked_w;	/* to be done when it is locked */
	udi_ubit8_t	tries;
	h3_write_t	w[H3_MAXW];
	udi_ubit8_t	nw, wi;
	/* queue */
	h3_q_t		q[H3_NQ];
	udi_ubit8_t	q_head, q_len;
	/* consumers and holds */
	h3_slot_t	slot[2 * H3_NSLOT];
	udi_ubit8_t	clk_ref[256];
	udi_ubit8_t	rst_ref[H3_MAX_RST];
	udi_ubit32_t	snap[S_N];	/* the last snapshot */
} h3_rdata_t;

/* per child channel */
typedef struct {
	udi_child_chan_context_t c;	/* child_ID = slot */
} h3_chan_t;

static void engine_next(h3_rdata_t *rd);
static void teardown_try(h3_rdata_t *rd);

/* ---- tables ------------------------------------------------------------ */

static const h3_clk_t *
clk_find(h3_rdata_t *rd, udi_ubit8_t id)
{
	udi_size_t i;

	for (i = 0; i < rd->soc->n_clks; i++)
		if (rd->soc->clks[i].id == id)
			return &rd->soc->clks[i];
	return NULL;
}

static const h3_rst_t *
rst_find(h3_rdata_t *rd, udi_ubit8_t id)
{
	udi_size_t i;

	for (i = 0; i < rd->soc->n_rsts; i++)
		if (rd->soc->rsts[i].id == id)
			return &rd->soc->rsts[i];
	return NULL;
}

/* ---- rates from the snapshot -------------------------------------------- */

static udi_ubit32_t clk_rate(h3_rdata_t *rd, udi_ubit8_t id);

/* PLL_PERIPH0/1: hosc * N * K / 2; the "2X" output: hosc * N * K */
static udi_ubit32_t
pll_p_rate(h3_rdata_t *rd, udi_ubit32_t v, udi_ubit32_t div)
{
	udi_ubit32_t n = ((v >> 8) & 0x1F) + 1, k = ((v >> 4) & 3) + 1;

	if (v & 0x02000000u)		/* bypass */
		return rd->hosc;
	return rd->hosc / div * n * k;
}

/* the A10's PLL1, PLL5 and PLL6: N is the field itself, and no output is
 * more than hosc * 31 * 4.  PLL1 has no bypass: the manual leaves its bit
 * 30 out. */
static udi_ubit32_t
pll_a10_rate(h3_rdata_t *rd, udi_ubit32_t v, udi_ubit8_t divs)
{
	udi_ubit32_t r;

	if ((v & 0x40000000u) && !(divs & A10_NO_BYPASS))
		return rd->hosc;
	r = rd->hosc * ((v >> 8) & 0x1F) * (((v >> 4) & 3) + 1);
	if (divs & A10_DIV_M)
		r /= (v & 3) + 1;
	if (divs & A10_DIV_P)
		r >>= (v >> 16) & 3;
	return (divs & A10_DIV_2) ? r / 2 : r;
}

static udi_ubit32_t
clk_rate(h3_rdata_t *rd, udi_ubit8_t id)
{
	const h3_clk_t *c = clk_find(rd, id);
	udi_ubit32_t v, n, k, m, p, r;

	if (c == NULL)
		return 0;
	v = rd->snap[c->reg];
	switch (c->kind) {
	case K_HOSC:
		return rd->hosc;
	case K_LOSC:
		return H3_LOSC_HZ;
	case K_PLL_CPUX:	/* hosc * N * K / (M * P) */
		n = ((v >> 8) & 0x1F) + 1;
		k = ((v >> 4) & 3) + 1;
		m = (v & 3) + 1;
		p = 1u << ((v >> 16) & 3);
		return rd->hosc / (m * p) * n * k;
	case K_PLL_P:
		return pll_p_rate(rd, v, 2);
	case K_PLL_P2X:
		return pll_p_rate(rd, v, 1);
	case K_A10_PLL:
		return pll_a10_rate(rd, v, c->parent);
	case K_HOSC2:
		return rd->hosc / 2;
	case K_A10_CPU:		/* 17:16: losc, hosc, pll1, pll6 / 3 */
		if (((v >> 16) & 3) == 3)
			return clk_rate(rd, rd->soc->periph) / 3;
		/* FALLTHROUGH */
	case K_CPUX:		/* 17:16: losc, hosc, pll_cpux */
		switch ((v >> 16) & 3) {
		case 0:
			return H3_LOSC_HZ;
		case 1:
			return rd->hosc;
		default:
			return clk_rate(rd, c->parent);
		}
	case K_AXI:		/* cpux / (1:0 + 1) */
		return clk_rate(rd, c->parent) / ((v & 3) + 1);
	case K_A10_AHB:		/* axi / 2^(5:4) */
		return clk_rate(rd, c->parent) >> ((v >> 4) & 3);
	case K_AHB1:		/* 13:12 losc, hosc, axi, periph0/prediv */
		switch ((v >> 12) & 3) {
		case 0:
			r = H3_LOSC_HZ;
			break;
		case 1:
			r = rd->hosc;
			break;
		case 2:
			r = clk_rate(rd, c->parent);
			break;
		default:
			r = clk_rate(rd, rd->soc->periph) /
				(((v >> 6) & 3) + 1);
			break;
		}
		return r >> ((v >> 4) & 3);
	case K_APB1:		/* ahb1 / {2, 2, 4, 8}[9:8] */
		r = clk_rate(rd, c->parent);
		switch ((v >> 8) & 3) {
		case 0:
		case 1:
			return r / 2;
		case 2:
			return r / 4;
		default:
			return r / 8;
		}
	case K_APB2:		/* 25:24 losc, hosc, periph0; / 2^N / M */
		switch ((v >> 24) & 3) {
		case 0:
			r = H3_LOSC_HZ;
			break;
		case 1:
			r = rd->hosc;
			break;
		default:
			r = clk_rate(rd, c->parent);
			break;
		}
		return (r >> ((v >> 16) & 3)) / ((v & 0x1F) + 1);
	case K_A10_APB1:	/* 25:24 hosc, pll6, losc; / 2^N / M */
		switch ((v >> 24) & 3) {
		case 0:
			r = rd->hosc;
			break;
		case 1:
			r = clk_rate(rd, c->parent);
			break;
		case 2:
			r = H3_LOSC_HZ;
			break;
		default:
			return 0;	/* reserved */
		}
		return (r >> ((v >> 16) & 3)) / ((v & 0x1F) + 1);
	case K_AHB2:		/* 1:0 ahb1, periph0 / 2 */
		switch (v & 3) {
		case 0:
			return clk_rate(rd, c->parent);
		case 1:
			return clk_rate(rd, rd->soc->periph) / 2;
		default:
			return 0;	/* reserved */
		}
	case K_GATE:
		return clk_rate(rd, c->parent);
	case K_MOD:		/* 25:24 hosc, the SoC's two PLLs */
		switch ((v >> 24) & 3) {
		case 0:
			r = rd->hosc;
			break;
		case 1:
		case 2:
			r = clk_rate(rd, rd->soc->mod[((v >> 24) & 3) - 1]);
			break;
		default:
			return 0;
		}
		return (r >> ((v >> 16) & 3)) / ((v & 0xF) + 1);
	default:
		return 0;
	}
}

static udi_boolean_t
is_pll(const h3_clk_t *c)
{
	return c->kind == K_PLL_CPUX || c->kind == K_PLL_P ||
		c->kind == K_PLL_P2X || c->kind == K_A10_PLL;
}

/* 1 if the clock runs as far as the registers say */
static udi_ubit8_t
clk_running(h3_rdata_t *rd, udi_ubit8_t id)
{
	const h3_clk_t *c = clk_find(rd, id);

	if (c == NULL)
		return 0;
	switch (c->kind) {
	case K_GATE:
	case K_MOD:
	case K_PLL_CPUX:
	case K_PLL_P:
	case K_PLL_P2X:
	case K_A10_PLL:
		return (rd->snap[c->reg] >> c->bit) & 1;
	case K_PHASE:
		return (rd->snap[c->reg] >> 31) & 1;
	default:
		return 1;
	}
}

/* ---- the request engine -------------------------------------------------- */

static void
add_write(h3_rdata_t *rd, udi_ubit8_t reg, udi_ubit32_t keep,
	  udi_ubit32_t set)
{
	h3_write_t *w;

	if (rd->nw >= H3_MAXW)
		return;		/* cannot happen: 8 entries + 2 */
	w = &rd->w[rd->nw++];
	w->off = rd->soc->regs[reg] - 1u;
	w->keep = keep;
	w->set = set;
}

static void pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		     udi_ubit16_t result);

static void
do_snap(h3_rdata_t *rd, udi_ubit8_t phase)
{
	rd->phase = phase;
	udi_pio_trans(pio_done, rd->io_gcb, rd->pio, 0, NULL, rd->mem);
}

static void
do_write(h3_rdata_t *rd, h3_write_t *w)
{
	rd->mem[CELL(C_OFF) / 4] = w->off;
	rd->mem[CELL(C_KEEP) / 4] = w->keep;
	rd->mem[CELL(C_SET) / 4] = w->set;
	udi_pio_trans(pio_done, rd->io_gcb, rd->pio, 1, NULL, rd->mem);
}

static h3_slot_t *
cur_slot(h3_rdata_t *rd)
{
	return &rd->slot[rd->cur.slot];
}

/* entry of slot s whose consumer index is idx, or -1 */
static int
entry_of(h3_slot_t *s, udi_ubit8_t idx)
{
	int e;

	if (!s->attached)
		return -1;
	for (e = 0; e < s->count; e++)
		if (s->idx[e] == idx)
			return e;
	return -1;
}

/* drop every hold of slot s (detach, unbind, dead peer) */
static void
plan_release(h3_rdata_t *rd, udi_ubit8_t si)
{
	h3_slot_t *s = &rd->slot[si];
	int e;

	for (e = 0; e < s->count; e++) {
		if (!(s->held & (1u << e)))
			continue;
		s->held &= (udi_ubit8_t)~(1u << e);
		if (si < H3_NSLOT) {
			const h3_clk_t *c = clk_find(rd, s->id[e]);

			if (c != NULL && rd->clk_ref[c->id] > 0 &&
			    --rd->clk_ref[c->id] == 0)
				add_write(rd, c->reg, ~(1u << c->bit), 0);
		} else {
			const h3_rst_t *r = rst_find(rd, s->id[e]);

			if (r != NULL && rd->rst_ref[r->id] > 0 &&
			    --rd->rst_ref[r->id] == 0)
				add_write(rd, r->reg, ~(1u << r->bit), 0);
		}
	}
	s->held = 0;
}

/* attach_req: check the grant and take it (both services) */
static udi_status_t
plan_attach(h3_rdata_t *rd, udi_ubit8_t count, udi_x_res_spec_t *spec,
	    int is_clk)
{
	h3_slot_t *s = cur_slot(rd);
	int e, f;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (e = 0; e < count; e++) {
		udi_ubit32_t n = spec[e].cell[0];

		if (spec[e].ncells != 1 || spec[e].index == 0xFF)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (is_clk ? n >= rd->soc->clk_number &&
		    (n > 0xFF || clk_find(rd, (udi_ubit8_t)n) == NULL) :
		    n >= rd->soc->rst_number)
			return UDI_STAT_NOT_UNDERSTOOD;
		for (f = 0; f < e; f++)
			if (spec[f].index == spec[e].index)
				return UDI_STAT_NOT_UNDERSTOOD;
	}
	for (e = 0; e < count; e++) {
		s->idx[e] = spec[e].index;
		s->id[e] = (udi_ubit8_t)spec[e].cell[0];
	}
	s->count = count;
	s->held = 0;
	s->attached = TRUE;
	return UDI_OK;
}

/* SET_RATE of a module clock: the best (parent, N, M) not above want */
static udi_ubit32_t
mod_best(h3_rdata_t *rd, udi_ubit32_t want, udi_ubit32_t *field)
{
	udi_ubit32_t par[2], best = 0, r;
	udi_ubit32_t sel, n, m;

	par[0] = rd->hosc;
	par[1] = clk_rate(rd, rd->soc->mod[0]);
	for (sel = 0; sel < 2; sel++)
		for (n = 0; n < 4; n++)
			for (m = 1; m <= 16; m++) {
				r = (par[sel] >> n) / m;
				if (r <= want && r > best) {
					best = r;
					*field = sel << 24 | n << 16 | (m - 1);
				}
			}
	return best;
}

/* the PLL that SET_RATE uses runs and is stable, as far as it tells */
static udi_boolean_t
periph_ready(h3_rdata_t *rd)
{
	udi_ubit32_t v = rd->snap[S_PLL_PERIPH0];

	return (v >> 31) != 0 &&
		(rd->soc->lock == 0 || ((v >> rd->soc->lock) & 1) != 0);
}

static udi_status_t
plan_clk(h3_rdata_t *rd, udi_x_clk_req_cb_t *cb)
{
	h3_slot_t *s = cur_slot(rd);
	int e = entry_of(s, cb->index);
	const h3_clk_t *c;
	udi_ubit8_t mine;
	udi_ubit32_t field = 0, best;

	if (cb->op < UDI_X_CLK_OP_ENABLE || cb->op > UDI_X_CLK_OP_SET_PHASE)
		return UDI_STAT_NOT_SUPPORTED;
	/* flags are reserved; 0x01 was 0.91's withdrawn QUERY flag */
	if (cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (e < 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->ans_idx = (udi_ubit8_t)e;
	c = clk_find(rd, s->id[e]);
	if (c == NULL || c->kind == K_PHASE)
		return UDI_STAT_NOT_SUPPORTED;
	mine = (udi_ubit8_t)((s->held >> e) & 1);
	switch (cb->op) {
	case UDI_X_CLK_OP_ENABLE:
		if (c->kind != K_GATE && c->kind != K_MOD) {
			if (is_pll(c))
				return UDI_STAT_NOT_SUPPORTED;
			return UDI_OK;	/* bus clocks, oscillators: always on */
		}
		if (!mine) {
			s->held |= (udi_ubit8_t)(1u << e);
			if (rd->clk_ref[c->id]++ == 0)
				add_write(rd, c->reg, ~0u, 1u << c->bit);
		}
		return UDI_OK;
	case UDI_X_CLK_OP_DISABLE:
		if (c->kind != K_GATE && c->kind != K_MOD) {
			if (is_pll(c))
				return UDI_STAT_NOT_SUPPORTED;
			return UDI_OK;
		}
		if (mine) {
			s->held &= (udi_ubit8_t)~(1u << e);
			if (--rd->clk_ref[c->id] == 0)
				add_write(rd, c->reg, ~(1u << c->bit), 0);
		}
		return UDI_OK;
	case UDI_X_CLK_OP_GET_RATE:
		return UDI_OK;
	case UDI_X_CLK_OP_GET_PHASE:
	case UDI_X_CLK_OP_SET_PHASE:
		/* MMC output/sample phases: not modelled (CLK_RESET O3) */
		return UDI_STAT_NOT_SUPPORTED;
	default:		/* SET_RATE, ROUND_RATE */
		if (c->kind != K_MOD)
			return UDI_STAT_NOT_SUPPORTED;
		/* shared: changing it would change it under the other
		 * holder (udi_x_clk.h; BUSY is only for max_req) */
		if (cb->op == UDI_X_CLK_OP_SET_RATE &&
		    rd->clk_ref[c->id] > mine)
			return UDI_STAT_INVALID_STATE;
		best = mod_best(rd, cb->rate, &field);
		if (best == 0)
			return UDI_STAT_RESOURCE_UNAVAIL;
		if (cb->op == UDI_X_CLK_OP_ROUND_RATE) {
			rd->ans_rate = best;
			rd->ans_rate_set = TRUE;
			return UDI_OK;
		}
		/* source, N, M; keep the gate and the phase fields */
		add_write(rd, c->reg, ~(0x03030000u | 0xFu), field);
		if ((field >> 24) == 1 && !periph_ready(rd)) {
			/* the PLL first; if it fails, the clock stays */
			rd->locked_w = rd->w[--rd->nw];
			add_write(rd, S_PLL_PERIPH0, ~0u, 0x80000000u);
			rd->need_lock = TRUE;
		}
		return UDI_OK;
	}
}

static udi_status_t
plan_rst(h3_rdata_t *rd, udi_x_reset_req_cb_t *cb)
{
	h3_slot_t *s = cur_slot(rd);
	int e = entry_of(s, cb->index);
	const h3_rst_t *r;
	udi_ubit8_t mine;

	if (cb->op != UDI_X_RESET_OP_ASSERT &&
	    cb->op != UDI_X_RESET_OP_DEASSERT &&
	    cb->op != UDI_X_RESET_OP_STATUS)
		return UDI_STAT_NOT_SUPPORTED;	/* 3 too: 0.90's PULSE */
	if (e < 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->ans_idx = (udi_ubit8_t)e;
	r = rst_find(rd, s->id[e]);
	if (r == NULL || r->reg == H3_RST_PROTECTED)
		return UDI_STAT_NOT_SUPPORTED;
	mine = (udi_ubit8_t)((s->held >> e) & 1);
	switch (cb->op) {
	case UDI_X_RESET_OP_DEASSERT:
		if (!mine) {
			s->held |= (udi_ubit8_t)(1u << e);
			if (rd->rst_ref[r->id]++ == 0)
				add_write(rd, r->reg, ~0u, 1u << r->bit);
		}
		return UDI_OK;
	case UDI_X_RESET_OP_ASSERT:
		if (mine) {
			s->held &= (udi_ubit8_t)~(1u << e);
			if (--rd->rst_ref[r->id] == 0)
				add_write(rd, r->reg, ~(1u << r->bit), 0);
		}
		return UDI_OK;
	default:		/* STATUS */
		return UDI_OK;
	}
}

static void
engine_plan(h3_rdata_t *rd)
{
	udi_cb_t *gcb = rd->cur.cb;

	switch (rd->cur.kind) {
	case Q_CLK_ATTACH: {
		udi_x_clk_attach_cb_t *a = UDI_MCB(gcb, udi_x_clk_attach_cb_t);

		rd->status = plan_attach(rd, a->count, a->spec, TRUE);
		break;
	}
	case Q_RST_ATTACH: {
		udi_x_reset_attach_cb_t *a =
			UDI_MCB(gcb, udi_x_reset_attach_cb_t);

		rd->status = plan_attach(rd, a->count, a->spec, FALSE);
		break;
	}
	case Q_CLK_DETACH:
	case Q_RST_DETACH:
	case Q_CLOSED:
	case Q_RELEASE:
		plan_release(rd, rd->cur.slot);
		rd->slot[rd->cur.slot].attached = FALSE;
		rd->slot[rd->cur.slot].count = 0;
		rd->status = UDI_OK;
		break;
	case Q_CLK_REQ:
		rd->status = plan_clk(rd, UDI_MCB(gcb, udi_x_clk_req_cb_t));
		break;
	default:
		rd->status = plan_rst(rd, UDI_MCB(gcb, udi_x_reset_req_cb_t));
		break;
	}
	rd->wi = 0;
	if (rd->nw == 0) {
		engine_next(rd);	/* answer from the first snapshot */
		return;
	}
	rd->phase = E_WRITE;
	do_write(rd, &rd->w[rd->wi++]);
}

static void
lock_timer(udi_cb_t *gcb)
{
	h3_rdata_t *rd = gcb->context;

	do_snap(rd, E_SNAP2);
}

/* the bind header of an attach ack (META_CATALOGUE.md 1.2) */
#define ATTACH_HDR(cb, nreq) do { \
	(cb)->max_req = (nreq); \
	(cb)->n_ind = 0; \
	(cb)->instance_flags = 0; \
} while (0)

/* the answer (from rd->snap) and the next request */
static void
engine_answer(h3_rdata_t *rd)
{
	udi_cb_t *gcb = rd->cur.cb;
	h3_slot_t *s = cur_slot(rd);
	udi_status_t st = rd->status;

	switch (rd->cur.kind) {
	case Q_CLK_ATTACH:
		ATTACH_HDR(UDI_MCB(gcb, udi_x_clk_attach_cb_t),
			   H3_NQ_REQ / (2 * H3_NSLOT));	/* shared by all
							   2 * H3_NSLOT channels */
		udi_x_clk_attach_ack(UDI_MCB(gcb, udi_x_clk_attach_cb_t), st);
		break;
	case Q_RST_ATTACH:
		ATTACH_HDR(UDI_MCB(gcb, udi_x_reset_attach_cb_t),
			   H3_NQ_REQ / (2 * H3_NSLOT));	/* shared by all
							   2 * H3_NSLOT channels */
		udi_x_reset_attach_ack(UDI_MCB(gcb, udi_x_reset_attach_cb_t),
				       st);
		break;
	case Q_CLK_DETACH:
		udi_x_clk_detach_ack(UDI_MCB(gcb, udi_x_clk_attach_cb_t));
		break;
	case Q_RST_DETACH:
		udi_x_reset_detach_ack(UDI_MCB(gcb, udi_x_reset_attach_cb_t));
		break;
	case Q_CLOSED:
		udi_channel_event_complete(UDI_MCB(gcb,
					   udi_channel_event_cb_t), UDI_OK);
		break;
	case Q_RELEASE:
		udi_enumerate_ack(UDI_MCB(gcb, udi_enumerate_cb_t),
				  UDI_ENUMERATE_RELEASED, 0);
		break;
	case Q_CLK_REQ: {
		udi_x_clk_req_cb_t *cb = UDI_MCB(gcb, udi_x_clk_req_cb_t);

		if (st == UDI_OK) {
			udi_ubit8_t id = s->id[rd->ans_idx];

			cb->state = clk_running(rd, id);
			cb->rate = rd->ans_rate_set ? rd->ans_rate :
				clk_rate(rd, id);
		}
		udi_x_clk_ack(cb, st);
		break;
	}
	default: {
		udi_x_reset_req_cb_t *cb = UDI_MCB(gcb, udi_x_reset_req_cb_t);

		if (st == UDI_OK) {
			const h3_rst_t *r = rst_find(rd, s->id[rd->ans_idx]);

			cb->state = (udi_ubit8_t)!((rd->snap[r->reg] >>
						    r->bit) & 1);
		}
		udi_x_reset_ack(cb, st);
		break;
	}
	}
}

/* called with a fresh snapshot (E_SNAP2) or after planning without
 * writes: answer, then start the next request */
static void
engine_next(h3_rdata_t *rd)
{
	if (rd->need_lock && rd->status == UDI_OK) {
		/* a PLL without a lock bit: one wait, longer than any lock
		 * time that the manuals of the others give */
		if (periph_ready(rd) && (rd->soc->lock != 0 || rd->tries > 0)) {
			rd->need_lock = FALSE;
			rd->w[0] = rd->locked_w;
			rd->nw = rd->wi = 1;
			rd->phase = E_WRITE;
			do_write(rd, &rd->w[0]);
			return;
		}
		if (rd->tries++ < H3_LOCK_TRIES) {
			udi_time_t t;

			t.seconds = 0;
			t.nanoseconds = 1000000;
			rd->phase = E_LOCK;
			udi_timer_start(lock_timer, rd->tmr_gcb, t);
			return;
		}
		udi_debug_printf("h3ccu: PLL_PERIPH0 did not lock\n");
		rd->status = UDI_STAT_HW_PROBLEM;
	}
	engine_answer(rd);
	rd->phase = E_IDLE;
	rd->cur.cb = NULL;
	if (rd->q_len > 0) {
		h3_q_t *q = &rd->q[rd->q_head];

		rd->cur = *q;
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % H3_NQ);
		rd->q_len--;
		rd->nw = 0;
		rd->need_lock = FALSE;
		rd->tries = 0;
		rd->ans_rate_set = FALSE;
		rd->ans_idx = 0;
		do_snap(rd, E_SNAP1);
		return;
	}
	teardown_try(rd);
}

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	h3_rdata_t *rd = gcb->context;
	int i;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		rd->status = UDI_STAT_HW_PROBLEM;
	switch (rd->phase) {
	case E_SNAP1:
	case E_SNAP2:
		for (i = 0; i < S_N; i++)
			rd->snap[i] = rd->mem[CELL(C_SNAP + i) / 4];
		if (rd->phase == E_SNAP1 && st == UDI_OK) {
			engine_plan(rd);
			return;
		}
		engine_next(rd);
		return;
	case E_WRITE:
		if (rd->wi < rd->nw) {
			do_write(rd, &rd->w[rd->wi++]);
			return;
		}
		do_snap(rd, E_SNAP2);
		return;
	default:
		return;
	}
}

/* queue a request; start it if idle */
static void
enqueue(h3_rdata_t *rd, udi_cb_t *cb, udi_ubit8_t kind, udi_ubit8_t slot)
{
	h3_q_t *q;

	if (rd->q_len >= H3_NQ_REQ && (kind == Q_CLK_REQ ||
					kind == Q_RST_REQ)) {
		/* consumers with dozens of cbs in flight: refuse */
		if (kind == Q_CLK_REQ)
			udi_x_clk_ack(UDI_MCB(cb, udi_x_clk_req_cb_t),
				      UDI_STAT_BUSY);
		else
			udi_x_reset_ack(UDI_MCB(cb, udi_x_reset_req_cb_t),
					UDI_STAT_BUSY);
		return;
	}
	if (rd->q_len >= H3_NQ) {
		/* cannot happen: at most 3 of these per slot */
		udi_debug_printf("h3ccu: queue overflow (kind %u)\n",
				 (unsigned)kind);
		return;
	}
	q = &rd->q[(rd->q_head + rd->q_len) % H3_NQ];
	q->cb = cb;
	q->kind = kind;
	q->slot = slot;
	rd->q_len++;
	if (rd->phase == E_IDLE && rd->cur.cb == NULL) {
		/* start it through the common path */
		rd->cur.cb = NULL;
		rd->q_len--;
		rd->cur = *q;
		rd->nw = 0;
		rd->need_lock = FALSE;
		rd->tries = 0;
		rd->ans_rate_set = FALSE;
		rd->ans_idx = 0;
		do_snap(rd, E_SNAP1);
	}
}

/* ---- provider ops ------------------------------------------------------- */

static udi_ubit8_t
chan_slot(udi_cb_t *gcb)
{
	h3_chan_t *ch = gcb->context;

	return (udi_ubit8_t)(ch->c.child_ID % (2 * H3_NSLOT));
}

static void
h3_child_event_ind(udi_channel_event_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;
	h3_rdata_t *rd = ch->c.rdata;

	if (cb->event == UDI_CHANNEL_CLOSED) {
		/* the consumer died without detaching: drop its holds */
		enqueue(rd, UDI_GCB(cb), Q_CLOSED, chan_slot(UDI_GCB(cb)));
		return;
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
h3_clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_CLK_VERSION) {
		cb->meta_version = UDI_X_CLK_VERSION;
		ATTACH_HDR(cb, 0);
		udi_x_clk_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	enqueue(ch->c.rdata, UDI_GCB(cb), Q_CLK_ATTACH, chan_slot(UDI_GCB(cb)));
}

static void
h3_clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->c.rdata, UDI_GCB(cb), Q_CLK_DETACH, chan_slot(UDI_GCB(cb)));
}

static void
h3_clk_req(udi_x_clk_req_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->c.rdata, UDI_GCB(cb), Q_CLK_REQ, chan_slot(UDI_GCB(cb)));
}

static void
h3_rst_attach_req(udi_x_reset_attach_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_RESET_VERSION) {
		cb->meta_version = UDI_X_RESET_VERSION;
		ATTACH_HDR(cb, 0);
		udi_x_reset_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	enqueue(ch->c.rdata, UDI_GCB(cb), Q_RST_ATTACH, chan_slot(UDI_GCB(cb)));
}

static void
h3_rst_detach_req(udi_x_reset_attach_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->c.rdata, UDI_GCB(cb), Q_RST_DETACH, chan_slot(UDI_GCB(cb)));
}

static void
h3_rst_req(udi_x_reset_req_cb_t *cb)
{
	h3_chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->c.rdata, UDI_GCB(cb), Q_RST_REQ, chan_slot(UDI_GCB(cb)));
}

/* ---- bind to the platform bus ---------------------------------------------- */

static void
bind_done(h3_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
bind_snap_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	h3_rdata_t *rd = gcb->context;
	int i;

	(void)buf;
	(void)result;
	for (i = 0; i < S_N; i++)
		rd->snap[i] = rd->mem[CELL(C_SNAP + i) / 4];
	udi_debug_printf("h3ccu: %s, hosc %u Hz, peripheral PLL %u Hz%s, "
			 "APB %u and %u Hz\n", rd->soc->name,
			 (unsigned)rd->hosc,
			 (unsigned)clk_rate(rd, rd->soc->periph),
			 (rd->snap[S_PLL_PERIPH0] >> 31) ? "" : " (off)",
			 (unsigned)clk_rate(rd, rd->soc->apb[0]),
			 (unsigned)clk_rate(rd, rd->soc->apb[1]));
	rd->bound = st == UDI_OK;
	rd->phase = E_IDLE;
	bind_done(rd, st == UDI_OK ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	h3_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_pio_trans(bind_snap_done, rd->io_gcb, rd->pio, 0, NULL, rd->mem);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	h3_rdata_t *rd = gcb->context;
	int i;

	rd->mem = mem;
	for (i = 0; i < S_N; i++)
		rd->mem[CELL(C_REGS + i) / 4] = rd->soc->regs[i];
	udi_pio_map(bind_pio_got, gcb, H_REGSET, 0, H_REGLEN, h3_pio,
		    NELEM(h3_pio), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	h3_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, H_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tmr_gcb = new_cb;
	udi_mem_alloc(bind_mem_got, gcb, H_MEMSIZE, 0);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	h3_rdata_t *rd = gcb->context;

	rd->hosc = H3_HOSC_DEFAULT;
	if (type == UDI_ATTR_UBIT32 && len == 4 && UDI_ATTR32_GET(rd->attr))
		rd->hosc = UDI_ATTR32_GET(rd->attr);
	udi_cb_alloc(bind_gcb_got, gcb, H_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_compat_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	h3_rdata_t *rd = gcb->context;
	const h3_soc_t *soc = h3_socs;

	while (soc < &h3_socs[NELEM(h3_socs) - 1] &&
	       (type != UDI_ATTR_STRING || len == 0 ||
		udi_strcmp((char *)rd->attr, soc->compatible) != 0))
		soc++;
	rd->soc = soc;
	/* hosc: the rate of the CCU node's first `clocks' entry */
	udi_instance_attr_get(bind_attr_got, gcb, "plat_clock_frequency", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
h3_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	h3_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_done(rd, st);
		return;
	}
	udi_instance_attr_get(bind_compat_got, UDI_GCB(cb), "compatible", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
h3_bus_event_ind(udi_channel_event_cb_t *cb)
{
	h3_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_BOUND) {
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
h3_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	h3_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
h3_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never attaches */
}

static void
h3_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------- */

/* UDI_DMGMT_UNBIND: the slots are gone (the MA unbinds children
 * first); once the engine is idle free everything and unbind */
static void
teardown_try(h3_rdata_t *rd)
{
	udi_bus_bind_cb_t *b = rd->bind_cb;

	if (rd->unbind_mgmt == NULL || rd->phase != E_IDLE ||
	    rd->cur.cb != NULL || rd->q_len != 0 || b == NULL)
		return;
	rd->bind_cb = NULL;
	rd->bound = FALSE;
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->tmr_gcb);
	rd->io_gcb = rd->tmr_gcb = NULL;
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_bus_unbind_req(b);
}

static void
h3_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
h3_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	h3_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t n;
	char loc[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->bound || rd->enum_pos >= 2 * H3_NSLOT) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		n = rd->enum_pos++;
		attr_str(a++, "identifier",
			 n < H3_NSLOT ? "x_clk_slot" : "x_reset_slot");
		loc[0] = (char)('0' + n % H3_NSLOT);
		loc[1] = '\0';
		attr_str(a++, "address_locator", loc);
		udi_strcpy(a->attr_name, "x_res_slot");
		UDI_ATTR32_SET(a->attr_value, n % H3_NSLOT);
		a->attr_length = 4;
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = n;
		rd->slot[n].attached = FALSE;
		rd->slot[n].count = 0;
		rd->slot[n].held = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
				  n < H3_NSLOT ? H_OPS_CLK : H_OPS_RST);
		return;
	case UDI_ENUMERATE_RELEASE:
		/* a consumer instance is gone: drop what it held */
		if (cb->child_ID < 2 * H3_NSLOT) {
			enqueue(rd, UDI_GCB(cb), Q_RELEASE,
				(udi_ubit8_t)cb->child_ID);
			return;
		}
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:	/* NEW, DIRECTED: no hot-plugged slots */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
h3_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	h3_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bind_cb == NULL ||
	    rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
h3_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t h3_mgmt_ops = {
	h3_usage_ind,
	h3_enumerate_req,
	h3_devmgmt_req,
	h3_final_cleanup_req
};

static udi_bus_device_ops_t h3_bus_ops = {
	h3_bus_event_ind,
	h3_bus_bind_ack,
	h3_bus_unbind_ack,
	h3_intr_attach_ack,
	h3_intr_detach_ack
};

static udi_x_clk_provider_ops_t h3_clk_ops = {
	h3_child_event_ind,
	h3_clk_attach_req,
	h3_clk_detach_req,
	h3_clk_req
};

static udi_x_reset_provider_ops_t h3_rst_ops = {
	h3_child_event_ind,
	h3_rst_attach_req,
	h3_rst_detach_req,
	h3_rst_req
};

static udi_ubit8_t h3_flags[8] = { 0 };

static udi_primary_init_t h3_primary_init = {
	&h3_mgmt_ops,
	h3_flags,
	0,			/* mgmt scratch */
	3,			/* enumeration attrs per child */
	sizeof (h3_rdata_t),
	0,
	0
};

static udi_ops_init_t h3_ops_init_list[] = {
	{ H_OPS_BUS, H_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&h3_bus_ops, h3_flags },
	{ H_OPS_CLK, H_META_CLK, UDI_X_CLK_PROVIDER_OPS_NUM,
	  sizeof (h3_chan_t), (udi_ops_vector_t *)&h3_clk_ops, h3_flags },
	{ H_OPS_RST, H_META_RST, UDI_X_RESET_PROVIDER_OPS_NUM,
	  sizeof (h3_chan_t), (udi_ops_vector_t *)&h3_rst_ops, h3_flags },
	{ 0 }
};

static udi_cb_init_t h3_cb_init_list[] = {
	{ H_CB_BIND, H_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ H_CB_GCB, 0, 0, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&h3_primary_init,
	NULL,
	h3_ops_init_list,
	h3_cb_init_list,
	NULL,
	NULL
};
