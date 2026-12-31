/*
 * drivers/udi_sdmmc/sdmmc.c -- SD/MMC slot driver: the client of one
 * udi_x_mmc (0.9 draft) host slot, and the provider of one udi_x_blk
 * (0.9 draft) block device for the card in it.
 *
 * Written from the SD Physical Layer Simplified Specification and JEDEC
 * JESD84 (eMMC); no code was ported (PROVENANCE.md).  The udi_x_blk side
 * follows drivers/udi_sd.
 *
 * Model.  At bind the driver binds to its host slot (udi_x_mmc_bind_req),
 * initialises the card if one is present, then completes the parent
 * bind; one child (blk_kind "disk") is enumerated whether or not a card
 * is in the slot, like a card reader: F_REMOVABLE unless the slot is
 * CAP_NONREMOVABLE, F_NO_MEDIUM and 0 blocks without a usable card.
 *
 * Card initialisation (one command at a time, each carrying the slot
 * generation it started under):
 *   power on (3.3 V window), 400 kHz, 1 bit; CMD0; CMD8 0x1AA (no answer:
 *   SD 1.x or MMC); CMD55+ACMD41 every 10 ms for up to 1 s (HCS if CMD8
 *   answered); no answer to CMD55/ACMD41: MMC, CMD0 + CMD1 (sector mode
 *   bit) every 10 ms for up to 1 s; CMD2 (CID); CMD3 (SD: card publishes
 *   the RCA; MMC: RCA 1); CMD9 (CSD); CMD7 (select); 25 MHz (MMC: 20 or
 *   26 MHz); CMD16 512 when byte-addressed.
 *   SD: ACMD51 (SCR: widths, CMD23); ACMD6 4-bit when card and host can;
 *   CMD6 switch to high speed when the host has CAP_SD_HS (50 MHz).
 *   MMC >= 4.0: CMD8 EXT_CSD (SEC_COUNT, CARD_TYPE, TRIM); CMD6 bus width
 *   8 or 4 per host caps, verified by reading EXT_CSD again at the new
 *   width (narrower on failure); CMD6 HS_TIMING when CAP_MMC_HS, checked
 *   with CMD13 (SWITCH_ERROR), 52 or 26 MHz.
 *   A failed initialisation leaves the slot powered off and the device
 *   without medium until the slot generation changes; it is logged once.
 *
 * I/O: 512-byte blocks, SDMMC_QD requests accepted, one command at a time
 * to the host.  READ: CMD17/CMD18; WRITE: CMD24/CMD25, then CMD13 until
 * READY_FOR_DATA in TRAN (bounded, 3 s, timers between polls).  Multiple
 * block transfers use DATA_F_SET_COUNT (CMD23) when host and card both
 * can, else DATA_F_STOP (CMD12).  max_transfer = min(host max_blocks,
 * 128), so a request always maps 1:1 onto one data command and the
 * client's buffer travels as it is.  Bus errors are retried (3 times)
 * after CMD13 shows the card back in TRAN (CMD12 if it is still in a
 * data state).  FLUSH succeeds at once (no cache is enabled: a write is
 * acked once the card has left the programming state); FUA is therefore
 * implicit.  DISCARD: SD CMD32/33/38, MMC CMD35/36/38 with the TRIM
 * argument when EXT_CSD says TRIM is supported.
 *
 * Card changes: an EV_CARD event with a new generation or without
 * ST_PRESENT, or a command answered NO_CARD/CARD_CHANGED, ends whatever
 * runs (request: NO_MEDIUM; init: abandoned), fails the queue
 * (NO_MEDIUM, or MEDIA_CHANGED for a stale media_gen), bumps media_gen,
 * sends EV_CHANGED and powers the slot off; a present card with a new
 * generation is then initialised (media_gen bumped, EV_CHANGED again).
 * Requests arriving meanwhile wait in the queue.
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
#define UDI_VERSION 0x101
#endif
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION 0x091
#endif
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_mmc.h>
#include <udi_x_blk.h>
#include "sdmmc_reg.h"

#define SDMMC_MMC_META		1
#define SDMMC_BLK_META		2

#define SDMMC_OPS_MMC		1
#define SDMMC_OPS_BLK		2

#define SDMMC_CB_INFO		1	/* udi_x_mmc bind/unbind */
#define SDMMC_CB_CMD		2
#define SDMMC_CB_IOS		3
#define SDMMC_CB_EVENT		4	/* udi_x_blk event */
#define SDMMC_CB_GCB		5	/* timer */

#define SDMMC_BS		512
#define SDMMC_QD		8	/* requests accepted from the client */
#define SDMMC_MAX_XFER		128	/* blocks per READ/WRITE, at most */
#define SDMMC_MAX_DISCARD	8192	/* blocks per DISCARD */
#define SDMMC_RETRIES		3
#define SDMMC_STOPS		3	/* CMD12s while recovering */
#define SDMMC_OCR_POLL_MS	10
#define SDMMC_OCR_POLLS		100	/* x 10 ms = 1 s */
#define SDMMC_RCA_TRIES		4
#define SDMMC_WRITE_MS		3000	/* programming, after a write */
#define SDMMC_ERASE_MS		60000	/* erase busy + programming */
#define SDMMC_PRG_POLLS		300	/* x 10 ms, while recovering */
#define SDMMC_NLOG		8

#define HZ_INIT			400000UL
#define HZ_SD_DS		25000000UL
#define HZ_SD_HS		50000000UL
#define HZ_MMC_LEGACY		20000000UL
#define HZ_MMC_26		26000000UL
#define HZ_MMC_52		52000000UL

/* what runs on the slot (at most one thing) */
enum { ACT_NONE, ACT_INIT, ACT_IO, ACT_POWER };

/* the card */
enum { CS_NONE, CS_READY };

/* init steps */
enum {
	I_POWER, I_CMD0, I_CMD8, I_CMD55, I_ACMD41, I_MMC_CMD0, I_CMD1,
	I_CMD2, I_CMD3, I_CMD9, I_CMD7, I_CLK, I_CMD16,
	I_SCR55, I_SCR, I_BW55, I_ACMD6, I_BW_IOS, I_SW_HS, I_HS_IOS,
	I_EXTCSD, I_MMC_PC, I_MMC_PC_CHECK, I_MMC_BW, I_MMC_BW_IOS, I_MMC_BW_CHECK,
	I_MMC_HS, I_MMC_HS_CHECK, I_MMC_HS_IOS, I_MMC_FINAL,
	I_MMC_BW_STATUS
};

/* request phases */
enum {
	P_XFER, P_WPOLL, P_RCHK, P_RSTOP, P_E1, P_E2, P_E3
};

struct sdmmc_rdata;
typedef void sdmmc_tick_t(struct sdmmc_rdata *rd);

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct sdmmc_rdata *rd;
	udi_ubit32_t	child_ID;
} sdmmc_chan_t;

typedef struct sdmmc_rdata {
	udi_init_context_t init_context;

	/* ---- the host slot (udi_x_mmc) ---- */
	udi_cb_t	*bound_cb;	/* parent BOUND: completed once the
					   first card init has settled */
	udi_x_mmc_info_cb_t *mcb;	/* bind/unbind cb */
	udi_x_mmc_cmd_cb_t *cmd;
	udi_x_mmc_ios_cb_t *ios;
	udi_cb_t	*timer_cb;
	sdmmc_tick_t	*tick_fn;
	udi_buf_path_t	path;
	int		have_path;
	int		mbound;		/* bind_ack OK, no unbind_ack yet */
	int		munbinding;	/* unbind_req sent */
	int		cmd_busy, ios_busy, timer_armed;
	int		kicking, rekick;
	udi_ubit32_t	caps, ocr_avail, f_min, f_max, max_blocks;
	udi_ubit16_t	max_blk_len;
	udi_ubit8_t	hst;		/* the slot's state, latest known */
	udi_ubit8_t	vdd;
	udi_ubit32_t	hgen;		/* the slot's generation, latest */
	udi_ubit32_t	done_gen;	/* generation dealt with (init done,
					   failed, or the slot was empty) */
	int		powered;
	int		lost;		/* NO_CARD / CARD_CHANGED seen */
	int		act;

	/* ---- the card ---- */
	int		cstate;
	udi_ubit32_t	card_gen;	/* generation the card was set up
					   under; every command carries it */
	int		istep, itries, ipolls;
	int		is_mmc, sd2, sd_seen, hc;
	udi_ubit32_t	ocr, rca;
	udi_ubit32_t	cid[4], csd[4];
	udi_ubit8_t	scr[SCR_LEN];
	udi_ubit8_t	sw[SD_SWITCH_LEN];
	int		mmc_vers, sd_spec;
	udi_ubit8_t	ext_rev, ext_type, ext_feat;
	udi_ubit32_t	sec_count;
	int		width, timing, mmc_w;
	int		legacy;		/* 26 MHz at most */
	unsigned	pclass;		/* the power class to set */
	int		narrow;	/* 8 lines failed: stay at 1 bit */
	int		restart;	/* begin again after this request */
	udi_ubit32_t	clock;
	int		cmd23, csd_wp, can_discard, wp_seen;
	udi_ubit32_t	blocks;
	udi_ubit32_t	mxfer;		/* max_transfer */
	char		type[8];
	char		pnm[8];
	char		ident[UDI_X_BLK_IDENT_LEN + 1];

	/* ---- the block device (udi_x_blk) ---- */
	udi_ubit32_t	gen;		/* media_gen */
	int		bound;		/* child bound */
	int		gone;
	udi_x_blk_event_cb_t *ev_cb;
	int		ev_out;
	udi_ubit8_t	ev_pending;
	udi_x_blk_info_cb_t *cunbind;
	udi_x_blk_io_cb_t *q[SDMMC_QD];
	int		qh, qn;
	int		outstanding;	/* accepted, not yet acked */
	udi_enumerate_cb_t *enum_new;
	udi_mgmt_cb_t	*unbind_mgmt;

	/* the request on the slot */
	udi_x_blk_io_cb_t *cur;
	int		phase, tries, stops, polls;
	udi_ubit32_t	poll_ms, poll_limit;
	udi_status_t	err;
	udi_ubit32_t	xdone;
	udi_buf_t	*pbuf;		/* data buffer parked during CMD13 */
	unsigned	n_logged;
} sdmmc_rdata_t;

static void kick(sdmmc_rdata_t *rd);
static void init_ack(sdmmc_rdata_t *rd, udi_status_t st);
static void io_ack(sdmmc_rdata_t *rd, udi_status_t st);
static void try_child_unbind(sdmmc_rdata_t *rd);

/* ---- small helpers ----------------------------------------------------- */

/* bits start..start+len-1 of a 128-bit register in resp[] order */
static udi_ubit32_t
reg_bits(const udi_ubit32_t *r, int start, int len)
{
	udi_ubit32_t v = 0;
	int i, b;

	for (i = len - 1; i >= 0; i--) {
		b = start + i;
		v = (v << 1) | ((r[3 - b / 32] >> (b % 32)) & 1);
	}
	return v;
}

static udi_ubit32_t
umin(udi_ubit32_t a, udi_ubit32_t b)
{
	return a < b ? a : b;
}

static sdmmc_rdata_t *
rd_of_chan(udi_cb_t *gcb)
{
	return ((sdmmc_chan_t *)gcb->context)->rd;
}

static int
present(sdmmc_rdata_t *rd)
{
	return (rd->hst & UDI_X_MMC_ST_PRESENT) != 0 ||
	       (rd->caps & UDI_X_MMC_CAP_NONREMOVABLE) != 0;
}

/*
 * Must what runs on the slot stop?  0: no; else the udi_x_blk status for
 * a request in flight.
 */
static udi_status_t
stop_reason(sdmmc_rdata_t *rd)
{
	if (rd->unbind_mgmt != NULL)
		return UDI_STAT_NOT_RESPONDING;
	if (rd->lost || rd->hgen != rd->card_gen || !present(rd))
		return UDI_X_BLK_STAT_NO_MEDIUM;
	return UDI_OK;
}

static int
card_wp(sdmmc_rdata_t *rd)
{
	return rd->csd_wp || ((rd->caps & UDI_X_MMC_CAP_WP) &&
			      (rd->hst & UDI_X_MMC_ST_WP));
}

/* ---- timer -------------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	sdmmc_rdata_t *rd = gcb->context;

	rd->timer_armed = 0;
	rd->tick_fn(rd);
}

static void
timer_start(sdmmc_rdata_t *rd, udi_ubit32_t ms, sdmmc_tick_t *fn)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->tick_fn = fn;
	rd->timer_armed = 1;
	udi_timer_start(tick, rd->timer_cb, t);
}

/* run the pending tick now (its function sees stop_reason) */
static void
timer_wake(sdmmc_rdata_t *rd)
{
	if (!rd->timer_armed)
		return;
	udi_timer_cancel(rd->timer_cb);
	rd->timer_armed = 0;
	rd->tick_fn(rd);
}

/* ---- commands and bus parameters to the host ---------------------------- */

static void
cmd_go(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_mmc_cmd_cb_t *c = UDI_MCB(gcb, udi_x_mmc_cmd_cb_t);

	c->data_buf = buf;
	udi_x_mmc_cmd_req(c);
}

/*
 * Send one command.  DATA_WRITE: cmd->data_buf is the caller's buffer of
 * exactly blocks * blksz bytes.  DATA_READ: whatever cmd->data_buf holds
 * is resized to blocks * blksz.  DATA_NONE: a buffer left in cmd is freed
 * (callers park data they still need in rd->pbuf first).
 */
static void
cmd_send(sdmmc_rdata_t *rd, udi_ubit8_t op, udi_ubit32_t arg, udi_ubit8_t rsp,
	 udi_ubit8_t data, udi_ubit16_t blksz, udi_ubit32_t blocks,
	 udi_ubit8_t flags, udi_ubit32_t timeout_ms)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;
	udi_buf_t *b = c->data_buf;
	udi_size_t len;

	c->data = data;
	c->data_flags = flags;
	c->opcode = op;
	c->resp_type = rsp;
	c->arg = arg;
	c->blksz = data != UDI_X_MMC_DATA_NONE ? blksz : 0;
	c->reserved = 0;
	c->blocks = data != UDI_X_MMC_DATA_NONE ? blocks : 0;
	c->sbc_arg = (flags & UDI_X_MMC_DATA_F_SET_COUNT) ? blocks : 0;
	c->timeout_ms = timeout_ms;
	c->slot_gen = rd->card_gen;
	c->resp[0] = c->resp[1] = c->resp[2] = c->resp[3] = 0;
	c->done = 0;
	c->stop_resp = 0;
	c->detail = 0;
	rd->cmd_busy = 1;
	if (data == UDI_X_MMC_DATA_NONE) {
		if (b != NULL) {
			udi_buf_free(b);
			c->data_buf = NULL;
		}
		udi_x_mmc_cmd_req(c);
		return;
	}
	if (data == UDI_X_MMC_DATA_WRITE) {
		udi_x_mmc_cmd_req(c);
		return;
	}
	len = (udi_size_t)blksz * blocks;
	if (b != NULL && b->buf_size == len) {
		udi_x_mmc_cmd_req(c);
		return;
	}
	c->data_buf = NULL;
	/* may call back before it returns: nothing follows */
	udi_buf_write(cmd_go, UDI_GCB(c), NULL, len, b, 0,
		      b != NULL ? b->buf_size : 0, rd->path);
}

static void
ios_send(sdmmc_rdata_t *rd, udi_ubit8_t power, int width, int timing,
	 udi_ubit32_t clock)
{
	udi_x_mmc_ios_cb_t *c = rd->ios;

	c->power = power;
	c->vdd = power == UDI_X_MMC_POWER_ON ? rd->vdd : 0;
	c->bus_width = (udi_ubit8_t)width;
	c->timing = (udi_ubit8_t)timing;
	c->signal = UDI_X_MMC_SIGNAL_330;
	c->state = 0;
	c->reserved = 0;
	c->clock = clock;
	c->slot_gen = 0;
	rd->ios_busy = 1;
	udi_x_mmc_ios_req(c);
}

static void
power_off(sdmmc_rdata_t *rd)
{
	rd->act = ACT_POWER;
	ios_send(rd, UDI_X_MMC_POWER_OFF, 1, UDI_X_MMC_TIMING_LEGACY, 0);
}

/* the OCR bit to power the slot at: 3.3 V preferred */
static udi_ubit8_t
pick_vdd(udi_ubit32_t ocr)
{
	int b;

	if (ocr & (1UL << 21))
		return 21;
	if (ocr & (1UL << 20))
		return 20;
	for (b = 23; b >= 15; b--)
		if (ocr & (1UL << b))
			return (udi_ubit8_t)b;
	return 7;
}

static udi_ubit32_t
clk(sdmmc_rdata_t *rd, udi_ubit32_t hz)
{
	if (hz > rd->f_max)
		hz = rd->f_max;
	if (hz < rd->f_min)
		hz = rd->f_min;
	return hz;
}

/* ---- events to the block client ----------------------------------------- */

static void
send_event(sdmmc_rdata_t *rd, udi_ubit8_t ev)
{
	udi_x_blk_event_cb_t *cb;

	if (!rd->bound || rd->cunbind != NULL)
		return;
	if (rd->gone && ev != UDI_X_BLK_EV_GONE)
		return;
	if (rd->ev_out || rd->ev_cb == NULL) {
		if (rd->ev_pending != UDI_X_BLK_EV_GONE)
			rd->ev_pending = ev;
		return;
	}
	cb = rd->ev_cb;
	rd->ev_cb = NULL;
	rd->ev_out = 1;
	cb->event = ev;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	cb->media_gen = rd->gen;
	udi_x_blk_event_ind(cb);
}

static void
bump_gen(sdmmc_rdata_t *rd)
{
	rd->gen++;
	if (rd->gen == 0)
		rd->gen = 1;
}

/* the write-protect state may have moved (switch, CSD) */
static void
wp_check(sdmmc_rdata_t *rd)
{
	int wp = rd->cstate == CS_READY && card_wp(rd);

	if (wp != rd->wp_seen) {
		rd->wp_seen = wp;
		send_event(rd, UDI_X_BLK_EV_CHANGED);
	}
}

/* ---- card identification ------------------------------------------------ */

static void
make_ident(sdmmc_rdata_t *rd)
{
	int i, n, start;
	udi_ubit32_t prv, psn;

	n = rd->is_mmc ? 6 : 5;
	for (i = 0; i < n; i++) {
		char ch = (char)reg_bits(rd->cid, 96 - 8 * i, 8);

		rd->pnm[i] = ch >= 0x20 && ch < 0x7F ? ch : '?';
	}
	rd->pnm[n] = 0;
	while (n > 0 && (rd->pnm[n - 1] == ' ' || rd->pnm[n - 1] == '?'))
		rd->pnm[--n] = 0;
	start = rd->is_mmc ? 48 : 56;
	prv = reg_bits(rd->cid, start, 8);
	psn = reg_bits(rd->cid, start - 32, 32);
	if (rd->is_mmc)
		udi_strcpy(rd->type, "MMC");
	else if (!rd->hc)
		udi_strcpy(rd->type, "SDSC");
	else if (rd->blocks > 67108864UL)	/* > 32 GiB */
		udi_strcpy(rd->type, "SDXC");
	else
		udi_strcpy(rd->type, "SDHC");
	udi_memset(rd->ident, 0, sizeof rd->ident);
	udi_snprintf(rd->ident, UDI_X_BLK_IDENT_LEN, "%s %s %u.%u %08x",
		     rd->type, rd->pnm, (unsigned)(prv >> 4),
		     (unsigned)(prv & 0xF), (unsigned)psn);
	for (i = 0; i < UDI_X_BLK_IDENT_LEN; i++)
		if (rd->ident[i] != 0 &&
		    (rd->ident[i] < 0x20 || rd->ident[i] >= 0x7F))
			rd->ident[i] = '?';
}

/* CSD: capacity in 512-byte blocks, write protection; 0 if unusable */
static int
parse_csd(sdmmc_rdata_t *rd)
{
	udi_ubit32_t st = reg_bits(rd->csd, CSD_STRUCTURE);
	udi_ubit32_t bl, cs, mult;
	int shift;

	rd->csd_wp = reg_bits(rd->csd, CSD_PERM_WP) ||
		     reg_bits(rd->csd, CSD_TMP_WP);
	/*
	 * DISCARD only where it cannot touch blocks outside the range:
	 * SD with erase class 5 and, on CSD 1.0, ERASE_BLK_EN = 1 (else
	 * erase works in SECTOR_SIZE units and would take neighbours);
	 * MMC only with EXT_CSD TRIM (set after EXT_CSD is read): a card
	 * without TRIM erases whole erase groups.  (Review fixes.)
	 */
	rd->can_discard = !rd->is_mmc &&
		(reg_bits(rd->csd, CSD_CCC) & CCC_ERASE) != 0 &&
		(st != 0 || reg_bits(rd->csd, CSD_V1_ERASE_BLK_EN) != 0);
	if (rd->is_mmc)
		rd->mmc_vers = (int)reg_bits(rd->csd, CSD_MMC_SPEC_VERS);
	if (!rd->is_mmc && st == 1) {
		rd->blocks = (reg_bits(rd->csd, CSD_V2_C_SIZE) + 1) << 10;
		return 1;
	}
	if (!rd->is_mmc && st != 0)
		return 0;		/* CSD 3.0 (SDUC): not supported */
	bl = reg_bits(rd->csd, CSD_READ_BL_LEN);
	cs = reg_bits(rd->csd, CSD_V1_C_SIZE);
	mult = reg_bits(rd->csd, CSD_V1_C_SIZE_MULT);
	if (bl < 9 || bl > 11)
		return 0;
	shift = (int)(mult + 2 + bl) - 9;
	rd->blocks = (cs + 1) << shift;
	return 1;
}

/* ---- card initialisation ------------------------------------------------ */

static void init_issue(sdmmc_rdata_t *rd);

static void
icmd(sdmmc_rdata_t *rd, udi_ubit8_t op, udi_ubit32_t arg, udi_ubit8_t rsp)
{
	cmd_send(rd, op, arg, rsp, UDI_X_MMC_DATA_NONE, 0, 0, 0, 0);
}

static void
icmd_rd(sdmmc_rdata_t *rd, udi_ubit8_t op, udi_ubit32_t arg,
	udi_ubit16_t len)
{
	cmd_send(rd, op, arg, UDI_X_MMC_RSP_R1, UDI_X_MMC_DATA_READ, len, 1, 0,
		 0);
}

static void
ios_now(sdmmc_rdata_t *rd)
{
	ios_send(rd, UDI_X_MMC_POWER_ON, rd->width, rd->timing, rd->clock);
}

static void
init_go(sdmmc_rdata_t *rd, int step)
{
	rd->istep = step;
	rd->itries = 0;
	init_issue(rd);
}

static void
init_tick(sdmmc_rdata_t *rd)
{
	init_ack(rd, UDI_OK);		/* rd->istep < 0: a pause ended */
}

/* pause, then issue `step' */
static void
init_later(sdmmc_rdata_t *rd, int step, udi_ubit32_t ms)
{
	rd->istep = -1 - step;
	timer_start(rd, ms, init_tick);
}

static void
init_issue(sdmmc_rdata_t *rd)
{
	udi_ubit32_t a;

	switch (rd->istep) {
	case I_POWER:
		ios_now(rd);
		return;
	case I_CMD0:
	case I_MMC_CMD0:
		icmd(rd, MMC_GO_IDLE_STATE, 0, UDI_X_MMC_RSP_NONE);
		return;
	case I_CMD8:
		icmd(rd, SD_SEND_IF_COND, SD_IF_COND_ARG, UDI_X_MMC_RSP_R7);
		return;
	case I_CMD55:
		icmd(rd, MMC_APP_CMD, 0, UDI_X_MMC_RSP_R1);
		return;
	case I_ACMD41:
		a = rd->ocr_avail & OCR_VDD_27_36;
		if (rd->sd2)
			a |= OCR_HCS;
		icmd(rd, SD_APP_OP_COND, a, UDI_X_MMC_RSP_R3);
		return;
	case I_CMD1:
		a = (rd->ocr_avail & (OCR_VDD_27_36 | OCR_VDD_165_195)) |
		    OCR_ACCESS_SECTOR;
		icmd(rd, MMC_SEND_OP_COND, a, UDI_X_MMC_RSP_R3);
		return;
	case I_CMD2:
		icmd(rd, MMC_ALL_SEND_CID, 0, UDI_X_MMC_RSP_R2);
		return;
	case I_CMD3:
		if (rd->is_mmc)
			icmd(rd, MMC_SET_RELATIVE_ADDR, 1UL << 16,
			     UDI_X_MMC_RSP_R1);
		else
			icmd(rd, MMC_SET_RELATIVE_ADDR, 0, UDI_X_MMC_RSP_R6);
		return;
	case I_CMD9:
		icmd(rd, MMC_SEND_CSD, rd->rca << 16, UDI_X_MMC_RSP_R2);
		return;
	case I_CMD7:
		icmd(rd, MMC_SELECT_CARD, rd->rca << 16, UDI_X_MMC_RSP_R1B);
		return;
	case I_CLK:
	case I_BW_IOS:
	case I_HS_IOS:
	case I_MMC_BW_IOS:
	case I_MMC_HS_IOS:
		ios_now(rd);
		return;
	case I_CMD16:
		icmd(rd, MMC_SET_BLOCKLEN, SDMMC_BS, UDI_X_MMC_RSP_R1);
		return;
	case I_SCR55:
	case I_BW55:
		icmd(rd, MMC_APP_CMD, rd->rca << 16, UDI_X_MMC_RSP_R1);
		return;
	case I_SCR:
		icmd_rd(rd, SD_APP_SEND_SCR, 0, SCR_LEN);
		return;
	case I_ACMD6:
		icmd(rd, SD_APP_SET_BUS_WIDTH, 2, UDI_X_MMC_RSP_R1);
		return;
	case I_SW_HS:
		icmd_rd(rd, MMC_SWITCH, SD_SWITCH_HS_ARG, SD_SWITCH_LEN);
		return;
	case I_EXTCSD:
	case I_MMC_BW_CHECK:
	case I_MMC_FINAL:
		icmd_rd(rd, MMC_SEND_EXT_CSD, 0, EXT_CSD_LEN);
		return;
	case I_MMC_PC:
		icmd(rd, MMC_SWITCH, MMC_SWITCH_ARG(EXT_CSD_POWER_CLASS,
			rd->pclass), UDI_X_MMC_RSP_R1B);
		return;
	case I_MMC_BW:
		icmd(rd, MMC_SWITCH, MMC_SWITCH_ARG(EXT_CSD_BUS_WIDTH,
			rd->mmc_w == 8 ? 2 : rd->mmc_w == 4 ? 1 : 0),
		     UDI_X_MMC_RSP_R1B);
		return;
	case I_MMC_HS:
		icmd(rd, MMC_SWITCH, MMC_SWITCH_ARG(EXT_CSD_HS_TIMING, 1),
		     UDI_X_MMC_RSP_R1B);
		return;
	case I_MMC_PC_CHECK:
	case I_MMC_HS_CHECK:
	case I_MMC_BW_STATUS:
		icmd(rd, MMC_SEND_STATUS, rd->rca << 16, UDI_X_MMC_RSP_R1);
		return;
	}
}

static void
init_start(sdmmc_rdata_t *rd)
{
	rd->act = ACT_INIT;
	rd->card_gen = rd->hgen;
	rd->lost = 0;
	rd->is_mmc = rd->sd2 = rd->sd_seen = rd->hc = 0;
	rd->ocr = rd->rca = 0;
	rd->mmc_vers = rd->sd_spec = 0;
	rd->ext_rev = rd->ext_type = rd->ext_feat = 0;
	rd->sec_count = 0;
	rd->cmd23 = rd->csd_wp = rd->can_discard = 0;
	rd->blocks = 0;
	rd->ipolls = 0;
	udi_memset(rd->scr, 0, sizeof rd->scr);
	rd->vdd = pick_vdd(rd->ocr_avail);
	rd->width = 1;
	rd->timing = UDI_X_MMC_TIMING_LEGACY;
	rd->clock = clk(rd, HZ_INIT);
	rd->powered = 1;
	init_go(rd, I_POWER);
}

/* the initialisation ends: ok, failed (logged), or abandoned (quiet) */
static void
init_end(sdmmc_rdata_t *rd, int ok, int quiet, udi_status_t st)
{
	rd->act = ACT_NONE;
	rd->done_gen = rd->card_gen;
	if (ok && rd->lost)
		ok = 0, quiet = 1;
	rd->lost = 0;
	if (ok) {
		rd->cstate = CS_READY;
		rd->mxfer = umin(rd->max_blocks, SDMMC_MAX_XFER);
		if (rd->mxfer == 0)
			rd->mxfer = 1;
		make_ident(rd);
		bump_gen(rd);
		udi_debug_printf("sdmmc: %s \"%s\" %u blocks, %u-bit, %u Hz, "
				 "%s\n", rd->type, rd->pnm,
				 (unsigned)rd->blocks, (unsigned)rd->width,
				 (unsigned)rd->clock,
				 rd->hc ? "block-addressed" : "byte-addressed");
		rd->wp_seen = card_wp(rd);
		send_event(rd, UDI_X_BLK_EV_CHANGED);
	} else {
		rd->cstate = CS_NONE;
		rd->blocks = 0;
		if (!quiet)
			udi_debug_printf("sdmmc: card init failed at step %d "
					 "(status 0x%x, resp 0x%08x)\n",
					 rd->istep, (unsigned)st,
					 (unsigned)rd->cmd->resp[0]);
	}
	kick(rd);
}

static void
init_fail(sdmmc_rdata_t *rd, udi_status_t st)
{
	init_end(rd, 0, 0, st);
}

/* retry the step (bus error), bounded */
static void
init_retry(sdmmc_rdata_t *rd, udi_status_t st)
{
	if (++rd->itries > SDMMC_RETRIES) {
		init_fail(rd, st);
		return;
	}
	init_issue(rd);
}

/* the part after the common bring-up */
static void
init_card_specific(sdmmc_rdata_t *rd)
{
	if (rd->is_mmc) {
		if (rd->mmc_vers >= 4) {
			init_go(rd, I_EXTCSD);
			return;
		}
		if (rd->hc) {
			init_fail(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		init_end(rd, 1, 0, UDI_OK);
		return;
	}
	init_go(rd, I_SCR55);
}

static void
init_sd_hs(sdmmc_rdata_t *rd)
{
	if (rd->sd_spec >= 1 && (rd->caps & UDI_X_MMC_CAP_SD_HS)) {
		init_go(rd, I_SW_HS);
		return;
	}
	init_end(rd, 1, 0, UDI_OK);
}

/* The last step on 8 lines: the power class, if the chip wants one, then a
 * read with the final settings. The order is Linux's. */
static void
init_mmc_class(sdmmc_rdata_t *rd)
{
#ifdef TEGRA_EMMC_RO
	init_go(rd, rd->pclass ? I_MMC_PC : I_MMC_FINAL);
#else
	init_end(rd, 1, 0, UDI_OK);
#endif
}

static void
init_mmc_hs(sdmmc_rdata_t *rd)
{
	if ((rd->caps & UDI_X_MMC_CAP_MMC_HS) && (rd->ext_type & 0x03)
#ifdef TEGRA_EMMC_RO
	    && !rd->legacy
#endif
	    ) {
		init_go(rd, I_MMC_HS);
		return;
	}
	init_mmc_class(rd);
}

/* the MMC bus width did not work: try the next narrower one */
static void
init_mmc_narrower(sdmmc_rdata_t *rd, udi_status_t st)
{
#ifdef TEGRA_EMMC_RO
	/* Going back needs a SWITCH value that is not allowed, so start
	 * again: CMD0 restores the 1-bit bus. */
	if (rd->narrow) {
		init_fail(rd, st != UDI_OK ? st : UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_debug_printf("sdmmc: step %d failed, eMMC starts again at 1 bit\n",
			 rd->istep);
	rd->narrow = 1;
	init_start(rd);
	return;
#endif
	if (rd->mmc_w == 1) {
		init_fail(rd, st);
		return;
	}
	rd->mmc_w = rd->mmc_w == 8 && (rd->caps & UDI_X_MMC_CAP_4BIT) ? 4 : 1;
	init_go(rd, I_MMC_BW);
}

static udi_ubit8_t
ext_byte(udi_buf_t *b, udi_size_t off)
{
	udi_ubit8_t v = 0;

	if (b != NULL && b->buf_size > off)
		udi_buf_read(b, off, 1, &v);
	return v;
}

/* a command or ios step finished (or a pause ended: istep < 0) */
static void
init_ack(sdmmc_rdata_t *rd, udi_status_t st)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;
	udi_ubit32_t r = c->resp[0];
	udi_buf_t *b;
	udi_ubit8_t v[4];

	if (stop_reason(rd) != UDI_OK || st == UDI_STAT_TERMINATED ||
	    st == UDI_X_MMC_STAT_NO_CARD || st == UDI_X_MMC_STAT_CARD_CHANGED) {
		init_end(rd, 0, 1, st);
		return;
	}
	if (rd->istep < 0) {
		init_go(rd, -1 - rd->istep);
		return;
	}
	switch (rd->istep) {
	case I_POWER:
		if (st != UDI_OK) {
			init_fail(rd, st);
			return;
		}
		rd->clock = rd->ios->clock;
#ifdef TEGRA_EMMC_RO
		init_go(rd, I_MMC_CMD0);
#else
		init_go(rd, I_CMD0);
#endif
		return;
	case I_CMD0:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		init_go(rd, I_CMD8);
		return;
	case I_CMD8:
		if (st == UDI_OK) {
			if ((r & SD_IF_COND_MASK) != SD_IF_COND_ARG) {
				init_fail(rd, st);	/* unusable voltage */
				return;
			}
			rd->sd2 = 1;
		} else if (st != UDI_X_MMC_STAT_CMD_TIMEOUT) {
			init_retry(rd, st);
			return;
		}
		init_go(rd, I_CMD55);
		return;
	case I_CMD55:
		if (st == UDI_X_MMC_STAT_CMD_TIMEOUT && !rd->sd_seen) {
			init_go(rd, I_MMC_CMD0);	/* not SD */
			return;
		}
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		rd->istep = I_ACMD41;	/* one retry count for the pair */
		init_issue(rd);
		return;
	case I_ACMD41:
		if (st == UDI_X_MMC_STAT_CMD_TIMEOUT && !rd->sd_seen) {
			init_go(rd, I_MMC_CMD0);
			return;
		}
		if (st != UDI_OK) {
			rd->istep = I_CMD55;
			init_retry(rd, st);
			return;
		}
		rd->sd_seen = 1;
		if (r & OCR_BUSY_N) {
			rd->ocr = r;
			rd->hc = rd->sd2 && (r & OCR_HCS) != 0;
			init_go(rd, I_CMD2);
			return;
		}
		if (++rd->ipolls >= SDMMC_OCR_POLLS) {
			init_fail(rd, UDI_STAT_TIMEOUT);
			return;
		}
		init_later(rd, I_CMD55, SDMMC_OCR_POLL_MS);
		return;
	case I_MMC_CMD0:
		rd->is_mmc = 1;
		rd->sd2 = 0;
		rd->ipolls = 0;
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		init_go(rd, I_CMD1);
		return;
	case I_CMD1:
		if (st != UDI_OK) {
			if (st == UDI_X_MMC_STAT_CMD_TIMEOUT &&
			    rd->ipolls == 0) {
				init_fail(rd, st);	/* nothing answers */
				return;
			}
			init_retry(rd, st);
			return;
		}
		if (r & OCR_BUSY_N) {
			rd->ocr = r;
			rd->hc = (r & OCR_ACCESS_MASK) == OCR_ACCESS_SECTOR;
			init_go(rd, I_CMD2);
			return;
		}
		if (++rd->ipolls >= SDMMC_OCR_POLLS) {
			init_fail(rd, UDI_STAT_TIMEOUT);
			return;
		}
		init_later(rd, I_CMD1, SDMMC_OCR_POLL_MS);
		return;
	case I_CMD2:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		udi_memcpy(rd->cid, c->resp, sizeof rd->cid);
		rd->ipolls = 0;
		init_go(rd, I_CMD3);
		return;
	case I_CMD3:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		if (rd->is_mmc)
			rd->rca = 1;
		else {
			rd->rca = r >> 16;
			if (rd->rca == 0) {
				/* 0 is reserved: ask again */
				if (++rd->ipolls > SDMMC_RCA_TRIES) {
					init_fail(rd, st);
					return;
				}
				init_issue(rd);
				return;
			}
		}
		init_go(rd, I_CMD9);
		return;
	case I_CMD9:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		udi_memcpy(rd->csd, c->resp, sizeof rd->csd);
		if (!parse_csd(rd)) {
			init_fail(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		init_go(rd, I_CMD7);
		return;
	case I_CMD7:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		if (r & R1_ERRORS) {
			init_fail(rd, st);
			return;
		}
		rd->clock = clk(rd, !rd->is_mmc ? HZ_SD_DS :
				rd->mmc_vers >= 4 ? HZ_MMC_26 : HZ_MMC_LEGACY);
		init_go(rd, I_CLK);
		return;
	case I_CLK:
		if (st != UDI_OK) {
			init_fail(rd, st);
			return;
		}
		rd->clock = rd->ios->clock;
#ifdef TEGRA_EMMC_RO
		if (!rd->is_mmc || !rd->hc || rd->mmc_vers < 4 ||
		    !(rd->caps & UDI_X_MMC_CAP_NONREMOVABLE) ||
#ifdef TEGRA_EMMC_RW
		    card_wp(rd)) {
#else
		    !card_wp(rd)) {
#endif
			init_fail(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
#endif
		if (!rd->hc) {
			init_go(rd, I_CMD16);
			return;
		}
		init_card_specific(rd);
		return;
	case I_CMD16:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		if (r & R1_ERRORS) {
			init_fail(rd, st);
			return;
		}
		init_card_specific(rd);
		return;

	/* ---- SD ---- */
	case I_SCR55:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		rd->istep = I_SCR;
		init_issue(rd);
		return;
	case I_SCR:
		b = c->data_buf;
		if (st != UDI_OK || b == NULL || b->buf_size < SCR_LEN) {
			if (++rd->itries <= SDMMC_RETRIES) {
				rd->istep = I_SCR55;
				init_issue(rd);
				return;
			}
			/* stay at 1 bit, default speed */
			udi_memset(rd->scr, 0, sizeof rd->scr);
			init_end(rd, 1, 0, UDI_OK);
			return;
		}
		udi_buf_read(b, 0, SCR_LEN, rd->scr);
		rd->sd_spec = SCR_SD_SPEC(rd->scr);
		rd->cmd23 = rd->sd_spec >= 2 && SCR_CMD23(rd->scr);
		if ((SCR_BUS_WIDTHS(rd->scr) & SCR_BUS_WIDTH_4) &&
		    (rd->caps & UDI_X_MMC_CAP_4BIT)) {
			init_go(rd, I_BW55);
			return;
		}
		init_sd_hs(rd);
		return;
	case I_BW55:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		rd->istep = I_ACMD6;
		init_issue(rd);
		return;
	case I_ACMD6:
		if (st != UDI_OK || (r & R1_ERRORS)) {
			if (++rd->itries <= SDMMC_RETRIES) {
				rd->istep = I_BW55;
				init_issue(rd);
				return;
			}
			init_sd_hs(rd);		/* stay at 1 bit */
			return;
		}
		rd->width = 4;
		init_go(rd, I_BW_IOS);
		return;
	case I_BW_IOS:
		if (st != UDI_OK) {
			init_fail(rd, st);	/* card at 4 bit, host not */
			return;
		}
		init_sd_hs(rd);
		return;
	case I_SW_HS:
		b = c->data_buf;
		if (st != UDI_OK || b == NULL || b->buf_size < SD_SWITCH_LEN) {
			if (st != UDI_OK && ++rd->itries <= SDMMC_RETRIES) {
				init_issue(rd);
				return;
			}
			init_end(rd, 1, 0, UDI_OK);	/* default speed */
			return;
		}
		udi_buf_read(b, 0, SD_SWITCH_LEN, rd->sw);
		if ((rd->sw[SD_SW_GRP1_RESULT] & 0x0F) != 1 ||
		    !(rd->sw[SD_SW_GRP1_SUPPORT] & 0x02)) {
			init_end(rd, 1, 0, UDI_OK);
			return;
		}
		rd->timing = UDI_X_MMC_TIMING_SD_HS;
		rd->clock = clk(rd, HZ_SD_HS);
		init_later(rd, I_HS_IOS, 1);	/* >= 8 clocks */
		return;
	case I_HS_IOS:
		if (st != UDI_OK) {
			init_fail(rd, st);
			return;
		}
		rd->clock = rd->ios->clock;
		init_end(rd, 1, 0, UDI_OK);
		return;

	/* ---- MMC ---- */
	case I_EXTCSD:
		b = c->data_buf;
		if (st != UDI_OK || b == NULL || b->buf_size < EXT_CSD_LEN) {
			if (++rd->itries <= SDMMC_RETRIES) {
				init_issue(rd);
				return;
			}
			if (rd->hc) {
				init_fail(rd, st);	/* no capacity */
				return;
			}
			init_end(rd, 1, 0, UDI_OK);
			return;
		}
#ifdef TEGRA_EMMC_RO
		udi_buf_read(b, EXT_CSD_SEC_COUNT, 4, v);
		udi_debug_printf("sdmmc: eMMC rev %u area %02x width %u timing %u "
				 "class %u sectors %u\n", ext_byte(b, EXT_CSD_REV),
				 ext_byte(b, EXT_CSD_PARTITION_CONFIG),
				 ext_byte(b, EXT_CSD_BUS_WIDTH),
				 ext_byte(b, EXT_CSD_HS_TIMING),
				 ext_byte(b, EXT_CSD_POWER_CLASS) & 15,
				 (unsigned)v[0] | (unsigned)v[1] << 8 |
				 (unsigned)v[2] << 16 | (unsigned)v[3] << 24);
		/* SDMMC4 grants the user area only. Never select a partition.
		 * Reject an inherited boot, RPMB or general-purpose selection. */
		if ((ext_byte(b, EXT_CSD_PARTITION_CONFIG) & 7) ||
		    ext_byte(b, EXT_CSD_REV) < 3 || ext_byte(b, EXT_CSD_REV) > 8 ||
		    ext_byte(b, EXT_CSD_HS_TIMING)) {
			init_fail(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
#endif
		rd->ext_rev = ext_byte(b, EXT_CSD_REV);
		rd->ext_type = ext_byte(b, EXT_CSD_CARD_TYPE);
		rd->ext_feat = ext_byte(b, EXT_CSD_SEC_FEATURE);
		udi_buf_read(b, EXT_CSD_SEC_COUNT, 4, v);
		rd->sec_count = (udi_ubit32_t)v[0] | ((udi_ubit32_t)v[1] << 8) |
				((udi_ubit32_t)v[2] << 16) |
				((udi_ubit32_t)v[3] << 24);
		if (rd->hc) {
			if (rd->sec_count == 0) {
				init_fail(rd, UDI_STAT_NOT_SUPPORTED);
				return;
			}
			rd->blocks = rd->sec_count;
		}
#ifdef TEGRA_EMMC_RO
		if (rd->sec_count != 15630336UL) {
			init_fail(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->can_discard = rd->cmd23 = 0;
		/* A speed may ask for a power class. The host passes on class 3
		 * only, which the AC100's chip wants; a speed that asks for
		 * any other class is not used. */
		udi_buf_read(b, EXT_CSD_PWR_CL_52_195, 4, v);
		udi_debug_printf("sdmmc: eMMC type %02x classes %02x %02x %02x %02x\n",
				 rd->ext_type, v[0], v[1], v[2], v[3]);
		rd->legacy = !(rd->ext_type & 0x02) ||
			((v[2] >> 4) != 0 && (v[2] >> 4) != 3);
		rd->pclass = (v[3] >> 4) == 3 ||
			(!rd->legacy && (v[2] >> 4) == 3) ? 3 : 0;
		if (rd->narrow || ((v[3] >> 4) != 0 && (v[3] >> 4) != 3)) {
			udi_debug_printf("sdmmc: eMMC stays at 1 bit\n");
			init_end(rd, 1, 0, UDI_OK);
			return;
		}
		rd->mmc_w = 8;
		init_go(rd, I_MMC_BW);
		return;
#endif
		rd->cmd23 = 1;			/* MMC >= 3.1 */
		rd->can_discard = (reg_bits(rd->csd, CSD_CCC) &
				   CCC_ERASE) != 0 &&
				  (rd->ext_feat & EXT_CSD_TRIM) != 0;
		rd->mmc_w = (rd->caps & UDI_X_MMC_CAP_8BIT) ? 8 :
			    (rd->caps & UDI_X_MMC_CAP_4BIT) ? 4 : 1;
		if (rd->mmc_w == 1) {
			init_mmc_hs(rd);
			return;
		}
		init_go(rd, I_MMC_BW);
		return;
	case I_MMC_PC:
	case I_MMC_PC_CHECK:
		/* The AC100's chip asks for class 3 and still refuses it with
		 * SWITCH_ERROR. Linux goes on without it then, and so does
		 * this driver. Any other error ends the 8-line bus. */
		udi_debug_printf("sdmmc: power class %u %s status %08x\n",
				 rd->pclass, rd->istep == I_MMC_PC ? "set" :
				 "checked", (unsigned)r);
		if (st != UDI_OK || (r & R1_ERRORS)) {
			init_mmc_narrower(rd, st);
			return;
		}
		if (rd->istep == I_MMC_PC) {
			init_go(rd, I_MMC_PC_CHECK);
			return;
		}
		if (r & R1_SWITCH_ERROR) {
			udi_debug_printf("sdmmc: power class refused, "
					 "going on without it\n");
			rd->pclass = 0;
		}
		init_go(rd, I_MMC_FINAL);
		return;
	case I_MMC_BW:
		if (st != UDI_OK || (r & R1_ERRORS)) {
			if (st != UDI_OK && ++rd->itries <= SDMMC_RETRIES) {
				init_issue(rd);
				return;
			}
			init_mmc_narrower(rd, st);
			return;
		}
#ifdef TEGRA_EMMC_RO
		init_go(rd, I_MMC_BW_STATUS);
		return;
	case I_MMC_BW_STATUS:
		/* only now is it known whether the chip took the width */
		udi_debug_printf("sdmmc: bus width checked status %08x\n",
				 (unsigned)r);
		if (st != UDI_OK || (r & R1_ERRORS) || (r & R1_SWITCH_ERROR)) {
			init_mmc_narrower(rd, st);
			return;
		}
#endif
		rd->width = rd->mmc_w;
		init_go(rd, I_MMC_BW_IOS);
		return;
	case I_MMC_BW_IOS:
		if (st != UDI_OK) {
			rd->width = 1;
			init_mmc_narrower(rd, st);
			return;
		}
		if (rd->mmc_w == 1) {
			init_mmc_hs(rd);
			return;
		}
		init_go(rd, I_MMC_BW_CHECK);
		return;
	case I_MMC_BW_CHECK:
		b = c->data_buf;
#ifdef TEGRA_EMMC_RO
		udi_debug_printf("sdmmc: read on 8 lines: status %x detail %08x "
				 "rev %u type %02x byte 183 %u\n", (unsigned)st,
				 st == UDI_OK ? 0 : (unsigned)c->detail,
				 ext_byte(b, EXT_CSD_REV),
				 ext_byte(b, EXT_CSD_CARD_TYPE),
				 ext_byte(b, EXT_CSD_BUS_WIDTH));
#endif
		/* Compare fields that a SWITCH cannot change. BUS_WIDTH itself
		 * is write-only, so its value proves nothing. */
		if (b != NULL && b->buf_size >= EXT_CSD_LEN) {
			udi_buf_read(b, EXT_CSD_SEC_COUNT, 4, v);
			if (((udi_ubit32_t)v[0] | (udi_ubit32_t)v[1] << 8 |
			     (udi_ubit32_t)v[2] << 16 |
			     (udi_ubit32_t)v[3] << 24) != rd->sec_count ||
			    ext_byte(b, EXT_CSD_REV) != rd->ext_rev ||
			    ext_byte(b, EXT_CSD_CARD_TYPE) != rd->ext_type)
				st = UDI_STAT_HW_PROBLEM;
		}
		if (st == UDI_OK && b != NULL && b->buf_size >= EXT_CSD_LEN) {
			init_mmc_hs(rd);
			return;
		}
		init_mmc_narrower(rd, st);
		return;
	case I_MMC_HS:
#ifdef TEGRA_EMMC_RO
		if (st != UDI_OK) {
			init_mmc_narrower(rd, st);
			return;
		}
#endif
		if (st != UDI_OK || (r & R1_ERRORS)) {
			init_mmc_class(rd);	/* legacy timing */
			return;
		}
		init_go(rd, I_MMC_HS_CHECK);
		return;
	case I_MMC_HS_CHECK:
		if (st != UDI_OK) {
			init_retry(rd, st);
			return;
		}
		if (r & R1_SWITCH_ERROR) {
			init_mmc_class(rd);
			return;
		}
		rd->timing = UDI_X_MMC_TIMING_MMC_HS;
		rd->clock = clk(rd, (rd->ext_type & 0x02) ? HZ_MMC_52 :
				HZ_MMC_26);
		init_go(rd, I_MMC_HS_IOS);
		return;
	case I_MMC_HS_IOS:
		if (st != UDI_OK) {
			init_fail(rd, st);
			return;
		}
		rd->clock = rd->ios->clock;
		init_mmc_class(rd);
		return;
#ifdef TEGRA_EMMC_RO
	case I_MMC_FINAL:
		/* the first read at full speed, before any user data */
		b = c->data_buf;
		udi_debug_printf("sdmmc: eMMC now status %x detail %08x "
				 "timing %u class %u\n", (unsigned)st,
				 st == UDI_OK ? 0 : (unsigned)c->detail,
				 ext_byte(b, EXT_CSD_HS_TIMING),
				 ext_byte(b, EXT_CSD_POWER_CLASS) & 15);
		if (st != UDI_OK || b == NULL || b->buf_size < EXT_CSD_LEN ||
		    ext_byte(b, EXT_CSD_REV) != rd->ext_rev ||
		    ext_byte(b, EXT_CSD_CARD_TYPE) != rd->ext_type ||
		    ext_byte(b, EXT_CSD_HS_TIMING) !=
		    (rd->timing == UDI_X_MMC_TIMING_MMC_HS) ||
		    (ext_byte(b, EXT_CSD_POWER_CLASS) & 15) != rd->pclass) {
			init_mmc_narrower(rd, st);
			return;
		}
		init_end(rd, 1, 0, UDI_OK);
		return;
#endif
	default:
		init_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
}

/* ---- block requests ----------------------------------------------------- */

static void
req_ack(sdmmc_rdata_t *rd, udi_x_blk_io_cb_t *req, udi_status_t st,
	udi_ubit32_t done, udi_ubit32_t detail)
{
	req->done = st == UDI_OK ? req->count : done;
	req->detail = detail;
	rd->outstanding--;
	udi_x_blk_io_ack(req, st);
}

static udi_status_t
req_check(sdmmc_rdata_t *rd, udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t end_lo, end_hi;
	int wr = io->op == UDI_X_BLK_OP_WRITE ||
		 io->op == UDI_X_BLK_OP_DISCARD ||
		 io->op == UDI_X_BLK_OP_WRITE_ZEROES;

	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		if (io->lba_lo || io->lba_hi || io->count || io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_READ:
	case UDI_X_BLK_OP_DISCARD:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->gone)
		return UDI_STAT_NOT_RESPONDING;
	if (io->media_gen != 0 && io->media_gen != rd->gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (rd->cstate != CS_READY)
		return UDI_X_BLK_STAT_NO_MEDIUM;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;
	if (io->count == 0)
		return UDI_X_BLK_STAT_RANGE;
	end_lo = io->lba_lo + io->count;
	end_hi = io->lba_hi + (end_lo < io->lba_lo);
	if (end_hi < io->lba_hi || end_hi != 0 || end_lo > rd->blocks)
		return UDI_X_BLK_STAT_RANGE;
	if ((io->op == UDI_X_BLK_OP_READ || io->op == UDI_X_BLK_OP_WRITE) &&
	    io->count > rd->mxfer)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_WRITE_ZEROES)
		return UDI_STAT_NOT_SUPPORTED;
	if (io->op == UDI_X_BLK_OP_DISCARD) {
		if (!rd->can_discard)
			return UDI_STAT_NOT_SUPPORTED;
		if (io->count > SDMMC_MAX_DISCARD)
			return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL ||
	     io->data_buf->buf_size != (udi_size_t)io->count * SDMMC_BS))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (wr && card_wp(rd))
		return UDI_X_BLK_STAT_READ_ONLY;
	return UDI_OK;
}

/* a host status, for a request that failed after the retries */
static udi_status_t
map_status(udi_status_t st)
{
	switch (st) {
	case UDI_X_MMC_STAT_CMD_TIMEOUT:
	case UDI_X_MMC_STAT_DATA_TIMEOUT:
		return UDI_STAT_TIMEOUT;
	case UDI_X_MMC_STAT_CMD_CRC:
	case UDI_X_MMC_STAT_CMD_ERROR:
	case UDI_X_MMC_STAT_DATA_CRC:
	case UDI_X_MMC_STAT_DATA_ERROR:
		return UDI_STAT_DATA_ERROR;
	case UDI_X_MMC_STAT_NO_CARD:
	case UDI_X_MMC_STAT_CARD_CHANGED:
		return UDI_X_BLK_STAT_NO_MEDIUM;
	case UDI_STAT_TERMINATED:
		return UDI_STAT_TERMINATED;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* card status error bits, for a request */
static udi_status_t
map_r1(udi_ubit32_t r)
{
	if (r & R1_WP_VIOLATION)
		return UDI_X_BLK_STAT_READ_ONLY;
	if (r & (R1_CARD_ECC_FAILED | R1_OUT_OF_RANGE | R1_ADDRESS_ERROR))
		return UDI_X_BLK_STAT_MEDIUM;
	return UDI_STAT_DATA_ERROR;
}

static void
park(sdmmc_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;

	if (c->data_buf == NULL)
		return;
	if (rd->pbuf != NULL)
		udi_buf_free(rd->pbuf);
	rd->pbuf = c->data_buf;
	c->data_buf = NULL;
}

static void
unpark(sdmmc_rdata_t *rd)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;

	if (rd->pbuf == NULL)
		return;
	if (c->data_buf != NULL)
		udi_buf_free(c->data_buf);
	c->data_buf = rd->pbuf;
	rd->pbuf = NULL;
}

static int
is_erase(udi_x_blk_io_cb_t *r)
{
	return r->op == UDI_X_BLK_OP_DISCARD;
}

/* the request on the slot completes */
static void
io_finish(sdmmc_rdata_t *rd, udi_status_t st)
{
	udi_x_blk_io_cb_t *r = rd->cur;
	udi_x_mmc_cmd_cb_t *c = rd->cmd;
	udi_ubit32_t done = 0;

	rd->cur = NULL;
	rd->act = ACT_NONE;
	if (r->op == UDI_X_BLK_OP_READ || r->op == UDI_X_BLK_OP_WRITE) {
		/* the data buffer, wherever it is, goes back */
		if (r->data_buf == NULL && c->data_buf != NULL &&
		    (r->op == UDI_X_BLK_OP_READ || rd->pbuf == NULL)) {
			r->data_buf = c->data_buf;
			c->data_buf = NULL;
		}
		if (r->data_buf == NULL && rd->pbuf != NULL) {
			r->data_buf = rd->pbuf;
			rd->pbuf = NULL;
		}
		if (st == UDI_OK && r->op == UDI_X_BLK_OP_READ &&
		    (r->data_buf == NULL || r->data_buf->buf_size !=
		     (udi_size_t)r->count * SDMMC_BS))
			st = UDI_STAT_DATA_ERROR;
		if (r->op == UDI_X_BLK_OP_READ)
			done = umin(rd->xdone, r->count);
	}
	if (rd->pbuf != NULL) {
		udi_buf_free(rd->pbuf);
		rd->pbuf = NULL;
	}
	if (st != UDI_OK && rd->n_logged < SDMMC_NLOG) {
		rd->n_logged++;
		udi_debug_printf("sdmmc: op %d lba %u+%u failed: 0x%x "
				 "(detail 0x%x)\n", (int)r->op,
				 (unsigned)r->lba_lo, (unsigned)r->count,
				 (unsigned)st, (unsigned)c->detail);
	}
	req_ack(rd, r, st, done, c->detail);
#ifdef TEGRA_EMMC_RO
	if (rd->restart) {
		rd->restart = 0;
		rd->cstate = CS_NONE;
		init_start(rd);
		return;
	}
#endif
	kick(rd);
}

static udi_ubit32_t
card_addr(sdmmc_rdata_t *rd, udi_ubit32_t lba)
{
	return rd->hc ? lba : lba * SDMMC_BS;
}

/* issue the command for rd->phase */
static void
io_issue(sdmmc_rdata_t *rd)
{
	udi_x_blk_io_cb_t *r = rd->cur;
	udi_ubit32_t n = r->count;
	int w = r->op == UDI_X_BLK_OP_WRITE;
	udi_ubit8_t flags = 0, op;

	switch (rd->phase) {
	case P_XFER:
		unpark(rd);
		if (w && rd->cmd->data_buf == NULL) {
			/* the host kept nothing to retry with */
			io_finish(rd, rd->err != UDI_OK ? rd->err :
				  UDI_STAT_DATA_ERROR);
			return;
		}
		if (n > 1)
			flags = (rd->caps & UDI_X_MMC_CAP_SET_COUNT) &&
				rd->cmd23 ? UDI_X_MMC_DATA_F_SET_COUNT :
				UDI_X_MMC_DATA_F_STOP;
		if (w)
			op = n > 1 ? MMC_WRITE_BLOCK_MULTIPLE :
				MMC_WRITE_BLOCK_SINGLE;
		else
			op = n > 1 ? MMC_READ_BLOCK_MULTIPLE :
				MMC_READ_BLOCK_SINGLE;
		cmd_send(rd, op, card_addr(rd, r->lba_lo), UDI_X_MMC_RSP_R1,
			 w ? UDI_X_MMC_DATA_WRITE : UDI_X_MMC_DATA_READ,
			 SDMMC_BS, n, flags, 0);
		return;
	case P_WPOLL:
	case P_RCHK:
		park(rd);
		icmd(rd, MMC_SEND_STATUS, rd->rca << 16, UDI_X_MMC_RSP_R1);
		return;
	case P_RSTOP:
		park(rd);
		icmd(rd, MMC_STOP_TRANSMISSION, 0, UDI_X_MMC_RSP_R1B);
		return;
	case P_E1:
		park(rd);
		icmd(rd, rd->is_mmc ? MMC_ERASE_GROUP_START :
		     SD_ERASE_WR_BLK_START, card_addr(rd, r->lba_lo),
		     UDI_X_MMC_RSP_R1);
		return;
	case P_E2:
		icmd(rd, rd->is_mmc ? MMC_ERASE_GROUP_END : SD_ERASE_WR_BLK_END,
		     card_addr(rd, r->lba_lo + n - 1), UDI_X_MMC_RSP_R1);
		return;
	case P_E3:
		cmd_send(rd, MMC_ERASE, rd->is_mmc ? MMC_ERASE_TRIM_ARG : 0,
			 UDI_X_MMC_RSP_R1B, UDI_X_MMC_DATA_NONE, 0, 0, 0,
			 SDMMC_ERASE_MS);
		return;
	}
}

static void
io_tick(sdmmc_rdata_t *rd)
{
	udi_status_t why = stop_reason(rd);

	if (why != UDI_OK) {
		io_finish(rd, why);
		return;
	}
	io_issue(rd);
}

static void
io_later(sdmmc_rdata_t *rd, int phase, udi_ubit32_t ms)
{
	rd->phase = phase;
	timer_start(rd, ms, io_tick);
}

/* poll CMD13 until the card is back in TRAN, ready for data */
static void
io_status_start(sdmmc_rdata_t *rd, udi_ubit32_t limit_ms)
{
	rd->phase = P_WPOLL;
	rd->poll_ms = 0;
	rd->poll_limit = limit_ms;
	rd->polls = 0;
	rd->tries = 0;
	io_issue(rd);
}

/* a bus error: check the card's state, then retry (bounded) */
static void
io_recover(sdmmc_rdata_t *rd)
{
	park(rd);
#ifdef TEGRA_EMMC_RO
	/* No second try on 8 lines: this read fails, the next ones use 1. */
	if (rd->width != 1) {
		udi_debug_printf("sdmmc: read error on 8 lines (detail %08x), "
				 "eMMC starts again at 1 bit\n",
				 (unsigned)rd->cmd->detail);
		rd->narrow = rd->restart = 1;
		io_finish(rd, rd->err);
		return;
	}
#endif
	if (++rd->tries > SDMMC_RETRIES) {
		io_finish(rd, rd->err);
		return;
	}
	rd->polls = 0;
	io_later(rd, P_RCHK, 1);
}

static void
io_start(sdmmc_rdata_t *rd, udi_x_blk_io_cb_t *r)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;

	rd->act = ACT_IO;
	rd->cur = r;
	rd->tries = rd->stops = rd->polls = 0;
	rd->err = UDI_OK;
	rd->xdone = 0;
	if (rd->pbuf != NULL) {
		udi_buf_free(rd->pbuf);
		rd->pbuf = NULL;
	}
	if (is_erase(r)) {
		rd->phase = P_E1;
		io_issue(rd);
		return;
	}
	/* the client's buffer, if any, becomes the data buffer */
	if (r->data_buf != NULL) {
		if (c->data_buf != NULL)
			udi_buf_free(c->data_buf);
		c->data_buf = r->data_buf;
		r->data_buf = NULL;
	}
	rd->phase = P_XFER;
	io_issue(rd);
}

static void
io_ack(sdmmc_rdata_t *rd, udi_status_t st)
{
	udi_x_mmc_cmd_cb_t *c = rd->cmd;
	udi_x_blk_io_cb_t *r = rd->cur;
	udi_ubit32_t r1 = c->resp[0];
	udi_ubit32_t state = R1_STATE(r1);
	udi_ubit32_t ms;
	udi_status_t why;

	if (st == UDI_X_MMC_STAT_NO_CARD || st == UDI_X_MMC_STAT_CARD_CHANGED) {
		park(rd);
		io_finish(rd, UDI_X_BLK_STAT_NO_MEDIUM);
		return;
	}
	if (st == UDI_STAT_TERMINATED) {
		park(rd);
		io_finish(rd, UDI_STAT_TERMINATED);
		return;
	}
	switch (rd->phase) {
	case P_XFER:
		rd->xdone = c->done;
		if (st == UDI_OK) {
			udi_ubit32_t e = r1 & R1_ERRORS;

			if (c->data_flags & UDI_X_MMC_DATA_F_STOP)
				e |= c->stop_resp & R1_ERRORS &
				     ~R1_OUT_OF_RANGE;
			if (e & (R1_ERROR | R1_CC_ERROR)) {
				rd->err = UDI_STAT_DATA_ERROR;
				io_recover(rd);
				return;
			}
			if (e) {
				park(rd);
				io_finish(rd, map_r1(e));
				return;
			}
			if (r->op == UDI_X_BLK_OP_READ) {
				io_finish(rd, UDI_OK);
				return;
			}
			park(rd);	/* the write data, until the end */
			io_status_start(rd, SDMMC_WRITE_MS);
			return;
		}
		rd->err = map_status(st);
		io_recover(rd);
		return;

	case P_WPOLL:
		if (st != UDI_OK) {
			if (++rd->tries > SDMMC_RETRIES) {
				io_finish(rd, map_status(st));
				return;
			}
			rd->poll_ms += 10;
			io_later(rd, P_WPOLL, 10);
			return;
		}
		if (r1 & R1_ERRORS) {
			io_finish(rd, map_r1(r1 & R1_ERRORS));
			return;
		}
		if ((r1 & R1_READY_FOR_DATA) && state == R1_ST_TRAN) {
			io_finish(rd, UDI_OK);
			return;
		}
		if (rd->poll_ms >= rd->poll_limit) {
			io_finish(rd, UDI_STAT_TIMEOUT);
			return;
		}
		ms = rd->polls++ < 10 ? 1 : 10;
		rd->poll_ms += ms;
		io_later(rd, P_WPOLL, ms);
		return;

	case P_RCHK:
		if (st != UDI_OK) {
			io_recover(rd);
			return;
		}
		switch (state) {
		case R1_ST_TRAN:
			rd->phase = is_erase(r) ? P_E1 : P_XFER;
			why = stop_reason(rd);
			if (why != UDI_OK) {
				io_finish(rd, why);
				return;
			}
			io_issue(rd);
			return;
		case R1_ST_DATA:
		case R1_ST_RCV:
			if (++rd->stops > SDMMC_STOPS) {
				io_finish(rd, rd->err);
				return;
			}
			rd->phase = P_RSTOP;
			io_issue(rd);
			return;
		case R1_ST_PRG:
			if (++rd->polls > SDMMC_PRG_POLLS) {
				io_finish(rd, UDI_STAT_TIMEOUT);
				return;
			}
			io_later(rd, P_RCHK, 10);
			return;
		default:
			io_finish(rd, rd->err);
			return;
		}

	case P_RSTOP:
		rd->phase = P_RCHK;
		io_issue(rd);
		return;

	case P_E1:
	case P_E2:
	case P_E3:
		if (st != UDI_OK) {
			rd->err = map_status(st);
			io_recover(rd);
			return;
		}
		if (r1 & R1_ERRORS) {
			io_finish(rd, map_r1(r1 & R1_ERRORS));
			return;
		}
		why = stop_reason(rd);
		if (why != UDI_OK) {
			io_finish(rd, why);
			return;
		}
		if (rd->phase == P_E3) {
			io_status_start(rd, SDMMC_ERASE_MS);
			return;
		}
		rd->phase++;
		io_issue(rd);
		return;
	}
}

/* start the next queued request, failing those that cannot run */
static void
io_next(sdmmc_rdata_t *rd)
{
	udi_x_blk_io_cb_t *r;
	udi_status_t st;

	while (rd->qn > 0 && rd->act == ACT_NONE) {
		r = rd->q[rd->qh];
		rd->qh = (rd->qh + 1) % SDMMC_QD;
		rd->qn--;
		st = req_check(rd, r);
		if (st != UDI_OK) {
			req_ack(rd, r, st, 0, 0);
			continue;
		}
		if (r->op == UDI_X_BLK_OP_FLUSH) {
			/* no volatile cache: acked writes are durable */
			req_ack(rd, r, UDI_OK, 0, 0);
			continue;
		}
		io_start(rd, r);
		return;
	}
}

/* ---- the slot's scheduler ----------------------------------------------- */

static void
card_removed(sdmmc_rdata_t *rd)
{
	rd->cstate = CS_NONE;
	rd->done_gen = rd->card_gen;
	rd->lost = 0;
	rd->blocks = 0;
	rd->wp_seen = 0;
	bump_gen(rd);
	udi_debug_printf("sdmmc: card removed\n");
	send_event(rd, UDI_X_BLK_EV_CHANGED);
}

static void
try_unbind(sdmmc_rdata_t *rd)
{
	udi_mgmt_cb_t *m;

	if (rd->unbind_mgmt == NULL || rd->munbinding ||
	    rd->act != ACT_NONE || rd->cmd_busy || rd->ios_busy ||
	    rd->timer_armed || rd->outstanding > 0 ||
	    (rd->bound && rd->ev_out))
		return;
	if (rd->mbound) {
		rd->munbinding = 1;
		rd->mcb->meta_version = UDI_X_MMC_VERSION;
		udi_x_mmc_unbind_req(rd->mcb);
		return;
	}
	m = rd->unbind_mgmt;
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
kick1(sdmmc_rdata_t *rd)
{
	udi_cb_t *ev;

	if (!rd->mbound || rd->munbinding)
		return;
	if (rd->act != ACT_NONE || rd->cmd_busy || rd->ios_busy ||
	    rd->timer_armed)
		return;
	if (rd->unbind_mgmt != NULL) {
		while (rd->qn > 0) {
			udi_x_blk_io_cb_t *r = rd->q[rd->qh];

			rd->qh = (rd->qh + 1) % SDMMC_QD;
			rd->qn--;
			req_ack(rd, r, UDI_STAT_NOT_RESPONDING, 0, 0);
		}
		try_unbind(rd);
		return;
	}
	if (rd->cstate == CS_READY && stop_reason(rd) != UDI_OK)
		card_removed(rd);
	if (rd->powered && rd->cstate != CS_READY) {
		power_off(rd);
		return;
	}
	if (rd->cstate != CS_READY && rd->hgen != rd->done_gen) {
		if (present(rd)) {
			init_start(rd);
			return;
		}
		rd->done_gen = rd->hgen;	/* an empty slot: settled */
	}
	if (rd->bound_cb != NULL) {
		ev = rd->bound_cb;
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   UDI_OK);
	}
	io_next(rd);
	try_child_unbind(rd);
}

/* run the scheduler; re-entered calls fold into the outer one */
static void
kick(sdmmc_rdata_t *rd)
{
	if (rd->kicking) {
		rd->rekick = 1;
		return;
	}
	rd->kicking = 1;
	do {
		rd->rekick = 0;
		kick1(rd);
	} while (rd->rekick);
	rd->kicking = 0;
}

/* ---- udi_x_mmc client ops ----------------------------------------------- */

static void
sdmmc_cmd_ack(udi_x_mmc_cmd_cb_t *cb, udi_status_t status)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	rd->cmd_busy = 0;
	if (status == UDI_X_MMC_STAT_NO_CARD ||
	    status == UDI_X_MMC_STAT_CARD_CHANGED)
		rd->lost = 1;
	if (rd->act == ACT_INIT)
		init_ack(rd, status);
	else if (rd->act == ACT_IO)
		io_ack(rd, status);
	else
		kick(rd);
}

static void
sdmmc_ios_ack(udi_x_mmc_ios_cb_t *cb, udi_status_t status)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	rd->ios_busy = 0;
	rd->hst = cb->state;
	if (cb->slot_gen != 0)
		rd->hgen = cb->slot_gen;
	if (rd->act == ACT_INIT) {
		init_ack(rd, status);
		return;
	}
	if (rd->act == ACT_POWER) {
		rd->powered = 0;
		rd->act = ACT_NONE;
	}
	kick(rd);
}

static void
sdmmc_event_ind(udi_x_mmc_event_cb_t *cb)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_X_MMC_EV_CARD) {
		rd->hst = cb->state;
		if (cb->slot_gen != 0)
			rd->hgen = cb->slot_gen;
	}
	udi_x_mmc_event_res(cb);
	if (!rd->mbound || rd->munbinding)
		return;
	if (rd->unbind_mgmt == NULL && rd->cstate == CS_READY &&
	    stop_reason(rd) == UDI_OK)
		wp_check(rd);
	if (rd->timer_armed && stop_reason(rd) != UDI_OK)
		timer_wake(rd);
	kick(rd);
}

static void
sdmmc_bind_ack(udi_x_mmc_info_cb_t *cb, udi_status_t status)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_cb_t *ev = rd->bound_cb;

	if (status != UDI_OK) {
		udi_debug_printf("sdmmc: bind to the slot failed (0x%x)\n",
				 (unsigned)status);
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   status);
		return;
	}
	rd->caps = cb->caps;
	rd->ocr_avail = cb->ocr_avail;
	rd->f_min = cb->f_min;
	rd->f_max = cb->f_max;
	rd->max_blocks = cb->max_blocks ? cb->max_blocks : 1;
	rd->max_blk_len = cb->max_blk_len;
	rd->hst = cb->state;
	rd->hgen = cb->slot_gen != 0 ? cb->slot_gen : 1;
	rd->done_gen = 0;
	rd->card_gen = rd->hgen;
	rd->powered = 0;		/* the slot is off at bind */
	rd->mbound = 1;
	if (rd->f_max < rd->f_min)
		rd->f_max = rd->f_min;
	kick(rd);
}

static void
sdmmc_unbind_ack(udi_x_mmc_info_cb_t *cb)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->mbound = 0;
	rd->munbinding = 0;
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void alloc_step(sdmmc_rdata_t *rd, udi_cb_t *gcb);

static void
cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sdmmc_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->cmd == NULL) {
		rd->cmd = UDI_MCB(new_cb, udi_x_mmc_cmd_cb_t);
		rd->cmd->data_buf = NULL;
	} else if (rd->ios == NULL)
		rd->ios = UDI_MCB(new_cb, udi_x_mmc_ios_cb_t);
	else
		rd->timer_cb = new_cb;
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sdmmc_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = 1;
	alloc_step(rd, gcb);
}

static void
alloc_step(sdmmc_rdata_t *rd, udi_cb_t *gcb)
{
	udi_channel_t ch = UDI_GCB(rd->mcb)->channel;

	if (rd->cmd == NULL)
		udi_cb_alloc(cb_got, gcb, SDMMC_CB_CMD, ch);
	else if (rd->ios == NULL)
		udi_cb_alloc(cb_got, gcb, SDMMC_CB_IOS, ch);
	else if (rd->timer_cb == NULL)
		udi_cb_alloc(cb_got, gcb, SDMMC_CB_GCB, UDI_NULL_CHANNEL);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->mcb->meta_version = UDI_X_MMC_VERSION;
		rd->mcb->max_req = rd->mcb->n_ind = 0;
		rd->mcb->instance_flags = 0;
		udi_x_mmc_bind_req(rd->mcb);
	}
}

static void
sdmmc_mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->mcb = UDI_MCB(cb->params.parent_bound.bind_cb,
			  udi_x_mmc_info_cb_t);
	rd->gen = 1;
	rd->cstate = CS_NONE;
	rd->act = ACT_NONE;
	udi_strcpy(rd->ident, "SD/MMC slot");
	alloc_step(rd, UDI_GCB(cb));
}

/* ---- udi_x_blk provider ops (the child) --------------------------------- */

static void
fill_info(sdmmc_rdata_t *rd, udi_x_blk_info_cb_t *cb)
{
	int ready = rd->cstate == CS_READY && !rd->gone;

	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = SDMMC_QD;
	cb->n_ind = 1;
	cb->instance_flags = (rd->caps & UDI_X_MMC_CAP_NONREMOVABLE) ? 0 :
		UDI_X_INST_REMOVABLE;
	cb->flags = (ready && card_wp(rd) ? UDI_X_BLK_F_READ_ONLY : 0) |
		    ((rd->caps & UDI_X_MMC_CAP_NONREMOVABLE) ? 0 :
		     UDI_X_BLK_F_REMOVABLE) |
		    (!ready ? UDI_X_BLK_F_NO_MEDIUM : 0) |
		    (rd->gone ? UDI_X_BLK_F_GONE : 0) |
		    (ready && rd->can_discard ? UDI_X_BLK_F_DISCARD : 0);
	cb->block_size = SDMMC_BS;
	cb->blocks_lo = ready ? rd->blocks : 0;
	cb->blocks_hi = 0;
	cb->media_gen = rd->gen;
	cb->max_transfer = ready ? rd->mxfer :
		umin(rd->max_blocks ? rd->max_blocks : 1, SDMMC_MAX_XFER);
	cb->opt_transfer = 0;
	cb->max_discard = ready && rd->can_discard ? SDMMC_MAX_DISCARD : 0;
	cb->discard_gran = 0;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	udi_memset(cb->ident, 0, UDI_X_BLK_IDENT_LEN);
	if (ready)
		udi_memcpy(cb->ident, rd->ident, UDI_X_BLK_IDENT_LEN);
}

static void
sdmmc_blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sdmmc_rdata_t *rd = rd_of_chan(gcb);
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);

	new_cb->context = gcb->context;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	rd->bound = 1;
	rd->ev_out = 0;
	rd->ev_pending = 0;
	rd->wp_seen = rd->cstate == CS_READY && card_wp(rd);
	fill_info(rd, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
sdmmc_blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	sdmmc_rdata_t *rd = rd_of_chan(UDI_GCB(cb));

	if (rd->bound || rd->gone || cb->meta_version != UDI_X_BLK_VERSION) {
		udi_status_t st = rd->bound || rd->gone ?
			UDI_STAT_CANNOT_BIND : UDI_STAT_ATTR_MISMATCH;

		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, st);
		return;
	}
	udi_cb_alloc(ev_got, UDI_GCB(cb), SDMMC_CB_EVENT,
		     UDI_GCB(cb)->channel);
}

static void
try_child_unbind(sdmmc_rdata_t *rd)
{
	udi_x_blk_info_cb_t *cb = rd->cunbind;

	if (cb == NULL || rd->outstanding > 0 || rd->ev_out)
		return;
	rd->cunbind = NULL;
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	rd->bound = 0;
	rd->ev_pending = 0;
	udi_x_blk_unbind_ack(cb);
	kick(rd);
}

static void
sdmmc_blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	sdmmc_rdata_t *rd = rd_of_chan(UDI_GCB(cb));
	udi_x_blk_io_cb_t *io;

	rd->cunbind = cb;
	/* queued requests end TERMINATED (META_CATALOGUE.md 1.5); the one
	   in progress finishes */
	while (rd->qn > 0) {
		io = rd->q[rd->qh];
		rd->qh = (rd->qh + 1) % SDMMC_QD;
		rd->qn--;
		req_ack(rd, io, UDI_STAT_TERMINATED, 0, 0);
	}
	try_child_unbind(rd);
}

static void
sdmmc_blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(rd_of_chan(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
sdmmc_blk_io_req(udi_x_blk_io_cb_t *io)
{
	sdmmc_rdata_t *rd = rd_of_chan(UDI_GCB(io));

	rd->outstanding++;
	if (rd->cunbind != NULL) {	/* after unbind_req */
		req_ack(rd, io, UDI_STAT_TERMINATED, 0, 0);
		return;
	}
	if (rd->qn >= SDMMC_QD || rd->outstanding > SDMMC_QD) {
		req_ack(rd, io, UDI_STAT_BUSY, 0, 0);
		return;
	}
	if (rd->gone) {
		req_ack(rd, io, req_check(rd, io), 0, 0);
		return;
	}
	/* checked when it reaches the head of the queue */
	rd->q[(rd->qh + rd->qn) % SDMMC_QD] = io;
	rd->qn++;
	kick(rd);
}

static void
sdmmc_blk_event_res(udi_x_blk_event_cb_t *cb)
{
	sdmmc_rdata_t *rd = rd_of_chan(UDI_GCB(cb));
	udi_ubit8_t ev;

	rd->ev_out = 0;
	rd->ev_cb = cb;
	if (rd->ev_pending && rd->cunbind == NULL) {
		ev = rd->ev_pending;
		rd->ev_pending = 0;
		send_event(rd, ev);
		return;
	}
	rd->ev_pending = 0;
	try_child_unbind(rd);
	if (rd->unbind_mgmt != NULL)
		kick(rd);
}

/* ---- management --------------------------------------------------------- */

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
sdmmc_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
sdmmc_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		attr_str(a++, "blk_kind", "disk");
		attr_str(a++, "identifier", "sdmmc");
		attr_str(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SDMMC_OPS_BLK);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* the child never changes (the medium does): park it */
		if (rd->enum_new != NULL || rd->unbind_mgmt != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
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
sdmmc_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	if (!rd->gone) {
		rd->gone = 1;
		send_event(rd, UDI_X_BLK_EV_GONE);
	}
	if (!rd->mbound) {
		try_unbind(rd);		/* never bound: ack */
		return;
	}
	timer_wake(rd);			/* its tick sees stop_reason */
	kick(rd);
}

static void
sdmmc_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sdmmc_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->cmd != NULL) {
		if (rd->cmd->data_buf != NULL)
			udi_buf_free(rd->cmd->data_buf);
		udi_cb_free(UDI_GCB(rd->cmd));
		rd->cmd = NULL;
	}
	if (rd->pbuf != NULL) {
		udi_buf_free(rd->pbuf);
		rd->pbuf = NULL;
	}
	if (rd->ios != NULL) {
		udi_cb_free(UDI_GCB(rd->ios));
		rd->ios = NULL;
	}
	if (rd->timer_cb != NULL) {
		udi_cb_free(rd->timer_cb);
		rd->timer_cb = NULL;
	}
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	if (rd->have_path) {
		udi_buf_path_free(rd->path);
		rd->have_path = 0;
	}
	/* the parent bind cb is ours once bound (UDI_CHANNEL_BOUND); it is
	 * home again after udi_x_mmc_unbind_ack */
	if (rd->mcb != NULL) {
		udi_cb_free(UDI_GCB(rd->mcb));
		rd->mcb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t sdmmc_mgmt_ops = {
	sdmmc_usage_ind,
	sdmmc_enumerate_req,
	sdmmc_devmgmt_req,
	sdmmc_final_cleanup_req
};

static udi_x_mmc_client_ops_t sdmmc_mmc_ops = {
	sdmmc_mmc_channel_event_ind,
	sdmmc_bind_ack,
	sdmmc_unbind_ack,
	sdmmc_cmd_ack,
	sdmmc_ios_ack,
	sdmmc_event_ind
};

static udi_x_blk_provider_ops_t sdmmc_blk_ops = {
	sdmmc_blk_channel_event_ind,
	sdmmc_blk_bind_req,
	sdmmc_blk_unbind_req,
	sdmmc_blk_info_req,
	sdmmc_blk_io_req,
	sdmmc_blk_event_res
};

static udi_ubit8_t sdmmc_flags[6] = { 0 };

static udi_primary_init_t sdmmc_primary_init = {
	&sdmmc_mgmt_ops,
	sdmmc_flags,
	0,
	3,			/* enumeration attributes */
	sizeof (sdmmc_rdata_t),
	0,
	0
};

static udi_ops_init_t sdmmc_ops_init_list[] = {
	{ SDMMC_OPS_MMC, SDMMC_MMC_META, UDI_X_MMC_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sdmmc_mmc_ops, sdmmc_flags },
	{ SDMMC_OPS_BLK, SDMMC_BLK_META, UDI_X_BLK_PROVIDER_OPS_NUM,
	  sizeof (sdmmc_chan_t), (udi_ops_vector_t *)&sdmmc_blk_ops,
	  sdmmc_flags },
	{ 0 }
};

static udi_cb_init_t sdmmc_cb_init_list[] = {
	{ SDMMC_CB_INFO, SDMMC_MMC_META, UDI_X_MMC_INFO_CB_NUM, 0, 0, NULL },
	{ SDMMC_CB_CMD, SDMMC_MMC_META, UDI_X_MMC_CMD_CB_NUM, 0, 0, NULL },
	{ SDMMC_CB_IOS, SDMMC_MMC_META, UDI_X_MMC_IOS_CB_NUM, 0, 0, NULL },
	{ SDMMC_CB_EVENT, SDMMC_BLK_META, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t sdmmc_gcb_init_list[] = {
	{ SDMMC_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sdmmc_primary_init,
	NULL,
	sdmmc_ops_init_list,
	sdmmc_cb_init_list,
	sdmmc_gcb_init_list,
	NULL
};
