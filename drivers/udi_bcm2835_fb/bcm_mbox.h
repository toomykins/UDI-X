/*
 * drivers/udi_bcm2835_fb/bcm_mbox.h -- the BCM2835 VideoCore mailbox and
 * its property channel (channel 8, ARM -> VC), as static functions a UDI
 * driver includes (the same pattern as meta/display/udi_x_display_edid.h:
 * UDI drivers share no code at run time).
 *
 * This file knows nothing about displays.  It is the "firmware channel":
 * a property message builder over one DMA buffer, and a non-blocking
 * request engine (post the buffer's bus address, wait for the answer by
 * interrupt or by a polling tick, time out).  drivers/udi_bcm2835_fb uses
 * it for the framebuffer tags; a later shared firmware driver (power
 * domains, clocks, board identity: PROVENANCE.md, open decision 1) would
 * take this file as it is.
 *
 * Written from public documentation only:
 *   - Broadcom "BCM2835 ARM Peripherals" (2012), 1.2 (the VideoCore bus
 *     address map: the top two bits of a bus address select a cache
 *     alias of SDRAM, 0x0/0x4/0x8/0xC; the ARM sees SDRAM at physical 0)
 *     and 7.5 (ARM basic interrupt 1: "ARM Mailbox").
 *   - The raspberrypi/firmware wiki, "Mailboxes" (mailbox 0 is read by
 *     the ARM: READ 0x00, STATUS 0x18, CONFIG 0x1C; mailbox 1 is written
 *     by the ARM: WRITE 0x20, STATUS 0x38; STATUS bit 31 FULL, bit 30
 *     EMPTY; CONFIG bit 0 enables the "data available" interrupt; a
 *     message is a 28-bit value in bits 31:4 and the channel in 3:0),
 *     "Accessing mailboxes" (wait while FULL before writing; read until
 *     a message of your channel arrives) and "Mailbox property
 *     interface" (the buffer and tag layout, response codes, tag ids).
 *
 * Property buffer (all little-endian 32-bit words, 16-byte aligned):
 *     size (bytes, whole buffer), code (0: request; 0x80000000: success,
 *     0x80000001: error parsing the request), tags..., end tag 0
 * Tag:
 *     id, value buffer size (bytes), code (request: 0; response: bit 31
 *     set, bits 30:0 the length of the response value), value buffer
 *     (padded to 4 bytes)
 * The firmware writes its answer into the same buffer and then posts a
 * message on mailbox 0.  The engine decides completion from the buffer's
 * code word (bit 31), not from the message: a lost or overrun interrupt
 * therefore only delays a completion until the next tick.
 *
 * Concurrency rules the driver keeps: one call at a time (the engine
 * asserts it); the engine owns two CBs (gcb for PIO and DMA sync, tick
 * for its timer); the driver's interrupt handler calls bcm_mbox_event().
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
#ifndef BCM_MBOX_H
#define BCM_MBOX_H

/* ---- registers (offsets in the mailbox register set) ------------------ */

#define MBOX_READ	0x00	/* mailbox 0: VC -> ARM, pops one message */
#define MBOX_STATUS0	0x18
#define MBOX_CONFIG0	0x1C
#define MBOX_WRITE	0x20	/* mailbox 1: ARM -> VC */
#define MBOX_STATUS1	0x38
#define MBOX_REGS_LEN	0x40

#define MBOX_FULL_BIT	31	/* STATUS */
#define MBOX_EMPTY_BIT	30
#define MBOX_IRQ_DATA	0x01	/* CONFIG: data-available interrupt */
#define MBOX_DEPTH	8	/* messages a mailbox holds */

#define MBOX_CH_PROP	8	/* property tags, ARM -> VC */

/* bus address -> ARM physical (BCM2835 ARM Peripherals 1.2) */
#define MBOX_BUS_TO_PHYS(a)	((a) & 0x3FFFFFFFUL)

/* ---- property interface ---------------------------------------------- */

#define PROP_REQUEST	0x00000000UL
#define PROP_SUCCESS	0x80000000UL
#define PROP_RESP_BIT	0x80000000UL

#define TAG_END			0x00000000UL
#define TAG_FW_REVISION		0x00000001UL	/* -> u32 */
#define TAG_BOARD_MODEL		0x00010001UL	/* -> u32 */
#define TAG_BOARD_REVISION	0x00010002UL	/* -> u32 */
#define TAG_BOARD_MAC		0x00010003UL	/* -> 6 bytes */
#define TAG_BOARD_SERIAL	0x00010004UL	/* -> u64 */
#define TAG_ARM_MEMORY		0x00010005UL	/* -> base, size */
#define TAG_VC_MEMORY		0x00010006UL	/* -> base, size */
#define TAG_GET_POWER_STATE	0x00020001UL	/* device id -> id, state */
#define TAG_SET_POWER_STATE	0x00028001UL	/* id, state -> id, state */
#define TAG_GET_EDID_BLOCK	0x00030020UL	/* block -> block, status,
						   128 bytes */
#define TAG_FB_ALLOCATE		0x00040001UL	/* align -> base, size */
#define TAG_FB_RELEASE		0x00048001UL
#define TAG_FB_BLANK		0x00040002UL	/* state -> state */
#define TAG_FB_GET_PHYS		0x00040003UL	/* -> w, h */
#define TAG_FB_SET_PHYS		0x00048003UL	/* w, h -> w, h */
#define TAG_FB_SET_VIRT		0x00048004UL	/* w, h -> w, h */
#define TAG_FB_SET_DEPTH	0x00048005UL	/* bpp -> bpp */
#define TAG_FB_SET_PIXEL_ORDER	0x00048006UL	/* 0 BGR, 1 RGB */
#define TAG_FB_GET_PITCH	0x00040008UL	/* -> bytes per line */
#define TAG_FB_SET_VIRT_OFFSET	0x00048009UL	/* x, y -> x, y */

/* power domain ids (TAG_*_POWER_STATE): for the open decision only */
#define POWER_DEV_USB_HCD	3

/* ---- the engine ------------------------------------------------------- */

#define MBOX_BUF_SIZE	1024	/* property buffer, bytes */
#define MBOX_MEM_SIZE	16	/* trans memory: value, last, count */
#define MBOX_TICK_MS	5	/* polling tick while a call is out */
#define MBOX_TIMEOUT_MS	2000

/* trans entry labels on the mailbox handle */
#define MBOX_L_SEND	1	/* mem[0] -> WRITE unless FULL (END 1) */
#define MBOX_L_DRAIN	2	/* pop mailbox 0 until EMPTY; END count */
#define MBOX_L_CONFIG	3	/* mem[0] -> CONFIG0 */

typedef void bcm_mbox_done_t(void *owner, udi_status_t status);

enum {
	MB_IDLE,		/* no call */
	MB_SYNC_OUT,		/* gcb: udi_dma_sync before posting */
	MB_SEND,		/* gcb: the post trans */
	MB_WAIT,		/* posted; gcb free */
	MB_DRAIN,		/* gcb: draining mailbox 0 */
	MB_SYNC_IN,		/* gcb: udi_dma_sync before reading */
	MB_CONFIG		/* gcb: CONFIG0 write (no call out) */
};

typedef struct {
	void		*owner;		/* argument of done() */
	udi_cb_t	*gcb;		/* PIO and DMA sync */
	udi_cb_t	*tick;		/* the polling timer */
	udi_pio_handle_t pio;		/* the mailbox registers */
	udi_ubit32_t	*mem;		/* trans memory */
	udi_dma_handle_t dma;		/* the property buffer */
	udi_ubit8_t	*buf;
	udi_ubit32_t	bus;		/* its bus address (16-byte aligned) */
	udi_ubit32_t	len;		/* bytes built */
	bcm_mbox_done_t	*done;
	bcm_mbox_done_t	*config_done;
	udi_ubit8_t	state;
	udi_boolean_t	recheck;	/* an event came while gcb was busy */
	udi_boolean_t	recheck_ev;	/* ... and it was the interrupt */
	udi_boolean_t	by_ev;		/* the check running is the irq's */
	udi_boolean_t	tick_on;
	udi_boolean_t	dead;		/* a call timed out: buffer unsafe */
	udi_ubit32_t	waited_ms;
	/* statistics: calls, completions seen on the interrupt / on the
	   tick (or posting), mailbox-full retries, messages popped */
	udi_ubit32_t	n_calls, n_by_event, n_by_tick, n_full, n_popped;
} bcm_mbox_t;

/* ---- buffer access (little-endian whatever the CPU) ------------------- */

static void
bcm_put32(bcm_mbox_t *mb, udi_ubit32_t off, udi_ubit32_t v)
{
	udi_ubit8_t *p = mb->buf + off;

	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
bcm_get32(bcm_mbox_t *mb, udi_ubit32_t off)
{
	udi_ubit8_t *p = mb->buf + off;

	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* ---- message builder -------------------------------------------------- */

/* start a message */
static void
bcm_prop_begin(bcm_mbox_t *mb)
{
	udi_assert(mb->state == MB_IDLE);
	mb->len = 8;
}

/*
 * Append tag `id' with a value buffer of `vlen' bytes, the first
 * `nreq' 32-bit request words taken from req (may be NULL if 0).
 * Returns the tag's offset (for bcm_prop_resp), 0 if it does not fit.
 */
static udi_ubit32_t
bcm_prop_tag(bcm_mbox_t *mb, udi_ubit32_t id, udi_ubit32_t vlen,
	     const udi_ubit32_t *req, udi_ubit32_t nreq)
{
	udi_ubit32_t off = mb->len, i, pad = (vlen + 3) & ~3UL;

	if (nreq * 4 > pad || off + 12 + pad + 4 > MBOX_BUF_SIZE)
		return 0;
	bcm_put32(mb, off, id);
	bcm_put32(mb, off + 4, pad);
	bcm_put32(mb, off + 8, PROP_REQUEST);
	for (i = 0; i < pad; i += 4)
		bcm_put32(mb, off + 12 + i, i / 4 < nreq ? req[i / 4] : 0);
	mb->len = off + 12 + pad;
	return off;
}

/* one-word request convenience */
static udi_ubit32_t
bcm_prop_tag1(bcm_mbox_t *mb, udi_ubit32_t id, udi_ubit32_t vlen,
	      udi_ubit32_t a)
{
	return bcm_prop_tag(mb, id, vlen, &a, 1);
}

static udi_ubit32_t
bcm_prop_tag2(bcm_mbox_t *mb, udi_ubit32_t id, udi_ubit32_t a,
	      udi_ubit32_t b)
{
	udi_ubit32_t r[2];

	r[0] = a;
	r[1] = b;
	return bcm_prop_tag(mb, id, 8, r, 2);
}

/* finish: end tag, size, request code */
static void
bcm_prop_end(bcm_mbox_t *mb)
{
	bcm_put32(mb, mb->len, TAG_END);
	mb->len += 4;
	/* the buffer size is a multiple of 16 (the firmware wiki's
	   examples; the alignment is required, the size is safe) */
	while (mb->len & 15) {
		bcm_put32(mb, mb->len, 0);
		mb->len += 4;
	}
	bcm_put32(mb, 0, mb->len);
	bcm_put32(mb, 4, PROP_REQUEST);
}

/* the whole message succeeded (code 0x80000000) */
static int
bcm_prop_ok(bcm_mbox_t *mb)
{
	return bcm_get32(mb, 4) == PROP_SUCCESS;
}

/*
 * The response value of the tag at `off' if the firmware answered it
 * with at least `min' bytes: the offset of its value, else 0.
 */
static udi_ubit32_t
bcm_prop_resp(bcm_mbox_t *mb, udi_ubit32_t off, udi_ubit32_t min)
{
	udi_ubit32_t code, vlen;

	if (off == 0 || !bcm_prop_ok(mb))
		return 0;
	vlen = bcm_get32(mb, off + 4);
	code = bcm_get32(mb, off + 8);
	if (!(code & PROP_RESP_BIT) || (code & ~PROP_RESP_BIT) < min ||
	    vlen < min)
		return 0;
	return off + 12;
}

/* ---- PIO ------------------------------------------------------------- */

#define MB_B4		UDI_PIO_4BYTE
#define MB_B2		UDI_PIO_2BYTE
#define MB_B1		UDI_PIO_1BYTE
#define MB_R0		UDI_PIO_R0
#define MB_R1		UDI_PIO_R1
#define MB_R2		UDI_PIO_R2
#define MB_R3		UDI_PIO_R3
#define MB_R7		UDI_PIO_R7
#define MB_MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MB_IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), MB_B2, (v) }
#define MB_LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), MB_B4, (rd) }
#define MB_STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), MB_B4, (rs) }
#define MB_IN(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), MB_B4, (off) }
#define MB_OUT(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), MB_B4, (off) }
#define MB_SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), MB_B4, (n) }
#define MB_ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), MB_B4, (v) }
#define MB_ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), MB_B4, (v) }
#define MB_LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define MB_BR(n)	{ UDI_PIO_BRANCH, 0, (n) }
#define MB_SKIPZ(r)	{ UDI_PIO_CSKIP + (r), MB_B4, UDI_PIO_Z }
#define MB_SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), MB_B4, UDI_PIO_NZ }
#define MB_ENDI(v)	{ UDI_PIO_END_IMM, MB_B2, (v) }
#define MB_END(r)	{ UDI_PIO_END, MB_B2, (r) }
/* r = STATUSn's EMPTY / FULL bit */
#define MB_EMPTY(r)	MB_IN(r, MBOX_STATUS0), MB_SHR(r, MBOX_EMPTY_BIT), \
			MB_ANDI(r, 1)
#define MB_FULL(r)	MB_IN(r, MBOX_STATUS1), MB_SHR(r, MBOX_FULL_BIT), \
			MB_ANDI(r, 1)

/* the region's list (mem: [0] value in, [1] last popped, [2] count) */
static udi_pio_trans_t bcm_mbox_list[] = {
	MB_ENDI(0),
	MB_LABEL(MBOX_L_SEND),
	MB_FULL(MB_R0),
	MB_SKIPZ(MB_R0), MB_ENDI(1),		/* full: try again later */
	MB_IMM(MB_R7, 0), MB_LDM(MB_R7, MB_R1),
	MB_OUT(MB_R1, MBOX_WRITE),
	MB_ENDI(0),
	MB_LABEL(MBOX_L_DRAIN),
	MB_IMM(MB_R2, 0),
	MB_IMM(MB_R3, MBOX_DEPTH),
	MB_LABEL(8),
	MB_EMPTY(MB_R0),
	MB_SKIPZ(MB_R0), MB_BR(9),		/* empty: done */
	MB_IN(MB_R1, MBOX_READ),
	MB_IMM(MB_R7, 4), MB_STM(MB_R7, MB_R1),
	MB_ADDI(MB_R2, 1),
	MB_ADDI(MB_R3, MB_MINUS(1)),
	MB_SKIPZ(MB_R3), MB_BR(8),
	MB_LABEL(9),
	MB_IMM(MB_R7, 8), MB_STM(MB_R7, MB_R2),
	MB_END(MB_R2),
	MB_LABEL(MBOX_L_CONFIG),
	MB_IMM(MB_R7, 0), MB_LDM(MB_R7, MB_R1),
	MB_OUT(MB_R1, MBOX_CONFIG0),
	MB_ENDI(0)
};

/*
 * Interrupt preprocessing (labels 1-3; 0 arms): mailbox 0 not empty ->
 * pop it (up to its depth; that drops the level-triggered line) and
 * claim; the low 16 bits of the last message are the intr_result.
 * Empty -> not ours.
 */
static udi_pio_trans_t bcm_mbox_isr_list[] = {
	MB_IMM(MB_R0, UDI_INTR_NO_EVENT), MB_IMM(MB_R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + MB_R1, MB_B1, MB_R0 },
	MB_ENDI(0),
	MB_LABEL(1), MB_LABEL(2), MB_LABEL(3),
	MB_EMPTY(MB_R0),
	MB_SKIPZ(MB_R0), MB_BR(9),
	MB_IMM(MB_R3, MBOX_DEPTH),
	MB_LABEL(8),
	MB_IN(MB_R1, MBOX_READ),
	MB_ADDI(MB_R3, MB_MINUS(1)),
	MB_SKIPNZ(MB_R3), MB_BR(10),
	MB_EMPTY(MB_R0),
	MB_SKIPNZ(MB_R0), MB_BR(8),
	MB_LABEL(10),
	MB_IMM(MB_R0, 0), MB_IMM(MB_R2, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + MB_R2, MB_B1, MB_R0 },
	MB_END(MB_R1),
	MB_LABEL(9),
	MB_IMM(MB_R0, UDI_INTR_UNCLAIMED), MB_IMM(MB_R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + MB_R1, MB_B1, MB_R0 },
	MB_ENDI(0)
};

#define BCM_MBOX_NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the request engine ------------------------------------------------- */

static void bcm_mbox_check(bcm_mbox_t *mb, udi_boolean_t by_ev);

static void
bcm_mbox_finish(bcm_mbox_t *mb, udi_status_t st)
{
	bcm_mbox_done_t *done = mb->done;

	if (mb->tick_on) {
		udi_timer_cancel(mb->tick);
		mb->tick_on = FALSE;
	}
	mb->state = MB_IDLE;
	mb->recheck = FALSE;
	mb->done = NULL;
	done(mb->owner, st);
}

static void bcm_mbox_tick(udi_cb_t *gcb);

static void
bcm_mbox_arm(bcm_mbox_t *mb)
{
	udi_time_t t;

	if (mb->tick_on)
		return;
	t.seconds = 0;
	t.nanoseconds = MBOX_TICK_MS * 1000000UL;
	mb->tick_on = TRUE;
	udi_timer_start(bcm_mbox_tick, mb->tick, t);
}

static void
bcm_mbox_sync_in_done(udi_cb_t *gcb)
{
	bcm_mbox_t *mb = gcb->context;
	udi_ubit32_t code = bcm_get32(mb, 4);

	mb->state = MB_WAIT;
	if (code & PROP_RESP_BIT) {
		/* answered (0x80000000) or refused (0x80000001) */
		if (mb->by_ev)
			mb->n_by_event++;
		else
			mb->n_by_tick++;
		bcm_mbox_finish(mb, code == PROP_SUCCESS ? UDI_OK :
				UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (mb->recheck) {
		bcm_mbox_check(mb, mb->recheck_ev);
		return;
	}
	bcm_mbox_arm(mb);
}

static void
bcm_mbox_drained(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		 udi_ubit16_t result)
{
	bcm_mbox_t *mb = gcb->context;

	(void)buf;
	(void)st;
	mb->n_popped += result;
	mb->state = MB_SYNC_IN;
	udi_dma_sync(bcm_mbox_sync_in_done, mb->gcb, mb->dma, 0, mb->len,
		     UDI_DMA_IN);
}

/* gcb free and a call out: drain mailbox 0, then look at the code */
static void
bcm_mbox_check(bcm_mbox_t *mb, udi_boolean_t by_ev)
{
	mb->by_ev = by_ev;
	mb->recheck = FALSE;
	mb->recheck_ev = FALSE;
	mb->state = MB_DRAIN;
	udi_pio_trans(bcm_mbox_drained, mb->gcb, mb->pio, MBOX_L_DRAIN,
		      NULL, mb->mem);
}

static void bcm_mbox_send(bcm_mbox_t *mb);

static void
bcm_mbox_tick(udi_cb_t *gcb)
{
	bcm_mbox_t *mb = gcb->context;

	mb->tick_on = FALSE;
	mb->waited_ms += MBOX_TICK_MS;
	if (mb->waited_ms >= MBOX_TIMEOUT_MS &&
	    (mb->state == MB_WAIT || mb->state == MB_SEND)) {
		/* posted and never answered: the firmware may still write
		   the buffer later, so never post it again (bcm_mbox_call
		   refuses from now on).  Mailbox 1 full for that long:
		   nothing was posted, the next call may try again. */
		if (mb->state == MB_WAIT)
			mb->dead = TRUE;
		bcm_mbox_finish(mb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (mb->state) {
	case MB_SEND:			/* mailbox 1 was full: retry */
		bcm_mbox_send(mb);
		return;
	case MB_WAIT:
		bcm_mbox_check(mb, FALSE);
		return;
	default:			/* gcb busy: look again after */
		mb->recheck = TRUE;
		return;
	}
}

static void
bcm_mbox_sent(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	      udi_ubit16_t result)
{
	bcm_mbox_t *mb = gcb->context;

	(void)buf;
	if (st != UDI_OK) {
		bcm_mbox_finish(mb, st);
		return;
	}
	if (result != 0) {
		mb->n_full++;	/* stays MB_SEND; the tick retries */
		bcm_mbox_arm(mb);
		return;
	}
	mb->state = MB_WAIT;
	if (mb->recheck) {
		bcm_mbox_check(mb, mb->recheck_ev);
		return;
	}
	bcm_mbox_arm(mb);
}

static void
bcm_mbox_send(bcm_mbox_t *mb)
{
	mb->state = MB_SEND;
	mb->mem[0] = (mb->bus & ~0xFUL) | MBOX_CH_PROP;
	udi_pio_trans(bcm_mbox_sent, mb->gcb, mb->pio, MBOX_L_SEND, NULL,
		      mb->mem);
}

static void
bcm_mbox_synced_out(udi_cb_t *gcb)
{
	bcm_mbox_send(gcb->context);
}

/*
 * Post the built message; done(owner, status) when the firmware has
 * answered (UDI_OK: code 0x80000000; read the tags with bcm_prop_resp),
 * refused it (UDI_STAT_NOT_UNDERSTOOD), or not answered within
 * MBOX_TIMEOUT_MS (UDI_STAT_HW_PROBLEM; the engine is dead after that).
 * Never blocks; done may run before this returns.
 */
static void
bcm_mbox_call(bcm_mbox_t *mb, bcm_mbox_done_t *done)
{
	udi_assert(mb->state == MB_IDLE && mb->done == NULL);
	mb->done = done;
	mb->n_calls++;
	if (mb->dead) {
		mb->state = MB_WAIT;
		bcm_mbox_finish(mb, UDI_STAT_HW_PROBLEM);
		return;
	}
	mb->waited_ms = 0;
	mb->recheck = mb->recheck_ev = FALSE;
	mb->state = MB_SYNC_OUT;
	udi_dma_sync(bcm_mbox_synced_out, mb->gcb, mb->dma, 0, mb->len,
		     UDI_DMA_OUT);
}

/* the driver's interrupt handler: mailbox 0 had data (already popped) */
static void
bcm_mbox_event(bcm_mbox_t *mb)
{
	switch (mb->state) {
	case MB_WAIT:
		bcm_mbox_check(mb, TRUE);
		return;
	case MB_IDLE:
	case MB_CONFIG:
		return;		/* a stale message */
	default:
		mb->recheck = TRUE;	/* answered while posting */
		mb->recheck_ev = TRUE;
		return;
	}
}

/* engine idle (no call, no config write): a driver may tear down */
static int
bcm_mbox_idle(bcm_mbox_t *mb)
{
	return mb->state == MB_IDLE && !mb->tick_on;
}

static void
bcm_mbox_configured(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result)
{
	bcm_mbox_t *mb = gcb->context;
	bcm_mbox_done_t *done = mb->config_done;

	(void)buf;
	(void)result;
	mb->state = MB_IDLE;
	mb->config_done = NULL;
	done(mb->owner, st);
}

/* write CONFIG0 (MBOX_IRQ_DATA or 0); engine idle; done(owner, st) */
static void
bcm_mbox_config(bcm_mbox_t *mb, udi_ubit32_t v, bcm_mbox_done_t *done)
{
	udi_assert(mb->state == MB_IDLE);
	mb->state = MB_CONFIG;
	mb->config_done = done;
	mb->mem[0] = v;
	udi_pio_trans(bcm_mbox_configured, mb->gcb, mb->pio, MBOX_L_CONFIG,
		      NULL, mb->mem);
}

#endif /* BCM_MBOX_H */
