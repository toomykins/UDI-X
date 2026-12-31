/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_uftdi/uftdi.c -- UDI driver for the FTDI FT232BM USB serial
 * bridge, a udi_x_serial provider of KIND_USB_BRIDGE. Its parent is udi_usbd
 * through udi_usbdi. Strict ISO C90, one region, one port.
 *
 * The chip has one vendor-specific interface with a bulk endpoint each way.
 * Vendor requests on the default pipe set the line. Every packet from the
 * chip starts with two status bytes, the modem inputs and the line status.
 * An idle chip sends such a pair alone every 16 ms, an idle QEMU nothing.
 *
 * Transmit: up to FT_OUT_LEN queued bytes go into one bulk transfer, and one
 * transfer runs at a time. The chip refuses data (NAK) while its buffer is
 * full or its flow control holds it, so a transfer has no timeout. FLUSH and
 * unbind give it FT_GRACE_MS to end and then abort it. A host controller
 * driver may not know how much of an aborted transfer went out: what the
 * client is told then is the least.
 *
 * Receive: FT_N_IN transfers of one packet each are kept at the endpoint while
 * the ring has room for all they may bring. A longer transfer would not end
 * when the data does: QEMU sends nothing after a last packet that is full.
 * Without a transfer the chip keeps the data and its flow control stops the
 * sender. The driver itself never drops a byte.
 *
 * XON/XOFF: the chip does it, and so does the driver, which has the client's
 * limits. A chip that has consumed the characters leaves the driver nothing
 * to do. QEMU's model passes them on.
 *
 * Default pipe: one vendor request at a time, for the immediate control
 * requests first (now[]), then for the current queued one (cur).
 */

#define UDI_VERSION		0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION	0x091
#endif
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_serial.h>

#define FT_META_DI	1
#define FT_META_SER	2

#define FT_OPS_DI	1
#define FT_OPS_SER	2

#define FT_CB_BIND	1
#define FT_CB_INTFC	2
#define FT_CB_XFER	3
#define FT_CB_PIPE	4
#define FT_CB_RX	5
#define FT_CB_GCB	6

#define FT_N_IN		4	/* bulk IN transfers; udi_usbd has 16 for all */
#define FT_PACKET	64	/* full speed bulk */
#define FT_OUT_LEN	(8 * FT_PACKET)
#define FT_IN_MOST	(FT_PACKET - 2)	/* received bytes in one packet */
#define FT_RING		3584U	/* receive buffer, below udi_mem_alloc()'s
				 * guaranteed 4000 bytes */
#define FT_HIGH		(FT_RING * 3 / 4)
#define FT_LOW		(FT_RING / 4)
#define FT_TXQ		32	/* tx_reqs outstanding (max_req) */
#define FT_N_RX		4	/* rx cbs we own */
#define FT_CTL_MS	1000	/* a vendor request */
#define FT_POLL_MS	10	/* between looks at the transmitter */
#define FT_GRACE_MS	50	/* before a transfer is aborted */
#define FT_ABORT_MS	1	/* before udi_channel_op_abort() is obeyed */
#define FT_N_ABORT	(FT_TXQ + UDI_X_SERIAL_CTRL_MAX)
#define FT_MAX_ERRORS	5	/* in a row on one endpoint */

/* vendor requests */
#define FTDI_RESET	0
#define FTDI_MODEM_CTRL	1
#define FTDI_FLOW_CTRL	2
#define FTDI_SET_BAUD	3
#define FTDI_SET_DATA	4
#define FTDI_MODEM_STAT	5

#define RESET_ALL	0	/* wValue of FTDI_RESET */
#define RESET_PURGE_RX	1
#define RESET_PURGE_TX	2
#define DATA_BREAK	0x4000	/* wValue of FTDI_SET_DATA */
#define FLOW_RTS_CTS	0x0100	/* wIndex of FTDI_FLOW_CTRL */
#define FLOW_DTR_DSR	0x0200
#define FLOW_XON_XOFF	0x0400

/* The first status byte has the bits of UDI_X_SERIAL_CTS to DCD. */
#define MODEM_INPUTS	0xF0
#define MODEM_OUTPUTS	(UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS)
/* the second one */
#define LS_OVERRUN	0x02
#define LS_PARITY	0x04
#define LS_FRAMING	0x08
#define LS_BREAK	0x10
#define LS_ERRORS	0x1E
#define LS_TEMT		0x40	/* transmitter and buffer empty */

#define BAUD_CLOCK	24000000UL	/* counted in eighths of a divisor */
#define BAUD_MAX	3000000UL
#define BAUD_MIN	184UL
#define DIVISOR_MAX	0x1FFFFUL	/* 16383 and 7/8 */

#define RX_ERRORS	(UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_PARITY | \
			 UDI_X_SERIAL_RX_FRAMING | UDI_X_SERIAL_RX_BREAK)

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} ft_chan_t;

/* line settings in the chip's encoding */
typedef struct {
	udi_ubit32_t	baud;		/* what the divisor gives */
	udi_ubit16_t	div_value, div_index;
	udi_ubit16_t	data;		/* without DATA_BREAK */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* */
	udi_ubit8_t	xon, xoff;
	unsigned	high, low;	/* ring levels */
} ft_line_t;

/* the counters of info_req */
typedef struct {
	udi_ubit32_t	rx_bytes, tx_bytes;
	udi_ubit32_t	overruns, sw_overruns, parity_errs, framing_errs, breaks;
	udi_ubit32_t	cts, dsr, rng, dcd;
} ft_count_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
/* who gets the answer to the vendor request; V_DROP: nobody any more */
enum { V_NONE, V_PROBE, V_OPEN, V_NOW, V_CUR, V_CLOSE, V_DROP };
/* the bulk OUT transfer */
enum { T_IDLE, T_BUF, T_SENT };
/* the current queued control request */
enum { K_NONE, K_LINE, K_UNDO, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF };
/* steps of a FLUSH */
enum { F_START, F_TX, F_RX };
/* steps that program the line, FTDI_FLOW_CTRL last */
#define LINE_STEPS	4
/* steps of a client's bind: reset, the line, read the modem inputs */
#define OPEN_STATUS	(1 + LINE_STEPS)

#define PIPE_ABORT_OUT	0x01	/* carried out in this order */
#define PIPE_CLEAR_OUT	0x02
#define PIPE_ABORT_IN	0x04
#define PIPE_CLEAR_IN	0x08

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bound_cb;	/* UDI_CHANNEL_BOUND, not completed */
	udi_channel_t	di_chan;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *ctl_x, *out_x, *in_x[FT_N_IN];
	udi_cb_t	*poll_gcb, *time_gcb, *grace_gcb, *abort_gcb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	di_bound, opened, closing;
	udi_boolean_t	running;	/* bind done */
	udi_boolean_t	dead;		/* unplugged, or nothing works */
	udi_ubit16_t	product;
	udi_ubit8_t	ep_in, ep_out, packet;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;

	/* default pipe */
	int		owner;		/* V_* */
	int		step;		/* V_OPEN */
	udi_ubit8_t	status[2];	/* from FTDI_MODEM_STAT */

	/* abort and clear requests */
	unsigned	pipe_want, pipe_now;	/* PIPE_* */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_bind, *child_unbind;
	int		u_step;

	/* the line */
	ft_line_t	line, new_line;
	udi_ubit8_t	outputs;	/* DTR and RTS as set */
	udi_ubit8_t	inputs, inputs_delta;
	udi_ubit8_t	last_ls;	/* errors in the last packet */
	udi_boolean_t	breaking;

	/* transmit */
	udi_x_serial_data_cb_t *txq[FT_TXQ];
	unsigned	t_head, t_n;
	unsigned	t_off;		/* bytes of the first one sent */
	int		out;		/* T_* */
	udi_ubit8_t	out_data[FT_OUT_LEN];
	unsigned	out_len;
	unsigned	out_reqs;	/* tx_reqs with bytes in it */
	udi_boolean_t	out_fc, out_x_char;	/* what it starts with */
	udi_boolean_t	out_xoff;	/* out_fc: XOFF, not XON */
	udi_boolean_t	out_cancel;	/* being aborted for cancel_st */
	unsigned	cancel_n;	/* first tx_reqs to answer then */
	udi_status_t	cancel_st;
	udi_boolean_t	grace;		/* grace_gcb's timer runs */
	udi_boolean_t	out_fix;	/* its halt is being cleared */
	int		out_errors;
	udi_boolean_t	flushing;	/* nothing may start */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	udi_boolean_t	told_xoff;	/* the far end was told XOFF */
	udi_boolean_t	have_x_char;	/* SEND_XCHAR */
	udi_ubit8_t	x_char;

	/* receive */
	udi_ubit8_t	*ring;		/* FT_RING bytes */
	udi_ubit8_t	*ringf;		/* their error flags */
	unsigned	r_head, r_n;
	udi_ubit8_t	pend_flags;	/* errors after the last byte */
	udi_boolean_t	pend_modem, pend_gone;
	udi_boolean_t	throttled;
	udi_boolean_t	in_busy[FT_N_IN];
	int		n_in;
	udi_boolean_t	in_fix;
	int		in_errors;
	udi_x_serial_data_cb_t *rx_free[FT_N_RX];
	int		n_rx, n_rx_free;

	/* control */
	udi_x_serial_ctrl_cb_t *now[UDI_X_SERIAL_CTRL_MAX];
	int		now_head, now_n;
	int		f_step;		/* the first one, if a FLUSH */
	udi_x_serial_ctrl_cb_t *ctrlq[UDI_X_SERIAL_CTRL_MAX];
	int		c_head, c_n;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;		/* K_* */
	int		k_step, k_last;	/* K_LINE, K_UNDO */
	udi_status_t	k_st;
	unsigned	drain_n;	/* tx_reqs a DRAIN still waits for */
	udi_boolean_t	polling;	/* poll_gcb's timer runs */
	udi_boolean_t	timing;		/* time_gcb's timer runs */

	/* requests that the client wants back, each one named once */
	udi_cb_t	*aborts[FT_N_ABORT];
	unsigned	n_abort;
	udi_boolean_t	aborting;	/* abort_gcb's timer runs */

	ft_count_t	count;		/* since the client's bind */
} ft_rdata_t;

#define CHAN_RD(cb)	((ft_rdata_t *)((ft_chan_t *)UDI_GCB(cb)->context)->rdata)

static void run(ft_rdata_t *rd);
static void start_timer(udi_timer_expired_call_t *call, udi_cb_t *gcb,
			udi_ubit32_t ms);
static void open_step(ft_rdata_t *rd);

/* ---- vendor requests ----------------------------------------------------- */

/* The answer goes to vendor_done(). in: read the two status bytes. */
static void
vendor(ft_rdata_t *rd, int owner, udi_ubit8_t req, udi_ubit16_t value,
       udi_ubit16_t index, udi_boolean_t in)
{
	udi_usbdi_xfer_cb_t *x = rd->ctl_x;

	rd->owner = owner;
	x->ep_addr = 0;
	x->flags = (udi_ubit8_t)(UDI_USBDI_XFER_SETUP |
		(in ? UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0));
	x->result = UDI_USB_OK;
	x->setup[0] = (udi_ubit8_t)(in ? 0xC0 : 0x40);	/* vendor, device */
	x->setup[1] = req;
	x->setup[2] = (udi_ubit8_t)value;
	x->setup[3] = (udi_ubit8_t)(value >> 8);
	x->setup[4] = (udi_ubit8_t)index;
	x->setup[5] = (udi_ubit8_t)(index >> 8);
	x->setup[6] = (udi_ubit8_t)(in ? 2 : 0);
	x->setup[7] = 0;
	x->data_buf = NULL;
	x->length = in ? 2 : 0;
	x->actual = 0;
	x->timeout_ms = FT_CTL_MS;
	udi_usbdi_xfer_req(x);
}

static void
line_step(ft_rdata_t *rd, int owner, int step, const ft_line_t *l)
{
	udi_ubit16_t flow;

	switch (step) {
	case 0:			/* first, as it is refused most easily */
		vendor(rd, owner, FTDI_SET_DATA, l->data, 0, FALSE);
		return;
	case 1:
		vendor(rd, owner, FTDI_SET_BAUD, l->div_value, l->div_index,
		       FALSE);
		return;
	case 2:			/* flow control may have changed RTS or DTR */
		vendor(rd, owner, FTDI_MODEM_CTRL,
		       (udi_ubit16_t)(MODEM_OUTPUTS << 8 | rd->outputs), 0,
		       FALSE);
		return;
	default:
		flow = 0;
		if (l->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
			flow = FLOW_RTS_CTS;
		else if (l->flow & UDI_X_SERIAL_FLOW_DTR_DSR)
			flow = FLOW_DTR_DSR;
		else if ((l->flow & UDI_X_SERIAL_FLOW_XON_XOFF) ==
			 UDI_X_SERIAL_FLOW_XON_XOFF)
			flow = FLOW_XON_XOFF;	/* one way: ours alone */
		vendor(rd, owner, FTDI_FLOW_CTRL, (udi_ubit16_t)
		       (flow == FLOW_XON_XOFF ? l->xoff << 8 | l->xon : 0),
		       flow, FALSE);
		return;
	}
}

/*
 * The divisor of 3 MHz counts in eighths. The chip has 1 (as 0), 1.5 (as 1)
 * and everything from 2 up. FALSE if no divisor is within 3% of the rate.
 */
static udi_boolean_t
line_baud(ft_line_t *l, udi_ubit32_t baud)
{
	/* the codes of 0/8 to 7/8 */
	static const udi_ubit8_t fraction[8] = { 0, 3, 2, 4, 1, 5, 6, 7 };
	udi_ubit32_t n, real, off;
	unsigned f;

	if (baud == 0 || baud > BAUD_MAX)
		return FALSE;
	n = (BAUD_CLOCK + baud / 2) / baud;
	if (n > DIVISOR_MAX)
		return FALSE;
	if (n < 16)
		n = n < 10 ? 8 : n < 14 ? 12 : 16;
	real = BAUD_CLOCK / n;
	off = real > baud ? real - baud : baud - real;
	if (off > baud / 100 * 3)
		return FALSE;
	f = n < 16 ? 0 : fraction[n & 7];
	l->baud = real;
	l->div_value = (udi_ubit16_t)(n == 8 ? 0 : n == 12 ? 1 :
				      (n >> 3) | (f & 3) << 14);
	l->div_index = (udi_ubit16_t)(f >> 2);
	return TRUE;
}

/* SET_LINE: check the settings and encode them in new_line */
static udi_status_t
line_check(ft_rdata_t *rd, const udi_x_serial_ctrl_cb_t *cb)
{
	ft_line_t *l = &rd->new_line;
	udi_ubit8_t f = cb->flow;

	/* the chip has one kind of flow control at a time */
	if (f & ~UDI_X_SERIAL_FLOW_XON_XOFF && f != UDI_X_SERIAL_FLOW_RTS_CTS &&
	    f != UDI_X_SERIAL_FLOW_DTR_DSR)
		return UDI_STAT_NOT_SUPPORTED;
	if ((cb->data_bits != 7 && cb->data_bits != 8) ||
	    cb->parity > UDI_X_SERIAL_PARITY_SPACE ||
	    /* 1.5 is defined with 5 data bits only */
	    (cb->stop_bits != UDI_X_SERIAL_STOP_1 &&
	     cb->stop_bits != UDI_X_SERIAL_STOP_2) ||
	    !line_baud(l, cb->baud))
		return UDI_STAT_INVALID_STATE;
	l->high = cb->xoff_limit ? cb->xoff_limit : FT_HIGH;
	l->low = cb->xon_limit ? cb->xon_limit : FT_LOW;
	if (l->high > FT_RING || l->low >= l->high)
		return UDI_STAT_INVALID_STATE;
	if (l->high > FT_RING - FT_IN_MOST)	/* rx_post() stops there */
		l->high = FT_RING - FT_IN_MOST;
	/* the codes of parity and stop bits are the interface's */
	l->data = (udi_ubit16_t)(cb->data_bits | cb->parity << 8 |
				 cb->stop_bits << 11);
	l->flow = f;
	l->xon = (udi_ubit8_t)(cb->xon_char ? cb->xon_char : 0x11);
	l->xoff = (udi_ubit8_t)(cb->xoff_char ? cb->xoff_char : 0x13);
	return UDI_OK;
}

/* ---- abort and clear, one at a time -------------------------------------- */

static void
pipe_kick(ft_rdata_t *rd)
{
	unsigned op;

	if (rd->pipe_now != 0 || rd->pipe_want == 0)
		return;
	op = rd->pipe_want & (0U - rd->pipe_want);	/* the lowest */
	rd->pipe_want &= ~op;
	rd->pipe_now = op;
	rd->pipe_cb->op = (op & (PIPE_ABORT_OUT | PIPE_ABORT_IN)) ?
		UDI_USBDI_PIPE_ABORT : UDI_USBDI_PIPE_CLEAR_HALT;
	rd->pipe_cb->ep_addr = (op & (PIPE_ABORT_OUT | PIPE_CLEAR_OUT)) ?
		rd->ep_out : rd->ep_in;
	rd->pipe_cb->result = UDI_USB_OK;
	udi_usbdi_pipe_req(rd->pipe_cb);
}

/* ---- transmit ------------------------------------------------------------ */

/* The client gets cb back and may use it again: an abort was not for that. */
static void
abort_forget(ft_rdata_t *rd, const udi_cb_t *cb)
{
	unsigned i;

	for (i = 0; i < rd->n_abort; i++)
		if (rd->aborts[i] == cb) {
			rd->aborts[i] = rd->aborts[--rd->n_abort];
			return;
		}
}

static void
tx_ack(ft_rdata_t *rd, udi_x_serial_data_cb_t *cb, unsigned count,
       udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	cb->count = (udi_ubit8_t)count;
	udi_x_serial_tx_ack(cb, st);
}

/* answer the first tx_req, of which count bytes were sent */
static void
tx_pop(ft_rdata_t *rd, unsigned count, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	rd->t_head = (rd->t_head + 1) % FT_TXQ;
	rd->t_n--;
	rd->t_off = 0;
	if (rd->drain_n > 0)
		rd->drain_n--;
	if (rd->cancel_n > 0)
		rd->cancel_n--;
	tx_ack(rd, cb, count, st);
}

static void
grace_expired(udi_cb_t *gcb)
{
	ft_rdata_t *rd = gcb->context;

	rd->grace = FALSE;
	rd->pipe_want |= PIPE_ABORT_OUT;
	run(rd);
}

/*
 * Answer everything queued with st. The requests in a running transfer are
 * answered when it is back and says how much was sent.
 */
static void
tx_cancel(ft_rdata_t *rd, udi_status_t st)
{
	unsigned keep = rd->out == T_IDLE ? 0 : rd->out_reqs;
	udi_x_serial_data_cb_t *cb;

	while (rd->t_n > keep) {
		if (keep == 0) {
			tx_pop(rd, rd->t_off, st);
			continue;
		}
		rd->t_n--;		/* behind the transfer: the last first */
		cb = rd->txq[(rd->t_head + rd->t_n) % FT_TXQ];
		tx_ack(rd, cb, 0, st);
	}
	if (rd->drain_n > rd->t_n)
		rd->drain_n = rd->t_n;
	rd->have_x_char = FALSE;
	if (rd->out == T_IDLE || rd->out_cancel)
		return;
	rd->out_cancel = TRUE;
	rd->cancel_n = keep;
	rd->cancel_st = st;
	if (rd->out != T_SENT)
		return;
	if (rd->dead) {
		rd->pipe_want |= PIPE_ABORT_OUT;
		return;
	}
	rd->grace = TRUE;
	start_timer(grace_expired, rd->grace_gcb, FT_GRACE_MS);
}

/* the OUT transfer is over and n bytes of it were sent */
static void
out_done(ft_rdata_t *rd, unsigned n)
{
	unsigned left;

	rd->out = T_IDLE;
	if (rd->grace) {
		udi_timer_cancel(rd->grace_gcb);
		rd->grace = FALSE;
	}
	if (rd->out_fc && n > 0) {
		rd->told_xoff = rd->out_xoff;
		n--;
	}
	if (rd->out_x_char) {
		if (n > 0)
			n--;
		else if (!rd->out_cancel)
			rd->have_x_char = TRUE;		/* again */
	}
	rd->count.tx_bytes += n;
	while (n > 0 && rd->t_n > 0) {
		left = rd->txq[rd->t_head]->count - rd->t_off;
		if (n < left) {
			rd->t_off += n;
			break;
		}
		n -= left;
		tx_pop(rd, rd->txq[rd->t_head]->count, UDI_OK);
	}
	if (rd->out_cancel) {
		rd->out_cancel = FALSE;
		while (rd->cancel_n > 0)
			tx_pop(rd, rd->t_off, rd->cancel_st);
	}
}

static void
out_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	ft_rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *x = rd->out_x;

	if (rd->out_cancel) {
		udi_buf_free(buf);
		out_done(rd, 0);
		run(rd);
		return;
	}
	rd->out = T_SENT;
	x->ep_addr = rd->ep_out;
	x->flags = 0;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = buf;
	x->length = rd->out_len;
	x->actual = 0;
	x->timeout_ms = 0;
	udi_usbdi_xfer_req(x);
}

/* the tx_reqs that may go now */
static unsigned
tx_allowed(ft_rdata_t *rd)
{
	if (rd->peer_xoff)
		return 0;
	switch (rd->k) {
	case K_DRAIN:			/* later ones wait for the DRAIN */
	case K_BREAK_DRAIN:
		return rd->drain_n;
	case K_BREAK_ON:
	case K_BREAK_WAIT:
	case K_BREAK_OFF:
		return 0;
	default:
		return rd->t_n;
	}
}

static void
tx_start(ft_rdata_t *rd)
{
	unsigned n = 0, i, k, off, reqs;
	udi_x_serial_data_cb_t *cb;
	udi_boolean_t xoff;

	if (rd->child != C_BOUND || rd->dead || rd->out != T_IDLE ||
	    rd->out_fix || rd->flushing || rd->breaking || rd->k == K_BREAK_ON)
		return;
	xoff = rd->throttled && (rd->line.flow & UDI_X_SERIAL_FLOW_XON_IN);
	rd->out_fc = xoff != rd->told_xoff;
	if (rd->out_fc) {
		rd->out_xoff = xoff;
		rd->out_data[n++] = xoff ? rd->line.xoff : rd->line.xon;
	}
	rd->out_x_char = rd->have_x_char;
	if (rd->have_x_char) {
		rd->have_x_char = FALSE;
		rd->out_data[n++] = rd->x_char;
	}
	reqs = tx_allowed(rd);
	off = rd->t_off;
	for (i = 0; i < reqs && n < FT_OUT_LEN; i++) {
		cb = rd->txq[(rd->t_head + i) % FT_TXQ];
		k = cb->count - off;
		if (k > FT_OUT_LEN - n)
			k = FT_OUT_LEN - n;
		udi_memcpy(rd->out_data + n, cb->data + off, k);
		n += k;
		off = 0;
	}
	if (n == 0)
		return;
	rd->out_reqs = i;
	rd->out_len = n;
	rd->out = T_BUF;
	udi_buf_write(out_buf, UDI_GCB(rd->out_x), rd->out_data, n, NULL, 0, 0,
		      rd->path);
}

/* ---- receive ------------------------------------------------------------- */

static udi_ubit8_t
modem_now(const ft_rdata_t *rd)
{
	return (udi_ubit8_t)(rd->inputs | rd->outputs);
}

static void
modem_inputs(ft_rdata_t *rd, udi_ubit8_t status)
{
	udi_ubit8_t now = (udi_ubit8_t)(status & MODEM_INPUTS);
	udi_ubit8_t d = (udi_ubit8_t)(now ^ rd->inputs);

	if (d == 0)
		return;
	rd->inputs = now;
	rd->inputs_delta |= d;
	rd->pend_modem = TRUE;
	rd->count.cts += (d & UDI_X_SERIAL_CTS) != 0;
	rd->count.dsr += (d & UDI_X_SERIAL_DSR) != 0;
	rd->count.rng += (d & UDI_X_SERIAL_RI) != 0;
	rd->count.dcd += (d & UDI_X_SERIAL_DCD) != 0;
}

static void
ring_clear(ft_rdata_t *rd)
{
	rd->r_head = rd->r_n = 0;
	rd->pend_flags = 0;
}

static void
ring_put(ft_rdata_t *rd, udi_ubit8_t c)
{
	unsigned i;

	if (rd->line.flow & UDI_X_SERIAL_FLOW_XON_OUT &&
	    (c == rd->line.xon || c == rd->line.xoff)) {
		rd->peer_xoff = c == rd->line.xoff;
		return;
	}
	if (rd->r_n == FT_RING) {	/* rx_post() leaves room */
		rd->count.sw_overruns++;
		rd->pend_flags |= UDI_X_SERIAL_RX_SW_OVERRUN;
		return;
	}
	i = (rd->r_head + rd->r_n) % FT_RING;
	rd->ring[i] = c;
	rd->ringf[i] = rd->pend_flags;
	rd->pend_flags = 0;
	rd->r_n++;
	rd->count.rx_bytes++;
}

/* one packet from the chip */
static void
rx_packet(ft_rdata_t *rd, const udi_ubit8_t *p, unsigned len)
{
	udi_ubit8_t ls, new_ls;
	unsigned i;

	if (len < 2)
		return;
	modem_inputs(rd, p[0]);
	ls = (udi_ubit8_t)(p[1] & LS_ERRORS);
	new_ls = ls;
	/* The chip repeats the status in every packet of an idle line. */
	if (len == 2)
		new_ls = (udi_ubit8_t)(ls & ~rd->last_ls);
	rd->last_ls = ls;
	if (new_ls & LS_OVERRUN) {
		rd->count.overruns++;
		rd->pend_flags |= UDI_X_SERIAL_RX_OVERRUN;
	}
	if (new_ls & LS_BREAK) {	/* and not a framing error as well */
		rd->count.breaks++;
		rd->pend_flags |= UDI_X_SERIAL_RX_BREAK;
	} else if (new_ls & LS_FRAMING) {
		rd->count.framing_errs++;
		rd->pend_flags |= UDI_X_SERIAL_RX_FRAMING;
	} else if (new_ls & LS_PARITY) {
		rd->count.parity_errs++;
		rd->pend_flags |= UDI_X_SERIAL_RX_PARITY;
	}
	for (i = 2; i < len; i++)
		ring_put(rd, p[i]);
}

/* give the endpoint transfers for as much as the ring can take */
static void
rx_post(ft_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x;
	int i;

	/* After XOFF there is still something to come. */
	if (rd->throttled && !(rd->line.flow & UDI_X_SERIAL_FLOW_XON_IN))
		return;
	for (i = 0; i < FT_N_IN && !rd->in_fix && !rd->dead; i++) {
		if (rd->in_busy[i])
			continue;
		if (rd->r_n + (unsigned)(rd->n_in + 1) * FT_IN_MOST > FT_RING)
			return;
		x = rd->in_x[i];
		x->ep_addr = rd->ep_in;
		x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
		x->result = UDI_USB_OK;
		udi_memset(x->setup, 0, sizeof x->setup);
		x->data_buf = NULL;
		x->length = rd->packet;
		x->actual = 0;
		x->timeout_ms = 0;
		rd->in_busy[i] = TRUE;
		rd->n_in++;
		udi_usbdi_xfer_req(x);
	}
}

/* hand received bytes and news about the line to the client */
static void
rx_flush(ft_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	udi_ubit16_t f;
	unsigned n;

	if (rd->child != C_BOUND)
		return;
	while (rd->n_rx_free > 0) {
		cb = rd->rx_free[rd->n_rx_free - 1];
		f = 0;
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_n > 0; n++) {
			if (n > 0 && rd->ringf[rd->r_head] != 0)
				break;		/* starts the next one */
			f |= rd->ringf[rd->r_head];
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % FT_RING;
			rd->r_n--;
		}
		if (n == 0) {
			f = rd->pend_flags;
			rd->pend_flags = 0;
		}
		if (f & RX_ERRORS)
			f |= UDI_X_SERIAL_RX_ERR_IMPRECISE;
		if (rd->pend_modem)
			f |= UDI_X_SERIAL_RX_MODEM;
		if (n == 0 && f == 0) {
			if (!rd->pend_gone || rd->n_in > 0)
				break;
			rd->pend_gone = FALSE;
			f = UDI_X_SERIAL_RX_GONE;
		}
		rd->n_rx_free--;
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = modem_now(rd);
		cb->modem_delta = rd->inputs_delta;
		rd->inputs_delta = 0;
		rd->pend_modem = FALSE;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	if (rd->r_n >= rd->line.high)
		rd->throttled = TRUE;
	else if (rd->r_n <= rd->line.low)
		rd->throttled = FALSE;
	rx_post(rd);
}

/* ---- timers -------------------------------------------------------------- */

static void
start_timer(udi_timer_expired_call_t *call, udi_cb_t *gcb, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(call, gcb, t);
}

static void
stop_timers(ft_rdata_t *rd)
{
	if (rd->polling)
		udi_timer_cancel(rd->poll_gcb);
	if (rd->timing)
		udi_timer_cancel(rd->time_gcb);
	rd->polling = rd->timing = FALSE;
}

static void
poll_expired(udi_cb_t *gcb)
{
	ft_rdata_t *rd = gcb->context;

	rd->polling = FALSE;
	run(rd);
}

/* ---- control requests ---------------------------------------------------- */

static void
ctrl_ack(ft_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	cb->modem = modem_now(rd);
	udi_x_serial_ctrl_ack(cb, st);
}

static void
now_done(ft_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->now[rd->now_head];

	if (rd->owner == V_NOW)
		rd->owner = V_DROP;
	rd->now_head = (rd->now_head + 1) % UDI_X_SERIAL_CTRL_MAX;
	rd->now_n--;
	rd->f_step = F_START;
	rd->flushing = FALSE;
	ctrl_ack(rd, cb, st);
}

static void
cur_done(ft_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	if (rd->owner == V_CUR)
		rd->owner = V_DROP;
	stop_timers(rd);
	rd->cur = NULL;
	rd->k = K_NONE;
	rd->drain_n = 0;
	ctrl_ack(rd, cb, st);
}

/* every control request is answered */
static void
ctrl_cancel(ft_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb;

	while (rd->now_n > 0)
		now_done(rd, st);
	if (rd->cur != NULL)
		cur_done(rd, st);
	while (rd->c_n > 0) {
		cb = rd->ctrlq[rd->c_head];
		rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
		rd->c_n--;
		ctrl_ack(rd, cb, st);
	}
}

/* a break is over, or the time that a DRAIN or a BREAK may wait */
static void
time_expired(udi_cb_t *gcb)
{
	ft_rdata_t *rd = gcb->context;

	rd->timing = FALSE;
	if (rd->k == K_BREAK_WAIT)
		rd->k = K_BREAK_OFF;
	else if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)
		cur_done(rd, UDI_STAT_TIMEOUT);
	run(rd);
}

/* the first immediate request; TRUE if it needs the default pipe or waits */
static udi_boolean_t
now_run(ft_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb = rd->now[rd->now_head];
	udi_ubit8_t mask;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (rd->f_step == F_START) {
			if (cb->arg & UDI_X_SERIAL_FLUSH_RX)
				ring_clear(rd);
			rd->f_step = F_RX;
			if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
				rd->flushing = TRUE;
				rd->f_step = F_TX;
				tx_cancel(rd, UDI_STAT_ABORTED);
				if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)
					cur_done(rd, UDI_STAT_ABORTED);
			}
		}
		if (rd->f_step == F_TX) {
			if (rd->out == T_IDLE)
				vendor(rd, V_NOW, FTDI_RESET, RESET_PURGE_TX, 0,
				       FALSE);
			return TRUE;
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
			vendor(rd, V_NOW, FTDI_RESET, RESET_PURGE_RX, 0, FALSE);
			return TRUE;
		}
		break;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		mask = (udi_ubit8_t)(cb->modem_mask & MODEM_OUTPUTS);
		if (rd->line.flow & UDI_X_SERIAL_FLOW_RTS_CTS)
			mask &= (udi_ubit8_t)~UDI_X_SERIAL_RTS;	/* the chip's */
		if (rd->line.flow & UDI_X_SERIAL_FLOW_DTR_DSR)
			mask &= (udi_ubit8_t)~UDI_X_SERIAL_DTR;
		if (mask == 0)
			break;
		vendor(rd, V_NOW, FTDI_MODEM_CTRL,
		       (udi_ubit16_t)(mask << 8 | (cb->modem & mask)), 0, FALSE);
		return TRUE;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		vendor(rd, V_NOW, FTDI_MODEM_STAT, 0, 0, TRUE);
		return TRUE;
	default:			/* SEND_XCHAR */
		if (rd->have_x_char) {
			now_done(rd, UDI_STAT_BUSY);
			return FALSE;
		}
		rd->have_x_char = TRUE;
		rd->x_char = (udi_ubit8_t)cb->arg;
		break;
	}
	now_done(rd, UDI_OK);
	return FALSE;
}

/* vendor_done() for V_NOW */
static void
now_answer(ft_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->now[rd->now_head];
	const udi_ubit8_t *s = rd->ctl_x->setup;

	if (st == UDI_OK)
		switch (cb->op) {
		case UDI_X_SERIAL_CTRL_FLUSH:
			if (rd->f_step == F_TX) {
				rd->f_step = F_RX;
				if (cb->arg & UDI_X_SERIAL_FLUSH_RX)
					return;		/* now_run() goes on */
			} else
				ring_clear(rd);		/* came meanwhile */
			break;
		case UDI_X_SERIAL_CTRL_SET_MODEM:
			rd->outputs = (udi_ubit8_t)((rd->outputs & ~s[3]) | s[2]);
			break;
		default:
			modem_inputs(rd, rd->status[0]);
			break;
		}
	now_done(rd, st);
}

/* take the next queued request; FALSE if there is none */
static udi_boolean_t
cur_next(ft_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;

	if (rd->c_n == 0)
		return FALSE;
	cb = rd->cur = rd->ctrlq[rd->c_head];
	rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
	rd->c_n--;
	rd->k_st = UDI_OK;
	rd->k_step = 0;
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_LINE:
		st = line_check(rd, cb);
		if (st != UDI_OK)
			cur_done(rd, st);
		else
			rd->k = K_LINE;
		break;
	case UDI_X_SERIAL_CTRL_BREAK:
		if (cb->arg < 1 || cb->arg > 10000) {
			cur_done(rd, UDI_STAT_INVALID_STATE);
			break;
		}
		rd->k = K_BREAK_DRAIN;
		rd->drain_n = rd->t_n;
		rd->timing = TRUE;
		start_timer(time_expired, rd->time_gcb,
			    UDI_X_SERIAL_BREAK_DRAIN_MS);
		break;
	case UDI_X_SERIAL_CTRL_DRAIN:
		rd->k = K_DRAIN;
		rd->drain_n = rd->t_n;
		if (cb->arg != 0) {
			rd->timing = TRUE;
			start_timer(time_expired, rd->time_gcb, cb->arg);
		}
		break;
	default:	/* SET_RS485, BREAK_ON/OFF, SET_WAKE, CONSOLE_HANDOFF */
		cur_done(rd, UDI_STAT_NOT_SUPPORTED);
		break;
	}
	return TRUE;
}

/* the default pipe is free: what the current request needs next */
static void
cur_run(ft_rdata_t *rd)
{
	while (rd->cur == NULL)
		if (!cur_next(rd))
			return;
	switch (rd->k) {
	case K_LINE:
		line_step(rd, V_CUR, rd->k_step, &rd->new_line);
		return;
	case K_UNDO:
		line_step(rd, V_CUR, rd->k_step, &rd->line);
		return;
	case K_DRAIN:
	case K_BREAK_DRAIN:
		if (rd->drain_n > 0 || rd->out != T_IDLE || rd->have_x_char ||
		    rd->polling)
			return;
		vendor(rd, V_CUR, FTDI_MODEM_STAT, 0, 0, TRUE);
		return;
	case K_BREAK_ON:
		rd->breaking = TRUE;
		vendor(rd, V_CUR, FTDI_SET_DATA,
		       (udi_ubit16_t)(rd->line.data | DATA_BREAK), 0, FALSE);
		return;
	case K_BREAK_OFF:
		vendor(rd, V_CUR, FTDI_SET_DATA, rd->line.data, 0, FALSE);
		return;
	default:			/* K_BREAK_WAIT */
		return;
	}
}

/* vendor_done() for V_CUR */
static void
cur_answer(ft_rdata_t *rd, udi_status_t st)
{
	switch (rd->k) {
	case K_LINE:
		if (st != UDI_OK) {
			/* back to the line as it was, whatever was done */
			rd->k_st = st;
			rd->k_last = rd->k_step;
			rd->k_step = 0;
			rd->k = K_UNDO;
			return;
		}
		if (++rd->k_step < LINE_STEPS)
			return;
		if (!(rd->new_line.flow & UDI_X_SERIAL_FLOW_XON_OUT))
			rd->peer_xoff = FALSE;
		rd->line = rd->new_line;
		rd->cur->baud = rd->line.baud;
		cur_done(rd, UDI_OK);
		return;
	case K_UNDO:
		if (rd->k_step++ == rd->k_last)
			cur_done(rd, rd->k_st);
		return;
	case K_DRAIN:
	case K_BREAK_DRAIN:
		if (st != UDI_OK) {
			cur_done(rd, st);
			return;
		}
		modem_inputs(rd, rd->status[0]);
		/* an XOFF may have gone out since the request */
		if (!(rd->status[1] & LS_TEMT) || rd->out != T_IDLE) {
			rd->polling = TRUE;
			start_timer(poll_expired, rd->poll_gcb, FT_POLL_MS);
		} else if (rd->k == K_DRAIN) {
			cur_done(rd, UDI_OK);
		} else {
			stop_timers(rd);
			rd->k = K_BREAK_ON;
		}
		return;
	case K_BREAK_ON:
		if (st != UDI_OK)
			rd->k_st = st;
		if (rd->k_st != UDI_OK) {	/* or aborted meanwhile */
			rd->k = K_BREAK_OFF;
			return;
		}
		rd->k = K_BREAK_WAIT;
		rd->timing = TRUE;
		start_timer(time_expired, rd->time_gcb, rd->cur->arg);
		return;
	default:			/* K_BREAK_OFF */
		rd->breaking = FALSE;
		cur_done(rd, rd->k_st != UDI_OK ? rd->k_st : st);
		return;
	}
}

static void
ctrl_kick(ft_rdata_t *rd)
{
	if (rd->child != C_BOUND || rd->dead || rd->owner != V_NONE)
		return;
	while (rd->now_n > 0)
		if (now_run(rd))
			return;
	cur_run(rd);
}

/* ---- udi_channel_op_abort ------------------------------------------------ */

/*
 * Give back a request that waits: a DRAIN, a BREAK (a running one is cut
 * short), a queued control request, or a tx_req of which no byte was handed
 * on. The others end soon by themselves, or as their data goes.
 */
static void
op_abort(ft_rdata_t *rd, const udi_cb_t *cb)
{
	udi_x_serial_ctrl_cb_t *c;
	udi_x_serial_data_cb_t *d;
	unsigned i;
	int j;

	if (rd->cur != NULL && UDI_GCB(rd->cur) == cb) {
		switch (rd->k) {
		case K_DRAIN:
		case K_BREAK_DRAIN:
			cur_done(rd, UDI_STAT_ABORTED);
			break;
		case K_BREAK_ON:
			if (rd->breaking)	/* cur_answer() goes on */
				rd->k_st = UDI_STAT_ABORTED;
			else
				cur_done(rd, UDI_STAT_ABORTED);
			break;
		case K_BREAK_WAIT:
			stop_timers(rd);
			rd->k_st = UDI_STAT_ABORTED;
			rd->k = K_BREAK_OFF;
			break;
		default:
			break;
		}
		return;
	}
	for (j = 0; j < rd->c_n; j++) {
		c = rd->ctrlq[(rd->c_head + j) % UDI_X_SERIAL_CTRL_MAX];
		if (UDI_GCB(c) != cb)
			continue;
		for (rd->c_n--; j < rd->c_n; j++)
			rd->ctrlq[(rd->c_head + j) % UDI_X_SERIAL_CTRL_MAX] =
				rd->ctrlq[(rd->c_head + j + 1) %
					  UDI_X_SERIAL_CTRL_MAX];
		ctrl_ack(rd, c, UDI_STAT_ABORTED);
		return;
	}
	i = rd->out != T_IDLE ? rd->out_reqs : rd->t_off > 0 ? 1 : 0;
	for (; i < rd->t_n; i++) {
		d = rd->txq[(rd->t_head + i) % FT_TXQ];
		if (UDI_GCB(d) != cb)
			continue;
		if (i < rd->drain_n)
			rd->drain_n--;
		for (rd->t_n--; i < rd->t_n; i++)
			rd->txq[(rd->t_head + i) % FT_TXQ] =
				rd->txq[(rd->t_head + i + 1) % FT_TXQ];
		tx_ack(rd, d, 0, UDI_STAT_ABORTED);
		return;
	}
}

static void
abort_expired(udi_cb_t *gcb)
{
	ft_rdata_t *rd = gcb->context;

	rd->aborting = FALSE;
	while (rd->n_abort > 0)
		op_abort(rd, rd->aborts[--rd->n_abort]);
	run(rd);
}

/* ---- the device is gone, or as good as gone ------------------------------ */

static void
dev_dead(ft_rdata_t *rd, const char *why)
{
	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("uftdi: %s\n", why);
	if (rd->child != C_BOUND)
		return;
	rd->pend_gone = TRUE;
	if (rd->n_in > 0)
		rd->pipe_want |= PIPE_ABORT_IN;
	tx_cancel(rd, UDI_STAT_NOT_RESPONDING);
	ctrl_cancel(rd, UDI_STAT_NOT_RESPONDING);
}

/* A bulk transfer failed: clear the halt, but not for ever. */
static udi_boolean_t
pipe_error(ft_rdata_t *rd, int *errors, unsigned want, udi_ubit8_t result)
{
	if (result == UDI_USB_NO_DEVICE) {
		dev_dead(rd, "device gone");
		return FALSE;
	}
	if (result == UDI_USB_ABORTED && (rd->child != C_BOUND || rd->dead))
		return FALSE;
	udi_debug_printf("uftdi: bulk %s failed (usb result %d)\n",
			 want & PIPE_CLEAR_OUT ? "out" : "in", (int)result);
	if (++*errors > FT_MAX_ERRORS) {
		dev_dead(rd, "too many errors, giving up");
		return FALSE;
	}
	rd->pipe_want |= want;
	return TRUE;
}

/* ---- a client leaves ----------------------------------------------------- */

static void
rx_cbs_free(ft_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

static udi_boolean_t
usb_idle(const ft_rdata_t *rd)
{
	return rd->owner == V_NONE && rd->pipe_now == 0 && rd->pipe_want == 0 &&
	       rd->n_in == 0 && rd->out == T_IDLE;
}

static void
unbind_step(ft_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;

	if (!usb_idle(rd) || rd->n_rx_free < rd->n_rx)
		return;
	if (!rd->dead && rd->u_step == 0) {
		rd->u_step = 1;
		if (rd->breaking) {
			vendor(rd, V_CLOSE, FTDI_SET_DATA, rd->line.data, 0,
			       FALSE);
			return;
		}
	}
	if (!rd->dead && rd->u_step == 1) {
		rd->u_step = 2;		/* DTR and RTS off */
		vendor(rd, V_CLOSE, FTDI_MODEM_CTRL, MODEM_OUTPUTS << 8, 0,
		       FALSE);
		return;
	}
	rx_cbs_free(rd);
	rd->breaking = FALSE;
	rd->child_unbind = NULL;
	rd->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
}

/* ---- the device is taken away -------------------------------------------- */

static void
teardown_step(ft_rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->unbind_mgmt;
	int i;

	if (rd->child != C_NONE || rd->closing || !usb_idle(rd))
		return;
	rd->running = FALSE;
	if (rd->opened) {
		rd->closing = TRUE;
		rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
		rd->intfc_cb->result = UDI_USB_OK;
		udi_usbdi_intfc_req(rd->intfc_cb);
		return;
	}
	if (rd->di_bound) {
		rd->closing = TRUE;
		udi_usbdi_unbind_req(rd->bind_cb);
		return;
	}
	for (i = 0; i < FT_N_IN; i++)
		if (rd->in_x[i] != NULL)
			udi_cb_free(UDI_GCB(rd->in_x[i]));
	if (rd->out_x != NULL)
		udi_cb_free(UDI_GCB(rd->out_x));
	if (rd->ctl_x != NULL)
		udi_cb_free(UDI_GCB(rd->ctl_x));
	if (rd->pipe_cb != NULL)
		udi_cb_free(UDI_GCB(rd->pipe_cb));
	if (rd->intfc_cb != NULL)
		udi_cb_free(UDI_GCB(rd->intfc_cb));
	if (rd->poll_gcb != NULL)
		udi_cb_free(rd->poll_gcb);
	if (rd->time_gcb != NULL)
		udi_cb_free(rd->time_gcb);
	if (rd->grace_gcb != NULL)
		udi_cb_free(rd->grace_gcb);
	if (rd->abort_gcb != NULL)
		udi_cb_free(rd->abort_gcb);
	if (rd->bind_cb != NULL)
		udi_cb_free(UDI_GCB(rd->bind_cb));
	if (rd->ring != NULL)
		udi_mem_free(rd->ring);
	if (rd->ringf != NULL)
		udi_mem_free(rd->ringf);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* something has changed: start whatever can start now */
static void
run(ft_rdata_t *rd)
{
	rx_flush(rd);
	ctrl_kick(rd);
	tx_start(rd);
	pipe_kick(rd);
	if (rd->child == C_UNBINDING)
		unbind_step(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/*
 * An aborted request is answered a moment later, not from here: env/common
 * must have the event back first (udi_uart16550 has the details).
 */
static void
ft_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	if (cb->event == UDI_CHANNEL_OP_ABORTED && rd->child == C_BOUND) {
		abort_forget(rd, cb->params.orig_cb);
		if (rd->n_abort < FT_N_ABORT)
			rd->aborts[rd->n_abort++] = cb->params.orig_cb;
		if (!rd->aborting) {
			rd->aborting = TRUE;
			start_timer(abort_expired, rd->abort_gcb, FT_ABORT_MS);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
open_done(ft_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_bind_cb_t *b = rd->child_bind;

	rd->child_bind = NULL;
	if (st != UDI_OK) {
		udi_debug_printf("uftdi: cannot open the port (status %x)\n",
				 (unsigned)st);
		rx_cbs_free(rd);
		rd->child = C_NONE;
		udi_x_serial_bind_ack(b, st);
		return;
	}
	rd->child = C_BOUND;
	b->meta_version = UDI_X_SERIAL_VERSION;
	b->max_req = FT_TXQ;
	b->n_ind = FT_N_RX;
	b->instance_flags = UDI_X_INST_REMOVABLE;
	b->kind = UDI_X_SERIAL_KIND_USB_BRIDGE;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
		UDI_X_SERIAL_CAP_DTR_DSR;
	b->fifo_size = 128;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = BAUD_MAX;
	b->min_baud = BAUD_MIN;
	udi_x_serial_bind_ack(b, UDI_OK);
	run(rd);
}

/* The line starts at 9600 8N1 without flow control, DTR and RTS on. */
static void
open_step(ft_rdata_t *rd)
{
	if (rd->step == 0)
		vendor(rd, V_OPEN, FTDI_RESET, RESET_ALL, 0, FALSE);
	else if (rd->step < OPEN_STATUS)
		line_step(rd, V_OPEN, rd->step - 1, &rd->line);
	else
		vendor(rd, V_OPEN, FTDI_MODEM_STAT, 0, 0, TRUE);
}

/* vendor_done() for V_OPEN */
static void
open_answer(ft_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || rd->step == OPEN_STATUS) {
		rd->inputs = (udi_ubit8_t)(rd->status[0] & MODEM_INPUTS);
		open_done(rd, st);
		return;
	}
	rd->step++;
	open_step(rd);
}

static void
rx_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ft_rdata_t *rd = ((ft_chan_t *)gcb->context)->rdata;
	ft_line_t *l = &rd->line;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < FT_N_RX) {
		udi_cb_alloc(rx_cb_got, gcb, FT_CB_RX, rd->child_chan);
		return;
	}
	(void)line_baud(l, 9600);
	l->data = 8;
	l->flow = UDI_X_SERIAL_FLOW_NONE;
	l->xon = 0x11;
	l->xoff = 0x13;
	l->high = FT_HIGH;
	l->low = FT_LOW;
	rd->outputs = MODEM_OUTPUTS;
	rd->inputs_delta = rd->last_ls = 0;
	rd->pend_modem = rd->pend_gone = rd->throttled = FALSE;
	rd->peer_xoff = rd->told_xoff = rd->have_x_char = FALSE;
	rd->out_errors = rd->in_errors = 0;
	rd->t_off = 0;
	ring_clear(rd);
	udi_memset(&rd->count, 0, sizeof rd->count);
	rd->step = 0;
	if (rd->dead)
		open_done(rd, UDI_STAT_NOT_RESPONDING);
	else
		open_step(rd);
}

static void
ft_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->dead || rd->child != C_NONE ||
	    rd->unbind_mgmt != NULL || !usb_idle(rd)) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	rd->n_rx = rd->n_rx_free = 0;
	rx_cb_got(UDI_GCB(cb), NULL);
}

static void
ft_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	rd->u_step = 0;
	if (rd->aborting)
		udi_timer_cancel(rd->abort_gcb);
	rd->aborting = FALSE;
	rd->n_abort = 0;
	if (rd->n_in > 0)
		rd->pipe_want |= PIPE_ABORT_IN;
	tx_cancel(rd, UDI_STAT_TERMINATED);
	ctrl_cancel(rd, UDI_STAT_TERMINATED);
	run(rd);
}

static void
ft_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	if (rd->child != C_BOUND) {
		ctrl_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->dead) {
		ctrl_ack(rd, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->now_n + rd->c_n + (rd->cur != NULL) == UDI_X_SERIAL_CTRL_MAX) {
		ctrl_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX |
					      UDI_X_SERIAL_FLUSH_TX)) {
			ctrl_ack(rd, cb, UDI_STAT_INVALID_STATE);
			return;
		}
		/* FALLTHROUGH */
	case UDI_X_SERIAL_CTRL_SET_MODEM:
	case UDI_X_SERIAL_CTRL_GET_MODEM:
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		rd->now[(rd->now_head + rd->now_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
		rd->now_n++;
		break;
	default:
		rd->ctrlq[(rd->c_head + rd->c_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
		rd->c_n++;
		break;
	}
	run(rd);
}

static void
ft_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->dead)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == FT_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % FT_TXQ] = cb;
	rd->t_n++;
	run(rd);
}

static void
ft_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	rd->rx_free[rd->n_rx_free++] = cb;
	run(rd);
}

static void
ft_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	ft_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->count.rx_bytes;
	cb->tx_bytes = rd->count.tx_bytes;
	cb->overruns = rd->count.overruns;
	cb->sw_overruns = rd->count.sw_overruns;
	cb->parity_errs = rd->count.parity_errs;
	cb->framing_errs = rd->count.framing_errs;
	cb->breaks = rd->count.breaks;
	cb->cts = rd->count.cts;
	cb->dsr = rd->count.dsr;
	cb->rng = rd->count.rng;
	cb->dcd = rd->count.dcd;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->dead ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- udi_usbdi client ops ------------------------------------------------ */

static void
bind_end(ft_rdata_t *rd, const char *why)
{
	udi_channel_event_cb_t *cb = UDI_MCB(rd->bound_cb, udi_channel_event_cb_t);

	rd->bound_cb = NULL;
	if (why == NULL) {
		rd->running = TRUE;
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("uftdi: bind failed: %s\n", why);
	udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
}

static void
vendor_done(ft_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	int owner = rd->owner;
	udi_status_t st;

	switch (x->result) {
	case UDI_USB_OK:
		st = UDI_OK;
		break;
	case UDI_USB_STALL:		/* a value the chip does not have */
		st = UDI_STAT_INVALID_STATE;
		break;
	case UDI_USB_TIMEOUT:
		st = UDI_STAT_TIMEOUT;
		break;
	case UDI_USB_NO_DEVICE:
		st = UDI_STAT_NOT_RESPONDING;
		break;
	default:
		st = UDI_STAT_HW_PROBLEM;
		break;
	}
	if (st == UDI_OK && x->length != 0) {
		if (x->data_buf == NULL || x->actual != 2 ||
		    x->data_buf->buf_size < 2)
			st = UDI_STAT_HW_PROBLEM;
		else
			udi_buf_read(x->data_buf, 0, 2, rd->status);
	}
	if (x->data_buf != NULL)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	rd->owner = V_NONE;
	if (x->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "device gone");	/* answers now[] and cur */
	switch (owner) {
	case V_PROBE:
		bind_end(rd, st == UDI_OK ? NULL : "the chip does not answer");
		return;
	case V_OPEN:
		open_answer(rd, st);
		break;
	case V_NOW:
		if (!rd->dead)
			now_answer(rd, st);
		break;
	case V_CUR:
		if (!rd->dead)
			cur_answer(rd, st);
		break;
	default:
		break;
	}
	run(rd);
}

static void
out_xfer_done(ft_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	unsigned n = x->actual < rd->out_len ? (unsigned)x->actual : rd->out_len;
	udi_ubit8_t result = x->result;

	if (x->data_buf != NULL)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	if (result == UDI_USB_OK && n < rd->out_len)
		result = UDI_USB_ERROR;
	if (result == UDI_USB_OK)
		rd->out_errors = 0;
	else if ((result != UDI_USB_ABORTED || !rd->out_cancel) &&
		 pipe_error(rd, &rd->out_errors, PIPE_CLEAR_OUT, result))
		rd->out_fix = TRUE;
	out_done(rd, n);
	run(rd);
}

static void
in_xfer_done(ft_rdata_t *rd, int i, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t p[FT_PACKET];
	udi_size_t n = 0;

	rd->in_busy[i] = FALSE;
	rd->n_in--;
	if (x->data_buf != NULL && rd->child == C_BOUND) {
		n = x->actual;
		if (n > sizeof p)
			n = sizeof p;
		if (n > x->data_buf->buf_size)
			n = x->data_buf->buf_size;
		udi_buf_read(x->data_buf, 0, n, p);
		rx_packet(rd, p, (unsigned)n);
	}
	if (x->data_buf != NULL)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	if (x->result == UDI_USB_OK)
		rd->in_errors = 0;
	else if (!rd->in_fix && pipe_error(rd, &rd->in_errors,
		 PIPE_ABORT_IN | PIPE_CLEAR_IN, x->result))
		rd->in_fix = TRUE;
	run(rd);
}

static void
ft_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)st;			/* cb->result has the USB detail */
	if (cb == rd->ctl_x) {
		vendor_done(rd, cb);
		return;
	}
	if (cb == rd->out_x) {
		out_xfer_done(rd, cb);
		return;
	}
	for (i = 0; i < FT_N_IN; i++)
		if (cb == rd->in_x[i]) {
			in_xfer_done(rd, i, cb);
			return;
		}
}

static void
ft_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;
	unsigned op = rd->pipe_now;

	(void)st;
	rd->pipe_now = 0;
	if (cb->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "device gone");
	/* If clearing failed, the next transfer will and is counted. */
	if (op == PIPE_CLEAR_OUT)
		rd->out_fix = FALSE;
	else if (op == PIPE_CLEAR_IN)
		rd->in_fix = FALSE;
	run(rd);
}

static void
ft_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED)
		dev_dead(rd, "device gone");
	udi_usbdi_event_res(cb);
	run(rd);
}

/* The bulk endpoints of alternate setting 0. NULL, or what is wrong. */
static const char *
parse(ft_rdata_t *rd, udi_buf_t *buf, udi_ubit8_t intfc)
{
	udi_ubit8_t d[256];
	udi_size_t n = buf != NULL ? buf->buf_size : 0, at;
	udi_boolean_t ours = FALSE;
	unsigned size;

	if (n > sizeof d)
		n = sizeof d;
	if (n < 18)
		return "no descriptors";
	udi_buf_read(buf, 0, n, d);
	rd->product = (udi_ubit16_t)(d[10] | d[11] << 8);
	rd->ep_in = rd->ep_out = 0;
	for (at = 18; at + 2 <= n && d[at] >= 2 && at + d[at] <= n; at += d[at]) {
		if (d[at + 1] == 4 && d[at] >= 9)		/* INTERFACE */
			ours = d[at + 2] == intfc && d[at + 3] == 0;
		if (!ours || d[at + 1] != 5 || d[at] < 7 ||	/* ENDPOINT */
		    (d[at + 3] & 3) != UDI_USB_EP_BULK)
			continue;
		size = d[at + 4] | (d[at + 5] & 7U) << 8;
		if (!(d[at + 2] & 0x80)) {
			rd->ep_out = d[at + 2];
			continue;
		}
		if (size < 8 || size > FT_PACKET)
			return "odd packet size";
		rd->ep_in = d[at + 2];
		rd->packet = (udi_ubit8_t)size;
	}
	return rd->ep_in != 0 && rd->ep_out != 0 ? NULL : "no bulk endpoints";
}

static void
ft_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;
	const char *why = "no USB device";

	if (st == UDI_OK) {
		rd->di_bound = TRUE;
		why = parse(rd, cb->desc_buf, cb->intfc_num);
		if (cb->max_xfer < FT_OUT_LEN)
			why = "the bus driver's transfers are too short";
	}
	if (cb->desc_buf != NULL)
		udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	if (why != NULL) {
		bind_end(rd, why);
		return;
	}
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = 0;
	rd->intfc_cb->result = UDI_USB_OK;
	rd->intfc_cb->flags = 0;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
ft_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = rd->closing = FALSE;
	teardown_step(rd);
}

static void
ft_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->closing) {
		rd->opened = rd->closing = FALSE;
		teardown_step(rd);
		return;
	}
	if (st != UDI_OK) {
		bind_end(rd, "no pipes");
		return;
	}
	rd->opened = TRUE;
	vendor(rd, V_PROBE, FTDI_MODEM_STAT, 0, 0, TRUE);
}

/* the bind's allocations, one after the other */
static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ft_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->bind_cb->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(rd->bind_cb);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	ft_rdata_t *rd = gcb->context;

	if (rd->ring == NULL) {
		rd->ring = mem;
		udi_mem_alloc(mem_got, gcb, FT_RING, UDI_MEM_NOZERO);
		return;
	}
	rd->ringf = mem;
	udi_buf_path_alloc(path_got, gcb);
}

static void
cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ft_rdata_t *rd = gcb->context;
	udi_channel_t chan = rd->di_chan;
	int i;

	if (new_cb != NULL) {
		new_cb->context = rd;
		if (rd->intfc_cb == NULL)
			rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
		else if (rd->pipe_cb == NULL)
			rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
		else if (rd->poll_gcb == NULL)
			rd->poll_gcb = new_cb;
		else if (rd->time_gcb == NULL)
			rd->time_gcb = new_cb;
		else if (rd->grace_gcb == NULL)
			rd->grace_gcb = new_cb;
		else if (rd->abort_gcb == NULL)
			rd->abort_gcb = new_cb;
		else if (rd->ctl_x == NULL)
			rd->ctl_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else if (rd->out_x == NULL)
			rd->out_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else {
			for (i = 0; rd->in_x[i] != NULL; i++)
				;
			rd->in_x[i] = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		}
	}
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(cb_got, gcb, FT_CB_INTFC, chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(cb_got, gcb, FT_CB_PIPE, chan);
	else if (rd->abort_gcb == NULL)
		udi_cb_alloc(cb_got, gcb, FT_CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->in_x[FT_N_IN - 1] == NULL)
		udi_cb_alloc(cb_got, gcb, FT_CB_XFER, chan);
	else
		udi_mem_alloc(mem_got, gcb, FT_RING, UDI_MEM_NOZERO);
}

static void
ft_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->di_chan = UDI_GCB(cb)->channel;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_usbdi_bind_cb_t);
	cb_got(UDI_GCB(cb), NULL);
}

/* ---- enumeration and management ------------------------------------------ */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
ft_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->dead) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier",
			rd->product == 0xfe72 ? "baum-ft232bm" : "ft232bm");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, FT_OPS_SER);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:		/* there is never a second child */
		if (rd->enum_new != NULL) {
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
ft_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
ft_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ft_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	teardown_step(rd);
}

static void
ft_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t ft_mgmt_ops = {
	ft_usage_ind,
	ft_enumerate_req,
	ft_devmgmt_req,
	ft_final_cleanup_req
};

static udi_usbdi_client_ops_t ft_di_ops = {
	ft_di_channel_event_ind,
	ft_di_bind_ack,
	ft_di_unbind_ack,
	ft_di_intfc_ack,
	ft_di_xfer_ack,
	ft_di_pipe_ack,
	ft_di_event_ind
};

static udi_x_serial_provider_ops_t ft_ser_ops = {
	ft_ser_channel_event_ind,
	ft_ser_bind_req,
	ft_ser_unbind_req,
	ft_ser_ctrl_req,
	ft_ser_tx_req,
	ft_ser_rx_res,
	ft_ser_info_req
};

static const udi_ubit8_t ft_flags[8] = { 0 };

static udi_primary_init_t ft_primary_init = {
	&ft_mgmt_ops,
	ft_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (ft_rdata_t),
	0,
	0
};

static udi_ops_init_t ft_ops_init_list[] = {
	{ FT_OPS_DI, FT_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ft_di_ops, ft_flags },
	{ FT_OPS_SER, FT_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (ft_chan_t), (udi_ops_vector_t *)&ft_ser_ops, ft_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t ft_cb_init_list[] = {
	{ FT_CB_BIND, FT_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ FT_CB_INTFC, FT_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ FT_CB_XFER, FT_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ FT_CB_PIPE, FT_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ FT_CB_RX, FT_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t ft_gcb_init_list[] = {
	{ FT_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&ft_primary_init,
	NULL,
	ft_ops_init_list,
	ft_cb_init_list,
	ft_gcb_init_list,
	NULL
};
