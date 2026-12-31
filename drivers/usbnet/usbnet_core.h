/*
 * drivers/usbnet/usbnet_core.h -- the shared core of the USB Ethernet drivers.
 * See usbnet.h for the split between this core and a chip driver; the
 * driver includes this file after its hooks (one translation unit).
 *
 * Flows:
 *  attach   BOUND -> cbs, buffers -> udi_usbdi bind -> chip_attach (the
 *           descriptors) -> [CLAIM the data interface] -> OPEN our
 *           interface -> sequence ATTACH (identify, MAC) -> [OPEN or
 *           SET_ALT the data interface] -> BOUND complete, tick, the
 *           interrupt pipe polled.  The NIC child is enumerated then.
 *  enable   sequence UP; then the bulk IN transfers go out, the NSR
 *           gets our Tx cbs, the link state is reported.
 *  RX       bulk IN transfers (UN_NRX in flight) complete into a FIFO;
 *           one at a time is copied to rxmem, chip_rx() cuts it into
 *           frames, each frame is written into an NSR rx cb
 *           (udi_buf_write) and indicated; then the transfer goes out
 *           again.
 *  TX       an NSR tx cb's frame is copied to txmem, chip_tx() frames
 *           it, the cb goes straight back to the NSR, the bytes are
 *           written into a fresh buffer and sent on a free bulk OUT
 *           transfer (UN_NTX in flight), plus a zero-length transfer
 *           when rd->tx_zlp says the protocol needs one.
 *  errors   a STALL on a pipe: abort what is left on it, CLEAR_HALT,
 *           go on; other transfer errors: counted, retried, with a
 *           100 ms backoff after 8 in a row; NO_DEVICE: gone.
 *  unbind   UDI_DMGMT_UNBIND: tick off, sequence DOWN (if the device
 *           is still there), abort every pipe, wait for every transfer
 *           and copy, CLOSE the interfaces, usbdi unbind, free all, ack.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UN_POLL_IVL	5	/* ms between poll reads */
/* A driver may define its own before it includes this file. */
#ifndef UN_CTL_TIMEOUT
#define UN_CTL_TIMEOUT	1000	/* ms, control requests */
#endif
#ifndef UN_TX_TIMEOUT
#define UN_TX_TIMEOUT	5000	/* ms, bulk OUT */
#endif
#define UN_BACKOFF_NS	100000000UL
#define UN_ERR_RUN	8	/* errors in a row before backing off */

#define UN_EP_IN	0
#define UN_EP_OUT	1
#define UN_EP_INTR	2

static void un_seq_kick(un_rdata_t *rd);
static void un_teardown_step(un_rdata_t *rd);
static void un_attach_next(un_rdata_t *rd);
static void un_rx_arm_all(un_rdata_t *rd);
static void un_rx_process(un_rdata_t *rd);
static void un_rx_deliver(un_rdata_t *rd);
static void un_tx_kick(un_rdata_t *rd);
static void un_in_arm(un_rdata_t *rd);
static void un_pipe_kick(un_rdata_t *rd);
static void un_link_report(un_rdata_t *rd);
static void un_gone(un_rdata_t *rd);

/* per-endpoint halt/abort state: bits in un_ep_flags[] */
#define UN_EPF_HALT	0x01	/* CLEAR_HALT wanted once idle */
#define UN_EPF_ABORT	0x02	/* PIPE_ABORT wanted */
#define UN_EPF_ABORTED	0x04	/* PIPE_ABORT sent (not again) */

/* ---- little helpers -------------------------------------------------- */

static udi_ubit16_t
un_le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | (p[1] << 8));
}

static udi_ubit32_t
un_le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | ((udi_ubit32_t)p[1] << 8) |
	       ((udi_ubit32_t)p[2] << 16) | ((udi_ubit32_t)p[3] << 24);
}

static void
un_put_le16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
}

static void
un_put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
un_xfer_free_buf(udi_usbdi_xfer_cb_t *x)
{
	if (x->data_buf != NULL) {
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
}

static int
un_ep_busy(un_rdata_t *rd, int ep)
{
	int i;

	if (ep == UN_EP_INTR)
		return rd->in_busy;
	if (ep == UN_EP_IN) {
		for (i = 0; i < UN_NRX; i++)
			if (rd->rx_busy[i])
				return 1;
		return 0;
	}
	for (i = 0; i < UN_NTX; i++)
		if (rd->tx_busy[i])
			return 1;
	return 0;
}

static udi_ubit8_t
un_ep_addr(un_rdata_t *rd, int ep)
{
	return ep == UN_EP_IN ? rd->ep_in : ep == UN_EP_OUT ? rd->ep_out :
	       rd->ep_intr;
}

static udi_boolean_t
un_running(un_rdata_t *rd)
{
	return rd->attach == UN_A_DONE && rd->teardown == UN_T_RUN &&
	       !rd->gone;
}

static void
un_xfer_log(un_rdata_t *rd, const char *what, udi_ubit8_t r)
{
	if (rd->n_logged < 8 || (rd->n_logged & 255) == 0)
		udi_debug_printf("%s: %s failed (usb result %d, #%u)\n",
				 UN_NAME, what, (int)r, rd->n_logged + 1);
	rd->n_logged++;
}

/* ---- the sequence engine ---------------------------------------------- *
 *
 * One chip sequence (UN_SEQ_*) at a time; each step issues at most one
 * operation (un_ctl, un_rd, un_wr, un_rmw, un_poll, un_sleep) and
 * returns; its completion calls chip_seq() again, which resumes at
 * rd->s_pc.  A control transfer that fails ends the sequence with
 * UDI_STAT_HW_PROBLEM (NOT_RESPONDING when the device is gone) without
 * calling the step again; a poll that times out sets s_st to
 * UDI_STAT_TIMEOUT and goes on (the step decides).
 */

static void un_seq_done(un_rdata_t *rd, udi_ubit16_t seq, udi_status_t st);

static void
un_step(un_rdata_t *rd)
{
	chip_seq(rd);
}

static void
un_seq_req(un_rdata_t *rd, udi_ubit16_t seq)
{
	(void)&un_ctl;		/* (not every driver sends raw requests) */
	rd->seq_want |= seq;
	un_seq_kick(rd);
}

static void
un_seq_kick(un_rdata_t *rd)
{
	udi_ubit16_t bit;

	while (rd->seq == 0 && rd->c_op == UN_C_IDLE && rd->seq_want != 0) {
		for (bit = 1; !(rd->seq_want & bit); bit = (udi_ubit16_t)
						       (bit << 1))
			;
		rd->seq_want &= (udi_ubit16_t)~bit;
		if (rd->gone || !rd->di_bound) {
			un_seq_done(rd, bit, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		rd->seq = bit;
		rd->s_pc = 0;
		rd->s_st = UDI_OK;
		rd->seq_st = UDI_OK;
		chip_seq(rd);
		return;
	}
}

static void
un_seq_end(un_rdata_t *rd, udi_status_t st)
{
	udi_ubit16_t seq = rd->seq;

	rd->seq = 0;
	rd->c_op = UN_C_IDLE;
	rd->tx_hold = FALSE;
	un_seq_done(rd, seq, st);
	if (rd->teardown != UN_T_RUN)
		un_teardown_step(rd);
	un_seq_kick(rd);
}

/* the control transfer of a sequence op (data in rd->s_buf) */
static void un_ctl_buf_done(udi_cb_t *gcb, udi_buf_t *buf);

static void
un_ctl_send(un_rdata_t *rd, const udi_ubit8_t *setup, udi_ubit16_t len)
{
	udi_usbdi_xfer_cb_t *x = rd->ctl_cb;

	x->ep_addr = 0;
	x->flags = (udi_ubit8_t)(UDI_USBDI_XFER_SETUP | ((setup[0] & 0x80) ?
		   UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0));
	x->result = UDI_USB_OK;
	udi_memcpy(x->setup, setup, 8);
	x->length = len;
	x->actual = 0;
	x->timeout_ms = UN_CTL_TIMEOUT;
	un_xfer_free_buf(x);
	rd->s_len = len;
	if (!(setup[0] & 0x80) && len > 0) {
		udi_buf_write(un_ctl_buf_done, UDI_GCB(x), rd->s_buf, len,
			      NULL, 0, 0, rd->buf_path);
		return;
	}
	udi_usbdi_xfer_req(x);
}

static void
un_ctl_buf_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *x = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	x->data_buf = buf;
	udi_usbdi_xfer_req(x);
}

static void
un_ctl(un_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req, udi_ubit16_t value,
       udi_ubit16_t index, const void *data, udi_ubit16_t len)
{
	udi_ubit8_t s[8];

	if (len > UN_SBUF)
		len = UN_SBUF;
	s[0] = type;
	s[1] = req;
	un_put_le16(s + 2, value);
	un_put_le16(s + 4, index);
	un_put_le16(s + 6, len);
	if (!(type & 0x80) && data != NULL && len > 0 &&
	    (const udi_ubit8_t *)data != rd->s_buf)
		udi_memcpy(rd->s_buf, data, len);
	rd->c_op = UN_C_CTL;
	un_ctl_send(rd, s, len);
}

#ifndef UN_NO_REGS
static void
un_reg_send(un_rdata_t *rd, int wr, udi_ubit32_t val)
{
	udi_ubit8_t s[8];
	udi_ubit16_t len = 0;

	chip_reg_enc(rd, wr, rd->c_sp, rd->c_addr, rd->c_width, val, s,
		     rd->s_buf, &len);
	un_ctl_send(rd, s, len);
}

static void
un_rd(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width)
{
	rd->c_op = UN_C_RD;
	rd->c_sp = sp;
	rd->c_addr = addr;
	rd->c_width = (udi_ubit8_t)width;
	un_reg_send(rd, 0, 0);
}

static void
un_wr(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width,
      udi_ubit32_t val)
{
	rd->c_op = UN_C_WR;
	rd->c_sp = sp;
	rd->c_addr = addr;
	rd->c_width = (udi_ubit8_t)width;
	un_reg_send(rd, 1, val);
}

static void
un_rmw(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width,
       udi_ubit32_t clr, udi_ubit32_t set)
{
	rd->c_op = UN_C_RMW_RD;
	rd->c_sp = sp;
	rd->c_addr = addr;
	rd->c_width = (udi_ubit8_t)width;
	rd->c_clr = clr;
	rd->c_set = set;
	un_reg_send(rd, 0, 0);
}

static void
un_poll(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width,
	udi_ubit32_t mask, udi_ubit32_t want, udi_ubit32_t ms)
{
	rd->c_op = UN_C_POLL;
	rd->c_sp = sp;
	rd->c_addr = addr;
	rd->c_width = (udi_ubit8_t)width;
	rd->c_mask = mask;
	rd->c_want = want;
	rd->c_left = ms;
	rd->c_ivl = UN_POLL_IVL;
	un_reg_send(rd, 0, 0);
}

#endif /* UN_NO_REGS */

static void
un_sleep_done(udi_cb_t *gcb)
{
	un_rdata_t *rd = gcb->context;

	rd->sleep_on = FALSE;
#ifndef UN_NO_REGS
	if (rd->c_op == UN_C_POLL) {
		un_reg_send(rd, 0, 0);		/* read again */
		return;
	}
#endif
	un_step(rd);
}

static void
un_sleep(un_rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	if (ms == 0)
		ms = 1;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->sleep_on = TRUE;
	udi_timer_start(un_sleep_done, rd->sleep_gcb, t);
}

/* the sequence's control transfer is back */
static void
un_ctl_done(un_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t r = x->result;
	udi_ubit32_t n = 0;
#ifndef UN_NO_REGS
	udi_ubit32_t v;
#endif
	int op = rd->c_op;

	if (x->setup[0] & 0x80)
		rd->s_len = 0;		/* (set below if data came) */
	if ((r == UDI_USB_OK || r == UDI_USB_SHORT) && x->data_buf != NULL &&
	    (x->setup[0] & 0x80)) {
		n = x->actual;
		if (n > x->data_buf->buf_size)
			n = (udi_ubit32_t)x->data_buf->buf_size;
		if (n > UN_SBUF)
			n = UN_SBUF;
		udi_buf_read(x->data_buf, 0, n, rd->s_buf);
		rd->s_len = (udi_ubit16_t)n;
	}
	un_xfer_free_buf(x);
	if (r == UDI_USB_NO_DEVICE)
		un_gone(rd);
	if (op == UN_C_IDLE || rd->seq == 0)
		return;			/* (cannot happen) */
	if (r != UDI_USB_OK && r != UDI_USB_SHORT && rd->s_tolerate &&
	    !rd->gone) {
		/* the step asked to see the failure itself */
		rd->s_tolerate = FALSE;
		rd->c_op = UN_C_IDLE;
		rd->s_len = 0;
		rd->s_st = r == UDI_USB_STALL ? UDI_STAT_NOT_SUPPORTED :
			   UDI_STAT_HW_PROBLEM;
		un_step(rd);
		return;
	}
	rd->s_tolerate = FALSE;
	if (r != UDI_USB_OK && r != UDI_USB_SHORT) {
		if (!rd->gone)
			udi_debug_printf("%s: control request %02x/%02x "
					 "value %04x index %04x failed (usb "
					 "result %d)\n", UN_NAME,
					 (int)x->setup[0], (int)x->setup[1],
					 (int)un_le16(x->setup + 2),
					 (int)un_le16(x->setup + 4), (int)r);
		un_seq_end(rd, rd->gone ? UDI_STAT_NOT_RESPONDING :
			   UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (op) {
	case UN_C_CTL:
	case UN_C_WR:
		rd->c_op = UN_C_IDLE;
		rd->s_st = UDI_OK;
		un_step(rd);
		return;
#ifndef UN_NO_REGS
	case UN_C_RD:
		rd->c_op = UN_C_IDLE;
		rd->s_val = chip_reg_dec(rd, rd->c_sp, rd->c_addr,
					 rd->c_width, rd->s_buf);
		rd->s_st = UDI_OK;
		un_step(rd);
		return;
	case UN_C_RMW_RD:
		v = chip_reg_dec(rd, rd->c_sp, rd->c_addr, rd->c_width,
				 rd->s_buf);
		v = (v & ~rd->c_clr) | rd->c_set;
		rd->c_op = UN_C_WR;
		un_reg_send(rd, 1, v);
		return;
	case UN_C_POLL:
		v = chip_reg_dec(rd, rd->c_sp, rd->c_addr, rd->c_width,
				 rd->s_buf);
		rd->s_val = v;
		if ((v & rd->c_mask) == rd->c_want) {
			rd->c_quiet = FALSE;
			rd->c_op = UN_C_IDLE;
			rd->s_st = UDI_OK;
			un_step(rd);
			return;
		}
		/* teardown cuts short what runs, not its own DOWN sequence */
		if (rd->c_left == 0 || rd->teardown == UN_T_STOP) {
			if (!rd->c_quiet)
				udi_debug_printf("%s: timeout waiting for "
						 "register %x & %x == %x (%x)\n",
						 UN_NAME, (int)rd->c_addr,
						 (unsigned)rd->c_mask,
						 (unsigned)rd->c_want,
						 (unsigned)v);
			rd->c_quiet = FALSE;
			rd->c_op = UN_C_IDLE;
			rd->s_st = UDI_STAT_TIMEOUT;
			un_step(rd);
			return;
		}
		rd->c_left = rd->c_left > rd->c_ivl ? rd->c_left - rd->c_ivl :
			     0;
		un_sleep(rd, rd->c_ivl);
		return;
#endif
	default:
		return;
	}
}

/* ---- link ---------------------------------------------------------------- */

static void
un_status_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	un_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || !rd->nic_bound || rd->unbind_cb != NULL) {
		udi_cb_free(new_cb);
		un_teardown_step(rd);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	un_link_report(rd);
}

static void
un_link_report(un_rdata_t *rd)
{
	if (!rd->enabled || !rd->nic_bound || rd->status_busy ||
	    rd->unbind_cb != NULL || rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(un_status_got, rd->stat_gcb, UN_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

static void
un_link(un_rdata_t *rd, udi_boolean_t up, udi_ubit32_t mbps, udi_boolean_t fdx)
{
	if (up != rd->link_up) {
		if (up && mbps)
			udi_debug_printf("%s: link up, %u Mbit/s %s duplex\n",
					 UN_NAME, (unsigned)mbps,
					 fdx ? "full" : "half");
		else
			udi_debug_printf("%s: link %s\n", UN_NAME,
					 up ? "up" : "down");
	}
	rd->link_up = up;
	rd->link_mbps = up ? mbps : 0;
	rd->link_fdx = up ? fdx : FALSE;
	un_link_report(rd);
	if (up)
		un_tx_kick(rd);
}

/* ---- gone, errors, pipes --------------------------------------------------- */

static void
un_gone(un_rdata_t *rd)
{
	if (rd->gone)
		return;
	rd->gone = TRUE;
	udi_debug_printf("%s: device gone\n", UN_NAME);
	rd->link_up = FALSE;
	un_link_report(rd);
}

/*
 * Pipe requests, one at a time: an endpoint with HALT wanted is aborted
 * (if transfers are left on it) and, once idle, cleared; ABORT alone is
 * the teardown's.
 */
static void
un_pipe_send(un_rdata_t *rd, udi_ubit8_t op, udi_ubit8_t ep_addr)
{
	udi_usbdi_pipe_cb_t *p = rd->pipe_cb;

	p->op = op;
	p->ep_addr = ep_addr;
	p->result = UDI_USB_OK;
	rd->pipe_busy = TRUE;
	udi_usbdi_pipe_req(p);
}

static void
un_pipe_kick(un_rdata_t *rd)
{
	int ep;
	udi_ubit8_t *f = rd->ep_flags;

	if (rd->pipe_busy || rd->gone)
		return;
	for (ep = 0; ep < 3; ep++) {
		if (!(f[ep] & (UN_EPF_HALT | UN_EPF_ABORT)) ||
		    un_ep_addr(rd, ep) == 0)
			continue;
		if (un_ep_busy(rd, ep) && !(f[ep] & UN_EPF_ABORTED)) {
			f[ep] |= UN_EPF_ABORTED;
			un_pipe_send(rd, UDI_USBDI_PIPE_ABORT,
				     un_ep_addr(rd, ep));
			return;
		}
		if (un_ep_busy(rd, ep))
			continue;	/* wait for them to come back */
		if (f[ep] & UN_EPF_HALT) {
			f[ep] &= (udi_ubit8_t)~(UN_EPF_HALT | UN_EPF_ABORTED);
			un_pipe_send(rd, UDI_USBDI_PIPE_CLEAR_HALT,
				     un_ep_addr(rd, ep));
			return;
		}
		f[ep] &= (udi_ubit8_t)~UN_EPF_ABORT;
	}
}

static void
un_halted(un_rdata_t *rd, int ep)
{
	rd->ep_flags[ep] |= UN_EPF_HALT;
	if (ep == UN_EP_IN)
		rd->rx_halted = TRUE;
	else if (ep == UN_EP_OUT)
		rd->tx_halted = TRUE;
	else
		rd->in_halted = TRUE;
	un_pipe_kick(rd);
}

/* ---- RX ------------------------------------------------------------------- */

static udi_boolean_t
un_rx_ok(un_rdata_t *rd)
{
	return un_running(rd) && rd->enabled && !rd->rx_halted &&
	       rd->ep_in != 0;
}

static void
un_rx_arm(un_rdata_t *rd, int i)
{
	udi_usbdi_xfer_cb_t *x = rd->rx_x[i];

	if (!un_rx_ok(rd) || rd->rx_busy[i])
		return;
	x->ep_addr = rd->ep_in;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	un_xfer_free_buf(x);
	x->length = rd->rx_len;
	x->actual = 0;
	x->timeout_ms = 0;
	rd->rx_busy[i] = TRUE;
	udi_usbdi_xfer_req(x);
}

static int
un_rx_waiting(un_rdata_t *rd, int i)
{
	int k;

	if (i == rd->rx_cur)
		return 1;
	for (k = 0; k < rd->rx_dn; k++)
		if (rd->rx_done[(rd->rx_dh + k) % UN_NRX] == i)
			return 1;
	return 0;
}

static void
un_rx_arm_all(un_rdata_t *rd)
{
	int i;

	for (i = 0; i < UN_NRX; i++)
		if (!rd->rx_busy[i] && !un_rx_waiting(rd, i))
			un_rx_arm(rd, i);
}

static void
un_rx_frame(un_rdata_t *rd, udi_size_t off, udi_size_t len,
	    udi_ubit8_t status)
{
	int k;

	if (rd->rxq_n == UN_RXQ || len < 14 || len > 0xFFFF ||
	    off + len > UN_RXSZ) {
		rd->rx_errors++;
		return;
	}
	k = (rd->rxq_h + rd->rxq_n) % UN_RXQ;
	rd->rxq_off[k] = (udi_ubit32_t)off;
	rd->rxq_len[k] = (udi_ubit16_t)len;
	rd->rxq_st[k] = status;
	rd->rxq_n++;
}

/* the next completed transfer: copy, parse, deliver */
static void
un_rx_process(un_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x;
	udi_size_t n;
	int i;

	if (rd->rx_cur >= 0 || rd->rx_copy || rd->rx_dn == 0)
		return;
	i = rd->rx_done[rd->rx_dh];
	rd->rx_dh = (rd->rx_dh + 1) % UN_NRX;
	rd->rx_dn--;
	x = rd->rx_x[i];
	n = x->actual;
	if (x->data_buf == NULL)
		n = 0;
	else if (n > x->data_buf->buf_size)
		n = x->data_buf->buf_size;
	if (n > UN_RXSZ)
		n = UN_RXSZ;
	if (n > 0)
		udi_buf_read(x->data_buf, 0, n, rd->rxmem);
	un_xfer_free_buf(x);
	rd->rx_cur = i;
	rd->rxq_h = rd->rxq_n = 0;
	if (n > 0 && rd->enabled && rd->teardown == UN_T_RUN)
		chip_rx(rd, rd->rxmem, n);
	un_rx_deliver(rd);
}

static void un_rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);

static void
un_rx_deliver(un_rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	const udi_ubit8_t *p;
	int i;

	while (rd->rx_cur >= 0 && !rd->rx_copy) {
		if (rd->rxq_n == 0) {
			i = rd->rx_cur;
			rd->rx_cur = -1;
			un_rx_arm(rd, i);
			un_rx_process(rd);
			if (rd->teardown != UN_T_RUN)
				un_teardown_step(rd);
			return;
		}
		if (!rd->enabled || !rd->nic_bound || rd->unbind_cb != NULL ||
		    rd->teardown != UN_T_RUN) {
			rd->rx_discards += (udi_ubit32_t)rd->rxq_n;
			rd->rxq_n = 0;
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			return;			/* rx_rdy resumes */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		i = rd->rxq_h;
		rd->rxq_h = (rd->rxq_h + 1) % UN_RXQ;
		rd->rxq_n--;
		p = rd->rxmem + rd->rxq_off[i];
		cb->rx_status = rd->rxq_st[i];
		cb->rx_valid = 0;
		cb->addr_match = (p[0] & p[1] & p[2] & p[3] & p[4] & p[5]) ==
				 0xFF ? UDI_NIC_RX_BROADCAST :
				 (p[0] & 1) ? UDI_NIC_RX_HASH :
				 UDI_NIC_RX_EXACT;
		rd->rx_copy = TRUE;
		/* may call back before it returns */
		udi_buf_write(un_rx_buf_done, UDI_GCB(cb), p, rd->rxq_len[i],
			      cb->rx_buf, 0, cb->rx_buf != NULL ?
			      cb->rx_buf->buf_size : 0, rd->buf_path);
		return;
	}
}

static void
un_rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	un_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = new_buf;
	rd->rx_copy = FALSE;
	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* the NSR is going: the cb is ours to free (netmap.c) */
		if (new_buf != NULL)
			udi_buf_free(new_buf);
		udi_cb_free(gcb);
	} else {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	}
	un_rx_deliver(rd);
	if (rd->teardown != UN_T_RUN)
		un_teardown_step(rd);
}

static void
un_rx_ack(un_rdata_t *rd, int i, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t r = x->result;

	rd->rx_busy[i] = FALSE;
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		rd->rx_err_run = 0;
		rd->rx_done[(rd->rx_dh + rd->rx_dn) % UN_NRX] = (udi_ubit8_t)i;
		rd->rx_dn++;
		un_rx_process(rd);
		break;
	case UDI_USB_NO_DEVICE:
		un_xfer_free_buf(x);
		un_gone(rd);
		break;
	case UDI_USB_STALL:
		un_xfer_free_buf(x);
		un_xfer_log(rd, "bulk IN (stall)", r);
		un_halted(rd, UN_EP_IN);
		break;
	case UDI_USB_ABORTED:
		un_xfer_free_buf(x);
		break;
	default:
		un_xfer_free_buf(x);
		rd->rx_errors++;
		un_xfer_log(rd, "bulk IN", r);
		if (++rd->rx_err_run < UN_ERR_RUN)
			un_rx_arm(rd, i);
		break;
	}
	un_pipe_kick(rd);
	if (rd->teardown != UN_T_RUN)
		un_teardown_step(rd);
}

/* ---- TX ------------------------------------------------------------------- */

static void
un_tx_give_back(un_rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	cb->chain = NULL;
	if (rd->enabled && rd->nic_bound && rd->unbind_cb == NULL)
		udi_nsr_tx_rdy(cb);
	else {
		cb->chain = rd->tx_free;
		rd->tx_free = cb;
	}
}

static int
un_tx_free_slot(un_rdata_t *rd, int not)
{
	int i;

	for (i = 0; i < UN_NTX; i++)
		if (!rd->tx_busy[i] && i != not)
			return i;
	return -1;
}

static void un_tx_buf_done(udi_cb_t *gcb, udi_buf_t *buf);

static void
un_tx_kick(un_rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;
	udi_size_t len, n, off;
	int s, s2;

	while (!rd->tx_copy && rd->txq_head != NULL) {
		if (!un_running(rd) || !rd->enabled) {
			/* not sendable: back to the NSR (or kept) */
			cb = rd->txq_head;
			rd->txq_head = cb->chain;
			if (rd->txq_head == NULL)
				rd->txq_tail = NULL;
			rd->tx_discards++;
			un_tx_give_back(rd, cb);
			continue;
		}
		if (!rd->link_up || rd->tx_halted || rd->tx_hold ||
		    rd->ep_out == 0)
			return;		/* held until the link is up */
		s = un_tx_free_slot(rd, -1);
		s2 = s < 0 ? -1 : un_tx_free_slot(rd, s);
		if (s < 0 || (rd->tx_zlp && s2 < 0))
			return;		/* a transfer completing kicks */
		cb = rd->txq_head;
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len < 14 || len > UN_TXSZ) {
			rd->tx_discards++;
			un_tx_give_back(rd, cb);
			continue;
		}
		udi_buf_read(cb->tx_buf, 0, len, rd->txmem + UN_TXHDR);
		un_tx_give_back(rd, cb);
		off = 0;
		n = chip_tx(rd, len, &off);
		if (n == 0) {
			rd->tx_discards++;
			continue;
		}
		rd->tx_slot = s;
		rd->tx_slot_zlp = rd->tx_zlp && rd->mps_out != 0 &&
				  n % rd->mps_out == 0;
		rd->tx_copy = TRUE;
		rd->tx_x[s]->length = (udi_ubit32_t)n;
		un_xfer_free_buf(rd->tx_x[s]);
		/* a fresh buffer each time */
		udi_buf_write(un_tx_buf_done, UDI_GCB(rd->tx_x[s]),
			      rd->txmem + off, n, NULL, 0, 0, rd->buf_path);
		return;
	}
}

static void
un_tx_send(un_rdata_t *rd, int s, udi_buf_t *buf, udi_ubit32_t len)
{
	udi_usbdi_xfer_cb_t *x = rd->tx_x[s];

	x->ep_addr = rd->ep_out;
	x->flags = 0;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = buf;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = UN_TX_TIMEOUT;
	rd->tx_busy[s] = TRUE;
	udi_usbdi_xfer_req(x);
}

static void
un_tx_buf_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *x = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);
	un_rdata_t *rd = gcb->context;
	int s = rd->tx_slot, s2;

	rd->tx_copy = FALSE;
	if (!un_running(rd)) {
		if (buf != NULL)
			udi_buf_free(buf);
		un_teardown_step(rd);
		return;
	}
	if (rd->tx_halted) {
		/* halted while the copy ran: not onto the halted pipe */
		if (buf != NULL)
			udi_buf_free(buf);
		rd->tx_discards++;
		un_pipe_kick(rd);
		return;
	}
	un_tx_send(rd, s, buf, x->length);
	rd->tx_packets++;
	if (rd->tx_slot_zlp && (s2 = un_tx_free_slot(rd, -1)) >= 0)
		un_tx_send(rd, s2, NULL, 0);
	un_tx_kick(rd);
}

static void
un_tx_ack(un_rdata_t *rd, int s, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t r = x->result;

	rd->tx_busy[s] = FALSE;
	un_xfer_free_buf(x);
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
	case UDI_USB_ABORTED:
		break;
	case UDI_USB_NO_DEVICE:
		un_gone(rd);
		break;
	case UDI_USB_STALL:
		rd->tx_errors++;
		un_xfer_log(rd, "bulk OUT (stall)", r);
		un_halted(rd, UN_EP_OUT);
		break;
	default:
		rd->tx_errors++;
		un_xfer_log(rd, "bulk OUT", r);
		break;
	}
	un_pipe_kick(rd);
	un_tx_kick(rd);
	if (rd->teardown != UN_T_RUN)
		un_teardown_step(rd);
}

/* ---- interrupt IN ------------------------------------------------------------ */

static void
un_in_arm(un_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x = rd->in_x;

	if (!un_running(rd) || rd->in_busy || rd->in_halted ||
	    rd->ep_intr == 0 || rd->misc_on)
		return;
	x->ep_addr = rd->ep_intr;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	un_xfer_free_buf(x);
	x->length = rd->intr_len;
	x->actual = 0;
	x->timeout_ms = 0;
	rd->in_busy = TRUE;
	udi_usbdi_xfer_req(x);
}

static void
un_backoff_done(udi_cb_t *gcb)
{
	un_rdata_t *rd = gcb->context;

	rd->misc_on = FALSE;
	if (rd->teardown != UN_T_RUN) {
		un_teardown_step(rd);
		return;
	}
	rd->rx_err_run = 0;
	un_rx_arm_all(rd);
	un_in_arm(rd);
}

static void
un_backoff(un_rdata_t *rd)
{
	udi_time_t t;

	if (rd->misc_on)
		return;
	t.seconds = 0;
	t.nanoseconds = UN_BACKOFF_NS;
	rd->misc_on = TRUE;
	udi_timer_start(un_backoff_done, rd->misc_gcb, t);
}

static void
un_in_ack(un_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t d[64];
	udi_ubit32_t n = 0;
	udi_ubit8_t r = x->result;

	rd->in_busy = FALSE;
	if ((r == UDI_USB_OK || r == UDI_USB_SHORT) && x->data_buf != NULL) {
		n = x->actual;
		if (n > x->data_buf->buf_size)
			n = (udi_ubit32_t)x->data_buf->buf_size;
		if (n > sizeof d)
			n = sizeof d;
		udi_buf_read(x->data_buf, 0, n, d);
	}
	un_xfer_free_buf(x);
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		if (n > 0 && un_running(rd))
			chip_intr(rd, d, n);
		un_in_arm(rd);
		break;
	case UDI_USB_NO_DEVICE:
		un_gone(rd);
		break;
	case UDI_USB_STALL:
		un_halted(rd, UN_EP_INTR);
		break;
	case UDI_USB_ABORTED:
		break;
	default:
		un_xfer_log(rd, "interrupt IN", r);
		un_backoff(rd);
		break;
	}
	un_pipe_kick(rd);
	if (rd->teardown != UN_T_RUN)
		un_teardown_step(rd);
}

/* ---- the tick ---------------------------------------------------------------- */

static void
un_tick(void *context, udi_ubit32_t nmissed)
{
	un_rdata_t *rd = context;

	(void)nmissed;
	if (!un_running(rd))
		return;
	if (rd->rx_err_run >= UN_ERR_RUN)
		un_backoff(rd);
	chip_tick(rd);
}

/* ---- sequence completions (the core's continuations) ------------------------ */

static void
un_attach_fail(un_rdata_t *rd, const char *why)
{
	udi_debug_printf("%s: attach failed: %s\n", UN_NAME, why);
	rd->attach = UN_A_FAILED;
	if (rd->bound_cb != NULL) {
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t),
					   UDI_STAT_CANNOT_BIND);
		rd->bound_cb = NULL;
	}
}

static void
un_seq_done(un_rdata_t *rd, udi_ubit16_t seq, udi_status_t st)
{
	udi_nic_cb_t *e;

	switch (seq) {
	case UN_SEQ_FILTER:
		if (rd->ctrl_cb != NULL) {
			udi_nic_ctrl_cb_t *c = rd->ctrl_cb;

			rd->ctrl_cb = NULL;
			udi_nsr_ctrl_ack(c, st);
		}
		return;
	case UN_SEQ_ATTACH:
		if (rd->attach != UN_A_SEQ)
			return;
		if (st != UDI_OK) {
			un_attach_fail(rd, "chip attach sequence");
			return;
		}
		rd->attach = UN_A_DATA;
		un_attach_next(rd);
		return;
	case UN_SEQ_UP:
		if ((e = rd->enable_cb) == NULL) {
			/* a HW_RESET's second half */
			if (st == UDI_OK && rd->enabled)
				un_rx_arm_all(rd);
			return;
		}
		rd->enable_cb = NULL;
		if (st != UDI_OK || !un_running(rd) || !rd->nic_bound) {
			udi_nsr_enable_ack(e, st != UDI_OK ? st :
					   UDI_STAT_NOT_RESPONDING);
			return;
		}
		rd->enabled = TRUE;
		rd->link_reported = FALSE;
		udi_nsr_enable_ack(e, UDI_OK);
		if (rd->tx_free != NULL) {
			udi_nic_tx_cb_t *t = rd->tx_free;

			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
		/* report the state we know, up or down */
		rd->link_reported = !rd->link_up;
		un_link_report(rd);
		un_rx_arm_all(rd);
		un_tx_kick(rd);
		return;
	default:
		return;
	}
}

/* ---- attach --------------------------------------------------------------------- */

static void
un_intfc_send(un_rdata_t *rd, udi_ubit8_t op, udi_boolean_t other,
	      udi_ubit8_t alt)
{
	udi_usbdi_intfc_cb_t *ic = rd->intfc_cb;

	ic->op = op;
	ic->alt_setting = alt;
	ic->result = UDI_USB_OK;
	ic->flags = other ? UDI_USBDI_INTFC_F_OTHER : 0;
	ic->bandwidth = 0;
	ic->intfc_num = other ? rd->claim_intfc : rd->intfc;
	ic->reserved2 = 0;
	udi_usbdi_intfc_req(ic);
}

static void
un_attach_next(un_rdata_t *rd)
{
	udi_time_t t;

	if (rd->gone) {
		un_attach_fail(rd, "device gone");
		return;
	}
	switch (rd->attach) {
	case UN_A_BIND:
		if (rd->claim_intfc != 0xFF) {
			rd->attach = UN_A_CLAIM;
			un_intfc_send(rd, UDI_USBDI_INTFC_CLAIM, TRUE, 0);
			return;
		}
		/* FALLTHROUGH */
	case UN_A_CLAIM:
		rd->attach = UN_A_OPEN;
		un_intfc_send(rd, UDI_USBDI_INTFC_OPEN, FALSE, rd->alt);
		return;
	case UN_A_OPEN:
		rd->attach = UN_A_SEQ;
		un_seq_req(rd, UN_SEQ_ATTACH);
		return;
	case UN_A_DATA:
		if (rd->claim_intfc != 0xFF && !rd->data_opened) {
			rd->data_opened = TRUE;	/* (undone on failure) */
			if (rd->data_alt == 0xFF)
				un_intfc_send(rd, UDI_USBDI_INTFC_OPEN, TRUE,
					      0);
			else
				un_intfc_send(rd, UDI_USBDI_INTFC_SET_ALT,
					      TRUE, rd->data_alt);
			return;
		}
		rd->attach = UN_A_DONE;
		udi_debug_printf("%s: %04x:%04x MAC %02x:%02x:%02x:%02x:%02x:"
				 "%02x\n", UN_NAME, (int)rd->vid, (int)rd->pid,
				 rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5]);
		udi_debug_printf("%s: bulk IN 0x%02x OUT 0x%02x (%d bytes), "
				 "interrupt 0x%02x\n", UN_NAME,
				 (int)rd->ep_in, (int)rd->ep_out,
				 (int)rd->mps_in, (int)rd->ep_intr);
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->bound_cb = NULL;
		t.seconds = UN_TICK_MS / 1000;
		t.nanoseconds = (UN_TICK_MS % 1000) * 1000000UL;
		udi_timer_start_repeating(un_tick, rd->tick_gcb, t);
		rd->tick_on = TRUE;
		un_in_arm(rd);
		return;
	default:
		return;
	}
}

/* ---- udi_usbdi client ops ------------------------------------------------------- */

static void un_alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void un_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void un_mem_got(udi_cb_t *gcb, void *mem);

static void
un_alloc_step(un_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	if (rd->intfc_cb == NULL) {
		udi_cb_alloc(un_alloc_next, gcb, UN_CB_DI_INTFC, rd->di_chan);
		return;
	}
	if (rd->pipe_cb == NULL) {
		udi_cb_alloc(un_alloc_next, gcb, UN_CB_DI_PIPE, rd->di_chan);
		return;
	}
	if (rd->ctl_cb == NULL || rd->in_x == NULL) {
		udi_cb_alloc(un_alloc_next, gcb, UN_CB_DI_XFER, rd->di_chan);
		return;
	}
	for (i = 0; i < UN_NRX; i++)
		if (rd->rx_x[i] == NULL) {
			udi_cb_alloc(un_alloc_next, gcb, UN_CB_DI_XFER,
				     rd->di_chan);
			return;
		}
	for (i = 0; i < UN_NTX; i++)
		if (rd->tx_x[i] == NULL) {
			udi_cb_alloc(un_alloc_next, gcb, UN_CB_DI_XFER,
				     rd->di_chan);
			return;
		}
	if (rd->tick_gcb == NULL || rd->sleep_gcb == NULL ||
	    rd->misc_gcb == NULL || rd->stat_gcb == NULL) {
		udi_cb_alloc(un_alloc_next, gcb, UN_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	if (!rd->have_path) {
		udi_buf_path_alloc(un_path_got, gcb);
		return;
	}
	if (rd->rxmem == NULL) {
		udi_mem_alloc(un_mem_got, gcb, UN_RXSZ + 8, 0);
		return;
	}
	if (rd->txmem == NULL) {
		udi_mem_alloc(un_mem_got, gcb, UN_TXHDR + UN_TXSZ + 64, 0);
		return;
	}
	rd->attach = UN_A_BIND;
	rd->bind_cb->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(rd->bind_cb);
}

static void
un_alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	un_rdata_t *rd = gcb->context;
	int i;

	new_cb->context = rd;
	if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->pipe_cb == NULL)
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	else if (rd->ctl_cb == NULL)
		rd->ctl_cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
	else if (rd->in_x == NULL)
		rd->in_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
	else {
		for (i = 0; i < UN_NRX; i++)
			if (rd->rx_x[i] == NULL) {
				rd->rx_x[i] = UDI_MCB(new_cb,
						      udi_usbdi_xfer_cb_t);
				goto next;
			}
		for (i = 0; i < UN_NTX; i++)
			if (rd->tx_x[i] == NULL) {
				rd->tx_x[i] = UDI_MCB(new_cb,
						      udi_usbdi_xfer_cb_t);
				goto next;
			}
		if (rd->tick_gcb == NULL)
			rd->tick_gcb = new_cb;
		else if (rd->sleep_gcb == NULL)
			rd->sleep_gcb = new_cb;
		else if (rd->misc_gcb == NULL)
			rd->misc_gcb = new_cb;
		else
			rd->stat_gcb = new_cb;
	}
next:
	un_alloc_step(rd, gcb);
}

static void
un_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	un_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	un_alloc_step(rd, gcb);
}

static void
un_mem_got(udi_cb_t *gcb, void *mem)
{
	un_rdata_t *rd = gcb->context;

	if (rd->rxmem == NULL)
		rd->rxmem = mem;
	else
		rd->txmem = mem;
	un_alloc_step(rd, gcb);
}

static void
un_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->di_chan = UDI_GCB(cb)->channel;
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_usbdi_bind_cb_t);
		rd->rx_cur = -1;
		rd->claim_intfc = 0xFF;
		rd->data_alt = 0xFF;
		un_alloc_step(rd, UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
un_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t n;
	udi_status_t r;

	if (st != UDI_OK) {
		if (cb->desc_buf != NULL) {
			udi_buf_free(cb->desc_buf);
			cb->desc_buf = NULL;
		}
		un_attach_fail(rd, st == UDI_STAT_ATTR_MISMATCH ?
			       "usbdi bind (udi_usbdi version)" : "usbdi bind");
		return;
	}
	rd->di_bound = TRUE;
	rd->speed = cb->speed;
	rd->intfc = cb->intfc_num;
	rd->alt = cb->alt_setting;
	rd->addr = cb->address;
	n = cb->desc_buf != NULL ? cb->desc_buf->buf_size : 0;
	if (n > UN_RXSZ)
		n = UN_RXSZ;
	if (n > 0)
		udi_buf_read(cb->desc_buf, 0, n, rd->rxmem);
	if (cb->desc_buf != NULL) {
		udi_buf_free(cb->desc_buf);
		cb->desc_buf = NULL;
	}
	if (n < 18 + 9) {
		un_attach_fail(rd, "no descriptors");
		return;
	}
	rd->vid = un_le16(rd->rxmem + 8);
	rd->pid = un_le16(rd->rxmem + 10);
	rd->bcd = un_le16(rd->rxmem + 12);
	rd->media = UDI_NIC_FASTETHER;
	rd->rx_len = UN_RXSZ;
	r = chip_attach(rd, rd->rxmem, n);
	if (r != UDI_OK) {
		un_attach_fail(rd, "not a device of this driver");
		return;
	}
	if (rd->intr_len == 0)
		rd->intr_len = rd->mps_intr;
	if (rd->intr_len > 64)
		rd->intr_len = 64;
	if (rd->rx_len > UN_RXSZ)
		rd->rx_len = UN_RXSZ;
	un_attach_next(rd);
}

static void
un_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = FALSE;
	if (rd->teardown == UN_T_UNBIND) {
		rd->td_sent = FALSE;
		rd->teardown = UN_T_DONE;
		un_teardown_step(rd);
	}
}

static void
un_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t r = cb->result;

	(void)st;	/* the USB detail is in cb->result */
	if (r == UDI_USB_NO_DEVICE)
		un_gone(rd);
	if (rd->teardown == UN_T_CLOSE_DATA) {
		rd->data_opened = FALSE;
		rd->teardown = UN_T_CLOSE;
		rd->td_sent = FALSE;
		un_teardown_step(rd);
		return;
	}
	if (rd->teardown == UN_T_CLOSE) {
		rd->opened = FALSE;
		rd->teardown = UN_T_UNBIND;
		rd->td_sent = FALSE;
		un_teardown_step(rd);
		return;
	}
	switch (rd->attach) {
	case UN_A_CLAIM:
		if (r != UDI_USB_OK) {
			un_attach_fail(rd, "claim of the data interface");
			return;
		}
		un_attach_next(rd);
		return;
	case UN_A_OPEN:
		if (r != UDI_USB_OK) {
			un_attach_fail(rd, "interface open");
			return;
		}
		rd->opened = TRUE;
		un_attach_next(rd);
		return;
	case UN_A_DATA:
		if (r != UDI_USB_OK) {
			rd->data_opened = FALSE;
			un_attach_fail(rd, "data interface open/alt");
			return;
		}
		un_attach_next(rd);
		return;
	default:
		return;
	}
}

static void
un_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)st;	/* the USB detail is in cb->result */
	if (cb == rd->ctl_cb) {
		un_ctl_done(rd, cb);
		if (rd->teardown != UN_T_RUN)
			un_teardown_step(rd);
		return;
	}
	if (cb == rd->in_x) {
		un_in_ack(rd, cb);
		return;
	}
	for (i = 0; i < UN_NRX; i++)
		if (cb == rd->rx_x[i]) {
			un_rx_ack(rd, i, cb);
			return;
		}
	for (i = 0; i < UN_NTX; i++)
		if (cb == rd->tx_x[i]) {
			un_tx_ack(rd, i, cb);
			return;
		}
}

static void
un_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->pipe_busy = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		un_gone(rd);
	if (cb->op == UDI_USBDI_PIPE_CLEAR_HALT) {
		if (cb->result != UDI_USB_OK)
			udi_debug_printf("%s: CLEAR_HALT of 0x%02x failed "
					 "(usb result %d)\n", UN_NAME,
					 (int)cb->ep_addr, (int)cb->result);
		if (cb->ep_addr == rd->ep_in)
			rd->rx_halted = FALSE;
		else if (cb->ep_addr == rd->ep_out)
			rd->tx_halted = FALSE;
		else
			rd->in_halted = FALSE;
	}
	un_pipe_kick(rd);
	if (rd->teardown != UN_T_RUN) {
		un_teardown_step(rd);
		return;
	}
	un_rx_arm_all(rd);
	un_tx_kick(rd);
	un_in_arm(rd);
}

static void
un_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED)
		un_gone(rd);
	udi_usbdi_event_res(cb);
}

/* ---- teardown -------------------------------------------------------------------- */

static udi_boolean_t
un_quiet(un_rdata_t *rd)
{
	int i;

	for (i = 0; i < UN_NRX; i++)
		if (rd->rx_busy[i])
			return FALSE;
	for (i = 0; i < UN_NTX; i++)
		if (rd->tx_busy[i])
			return FALSE;
	return !rd->in_busy && !rd->pipe_busy && !rd->rx_copy &&
	       !rd->tx_copy && rd->seq == 0 && rd->c_op == UN_C_IDLE &&
	       !rd->sleep_on && !rd->misc_on && !rd->status_busy;
}

static void
un_teardown_step(un_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;
	int i;

	switch (rd->teardown) {
	case UN_T_RUN:
	case UN_T_CLOSE_DATA:	/* its ack steps */
		return;
	case UN_T_STOP:
		if (rd->seq != 0 || rd->c_op != UN_C_IDLE)
			return;		/* the running sequence ends first */
		rd->teardown = UN_T_DRAIN;
		if (!rd->gone && rd->attach == UN_A_DONE) {
			rd->seq_want = 0;
			un_seq_req(rd, UN_SEQ_DOWN);
			return;
		}
		/* FALLTHROUGH */
	case UN_T_DRAIN:
		if (rd->seq != 0 || rd->c_op != UN_C_IDLE)
			return;
		rd->seq_want = 0;
		if (rd->misc_on) {
			udi_timer_cancel(rd->misc_gcb);
			rd->misc_on = FALSE;
		}
		if (rd->sleep_on) {
			udi_timer_cancel(rd->sleep_gcb);
			rd->sleep_on = FALSE;
		}
		/* every pipe with transfers on it: aborted */
		for (i = 0; i < 3; i++)
			if (un_ep_addr(rd, i) != 0 && un_ep_busy(rd, i))
				rd->ep_flags[i] |= UN_EPF_ABORT;
		un_pipe_kick(rd);
		/* parsed frames no NSR cb will take */
		if (rd->rx_cur >= 0 && !rd->rx_copy) {
			rd->rxq_n = 0;
			rd->rx_cur = -1;
		}
		rd->rx_dn = 0;
		if (!un_quiet(rd))
			return;
		if (rd->data_opened) {
			rd->teardown = UN_T_CLOSE_DATA;
			rd->td_sent = TRUE;
			un_intfc_send(rd, UDI_USBDI_INTFC_CLOSE, TRUE, 0);
			return;
		}
		rd->teardown = UN_T_CLOSE;
		rd->td_sent = FALSE;
		/* FALLTHROUGH */
	case UN_T_CLOSE:
		if (rd->td_sent)
			return;		/* the CLOSE is out: its ack steps */
		if (rd->opened) {
			rd->td_sent = TRUE;
			un_intfc_send(rd, UDI_USBDI_INTFC_CLOSE, FALSE, rd->alt);
			return;
		}
		rd->teardown = UN_T_UNBIND;
		/* FALLTHROUGH */
	case UN_T_UNBIND:
		if (rd->td_sent)
			return;
		if (rd->di_bound) {
			rd->td_sent = TRUE;
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = UN_T_DONE;
		/* FALLTHROUGH */
	case UN_T_DONE:
		if (rd->unbind_mgmt == NULL)
			return;
		while ((t = rd->tx_free) != NULL) {
			rd->tx_free = t->chain;
			if (t->tx_buf != NULL)
				udi_buf_free(t->tx_buf);
			udi_cb_free(UDI_GCB(t));
		}
		while ((t = rd->txq_head) != NULL) {
			rd->txq_head = t->chain;
			if (t->tx_buf != NULL)
				udi_buf_free(t->tx_buf);
			udi_cb_free(UDI_GCB(t));
		}
		while ((r = rd->rx_head) != NULL) {
			rd->rx_head = r->chain;
			if (r->rx_buf != NULL)
				udi_buf_free(r->rx_buf);
			udi_cb_free(UDI_GCB(r));
		}
		for (i = 0; i < UN_NRX; i++)
			if (rd->rx_x[i] != NULL) {
				un_xfer_free_buf(rd->rx_x[i]);
				udi_cb_free(UDI_GCB(rd->rx_x[i]));
				rd->rx_x[i] = NULL;
			}
		for (i = 0; i < UN_NTX; i++)
			if (rd->tx_x[i] != NULL) {
				un_xfer_free_buf(rd->tx_x[i]);
				udi_cb_free(UDI_GCB(rd->tx_x[i]));
				rd->tx_x[i] = NULL;
			}
		if (rd->in_x != NULL) {
			un_xfer_free_buf(rd->in_x);
			udi_cb_free(UDI_GCB(rd->in_x));
			rd->in_x = NULL;
		}
		if (rd->ctl_cb != NULL) {
			un_xfer_free_buf(rd->ctl_cb);
			udi_cb_free(UDI_GCB(rd->ctl_cb));
			rd->ctl_cb = NULL;
		}
		if (rd->intfc_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->intfc_cb));
			rd->intfc_cb = NULL;
		}
		if (rd->pipe_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->pipe_cb));
			rd->pipe_cb = NULL;
		}
		if (rd->bind_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->bind_cb));
			rd->bind_cb = NULL;
		}
		if (rd->tick_gcb != NULL) {
			udi_cb_free(rd->tick_gcb);
			rd->tick_gcb = NULL;
		}
		if (rd->sleep_gcb != NULL) {
			udi_cb_free(rd->sleep_gcb);
			rd->sleep_gcb = NULL;
		}
		if (rd->misc_gcb != NULL) {
			udi_cb_free(rd->misc_gcb);
			rd->misc_gcb = NULL;
		}
		if (rd->stat_gcb != NULL) {
			udi_cb_free(rd->stat_gcb);
			rd->stat_gcb = NULL;
		}
		if (rd->rxmem != NULL) {
			udi_mem_free(rd->rxmem);
			rd->rxmem = NULL;
		}
		if (rd->txmem != NULL) {
			udi_mem_free(rd->txmem);
			rd->txmem = NULL;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_debug_printf("%s: unbound\n", UN_NAME);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- the NIC (ND) side ------------------------------------------------------------ */

static void un_nd_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void un_nd_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void un_nd_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
un_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
un_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	un_rdata_t *rd = gcb->context;

	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(un_nd_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  UN_OPS_TX, rd);
}

static void
un_nd_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	un_rdata_t *rd = gcb->context;

	rd->tx_ch = ch;
	udi_channel_spawn(un_nd_bind_rx_ch, gcb, gcb->channel,
			  rd->rx_chan_index, UN_OPS_RX, rd);
}

static void
un_nd_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	un_rdata_t *rd = gcb->context;

	rd->rx_ch = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(un_nd_bind_tx_cb, gcb, UN_CB_NIC_TX, rd->tx_ch);
}

static void
un_nd_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	un_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < UN_NTXCB) {
		udi_cb_alloc(un_nd_bind_tx_cb, gcb, UN_CB_NIC_TX, rd->tx_ch);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = rd->media;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = rd->max_pdu;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = UN_MAX_MC;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
un_nd_unbind_req(udi_nic_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;

	rd->enabled = FALSE;
	if (rd->enable_cb != NULL) {
		udi_nic_cb_t *e = rd->enable_cb;

		rd->enable_cb = NULL;
		udi_nsr_enable_ack(e, UDI_STAT_ABORTED);
	}
	if (rd->ctrl_cb != NULL) {
		udi_nic_ctrl_cb_t *c = rd->ctrl_cb;

		rd->ctrl_cb = NULL;
		udi_nsr_ctrl_ack(c, UDI_STAT_ABORTED);
	}
	/* the rx cbs we hold are the NSR's, ours to free now (netmap.c) */
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	while ((t = rd->txq_head) != NULL) {
		rd->txq_head = t->chain;
		t->chain = rd->tx_free;
		rd->tx_free = t;
	}
	rd->txq_tail = NULL;
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	rd->nic_bound = FALSE;
	rd->seq_want &= (udi_ubit16_t)~(UN_SEQ_UP | UN_SEQ_FILTER);
	if (!rd->gone && un_running(rd))
		un_seq_req(rd, UN_SEQ_DOWN);
	/* a region's end destroys its bind channels only */
	udi_channel_close(rd->tx_ch);
	udi_channel_close(rd->rx_ch);
	rd->tx_ch = rd->rx_ch = UDI_NULL_CHANNEL;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
un_nd_enable_req(udi_nic_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->enable_cb != NULL || !un_running(rd)) {
		udi_nsr_enable_ack(cb, rd->gone ? UDI_STAT_NOT_RESPONDING :
				   UDI_STAT_INVALID_STATE);
		return;
	}
	rd->enable_cb = cb;
	un_seq_req(rd, UN_SEQ_UP);
}

static void
un_nd_disable_req(udi_nic_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	/* udi_nd_disable_req has no ack: the cb is ours to free */
	udi_cb_free(UDI_GCB(cb));
	rd->enabled = FALSE;
	rd->link_reported = FALSE;
	rd->seq_want &= (udi_ubit16_t)~UN_SEQ_UP;
	if (un_running(rd))
		un_seq_req(rd, UN_SEQ_DOWN);
	un_tx_kick(rd);		/* queued frames go back */
}

/*
 * ADD_MULTI/DEL_MULTI: data_buf holds addresses; the ones from index
 * `indicator` on are the complete set to enable (as udi_em; the original
 * mapper sends the whole set with indicator 0).
 */
static udi_status_t
un_mcast_set(un_rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n, i;
	udi_ubit8_t a[6];

	n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;
	rd->n_mc = 0;
	rd->mc_overflow = FALSE;
	if (cb->indicator > n)
		return UDI_STAT_INVALID_STATE;
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;		/* not a group address */
		if (rd->n_mc == UN_MAX_MC) {
			rd->mc_overflow = TRUE;
			break;
		}
		udi_memcpy(rd->mc[rd->n_mc++], a, 6);
	}
	return UDI_OK;
}

static void
un_ctrl_mac_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
un_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = un_mcast_set(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(un_ctrl_mac_done, UDI_GCB(cb), rd->mac, 6,
			      cb->data_buf, 0, cb->data_buf != NULL ?
			      cb->data_buf->buf_size : 0, rd->buf_path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->enabled && un_running(rd))
			un_seq_req(rd, UN_SEQ_DOWN | UN_SEQ_UP);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK && rd->enabled && un_running(rd) &&
	    rd->ctrl_cb == NULL) {
		/* acked once the device has the new filter */
		rd->ctrl_cb = cb;
		un_seq_req(rd, UN_SEQ_FILTER);
		return;
	}
	if (st == UDI_OK && rd->enabled && un_running(rd))
		un_seq_req(rd, UN_SEQ_FILTER);
	udi_nsr_ctrl_ack(cb, st);
}

static void
un_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_fdx;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = rd->rx_overruns = 0;
		rd->tx_errors = 0;
	}
	udi_nsr_info_ack(cb);
}

static void
un_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->unbind_cb != NULL || !rd->nic_bound) {
			/* the NSR is gone: its channel too */
			if (cb->tx_buf != NULL)
				udi_buf_free(cb->tx_buf);
			udi_cb_free(UDI_GCB(cb));
			continue;
		}
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	un_tx_kick(rd);
}

static void
un_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	un_nd_tx_req(cb);
}

static void
un_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
un_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *next;

	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		for (; cb != NULL; cb = next) {
			next = cb->chain;
			if (cb->rx_buf != NULL)
				udi_buf_free(cb->rx_buf);
			udi_cb_free(UDI_GCB(cb));
		}
		return;
	}
	if (rd->rx_tail)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain)
		cb = cb->chain;
	rd->rx_tail = cb;
	if (rd->rx_cur >= 0)
		un_rx_deliver(rd);
	else
		un_rx_process(rd);
}

static void
un_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- management -------------------------------------------------------------------- */

static void
un_set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
un_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	static const char hex[] = "0123456789ABCDEF";
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->attach == UN_A_DONE &&
		    !rd->gone && rd->teardown == UN_T_RUN) {
			rd->enum_pos = 1;
			udi_strcpy(a->attr_name, "if_num");
			UDI_ATTR32_SET(a->attr_value, 0);
			a->attr_length = sizeof (udi_ubit32_t);
			a->attr_type = UDI_ATTR_UBIT32;
			a++;
			un_set_attr_str(a, "if_media", "eth");
			a++;
			for (i = 0; i < 6; i++) {
				id[2 * i] = hex[rd->mac[i] >> 4];
				id[2 * i + 1] = hex[rd->mac[i] & 15];
			}
			id[12] = 0;
			un_set_attr_str(a, "identifier", id);
			a++;
			un_set_attr_str(a, "address_locator", "0");
			a++;
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UN_OPS_CTRL);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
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
un_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
un_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	un_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->teardown != UN_T_RUN) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("%s: unbind%s\n", UN_NAME, rd->gone ?
			 " (device gone)" : "");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->enabled = FALSE;
	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	rd->teardown = UN_T_STOP;
	un_teardown_step(rd);
}

static void
un_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t un_mgmt_ops = {
	un_usage_ind,
	un_enumerate_req,
	un_devmgmt_req,
	un_final_cleanup_req
};

static udi_usbdi_client_ops_t un_di_ops = {
	un_di_channel_event_ind,
	un_di_bind_ack,
	un_di_unbind_ack,
	un_di_intfc_ack,
	un_di_xfer_ack,
	un_di_pipe_ack,
	un_di_event_ind
};

static udi_nd_ctrl_ops_t un_nd_ctrl_ops = {
	un_nd_ctrl_channel_event_ind,
	un_nd_bind_req,
	un_nd_unbind_req,
	un_nd_enable_req,
	un_nd_disable_req,
	un_nd_ctrl_req,
	un_nd_info_req
};

static udi_nd_tx_ops_t un_nd_tx_ops = {
	un_nd_tx_channel_event_ind,
	un_nd_tx_req,
	un_nd_exp_tx_req
};

static udi_nd_rx_ops_t un_nd_rx_ops = {
	un_nd_rx_channel_event_ind,
	un_nd_rx_rdy
};

static udi_ubit8_t un_flags[8] = { 0 };

typedef char un_rdata_fits[sizeof (un_rdata_t) <= 4000 ? 1 : -1];

static udi_primary_init_t un_primary_init = {
	&un_mgmt_ops,
	un_flags,
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (un_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t un_ops_init_list[] = {
	{ UN_OPS_DI, UN_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&un_di_ops, un_flags },
	{ UN_OPS_CTRL, UN_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&un_nd_ctrl_ops, un_flags },
	{ UN_OPS_TX, UN_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&un_nd_tx_ops, un_flags },
	{ UN_OPS_RX, UN_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&un_nd_rx_ops, un_flags },
	{ 0 }
};

static udi_cb_init_t un_cb_init_list[] = {
	{ UN_CB_DI_BIND, UN_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ UN_CB_DI_INTFC, UN_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ UN_CB_DI_XFER, UN_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ UN_CB_DI_PIPE, UN_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ UN_CB_NIC_STATUS, UN_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ UN_CB_NIC_TX, UN_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t un_gcb_init_list[] = {
	{ UN_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&un_primary_init,
	NULL,			/* secondary regions */
	un_ops_init_list,
	un_cb_init_list,
	un_gcb_init_list,
	NULL			/* cb_select_list */
};
