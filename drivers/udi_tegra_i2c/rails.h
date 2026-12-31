/* SPDX-License-Identifier: BSD-3-Clause */
/* TPS6586x version 05. Report programmed selectors, never live voltages. */
static const udi_ubit8_t rail_regs[] = {
	0xcd, 0x10, 0x11, 0x12, 0x13, 0x14, 0x26, 0x23,
	0x42, 0x41, 0x2f, 0x44, 0x32, 0x46, 0x43
};
static void decode_rails(struct rtc *r)
{
	static const unsigned table[] = {1250, 1500, 1800, 2500, 2700, 2850, 3100, 3300};
	/* Index into snapshot, selector shift, enable pair, bit. */
	static const unsigned char layout[][4] = {
		{6,0,1,1}, {7,0,1,0}, {8,0,3,7}, /* SM0..2 */
		{9,5,3,0}, {9,0,3,1}, {10,0,1,3}, {11,0,3,2}, {12,0,3,3},
		{13,0,5,6}, {14,0,3,4}, {14,3,3,5}, {8,5,3,6}, {13,3,5,7},
		{11,3,11,7}
	};
	unsigned i;
	for (i = 0; i < 14; ++i) {
		const unsigned char *f = layout[i];
		unsigned sel = r->raw[f[0]] >> f[1];
		unsigned enabled = r->raw[f[2]], mv;
		if (f[2] == 1 || f[2] == 3)
			enabled |= r->raw[f[2]+1];
		if (i <= 2 || i == 4 || i == 5 || i == 7) {
			sel &= 31;
			mv = i == 2 ? 3000 + 50*sel : (i == 7 ? 1700 : 725) + 25*sel;
		} else {
			sel &= 7;
			mv = i == 3 && !sel ? 1200 : table[sel];
		}
		r->rails[i*4] = mv & 255;
		r->rails[i*4+1] = mv >> 8;
		r->rails[i*4+2] = sel;
		r->rails[i*4+3] = (enabled >> f[3]) & 1;
	}
}

static void bind_rails(udi_gio_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (r->rail_bound || r->unbinding || r->i2c.fault)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->rail_bound = TRUE;
		udi_gio_bind_ack(cb, sizeof r->rails, 0, UDI_OK);
	}
}

static void unbind_rails(udi_gio_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (r->rail_req) {
		r->rail_closing = cb;
		return;
	}
	r->rail_bound = FALSE;
	r->rail_closing = NULL;
	udi_gio_unbind_ack(cb);
}

static void rail_finish(struct rtc *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = r->rail_req;
	r->rail_req = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (r->rail_closing)
		unbind_rails(r->rail_closing);
}

static void rail_copied(udi_cb_t *cb, udi_buf_t *buf)
{
	UDI_MCB(cb, udi_gio_xfer_cb_t)->data_buf = buf;
	rail_finish(cb->context, UDI_OK);
}

static void rail_done(struct ti_bus *b, udi_status_t st)
{
	struct rtc *r = b->owner;
	if (st == UDI_OK) {
		unsigned i = r->stage % sizeof rail_regs;
		if (!i && b->data[0] != 5)
			st = UDI_STAT_HW_PROBLEM;
		else if (r->stage >= sizeof rail_regs && r->raw[i] != b->data[0])
			st = UDI_STAT_BUSY;
		else {
			r->raw[i] = b->data[0];
			if (++r->stage == 2 * sizeof rail_regs) {
				decode_rails(r);
				udi_buf_write(rail_copied, UDI_GCB(r->rail_req), r->rails,
				              sizeof r->rails, r->rail_req->data_buf, 0,
				              sizeof r->rails, UDI_NULL_BUF_PATH);
				return;
			}
			st = ti_read(b, 0x34, rail_regs[r->stage % sizeof rail_regs], 1, rail_done);
			if (st == UDI_OK) return;
		}
	}
	rail_finish(r, st);
}

static void read_rails(udi_gio_xfer_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	if (cb->op != UDI_GIO_OP_READ)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!r->rail_bound || r->rail_closing)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (r->temp || r->pending || r->rail_req || ALARM_BUSY(r))
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         cb->data_buf->buf_size != sizeof r->rails)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		udi_status_t st;
		r->rail_req = cb;
		r->stage = 0;
		st = ti_read(&r->i2c, 0x34, rail_regs[0], 1, rail_done);
		if (st != UDI_OK)
			rail_finish(r, st);
	}
}

static udi_gio_provider_ops_t supplies = {
	channel, bind_rails, unbind_rails, read_rails, udi_gio_event_res_unused
};
