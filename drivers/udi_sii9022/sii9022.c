/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sii9022/sii9022.c -- UDI driver for the HDMI transmitter SiI9022.
 * A slave on an I2C bus (../common/i2c/i2c_slave.h) and a udi_gio provider with
 * the operations in sii9022_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The chip connects the display's own I2C bus, DDC, to the one that it is on,
 * for as long as the host asks for it. The EDID then answers on this bus, where
 * another slave may have the same address. So the driver holds the bus from the
 * request until the chip has taken its DDC back, whatever goes wrong between.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"
#include "sii9022_gio.h"

#define OPS_GIO		2

/* registers */
#define R_VIDEO		0x00	/* ten bytes: clock, rate, pixels, lines, format */
#define  FORMAT_BUS	0x60	/* byte 8: one clock for each 24-bit pixel */
#define  FORMAT_RGB	0x00	/* byte 9: RGB, its range as usual for the mode */
#define R_AVI		0x0C	/* AVI infoframe, from its checksum on */
#define R_CTRL		0x1A
#define  CTRL_HDMI	0x01	/* 0: DVI */
#define  CTRL_GRANTED	0x02	/* DDC is on the host's bus */
#define  CTRL_REQUEST	0x04
#define  CTRL_MUTE	0x08
#define  CTRL_DOWN	0x10	/* no output */
#define  CTRL_KEPT	(CTRL_HDMI | CTRL_MUTE | CTRL_DOWN)
#define R_ID		0x1B	/* chip, revision, and that of the TPI registers */
#define  N_ID		3
#define  ID_CHIP	0xB0
#define R_POWER		0x1E
#define  POWER_STATE	0x03	/* 0: all on */
#define R_INT		0x3D
#define  INT_PLUGGED	0x04
#define R_TPI		0xC7	/* write 0: use this set of registers */

#define EDID_ADDRESS	0x50
#define EDID_SIZE	SII9022_GIO_EDID_SIZE
#define AVI_SIZE	14
#define DDC_POLL_MS	5
#define DDC_POLLS	100	/* 0.5 s */
#define RELEASE_TRIES	5

enum {
	/* bind */
	B_TPI, B_ID, B_CTRL, B_RELEASE,
	/* EDID */
	E_REQUEST, E_POLL, E_WAIT, E_SWITCH, E_READ, E_SETTLE, E_RELEASE, E_CHECK,
	E_CHECK_WAIT, E_END,
	/* MODE */
	M_DOWN, M_VIDEO, M_AVI, M_POWER, M_POWER_ON, M_UP,
	OFF, STATUS
};

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		state;
	udi_ubit8_t	ctrl;		/* R_CTRL, without the bits for DDC */
	udi_ubit8_t	new_ctrl;	/* on its way */
	udi_ubit8_t	id[N_ID];
	udi_ubit32_t	polls;
	udi_status_t	result;
	udi_ubit32_t	mode[SII9022_GIO_MODE_SIZE / 4];
	udi_boolean_t	hdmi;
	udi_ubit8_t	bytes[1 + EDID_SIZE];
	udi_ubit8_t	reply[EDID_SIZE];
} rdata_t;

/* ---- transfers ---------------------------------------------------------------- */

static void
read_regs(rdata_t *rd, int state, udi_ubit8_t reg, udi_ubit32_t n, udi_ubit32_t flags)
{
	rd->state = state;
	rd->bytes[0] = reg;
	i2c_client_start(&rd->c, rd->c.address | flags, 1, n);
}

static void
write_reg(rdata_t *rd, int state, udi_ubit8_t reg, udi_ubit32_t value, udi_ubit32_t flags)
{
	rd->state = state;
	rd->bytes[0] = reg;
	rd->bytes[1] = (udi_ubit8_t)value;
	i2c_client_start(&rd->c, rd->c.address | flags, 2, 0);
}

static void
write_ctrl(rdata_t *rd, int state, udi_ubit32_t value)
{
	rd->new_ctrl = (udi_ubit8_t)value;
	write_reg(rd, state, R_CTRL, value, 0);
}

static void
pause(rdata_t *rd, int state, udi_ubit32_t ms)
{
	rd->state = state;
	i2c_client_wait(&rd->c, ms);
}

/* ---- bind ------------------------------------------------------------------------ */

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	c->bytes = rd->bytes;
	if (c->max < sizeof rd->bytes) {
		udi_debug_printf("udi_sii9022: %u bytes at once are not enough for an EDID\n",
				 (unsigned)c->max);
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	write_reg(rd, B_TPI, R_TPI, 0, 0);
}

static void
found(rdata_t *rd)
{
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = EDID_SIZE;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	i2c_client_bound(&rd->c, UDI_OK);
}

/* The output stays as it is. */
static void
bind_step(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->state == B_ID && rd->bytes[1] != ID_CHIP) {
		udi_debug_printf("udi_sii9022: ID 0x%02x is another chip\n",
				 (unsigned)rd->bytes[1]);
		i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (st != UDI_OK) {
		udi_debug_printf("udi_sii9022: no answer from 0x%02x, status %u\n",
				 (unsigned)rd->c.address, (unsigned)st);
		i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (rd->state) {
	case B_TPI:
		read_regs(rd, B_ID, R_ID, N_ID, 0);
		return;
	case B_ID:
		udi_memcpy(rd->id, rd->bytes + 1, N_ID);
		read_regs(rd, B_CTRL, R_CTRL, 1, 0);
		return;
	case B_CTRL:
		rd->ctrl = rd->bytes[1] & CTRL_KEPT;
		if ((rd->bytes[1] & (CTRL_REQUEST | CTRL_GRANTED)) != 0) {
			/* Somebody else has left DDC on the bus. */
			write_reg(rd, B_RELEASE, R_CTRL, rd->ctrl, 0);
			return;
		}
		break;
	default:
		break;
	}
	found(rd);
}

/* ---- EDID ---------------------------------------------------------------------------- */

/* Give DDC back. From here on the first failure is the answer. */
static void
release_ddc(rdata_t *rd, udi_status_t st)
{
	rd->result = st;
	rd->polls = 0;
	/* Linux knows of a pause that the chip needs after a STOP on DDC. */
	pause(rd, E_SETTLE, 1);
}

/* This transfer ends the hold, whatever becomes of it. */
static void
end_hold(rdata_t *rd, udi_status_t st)
{
	if (rd->result == UDI_OK)
		rd->result = st;
	read_regs(rd, E_END, R_CTRL, 1, 0);
}

static udi_boolean_t
sum_is_zero(const udi_ubit8_t *p)
{
	udi_ubit32_t i, sum = 0;

	for (i = 0; i < EDID_SIZE; i++)
		sum += p[i];
	return (sum & 0xFF) == 0;
}

static void
edid_step(rdata_t *rd, udi_status_t st)
{
	switch (rd->state) {
	case E_REQUEST:
		if (st != UDI_OK) {
			release_ddc(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->polls = 0;
		read_regs(rd, E_POLL, R_CTRL, 1, I2C_SLAVE_HOLD);
		return;
	case E_WAIT:
		read_regs(rd, E_POLL, R_CTRL, 1, I2C_SLAVE_HOLD);
		return;
	case E_POLL:
		if (st != UDI_OK)
			release_ddc(rd, UDI_STAT_HW_PROBLEM);
		else if (rd->bytes[1] & CTRL_GRANTED)
			write_reg(rd, E_SWITCH, R_CTRL,
				  rd->ctrl | CTRL_REQUEST | CTRL_GRANTED, I2C_SLAVE_HOLD);
		else if (++rd->polls == DDC_POLLS)
			release_ddc(rd, UDI_STAT_TIMEOUT);
		else
			pause(rd, E_WAIT, DDC_POLL_MS);
		return;
	case E_SWITCH:
		if (st != UDI_OK) {
			release_ddc(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->state = E_READ;
		rd->bytes[0] = (udi_ubit8_t)(((udi_gio_rw_params_t *)
					      rd->g.req->tr_params)->offset_lo * EDID_SIZE);
		i2c_client_start(&rd->c, EDID_ADDRESS | I2C_SLAVE_HOLD, 1, EDID_SIZE);
		return;
	case E_READ:
		if (st == UDI_OK) {
			udi_memcpy(rd->reply, rd->bytes + 1, EDID_SIZE);
			if (!sum_is_zero(rd->reply))
				st = UDI_STAT_DATA_ERROR;
		} else if (st != UDI_STAT_NOT_RESPONDING && st != UDI_STAT_TERMINATED) {
			st = UDI_STAT_HW_PROBLEM;
		}
		release_ddc(rd, st);
		return;
	case E_SETTLE:
		write_reg(rd, E_RELEASE, R_CTRL, rd->ctrl, I2C_SLAVE_HOLD);
		return;
	case E_RELEASE:
		if (st == UDI_OK) {
			rd->polls = 0;
			read_regs(rd, E_CHECK, R_CTRL, 1, I2C_SLAVE_HOLD);
		} else if (++rd->polls == RELEASE_TRIES) {
			end_hold(rd, UDI_STAT_HW_PROBLEM);
		} else {
			pause(rd, E_SETTLE, 1);
		}
		return;
	case E_CHECK_WAIT:
		read_regs(rd, E_CHECK, R_CTRL, 1, I2C_SLAVE_HOLD);
		return;
	case E_CHECK:
		if (st == UDI_OK && !(rd->bytes[1] & (CTRL_REQUEST | CTRL_GRANTED)))
			end_hold(rd, UDI_OK);
		else if (++rd->polls == DDC_POLLS)
			end_hold(rd, UDI_STAT_HW_PROBLEM);
		else
			pause(rd, E_CHECK_WAIT, DDC_POLL_MS);
		return;
	default:			/* E_END */
		if (rd->result == UDI_OK)
			gio_children_reply(&rd->g, rd->reply, EDID_SIZE, rd->c.path);
		else
			gio_children_done(&rd->g, rd->result);
	}
}

/* ---- mode ------------------------------------------------------------------------------ */

/* Clock, width, height, rate, code. Everything the registers can take and the
 * chip can do. Blanking adds to the pixels, so they need less than the clock. */
static udi_boolean_t
mode_is_good(const rdata_t *rd)
{
	const udi_ubit32_t *m = rd->mode;

	return m[0] >= SII9022_GIO_CLOCK_MIN && m[0] <= SII9022_GIO_CLOCK_MAX &&
		m[1] != 0 && m[1] <= 4095 && m[2] != 0 && m[2] <= 4095 &&
		m[3] != 0 && m[3] <= 255 && m[4] <= 127 && (rd->hdmi || m[4] == 0) &&
		m[1] * m[2] / 1000 <= m[0] / m[3];
}

static void
write_video(rdata_t *rd)
{
	const udi_ubit32_t *m = rd->mode;
	udi_ubit32_t clock = m[0] / 10;		/* in 10 kHz */
	udi_ubit8_t *p = rd->bytes;

	rd->state = M_VIDEO;
	p[0] = R_VIDEO;
	p[1] = (udi_ubit8_t)clock;
	p[2] = (udi_ubit8_t)(clock >> 8);
	p[3] = (udi_ubit8_t)m[3];
	p[4] = 0;
	p[5] = (udi_ubit8_t)m[1];
	p[6] = (udi_ubit8_t)(m[1] >> 8);
	p[7] = (udi_ubit8_t)m[2];
	p[8] = (udi_ubit8_t)(m[2] >> 8);
	p[9] = FORMAT_BUS;
	p[10] = FORMAT_RGB;
	i2c_client_start(&rd->c, rd->c.address, 11, 0);
}

/* The infoframe of CTA-861 for auxiliary video information, version 2. The chip
 * makes the header, type 0x82, version 2 and length 13, which is in the sum. */
static void
write_avi(rdata_t *rd)
{
	const udi_ubit32_t *m = rd->mode;
	udi_ubit8_t *avi = rd->bytes + 1;
	udi_ubit32_t i, sum = 0x82 + 2 + 13, aspect = 0;

	if (m[1] * 3 == m[2] * 4)
		aspect = 1;
	else if (m[1] * 9 == m[2] * 16)
		aspect = 2;
	rd->state = M_AVI;
	rd->bytes[0] = R_AVI;
	udi_memset(avi, 0, AVI_SIZE);
	avi[1] = 0x10;			/* RGB. The active format is valid */
	avi[2] = (udi_ubit8_t)(aspect << 4 | 8);	/* and fills the picture */
	avi[4] = (udi_ubit8_t)m[4];
	for (i = 1; i < AVI_SIZE; i++)
		sum += avi[i];
	avi[0] = (udi_ubit8_t)(0x100 - (sum & 0xFF));
	i2c_client_start(&rd->c, rd->c.address, 1 + AVI_SIZE, 0);
}

static void
mode_step(rdata_t *rd)
{
	udi_ubit32_t output = rd->hdmi ? CTRL_HDMI : 0;

	switch (rd->state) {
	case M_DOWN:
		rd->ctrl = rd->new_ctrl;
		write_video(rd);
		break;
	case M_VIDEO:
		if (rd->hdmi) {
			write_avi(rd);
			break;
		}
		/* fall through */
	case M_AVI:
		read_regs(rd, M_POWER, R_POWER, 1, 0);
		break;
	case M_POWER:
		write_reg(rd, M_POWER_ON, R_POWER, rd->bytes[1] & ~(udi_ubit32_t)POWER_STATE, 0);
		break;
	case M_POWER_ON:
		write_ctrl(rd, M_UP, output);
		break;
	default:			/* M_UP, OFF */
		rd->ctrl = rd->new_ctrl;
		gio_children_done(&rd->g, UDI_OK);
	}
}

/* ---- requests ------------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo = params->offset_lo, i, need, most = 0;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t *p = rd->bytes;

	switch (cb->op) {
	case SII9022_GIO_OP_STATUS:
		need = SII9022_GIO_STATUS_SIZE;
		break;
	case SII9022_GIO_OP_EDID:
		need = EDID_SIZE;
		most = 1;
		break;
	case SII9022_GIO_OP_MODE:
		need = SII9022_GIO_MODE_SIZE;
		most = SII9022_GIO_HDMI;
		break;
	case SII9022_GIO_OP_OFF:
		need = 0;
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_hi != 0 || size != need || lo > most ||
	    (most == SII9022_GIO_HDMI && lo != 0 && lo != SII9022_GIO_HDMI)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (cb->op) {
	case SII9022_GIO_OP_STATUS:
		read_regs(rd, STATUS, R_INT, 1, 0);
		return;
	case SII9022_GIO_OP_EDID:
		write_reg(rd, E_REQUEST, R_CTRL, rd->ctrl | CTRL_REQUEST, I2C_SLAVE_HOLD);
		return;
	case SII9022_GIO_OP_OFF:
		write_ctrl(rd, OFF, rd->ctrl | CTRL_DOWN);
		return;
	default:
		break;
	}
	udi_buf_read(cb->data_buf, 0, SII9022_GIO_MODE_SIZE, p);
	for (i = 0; i < SII9022_GIO_MODE_SIZE / 4; i++, p += 4)
		rd->mode[i] = p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
			(udi_ubit32_t)p[3] << 24;
	rd->hdmi = lo == SII9022_GIO_HDMI;
	if (!mode_is_good(rd)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/* No display should see half a mode. */
	write_ctrl(rd, M_DOWN, CTRL_DOWN | (rd->hdmi ? CTRL_HDMI : 0));
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;

	if (!rd->g.open) {
		bind_step(rd, st);
		return;
	}
	if (rd->state >= E_REQUEST && rd->state <= E_END) {
		edid_step(rd, st);
		return;
	}
	if (st != UDI_OK) {
		gio_children_done(&rd->g, st == UDI_STAT_TERMINATED ? st : UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->state != STATUS) {
		mode_step(rd);
		return;
	}
	udi_memset(rd->reply, 0, SII9022_GIO_STATUS_SIZE);
	if (rd->bytes[1] & INT_PLUGGED)
		rd->reply[0] |= SII9022_GIO_PLUGGED;
	if (!(rd->ctrl & CTRL_DOWN))
		rd->reply[0] |= SII9022_GIO_ON;
	if (rd->ctrl & CTRL_HDMI)
		rd->reply[0] |= SII9022_GIO_HDMI;
	udi_memcpy(rd->reply + 4, rd->id, N_ID);
	gio_children_reply(&rd->g, rd->reply, SII9022_GIO_STATUS_SIZE, rd->c.path);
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
	a = gio_children_string(a, "gio_type", SII9022_GIO_TYPE);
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
	i2c_client_release(&rd->c, cb);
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
	I2C_CLIENT_OPS(op_flags),
	GIO_CHILDREN_OPS(OPS_GIO, I2C_META, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
