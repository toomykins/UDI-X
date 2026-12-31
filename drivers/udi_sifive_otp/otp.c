/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_otp/otp.c -- UDI driver for the one-time programmable
 * memory of SiFive's FU540: 4096 words of 32 bits, which start as ones. A
 * udi_gio provider for UDI_GIO_OP_READ. See PROVENANCE.md. One region, strict
 * C90.
 *
 * The registers are the bare signals of the memory. Reading a word takes one
 * pulse of its clock, of 50 us. A request is read in transactions of up to 32
 * words, with the data in the scratch space of its own control block. Each
 * transaction switches the memory on and off again.
 *
 * The driver cannot program: a wrong bit there is wrong for ever.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

#define OTP_TYPE	"otp"		/* the gio_type attribute */
#define OTP_BYTES	16384UL

/* Registers, 32 bits wide. All but the first and the data have one bit. */
#define PA		0x00		/* the number of the word */
#define PCE		0x0C		/* on */
#define PCLK		0x10
#define PDOUT		0x18
#define PDSTB		0x1C		/* 0 is standby */
#define PPROG		0x20
#define PTRIM		0x34		/* use the spare cells */
#define PWE		0x38
#define REG_SIZE	0x3C

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_WORD		0	/* in: the first */
#define S_COUNT		1
#define S_BAD		2	/* out: not 0 if the registers do not work */
#define S_DATA		3
#define CHUNK		32
#define S_WORDS		(S_DATA + CHUNK)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
/* register <- a constant. It must read back, or R7 shows it. */
#define SET(reg, v) \
	IMM(R1, v), OUT(R1, reg), IN(R0, reg), \
	{ UDI_PIO_XOR + R0, B4, R1 }, { UDI_PIO_OR + R7, B4, R0 }

#define L_PROBE		1
#define L_READ		2

static udi_pio_trans_t reg_list[] = {
	/* Firmware leaves the memory off and never in the middle of
	 * programming. An absent block reads as all ones. */
	LABEL(L_PROBE),
	IN(R7, PWE), IN(R0, PPROG), { UDI_PIO_OR + R7, B4, R0 },
	STORE(S_BAD, R7),
	ENDI(0),

	LABEL(L_READ),
	IMM(R7, 0),
	SET(PCLK, 0), SET(PDSTB, 1), SET(PTRIM, 1), SET(PCE, 1),
	LOAD(R2, S_WORD), LOAD(R3, S_COUNT),
	IMM(R5, S_DATA * 4),
	LABEL(10),
	OUT(R2, PA),
	IN(R0, PA), { UDI_PIO_XOR + R0, B4, R2 }, { UDI_PIO_OR + R7, B4, R0 },
	IMM(R1, 1), OUT(R1, PCLK), DELAY(40),
	IMM(R1, 0), OUT(R1, PCLK), DELAY(10),
	IN(R0, PDOUT), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R5, B4, R0 },
	ADDI(R5, 4), ADDI(R2, 1), ADDI(R3, 0xFFFF),
	SKIPZ(R3), BR(10),
	SET(PCE, 0), SET(PTRIM, 0), SET(PDSTB, 0),
	STORE(S_BAD, R7),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests not answered */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (--rd->busy == 0 && u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
}

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

/* Read the next words of a request. S_WORD and S_COUNT say what was read last.
 * The request itself has where it starts and, in the buffer, how much it is. */
static void
go_on(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch, left;

	s[S_WORD] += s[S_COUNT];
	left = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo / 4 +
		cb->data_buf->buf_size / 4 - s[S_WORD];
	if (left == 0) {
		answer(cb, UDI_OK);
		return;
	}
	if (rd->child_unbind != NULL) {
		answer(cb, UDI_STAT_TERMINATED);
		return;
	}
	s[S_COUNT] = left < CHUNK ? left : CHUNK;
	udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, L_READ, NULL, NULL);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	go_on(cb);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_ubit32_t *s = gcb->scratch, i, v;
	udi_ubit8_t *bytes = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || s[S_BAD] != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* The bytes of a word in place, the lowest first */
	for (i = S_DATA; i < S_DATA + s[S_COUNT]; i++) {
		v = s[i];
		bytes[4 * i] = (udi_ubit8_t)v;
		bytes[4 * i + 1] = (udi_ubit8_t)(v >> 8);
		bytes[4 * i + 2] = (udi_ubit8_t)(v >> 16);
		bytes[4 * i + 3] = (udi_ubit8_t)(v >> 24);
	}
	i = s[S_WORD] * 4 - ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
	udi_buf_write(copied, gcb, s + S_DATA, s[S_COUNT] * 4, cb->data_buf, i,
		      s[S_COUNT] * 4, UDI_NULL_BUF_PATH);
}

static udi_status_t
check(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (!rd->child_bound)
		return UDI_STAT_TERMINATED;
	if (cb->op != UDI_GIO_OP_READ)
		return UDI_STAT_NOT_SUPPORTED;
	if (params->offset_hi != 0 || params->offset_lo % 4 != 0 || len % 4 != 0 ||
	    len == 0 || len > OTP_BYTES || params->offset_lo > OTP_BYTES - len)
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, OTP_BYTES, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	/* A transaction takes up to 2 ms. It is not cut short. */
	if (rd->busy != 0)
		rd->child_unbind = cb;
	else
		udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_status_t st = check(rd, cb);

	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	s[S_WORD] = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo / 4;
	s[S_COUNT] = 0;
	go_on(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("sfotp: bind failed: %s\n", problem);
	rd->running = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK || ((udi_ubit32_t *)gcb->scratch)[S_BAD] != 0)
		bind_done(rd, "no memory, or somebody programs it", UDI_STAT_CANNOT_BIND);
	else
		bind_done(rd, NULL, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	udi_pio_trans(probed, gcb, h, L_PROBE, NULL, NULL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_cb = cb;
	udi_instance_attr_get(got_size, UDI_GCB(cb), "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver attaches no interrupt, so neither of these is called. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------------------- */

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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, OTP_TYPE);
		a[0].attr_length = sizeof OTP_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so nothing uses the registers. */
	rd->unbind = cb;
	rd->running = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
