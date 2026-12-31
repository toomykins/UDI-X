/*
 * drivers/udi_umass/umass.c -- UDI USB mass-storage driver (Bulk-Only
 * Transport), a SCSI host-adapter driver (udi_scsi HD) for one USB
 * interface of class 08, subclass 06 (SCSI transparent), protocol 50
 * (BBB).  Parent: udi_usbd through udi_usbdi.  Children: one per LUN.
 *
 * Written from the USB Mass Storage Class Bulk-Only Transport 1.0
 * specification (usb.org): CBW/CSW (5.1, 5.2), GET MAX LUN (3.2), the
 * thirteen cases and reset recovery (6.6, 6.7, 5.3.4).
 *
 * READ-ONLY BY DEFAULT.  The user's rule for the EeePC's USB stick: no
 * write may reach a device until its contents have been read and
 * reported, and then only with the user's OK for that device.  Every
 * command not on the read-only allowlist below, and every command with
 * an OUT data phase, is refused here, before anything goes on the wire,
 * with CHECK CONDITION / DATA PROTECT / WRITE PROTECTED (sense 07/27/00)
 * -- except for a device whose VID:PID is on the build-time write
 * allowlist, -DUMASS_WRITE_ALLOW=0xVVVVPPPP[,0x...] (empty by default),
 * or in a -DUMASS_ALLOW_WRITES build (QEMU scratch images: every
 * device).  The original SCSI mapper refuses writes as well unless its unit
 * is armed; this is the first of the two layers.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_SCSI_VERSION
#define UDI_SCSI_VERSION 0x101
#endif
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#include <udi.h>
#include <udi_scsi.h>
#include <udi_usbdi.h>

#define UMASS_META_DI		1	/* udi_usbdi: parent */
#define UMASS_META_SCSI		2	/* udi_scsi: children (we are HD) */

#define UMASS_OPS_DI		1
#define UMASS_OPS_SCSI		2

#define UMASS_CB_DI_BIND	1
#define UMASS_CB_DI_INTFC	2
#define UMASS_CB_DI_XFER	3
#define UMASS_CB_DI_PIPE	4

#define UMASS_MAX_LUN		16	/* bCBWLUN has four bits */
#define UMASS_QLEN		32
#define UMASS_N_ATTR		10
#define UMASS_SENSE_LEN		18
#define UMASS_INQ_LEN		36
#define UMASS_DEF_TIMEOUT	20000	/* ms, data phase, when the PD
					   gives none */
#define UMASS_WRAP_TIMEOUT	5000	/* ms, CBW and CSW */

/* BOT 5.1, 5.2 */
#define CBW_SIG			0x43425355UL
#define CSW_SIG			0x53425355UL
#define CBW_LEN			31
#define CSW_LEN			13
#define CSW_GOOD		0
#define CSW_FAILED		1
#define CSW_PHASE		2

/* command results (internal) */
#define R_OK			0
#define R_FAILED		1	/* CSW status 1: sense follows */
#define R_ERROR			2	/* transport error, reset done */
#define R_GONE			3
#define R_TIMEOUT		4

#ifdef UMASS_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

/* ---- state ------------------------------------------------------------- */

struct umass_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct umass_rdata *rd;
	udi_ubit32_t	child_ID;	/* the LUN */
} umass_chan_t;

typedef struct {
	udi_boolean_t	present;
	udi_ubit8_t	inq[UMASS_INQ_LEN];
	udi_ubit16_t	max_sense;	/* from the PD's bind_req */
} umass_lun_t;

/* engine stages */
enum {
	S_IDLE, S_CBW_BUF, S_CBW, S_DATA, S_DATA_CLEAR, S_CSW, S_CSW_CLEAR,
	S_RESET_ABORT, S_RESET, S_RESET_IN, S_RESET_OUT
};

/* attach steps */
enum { A_NONE, A_BIND, A_OPEN, A_MAXLUN, A_INQ, A_DONE };

/* teardown (UDI_DMGMT_UNBIND) */
enum { T_RUN, T_DRAIN, T_CLOSE, T_UNBIND, T_DONE };

typedef struct umass_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bound_cb;	/* parent channel event (BOUND) */
	udi_channel_t	di_chan;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_xfer_cb_t *xfer_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_boolean_t	gone;
	udi_boolean_t	di_bound;	/* usbdi bind_ack OK, no unbind yet */
	udi_boolean_t	opened;		/* interface open */
	int		teardown;	/* T_* */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UDI_DMGMT_UNBIND, acked at T_DONE */

	/* the interface */
	udi_ubit8_t	intfc;
	udi_ubit8_t	ep_in, ep_out;
	udi_ubit8_t	max_lun;
	int		attach, attach_lun;
	umass_lun_t	luns[UMASS_MAX_LUN];

	/* the command in flight */
	int		stage;
	int		result;		/* of a command finishing via reset */
	udi_ubit32_t	tag;
	udi_ubit8_t	c_lun;
	udi_ubit8_t	c_cdb[16];
	udi_ubit8_t	c_cdb_len;
	udi_boolean_t	c_in;
	udi_ubit32_t	c_len;
	udi_ubit32_t	c_timeout;
	udi_buf_t	*c_buf;		/* data buffer (ours while running) */
	udi_ubit32_t	c_actual;
	udi_ubit32_t	c_residue;
	udi_ubit8_t	c_csw_status;
	int		csw_tries;
	void		(*c_done)(struct umass_rdata *, int);
	udi_ubit8_t	sense[UMASS_SENSE_LEN];

	/* PD requests */
	udi_scsi_io_cb_t *cur;		/* the PD's request in flight */
	udi_boolean_t	in_sense;	/* REQUEST SENSE for `cur` */
	udi_scsi_io_cb_t *queue[UMASS_QLEN];
	int		q_head, q_len;
	udi_scsi_ctl_cb_t *ctl;		/* a reset waiting for idle */
	udi_scsi_bind_cb_t *unbind_wait;	/* waits for `cur` to finish */
	unsigned	n_refused;
	udi_ubit32_t	vidpid;		/* idVendor << 16 | idProduct */
	udi_boolean_t	writable;	/* on the write allowlist */
	udi_boolean_t	bad_residue;	/* dCSWDataResidue is nonsense */
	unsigned	n_resets;

	/* enumeration */
	udi_enumerate_cb_t *enum_new;	/* parked NEW: no LUN hot-plug */
	int		enum_pos;
} umass_rdata_t;

static void cmd_start(umass_rdata_t *rd);
static void next_request(umass_rdata_t *rd);
static void attach_step(umass_rdata_t *rd);
static void teardown_step(umass_rdata_t *rd);

/* ---- read-only gate ------------------------------------------------------ */

/*
 * 1 if the command may go to the device.  Read-only build: only commands
 * known not to change the medium, and never an OUT data phase.  Anything
 * not listed -- WRITE(6/10/12/16), WRITE AND VERIFY, WRITE SAME, FORMAT
 * UNIT, MODE SELECT, UNMAP, START STOP UNIT, vendor commands... -- is
 * refused.  SYNCHRONIZE CACHE is allowed (it writes nothing new).
 */
static int
cdb_allowed(const udi_ubit8_t *cdb, udi_ubit8_t len, udi_ubit16_t flags,
	    udi_ubit8_t dev_type, udi_boolean_t writable)
{
	if (writable)
		return len > 0;
	if (len == 0 || (flags & UDI_SCSI_DATA_OUT))
		return 0;
	switch (cdb[0]) {
	case 0x00:	/* TEST UNIT READY */
	case 0x03:	/* REQUEST SENSE */
	case 0x08:	/* READ(6) */
	case 0x12:	/* INQUIRY */
	case 0x1A:	/* MODE SENSE(6) */
	case 0x1E:	/* PREVENT ALLOW MEDIUM REMOVAL */
	case 0x23:	/* READ FORMAT CAPACITIES */
	case 0x25:	/* READ CAPACITY(10) */
	case 0x28:	/* READ(10) */
	case 0x35:	/* SYNCHRONIZE CACHE(10) */
	case 0x5A:	/* MODE SENSE(10) */
	case 0x88:	/* READ(16) */
	case 0x91:	/* SYNCHRONIZE CACHE(16) */
	case 0xA0:	/* REPORT LUNS */
	case 0xA8:	/* READ(12) */
		return 1;
	case 0x9E:	/* SERVICE ACTION IN(16): READ CAPACITY(16) only */
		return len >= 2 && (cdb[1] & 0x1F) == 0x10;
	case 0x43:	/* READ TOC/PMA/ATIP */
	case 0x46:	/* GET CONFIGURATION */
	case 0x4A:	/* GET EVENT STATUS NOTIFICATION */
	case 0x51:	/* READ DISC INFORMATION */
	case 0x52:	/* READ TRACK INFORMATION */
	case 0xAD:	/* READ DISC STRUCTURE */
	case 0xBE:	/* READ CD */
		/* CD and DVD drives only: 0x51 is XPWRITE for a disk */
		return dev_type == 0x05;
	default:
		return 0;
	}
}

#ifdef UMASS_WRITE_ALLOW
static const udi_ubit32_t umass_write_allow[] = { UMASS_WRITE_ALLOW };
#endif

/* is the device (VID << 16 | PID) allowed to be written? */
static udi_boolean_t
write_allowed(udi_ubit32_t vidpid)
{
#if defined(UMASS_ALLOW_WRITES)
	(void)vidpid;
	return TRUE;
#elif defined(UMASS_WRITE_ALLOW)
	unsigned i;

	for (i = 0; i < sizeof umass_write_allow /
		    sizeof umass_write_allow[0]; i++)
		if (umass_write_allow[i] == vidpid)
			return TRUE;
	return FALSE;
#else
	(void)vidpid;
	return FALSE;
#endif
}

/* ---- helpers --------------------------------------------------------------- */

static void
put32le(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32le(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | ((udi_ubit32_t)p[1] << 8) |
	       ((udi_ubit32_t)p[2] << 16) | ((udi_ubit32_t)p[3] << 24);
}

static void
xfer_setup(umass_rdata_t *rd, udi_ubit8_t ep, udi_ubit8_t flags,
	   udi_buf_t *buf, udi_ubit32_t len, udi_ubit32_t timeout)
{
	udi_usbdi_xfer_cb_t *x = rd->xfer_cb;

	x->ep_addr = ep;
	x->flags = flags;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, 8);
	x->data_buf = buf;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = timeout;
}

static void
xfer_ctl(umass_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
	 udi_ubit16_t value, udi_ubit16_t len)
{
	udi_usbdi_xfer_cb_t *x = rd->xfer_cb;

	xfer_setup(rd, 0, (udi_ubit8_t)(UDI_USBDI_XFER_SETUP |
		   ((type & 0x80) ? UDI_USBDI_XFER_IN |
		    UDI_USBDI_XFER_SHORT_OK : 0)), NULL, len, 1000);
	x->setup[0] = type;
	x->setup[1] = req;
	x->setup[2] = (udi_ubit8_t)value;
	x->setup[3] = (udi_ubit8_t)(value >> 8);
	x->setup[4] = rd->intfc;
	x->setup[5] = 0;
	x->setup[6] = (udi_ubit8_t)len;
	x->setup[7] = (udi_ubit8_t)(len >> 8);
	udi_usbdi_xfer_req(x);
}

static void
take_buf_free(umass_rdata_t *rd)
{
	if (rd->xfer_cb->data_buf != NULL) {
		udi_buf_free(rd->xfer_cb->data_buf);
		rd->xfer_cb->data_buf = NULL;
	}
}

/* ---- BOT engine ----------------------------------------------------------
 *
 * One command at a time: c_* describe it, c_done gets the result.
 */

static void
cmd_finish(umass_rdata_t *rd, int r)
{
	void (*done)(umass_rdata_t *, int) = rd->c_done;

	rd->stage = S_IDLE;
	rd->c_done = NULL;
	done(rd, r);
}

static void
pipe_op(umass_rdata_t *rd, udi_ubit8_t op, udi_ubit8_t ep)
{
	rd->pipe_cb->op = op;
	rd->pipe_cb->ep_addr = ep;
	rd->pipe_cb->result = UDI_USB_OK;
	udi_usbdi_pipe_req(rd->pipe_cb);
}

static void
bot_reset(umass_rdata_t *rd)
{
	rd->stage = S_RESET;
	xfer_ctl(rd, 0x21, 0xFF, 0, 0);	/* Bulk-Only Mass Storage Reset */
}

/* BOT 5.3.4: reset recovery, then finish with `r` */
static void
reset_recovery(umass_rdata_t *rd, int r)
{
	/* the first few, then every 64th: a dying device must not flood */
	if (rd->n_resets < 4 || (rd->n_resets & 63) == 0)
		udi_debug_printf("umass: reset recovery #%u (stage %d, usb "
				 "result %d, opcode 0x%02x)\n", rd->n_resets + 1,
				 rd->stage, (int)rd->xfer_cb->result,
				 (int)rd->c_cdb[0]);
	rd->n_resets++;
	rd->result = r;
	take_buf_free(rd);
	if (rd->stage != S_IDLE && rd->xfer_cb->result == UDI_USB_TIMEOUT) {
		/* The controller may still send tokens for the transfer that
		 * timed out.  They must not reach the device after its reset:
		 * the answer to this request says that they are over. */
		rd->stage = S_RESET_ABORT;
		pipe_op(rd, UDI_USBDI_PIPE_ABORT, rd->xfer_cb->ep_addr);
		return;
	}
	bot_reset(rd);
}

static void
cbw_buf_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	umass_rdata_t *rd = gcb->context;

	rd->stage = S_CBW;
	xfer_setup(rd, rd->ep_out, 0, buf, CBW_LEN, UMASS_WRAP_TIMEOUT);
	udi_usbdi_xfer_req(rd->xfer_cb);
}

static void
cmd_start(umass_rdata_t *rd)
{
	udi_ubit8_t cbw[CBW_LEN];

	if (rd->gone) {
		cmd_finish(rd, R_GONE);
		return;
	}
	udi_memset(cbw, 0, sizeof cbw);
	put32le(cbw, CBW_SIG);
	put32le(cbw + 4, ++rd->tag);
	put32le(cbw + 8, rd->c_len);
	cbw[12] = (udi_ubit8_t)(rd->c_in ? 0x80 : 0x00);
	cbw[13] = rd->c_lun;
	cbw[14] = rd->c_cdb_len;
	udi_memcpy(cbw + 15, rd->c_cdb, rd->c_cdb_len);
	rd->c_actual = 0;
	rd->c_residue = 0;
	rd->csw_tries = 0;
	rd->stage = S_CBW_BUF;
	udi_buf_write(cbw_buf_done, UDI_GCB(rd->xfer_cb), cbw, CBW_LEN, NULL,
		      0, 0, rd->buf_path);
}

static void
csw_start(umass_rdata_t *rd)
{
	rd->stage = S_CSW;
	xfer_setup(rd, rd->ep_in, UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK,
		   NULL, CSW_LEN, UMASS_WRAP_TIMEOUT);
	udi_usbdi_xfer_req(rd->xfer_cb);
}

static void
data_start(umass_rdata_t *rd)
{
	if (rd->c_len == 0) {
		csw_start(rd);
		return;
	}
	rd->stage = S_DATA;
	xfer_setup(rd, rd->c_in ? rd->ep_in : rd->ep_out,
		   (udi_ubit8_t)(rd->c_in ? UDI_USBDI_XFER_IN |
				 UDI_USBDI_XFER_SHORT_OK : 0),
		   rd->c_buf, rd->c_len, rd->c_timeout);
	rd->c_buf = NULL;
	udi_usbdi_xfer_req(rd->xfer_cb);
}

static void
engine_xfer_ack(umass_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x = rd->xfer_cb;
	udi_ubit8_t csw[CSW_LEN];
	udi_ubit32_t n;

	if (x->result == UDI_USB_NO_DEVICE) {
		rd->gone = TRUE;
		if (rd->stage == S_DATA) {
			rd->c_buf = x->data_buf;
			x->data_buf = NULL;
		}
		take_buf_free(rd);
		cmd_finish(rd, R_GONE);
		return;
	}
	switch (rd->stage) {
	case S_CBW:
		take_buf_free(rd);
		if (x->result != UDI_USB_OK) {
			reset_recovery(rd, x->result == UDI_USB_TIMEOUT ?
				       R_TIMEOUT : R_ERROR);
			return;
		}
		data_start(rd);
		return;
	case S_DATA:
		rd->c_buf = x->data_buf;
		x->data_buf = NULL;
		rd->c_actual = x->actual;
		if (x->result == UDI_USB_STALL) {
			/* 6.7.2/6.7.3: clear the halt, then read the CSW */
			rd->stage = S_DATA_CLEAR;
			pipe_op(rd, UDI_USBDI_PIPE_CLEAR_HALT,
				rd->c_in ? rd->ep_in : rd->ep_out);
			return;
		}
		if (x->result != UDI_USB_OK && x->result != UDI_USB_SHORT) {
			reset_recovery(rd, x->result == UDI_USB_TIMEOUT ?
				       R_TIMEOUT : R_ERROR);
			return;
		}
		csw_start(rd);
		return;
	case S_CSW:
		if (x->result == UDI_USB_STALL && rd->csw_tries++ == 0) {
			take_buf_free(rd);
			rd->stage = S_CSW_CLEAR;
			pipe_op(rd, UDI_USBDI_PIPE_CLEAR_HALT, rd->ep_in);
			return;
		}
		n = 0;
		if (x->data_buf != NULL && x->result == UDI_USB_OK) {
			n = x->actual < x->data_buf->buf_size ? x->actual :
				x->data_buf->buf_size;
			if (n > CSW_LEN)
				n = CSW_LEN;
			udi_buf_read(x->data_buf, 0, n, csw);
		}
		take_buf_free(rd);
		/* 6.3: a valid CSW is 13 bytes, signed, with our tag */
		if (x->result != UDI_USB_OK || n != CSW_LEN ||
		    get32le(csw) != CSW_SIG || get32le(csw + 4) != rd->tag ||
		    csw[12] == CSW_PHASE || csw[12] > CSW_PHASE) {
			if (x->result == UDI_USB_OK)
				udi_debug_printf("umass: bad CSW (len %d, "
						 "status %d)\n", (int)n,
						 n == CSW_LEN ? csw[12] : -1);
			reset_recovery(rd, x->result == UDI_USB_TIMEOUT ?
				       R_TIMEOUT : R_ERROR);
			return;
		}
		rd->c_residue = get32le(csw + 8);
		rd->c_csw_status = csw[12];
		cmd_finish(rd, csw[12] == CSW_GOOD ? R_OK : R_FAILED);
		return;
	case S_RESET:
		take_buf_free(rd);
		rd->stage = S_RESET_IN;
		pipe_op(rd, UDI_USBDI_PIPE_CLEAR_HALT, rd->ep_in);
		return;
	default:
		take_buf_free(rd);
		return;
	}
}

static void
engine_pipe_ack(umass_rdata_t *rd)
{
	switch (rd->stage) {
	case S_DATA_CLEAR:
		if (rd->pipe_cb->result != UDI_USB_OK) {
			reset_recovery(rd, R_ERROR);
			return;
		}
		csw_start(rd);
		return;
	case S_CSW_CLEAR:
		if (rd->pipe_cb->result != UDI_USB_OK) {
			reset_recovery(rd, R_ERROR);
			return;
		}
		csw_start(rd);
		return;
	case S_RESET_ABORT:
		bot_reset(rd);
		return;
	case S_RESET_IN:
		rd->stage = S_RESET_OUT;
		pipe_op(rd, UDI_USBDI_PIPE_CLEAR_HALT, rd->ep_out);
		return;
	case S_RESET_OUT:
		cmd_finish(rd, rd->pipe_cb->result == UDI_USB_NO_DEVICE ?
			   R_GONE : rd->result);
		return;
	default:
		return;
	}
}

/* ---- PD requests ----------------------------------------------------------- */

static void
nak_sense_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);

	udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x02, UDI_OK,
			buf);
}

/* CHECK CONDITION with fixed-format sense `s` (UMASS_SENSE_LEN bytes) */
static void
nak_with_sense(umass_rdata_t *rd, udi_scsi_io_cb_t *io, udi_ubit8_t lun,
	       const udi_ubit8_t *s)
{
	udi_ubit16_t n = rd->luns[lun].max_sense;

	if (n == 0 || n > UMASS_SENSE_LEN)
		n = UMASS_SENSE_LEN;
	udi_buf_write(nak_sense_done, UDI_GCB(io), s, n, NULL, 0, 0,
		      rd->buf_path);
}

static void
refuse(umass_rdata_t *rd, udi_scsi_io_cb_t *io, udi_ubit8_t lun)
{
	udi_ubit8_t s[UMASS_SENSE_LEN];

	if (rd->n_refused++ < 8)
		udi_debug_printf("umass: lun %d: refused opcode 0x%02x: "
				 "read-only\n", (int)lun,
				 io->cdb_len ? (int)io->cdb_ptr[0] : -1);
	udi_memset(s, 0, sizeof s);
	s[0] = 0x70;		/* current, fixed format */
	s[2] = 0x07;		/* DATA PROTECT */
	s[7] = UMASS_SENSE_LEN - 8;
	s[12] = 0x27;		/* WRITE PROTECTED */
	s[13] = 0x00;
	nak_with_sense(rd, io, lun, s);
}

static void
trim_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);

	io->data_buf = buf;
	udi_scsi_io_ack(io);
}

static void io_done(umass_rdata_t *rd, int r);
static void unbind_release(umass_rdata_t *rd);

static void
sense_done(umass_rdata_t *rd, int r)
{
	udi_scsi_io_cb_t *io = rd->cur;
	udi_ubit32_t n = 0;

	rd->in_sense = FALSE;
	rd->cur = NULL;
	if (r == R_OK && rd->c_buf != NULL) {
		n = rd->c_actual;
		if (n > rd->c_buf->buf_size)
			n = rd->c_buf->buf_size;
		if (n > UMASS_SENSE_LEN)
			n = UMASS_SENSE_LEN;
		udi_memset(rd->sense, 0, sizeof rd->sense);
		udi_buf_read(rd->c_buf, 0, n, rd->sense);
	}
	if (rd->c_buf != NULL) {
		udi_buf_free(rd->c_buf);
		rd->c_buf = NULL;
	}
	if (n >= 8) {
		nak_with_sense(rd, io, rd->c_lun, rd->sense);
	} else
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x02,
				UDI_STAT_HW_PROBLEM, NULL);
	unbind_release(rd);
	next_request(rd);
}

static void
io_done(umass_rdata_t *rd, int r)
{
	udi_scsi_io_cb_t *io = rd->cur;

	if (r == R_FAILED) {
		/* autosense: REQUEST SENSE on the same LUN */
		if (rd->c_buf != NULL) {
			io->data_buf = rd->c_buf;
			rd->c_buf = NULL;
		}
		rd->in_sense = TRUE;
		udi_memset(rd->c_cdb, 0, sizeof rd->c_cdb);
		rd->c_cdb[0] = 0x03;
		rd->c_cdb[4] = UMASS_SENSE_LEN;
		rd->c_cdb_len = 6;
		rd->c_in = TRUE;
		rd->c_len = UMASS_SENSE_LEN;
		rd->c_buf = NULL;
		rd->c_timeout = UMASS_WRAP_TIMEOUT;
		rd->c_done = sense_done;
		cmd_start(rd);
		return;
	}
	rd->cur = NULL;
	if (rd->c_buf != NULL) {
		io->data_buf = rd->c_buf;
		rd->c_buf = NULL;
	}
	switch (r) {
	case R_OK:
		/* all of READ CAPACITY(10), as after the INQUIRY */
		if (rd->c_cdb[0] == 0x25 && rd->c_len == 8 &&
		    rd->c_actual == 8 && rd->c_residue != 0)
			rd->bad_residue = TRUE;
		/* 6.7.2: the device may pad short data.  The residue tells;
		 * one that claims there was none at all is not believed. */
		if (rd->c_in && !rd->bad_residue &&
		    rd->c_residue < rd->c_len &&
		    rd->c_actual > rd->c_len - rd->c_residue)
			rd->c_actual = rd->c_len - rd->c_residue;
		if (rd->c_in && io->data_buf != NULL &&
		    rd->c_actual < io->data_buf->buf_size) {
			/* underrun: the buffer says how much came */
			udi_buf_write(trim_done, UDI_GCB(io), NULL, 0,
				      io->data_buf, rd->c_actual,
				      io->data_buf->buf_size - rd->c_actual,
				      UDI_NULL_BUF_PATH);
		} else
			udi_scsi_io_ack(io);
		break;
	case R_GONE:
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK,
				NULL);
		break;
	case R_TIMEOUT:
		udi_scsi_io_nak(io, UDI_STAT_TIMEOUT, 0, UDI_OK, NULL);
		break;
	default:
		udi_scsi_io_nak(io, UDI_SCSI_STAT_DEVICE_PHASE_ERROR, 0,
				UDI_OK, NULL);
		break;
	}
	unbind_release(rd);
	next_request(rd);
}

static void
ctl_done(umass_rdata_t *rd, int r)
{
	udi_scsi_ctl_cb_t *c = rd->ctl;

	rd->ctl = NULL;
	udi_scsi_ctl_ack(c, r == R_GONE ? UDI_SCSI_STAT_NOT_PRESENT : UDI_OK);
	next_request(rd);
}

/* start the next queued request, if the engine is idle */
static void
next_request(umass_rdata_t *rd)
{
	udi_scsi_io_cb_t *io;
	umass_chan_t *ch;

	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	if (rd->stage != S_IDLE || rd->cur != NULL || rd->attach != A_DONE)
		return;
	if (rd->ctl != NULL) {
		/* LUN/target/bus reset: BOT has only reset recovery */
		rd->c_done = ctl_done;
		reset_recovery(rd, R_OK);
		return;
	}
	if (rd->q_len == 0)
		return;
	io = rd->queue[rd->q_head];
	rd->q_head = (rd->q_head + 1) % UMASS_QLEN;
	rd->q_len--;
	ch = UDI_GCB(io)->context;
	rd->cur = io;
	rd->c_lun = (udi_ubit8_t)ch->child_ID;
	rd->c_cdb_len = io->cdb_len > 16 ? 16 : io->cdb_len;
	udi_memset(rd->c_cdb, 0, sizeof rd->c_cdb);
	udi_memcpy(rd->c_cdb, io->cdb_ptr, rd->c_cdb_len);
	rd->c_in = (io->flags & UDI_SCSI_DATA_IN) != 0;
	rd->c_len = io->data_buf != NULL &&
		(io->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) ?
		(udi_ubit32_t)io->data_buf->buf_size : 0;
	rd->c_buf = io->data_buf;
	io->data_buf = NULL;
	rd->c_timeout = io->timeout ? io->timeout : UMASS_DEF_TIMEOUT;
	rd->c_done = io_done;
	cmd_start(rd);
}

/* ---- udi_scsi HD ops (child channels) ------------------------------------ */

static void
umass_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
umass_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		    udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		    udi_ubit16_t aen_buf_size)
{
	umass_chan_t *ch = UDI_GCB(cb)->context;
	umass_rdata_t *rd = ch->rd;

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	if (ch->child_ID >= UMASS_MAX_LUN || !rd->luns[ch->child_ID].present ||
	    rd->gone) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->luns[ch->child_ID].max_sense = max_sense_len;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/*
 * Unbind: the PD's queued requests on this LUN fail now; one in flight
 * finishes first (the unbind_ack waits for it), so the PD gets every
 * answer before its channel goes.
 */
static void
umass_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	umass_chan_t *ch = UDI_GCB(cb)->context;
	umass_rdata_t *rd = ch->rd;
	int i, n = rd->q_len;

	udi_debug_printf("umass: lun %d: SCSI unbind\n", (int)ch->child_ID);
	for (i = 0; i < n; i++) {
		udi_scsi_io_cb_t *io = rd->queue[rd->q_head];

		rd->q_head = (rd->q_head + 1) % UMASS_QLEN;
		rd->q_len--;
		if (((umass_chan_t *)UDI_GCB(io)->context)->child_ID ==
		    ch->child_ID)
			udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0,
					UDI_OK, NULL);
		else {
			rd->queue[(rd->q_head + rd->q_len) % UMASS_QLEN] = io;
			rd->q_len++;
		}
	}
	if (rd->cur != NULL && rd->unbind_wait == NULL &&
	    ((umass_chan_t *)UDI_GCB(rd->cur)->context)->child_ID ==
	    ch->child_ID) {
		rd->unbind_wait = cb;
		return;
	}
	udi_scsi_unbind_ack(cb);
}

/* `cur` just finished: an unbind waiting for it can go */
static void
unbind_release(umass_rdata_t *rd)
{
	udi_scsi_bind_cb_t *cb = rd->unbind_wait;

	if (cb == NULL)
		return;
	rd->unbind_wait = NULL;
	udi_scsi_unbind_ack(cb);
}

static void
umass_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	umass_chan_t *ch = UDI_GCB(cb)->context;
	umass_rdata_t *rd = ch->rd;

	if (rd->gone) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	/* the gate: before queueing, so nothing refused is ever sent */
	if (!cdb_allowed(cb->cdb_ptr, cb->cdb_len, cb->flags,
			 rd->luns[ch->child_ID].inq[0] & 0x1F, rd->writable)) {
		refuse(rd, cb, (udi_ubit8_t)ch->child_ID);
		return;
	}
	if (cb->cdb_len > 16 || rd->q_len == UMASS_QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK,
				NULL);
		return;
	}
	rd->queue[(rd->q_head + rd->q_len) % UMASS_QLEN] = cb;
	rd->q_len++;
	next_request(rd);
}

static void
umass_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	umass_chan_t *ch = UDI_GCB(cb)->context;
	umass_rdata_t *rd = ch->rd;

	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_LUN_RESET:
	case UDI_SCSI_CTL_TGT_RESET:
	case UDI_SCSI_CTL_BUS_RESET:
		if (rd->gone || rd->ctl != NULL) {
			udi_scsi_ctl_ack(cb, rd->gone ?
					 UDI_SCSI_STAT_NOT_PRESENT :
					 UDI_SCSI_CTL_STAT_FAILED);
			return;
		}
		rd->ctl = cb;
		next_request(rd);
		return;
	default:
		/* one command at a time, nothing queued at the device */
		udi_scsi_ctl_ack(cb, UDI_OK);
		return;
	}
}

static void
umass_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- attach: interface, GET MAX LUN, INQUIRY per LUN ---------------------- */

static void
inq_done(umass_rdata_t *rd, int r)
{
	umass_lun_t *l = &rd->luns[rd->attach_lun];
	udi_ubit32_t n = 0;

	if (rd->c_buf != NULL) {
		if (r == R_OK) {
			n = rd->c_actual;
			if (n > UMASS_INQ_LEN)
				n = UMASS_INQ_LEN;
			udi_buf_read(rd->c_buf, 0, n, l->inq);
		}
		udi_buf_free(rd->c_buf);
		rd->c_buf = NULL;
	}
	/* Some devices leave rubbish in the residue.  This one says that it
	 * has all 36 bytes, so there is nothing left over. */
	if (r == R_OK && n == UMASS_INQ_LEN && rd->c_residue != 0 &&
	    l->inq[4] >= UMASS_INQ_LEN - 5 && !rd->bad_residue) {
		rd->bad_residue = TRUE;
		udi_debug_printf("umass: data residue ignored\n");
	}
	/* peripheral qualifier 0 (or 1: may be connected later) */
	if (r == R_OK && n >= 5 && (l->inq[0] >> 5) <= 1 &&
	    (l->inq[0] & 0x1F) != 0x1F) {
		char v[9], p[17], rev[5];

		l->present = TRUE;
		udi_memcpy(v, l->inq + 8, 8);
		v[8] = 0;
		udi_memcpy(p, l->inq + 16, 16);
		p[16] = 0;
		udi_memcpy(rev, l->inq + 32, 4);
		rev[4] = 0;
		udi_debug_printf("umass: lun %d: type %d \"%s\" \"%s\" "
				 "\"%s\"%s\n", rd->attach_lun,
				 (int)(l->inq[0] & 0x1F), v, p, rev,
				 (l->inq[1] & 0x80) ? ", removable" : "");
	} else
		udi_debug_printf("umass: lun %d: no device (result %d)\n",
				 rd->attach_lun, r);
	if (r == R_GONE) {
		rd->attach_lun = rd->max_lun;
		rd->gone = TRUE;
	}
	rd->attach_lun++;
	attach_step(rd);
}

static void
attach_step(umass_rdata_t *rd)
{
	switch (rd->attach) {
	case A_MAXLUN:
	case A_INQ:
		rd->attach = A_INQ;
		if (rd->attach_lun <= rd->max_lun && !rd->gone) {
			udi_memset(rd->c_cdb, 0, sizeof rd->c_cdb);
			rd->c_cdb[0] = 0x12;		/* INQUIRY */
			rd->c_cdb[4] = UMASS_INQ_LEN;
			rd->c_cdb_len = 6;
			rd->c_lun = (udi_ubit8_t)rd->attach_lun;
			rd->c_in = TRUE;
			rd->c_len = UMASS_INQ_LEN;
			rd->c_buf = NULL;
			rd->c_timeout = UMASS_WRAP_TIMEOUT;
			rd->c_done = inq_done;
			cmd_start(rd);
			return;
		}
		rd->attach = A_DONE;
		udi_debug_printf("umass: %s, %d lun%s, %s\n",
				 rd->gone ? "device gone" : "ready",
				 rd->max_lun + 1, rd->max_lun ? "s" : "",
				 !rd->writable ? "read-only" :
#ifdef UMASS_ALLOW_WRITES
				 "WRITES ALLOWED (scratch build)"
#else
				 "WRITES ALLOWED (on the write allowlist)"
#endif
				 );
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->bound_cb = NULL;
		next_request(rd);
		return;
	default:
		return;
	}
}

static void
attach_fail(umass_rdata_t *rd, const char *why)
{
	udi_debug_printf("umass: attach failed: %s\n", why);
	rd->attach = A_NONE;
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
	rd->bound_cb = NULL;
	teardown_step(rd);
}

/* find our interface (alt 0) and its bulk endpoints in desc_buf */
static int
parse_desc(umass_rdata_t *rd, udi_buf_t *buf)
{
	udi_ubit8_t d[512];
	udi_size_t len = buf != NULL ? buf->buf_size : 0;
	udi_size_t o;
	int in_ours = 0;

	if (len > sizeof d)
		len = sizeof d;
	if (len < 18)
		return 0;
	udi_buf_read(buf, 0, len, d);
	rd->vidpid = ((udi_ubit32_t)(d[8] | (d[9] << 8)) << 16) |
		(udi_ubit32_t)(d[10] | (d[11] << 8));
	rd->writable = write_allowed(rd->vidpid);
	rd->ep_in = rd->ep_out = 0;
	for (o = 18; o + 2 <= len && d[o] >= 2 && o + d[o] <= len;
	     o += d[o]) {
		if (d[o + 1] == 4 && d[o] >= 9)		/* INTERFACE */
			in_ours = d[o + 2] == rd->intfc && d[o + 3] == 0;
		else if (in_ours && d[o + 1] == 5 && d[o] >= 7 &&
			 (d[o + 3] & 3) == UDI_USB_EP_BULK) {
			if (d[o + 2] & 0x80) {
				if (rd->ep_in == 0)
					rd->ep_in = d[o + 2];
			} else if (rd->ep_out == 0)
				rd->ep_out = d[o + 2];
		}
	}
	return rd->ep_in != 0 && rd->ep_out != 0;
}

/* ---- udi_usbdi client ops (parent channel) ------------------------------- */

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void
path_got(udi_cb_t *gcb, udi_buf_path_t path);

static void
alloc_step(umass_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UMASS_CB_DI_INTFC, rd->di_chan);
	else if (rd->xfer_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UMASS_CB_DI_XFER, rd->di_chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UMASS_CB_DI_PIPE, rd->di_chan);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->attach = A_BIND;
		rd->bind_cb->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(rd->bind_cb);
	}
}

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	umass_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->xfer_cb == NULL) {
		rd->xfer_cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		rd->xfer_cb->data_buf = NULL;
	} else
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	umass_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	alloc_step(rd, gcb);
}

static void
umass_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->di_chan = UDI_GCB(cb)->channel;
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_usbdi_bind_cb_t);
		alloc_step(rd, UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
umass_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;
	int ok;

	if (st != UDI_OK) {
		if (cb->desc_buf != NULL) {
			udi_buf_free(cb->desc_buf);
			cb->desc_buf = NULL;
		}
		attach_fail(rd, "usbdi bind");
		return;
	}
	rd->di_bound = TRUE;
	rd->intfc = cb->intfc_num;
	ok = parse_desc(rd, cb->desc_buf);
	if (cb->desc_buf != NULL) {
		udi_buf_free(cb->desc_buf);
		cb->desc_buf = NULL;
	}
	if (!ok) {
		attach_fail(rd, "no bulk-in/bulk-out pair");
		return;
	}
	udi_debug_printf("umass: %04x:%04x interface %d at address %d, bulk in 0x%02x "
			 "out 0x%02x\n", (int)(rd->vidpid >> 16),
			 (int)(rd->vidpid & 0xFFFF), (int)rd->intfc,
			 (int)cb->address,
			 (int)rd->ep_in, (int)rd->ep_out);
	rd->attach = A_OPEN;
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = 0;
	rd->intfc_cb->result = UDI_USB_OK;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
umass_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_cb = cb;
	rd->di_bound = FALSE;
	if (rd->teardown == T_UNBIND) {
		rd->teardown = T_DONE;
		teardown_step(rd);
	}
}

static void
umass_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->intfc_cb = cb;
	if (rd->teardown == T_CLOSE) {
		rd->opened = FALSE;
		rd->teardown = T_UNBIND;
		teardown_step(rd);
		return;
	}
	if (rd->attach != A_OPEN)
		return;
	if (cb->result != UDI_USB_OK) {
		if (cb->result == UDI_USB_NO_DEVICE)
			rd->gone = TRUE;
		attach_fail(rd, "interface open");
		return;
	}
	rd->opened = TRUE;
	rd->attach = A_MAXLUN;
	xfer_ctl(rd, 0xA1, 0xFE, 0, 1);		/* GET MAX LUN (3.2) */
}

static void
umass_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->xfer_cb = cb;
	if (rd->attach == A_MAXLUN && rd->stage == S_IDLE) {
		udi_ubit8_t m = 0;

		/* a STALL means a single LUN (3.2) */
		if (cb->result == UDI_USB_OK && cb->actual >= 1 &&
		    cb->data_buf != NULL)
			udi_buf_read(cb->data_buf, 0, 1, &m);
		take_buf_free(rd);
		rd->max_lun = (udi_ubit8_t)(m < UMASS_MAX_LUN ? m :
					    UMASS_MAX_LUN - 1);
		rd->attach_lun = 0;
		attach_step(rd);
		return;
	}
	engine_xfer_ack(rd);
}

static void
umass_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->pipe_cb = cb;
	engine_pipe_ack(rd);
}

static void
umass_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED) {
		udi_debug_printf("umass: device detached (stage %d)\n",
				 rd->stage);
		rd->gone = TRUE;
	}
	udi_usbdi_event_res(cb);
}

/* ---- teardown ------------------------------------------------------------- *
 *
 * UDI_DMGMT_UNBIND (our LUN children are unbound by then): let the command
 * in flight and any attach step finish, close the interface, unbind from
 * udi_usbdi, free everything we own, then ack.  A device that is gone
 * answers each step at once (UDI_USB_NO_DEVICE).
 */
static void
teardown_step(umass_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_scsi_io_cb_t *io;

	switch (rd->teardown) {
	case T_DRAIN:
		/* anything still queued (no children left: none) fails */
		while (rd->q_len > 0) {
			io = rd->queue[rd->q_head];
			rd->q_head = (rd->q_head + 1) % UMASS_QLEN;
			rd->q_len--;
			udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK,
					NULL);
		}
		if (rd->ctl != NULL && rd->stage == S_IDLE) {
			udi_scsi_ctl_cb_t *c = rd->ctl;

			rd->ctl = NULL;
			udi_scsi_ctl_ack(c, UDI_SCSI_STAT_NOT_PRESENT);
		}
		if (rd->stage != S_IDLE || rd->cur != NULL ||
		    rd->unbind_wait != NULL || rd->bound_cb != NULL ||
		    (rd->attach != A_DONE && rd->attach != A_NONE))
			return;		/* next_request / attach_fail call back */
		if (rd->opened) {
			rd->teardown = T_CLOSE;
			rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
			rd->intfc_cb->alt_setting = 0;
			rd->intfc_cb->result = UDI_USB_OK;
			udi_usbdi_intfc_req(rd->intfc_cb);
			return;
		}
		rd->teardown = T_UNBIND;
		/* FALLTHROUGH */
	case T_UNBIND:
		if (rd->di_bound) {
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = T_DONE;
		/* FALLTHROUGH */
	case T_DONE:
		if (rd->unbind_mgmt == NULL)
			return;
		if (rd->xfer_cb != NULL) {
			take_buf_free(rd);
			udi_cb_free(UDI_GCB(rd->xfer_cb));
			rd->xfer_cb = NULL;
		}
		if (rd->c_buf != NULL) {
			udi_buf_free(rd->c_buf);
			rd->c_buf = NULL;
		}
		if (rd->pipe_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->pipe_cb));
			rd->pipe_cb = NULL;
		}
		if (rd->intfc_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->intfc_cb));
			rd->intfc_cb = NULL;
		}
		if (rd->bind_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->bind_cb));
			rd->bind_cb = NULL;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- enumeration: one child per LUN -------------------------------------- */

static void
set_attr(udi_instance_attr_list_t *a, const char *name, udi_instance_attr_type_t t,
	 const void *v, udi_ubit8_t len)
{
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, v, len);
	a->attr_length = len;
	a->attr_type = t;
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* inquiry string field, trailing blanks dropped */
static void
attr_inq(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *f,
	 int n)
{
	char s[17];

	udi_memcpy(s, f, (udi_size_t)n);
	while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == 0))
		n--;
	s[n] = 0;
	set_attr(a, name, UDI_ATTR_STRING, s, (udi_ubit8_t)(n + 1));
}

static void
lun_attrs(umass_rdata_t *rd, int lun, udi_enumerate_cb_t *cb)
{
	umass_lun_t *l = &rd->luns[lun];
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t sl[8];
	char loc[4];

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", 0);
	udi_memset(sl, 0, sizeof sl);
	sl[1] = (udi_ubit8_t)lun;		/* SAM single-level LUN */
	set_attr(a++, "scsi_lun", UDI_ATTR_ARRAY8, sl, 8);
	attr32(a++, "scsi_dev_type", l->inq[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", l->inq[0] >> 5);
	attr_inq(a++, "scsi_vendor_id", l->inq + 8, 8);
	attr_inq(a++, "scsi_product_id", l->inq + 16, 16);
	attr_inq(a++, "scsi_product_rev", l->inq + 32, 4);
	attr_inq(a++, "identifier", l->inq + 16, 16);
	udi_snprintf(loc, sizeof loc, "%d", lun);
	set_attr(a++, "address_locator", UDI_ATTR_STRING, loc,
		 (udi_ubit8_t)(udi_strlen(loc) + 1));
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)lun;
}

static void
umass_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		for (i = rd->enum_pos; i < UMASS_MAX_LUN; i++)
			if (rd->luns[i].present && !rd->gone) {
				rd->enum_pos = i + 1;
				lun_attrs(rd, i, cb);
				udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
						  UMASS_OPS_SCSI);
				return;
			}
		rd->enum_pos = UMASS_MAX_LUN;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* LUNs do not come and go: park it */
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

/* ---- management ------------------------------------------------------------ */

static void
umass_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
umass_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	umass_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->teardown != T_RUN) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("umass: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->teardown = T_DRAIN;
	teardown_step(rd);
}

static void
umass_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t umass_mgmt_ops = {
	umass_usage_ind,
	umass_enumerate_req,
	umass_devmgmt_req,
	umass_final_cleanup_req
};

static udi_usbdi_client_ops_t umass_di_ops = {
	umass_di_channel_event_ind,
	umass_di_bind_ack,
	umass_di_unbind_ack,
	umass_di_intfc_ack,
	umass_di_xfer_ack,
	umass_di_pipe_ack,
	umass_di_event_ind
};

static udi_scsi_hd_ops_t umass_scsi_ops = {
	umass_scsi_channel_event_ind,
	umass_scsi_bind_req,
	umass_scsi_unbind_req,
	umass_scsi_io_req,
	umass_scsi_ctl_req,
	umass_scsi_event_res
};

static udi_ubit8_t umass_flags[8] = { 0 };

static udi_primary_init_t umass_primary_init = {
	&umass_mgmt_ops,
	umass_flags,
	0,			/* mgmt scratch */
	UMASS_N_ATTR,		/* enumeration attr list length */
	sizeof (umass_rdata_t),
	0,
	0
};

static udi_ops_init_t umass_ops_init_list[] = {
	{ UMASS_OPS_DI, UMASS_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&umass_di_ops, umass_flags },
	{ UMASS_OPS_SCSI, UMASS_META_SCSI, UDI_SCSI_HD_OPS_NUM,
	  sizeof (umass_chan_t),
	  (udi_ops_vector_t *)&umass_scsi_ops, umass_flags },
	{ 0 }
};

static udi_cb_init_t umass_cb_init_list[] = {
	{ UMASS_CB_DI_BIND, UMASS_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ UMASS_CB_DI_INTFC, UMASS_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0,
	  NULL },
	{ UMASS_CB_DI_XFER, UMASS_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ UMASS_CB_DI_PIPE, UMASS_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&umass_primary_init,
	NULL,
	umass_ops_init_list,
	umass_cb_init_list,
	NULL,
	NULL
};
