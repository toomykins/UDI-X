/*
 * drivers/udi_nvme/nvme_scsi.c -- udi_nvme's front end: each namespace is
 * a udi_scsi direct-access device (one target, LUN 0, per namespace;
 * udi_nvme is the HD), and the SCSI commands OS block clients send are
 * translated to NVMe, after the NVM Express SCSI Translation Reference
 * (1.5):
 *
 *   TEST UNIT READY          GOOD, or NOT READY while the controller resets
 *   REQUEST SENSE            NO SENSE (sense goes with the failing command)
 *   INQUIRY                  standard data from Identify (vendor "NVMe",
 *                            product = model number, revision = firmware);
 *                            VPD 00, 80 (serial), 83 (NGUID/EUI-64 and a
 *                            T10 vendor designator), B0 (block limits),
 *                            B1 (non-rotating), B2 (provisioning, with DSM)
 *   READ CAPACITY (10)/(16)  Identify Namespace (NSZE, LBA format, LBPME
 *                            with DSM, LBPRZ from DLFEAT)
 *   READ/WRITE (6/10/12/16)  NVM Read / Write (FUA kept), split at MDTS
 *   SYNCHRONIZE CACHE 10/16  Flush (GOOD at once without a write cache)
 *   MODE SENSE (6)/(10)      caching (WCE = VWC) and control pages, one
 *                            block descriptor (long with LLBAA), WP when
 *                            read-only; changeable values all zero, saved
 *                            values not supported
 *   UNMAP                    Dataset Management, deallocate (<= 256 ranges)
 *   START STOP UNIT, PREVENT ALLOW MEDIUM REMOVAL   GOOD, nothing done
 *   REPORT LUNS              LUN 0
 * Anything else: CHECK CONDITION, ILLEGAL REQUEST, INVALID COMMAND
 * OPERATION CODE.  NVMe status codes map to sense data as in the
 * reference (table in nvme_sense below).
 *
 * Read-only (see nvme.c): WRITE and UNMAP get DATA PROTECT / WRITE
 * PROTECTED (07/27/00) before anything reaches the controller, and MODE
 * SENSE reports WP.
 *
 * This file is the only one that knows SCSI.  A udi_x_blk front end
 * would replace it, using the same core interface (nvme.h).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#include "nvme.h"

#define SENSE_LEN	18

/* sense keys */
#define SK_NO_SENSE	0x0
#define SK_NOT_READY	0x2
#define SK_MEDIUM	0x3
#define SK_HARDWARE	0x4
#define SK_ILLEGAL	0x5
#define SK_DATA_PROTECT	0x7
#define SK_ABORTED	0xB
#define SK_MISCOMPARE	0xE

#define ST_CHECK	0x02
#define ST_RESERVATION	0x18

/* ---- byte helpers (SCSI is big-endian) ------------------------------------- */

static udi_ubit32_t
be16(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 8) | p[1];
}

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 24) | ((udi_ubit32_t)p[1] << 16) |
	       ((udi_ubit32_t)p[2] << 8) | p[3];
}

static void
put_be16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 8);
	p[1] = (udi_ubit8_t)v;
}

static void
put_be32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 24);
	p[1] = (udi_ubit8_t)(v >> 16);
	p[2] = (udi_ubit8_t)(v >> 8);
	p[3] = (udi_ubit8_t)v;
}

/* space-padded copy of s into n bytes */
static void
pad(udi_ubit8_t *d, const char *s, int n)
{
	int i;

	for (i = 0; i < n; i++)
		d[i] = (udi_ubit8_t)(*s ? *s++ : ' ');
}

static const char hexd[] = "0123456789ABCDEF";

static int
hex32(char *d, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 8; i++)
		d[i] = hexd[(v >> (28 - 4 * i)) & 0xF];
	return 8;
}

static int
all_zero(const udi_ubit8_t *p, int n)
{
	while (n-- > 0)
		if (*p++ != 0)
			return 0;
	return 1;
}

/* ---- completing a SCSI request --------------------------------------------- */

static nvme_req_t *
fe_req_of(nvme_rdata_t *rd, udi_scsi_io_cb_t *io)
{
	int i;

	for (i = 0; i < NVME_NREQ; i++)
		if (rd->req[i].state == R_FE && rd->req[i].io == io)
			return &rd->req[i];
	return NULL;
}

static nvme_rdata_t *
rd_of(udi_cb_t *gcb)
{
	return ((nvme_chan_t *)gcb->context)->rd;
}

static void
fe_ack(nvme_rdata_t *rd, nvme_req_t *r)
{
	udi_scsi_io_cb_t *io = r->io;

	nvme_req_put(rd, r);
	udi_scsi_io_ack(io);
}

static void
fe_nak(nvme_rdata_t *rd, nvme_req_t *r, udi_status_t st)
{
	udi_scsi_io_cb_t *io = r->io;

	nvme_req_put(rd, r);
	udi_scsi_io_nak(io, st, 0, UDI_OK, NULL);
}

static void
check_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	nvme_rdata_t *rd = rd_of(gcb);
	nvme_req_t *r = fe_req_of(rd, io);

	nvme_req_put(rd, r);
	udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, ST_CHECK, UDI_OK,
			buf);
}

/* CHECK CONDITION with fixed-format sense key/asc/ascq */
static void
fe_check(nvme_rdata_t *rd, nvme_req_t *r, udi_ubit8_t key, udi_ubit8_t asc,
	 udi_ubit8_t ascq)
{
	udi_ubit8_t *s = nvme_req_resp(rd, r);
	udi_ubit16_t n = rd->ns[r->ns].max_sense;

	udi_memset(s, 0, SENSE_LEN);
	s[0] = 0x70;			/* current, fixed format */
	s[2] = key;
	s[7] = SENSE_LEN - 8;
	s[12] = asc;
	s[13] = ascq;
	if (n == 0 || n > SENSE_LEN)
		n = SENSE_LEN;
	udi_buf_write(check_done, UDI_GCB(r->io), s, n, NULL, 0, 0,
		      rd->buf_path);
}

static void
data_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	nvme_rdata_t *rd = rd_of(gcb);

	io->data_buf = buf;
	fe_ack(rd, fe_req_of(rd, io));
}

/*
 * GOOD with n bytes of the response buffer as the data (at most alloc
 * bytes); the data buffer is left holding exactly what was sent.
 */
static void
fe_data(nvme_rdata_t *rd, nvme_req_t *r, udi_ubit32_t n, udi_ubit32_t alloc)
{
	udi_scsi_io_cb_t *io = r->io;

	if (n > alloc)
		n = alloc;
	if (!(io->flags & UDI_SCSI_DATA_IN) || (io->data_buf == NULL &&
						 n == 0)) {
		fe_ack(rd, r);
		return;
	}
	if (io->data_buf == NULL)
		udi_buf_write(data_done, UDI_GCB(io), nvme_req_resp(rd, r), n,
			      NULL, 0, 0, rd->buf_path);
	else
		udi_buf_write(data_done, UDI_GCB(io), nvme_req_resp(rd, r), n,
			      io->data_buf, 0, io->data_buf->buf_size,
			      UDI_NULL_BUF_PATH);
}

/* ---- NVMe status -> SCSI ------------------------------------------------- */

static void
nvme_sense(nvme_status_t st, udi_ubit8_t *k, udi_ubit8_t *asc,
	   udi_ubit8_t *ascq)
{
	udi_ubit8_t sct = (udi_ubit8_t)(st >> 8), sc = (udi_ubit8_t)st;

	*k = SK_HARDWARE;
	*asc = 0x44;			/* INTERNAL TARGET FAILURE */
	*ascq = 0;
	switch (sct) {
	case NVME_SCT_GENERIC:
		switch (sc) {
		case NVME_SC_INVALID_OPCODE:
			*k = SK_ILLEGAL; *asc = 0x20; return;
		case NVME_SC_INVALID_FIELD:
			*k = SK_ILLEGAL; *asc = 0x24; return;
		case NVME_SC_DATA_XFER:
			*k = SK_MEDIUM; *asc = 0x00; return;
		case NVME_SC_POWER_LOSS:
			*k = SK_ABORTED; *asc = 0x0B; *ascq = 0x08; return;
		case NVME_SC_CID_CONFLICT:
		case NVME_SC_ABORT_REQ:
		case NVME_SC_ABORT_SQ_DEL:
			*k = SK_ABORTED; *asc = 0x00; return;
		case NVME_SC_INVALID_NS:
			*k = SK_ILLEGAL; *asc = 0x25; return;
		case NVME_SC_SEQ_ERROR:
			*k = SK_ILLEGAL; *asc = 0x2C; return;
		case NVME_SC_LBA_RANGE:
			*k = SK_ILLEGAL; *asc = 0x21; return;
		case NVME_SC_CAP_EXCEEDED:
			*k = SK_MEDIUM; *asc = 0x00; return;
		case NVME_SC_NS_NOT_READY:
			*k = SK_NOT_READY; *asc = 0x04; return;
		case NVME_SC_FORMAT:
			*k = SK_NOT_READY; *asc = 0x04; *ascq = 0x04; return;
		default:
			return;
		}
	case NVME_SCT_CMD:
		if (sc == 0x82) {	/* write to a read-only range */
			*k = SK_DATA_PROTECT; *asc = 0x27; return;
		}
		*k = SK_ILLEGAL; *asc = 0x24;
		return;
	case NVME_SCT_MEDIA:
		switch (sc) {
		case NVME_SC_WRITE_FAULT:
			*k = SK_MEDIUM; *asc = 0x03; return;
		case NVME_SC_READ_ERROR:
		case NVME_SC_DEALLOCATED:
			*k = SK_MEDIUM; *asc = 0x11; return;
		case NVME_SC_GUARD:
			*k = SK_ABORTED; *asc = 0x10; *ascq = 0x01; return;
		case NVME_SC_APPTAG:
			*k = SK_ABORTED; *asc = 0x10; *ascq = 0x02; return;
		case NVME_SC_REFTAG:
			*k = SK_ABORTED; *asc = 0x10; *ascq = 0x03; return;
		case NVME_SC_COMPARE:
			*k = SK_MISCOMPARE; *asc = 0x1D; return;
		case NVME_SC_ACCESS_DENIED:
			*k = SK_DATA_PROTECT; *asc = 0x20; *ascq = 0x02;
			return;
		default:
			*k = SK_MEDIUM; *asc = 0x00;
			return;
		}
	case NVME_SCT_PATH:
		*k = SK_ABORTED; *asc = 0x00;
		return;
	default:
		return;
	}
}

static void
trim_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);

	io->data_buf = buf;
	fe_ack(rd_of(gcb), fe_req_of(rd_of(gcb), io));
}

/* the core finished r */
static void
io_done(nvme_rdata_t *rd, nvme_req_t *r, nvme_status_t st)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_ubit8_t k, asc, ascq;

	if (st == NVME_ST_OK) {
		if (r->dir == NVME_DIR_IN && io->data_buf != NULL &&
		    io->data_buf->buf_size > r->fe_len) {
			udi_buf_write(trim_done, UDI_GCB(io), NULL, 0,
				      io->data_buf, r->fe_len,
				      io->data_buf->buf_size - r->fe_len,
				      UDI_NULL_BUF_PATH);
			return;
		}
		fe_ack(rd, r);
		return;
	}
	if (rd->n_refused < 16) {
		rd->n_refused++;
		udi_debug_printf("nvme: ns %u: opcode 0x%02x lba %u: status "
				 "0x%04x\n", (unsigned)rd->ns[r->ns].nsid,
				 (unsigned)io->cdb_ptr[0],
				 (unsigned)r->slba_lo, (unsigned)st);
	}
	switch (st) {
	case NVME_ST_GONE:
	case NVME_ST_ABORTED:
		fe_nak(rd, r, UDI_SCSI_STAT_NOT_PRESENT);
		return;
	case NVME_ST_TIMEOUT:
		fe_nak(rd, r, UDI_STAT_TIMEOUT);
		return;
	case NVME_ST_HW:
		fe_check(rd, r, SK_HARDWARE, 0x44, 0);
		return;
	case NVME_ST_BADBUF:
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	default:
		break;
	}
	if (st == ((NVME_SCT_GENERIC << 8) | NVME_SC_RESERVATION)) {
		nvme_req_put(rd, r);
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
				ST_RESERVATION, UDI_OK, NULL);
		return;
	}
	nvme_sense(st, &k, &asc, &ascq);
	fe_check(rd, r, k, asc, ascq);
}

/* ---- commands answered here ------------------------------------------------- */

static void
inquiry_std(nvme_rdata_t *rd, udi_ubit8_t *d)
{
	char p[17];
	int i;

	udi_memset(d, 0, 36);
	d[0] = 0x00;			/* connected, direct access */
	d[2] = 0x06;			/* SPC-4 */
	d[3] = 0x02;			/* response data format 2 */
	d[4] = 36 - 5;
	d[7] = 0x02;			/* CMDQUE */
	pad(d + 8, "NVMe", 8);
	for (i = 0; i < 16 && rd->mn[i]; i++)
		p[i] = rd->mn[i];
	p[i] = 0;
	pad(d + 16, p, 16);
	for (i = 0; i < 4 && rd->fr[i]; i++)
		p[i] = rd->fr[i];
	p[i] = 0;
	pad(d + 32, p, 4);
}

/* the unit serial number (VPD 80): NGUID, else EUI-64, else SN_NSID */
static int
serial(nvme_rdata_t *rd, nvme_ns_t *ns, char *s)
{
	int n = 0, i;

	if (!all_zero(ns->nguid, 16) || !all_zero(ns->eui64, 8)) {
		const udi_ubit8_t *id = all_zero(ns->nguid, 16) ? ns->eui64 :
			ns->nguid;
		int len = all_zero(ns->nguid, 16) ? 8 : 16;

		for (i = 0; i < len; i++) {
			if (i > 0 && (i & 1) == 0)
				s[n++] = '_';
			s[n++] = hexd[id[i] >> 4];
			s[n++] = hexd[id[i] & 0xF];
		}
		s[n++] = '.';
		return n;
	}
	for (i = 0; rd->sn[i]; i++)
		s[n++] = rd->sn[i];
	s[n++] = '_';
	n += hex32(s + n, ns->nsid);
	return n;
}

static int
vpd(nvme_rdata_t *rd, nvme_ns_t *ns, udi_ubit8_t page, udi_ubit8_t *d)
{
	int dsm = (rd->oncs & NVME_ONCS_DSM) != 0, n = 4, i;
	char s[48];

	udi_memset(d, 0, NVME_RESP_LEN);
	d[1] = page;
	switch (page) {
	case 0x00:
		d[n++] = 0x00;
		d[n++] = 0x80;
		d[n++] = 0x83;
		d[n++] = 0xB0;
		d[n++] = 0xB1;
		if (dsm)
			d[n++] = 0xB2;
		break;
	case 0x80:
		i = serial(rd, ns, s);
		udi_memcpy(d + 4, s, (udi_size_t)i);
		n += i;
		break;
	case 0x83:
		if (!all_zero(ns->nguid, 16)) {
			d[n] = 0x01;		/* binary */
			d[n + 1] = 0x02;	/* LU, EUI-64 based */
			d[n + 3] = 16;
			udi_memcpy(d + n + 4, ns->nguid, 16);
			n += 20;
		}
		if (!all_zero(ns->eui64, 8)) {
			d[n] = 0x01;
			d[n + 1] = 0x02;
			d[n + 3] = 8;
			udi_memcpy(d + n + 4, ns->eui64, 8);
			n += 12;
		}
		/* T10 vendor ID based: "NVMe" + SN + "_" + NSID */
		d[n] = 0x02;			/* ASCII */
		d[n + 1] = 0x01;		/* LU, T10 vendor ID */
		pad(d + n + 4, "NVMe", 8);
		for (i = 0; rd->sn[i]; i++)
			s[i] = rd->sn[i];
		s[i++] = '_';
		i += hex32(s + i, ns->nsid);
		udi_memcpy(d + n + 12, s, (udi_size_t)i);
		d[n + 3] = (udi_ubit8_t)(8 + i);
		n += 12 + i;
		break;
	case 0xB0:
		n = 0x40;
		/* MAXIMUM TRANSFER LENGTH: none (requests are split); the
		   optimal one is what goes in one NVMe command */
		put_be32(d + 12, ((udi_ubit32_t)rd->max_pages * NVME_PAGE) >>
			 ns->lba_shift);
		if (dsm) {
			put_be32(d + 20, 0xFFFFFFFFUL);	/* max unmap LBAs */
			put_be32(d + 24, NVME_DSM_MAX_RANGES);
			put_be32(d + 28, 1);		/* granularity */
		}
		break;
	case 0xB1:
		n = 0x40;
		put_be16(d + 4, 0x0001);		/* non-rotating */
		break;
	case 0xB2:
		if (!dsm)
			return -1;
		n = 8;
		d[5] = 0x80;				/* LBPU */
		if ((ns->dlfeat & 0x07) == NVME_DLFEAT_ZEROES)
			d[5] |= 0x04;			/* LBPRZ */
		d[6] = 0x02;				/* thin */
		break;
	default:
		return -1;
	}
	put_be16(d + 2, (udi_ubit32_t)n - 4);
	return n;
}

static void
do_inquiry(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c)
{
	udi_ubit8_t *d = nvme_req_resp(rd, r);
	udi_ubit32_t alloc = be16(c + 3);
	int n;

	if (c[1] & 0x01) {
		n = vpd(rd, &rd->ns[r->ns], c[2], d);
		if (n < 0) {
			fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
			return;
		}
		fe_data(rd, r, (udi_ubit32_t)n, alloc);
		return;
	}
	if (c[2] != 0) {
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	inquiry_std(rd, d);
	fe_data(rd, r, 36, alloc);
}

static void
do_capacity(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c, int sixteen)
{
	nvme_ns_t *ns = &rd->ns[r->ns];
	udi_ubit8_t *d = nvme_req_resp(rd, r);
	udi_ubit32_t last_lo = ns->blocks_lo - 1, last_hi = ns->blocks_hi -
		(ns->blocks_lo == 0);

	if (!sixteen) {
		put_be32(d, last_hi != 0 ? 0xFFFFFFFFUL : last_lo);
		put_be32(d + 4, 1UL << ns->lba_shift);
		fe_data(rd, r, 8, 8);
		return;
	}
	udi_memset(d, 0, 32);
	put_be32(d, last_hi);
	put_be32(d + 4, last_lo);
	put_be32(d + 8, 1UL << ns->lba_shift);
	if (rd->oncs & NVME_ONCS_DSM) {
		d[14] = 0x80;			/* LBPME */
		if ((ns->dlfeat & 0x07) == NVME_DLFEAT_ZEROES)
			d[14] |= 0x40;		/* LBPRZ */
	}
	fe_data(rd, r, 32, be32(c + 10));
}

/* mode pages into d; length or -1 (bad page) */
static int
mode_pages(nvme_rdata_t *rd, udi_ubit8_t pc, udi_ubit8_t page,
	   udi_ubit8_t sub, udi_ubit8_t *d)
{
	int n = 0, all = page == 0x3F;

	if (sub != 0 && !(all && sub == 0xFF))
		return -1;
	if (page != 0x08 && page != 0x0A && !all)
		return -1;
	if (page == 0x08 || all) {
		udi_memset(d + n, 0, 20);
		d[n] = 0x08;
		d[n + 1] = 0x12;
		if (pc != 1 && rd->vwc)
			d[n + 2] = 0x04;	/* WCE */
		n += 20;
	}
	if (page == 0x0A || all) {
		udi_memset(d + n, 0, 12);
		d[n] = 0x0A;
		d[n + 1] = 0x0A;
		if (pc != 1)
			d[n + 3] = 0x10;	/* unrestricted reordering */
		n += 12;
	}
	return n;
}

static void
do_mode_sense(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c, int ten)
{
	nvme_ns_t *ns = &rd->ns[r->ns];
	udi_ubit8_t *d = nvme_req_resp(rd, r);
	int dbd = (c[1] & 0x08) != 0, llba = ten && (c[1] & 0x10) != 0;
	udi_ubit8_t pc = (udi_ubit8_t)(c[2] >> 6);
	int hl = ten ? 8 : 4, bl = dbd ? 0 : llba ? 16 : 8, n;
	udi_ubit32_t alloc = ten ? be16(c + 7) : c[4];

	if (pc == 3) {
		fe_check(rd, r, SK_ILLEGAL, 0x39, 0);	/* no saving */
		return;
	}
	udi_memset(d, 0, (udi_size_t)(hl + bl));
	n = mode_pages(rd, pc, (udi_ubit8_t)(c[2] & 0x3F), c[3], d + hl + bl);
	if (n < 0) {
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	n += hl + bl;
	if (ten) {
		put_be16(d, (udi_ubit32_t)n - 2);
		d[3] = rd->writable ? 0x10 : 0x90;	/* (WP), DPOFUA */
		d[4] = (udi_ubit8_t)(llba ? 1 : 0);
		put_be16(d + 6, (udi_ubit32_t)bl);
	} else {
		d[0] = (udi_ubit8_t)(n - 1);
		d[2] = rd->writable ? 0x10 : 0x90;
		d[3] = (udi_ubit8_t)bl;
	}
	if (bl == 8) {
		put_be32(d + hl, ns->blocks_hi ? 0xFFFFFFFFUL : ns->blocks_lo);
		put_be32(d + hl + 4, 1UL << ns->lba_shift);	/* density 0 */
	} else if (bl == 16) {
		put_be32(d + hl, ns->blocks_hi);
		put_be32(d + hl + 4, ns->blocks_lo);
		put_be32(d + hl + 12, 1UL << ns->lba_shift);
	}
	fe_data(rd, r, (udi_ubit32_t)n, alloc);
}

static void
do_request_sense(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c)
{
	udi_ubit8_t *d = nvme_req_resp(rd, r);

	udi_memset(d, 0, SENSE_LEN);
	if (c[1] & 0x01) {		/* descriptor format */
		d[0] = 0x72;
		fe_data(rd, r, 8, c[4]);
		return;
	}
	d[0] = 0x70;
	d[7] = SENSE_LEN - 8;
	fe_data(rd, r, SENSE_LEN, c[4]);
}

static void
do_report_luns(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c)
{
	udi_ubit8_t *d = nvme_req_resp(rd, r);

	udi_memset(d, 0, 16);
	put_be32(d, 8);			/* one LUN: 0 */
	fe_data(rd, r, 16, be32(c + 6));
}

/* ---- commands that go to the controller -------------------------------------- */

/* lba + n within the namespace (64-bit as hi:lo) */
static int
range_ok(nvme_ns_t *ns, udi_ubit32_t hi, udi_ubit32_t lo, udi_ubit32_t n)
{
	udi_ubit32_t end_lo = lo + n, end_hi = hi + (end_lo < lo);

	if (end_hi < hi)
		return 0;
	return end_hi < ns->blocks_hi ||
	       (end_hi == ns->blocks_hi && end_lo <= ns->blocks_lo);
}

static int
refuse_write(nvme_rdata_t *rd, nvme_req_t *r)
{
	if (rd->writable)
		return 0;
	if (rd->n_refused < 16) {
		rd->n_refused++;
		udi_debug_printf("nvme: ns %u: opcode 0x%02x refused: "
				 "read-only\n",
				 (unsigned)rd->ns[r->ns].nsid,
				 (unsigned)r->io->cdb_ptr[0]);
	}
	fe_check(rd, r, SK_DATA_PROTECT, 0x27, 0);
	return 1;
}

static void
do_rw(nvme_rdata_t *rd, nvme_req_t *r, int write, udi_ubit32_t hi,
      udi_ubit32_t lo, udi_ubit32_t n, int fua)
{
	nvme_ns_t *ns = &rd->ns[r->ns];
	udi_scsi_io_cb_t *io = r->io;
	udi_ubit32_t bytes;

	if (write && refuse_write(rd, r))
		return;
	if (!range_ok(ns, hi, lo, n)) {
		fe_check(rd, r, SK_ILLEGAL, 0x21, 0);
		return;
	}
	if (n == 0) {
		fe_ack(rd, r);
		return;
	}
	if (n > (0xFFFFFFFFUL >> ns->lba_shift)) {
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	bytes = n << ns->lba_shift;
	if (io->data_buf == NULL || io->data_buf->buf_size < bytes ||
	    !(io->flags & (write ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN))) {
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	r->opc = (udi_ubit8_t)(write ? NVME_CMD_WRITE : NVME_CMD_READ);
	r->dir = (udi_ubit8_t)(write ? NVME_DIR_OUT : NVME_DIR_IN);
	r->slba_lo = lo;
	r->slba_hi = hi;
	r->nlb_left = n;
	r->rw_flags = fua ? NVME_RW_FUA : 0;
	r->buf_off = 0;
	r->fe_len = bytes;
	r->timeout_ms = io->timeout;
	r->done = io_done;
	nvme_req_io(rd, r);
}

static void
do_sync(nvme_rdata_t *rd, nvme_req_t *r)
{
	if (!rd->vwc) {
		fe_ack(rd, r);		/* nothing volatile to write back */
		return;
	}
	r->opc = NVME_CMD_FLUSH;
	r->dir = NVME_DIR_NONE;
	r->timeout_ms = r->io->timeout;
	r->done = io_done;
	nvme_req_io(rd, r);
}

/* UNMAP block descriptor i of the parameter list */
static void
unmap_desc(udi_scsi_io_cb_t *io, udi_ubit32_t i, udi_ubit32_t *hi,
	   udi_ubit32_t *lo, udi_ubit32_t *n)
{
	udi_ubit8_t b[16];

	udi_buf_read(io->data_buf, 8 + 16 * i, 16, b);
	*hi = be32(b);
	*lo = be32(b + 4);
	*n = be32(b + 8);
}

/* the DSM range list: every descriptor with blocks in it */
static void
unmap_fill(nvme_rdata_t *rd, nvme_req_t *r, udi_ubit8_t *va)
{
	udi_ubit32_t i, hi, lo, n, k = 0;

	(void)rd;
	for (i = 0; i < r->fe_len; i++) {
		unmap_desc(r->io, i, &hi, &lo, &n);
		if (n == 0)
			continue;
		nvme_put32(va + 16 * k, 0);		/* attributes */
		nvme_put32(va + 16 * k + 4, n);
		nvme_put32(va + 16 * k + 8, lo);
		nvme_put32(va + 16 * k + 12, hi);
		k++;
	}
}

static void
do_unmap(nvme_rdata_t *rd, nvme_req_t *r, const udi_ubit8_t *c)
{
	udi_scsi_io_cb_t *io = r->io;
	nvme_ns_t *ns = &rd->ns[r->ns];
	udi_ubit32_t plen = be16(c + 7), dlen, nd, i, hi, lo, n, nr = 0;
	udi_ubit8_t h[8];

	if (!(rd->oncs & NVME_ONCS_DSM)) {
		fe_check(rd, r, SK_ILLEGAL, 0x20, 0);
		return;
	}
	if (refuse_write(rd, r))
		return;
	if (c[1] & 0x01) {		/* ANCHOR */
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	if (plen == 0) {
		fe_ack(rd, r);
		return;
	}
	if (plen < 8 || io->data_buf == NULL || io->data_buf->buf_size < plen) {
		fe_check(rd, r, SK_ILLEGAL, 0x26, 0);	/* parameter list */
		return;
	}
	udi_buf_read(io->data_buf, 0, 8, h);
	dlen = be16(h + 2);
	if (dlen > plen - 8)
		dlen = plen - 8;
	nd = dlen / 16;
	for (i = 0; i < nd; i++) {
		unmap_desc(io, i, &hi, &lo, &n);
		if (n == 0)
			continue;
		if (!range_ok(ns, hi, lo, n)) {
			fe_check(rd, r, SK_ILLEGAL, 0x21, 0);
			return;
		}
		nr++;
	}
	if (nr == 0) {
		fe_ack(rd, r);
		return;
	}
	if (nr > NVME_DSM_MAX_RANGES) {
		fe_check(rd, r, SK_ILLEGAL, 0x26, 0);
		return;
	}
	r->opc = NVME_CMD_DSM;
	r->dir = NVME_DIR_OUT;
	r->cdw10 = nr - 1;
	r->cdw11 = NVME_DSM_AD;
	r->fe_len = nd;			/* descriptors, for unmap_fill */
	r->out_bytes = nr * NVME_DSM_RANGE_SIZE;
	r->fill = unmap_fill;
	r->timeout_ms = io->timeout;
	r->done = io_done;
	nvme_req_io(rd, r);
}

/* ---- dispatch ----------------------------------------------------------------- */

static void
dispatch(nvme_rdata_t *rd, nvme_req_t *r)
{
	const udi_ubit8_t *c = r->io->cdb_ptr;
	udi_ubit32_t lo;

	if (r->io->cdb_len < 6 || r->io->cdb_len > 16) {
		fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
		return;
	}
	if (rd->cstate == C_DEAD) {
		if (rd->gone)
			fe_nak(rd, r, UDI_SCSI_STAT_NOT_PRESENT);
		else
			fe_check(rd, r, SK_HARDWARE, 0x44, 0);
		return;
	}
	switch (c[0]) {
	case 0x00:			/* TEST UNIT READY */
		if (rd->cstate == C_RESET)
			fe_check(rd, r, SK_NOT_READY, 0x04, 0x01);
		else
			fe_ack(rd, r);
		return;
	case 0x03:			/* REQUEST SENSE */
		do_request_sense(rd, r, c);
		return;
	case 0x12:			/* INQUIRY */
		do_inquiry(rd, r, c);
		return;
	case 0x25:			/* READ CAPACITY(10) */
		do_capacity(rd, r, c, 0);
		return;
	case 0x9E:			/* SERVICE ACTION IN(16) */
		if ((c[1] & 0x1F) != 0x10) {
			fe_check(rd, r, SK_ILLEGAL, 0x24, 0);
			return;
		}
		do_capacity(rd, r, c, 1);
		return;
	case 0x1A:			/* MODE SENSE(6) */
		do_mode_sense(rd, r, c, 0);
		return;
	case 0x5A:			/* MODE SENSE(10) */
		if (r->io->cdb_len < 10)
			break;
		do_mode_sense(rd, r, c, 1);
		return;
	case 0x08:			/* READ(6) */
	case 0x0A:			/* WRITE(6) */
		lo = ((udi_ubit32_t)(c[1] & 0x1F) << 16) | be16(c + 2);
		do_rw(rd, r, c[0] == 0x0A, 0, lo, c[4] ? c[4] : 256, 0);
		return;
	case 0x28:			/* READ(10) */
	case 0x2A:			/* WRITE(10) */
		if (r->io->cdb_len < 10)
			break;
		do_rw(rd, r, c[0] == 0x2A, 0, be32(c + 2), be16(c + 7),
		      (c[1] & 0x08) != 0);
		return;
	case 0xA8:			/* READ(12) */
	case 0xAA:			/* WRITE(12) */
		if (r->io->cdb_len < 12)
			break;
		do_rw(rd, r, c[0] == 0xAA, 0, be32(c + 2), be32(c + 6),
		      (c[1] & 0x08) != 0);
		return;
	case 0x88:			/* READ(16) */
	case 0x8A:			/* WRITE(16) */
		if (r->io->cdb_len < 16)
			break;
		do_rw(rd, r, c[0] == 0x8A, be32(c + 2), be32(c + 6),
		      be32(c + 10), (c[1] & 0x08) != 0);
		return;
	case 0x35:			/* SYNCHRONIZE CACHE(10) */
	case 0x91:			/* SYNCHRONIZE CACHE(16) */
		do_sync(rd, r);
		return;
	case 0x42:			/* UNMAP */
		if (r->io->cdb_len < 10)
			break;
		do_unmap(rd, r, c);
		return;
	case 0x1B:			/* START STOP UNIT */
	case 0x1E:			/* PREVENT ALLOW MEDIUM REMOVAL */
		fe_ack(rd, r);
		return;
	case 0xA0:			/* REPORT LUNS */
		if (r->io->cdb_len < 12)
			break;
		do_report_luns(rd, r, c);
		return;
	default:
		break;
	}
	fe_check(rd, r, SK_ILLEGAL, 0x20, 0);	/* invalid opcode */
}

/* ---- udi_scsi HD ops ---------------------------------------------------------- */

static void
fe_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
fe_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
	    udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
	    udi_ubit16_t aen_buf_size)
{
	nvme_chan_t *ch = UDI_GCB(cb)->context;
	nvme_rdata_t *rd = ch->rd;

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	if (ch->child_ID >= rd->nns || rd->unbind_mgmt != NULL) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->ns[ch->child_ID].bound = TRUE;
	rd->ns[ch->child_ID].max_sense = max_sense_len;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* fail every waiting operation of namespace ns (all: -1) */
static void
waitq_fail(nvme_rdata_t *rd, int ns)
{
	udi_scsi_io_cb_t *io;
	int i, n = rd->wq_n;

	for (i = 0; i < n; i++) {
		io = rd->waitq[rd->wq_head];
		rd->wq_head = (udi_ubit8_t)((rd->wq_head + 1) % NVME_WAITQ);
		rd->wq_n--;
		if (ns < 0 ||
		    ((nvme_chan_t *)UDI_GCB(io)->context)->child_ID ==
		    (udi_ubit32_t)ns)
			udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0,
					UDI_OK, NULL);
		else {
			rd->waitq[(rd->wq_head + rd->wq_n) % NVME_WAITQ] = io;
			rd->wq_n++;
		}
	}
}

static void
fe_unbind_req(udi_scsi_bind_cb_t *cb)
{
	nvme_chan_t *ch = UDI_GCB(cb)->context;
	nvme_rdata_t *rd = ch->rd;
	nvme_ns_t *ns = &rd->ns[ch->child_ID];

	ns->bound = FALSE;
	waitq_fail(rd, (int)ch->child_ID);
	if (ns->active > 0) {
		ns->unbind_cb = cb;	/* nvme_fe_ns_quiet acks */
		return;
	}
	udi_scsi_unbind_ack(cb);
}

void
nvme_fe_ns_quiet(nvme_rdata_t *rd, int ns)
{
	udi_scsi_bind_cb_t *cb = rd->ns[ns].unbind_cb;

	rd->ns[ns].unbind_cb = NULL;
	if (cb != NULL)
		udi_scsi_unbind_ack(cb);
}

void
nvme_fe_flush_waiting(nvme_rdata_t *rd)
{
	waitq_fail(rd, -1);
}

static void
fe_io_req(udi_scsi_io_cb_t *io)
{
	nvme_chan_t *ch = UDI_GCB(io)->context;
	nvme_rdata_t *rd = ch->rd;
	nvme_req_t *r;

	if (ch->child_ID >= rd->nns || !rd->ns[ch->child_ID].bound ||
	    rd->unbind_mgmt != NULL || (rd->cstate == C_DEAD && rd->gone)) {
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	if (rd->wq_n == 0) {
		r = nvme_req_get(rd, io, (int)ch->child_ID);
		if (r != NULL) {
			dispatch(rd, r);
			return;
		}
	}
	if (rd->wq_n == NVME_WAITQ) {
		udi_scsi_io_nak(io, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK,
				NULL);
		return;
	}
	rd->waitq[(rd->wq_head + rd->wq_n) % NVME_WAITQ] = io;
	rd->wq_n++;
}

/* a request came free: start the waiting operations it allows */
void
nvme_fe_req_freed(nvme_rdata_t *rd)
{
	udi_scsi_io_cb_t *io;
	nvme_req_t *r;

	while (rd->wq_n > 0) {
		io = rd->waitq[rd->wq_head];
		r = nvme_req_get(rd, io, (int)((nvme_chan_t *)
					      UDI_GCB(io)->context)->child_ID);
		if (r == NULL)
			return;
		rd->wq_head = (udi_ubit8_t)((rd->wq_head + 1) % NVME_WAITQ);
		rd->wq_n--;
		dispatch(rd, r);
	}
}

static void
fe_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	/*
	 * Task management: every command completes or times out on its
	 * own (abort, then controller reset), so there is nothing to do.
	 */
	udi_scsi_ctl_ack(cb, UDI_OK);
}

static void
fe_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

udi_scsi_hd_ops_t nvme_fe_ops = {
	fe_channel_event_ind,
	fe_bind_req,
	fe_unbind_req,
	fe_io_req,
	fe_ctl_req,
	fe_event_res
};

/* ---- enumeration -------------------------------------------------------------- */

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s,
	 int n)
{
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, s, (udi_size_t)n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static int
str_n(const char *s, int max)
{
	int n = 0;

	while (n < max && s[n])
		n++;
	return n;
}

void
nvme_fe_enum_attrs(nvme_rdata_t *rd, int i, udi_enumerate_cb_t *cb)
{
	nvme_ns_t *ns = &rd->ns[i];
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[48];
	int n;

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", (udi_ubit32_t)i);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", 0);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", "NVMe", 4);
	attr_str(a++, "scsi_product_id", rd->mn, str_n(rd->mn, 16));
	attr_str(a++, "scsi_product_rev", rd->fr, str_n(rd->fr, 4));
	n = serial(rd, ns, s);
	attr_str(a++, "identifier", s, n);
	s[0] = 'n';
	n = 1 + hex32(s + 1, ns->nsid);
	attr_str(a++, "address_locator", s, n);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)i;
}
