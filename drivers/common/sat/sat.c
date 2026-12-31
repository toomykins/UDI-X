/*
 * drivers/common/sat/sat.c -- SCSI/ATA translation shared by the ATA host
 * adapter drivers.  See sat.h for the contract with a transport.
 *
 * Written from T10 SAT (SCSI/ATA Translation) for the mappings, SPC-3 /
 * SBC-2 for the CDB layouts, fixed-format sense data and the MODE SENSE
 * caching / control pages, and ATA/ATAPI-7 and ATA8-ACS for IDENTIFY and
 * the commands.  The code was moved here unchanged in behaviour from
 * drivers/udi_ata/ata.c (where it was written), and gained the NCQ
 * (FPDMA QUEUED) mapping for drivers/udi_ahci.  No code was copied from
 * any other driver.
 *
 * READ-ONLY gate: in a host that is not writable, every SCSI command not
 * on the allowlist (sat_cdb_allowed) and every command with an OUT data
 * phase is refused with CHECK CONDITION / DATA PROTECT / WRITE PROTECTED
 * (07/27/00) before anything reaches the device, and no ATA command that
 * writes the medium is ever built.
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_SCSI_VERSION
#define UDI_SCSI_VERSION	0x101
#endif
#include <udi.h>
#include <udi_scsi.h>
#include "sat.h"

/* ---- small helpers ------------------------------------------------------- */

static void
put_be16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 8);
	p[1] = (udi_ubit8_t)v;
}

void
sat_put_be32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 24);
	p[1] = (udi_ubit8_t)(v >> 16);
	p[2] = (udi_ubit8_t)(v >> 8);
	p[3] = (udi_ubit8_t)v;
}

udi_ubit32_t
sat_get_be32(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 24) | ((udi_ubit32_t)p[1] << 16) |
	       ((udi_ubit32_t)p[2] << 8) | p[3];
}

udi_ubit16_t
sat_id_word(const udi_ubit8_t *id, int w)
{
	return (udi_ubit16_t)(id[2 * w] | (id[2 * w + 1] << 8));
}

/* IDENTIFY string: words w..w+n/2-1, two characters per word, high first */
static void
id_string(const udi_ubit8_t *id, int w, int n, char *out)
{
	int i;

	for (i = 0; i < n; i += 2) {
		out[i] = (char)id[2 * (w + i / 2) + 1];
		out[i + 1] = (char)id[2 * (w + i / 2)];
	}
	out[n] = 0;
	for (i = 0; i < n; i++)
		if ((unsigned char)out[i] < 0x20 || (unsigned char)out[i] > 0x7E)
			out[i] = ' ';
	while (n > 0 && out[n - 1] == ' ')
		out[--n] = 0;
}

static udi_ubit32_t
clip_timeout(sat_host_t *h, udi_ubit32_t t)
{
	if (t == 0)
		t = h->def_timeout_ms;
	if (t > h->max_timeout_ms)
		t = h->max_timeout_ms;
	return t;
}

/* ---- read-only gate ------------------------------------------------------ */

/*
 * 1 if the command may go to the device.  Read-only: only commands known
 * not to change the medium, and never an OUT data phase -- the udi_umass
 * list, plus VERIFY (it reads), plus, for ATAPI devices, the MMC commands
 * that only read.  Anything else (WRITE*, WRITE AND VERIFY, WRITE SAME,
 * FORMAT UNIT, MODE SELECT, UNMAP, START STOP UNIT, ATA PASS-THROUGH,
 * vendor commands...) is refused.
 */
static int
cdb_allowed(const udi_ubit8_t *cdb, udi_ubit8_t len, udi_ubit16_t flags,
	    udi_boolean_t writable, udi_boolean_t atapi)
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
	case 0x2F:	/* VERIFY(10) */
	case 0x8F:	/* VERIFY(16) */
		return len >= 2 && !(cdb[1] & 0x02);	/* no BYTCHK data */
	case 0x9E:	/* SERVICE ACTION IN(16): READ CAPACITY(16) only */
		return len >= 2 && (cdb[1] & 0x1F) == 0x10;
	case 0x42:	/* READ SUB-CHANNEL */
	case 0x43:	/* READ TOC/PMA/ATIP */
	case 0x46:	/* GET CONFIGURATION */
	case 0x4A:	/* GET EVENT STATUS NOTIFICATION */
	case 0x51:	/* READ DISC INFORMATION */
	case 0x52:	/* READ TRACK INFORMATION */
	case 0xAC:	/* GET PERFORMANCE */
	case 0xB9:	/* READ CD MSF */
	case 0xBD:	/* MECHANISM STATUS */
	case 0xBE:	/* READ CD */
		return atapi;
	default:
		return 0;
	}
}

void
sat_build_sense(udi_ubit8_t *s, udi_ubit8_t key, udi_ubit8_t asc,
		udi_ubit8_t ascq, udi_boolean_t info_valid, udi_ubit32_t info)
{
	udi_memset(s, 0, SAT_SENSE_LEN);
	s[0] = (udi_ubit8_t)(0x70 | (info_valid ? 0x80 : 0));
	s[2] = key;
	sat_put_be32(s + 3, info_valid ? info : 0);
	s[7] = SAT_SENSE_LEN - 8;
	s[12] = asc;
	s[13] = ascq;
}

static void
gate_nak_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_nak(UDI_MCB(gcb, udi_scsi_io_cb_t),
			UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x02, UDI_OK, buf);
}

static void
gate_check(sat_host_t *h, sat_dev_t *d, udi_scsi_io_cb_t *io,
	   udi_ubit8_t key, udi_ubit8_t asc, udi_ubit8_t ascq)
{
	udi_ubit8_t s[SAT_SENSE_LEN];
	udi_ubit16_t n = d->max_sense;

	if (n == 0 || n > SAT_SENSE_LEN)
		n = SAT_SENSE_LEN;
	sat_build_sense(s, key, asc, ascq, FALSE, 0);
	udi_buf_write(gate_nak_done, UDI_GCB(io), s, n, NULL, 0, 0,
		      h->buf_path);
}

int
sat_gate(sat_host_t *h, sat_dev_t *d, udi_scsi_io_cb_t *io)
{
	if (io->cdb_len == 0 || io->cdb_len > 16 ||
	    (d->kind == SAT_K_ATAPI && io->cdb_len > 12)) {
		gate_check(h, d, io, 0x05, 0x20, 0x00);
		return 0;
	}
	if (!cdb_allowed(io->cdb_ptr, io->cdb_len, io->flags,
			 h->writable || d->wr_ok, d->kind == SAT_K_ATAPI)) {
		if (h->n_refused++ < 8)
			udi_debug_printf("%s: refused opcode 0x%02x: "
					 "read-only\n", h->name,
					 (int)io->cdb_ptr[0]);
		gate_check(h, d, io, 0x07, 0x27, 0x00);
		return 0;
	}
	return 1;
}

/* ---- SCSI completion ------------------------------------------------------- */

/* r's request has been answered: the transport may reuse r */
static void
io_over(sat_req_t *r)
{
	r->io = NULL;
	r->in_sense = FALSE;
	r->host->ops->over(r);
}

static void
nak_sense_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	sat_req_t *r = gcb->context;

	udi_scsi_io_nak(UDI_MCB(gcb, udi_scsi_io_cb_t),
			UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x02, UDI_OK, buf);
	io_over(r);
}

/* CHECK CONDITION with the fixed-format sense data s */
static void
nak_with_sense(sat_req_t *r, const udi_ubit8_t *s)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_ubit16_t n = r->dev->max_sense;

	if (n == 0 || n > SAT_SENSE_LEN)
		n = SAT_SENSE_LEN;
	UDI_GCB(io)->context = r;
	udi_buf_write(nak_sense_done, UDI_GCB(io), s, n, NULL, 0, 0,
		      r->host->buf_path);
}

void
sat_check(sat_req_t *r, udi_ubit8_t key, udi_ubit8_t asc, udi_ubit8_t ascq)
{
	udi_ubit8_t s[SAT_SENSE_LEN];

	sat_build_sense(s, key, asc, ascq, FALSE, 0);
	nak_with_sense(r, s);
}

/* nak without sense data (timeout, gone, ...) */
void
sat_fail(sat_req_t *r, udi_status_t st)
{
	udi_scsi_io_nak(r->io, st, 0, UDI_OK, NULL);
	io_over(r);
}

static void
ack_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	sat_req_t *r = gcb->context;
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);

	io->data_buf = buf;
	udi_scsi_io_ack(io);
	io_over(r);
}

/* GOOD; the data buffer is cut to `actual` bytes if it is longer */
static void
good(sat_req_t *r, udi_ubit32_t actual)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_buf_t *b = io->data_buf;

	if (b != NULL && actual < b->buf_size) {
		UDI_GCB(io)->context = r;
		udi_buf_write(ack_done, UDI_GCB(io), NULL, 0, b, actual,
			      b->buf_size - actual, UDI_NULL_BUF_PATH);
		return;
	}
	udi_scsi_io_ack(io);
	io_over(r);
}

/* GOOD with emulated data: the buffer's contents become d[0..n) */
static void
reply(sat_req_t *r, const udi_ubit8_t *d, udi_ubit32_t n, udi_ubit32_t alloc)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_buf_t *b = io->data_buf;

	if (n > alloc)
		n = alloc;
	if (b != NULL && n > b->buf_size)
		n = (udi_ubit32_t)b->buf_size;
	UDI_GCB(io)->context = r;
	udi_buf_write(ack_done, UDI_GCB(io), d, n, b, 0,
		      b != NULL ? b->buf_size : 0, r->host->buf_path);
}

/*
 * Fixed sense from an ATA error (status, error, task file), after SAT's
 * mapping: DF -> HARDWARE ERROR/INTERNAL TARGET FAILURE, ICRC -> ABORTED
 * COMMAND/IU CRC, UNC -> MEDIUM ERROR/UNRECOVERED READ ERROR (WRITE ERROR
 * for a write), IDNF -> MEDIUM ERROR/RECORD NOT FOUND, ABRT -> ABORTED
 * COMMAND, media change bits -> UNIT ATTENTION.  The failing LBA (28-bit
 * commands) goes in INFORMATION.
 */
static void
error_sense(sat_cmd_t *c, udi_ubit8_t *s, udi_boolean_t write)
{
	udi_ubit32_t lba = c->tf[1] | ((udi_ubit32_t)c->tf[2] << 8) |
		((udi_ubit32_t)c->tf[3] << 16) |
		((udi_ubit32_t)(c->tf[4] & 0x0F) << 24);
	udi_boolean_t iv = !c->is48 && (c->error & (ER_UNC | ER_IDNF));

	if (c->status & ST_DF)
		sat_build_sense(s, 0x04, 0x44, 0x00, FALSE, 0);
	else if (c->error & ER_ICRC)
		sat_build_sense(s, 0x0B, 0x47, 0x03, FALSE, 0);
	else if (c->error & ER_UNC)
		sat_build_sense(s, 0x03, write ? 0x0C : 0x11, 0x00, iv, lba);
	else if (c->error & ER_IDNF)
		sat_build_sense(s, 0x03, 0x14, 0x01, iv, lba);
	else if (c->error & (ER_MC | ER_MCR))
		sat_build_sense(s, 0x06, 0x28, 0x00, FALSE, 0);
	else
		sat_build_sense(s, 0x0B, 0x00, 0x00, FALSE, 0);
}

/* a failed ATA command of r->io: answer it */
static void
io_failed(sat_req_t *r, int res, udi_boolean_t write)
{
	udi_ubit8_t s[SAT_SENSE_LEN];

	switch (res) {
	case SAT_A_TIMEOUT:
		sat_fail(r, UDI_STAT_TIMEOUT);
		return;
	case SAT_A_GONE:
		sat_fail(r, UDI_SCSI_STAT_NOT_PRESENT);
		return;
	case SAT_A_ERR:
		error_sense(&r->c, s, write);
		break;
	case SAT_A_DMAERR:
		sat_build_sense(s, 0x0B, 0x47, 0x00, FALSE, 0);
		break;
	default:
		sat_build_sense(s, 0x0B, 0x00, 0x00, FALSE, 0);
		break;
	}
	nak_with_sense(r, s);
}

/* ---- data of a command ---------------------------------------------------- */

void
sat_data_get(sat_cmd_t *c, udi_ubit32_t off, udi_ubit32_t n, void *dst)
{
	if (c->io != NULL) {
		udi_buf_t *b = c->io->data_buf;
		udi_ubit32_t have = 0;

		if (b != NULL && b->buf_size > c->boff + off)
			have = (udi_ubit32_t)b->buf_size - (c->boff + off);
		if (have > n)
			have = n;
		if (have > 0)
			udi_buf_read(b, c->boff + off, have, dst);
		if (have < n)
			udi_memset((udi_ubit8_t *)dst + have, 0, n - have);
	} else if (c->kbuf != NULL)
		udi_memcpy(dst, c->kbuf + off, n);
	else
		udi_memset(dst, 0, n);
}

udi_ubit32_t
sat_data_room(sat_cmd_t *c, udi_ubit32_t off, udi_ubit32_t n)
{
	udi_ubit32_t room = 0;

	if (c->io != NULL) {
		udi_buf_t *b = c->io->data_buf;

		if (b != NULL && b->buf_size > c->boff + off)
			room = (udi_ubit32_t)b->buf_size - (c->boff + off);
	} else if (c->kbuf != NULL && off < c->nbytes)
		room = c->nbytes - off;
	return room > n ? n : room;
}

void
sat_cmd_init(sat_req_t *r, udi_ubit8_t proto, udi_ubit8_t cmd,
	     sat_done_t *done)
{
	sat_cmd_t *c = &r->c;

	udi_memset(c, 0, sizeof *c);
	c->drv = r->drv;
	c->proto = proto;
	c->cmd = cmd;
	c->timeout_ms = r->host->def_timeout_ms;
	c->done = done;
}

/* ---- ATA disks: SCSI translation ---------------------------------------------- */

static void rw_chunk(sat_req_t *r);

static void
rw_done(sat_req_t *r, int res)
{
	sat_cmd_t *c = &r->c;

	if (res != SAT_A_OK) {
		if (r->x_mode == 2 && res == SAT_A_ERR &&
		    (c->error & ER_ABRT) && !(c->error & ~ER_ABRT)) {
			/* VERIFY not supported by the device: no data check */
			r->x_left = 0;
		} else {
			io_failed(r, res, r->x_mode == 1);
			return;
		}
	} else {
		if (r->x_mode == 1)
			r->dev->dirty = TRUE;
		r->x_left -= c->nsect;
		r->x_off += c->nsect * 512;
		r->x_lba_lo += c->nsect;
		if (r->x_lba_lo < c->nsect)
			r->x_lba_hi++;
	}
	if (r->x_left > 0) {
		rw_chunk(r);
		return;
	}
	good(r, r->x_mode == 2 ? 0 : r->x_off);
}

/* the next ATA command of a SCSI read/write/verify */
static void
rw_chunk(sat_req_t *r)
{
	sat_host_t *h = r->host;
	sat_dev_t *d = r->dev;
	udi_ubit32_t n = r->x_left > h->max_sect ? h->max_sect : r->x_left;
	udi_boolean_t is48, dma, ncq;
	udi_ubit8_t op, proto;

	/* LBA48 when the last sector is past 28 bits */
	is48 = r->x_lba_hi != 0 || r->x_lba_lo + n - 1 > 0x0FFFFFFFUL ||
	       r->x_lba_lo + n - 1 < r->x_lba_lo;
	if (is48 && !d->lba48) {
		sat_check(r, 0x05, 0x21, 0x00);
		return;
	}
	dma = d->dma && h->have_dma && d->dma_errs < SAT_DMA_ERR_MAX;
	ncq = dma && h->ncq && d->ncq && d->lba48;
	switch (r->x_mode) {
	case 1:
		if (ncq) {
			proto = SAT_P_NCQ_OUT;
			op = AC_WRITE_FPDMA;
			is48 = TRUE;
			break;
		}
		proto = dma ? SAT_P_DMA_OUT : SAT_P_PIO_OUT;
		op = dma ? (is48 ? AC_WRITE_DMA_EXT : AC_WRITE_DMA) :
			(is48 ? AC_WRITE_SECT_EXT : AC_WRITE_SECT);
		break;
	case 2:
		proto = SAT_P_NODATA;
		op = is48 ? AC_VERIFY_EXT : AC_VERIFY;
		break;
	default:
		if (ncq) {
			proto = SAT_P_NCQ_IN;
			op = AC_READ_FPDMA;
			is48 = TRUE;
			break;
		}
		proto = dma ? SAT_P_DMA_IN : SAT_P_PIO_IN;
		op = dma ? (is48 ? AC_READ_DMA_EXT : AC_READ_DMA) :
			(is48 ? AC_READ_SECT_EXT : AC_READ_SECT);
		break;
	}
	sat_cmd_init(r, proto, op, rw_done);
	r->c.is48 = is48;
	r->c.lba_lo = r->x_lba_lo;
	r->c.lba_hi = r->x_lba_hi;
	r->c.nsect = n;
	r->c.nbytes = proto == SAT_P_NODATA ? 0 : n * 512;
	r->c.io = r->io;
	r->c.boff = r->x_off;
	r->c.timeout_ms = clip_timeout(h, r->io->timeout);
	h->ops->start(r);
}

/* READ/WRITE/VERIFY (6/10/12/16): mode 0 read, 1 write, 2 verify */
static void
scsi_rw(sat_req_t *r, const udi_ubit8_t *cdb, int mode)
{
	udi_scsi_io_cb_t *io = r->io;
	sat_dev_t *d = r->dev;
	udi_ubit32_t lo, hi = 0, n, e_lo, e_hi;
	udi_buf_t *b = io->data_buf;

	switch (cdb[0]) {
	case 0x08: case 0x0A:
		lo = ((udi_ubit32_t)(cdb[1] & 0x1F) << 16) |
		     ((udi_ubit32_t)cdb[2] << 8) | cdb[3];
		n = cdb[4] ? cdb[4] : 256;
		break;
	case 0x28: case 0x2A: case 0x2F:
		lo = sat_get_be32(cdb + 2);
		n = ((udi_ubit32_t)cdb[7] << 8) | cdb[8];
		break;
	case 0xA8: case 0xAA:
		lo = sat_get_be32(cdb + 2);
		n = sat_get_be32(cdb + 6);
		break;
	default:			/* 16-byte CDBs */
		hi = sat_get_be32(cdb + 2);
		lo = sat_get_be32(cdb + 6);
		n = sat_get_be32(cdb + 10);
		break;
	}
	/* past the end (64-bit: lba + n > capacity) */
	e_lo = lo + n;
	e_hi = hi + (e_lo < lo);
	if (hi > d->cap_hi || e_hi < hi || e_hi > d->cap_hi ||
	    (e_hi == d->cap_hi && e_lo > d->cap_lo)) {
		sat_check(r, 0x05, 0x21, 0x00);
		return;
	}
	if (n == 0) {
		good(r, 0);
		return;
	}
	if (mode != 2 && (n > 0x7FFFFF || b == NULL || b->buf_size < n * 512 ||
	    !(io->flags & (mode ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN)))) {
		sat_check(r, 0x05, 0x24, 0x00);
		return;
	}
	r->x_lba_lo = lo;
	r->x_lba_hi = hi;
	r->x_left = n;
	r->x_off = 0;
	r->x_mode = (udi_ubit8_t)mode;
	rw_chunk(r);
}

static void
flush_done(sat_req_t *r, int res)
{
	if (res != SAT_A_OK) {
		io_failed(r, res, TRUE);
		return;
	}
	r->dev->dirty = FALSE;
	good(r, 0);
}

static void
scsi_inquiry(sat_req_t *r, const udi_ubit8_t *cdb, udi_ubit32_t alloc)
{
	sat_dev_t *d = r->dev;
	udi_ubit8_t b[SAT_INQ_LEN + 28];
	udi_size_t i, n;

	udi_memset(b, 0, sizeof b);
	if (cdb[1] & 0x01) {			/* EVPD */
		switch (cdb[2]) {
		case 0x00:			/* supported pages */
			b[3] = 2;
			b[5] = 0x80;
			reply(r, b, 6, alloc);
			return;
		case 0x80:			/* unit serial number */
			b[1] = 0x80;
			n = udi_strlen(d->serial);
			b[3] = (udi_ubit8_t)n;
			udi_memcpy(b + 4, d->serial, n);
			reply(r, b, (udi_ubit32_t)(4 + n), alloc);
			return;
		default:
			sat_check(r, 0x05, 0x24, 0x00);
			return;
		}
	}
	if (cdb[2] != 0) {
		sat_check(r, 0x05, 0x24, 0x00);
		return;
	}
	b[0] = 0x00;				/* direct access */
	b[1] = (udi_ubit8_t)(d->removable ? 0x80 : 0);
	b[2] = 0x05;				/* SPC-3 */
	b[3] = 0x02;
	b[4] = SAT_INQ_LEN - 5;
	udi_memcpy(b + 8, "ATA     ", 8);
	udi_memset(b + 16, ' ', 20);
	n = udi_strlen(d->model);
	udi_memcpy(b + 16, d->model, n > 16 ? 16 : n);
	/* SAT: the last four characters of the firmware revision */
	n = udi_strlen(d->fw);
	i = n > 4 ? n - 4 : 0;
	udi_memcpy(b + 32, d->fw + i, n - i);
	reply(r, b, SAT_INQ_LEN, alloc);
}

static void
scsi_mode_sense(sat_req_t *r, const udi_ubit8_t *cdb)
{
	sat_dev_t *d = r->dev;
	udi_boolean_t ten = cdb[0] == 0x5A;
	udi_ubit8_t pc = cdb[2] >> 6, page = cdb[2] & 0x3F;
	udi_ubit32_t alloc = ten ? ((udi_ubit32_t)cdb[7] << 8) | cdb[8] : cdb[4];
	udi_boolean_t dbd = (cdb[1] & 0x08) != 0;
	udi_boolean_t wp = !r->host->writable && !d->wr_ok;
	udi_ubit8_t b[8 + 8 + 20 + 12];
	udi_ubit32_t hl = ten ? 8 : 4, n, blocks;

	if (pc == 3) {
		sat_check(r, 0x05, 0x39, 0x00);	/* saving: no */
		return;
	}
	if (page != 0x08 && page != 0x0A && page != 0x3F) {
		sat_check(r, 0x05, 0x24, 0x00);
		return;
	}
	udi_memset(b, 0, sizeof b);
	n = hl;
	if (!dbd) {
		blocks = d->cap_hi || d->cap_lo > 0xFFFFFF ? 0xFFFFFF :
			d->cap_lo;
		b[n + 1] = (udi_ubit8_t)(blocks >> 16);
		b[n + 2] = (udi_ubit8_t)(blocks >> 8);
		b[n + 3] = (udi_ubit8_t)blocks;
		b[n + 6] = 0x02;			/* 512 */
		n += 8;
	}
	if (page == 0x08 || page == 0x3F) {		/* caching */
		b[n] = 0x08;
		b[n + 1] = 0x12;
		if (pc == 0 || pc == 2)
			b[n + 2] = (udi_ubit8_t)(d->wce ? 0x04 : 0);
		n += 20;
	}
	if (page == 0x0A || page == 0x3F) {		/* control */
		b[n] = 0x0A;
		b[n + 1] = 0x0A;
		n += 12;
	}
	if (ten) {
		put_be16(b, n - 2);
		b[3] = (udi_ubit8_t)(wp ? 0x80 : 0);	/* WP */
		b[7] = (udi_ubit8_t)(dbd ? 0 : 8);
	} else {
		b[0] = (udi_ubit8_t)(n - 1);
		b[2] = (udi_ubit8_t)(wp ? 0x80 : 0);
		b[3] = (udi_ubit8_t)(dbd ? 0 : 8);
	}
	reply(r, b, n, alloc);
}

/* a SCSI command for an ATA disk */
static void
scsi_ata(sat_req_t *r)
{
	udi_scsi_io_cb_t *io = r->io;
	sat_dev_t *d = r->dev;
	const udi_ubit8_t *cdb = io->cdb_ptr;
	udi_ubit8_t b[32];
	udi_ubit32_t last;

	udi_memset(b, 0, sizeof b);
	switch (cdb[0]) {
	case 0x00:				/* TEST UNIT READY */
	case 0x1B:				/* START STOP UNIT */
	case 0x1E:				/* PREVENT ALLOW */
		good(r, 0);
		return;
	case 0x03:				/* REQUEST SENSE */
		sat_build_sense(b, 0x00, 0x00, 0x00, FALSE, 0);
		reply(r, b, SAT_SENSE_LEN, cdb[4]);
		return;
	case 0x12:				/* INQUIRY */
		scsi_inquiry(r, cdb, ((udi_ubit32_t)cdb[3] << 8) | cdb[4]);
		return;
	case 0x1A: case 0x5A:			/* MODE SENSE */
		scsi_mode_sense(r, cdb);
		return;
	case 0x25:				/* READ CAPACITY(10) */
		/* SBC: FFFFFFFFh when the last LBA does not fit */
		last = d->cap_hi == 0 ? d->cap_lo - 1 : 0xFFFFFFFFUL;
		sat_put_be32(b, last);
		sat_put_be32(b + 4, 512);
		reply(r, b, 8, 8);
		return;
	case 0x9E:				/* READ CAPACITY(16) */
		if ((cdb[1] & 0x1F) != 0x10) {
			sat_check(r, 0x05, 0x24, 0x00);
			return;
		}
		sat_put_be32(b, d->cap_lo == 0 ? d->cap_hi - 1 : d->cap_hi);
		sat_put_be32(b + 4, d->cap_lo - 1);
		sat_put_be32(b + 8, 512);
		reply(r, b, 32, sat_get_be32(cdb + 10));
		return;
	case 0xA0:				/* REPORT LUNS */
		b[3] = 8;
		reply(r, b, 16, sat_get_be32(cdb + 6));
		return;
	case 0x08: case 0x28: case 0xA8: case 0x88:
		scsi_rw(r, cdb, 0);
		return;
	case 0x0A: case 0x2A: case 0xAA: case 0x8A:
		scsi_rw(r, cdb, 1);
		return;
	case 0x2F: case 0x8F:			/* VERIFY */
		if (cdb[1] & 0x02) {
			sat_check(r, 0x05, 0x24, 0x00);	/* BYTCHK */
			return;
		}
		scsi_rw(r, cdb, 2);
		return;
	case 0x35: case 0x91:			/* SYNCHRONIZE CACHE */
		if (!d->flush && !d->flush_ext) {
			good(r, 0);
			return;
		}
		sat_cmd_init(r, SAT_P_NODATA,
			     d->lba48 && d->flush_ext ? AC_FLUSH_EXT : AC_FLUSH,
			     flush_done);
		r->c.io = io;
		r->c.timeout_ms = r->host->max_timeout_ms;
		r->host->ops->start(r);
		return;
	default:
		sat_check(r, 0x05, 0x20, 0x00);
		return;
	}
}

/* ---- ATAPI: PACKET pass-through ------------------------------------------------- */

static void
atapi_sense_done(sat_req_t *r, int res)
{
	udi_ubit8_t s[SAT_SENSE_LEN];
	udi_ubit8_t err = r->sense_error;

	if (res == SAT_A_OK && r->c.moved >= 14 &&
	    (r->asense[0] & 0x7E) == 0x70) {
		udi_memcpy(s, r->asense, SAT_SENSE_LEN);
	} else {
		/* no sense data: the key from the Error register */
		sat_build_sense(s, (udi_ubit8_t)(err >> 4), 0, 0, FALSE, 0);
	}
	nak_with_sense(r, s);
}

static void
atapi_io_done(sat_req_t *r, int res)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_ubit32_t actual = r->c.moved;
	udi_ubit8_t err = r->c.error;

	if (res == SAT_A_OK) {
		if (actual > r->c.nbytes)
			actual = r->c.nbytes;
		good(r, (io->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) ?
		     actual : 0);
		return;
	}
	if (res != SAT_A_ERR || io->cdb_ptr[0] == 0x03) {
		io_failed(r, res, FALSE);
		return;
	}
	/* Request the full even-length response. ATAPI PIO transfers
	 * words and some devices never finish an odd-length request. */
	r->in_sense = TRUE;
	sat_cmd_init(r, SAT_P_PACKET, AC_PACKET, atapi_sense_done);
	r->c.pkt[0] = 0x03;
	r->c.pkt[4] = SAT_SENSE_LEN;
	r->c.dir = SAT_DIR_IN;
	udi_memset(r->asense, 0, sizeof r->asense);
	r->sense_error = err;
	r->c.kbuf = r->asense;
	r->c.nbytes = SAT_SENSE_LEN;
	r->c.timeout_ms = 5000;
	r->host->ops->start(r);
}

static void
scsi_atapi(sat_req_t *r)
{
	udi_scsi_io_cb_t *io = r->io;
	udi_buf_t *b = io->data_buf;

	sat_cmd_init(r, SAT_P_PACKET, AC_PACKET, atapi_io_done);
	udi_memcpy(r->c.pkt, io->cdb_ptr, io->cdb_len > 12 ? 12 : io->cdb_len);
	r->c.io = io;
	r->c.dir = (io->flags & UDI_SCSI_DATA_IN) ? SAT_DIR_IN :
		(io->flags & UDI_SCSI_DATA_OUT) ? SAT_DIR_OUT : SAT_DIR_NONE;
	r->c.nbytes = r->c.dir != SAT_DIR_NONE && b != NULL ?
		(udi_ubit32_t)b->buf_size : 0;
	r->c.timeout_ms = clip_timeout(r->host, io->timeout);
	r->host->ops->start(r);
}

void
sat_exec(sat_req_t *r, udi_scsi_io_cb_t *io)
{
	r->io = io;
	r->in_sense = FALSE;
	if (r->dev->kind == SAT_K_ATAPI)
		scsi_atapi(r);
	else
		scsi_ata(r);
}

/* ---- IDENTIFY ----------------------------------------------------------------- */

int
sat_parse_identify(sat_dev_t *d, const udi_ubit8_t *id,
		   udi_boolean_t allow_dma, const char *tag)
{
	udi_ubit16_t w0 = sat_id_word(id, 0), w49, w53, w76, w83, w86, w87,
		w106, m;
	int i;

	id_string(id, 27, 40, d->model);
	id_string(id, 10, 20, d->serial);
	id_string(id, 23, 8, d->fw);
	d->removable = (w0 & 0x0080) != 0;
	d->dma = FALSE;
	d->ncq = FALSE;
	d->xfer = 0;
	w49 = sat_id_word(id, 49);
	if (d->kind == SAT_K_ATAPI) {
		if ((w0 & 0xC000) != 0x8000)
			return 0;
		if ((w0 & 0x0003) != 0) {
			udi_debug_printf("%s: \"%s\": 16-byte packets are not "
					 "supported\n", tag, d->model);
			return 0;
		}
		d->pdt = (udi_ubit8_t)((w0 >> 8) & 0x1F);
		d->pkt_drq_intr = ((w0 >> 5) & 3) == 1;
		d->atapi_dma = allow_dma && (w49 & 0x0100) != 0;
		return 1;
	}
	/* Bit 15 set means that this is no ATA disk, but a CompactFlash card
	 * has 848Ah here and is one. */
	if ((w0 & 0x8000) && w0 != 0x848A)
		return 0;
	if (!(w49 & 0x0200)) {
		udi_debug_printf("%s: \"%s\": no LBA: not supported\n", tag,
				 d->model);
		return 0;
	}
	w76 = sat_id_word(id, 76);
	w83 = sat_id_word(id, 83);
	w86 = sat_id_word(id, 86);
	w87 = sat_id_word(id, 87);
	w106 = sat_id_word(id, 106);
	if ((w106 & 0xC000) == 0x4000 && (w106 & 0x1000) &&
	    (sat_id_word(id, 117) != 256 || sat_id_word(id, 118) != 0)) {
		udi_debug_printf("%s: \"%s\": logical sectors are not 512 "
				 "bytes: not supported\n", tag, d->model);
		return 0;
	}
	d->pdt = 0;
	d->cap_hi = 0;
	d->cap_lo = sat_id_word(id, 60) |
		((udi_ubit32_t)sat_id_word(id, 61) << 16);
	d->lba48 = (w83 & 0xC000) == 0x4000 && (w83 & 0x0400) &&
		(w86 & 0x0400);
	if (d->lba48) {
		udi_ubit32_t lo = sat_id_word(id, 100) |
			((udi_ubit32_t)sat_id_word(id, 101) << 16);
		udi_ubit32_t hi = sat_id_word(id, 102) |
			((udi_ubit32_t)sat_id_word(id, 103) << 16);

		if (hi > 0xFFFF)
			hi = 0xFFFF;		/* 48 bits */
		if (lo != 0 || hi != 0) {
			d->cap_lo = lo;
			d->cap_hi = hi;
		}
	}
	d->flush = (w83 & 0xC000) == 0x4000 && (w83 & 0x1000);
	d->flush_ext = d->lba48 && (w83 & 0x2000);
	d->wce = (w87 & 0xC000) == 0x4000 && (sat_id_word(id, 85) & 0x0020);
	/* SATA capabilities (word 76; 0 or FFFFh: not a SATA device) */
	if (w76 != 0 && w76 != 0xFFFF && (w76 & 0x0100)) {
		d->ncq = TRUE;
		d->ncq_depth = (udi_ubit8_t)((sat_id_word(id, 75) & 0x1F) + 1);
	}
	if (allow_dma && (w49 & 0x0100)) {
		w53 = sat_id_word(id, 53);
		m = (w53 & 0x0004) ? sat_id_word(id, 88) & 0x3F : 0;
		if (m != 0) {
			for (i = 5; i > 0 && !(m & (1 << i)); i--)
				;
			d->xfer = (udi_ubit8_t)(0x40 | i);	/* UDMA i */
		} else if ((m = sat_id_word(id, 63) & 0x07) != 0) {
			for (i = 2; i > 0 && !(m & (1 << i)); i--)
				;
			d->xfer = (udi_ubit8_t)(0x20 | i);	/* MWDMA i */
		}
		d->dma = d->xfer != 0;
	}
	return 1;
}

void
sat_dev_log(const sat_dev_t *d, const char *tag)
{
	if (d->kind == SAT_K_ATAPI) {
		udi_debug_printf("%s: ATAPI type %d \"%s\" fw \"%s\"%s\n", tag,
				 (int)d->pdt, d->model, d->fw,
				 d->removable ? ", removable" : "");
		return;
	}
	udi_debug_printf("%s: ATA \"%s\" fw \"%s\" serial \"%s\"\n", tag,
			 d->model, d->fw, d->serial);
	udi_debug_printf("%s: %u%s sectors, LBA%s, %s%s%s%s\n", tag,
			 (unsigned)d->cap_lo, d->cap_hi ? " (+hi)" : "",
			 d->lba48 ? "48" : "28",
			 !d->dma ? "PIO" : (d->xfer & 0x40) ? "UDMA" : "MWDMA",
			 d->ncq ? ", NCQ" : "",
			 d->flush ? ", flush" : "",
			 d->wce ? ", write cache on" : "");
}
