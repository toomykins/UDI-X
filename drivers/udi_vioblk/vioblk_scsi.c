/*
 * drivers/udi_vioblk/vioblk_scsi.c -- SCSI (SPC/SBC) command translation
 * for the virtio block driver; see vioblk_scsi.h.  Written from the
 * public T10 command layouts (SPC-3, SBC-2): only what a direct-access
 * disk on udi_scsi needs.  Strict ISO C90, no UDI calls beyond memory
 * helpers.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_scsi.h>

#include "vioblk_scsi.h"

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 24) | ((udi_ubit32_t)p[1] << 16) |
	       ((udi_ubit32_t)p[2] << 8) | p[3];
}

static void
put_be32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 24);
	p[1] = (udi_ubit8_t)((v >> 16) & 0xFF);
	p[2] = (udi_ubit8_t)((v >> 8) & 0xFF);
	p[3] = (udi_ubit8_t)(v & 0xFF);
}

static void
check(vbx_t *x, udi_ubit8_t key, udi_ubit8_t asc, udi_ubit8_t ascq)
{
	x->kind = VBX_CHECK;
	x->key = key;
	x->asc = asc;
	x->ascq = ascq;
}

void
vbx_sense(udi_ubit8_t *s, udi_ubit8_t key, udi_ubit8_t asc, udi_ubit8_t ascq)
{
	udi_memset(s, 0, VBX_SENSE_LEN);
	s[0] = 0x70;			/* current error, fixed format */
	s[2] = key;
	s[7] = VBX_SENSE_LEN - 8;	/* additional sense length */
	s[12] = asc;
	s[13] = ascq;
}

/* blank-padded ASCII field */
static void
ascii(udi_ubit8_t *d, const char *s, int n)
{
	int i;

	for (i = 0; i < n; i++)
		d[i] = (udi_ubit8_t)(*s ? *s++ : ' ');
}

/* local answer: what fits the allocation length and the buffer */
static void
reply(vbx_t *x, udi_ubit16_t len, udi_ubit32_t alloc, udi_ubit32_t buf_len)
{
	if (len > alloc)
		len = (udi_ubit16_t)alloc;
	if (len > buf_len)
		len = (udi_ubit16_t)buf_len;
	x->kind = VBX_REPLY;
	x->data_len = len;
	x->bytes = len;
}

static void
inquiry(const vbx_dev_t *d, const udi_ubit8_t *c, udi_ubit32_t buf_len,
	vbx_t *x)
{
	udi_ubit32_t alloc = ((udi_ubit32_t)c[3] << 8) | c[4];
	udi_ubit8_t *p = x->data;
	udi_ubit16_t n;

	if (c[1] & 1) {				/* EVPD */
		p[0] = 0;			/* direct access */
		p[1] = c[2];
		switch (c[2]) {
		case 0x00:			/* supported pages */
			p[3] = 2;
			p[4] = 0x00;
			p[5] = 0x80;
			reply(x, 6, alloc, buf_len);
			return;
		case 0x80:			/* unit serial number */
			n = (udi_ubit16_t)udi_strlen(d->serial);
			if (n == 0) {
				n = 1;
				p[4] = ' ';
			} else
				udi_memcpy(p + 4, d->serial, n);
			p[3] = (udi_ubit8_t)n;
			reply(x, (udi_ubit16_t)(4 + n), alloc, buf_len);
			return;
		default:
			check(x, VBX_KEY_ILLEGAL_REQUEST, 0x24, 0x00);
			return;
		}
	}
	if (c[2] != 0) {			/* page code without EVPD */
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x24, 0x00);
		return;
	}
	p[0] = 0x00;			/* connected, direct-access block */
	p[1] = 0x00;			/* not removable */
	p[2] = 0x05;			/* SPC-3 */
	p[3] = 0x02;			/* response data format 2 */
	p[4] = 36 - 5;			/* additional length */
	p[5] = 0;
	p[6] = 0;
	p[7] = 0x02;			/* CMDQUE */
	ascii(p + 8, "VIRTIO", 8);
	ascii(p + 16, "VIRTIO BLOCK", 16);
	ascii(p + 32, "0001", 4);
	reply(x, 36, alloc, buf_len);
}

static void
read_capacity(const vbx_dev_t *d, int is16, const udi_ubit8_t *c,
	      udi_ubit32_t buf_len, vbx_t *x)
{
	udi_ubit32_t lo = d->blocks_lo, hi = d->blocks_hi;
	udi_ubit8_t *p = x->data;

	/* the last LBA, 64 bits */
	if (lo == 0)
		hi--;
	lo--;
	if (d->blocks_lo == 0 && d->blocks_hi == 0)
		lo = hi = 0;		/* (no medium; not a virtio case) */
	if (!is16) {
		put_be32(p, hi != 0 ? 0xFFFFFFFFUL : lo);
		put_be32(p + 4, d->block_size);
		reply(x, 8, 8, buf_len);
		return;
	}
	udi_memset(p, 0, 32);
	put_be32(p, hi);
	put_be32(p + 4, lo);
	put_be32(p + 8, d->block_size);
	reply(x, 32, be32(c + 10), buf_len);
}

/* MODE SENSE (6)/(10): header (+ caching page 0x08 when asked) */
static void
mode_sense(const vbx_dev_t *d, int is10, const udi_ubit8_t *c,
	   udi_ubit32_t buf_len, vbx_t *x)
{
	udi_ubit8_t page = c[2] & 0x3F, *p = x->data, *pg;
	udi_ubit32_t alloc = is10 ? ((udi_ubit32_t)c[7] << 8) | c[8] : c[4];
	udi_ubit16_t hl = is10 ? 8 : 4, n;

	if (page != 0x08 && page != 0x3F && page != 0x00) {
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x24, 0x00);
		return;
	}
	udi_memset(p, 0, 40);
	pg = p + hl;
	n = hl;
	if (page == 0x08 || page == 0x3F) {
		pg[0] = 0x08;		/* caching */
		pg[1] = 0x12;
		if (d->flush)
			pg[2] = 0x04;	/* WCE: a write cache to flush */
		n = (udi_ubit16_t)(n + 20);
	}
	if (is10) {
		p[0] = (udi_ubit8_t)((n - 2) >> 8);
		p[1] = (udi_ubit8_t)(n - 2);
		p[3] = d->read_only ? 0x80 : 0;	/* WP */
	} else {
		p[0] = (udi_ubit8_t)(n - 1);
		p[2] = d->read_only ? 0x80 : 0;
	}
	reply(x, n, alloc, buf_len);
}

/* READ/WRITE: range and buffer checks */
static void
rw(const vbx_dev_t *d, int write, udi_ubit32_t lba_hi, udi_ubit32_t lba_lo,
   udi_ubit32_t n, udi_ubit32_t buf_len, udi_ubit16_t flags, vbx_t *x)
{
	udi_ubit32_t end_lo = lba_lo + n, end_hi = lba_hi + (end_lo < lba_lo);

	if (end_hi > d->blocks_hi ||
	    (end_hi == d->blocks_hi && end_lo > d->blocks_lo)) {
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x21, 0x00);	/* LBA range */
		return;
	}
	if (n == 0) {			/* nothing to move: done */
		x->kind = VBX_REPLY;
		x->data_len = 0;
		return;
	}
	if (write && d->read_only) {
		check(x, VBX_KEY_DATA_PROTECT, 0x27, 0x00);	/* protected */
		return;
	}
	/* the buffer must hold it, in the right direction */
	if (n > 0xFFFFFFFFUL / d->block_size ||
	    n * d->block_size > buf_len ||
	    !(flags & (write ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN))) {
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x24, 0x00);
		return;
	}
	x->kind = write ? VBX_WRITE : VBX_READ;
	x->lba_lo = lba_lo;
	x->lba_hi = lba_hi;
	x->nblocks = n;
	x->bytes = n * d->block_size;
}

void
vbx_translate(const vbx_dev_t *d, const udi_ubit8_t *c, udi_ubit8_t len,
	      udi_ubit32_t buf_len, udi_ubit16_t flags, vbx_t *x)
{
	udi_ubit32_t n;
	static const udi_ubit8_t cdb_len[8] = { 6, 10, 10, 0, 16, 12, 0, 0 };

	udi_memset(x, 0, sizeof *x);
	x->kind = VBX_REPLY;
	if (len == 0 || len < cdb_len[c[0] >> 5]) {
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x20, 0x00);
		return;
	}
	switch (c[0]) {
	case 0x00:				/* TEST UNIT READY */
	case 0x1B:				/* START STOP UNIT */
	case 0x1E:				/* PREVENT ALLOW MEDIUM REMOVAL */
	case 0x2F:				/* VERIFY (10): nothing to check */
		return;
	case 0x03:				/* REQUEST SENSE */
		/* autosense is used: nothing is pending */
		vbx_sense(x->data, 0, 0, 0);
		reply(x, VBX_SENSE_LEN, c[4], buf_len);
		return;
	case 0x12:				/* INQUIRY */
		inquiry(d, c, buf_len, x);
		return;
	case 0x25:				/* READ CAPACITY (10) */
		read_capacity(d, 0, c, buf_len, x);
		return;
	case 0x9E:				/* SERVICE ACTION IN (16) */
		if ((c[1] & 0x1F) != 0x10) {
			check(x, VBX_KEY_ILLEGAL_REQUEST, 0x24, 0x00);
			return;
		}
		read_capacity(d, 1, c, buf_len, x);
		return;
	case 0x1A:				/* MODE SENSE (6) */
		mode_sense(d, 0, c, buf_len, x);
		return;
	case 0x5A:				/* MODE SENSE (10) */
		mode_sense(d, 1, c, buf_len, x);
		return;
	case 0x08:				/* READ (6) */
	case 0x0A:				/* WRITE (6) */
		n = c[4] ? c[4] : 256;
		rw(d, c[0] == 0x0A, 0, ((udi_ubit32_t)(c[1] & 0x1F) << 16) |
		   ((udi_ubit32_t)c[2] << 8) | c[3], n, buf_len, flags, x);
		return;
	case 0x28:				/* READ (10) */
	case 0x2A:				/* WRITE (10) */
		n = ((udi_ubit32_t)c[7] << 8) | c[8];
		rw(d, c[0] == 0x2A, 0, be32(c + 2), n, buf_len, flags, x);
		return;
	case 0x88:				/* READ (16) */
	case 0x8A:				/* WRITE (16) */
		rw(d, c[0] == 0x8A, be32(c + 2), be32(c + 6), be32(c + 10),
		   buf_len, flags, x);
		return;
	case 0x35:				/* SYNCHRONIZE CACHE (10) */
	case 0x91:				/* SYNCHRONIZE CACHE (16) */
		if (d->flush)
			x->kind = VBX_FLUSH;
		return;
	default:
		check(x, VBX_KEY_ILLEGAL_REQUEST, 0x20, 0x00);
		return;
	}
}
