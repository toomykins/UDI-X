/*
 * drivers/udi_blkpart/blkpart.c -- partition component for udi_x_blk
 * (draft 0.91).  BLK_DESIGN.md D11; UDI_X_BLK.md section 7.
 *
 * Binds to one block device (blk_kind "disk") as a udi_x_blk client and
 * offers, as a udi_x_blk provider:
 *   child 0             blk_kind "whole": the disk, passed through;
 *   child 1, 2, ...     blk_kind "partition": one per MBR primary or
 *                       logical partition, or per used GPT entry.
 * Child IDs are never reused, so a partition that changes is a new
 * child.
 *
 * Tasting (written from the UEFI specification's GPT chapter and the
 * classic MBR/EBR layout; no code was ported):
 *   - block 0 with 0x55AA: an MBR.  A type 0xEE entry makes it a
 *     protective MBR: GPT.  Otherwise primaries 1-4, and the first
 *     extended partition (05, 0F, 85) is walked as an EBR chain whose
 *     logical partitions are 5, 6, ... (each must lie inside the extended
 *     partition; the chain is bounded and must stay inside it too).
 *   - GPT: the primary header at LBA 1 (signature, revision 1.x, size
 *     92..block size, header CRC32, MyLBA, usable range inside the disk,
 *     entry size a multiple of 128 dividing the block size), then its
 *     entry array with its CRC32.  If the header or the array is bad,
 *     the backup header (the primary's AlternateLBA, or the last block)
 *     and its own array are used instead.  Neither valid: no partitions.
 *     Entries outside FirstUsable..LastUsable are skipped.
 *   - no signature: no partitions (only "whole").
 *
 * Requests to a child are checked against the child's bounds, offset,
 * and passed to the disk on a pooled cb, the buffer moving with them (no
 * copy).  A write through "whole" that touches a table area (the first
 * 34 blocks, the last 34, an EBR, a GPT entry array) spoils the table:
 * once it completes, the disk is tasted again.  Partitions that are
 * unchanged keep their child (and their clients); changed or vanished
 * ones get GONE and are removed; new ones are enumerated.  A medium
 * change replaces every partition.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_blk.h>

#define BP_META			1
#define BP_OPS_PARENT		1
#define BP_OPS_CHILD		2
#define BP_CB_IO		2
#define BP_CB_EVENT		3

#define BP_PARTS		24	/* partitions exported at most */
#define BP_KIDS			(BP_PARTS + 1)
#define BP_NIO			8	/* cbs to the disk (+1 for tasting) */
#define BP_KQD			4	/* queue depth offered per child */
#define BP_WAITQ		(BP_KIDS * BP_KQD)
#define BP_MAX_EBR		64
#define BP_MAX_GPT_ENT		1024
#define BP_LABEL		60	/* blk_label: UTF-8, NUL included (the
				   kids table must fit in 4000 bytes) */
#define BP_NSPOIL		6

#define BP_N_ATTRS		8

typedef struct {
	udi_ubit32_t	lo, hi;
} bp_u64;

typedef struct {
	bp_u64		start, size;
	udi_ubit32_t	index, mbr_type;
	udi_ubit8_t	gpt_type[16], gpt_guid[16];
	char		label[BP_LABEL];
	udi_ubit8_t	is_gpt;
} bp_part_t;

typedef struct {
	bp_part_t	p;
	udi_ubit32_t	child_ID;
	udi_ubit32_t	pgen;		/* the disk's media_gen it belongs to */
	udi_x_blk_event_cb_t *ev_cb;	/* home; NULL while out */
	udi_x_blk_info_cb_t *unbind_cb;
	udi_ubit16_t	outstanding;
	udi_ubit8_t	used, whole, reported, removed, released, bound;
	udi_ubit8_t	gone, ev_out, ev_pending;
} bp_kid_t;

/* each table is one allocation within UDI_MIN_ALLOC_LIMIT (4000) */
typedef char bp_kids_fit[sizeof (bp_kid_t) * BP_KIDS <= 4000 ? 1 : -1];
typedef char bp_cand_fit[sizeof (bp_part_t) * BP_PARTS <= 4000 ? 1 : -1];

typedef struct {
	struct bp_rdata *rd;
	udi_ubit32_t	child_ID;
} bp_chan_t;

/* taste states */
enum { T_IDLE, T_MBR, T_EBR, T_GPT_HDR, T_GPT_ENT };

typedef struct bp_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bound_cb;	/* parent BOUND: completed after the
					   first taste */
	udi_x_blk_info_cb_t *pcb;	/* parent bind cb (bind/info/unbind) */
	int		pcb_busy, want_info, bound_parent;
	udi_mgmt_cb_t	*unbind_mgmt;

	/* the disk */
	udi_ubit32_t	bs, pflags, pgen, pmax_xfer, pmax_disc, popt;
	udi_ubit32_t	pdgran;
	bp_u64		blocks;
	udi_ubit16_t	palign, pqd;
	udi_ubit32_t	pinst;		/* the disk's instance_flags */
	udi_ubit8_t	pshift;
	char		ident[UDI_X_BLK_IDENT_LEN + 1];
	char		shown[UDI_X_BLK_IDENT_LEN + 1]; /* for the log: no serial */
	int		pgone;

	/* cbs to the disk */
	udi_x_blk_io_cb_t *pool[BP_NIO];
	int		npool, nio, inflight_max, inflight;
	udi_x_blk_io_cb_t *tcb;		/* tasting */
	int		tcb_busy;
	udi_x_blk_io_cb_t *wq[BP_WAITQ];
	int		wqh, wqn;

	/* children */
	bp_kid_t	*kids;
	bp_part_t	*cand;
	int		ncand;
	udi_ubit32_t	next_child_ID;
	udi_enumerate_cb_t *enum_new;
	int		enum_pos, enum_scan;
	char		scheme[5], cand_scheme[5];

	/* tasting */
	int		tstate, tasting, retaste, first_done, gen_changed;
	int		tabort;		/* the table could not be read */
	udi_ubit32_t	tgen;		/* the disk's media_gen it began at */
	bp_u64		tlba;
	bp_u64		ext_base, ext_size;
	int		have_ext, nlog;
	bp_u64		ebr[BP_MAX_EBR];
	int		nebr;
	int		gpt_try;	/* 0 primary, 1 backup */
	int		prim_alt_ok;
	bp_u64		prim_alt;
	bp_u64		first_use, last_use, ent_lba;
	udi_ubit32_t	ent_num, ent_size, ent_crc, ent_left, ent_idx, crc;
	bp_u64		sp_start[BP_NSPOIL], sp_end[BP_NSPOIL];
	int		nsp;
	udi_ubit8_t	sbuf[128];
} bp_rdata_t;

/* ---- 64-bit helpers (C90: two halves) ----------------------------------- */

static bp_u64
u64(udi_ubit32_t lo, udi_ubit32_t hi)
{
	bp_u64 r;

	r.lo = lo;
	r.hi = hi;
	return r;
}

static bp_u64
add64(bp_u64 a, bp_u64 b)
{
	bp_u64 r;

	r.lo = a.lo + b.lo;
	r.hi = a.hi + b.hi + (r.lo < a.lo);
	return r;
}

static bp_u64
add32(bp_u64 a, udi_ubit32_t n)
{
	return add64(a, u64(n, 0));
}

static bp_u64
sub64(bp_u64 a, bp_u64 b)
{
	bp_u64 r;

	r.lo = a.lo - b.lo;
	r.hi = a.hi - b.hi - (a.lo < b.lo);
	return r;
}

static int
lt64(bp_u64 a, bp_u64 b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

static int
eq64(bp_u64 a, bp_u64 b)
{
	return a.hi == b.hi && a.lo == b.lo;
}

static int
zero64(bp_u64 a)
{
	return a.lo == 0 && a.hi == 0;
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | ((udi_ubit32_t)p[1] << 8) |
	       ((udi_ubit32_t)p[2] << 16) | ((udi_ubit32_t)p[3] << 24);
}

static bp_u64
le64(const udi_ubit8_t *p)
{
	return u64(le32(p), le32(p + 4));
}

/* CRC-32 (IEEE 802.3, reflected, as GPT uses), bitwise: no table */
static udi_ubit32_t
crc32_upd(udi_ubit32_t crc, const udi_ubit8_t *p, udi_size_t n)
{
	int k;

	while (n--) {
		crc ^= *p++;
		for (k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
	}
	return crc;
}

/* CRC over buf[off, off+n) */
static udi_ubit32_t
crc32_buf(udi_ubit32_t crc, udi_buf_t *buf, udi_size_t off, udi_size_t n)
{
	udi_ubit8_t t[64];

	while (n > 0) {
		udi_size_t k = n < sizeof t ? n : sizeof t;

		udi_buf_read(buf, off, k, t);
		crc = crc32_upd(crc, t, k);
		off += k;
		n -= k;
	}
	return crc;
}

/* ---- kids ------------------------------------------------------------------ */

static bp_kid_t *
kid_by_id(bp_rdata_t *rd, udi_ubit32_t id)
{
	int i;

	for (i = 0; i < BP_KIDS; i++)
		if (rd->kids[i].used && rd->kids[i].child_ID == id)
			return &rd->kids[i];
	return NULL;
}

static bp_kid_t *
kid_of(udi_cb_t *gcb)
{
	bp_chan_t *ch = gcb->context;

	return kid_by_id(ch->rd, ch->child_ID);
}

static bp_u64
kid_blocks(bp_rdata_t *rd, bp_kid_t *k)
{
	return k->whole ? rd->blocks : k->p.size;
}

static udi_ubit32_t
kid_gen(bp_rdata_t *rd, bp_kid_t *k)
{
	return k->whole ? rd->pgen : k->pgen;
}

static void
send_event(bp_kid_t *k, udi_ubit8_t ev, udi_ubit32_t gen)
{
	udi_x_blk_event_cb_t *cb;

	if (!k->bound)
		return;
	/* GONE goes after the child's last outstanding request has been
	   completed (META_CATALOGUE.md 1.4): kid_ev_kick sends it then */
	if (k->ev_out || k->ev_cb == NULL ||
	    (ev == UDI_X_BLK_EV_GONE && k->outstanding > 0)) {
		if (k->ev_pending != UDI_X_BLK_EV_GONE)
			k->ev_pending = ev;
		return;
	}
	cb = k->ev_cb;
	k->ev_cb = NULL;
	k->ev_out = 1;
	cb->event = ev;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	cb->media_gen = gen;
	cb->when.sec = cb->when.nsec = 0;	/* unknown (no env clock) */
	udi_x_blk_event_ind(cb);
}

/* a request of k was completed: send a GONE that waited for it */
static void
kid_ev_kick(bp_rdata_t *rd, bp_kid_t *k)
{
	if (k->ev_pending == UDI_X_BLK_EV_GONE && k->outstanding == 0 &&
	    k->unbind_cb == NULL) {
		k->ev_pending = 0;
		send_event(k, UDI_X_BLK_EV_GONE, kid_gen(rd, k));
	}
}

static void
kid_try_free(bp_rdata_t *rd, bp_kid_t *k)
{
	(void)rd;
	if (!k->used || k->whole || !k->gone || k->bound ||
	    k->outstanding > 0 || k->ev_out)
		return;
	if (k->reported && !k->released)
		return;
	if (k->ev_cb != NULL)
		udi_cb_free(UDI_GCB(k->ev_cb));
	udi_memset(k, 0, sizeof *k);
}

static void enum_notify(bp_rdata_t *rd);

static void
kid_gone(bp_rdata_t *rd, bp_kid_t *k)
{
	if (k->gone)
		return;
	k->gone = 1;
	send_event(k, UDI_X_BLK_EV_GONE, kid_gen(rd, k));
	kid_try_free(rd, k);
}

static void
kid_try_unbind(bp_rdata_t *rd, bp_kid_t *k)
{
	udi_x_blk_info_cb_t *cb = k->unbind_cb;

	if (cb == NULL || k->outstanding > 0 || k->ev_out)
		return;
	k->unbind_cb = NULL;
	if (k->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(k->ev_cb));
		k->ev_cb = NULL;
	}
	k->bound = 0;
	k->ev_pending = 0;
	udi_x_blk_unbind_ack(cb);
	kid_try_free(rd, k);
}

/* ---- enumeration ----------------------------------------------------------- */

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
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

static void
attr16(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *v)
{
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, v, 16);
	a->attr_length = 16;
	a->attr_type = UDI_ATTR_ARRAY8;
}

/* identifier: the disk's ident, plus "p<n>" for a partition */
static void
kid_ident(bp_rdata_t *rd, bp_kid_t *k, char *out, udi_size_t cap)
{
	udi_size_t n = udi_strlen(rd->ident);

	if (n > cap - 12)
		n = cap - 12;
	udi_memcpy(out, rd->ident, n);
	out[n] = 0;
	if (!k->whole)
		udi_snprintf(out + n, cap - n, "p%u", (unsigned)k->p.index);
}

static void
kid_attrs(bp_rdata_t *rd, bp_kid_t *k, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[UDI_X_BLK_IDENT_LEN + 16];

	attr_str(a++, "blk_kind", k->whole ? "whole" : "partition");
	kid_ident(rd, k, s, sizeof s);
	attr_str(a++, "identifier", s);
	if (k->whole)
		udi_strcpy(s, "0");
	else
		udi_snprintf(s, sizeof s, "p%u", (unsigned)k->p.index);
	attr_str(a++, "address_locator", s);
	attr_str(a++, "blk_scheme", rd->scheme);
	if (!k->whole) {
		attr32(a++, "blk_index", k->p.index);
		if (k->p.is_gpt) {
			attr16(a++, "blk_gpt_type", k->p.gpt_type);
			attr16(a++, "blk_gpt_guid", k->p.gpt_guid);
			attr_str(a++, "blk_label", k->p.label);
		} else
			attr32(a++, "blk_mbr_type", k->p.mbr_type);
	}
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = k->child_ID;
}

static void
enum_notify(bp_rdata_t *rd)
{
	udi_enumerate_cb_t *cb = rd->enum_new;
	int i;

	if (cb == NULL)
		return;
	for (i = 0; i < BP_KIDS; i++) {
		bp_kid_t *k = &rd->kids[i];

		if (k->used && k->gone && k->reported && !k->removed) {
			rd->enum_new = NULL;
			k->removed = 1;
			cb->child_ID = k->child_ID;
			cb->attr_valid_length = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_REMOVED, 0);
			return;
		}
	}
	for (i = 0; i < BP_KIDS; i++) {
		bp_kid_t *k = &rd->kids[i];

		if (k->used && !k->gone && !k->reported) {
			rd->enum_new = NULL;
			k->reported = 1;
			kid_attrs(rd, k, cb);
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, BP_OPS_CHILD);
			return;
		}
	}
}

static void
bp_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		rd->enum_scan = 1;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		for (i = rd->enum_scan ? rd->enum_pos : 0; i < BP_KIDS; i++) {
			bp_kid_t *k = &rd->kids[i];

			if (k->used && !k->gone &&
			    (rd->enum_scan || !k->reported)) {
				rd->enum_pos = i + 1;
				k->reported = 1;
				kid_attrs(rd, k, cb);
				udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
						  BP_OPS_CHILD);
				return;
			}
		}
		rd->enum_scan = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind_mgmt != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		enum_notify(rd);
		return;
	case UDI_ENUMERATE_RELEASE:
		for (i = 0; i < BP_KIDS; i++)
			if (rd->kids[i].used &&
			    rd->kids[i].child_ID == cb->child_ID) {
				rd->kids[i].released = 1;
				kid_try_free(rd, &rd->kids[i]);
			}
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- tasting --------------------------------------------------------------- */

static void taste_end(bp_rdata_t *rd);
static void try_unbind_parent(bp_rdata_t *rd);

static void
taste_read(bp_rdata_t *rd, bp_u64 lba)
{
	udi_x_blk_io_cb_t *t = rd->tcb;

	rd->tlba = lba;
	t->op = UDI_X_BLK_OP_READ;
	t->flags = 0;
	t->reserved = 0;
	t->lba_lo = lba.lo;
	t->lba_hi = lba.hi;
	t->count = 1;
	t->media_gen = rd->pgen;
	rd->tcb_busy = 1;
	udi_x_blk_io_req(t);
}

static void
spoil_add(bp_rdata_t *rd, bp_u64 start, bp_u64 end)
{
	if (rd->nsp < BP_NSPOIL) {
		rd->sp_start[rd->nsp] = start;
		rd->sp_end[rd->nsp] = end;
		rd->nsp++;
	}
}

static void
taste_start(bp_rdata_t *rd)
{
	if (rd->tasting) {
		rd->retaste = 1;
		return;
	}
	rd->tasting = 1;
	rd->tabort = 0;
	rd->tgen = rd->pgen;
	rd->ncand = 0;
	rd->nebr = 0;
	rd->nlog = 0;
	rd->have_ext = 0;
	rd->nsp = 0;
	rd->gpt_try = 0;
	rd->prim_alt_ok = 0;
	udi_strcpy(rd->cand_scheme, "none");
	spoil_add(rd, u64(0, 0), u64(34, 0));
	if (lt64(u64(34, 0), rd->blocks))
		spoil_add(rd, sub64(rd->blocks, u64(34, 0)), rd->blocks);
	if (rd->pgone || zero64(rd->blocks) ||
	    (rd->pflags & UDI_X_BLK_F_NO_MEDIUM) || rd->bs < 512) {
		taste_end(rd);
		return;
	}
	rd->tstate = T_MBR;
	taste_read(rd, u64(0, 0));
}

static void
cand_add(bp_rdata_t *rd, udi_ubit32_t index, bp_u64 start, bp_u64 size,
	 udi_ubit32_t mbr_type)
{
	bp_part_t *p;

	if (rd->ncand >= BP_PARTS) {
		udi_debug_printf("udi_blkpart: %s: partition %u not exported "
				 "(more than %d)\n", rd->shown,
				 (unsigned)index, BP_PARTS);
		return;
	}
	p = &rd->cand[rd->ncand++];
	udi_memset(p, 0, sizeof *p);
	p->index = index;
	p->start = start;
	p->size = size;
	p->mbr_type = mbr_type;
}

/* inside the disk: 0 < start, start + size <= blocks, size > 0 */
static int
fits(bp_rdata_t *rd, bp_u64 start, bp_u64 size)
{
	bp_u64 end = add64(start, size);

	return !zero64(start) && !zero64(size) && !lt64(end, start) &&
	       !lt64(rd->blocks, end);
}

static int
is_ext(udi_ubit8_t t)
{
	return t == 0x05 || t == 0x0F || t == 0x85;
}

static void
mbr_parse(bp_rdata_t *rd, udi_buf_t *b)
{
	udi_ubit8_t e[66];
	int i, gpt = 0;

	udi_buf_read(b, 446, 66, e);
	if (e[64] != 0x55 || e[65] != 0xAA) {
		taste_end(rd);		/* no table */
		return;
	}
	for (i = 0; i < 4; i++) {
		if (e[i * 16] != 0x00 && e[i * 16] != 0x80) {
			/* not a partition table: a boot sector (a FAT
			 * "superfloppy") or other data ending in 55AA */
			taste_end(rd);
			return;
		}
		if (e[i * 16 + 4] == 0xEE)
			gpt = 1;
	}
	if (gpt) {
		rd->tstate = T_GPT_HDR;
		rd->gpt_try = 0;
		taste_read(rd, u64(1, 0));
		return;
	}
	udi_strcpy(rd->cand_scheme, "mbr");
	for (i = 0; i < 4; i++) {
		const udi_ubit8_t *p = e + i * 16;
		bp_u64 st = u64(le32(p + 8), 0), sz = u64(le32(p + 12), 0);

		if (p[4] == 0 || zero64(sz))
			continue;
		if (!fits(rd, st, sz)) {
			udi_debug_printf("udi_blkpart: %s: MBR entry %d "
					 "outside the disk: skipped\n",
					 rd->shown, i + 1);
			continue;
		}
		if (is_ext(p[4])) {
			if (!rd->have_ext) {
				rd->have_ext = 1;
				rd->ext_base = st;
				rd->ext_size = sz;
			}
			continue;
		}
		cand_add(rd, (udi_ubit32_t)i + 1, st, sz, p[4]);
	}
	if (rd->have_ext) {
		rd->tstate = T_EBR;
		rd->ebr[0] = rd->ext_base;
		rd->nebr = 1;
		taste_read(rd, rd->ext_base);
		return;
	}
	taste_end(rd);
}

static void
ebr_parse(bp_rdata_t *rd, udi_buf_t *b)
{
	udi_ubit8_t e[66];
	bp_u64 ext_end = add64(rd->ext_base, rd->ext_size), st, sz, nx;
	const udi_ubit8_t *p;
	int i;

	udi_buf_read(b, 446, 66, e);
	if (e[64] != 0x55 || e[65] != 0xAA) {
		udi_debug_printf("udi_blkpart: %s: EBR at %u: no signature\n",
				 rd->shown, (unsigned)rd->tlba.lo);
		taste_end(rd);
		return;
	}
	p = e;
	st = add32(rd->tlba, le32(p + 8));
	sz = u64(le32(p + 12), 0);
	if (p[4] != 0 && !zero64(sz)) {
		if (!lt64(st, rd->ext_base) && !lt64(ext_end, add64(st, sz)) &&
		    fits(rd, st, sz) && lt64(rd->tlba, st))
			cand_add(rd, (udi_ubit32_t)(5 + rd->nlog), st, sz,
				 p[4]);
		else
			udi_debug_printf("udi_blkpart: %s: logical partition "
					 "%d outside the extended one: "
					 "skipped\n", rd->shown, 5 + rd->nlog);
		rd->nlog++;
	}
	p = e + 16;
	if (!is_ext(p[4]) || le32(p + 12) == 0) {
		taste_end(rd);
		return;
	}
	nx = add32(rd->ext_base, le32(p + 8));
	if (!lt64(rd->ext_base, nx) || !lt64(nx, ext_end) ||
	    rd->nebr >= BP_MAX_EBR) {
		udi_debug_printf("udi_blkpart: %s: EBR chain ends at a bad "
				 "link\n", rd->shown);
		taste_end(rd);
		return;
	}
	for (i = 0; i < rd->nebr; i++)
		if (eq64(rd->ebr[i], nx)) {
			udi_debug_printf("udi_blkpart: %s: EBR chain loops\n",
					 rd->shown);
			taste_end(rd);
			return;
		}
	rd->ebr[rd->nebr++] = nx;
	taste_read(rd, nx);
}

static void
gpt_fail(bp_rdata_t *rd, const char *why)
{
	udi_debug_printf("udi_blkpart: %s: %s GPT: %s\n", rd->shown,
			 rd->gpt_try == 0 ? "primary" : "backup", why);
	rd->ncand = 0;
	if (rd->gpt_try == 0) {
		rd->gpt_try = 1;
		rd->tstate = T_GPT_HDR;
		taste_read(rd, rd->prim_alt_ok ? rd->prim_alt :
			   sub64(rd->blocks, u64(1, 0)));
		return;
	}
	udi_debug_printf("udi_blkpart: %s: protective MBR but no valid GPT: "
			 "no partitions\n", rd->shown);
	udi_strcpy(rd->cand_scheme, "none");
	taste_end(rd);
}

static void
gpt_hdr(bp_rdata_t *rd, udi_buf_t *b)
{
	udi_ubit8_t *h = rd->sbuf;
	udi_ubit32_t hsize, crc;
	static const udi_ubit8_t z4[4] = { 0, 0, 0, 0 };
	bp_u64 last = sub64(rd->blocks, u64(1, 0)), my, alt, ent_end;
	udi_ubit32_t nblk;

	udi_buf_read(b, 0, 92, h);
	if (udi_memcmp(h, "EFI PART", 8) != 0) {
		gpt_fail(rd, "no signature");
		return;
	}
	hsize = le32(h + 12);
	if ((le32(h + 8) >> 16) != 1 || hsize < 92 || hsize > rd->bs) {
		gpt_fail(rd, "bad revision or header size");
		return;
	}
	crc = crc32_buf(0xFFFFFFFFUL, b, 0, 16);
	crc = crc32_upd(crc, z4, 4);
	crc = crc32_buf(crc, b, 20, hsize - 20) ^ 0xFFFFFFFFUL;
	if (crc != le32(h + 16)) {
		gpt_fail(rd, "header CRC mismatch");
		return;
	}
	my = le64(h + 24);
	alt = le64(h + 32);
	if (!eq64(my, rd->tlba)) {
		gpt_fail(rd, "MyLBA is not where the header is");
		return;
	}
	if (rd->gpt_try == 0 && !zero64(alt) && !lt64(last, alt) &&
	    lt64(u64(1, 0), alt)) {
		rd->prim_alt_ok = 1;
		rd->prim_alt = alt;
	}
	rd->first_use = le64(h + 40);
	rd->last_use = le64(h + 48);
	rd->ent_lba = le64(h + 72);
	rd->ent_num = le32(h + 80);
	rd->ent_size = le32(h + 84);
	rd->ent_crc = le32(h + 88);
	if (rd->ent_size < 128 || (rd->ent_size & 127) != 0 ||
	    rd->bs % rd->ent_size != 0 || rd->ent_num == 0 ||
	    rd->ent_num > BP_MAX_GPT_ENT) {
		gpt_fail(rd, "unsupported entry array shape");
		return;
	}
	nblk = (rd->ent_num * rd->ent_size + rd->bs - 1) / rd->bs;
	ent_end = add32(rd->ent_lba, nblk);
	if (lt64(rd->last_use, rd->first_use) || !lt64(rd->last_use, last) ||
	    lt64(rd->first_use, u64(2, 0)) ||
	    zero64(rd->ent_lba) || lt64(rd->blocks, ent_end) ||
	    lt64(ent_end, rd->ent_lba)) {
		gpt_fail(rd, "usable range or entry array outside the disk");
		return;
	}
	if (lt64(rd->first_use, ent_end) &&
	    lt64(rd->ent_lba, add32(rd->last_use, 1))) {
		gpt_fail(rd, "usable range overlaps the entry array");
		return;
	}
	spoil_add(rd, rd->ent_lba, ent_end);
	rd->ent_left = rd->ent_num;
	rd->ent_idx = 0;
	rd->crc = 0xFFFFFFFFUL;
	rd->ncand = 0;
	rd->tstate = T_GPT_ENT;
	taste_read(rd, rd->ent_lba);
}

/*
 * The GPT partition name (36 UTF-16LE code units, NUL-ended if shorter)
 * as UTF-8 (META_CATALOGUE.md 1.12), cut at a character boundary to fit
 * BP_LABEL with its NUL.  Unpaired surrogates and control characters
 * become U+FFFD.
 */
static void
label_utf8(char *out, const udi_ubit8_t *u)
{
	udi_ubit32_t c, c2;
	int i, n, o = 0;

	for (i = 0; i < 36; i++) {
		c = u[2 * i] | ((udi_ubit32_t)u[2 * i + 1] << 8);
		if (c == 0)
			break;
		if (c >= 0xD800 && c < 0xDC00 && i + 1 < 36) {
			c2 = u[2 * i + 2] | ((udi_ubit32_t)u[2 * i + 3] << 8);
			if (c2 >= 0xDC00 && c2 < 0xE000) {
				c = 0x10000 + ((c - 0xD800) << 10) +
				    (c2 - 0xDC00);
				i++;
			} else
				c = 0xFFFD;
		} else if (c >= 0xD800 && c < 0xE000)
			c = 0xFFFD;
		if (c < 0x20 || (c >= 0x7F && c < 0xA0))
			c = 0xFFFD;
		n = c < 0x80 ? 1 : c < 0x800 ? 2 : c < 0x10000 ? 3 : 4;
		if (o + n > BP_LABEL - 1)
			break;
		switch (n) {
		case 1:
			out[o++] = (char)c;
			break;
		case 2:
			out[o++] = (char)(0xC0 | c >> 6);
			out[o++] = (char)(0x80 | (c & 0x3F));
			break;
		case 3:
			out[o++] = (char)(0xE0 | c >> 12);
			out[o++] = (char)(0x80 | ((c >> 6) & 0x3F));
			out[o++] = (char)(0x80 | (c & 0x3F));
			break;
		default:
			out[o++] = (char)(0xF0 | c >> 18);
			out[o++] = (char)(0x80 | ((c >> 12) & 0x3F));
			out[o++] = (char)(0x80 | ((c >> 6) & 0x3F));
			out[o++] = (char)(0x80 | (c & 0x3F));
			break;
		}
	}
	out[o] = 0;
}

static void
gpt_entry(bp_rdata_t *rd, const udi_ubit8_t *e)
{
	static const udi_ubit8_t zero[16] = { 0 };
	bp_u64 st = le64(e + 32), en = le64(e + 40);
	bp_part_t *p;

	if (udi_memcmp(e, zero, 16) == 0)
		return;				/* unused */
	if (lt64(en, st) || lt64(st, rd->first_use) ||
	    lt64(rd->last_use, en)) {
		udi_debug_printf("udi_blkpart: %s: GPT entry %u outside the "
				 "usable range: skipped\n", rd->shown,
				 (unsigned)rd->ent_idx + 1);
		return;
	}
	cand_add(rd, rd->ent_idx + 1, st, add32(sub64(en, st), 1), 0);
	if (rd->ncand == 0 || rd->cand[rd->ncand - 1].index !=
	    rd->ent_idx + 1)
		return;
	p = &rd->cand[rd->ncand - 1];
	p->is_gpt = 1;
	udi_memcpy(p->gpt_type, e, 16);
	udi_memcpy(p->gpt_guid, e + 16, 16);
	label_utf8(p->label, e + 56);
}

static void
gpt_block(bp_rdata_t *rd, udi_buf_t *b)
{
	udi_ubit32_t per = rd->bs / rd->ent_size, n, i;

	n = rd->ent_left < per ? rd->ent_left : per;
	for (i = 0; i < n; i++) {
		udi_buf_read(b, i * rd->ent_size, 128, rd->sbuf);
		rd->crc = crc32_buf(rd->crc, b, i * rd->ent_size,
				    rd->ent_size);
		gpt_entry(rd, rd->sbuf);
		rd->ent_idx++;
	}
	rd->ent_left -= n;
	if (rd->ent_left > 0) {
		taste_read(rd, add32(rd->tlba, 1));
		return;
	}
	if ((rd->crc ^ 0xFFFFFFFFUL) != rd->ent_crc) {
		gpt_fail(rd, "entry array CRC mismatch");
		return;
	}
	if (rd->gpt_try == 1)
		udi_debug_printf("udi_blkpart: %s: using the backup GPT\n",
				 rd->shown);
	udi_strcpy(rd->cand_scheme, "gpt");
	taste_end(rd);
}

static void
taste_ack(bp_rdata_t *rd, udi_status_t st)
{
	udi_buf_t *b = rd->tcb->data_buf;

	rd->tcb_busy = 0;
	if (st != UDI_OK || b == NULL || b->buf_size < rd->bs) {
		udi_debug_printf("udi_blkpart: %s: table read at %u failed "
				 "(0x%x)\n", rd->shown, (unsigned)rd->tlba.lo,
				 (unsigned)st);
		/*
		 * A medium that changed or went is a new state of the disk
		 * (the event or info that follows tastes again); any other
		 * failure says nothing about the table: keep what we have.
		 */
		if (st != UDI_X_BLK_STAT_MEDIA_CHANGED &&
		    st != UDI_X_BLK_STAT_NO_MEDIUM &&
		    st != UDI_STAT_NOT_RESPONDING)
			rd->tabort = 1;
		rd->ncand = 0;
		taste_end(rd);
		return;
	}
	switch (rd->tstate) {
	case T_MBR:	mbr_parse(rd, b); break;
	case T_EBR:	ebr_parse(rd, b); break;
	case T_GPT_HDR:	gpt_hdr(rd, b); break;
	case T_GPT_ENT:	gpt_block(rd, b); break;
	default:	taste_end(rd); break;
	}
}

static int
same_part(const bp_part_t *a, const bp_part_t *b)
{
	return eq64(a->start, b->start) && eq64(a->size, b->size) &&
	       a->index == b->index && a->mbr_type == b->mbr_type &&
	       a->is_gpt == b->is_gpt &&
	       udi_memcmp(a->gpt_type, b->gpt_type, 16) == 0 &&
	       udi_memcmp(a->gpt_guid, b->gpt_guid, 16) == 0 &&
	       udi_strcmp(a->label, b->label) == 0;
}

static void
taste_end(bp_rdata_t *rd)
{
	udi_ubit8_t matched[BP_PARTS];
	int i, j, nkeep = 0, nnew = 0, ngone = 0;

	rd->tasting = 0;
	rd->tstate = T_IDLE;
	if (rd->retaste || rd->tgen != rd->pgen || rd->tabort) {
		/*
		 * Overtaken (the disk changed or the table was written while
		 * we read it) or unreadable: change nothing.  An overtaken
		 * taste runs again at once; gen_changed stays for it.
		 */
		if (rd->tabort && !rd->retaste)
			udi_debug_printf("udi_blkpart: %s: table unreadable: "
					 "partitions kept\n", rd->shown);
		rd->tabort = 0;
		if (rd->tgen != rd->pgen)
			rd->retaste = 1;
		goto out;
	}
	udi_memset(matched, 0, sizeof matched);
	if (udi_strcmp(rd->scheme, rd->cand_scheme) != 0 && rd->first_done)
		rd->gen_changed = 1;	/* attrs of the old kids are stale */
	udi_strcpy(rd->scheme, rd->cand_scheme);
	for (i = 0; i < BP_KIDS; i++) {
		bp_kid_t *k = &rd->kids[i];

		if (!k->used || k->whole || k->gone)
			continue;
		for (j = 0; j < rd->ncand; j++)
			if (!matched[j] && !rd->gen_changed &&
			    same_part(&k->p, &rd->cand[j]))
				break;
		if (j < rd->ncand) {
			matched[j] = 1;
			nkeep++;
		} else {
			kid_gone(rd, k);
			ngone++;
		}
	}
	rd->gen_changed = 0;
	for (j = 0; j < rd->ncand; j++) {
		if (matched[j])
			continue;
		for (i = 0; i < BP_KIDS && rd->kids[i].used; i++)
			;
		if (i == BP_KIDS) {
			udi_debug_printf("udi_blkpart: %s: no room for "
					 "partition %u\n", rd->shown,
					 (unsigned)rd->cand[j].index);
			continue;
		}
		udi_memset(&rd->kids[i], 0, sizeof rd->kids[i]);
		rd->kids[i].used = 1;
		rd->kids[i].p = rd->cand[j];
		rd->kids[i].child_ID = rd->next_child_ID++;
		rd->kids[i].pgen = rd->pgen;
		nnew++;
	}
	udi_debug_printf("udi_blkpart: %s: %s, %d partitions (%d kept, %d new, "
			 "%d gone)\n", rd->shown, rd->scheme, rd->ncand, nkeep,
			 nnew, ngone);
out:
	if (!rd->first_done) {
		udi_cb_t *ev = rd->bound_cb;

		rd->first_done = 1;
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   UDI_OK);
	} else
		enum_notify(rd);
	if (rd->retaste) {
		rd->retaste = 0;
		taste_start(rd);
	}
	try_unbind_parent(rd);
}

/* ---- the data path ---------------------------------------------------------- */

static udi_status_t
kid_check(bp_rdata_t *rd, bp_kid_t *k, udi_x_blk_io_cb_t *io)
{
	bp_u64 end;
	int wr = io->op == UDI_X_BLK_OP_WRITE ||
		 io->op == UDI_X_BLK_OP_DISCARD ||
		 io->op == UDI_X_BLK_OP_WRITE_ZEROES;

	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		if (io->lba_lo || io->lba_hi || io->count || io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_READ:
	case UDI_X_BLK_OP_DISCARD:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (k->gone || rd->pgone)
		return UDI_STAT_NOT_RESPONDING;
	if (io->media_gen != 0 && io->media_gen != kid_gen(rd, k))
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (rd->pflags & UDI_X_BLK_F_NO_MEDIUM)
		return UDI_X_BLK_STAT_NO_MEDIUM;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;
	if (io->count == 0)
		return UDI_X_BLK_STAT_RANGE;
	end = add32(u64(io->lba_lo, io->lba_hi), io->count);
	if (lt64(end, u64(io->lba_lo, io->lba_hi)) ||
	    lt64(kid_blocks(rd, k), end))
		return UDI_X_BLK_STAT_RANGE;
	if ((io->op == UDI_X_BLK_OP_READ || io->op == UDI_X_BLK_OP_WRITE) &&
	    io->count > rd->pmax_xfer)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_DISCARD &&
	    !(rd->pflags & UDI_X_BLK_F_DISCARD))
		return UDI_STAT_NOT_SUPPORTED;
	if (io->op == UDI_X_BLK_OP_WRITE_ZEROES &&
	    !(rd->pflags & UDI_X_BLK_F_WRITE_ZEROES))
		return UDI_STAT_NOT_SUPPORTED;
	if ((io->op == UDI_X_BLK_OP_DISCARD ||
	     io->op == UDI_X_BLK_OP_WRITE_ZEROES) && io->count > rd->pmax_disc)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL || io->data_buf->buf_size !=
	     (udi_size_t)io->count * rd->bs))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (wr && (rd->pflags & UDI_X_BLK_F_READ_ONLY))
		return UDI_X_BLK_STAT_READ_ONLY;
	return UDI_OK;
}

static void
forward(bp_rdata_t *rd, bp_kid_t *k, udi_x_blk_io_cb_t *io)
{
	udi_x_blk_io_cb_t *p = rd->pool[--rd->npool];
	bp_u64 lba = u64(io->lba_lo, io->lba_hi);

	rd->inflight++;
	if (!k->whole && io->op != UDI_X_BLK_OP_FLUSH)
		lba = add64(lba, k->p.start);
	UDI_GCB(p)->initiator_context = io;
	p->op = io->op;
	p->flags = io->flags;
	p->reserved = 0;
	p->lba_lo = lba.lo;
	p->lba_hi = lba.hi;
	p->count = io->count;
	p->media_gen = k->whole ? io->media_gen : k->pgen;
	p->done = 0;
	p->detail = 0;
	p->data_buf = io->data_buf;
	io->data_buf = NULL;
	udi_x_blk_io_req(p);
}

static void
dispatch(bp_rdata_t *rd)
{
	while (rd->wqn > 0 && rd->npool > 0 &&
	       rd->inflight < rd->inflight_max) {
		udi_x_blk_io_cb_t *io = rd->wq[rd->wqh];
		bp_kid_t *k = kid_of(UDI_GCB(io));

		rd->wqh = (rd->wqh + 1) % BP_WAITQ;
		rd->wqn--;
		if (k->gone || rd->pgone) {
			k->outstanding--;
			io->done = 0;
			io->detail = 0;
			udi_x_blk_io_ack(io, UDI_STAT_NOT_RESPONDING);
			kid_ev_kick(rd, k);
			kid_try_unbind(rd, k);
			kid_try_free(rd, k);
			continue;
		}
		forward(rd, k, io);
	}
}

/* does [lba, lba+count) of the disk touch a table area? */
static int
spoils(bp_rdata_t *rd, udi_x_blk_io_cb_t *p)
{
	bp_u64 s = u64(p->lba_lo, p->lba_hi), e = add32(s, p->count);
	int i;

	for (i = 0; i < rd->nsp; i++)
		if (lt64(s, rd->sp_end[i]) && lt64(rd->sp_start[i], e))
			return 1;
	for (i = 0; i < rd->nebr; i++)
		if (!lt64(rd->ebr[i], s) && lt64(rd->ebr[i], e))
			return 1;
	return 0;
}

/* ---- udi_x_blk provider ops (children) ------------------------------------- */

static void
fill_info(bp_rdata_t *rd, bp_kid_t *k, udi_x_blk_info_cb_t *cb)
{
	bp_u64 n = kid_blocks(rd, k);
	udi_ubit32_t phys = 1UL << rd->pshift;
	char s[UDI_X_BLK_IDENT_LEN + 16];

	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = BP_KQD;
	cb->n_ind = 1;
	cb->instance_flags = rd->pinst & UDI_X_INST_REMOVABLE;
	cb->flags = rd->pflags | (k->gone || rd->pgone ? UDI_X_BLK_F_GONE : 0);
	cb->block_size = rd->bs;
	cb->blocks_lo = n.lo;
	cb->blocks_hi = n.hi;
	cb->media_gen = kid_gen(rd, k);
	cb->max_transfer = rd->pmax_xfer;
	cb->opt_transfer = rd->popt;
	cb->max_discard = rd->pmax_disc;
	cb->discard_gran = rd->pdgran;
	cb->phys_shift = rd->pshift;
	cb->reserved = 0;
	cb->align_offset = k->whole ? rd->palign : (udi_ubit16_t)
		((rd->palign + phys - k->p.start.lo % phys) % phys);
	kid_ident(rd, k, s, sizeof s);
	udi_memset(cb->ident, 0, sizeof cb->ident);
	udi_memcpy(cb->ident, s, udi_strlen(s) < UDI_X_BLK_IDENT_LEN - 1 ?
		   udi_strlen(s) : UDI_X_BLK_IDENT_LEN - 1);
}

static void
bp_c_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
bp_c_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);
	bp_chan_t *ch = gcb->context;
	bp_kid_t *k = kid_of(gcb);

	new_cb->context = gcb->context;
	if (k == NULL) {
		udi_cb_free(new_cb);
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	k->ev_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	k->bound = 1;
	fill_info(ch->rd, k, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
	if (k->gone)
		send_event(k, UDI_X_BLK_EV_GONE, kid_gen(ch->rd, k));
}

static void
bp_c_bind_req(udi_x_blk_info_cb_t *cb)
{
	bp_kid_t *k = kid_of(UDI_GCB(cb));

	if (k == NULL || k->bound ||
	    cb->meta_version != UDI_X_BLK_VERSION) {
		udi_status_t st = k == NULL || k->bound ?
			UDI_STAT_CANNOT_BIND : UDI_STAT_ATTR_MISMATCH;

		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, st);
		return;
	}
	udi_cb_alloc(bp_c_ev_got, UDI_GCB(cb), BP_CB_EVENT,
		     UDI_GCB(cb)->channel);
}

/* complete k's requests still waiting for a cb to the disk with st */
static void
wq_fail_kid(bp_rdata_t *rd, bp_kid_t *k, udi_status_t st)
{
	udi_x_blk_io_cb_t *mine[BP_KQD], *io;
	int i, n = rd->wqn, nm = 0;

	for (i = 0; i < n; i++) {
		io = rd->wq[rd->wqh];
		rd->wqh = (rd->wqh + 1) % BP_WAITQ;
		rd->wqn--;
		if (kid_of(UDI_GCB(io)) == k && nm < BP_KQD)
			mine[nm++] = io;
		else
			rd->wq[(rd->wqh + rd->wqn++) % BP_WAITQ] = io;
	}
	for (i = 0; i < nm; i++) {
		k->outstanding--;
		mine[i]->done = 0;
		mine[i]->detail = 0;
		udi_x_blk_io_ack(mine[i], st);
	}
}

static void
bp_c_unbind_req(udi_x_blk_info_cb_t *cb)
{
	bp_chan_t *ch = UDI_GCB(cb)->context;
	bp_kid_t *k = kid_of(UDI_GCB(cb));

	if (k == NULL) {
		udi_x_blk_unbind_ack(cb);
		return;
	}
	k->unbind_cb = cb;
	wq_fail_kid(ch->rd, k, UDI_STAT_TERMINATED);	/* 1.5 */
	kid_try_unbind(ch->rd, k);
}

static void
bp_c_info_req(udi_x_blk_info_cb_t *cb)
{
	bp_chan_t *ch = UDI_GCB(cb)->context;
	bp_kid_t *k = kid_of(UDI_GCB(cb));

	if (k == NULL) {
		udi_x_blk_info_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	fill_info(ch->rd, k, cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
bp_c_io_req(udi_x_blk_io_cb_t *io)
{
	bp_chan_t *ch = UDI_GCB(io)->context;
	bp_rdata_t *rd = ch->rd;
	bp_kid_t *k = kid_of(UDI_GCB(io));
	udi_status_t st;

	if (k == NULL)
		st = UDI_STAT_NOT_RESPONDING;
	else if (k->unbind_cb != NULL)
		st = UDI_STAT_TERMINATED;
	else if (k->outstanding >= BP_KQD || rd->wqn >= BP_WAITQ)
		st = UDI_STAT_BUSY;
	else
		st = kid_check(rd, k, io);
	if (st != UDI_OK) {
		io->done = 0;
		io->detail = 0;
		udi_x_blk_io_ack(io, st);
		return;
	}
	k->outstanding++;
	rd->wq[(rd->wqh + rd->wqn) % BP_WAITQ] = io;
	rd->wqn++;
	dispatch(rd);
}

static void
bp_c_event_res(udi_x_blk_event_cb_t *cb)
{
	bp_chan_t *ch = UDI_GCB(cb)->context;
	bp_kid_t *k = kid_of(UDI_GCB(cb));
	udi_ubit8_t ev;

	if (k == NULL) {
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	k->ev_out = 0;
	k->ev_cb = cb;
	if (k->ev_pending && k->unbind_cb == NULL) {
		ev = k->ev_pending;
		k->ev_pending = 0;
		send_event(k, ev, kid_gen(ch->rd, k));
		return;
	}
	kid_try_unbind(ch->rd, k);
	kid_try_free(ch->rd, k);
}

/* ---- udi_x_blk client ops (the disk) -------------------------------------- */

/* A disk's ident may end in its serial number, 8 hex digits.  It tells
 * two disks of one model apart, but does not belong in a log. */
static void
hide_serial(char *s)
{
	udi_size_t n = udi_strlen(s), i;

	if (n < 10 || s[n - 9] != ' ')
		return;
	for (i = n - 8; i < n; i++)
		if (!((s[i] >= '0' && s[i] <= '9') ||
		      (s[i] >= 'a' && s[i] <= 'f')))
			return;
	s[n - 9] = 0;
}

static void
store_info(bp_rdata_t *rd, udi_x_blk_info_cb_t *cb)
{
	rd->bs = cb->block_size;
	rd->pflags = cb->flags;
	rd->pgen = cb->media_gen;
	rd->pmax_xfer = cb->max_transfer;
	rd->pmax_disc = cb->max_discard;
	rd->popt = cb->opt_transfer;
	rd->pdgran = cb->discard_gran;
	rd->blocks = u64(cb->blocks_lo, cb->blocks_hi);
	rd->palign = cb->align_offset;
	rd->pqd = cb->max_req;
	rd->pinst = cb->instance_flags;
	rd->pshift = cb->phys_shift < 16 ? cb->phys_shift : 0;
	udi_memcpy(rd->ident, cb->ident, UDI_X_BLK_IDENT_LEN);
	rd->ident[UDI_X_BLK_IDENT_LEN] = 0;
	if (rd->ident[0] == 0)
		udi_strcpy(rd->ident, "disk");
	udi_strcpy(rd->shown, rd->ident);
	hide_serial(rd->shown);
	if (cb->flags & UDI_X_BLK_F_GONE)
		rd->pgone = 1;
}

static void
bp_p_channel_event_ind(udi_channel_event_cb_t *cb);

static void
bp_p_bind_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	udi_cb_t *ev = rd->bound_cb;

	rd->pcb_busy = 0;
	if (status != UDI_OK) {
		udi_debug_printf("udi_blkpart: bind to the disk failed "
				 "(0x%x)\n", (unsigned)status);
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   status);
		return;
	}
	rd->bound_parent = 1;
	store_info(rd, cb);
	rd->inflight_max = rd->pqd > 1 ? rd->pqd - 1 : 1;
	if (rd->inflight_max > BP_NIO)
		rd->inflight_max = BP_NIO;
	udi_memset(&rd->kids[0], 0, sizeof rd->kids[0]);
	rd->kids[0].used = 1;
	rd->kids[0].whole = 1;
	rd->kids[0].child_ID = 0;
	rd->next_child_ID = 1;
	taste_start(rd);		/* taste_end completes the bind */
}

static void
bp_p_unbind_ack(udi_x_blk_info_cb_t *cb)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->pcb_busy = 0;
	rd->bound_parent = 0;
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
parent_info(bp_rdata_t *rd)
{
	if (rd->pcb_busy || !rd->bound_parent) {
		rd->want_info = 1;
		return;
	}
	rd->want_info = 0;
	rd->pcb_busy = 1;
	udi_x_blk_info_req(rd->pcb);
}

static void
bp_p_info_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t old = rd->pgen;
	int i;

	rd->pcb_busy = 0;
	if (status == UDI_OK && rd->unbind_mgmt == NULL) {
		store_info(rd, cb);
		if (rd->pgone) {
			for (i = 0; i < BP_KIDS; i++)
				if (rd->kids[i].used)
					kid_gone(rd, &rd->kids[i]);
		} else if (rd->pgen != old) {
			/* a new medium: every partition is replaced */
			rd->gen_changed = 1;
			send_event(&rd->kids[0], UDI_X_BLK_EV_CHANGED,
				   rd->pgen);
			taste_start(rd);
		} else
			for (i = 0; i < BP_KIDS; i++)
				if (rd->kids[i].used && !rd->kids[i].gone)
					send_event(&rd->kids[i],
						   UDI_X_BLK_EV_CHANGED,
						   kid_gen(rd, &rd->kids[i]));
	}
	if (rd->want_info && rd->unbind_mgmt == NULL)
		parent_info(rd);
	try_unbind_parent(rd);
}

static void
bp_p_io_ack(udi_x_blk_io_cb_t *p, udi_status_t status)
{
	bp_rdata_t *rd = UDI_GCB(p)->context;
	udi_x_blk_io_cb_t *io = UDI_GCB(p)->initiator_context;
	bp_kid_t *k;
	int spoiled = 0;

	if (p == rd->tcb) {
		taste_ack(rd, status);
		return;
	}
	k = kid_of(UDI_GCB(io));
	io->done = p->done;
	io->detail = p->detail;
	io->data_buf = p->data_buf;
	p->data_buf = NULL;
	if (k->whole && status == UDI_OK && p->op != UDI_X_BLK_OP_READ &&
	    p->op != UDI_X_BLK_OP_FLUSH && spoils(rd, p))
		spoiled = 1;
	rd->pool[rd->npool++] = p;
	rd->inflight--;
	k->outstanding--;
	if (status == UDI_X_BLK_STAT_MEDIA_CHANGED ||
	    status == UDI_X_BLK_STAT_NO_MEDIUM)
		parent_info(rd);	/* the event may lag the status */
	udi_x_blk_io_ack(io, status);
	kid_ev_kick(rd, k);
	kid_try_unbind(rd, k);
	kid_try_free(rd, k);
	dispatch(rd);
	if (spoiled) {
		udi_debug_printf("udi_blkpart: %s: table area written: "
				 "tasting again\n", rd->shown);
		taste_start(rd);
	}
	try_unbind_parent(rd);
}

static void
bp_p_event_ind(udi_x_blk_event_cb_t *cb)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event == UDI_X_BLK_EV_GONE) {
		rd->pgone = 1;
		for (i = 0; i < BP_KIDS; i++)
			if (rd->kids[i].used)
				kid_gone(rd, &rd->kids[i]);
	} else if (rd->unbind_mgmt == NULL)
		parent_info(rd);
	udi_x_blk_event_res(cb);
}

/* ---- bring-up ----------------------------------------------------------------- */

static void alloc_step(bp_rdata_t *rd, udi_cb_t *gcb);

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	bp_rdata_t *rd = gcb->context;

	if (rd->kids == NULL)
		rd->kids = mem;
	else
		rd->cand = mem;
	alloc_step(rd, gcb);
}

static void
io_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bp_rdata_t *rd = gcb->context;
	udi_x_blk_io_cb_t *io = UDI_MCB(new_cb, udi_x_blk_io_cb_t);

	new_cb->context = rd;
	io->data_buf = NULL;
	if (rd->tcb == NULL)
		rd->tcb = io;
	else {
		rd->pool[rd->npool++] = io;
		rd->nio++;
	}
	alloc_step(rd, gcb);
}

static void
alloc_step(bp_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->kids == NULL)
		udi_mem_alloc(mem_got, gcb, sizeof (bp_kid_t) * BP_KIDS, 0);
	else if (rd->cand == NULL)
		udi_mem_alloc(mem_got, gcb, sizeof (bp_part_t) * BP_PARTS, 0);
	else if (rd->tcb == NULL || rd->nio < BP_NIO)
		udi_cb_alloc(io_got, gcb, BP_CB_IO,
			     UDI_GCB(rd->pcb)->channel);
	else {
		rd->pcb->meta_version = UDI_X_BLK_VERSION;
		rd->pcb->max_req = 0;
		rd->pcb->n_ind = 0;
		rd->pcb->instance_flags = 0;
		rd->pcb_busy = 1;
		udi_x_blk_bind_req(rd->pcb);
	}
}

static void
bp_p_channel_event_ind(udi_channel_event_cb_t *cb)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->pcb = UDI_MCB(cb->params.parent_bound.bind_cb,
			  udi_x_blk_info_cb_t);
	udi_strcpy(rd->ident, "disk");
	udi_strcpy(rd->shown, "disk");
	udi_strcpy(rd->scheme, "none");
	alloc_step(rd, UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------------- */

static void
try_unbind_parent(bp_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->pcb_busy || rd->tasting ||
	    rd->tcb_busy || rd->inflight > 0)
		return;
	if (!rd->bound_parent) {
		udi_mgmt_cb_t *m = rd->unbind_mgmt;

		rd->unbind_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	}
	rd->pcb_busy = 1;
	udi_x_blk_unbind_req(rd->pcb);
}

static void
bp_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
bp_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->retaste = 0;
	try_unbind_parent(rd);
}

static void
bp_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	bp_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (rd->kids != NULL) {
		for (i = 0; i < BP_KIDS; i++)
			if (rd->kids[i].used && rd->kids[i].ev_cb != NULL)
				udi_cb_free(UDI_GCB(rd->kids[i].ev_cb));
		udi_mem_free(rd->kids);
		rd->kids = NULL;
	}
	if (rd->cand != NULL) {
		udi_mem_free(rd->cand);
		rd->cand = NULL;
	}
	while (rd->npool > 0) {
		udi_x_blk_io_cb_t *p = rd->pool[--rd->npool];

		if (p->data_buf != NULL)
			udi_buf_free(p->data_buf);
		udi_cb_free(UDI_GCB(p));
	}
	if (rd->tcb != NULL) {
		if (rd->tcb->data_buf != NULL)
			udi_buf_free(rd->tcb->data_buf);
		udi_cb_free(UDI_GCB(rd->tcb));
		rd->tcb = NULL;
	}
	/* the parent bind cb is ours once bound (cloud/sdmmc; BLK_STATUS
	 * open decision 6) */
	if (rd->pcb != NULL && !rd->pcb_busy) {
		udi_cb_free(UDI_GCB(rd->pcb));
		rd->pcb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------- */

static udi_mgmt_ops_t bp_mgmt_ops = {
	bp_usage_ind,
	bp_enumerate_req,
	bp_devmgmt_req,
	bp_final_cleanup_req
};

static udi_x_blk_client_ops_t bp_parent_ops = {
	bp_p_channel_event_ind,
	bp_p_bind_ack,
	bp_p_unbind_ack,
	bp_p_info_ack,
	bp_p_io_ack,
	bp_p_event_ind
};

static udi_x_blk_provider_ops_t bp_child_ops = {
	bp_c_channel_event_ind,
	bp_c_bind_req,
	bp_c_unbind_req,
	bp_c_info_req,
	bp_c_io_req,
	bp_c_event_res
};

static const udi_ubit8_t bp_flags[6] = { 0 };

static udi_primary_init_t bp_primary_init = {
	&bp_mgmt_ops,
	bp_flags,
	0,
	BP_N_ATTRS,
	sizeof (bp_rdata_t),
	0,
	0
};

static udi_ops_init_t bp_ops_init_list[] = {
	{ BP_OPS_PARENT, BP_META, UDI_X_BLK_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bp_parent_ops, bp_flags },
	{ BP_OPS_CHILD, BP_META, UDI_X_BLK_PROVIDER_OPS_NUM,
	  sizeof (bp_chan_t), (udi_ops_vector_t *)&bp_child_ops, bp_flags },
	{ 0 }
};

static udi_cb_init_t bp_cb_init_list[] = {
	{ 1, BP_META, UDI_X_BLK_INFO_CB_NUM, 0, 0, NULL },
	{ BP_CB_IO, BP_META, UDI_X_BLK_IO_CB_NUM, 0, 0, NULL },
	{ BP_CB_EVENT, BP_META, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&bp_primary_init,
	NULL,
	bp_ops_init_list,
	bp_cb_init_list,
	NULL,
	NULL
};
