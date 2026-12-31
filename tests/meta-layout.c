/*
 * tests/meta-layout.c -- marshallability check of the project
 * metalanguages (META_CATALOGUE.md Part 3).
 *
 * Built and run by tests/meta-layout.sh, once per meta, linked with the
 * meta's own library (meta/<name>/udi_x_<name>.c) and a generated table
 * of its control-block sizes.  For every op template of every ops vector
 * it walks the visible and marshal layouts and checks:
 *   - only marshallable layout codes appear: fixed-size scalars, INDEX,
 *     STATUS, BUF (the one pointer a cb may hold), CHANNEL/ORIGIN
 *     handles, nested INLINE_TYPED/ARRAY with a bounded count.
 *     INLINE_UNTYPED, INLINE_DRIVER_TYPED, MOVABLE_* and CB are refused
 *     (META_CATALOGUE.md 1.7, 1.11);
 *   - the visible layout, laid out with C natural alignment and padded
 *     to udi_cb_t's alignment, has exactly the size of the cb struct
 *     after its udi_cb_t (the layout follows the struct field by field;
 *     a missing trailing field smaller than the padding is not caught,
 *     acceptable: a 32-bit build would narrow it);
 *   - the visible part is at most 4000 bytes (UDI_MIN_ALLOC_LIMIT);
 *   - if the meta has a return/replay table (udi_x_<name>_ret_tbl), every
 *     op with a completion (req, ind) has a row whose return op matches
 *     the template's completion op, every row names a real op, and
 *     BY_KEY rows have keys.
 * It also prints, per op, the packed wire size (layout order, no
 * padding; a buffer counted as its descriptor only) and every buffer's
 * preserve triple, so a buffer that travels both ways is visible.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* the generated part (meta_layout_gen.c) provides these */
struct ml_cb {
	int		num;
	unsigned long	vis_size;	/* sizeof(cb) - sizeof(udi_cb_t) */
	const char	*name;
};
struct ml_op_tmpl {			/* mirror of udi_mei_op_template_t */
	const char	*op_name;
	unsigned char	op_category, op_flags, meta_cb_num;
	unsigned char	completion_ops_num, completion_vec_idx;
	unsigned char	exception_ops_num, exception_vec_idx;
	void		*direct_stub, *backend_stub;
	const unsigned char *visible_layout, *marshal_layout;
};
struct ml_vec {
	unsigned char	meta_ops_num, relationship;
	const struct ml_op_tmpl *list;
};
struct ml_ret {				/* mirror of udi_x_ret_entry_t */
	unsigned char	ops_num, op_idx, ret_ops_num, ret_idx;
	unsigned char	synth, replay;
	unsigned short	key_off;
	unsigned char	n_keys;
	const unsigned char *keys;
	const unsigned char *groups;
	unsigned short	inst_off;
	unsigned char	inst_len;
};
extern const char *ml_meta_name;
extern const struct ml_cb ml_cbs[];
extern const void *ml_vecs_p;		/* udi_meta_info's vector list */
extern const void *ml_ret_p;		/* the ret table, NULL if none */
static const struct ml_vec *ml_vecs;
static const struct ml_ret *ml_ret_tbl;
static const unsigned long ml_ptr_size = sizeof(void *);

static int nfail;
static const char *cur_op;

static void
fail(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	printf("FAIL %s %s: ", ml_meta_name, cur_op ? cur_op : "-");
	vprintf(fmt, ap);
	printf("\n");
	va_end(ap);
	nfail++;
}

struct walk {
	unsigned long	off;		/* C-aligned offset */
	unsigned long	align;		/* max alignment seen */
	unsigned long	packed;		/* packed wire bytes */
	int		nbuf;
	char		bufs[256];	/* preserve triples, for the report */
};

static void
place(struct walk *w, unsigned long sz, unsigned long al, unsigned long wire)
{
	w->off = (w->off + al - 1) / al * al + sz;
	if (al > w->align)
		w->align = al;
	w->packed += wire;
}

/* walks one layout (until its END); returns the position after the END */
static const unsigned char *
walk(const unsigned char *l, struct walk *w, int depth)
{
	unsigned char c;
	unsigned long p = ml_ptr_size;

	if (depth > 4) {
		fail("layout nested too deep");
		return l;
	}
	while ((c = *l++) != 0) {
		switch (c) {
		case 1: case 2: case 7: case 20:	/* u8 s8 bool index */
			place(w, 1, 1, 1); break;
		case 3: case 4:
			place(w, 2, 2, 2); break;
		case 5: case 6: case 8:			/* u32 s32 status */
			place(w, 4, 4, 4); break;
		case 30: case 32:			/* channel, origin */
			place(w, p, p, 4); break;	/* env-translated */
		case 40: {				/* BUF off mask match */
			char t[32];
			sprintf(t, "%s(%u,0x%x,0x%x)", w->nbuf ? " " : "",
				l[0], l[1], l[2]);
			/* UDI 1.01: mask 0 means "always preserved", whatever
			   the match; a nonzero match with mask 0 is a "never"
			   written wrongly (use UDI_X_DL_BUF_NEVER) */
			if (l[1] == 0 && l[2] != 0)
				fail("BUF preserve (%u,0,0x%x): mask 0 means "
				     "always; use UDI_X_DL_BUF_NEVER", l[0], l[2]);
			if (strlen(w->bufs) + strlen(t) < sizeof(w->bufs))
				strcat(w->bufs, t);
			w->nbuf++;
			l += 3;
			place(w, p, p, 8);	/* descriptor; bytes follow */
			break;
		}
		case 52: {				/* ARRAY n elem END */
			struct walk e;
			unsigned long n = *l++, i;
			memset(&e, 0, sizeof(e));
			l = walk(l, &e, depth + 1);
			if (n == 0)
				fail("ARRAY with count 0");
			e.off = (e.off + e.align - 1) / e.align * e.align;
			/* env/common aligns the array to its whole size;
			   C aligns it to the element: we check against C */
			for (i = 0; i < n; i++)
				place(w, e.off, e.align ? e.align : 1, e.packed);
			w->nbuf += e.nbuf;
			break;
		}
		case 50: {				/* INLINE_TYPED */
			struct walk e;
			memset(&e, 0, sizeof(e));
			l = walk(l, &e, depth + 1);
			place(w, p, p, e.packed);
			fail("INLINE_TYPED (a pointer in the cb; use a BUF "
			     "or inline the fields)");
			break;
		}
		case 41: case 42: case 43: case 44: case 51:
			fail("layout code %u is a raw/movable pointer", c);
			if (c == 51) {
				struct walk e;
				memset(&e, 0, sizeof(e));
				l = walk(l, &e, depth + 1);
			}
			place(w, p, p, 0);
			break;
		default:
			fail("unknown layout code %u", c);
			return l;
		}
	}
	return l;
}

static const struct ml_cb *
find_cb(int num)
{
	const struct ml_cb *c;
	for (c = ml_cbs; c->name; c++)
		if (c->num == num)
			return c;
	return NULL;
}

static const struct ml_op_tmpl *
find_op(int ops_num, int idx)
{
	const struct ml_vec *v;
	int i;
	for (v = ml_vecs; v->meta_ops_num; v++) {
		if (v->meta_ops_num != ops_num)
			continue;
		for (i = 0; v->list[i].op_name; i++)
			if (i + 1 == idx)	/* index 0 = channel_event_ind */
				return &v->list[i];
	}
	return NULL;
}

static const struct ml_ret *
find_ret(int ops_num, int idx)
{
	const struct ml_ret *r;
	if (!ml_ret_tbl)
		return NULL;
	for (r = ml_ret_tbl; r->ops_num; r++)
		if (r->ops_num == ops_num && r->op_idx == idx)
			return r;
	return NULL;
}

int
main(void)
{
	const struct ml_vec *v;
	const struct ml_ret *r;
	int i, nops = 0;
	unsigned long maxvis = 0, maxwire = 0;

	ml_vecs = (const struct ml_vec *)ml_vecs_p;
	ml_ret_tbl = (const struct ml_ret *)ml_ret_p;

	for (v = ml_vecs; v->meta_ops_num; v++) {
		for (i = 0; v->list[i].op_name; i++) {
			const struct ml_op_tmpl *t = &v->list[i];
			const struct ml_cb *cb = find_cb(t->meta_cb_num);
			struct walk vw, mw;
			unsigned long vis;

			cur_op = t->op_name;
			nops++;
			memset(&vw, 0, sizeof(vw));
			memset(&mw, 0, sizeof(mw));
			walk(t->visible_layout, &vw, 0);
			walk(t->marshal_layout, &mw, 0);
			/* the cb struct is padded to udi_cb_t's (pointer)
			   alignment, so round the layout the same way */
			{
				unsigned long a = vw.align > ml_ptr_size ?
					vw.align : ml_ptr_size;
				vis = (vw.off + a - 1) / a * a;
			}
			if (!cb)
				fail("cb number %u has no *_CB_NUM/*_cb_t pair",
				     t->meta_cb_num);
			else if (vis != cb->vis_size)
				fail("visible layout is %lu bytes, %s is %lu",
				     vis, cb->name, cb->vis_size);
			if (vis > 4000)
				fail("visible part %lu bytes > 4000", vis);
			if (vis > maxvis)
				maxvis = vis;
			if (vw.packed + mw.packed > maxwire)
				maxwire = vw.packed + mw.packed;
			/* completion consistency with the return table */
			if (ml_ret_tbl && (t->op_category == 1 ||
			    t->op_category == 4 || t->op_category == 6)) {
				r = find_ret(v->meta_ops_num, i + 1);
				if (!r)
					fail("no return-table row");
				else if (r->replay == 2 && (r->key_off >= vis ||
				    r->inst_off + r->inst_len > vis))
					fail("replay key/instance outside the "
					     "%lu-byte visible part", vis);
				else if (t->completion_ops_num &&
				    (r->ret_ops_num != t->completion_ops_num ||
				     r->ret_idx != t->completion_vec_idx))
					fail("return table says %u/%u, template "
					     "%u/%u", r->ret_ops_num, r->ret_idx,
					     t->completion_ops_num,
					     t->completion_vec_idx);
			}
			printf("op   %s %-34s cb %u vis %4lu wire %4lu+%lu%s%s\n",
			       ml_meta_name, t->op_name, t->meta_cb_num, vis,
			       vw.packed, mw.packed, vw.nbuf ? " bufs " : "",
			       vw.bufs);
		}
	}
	cur_op = NULL;
	if (ml_ret_tbl) {
		for (r = ml_ret_tbl; r->ops_num; r++) {
			if (!find_op(r->ops_num, r->op_idx))
				fail("return-table row %u/%u names no op",
				     r->ops_num, r->op_idx);
			if (r->ret_ops_num && !find_op(r->ret_ops_num,
			    r->ret_idx))
				fail("return-table row %u/%u returns via "
				     "%u/%u: no such op", r->ops_num,
				     r->op_idx, r->ret_ops_num, r->ret_idx);
			if (r->replay == 2 && (!r->n_keys || !r->keys))
				fail("row %u/%u: BY_KEY without keys",
				     r->ops_num, r->op_idx);
			if (r->replay != 2 && (r->groups || r->inst_len))
				fail("row %u/%u: groups/instance without BY_KEY",
				     r->ops_num, r->op_idx);
			if (r->inst_len > 8)
				fail("row %u/%u: instance key over 8 bytes",
				     r->ops_num, r->op_idx);
			if (r->replay > 2 || r->synth > 1)
				fail("row %u/%u: bad replay/synth value",
				     r->ops_num, r->op_idx);
		}
	} else {
		fail("no return/replay table (udi_x_<name>_ret_tbl)");
	}
	printf("%s %s: %d ops, largest visible cb %lu bytes, largest "
	       "packed record %lu bytes, %s\n", nfail ? "FAIL" : "ok  ",
	       ml_meta_name, nops, maxvis, maxwire,
	       ml_ret_tbl ? "return table present" : "no return table");
	return nfail ? 1 : 0;
}
