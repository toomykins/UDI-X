/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * drivers/udi_uhid/hidmouse.h -- where a mouse puts its buttons, X, Y and
 * wheel, from its report descriptor (HID 1.11 6.2.2).  The boot report has
 * no defined place for a wheel, and some mice (Logitech M500) leave it out
 * there, so a mouse we understand stays in report protocol.
 */
#define HM_BUTTONS	3
#define HM_IDS		8	/* report IDs followed */
#define HM_USAGES	16	/* usages kept per main item */
#define HM_PUSH		4

typedef struct {
	udi_ubit16_t	bit;		/* from the start of the report */
	udi_ubit8_t	size;		/* bits, 0: absent */
	udi_ubit8_t	id;
} hm_field_t;

typedef struct {
	hm_field_t	x, y, wheel, button[HM_BUTTONS];
	udi_ubit8_t	id;		/* 0: no report IDs */
	udi_ubit16_t	bytes;		/* the whole report, its ID included */
} hm_layout_t;

typedef struct {
	udi_ubit32_t	page, size, count;
	udi_ubit8_t	id;
} hm_global_t;

/* a field of 1 to 16 bits; sign-extended if `sign` */
static udi_sbit32_t
hm_get(const udi_ubit8_t *d, const hm_field_t *f, int sign)
{
	udi_ubit32_t v = 0, b;
	unsigned i;

	for (i = 0; i < f->size; i++) {
		b = (udi_ubit32_t)f->bit + i;
		v |= (udi_ubit32_t)((d[b >> 3] >> (b & 7)) & 1) << i;
	}
	if (sign && (v >> (f->size - 1)) != 0)
		return (udi_sbit32_t)v - ((udi_sbit32_t)1 << f->size);
	return (udi_sbit32_t)v;
}

static void
hm_take(hm_field_t *f, const hm_global_t *g, udi_ubit32_t bit)
{
	if (f->size != 0)
		return;			/* the first one counts */
	f->bit = (udi_ubit16_t)bit;
	f->size = (udi_ubit8_t)g->size;
	f->id = g->id;
}

/* TRUE if the descriptor names relative X and Y we can read */
static udi_boolean_t
hm_parse(const udi_ubit8_t *d, udi_size_t n, udi_ubit32_t max_bytes,
	 hm_layout_t *l)
{
	udi_ubit32_t usage[HM_USAGES], bits[HM_IDS], v, u, umin = 0, umax = 0;
	udi_ubit8_t ids[HM_IDS];
	hm_global_t g, stack[HM_PUSH];
	udi_size_t o = 0, sz;
	unsigned nu = 0, nid = 1, cur = 0, sp = 0, i, k;
	udi_boolean_t range = FALSE;
	udi_ubit8_t b;

	udi_memset(l, 0, sizeof *l);
	udi_memset(&g, 0, sizeof g);
	ids[0] = 0;
	bits[0] = 0;
	while (o < n) {
		b = d[o];
		if (b == 0xFE)
			return FALSE;	/* long items: none are defined */
		sz = (b & 3) == 3 ? 4 : (udi_size_t)(b & 3);
		if (o + 1 + sz > n)
			return FALSE;
		for (v = 0, i = 0; i < sz; i++)
			v |= (udi_ubit32_t)d[o + 1 + i] << (8 * i);
		o += 1 + sz;
		switch (b & 0xFC) {
		case 0x04: g.page = v; break;
		case 0x74: g.size = v; break;
		case 0x94: g.count = v; break;
		case 0x84:			/* Report ID */
			if (v == 0 || v > 255)
				return FALSE;
			g.id = (udi_ubit8_t)v;
			for (cur = 0; cur < nid && ids[cur] != g.id; cur++)
				;
			if (cur == nid) {
				if (nid == HM_IDS)
					return FALSE;
				ids[nid] = g.id;
				bits[nid++] = 8;	/* the ID byte */
			}
			break;
		case 0xA4:			/* Push */
			if (sp == HM_PUSH)
				return FALSE;
			stack[sp++] = g;
			break;
		case 0xB4:			/* Pop */
			if (sp == 0)
				return FALSE;
			g = stack[--sp];
			for (cur = 0; cur < nid - 1 && ids[cur] != g.id; cur++)
				;
			break;
		case 0x08:			/* Usage */
			if (nu < HM_USAGES)
				usage[nu++] = sz == 4 ? v : g.page << 16 | v;
			break;
		case 0x18:			/* Usage Minimum */
			umin = sz == 4 ? v : g.page << 16 | v;
			range = TRUE;
			break;
		case 0x28:			/* Usage Maximum */
			umax = sz == 4 ? v : g.page << 16 | v;
			break;
		case 0x80:			/* Input */
			if (g.size > 32 || g.count > max_bytes * 8 ||
			    bits[cur] + g.size * g.count > max_bytes * 8)
				return FALSE;
			/* data, variable; no usages: padding */
			for (i = 0; (v & 3) == 2 && i < g.count; i++) {
				if (range)
					u = umin + i > umax ? umax : umin + i;
				else if (nu != 0)
					u = usage[i < nu ? i : nu - 1];
				else
					break;
				k = bits[cur] + i * g.size;
				if (g.size == 1 &&
				    u > (udi_ubit32_t)PAGE_BUTTON << 16 &&
				    u <= ((udi_ubit32_t)PAGE_BUTTON << 16) +
					 HM_BUTTONS)
					hm_take(&l->button[(u & 3) - 1], &g, k);
				if (!(v & 4) || g.size < 2 || g.size > 16)
					continue;
				if (u == ((udi_ubit32_t)PAGE_GDESKTOP << 16 | GD_X))
					hm_take(&l->x, &g, k);
				if (u == ((udi_ubit32_t)PAGE_GDESKTOP << 16 | GD_Y))
					hm_take(&l->y, &g, k);
				if (u == ((udi_ubit32_t)PAGE_GDESKTOP << 16 |
					  GD_WHEEL))
					hm_take(&l->wheel, &g, k);
			}
			bits[cur] += g.size * g.count;
			/* FALLTHROUGH */
		case 0x90: case 0xB0: case 0xA0: case 0xC0:
			nu = 0;			/* a main item ends the locals */
			umin = umax = 0;
			range = FALSE;
			break;
		default:
			break;
		}
	}
	/* one report must carry both axes; with IDs, every field has one */
	if (l->x.size == 0 || l->y.size == 0 || l->x.id != l->y.id ||
	    (nid > 1 && (bits[0] != 0 || l->x.id == 0)))
		return FALSE;
	l->id = l->x.id;
	if (l->wheel.id != l->id)
		l->wheel.size = 0;
	for (i = 0; i < HM_BUTTONS; i++)
		if (l->button[i].id != l->id)
			l->button[i].size = 0;
	for (cur = 0; ids[cur] != l->id; cur++)
		;
	l->bytes = (udi_ubit16_t)((bits[cur] + 7) / 8);
	return TRUE;
}
