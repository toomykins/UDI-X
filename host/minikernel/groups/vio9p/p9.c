/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "mk.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "v9p_gio.h"
#include "p9.h"

#define MS	10000UL

mk_u8 p9_msg[V9P_MSIZE + 16];
static unsigned at;

static void
put(mk_u64 v, int bytes)
{
	while (bytes-- > 0 && at < sizeof p9_msg) {
		p9_msg[at++] = (mk_u8)v;
		v >>= 8;
	}
}

void p9_16(unsigned v) { put(v, 2); }
void p9_32(mk_u32 v) { put(v, 4); }
void p9_64(mk_u64 v) { put(v, 8); }

void
p9_begin(unsigned type, unsigned tag)
{
	memset(p9_msg, 0xEE, sizeof p9_msg);	/* no old reply can be taken for a new one */
	at = 4;
	put(type, 1);
	put(tag, 2);
}

void
p9_str(const char *s)
{
	unsigned i, n = 0;

	while (s[n])
		n++;
	put(n, 2);
	for (i = 0; i < n; i++)
		put((mk_u8)s[i], 1);
}

unsigned
p9_end(void)
{
	unsigned len = at;

	at = 0;
	put(len, 4);
	return len;
}

mk_u64
p9_get(const mk_u8 *p, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

unsigned
p9_call(int unit)
{
	unsigned type = p9_msg[4], tag = p9_msg[5] | (unsigned)p9_msg[6] << 8, st;
	unsigned long actual;
	mk_u64 end = mk_ticks + MS;

	if (mk_gio_start(unit, 0, V9P_OP_RPC, 0, p9_msg, V9P_MSIZE) != 0)
		return P9_STATUS + 0xFFFF;
	while (!mk_gio_done(unit, 0, &st, &actual)) {
		if (mk_ticks > end)
			return P9_STATUS + 0xFFFE;
		if (!mk_udi_poll())
			mk_idle();
	}
	if (st != UDI_OK)
		return P9_STATUS + st;
	if (actual != p9_get(p9_msg, 4) || p9_get(p9_msg + 5, 2) != tag)
		return P9_STATUS + 0xFFFD;
	if (p9_msg[4] == RLERROR)
		return (unsigned)p9_get(p9_msg + 7, 4);
	return p9_msg[4] == type + 1 ? 0 : P9_STATUS + 0xFFFC;
}

/* ---- requests ------------------------------------------------------------------ */

unsigned
p9_attach(int unit, mk_u32 fid)
{
	unsigned st;

	p9_begin(TVERSION, 0xFFFF);
	p9_32(1UL << 20);			/* the driver has to lower it */
	p9_str("9P2000.L");
	(void)p9_end();
	st = p9_call(unit);
	if (st != 0)
		return st;
	if (p9_get(p9_msg + 7, 4) != V9P_MSIZE || p9_get(p9_msg + 11, 2) != 8 ||
	    memcmp(p9_msg + 13, "9P2000.L", 8) != 0)
		return P9_STATUS + 0xFFFB;
	p9_begin(TATTACH, 1);
	p9_32(fid);
	p9_32(0xFFFFFFFF);			/* no authentication */
	p9_str("root");
	p9_str("");
	p9_32(0);
	(void)p9_end();
	return p9_call(unit);
}

unsigned
p9_walk(int unit, mk_u32 fid, mk_u32 newfid, const char *path)
{
	unsigned count, names = 0, st;
	const char *s;
	char name[32];
	int i;

	for (s = path; *s; s++)
		names += s == path || s[-1] == '/';
	p9_begin(TWALK, 2);
	p9_32(fid);
	p9_32(newfid);
	p9_16(names);
	for (s = path; *s; s += *s == '/') {
		for (i = 0; *s && *s != '/' && i < 31; s++)
			name[i++] = *s;
		name[i] = 0;
		p9_str(name);
	}
	(void)p9_end();
	st = p9_call(unit);
	count = (unsigned)p9_get(p9_msg + 7, 2);
	return st != 0 ? st : count == names ? 0 : P9_STATUS + 0xFFFA;
}

unsigned
p9_open(int unit, mk_u32 fid, mk_u32 flags)
{
	p9_begin(TLOPEN, 3);
	p9_32(fid);
	p9_32(flags);
	(void)p9_end();
	return p9_call(unit);
}

unsigned
p9_create(int unit, mk_u32 fid, const char *name, mk_u32 mode)
{
	p9_begin(TLCREATE, 4);
	p9_32(fid);
	p9_str(name);
	p9_32(2);				/* read and write */
	p9_32(mode);
	p9_32(0);
	(void)p9_end();
	return p9_call(unit);
}

unsigned
p9_clunk(int unit, mk_u32 fid)
{
	p9_begin(TCLUNK, 5);
	p9_32(fid);
	(void)p9_end();
	return p9_call(unit);
}

void
p9_make_read(unsigned type, unsigned tag, mk_u32 fid, mk_u64 where, mk_u32 count)
{
	p9_begin(type, tag);
	p9_32(fid);
	p9_64(where);
	p9_32(count);
	(void)p9_end();
}
