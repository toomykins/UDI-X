/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A small synchronous 9P2000.L client over the shared GIO client. */
#ifndef P9_H
#define P9_H

#include "mk.h"

enum {
	TGETATTR = 24, TSETATTR = 26, TREADDIR = 40, TFSYNC = 50, TMKDIR = 72,
	TRENAMEAT = 74, TUNLINKAT = 76, TVERSION = 100, TATTACH = 104,
	TFLUSH = 108, TWALK = 110, TREAD = 116, TWRITE = 118, TCLUNK = 120,
	TLOPEN = 12, TLCREATE = 14, RLERROR = 7
};

/* Build a message: p9_begin(), then the fields, then p9_end() for its length. */
extern mk_u8 p9_msg[];			/* room for the longest message */
void	p9_begin(unsigned type, unsigned tag);
void	p9_16(unsigned v);
void	p9_32(mk_u32 v);
void	p9_64(mk_u64 v);
void	p9_str(const char *s);
unsigned p9_end(void);
mk_u64	p9_get(const mk_u8 *p, int bytes);	/* little-endian */

/* Send p9_msg and wait. The reply replaces it. 0 for a reply of type + 1, else
 * the server's error number, or P9_STATUS plus the driver's UDI status. */
#define P9_STATUS	0x10000U
unsigned p9_call(int unit);

/* The same for whole requests. */
unsigned p9_attach(int unit, mk_u32 fid);	/* Tversion and Tattach */
unsigned p9_walk(int unit, mk_u32 fid, mk_u32 newfid, const char *path);
unsigned p9_open(int unit, mk_u32 fid, mk_u32 flags);
unsigned p9_create(int unit, mk_u32 fid, const char *name, mk_u32 mode);
unsigned p9_clunk(int unit, mk_u32 fid);
void	p9_make_read(unsigned type, unsigned tag, mk_u32 fid, mk_u64 at, mk_u32 count);

#endif
