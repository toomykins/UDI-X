/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_RNG_H
#define MK_RNG_H

/* Test client for one entropy device. One transfer at a time. */
struct mk_rng_result {
	int ok;			/* acknowledged */
	int unsupported;	/* refused with UDI_STAT_NOT_SUPPORTED */
	unsigned status;	/* the UDI status */
	unsigned long size;	/* buf_size when the driver returned the buffer */
};

/* 1 once a client is bound to the driver. */
int mk_rng_ready(void);

/* Send a GIO READ or WRITE with a len-byte buffer (none if len is 0).
 * The buffer holds in[0..len + guard), but the driver is only given len
 * bytes: the guard bytes stay stored behind its end. On completion all
 * len + guard bytes are copied to out. in and out must stay valid until
 * then. 0 if queued, -1 if not bound or busy. */
int mk_rng_start(int write, const void *in, void *out, unsigned long len,
		 unsigned long guard);

/* 1 and the result once the transfer has completed, else 0. */
int mk_rng_done(struct mk_rng_result *result);

#endif
