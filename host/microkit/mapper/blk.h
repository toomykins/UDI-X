/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What the two ends of a disk (blk_sddf.c and its client) must agree on besides
 * sDDF's headers: the length of the queues, and a command channel for the test. The
 * commands are our own and no part of sDDF. A client that only uses the disk does
 * not need them.
 */
#ifndef BLK_H
#define BLK_H

#include <stdint.h>

#define BLK_QUEUE	16U		/* entries in each queue, a power of two */

/* Each is answered with a new struct blk_state. */
enum blk_op {
	BLK_STATE,
	BLK_UNLOAD,			/* unbind the driver, once it has the first
					 * of the waiting requests */
	BLK_LOAD			/* bind it again */
};

struct blk_state {
	uint32_t result;		/* of the command, 0: good */
	uint32_t bound;			/* devices that the driver is bound to */
	uint32_t taken, answered;	/* requests since the start */
	uint32_t refused;		/* because they were not valid */
	uint32_t protected;		/* by the driver: the disk is read-only */
	uint32_t failed;		/* for another reason */
	uint32_t most;			/* waiting at a time, since the last command */
	uint32_t lies;			/* times that a client's index was impossible */
	uint32_t outstanding;		/* requests when the last unbind began */
	uint32_t interrupts, unclaimed;
	uint32_t blocked;		/* waits of the environment that left the CPU */
	uint32_t heap, stack;		/* bytes in use, the most bytes in use */
};

struct blk_control {
	uint32_t asked, answered;	/* commands so far */
	uint32_t op;			/* the last one */
	struct blk_state state;		/* with the last answer */
};

/* What one PD wrote before blk_set() is there for the other after blk_get(). */
static inline uint32_t
blk_get(const uint32_t *p)
{
	return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static inline void
blk_set(uint32_t *p, uint32_t v)
{
	__atomic_store_n(p, v, __ATOMIC_RELEASE);
}

#endif
