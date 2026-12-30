/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef SND_COMMON_H
#define SND_COMMON_H

/* What the three boots share. */
#include <udi.h>
#include <udi_x_audio.h>
#include "group.h"
#include "mk_udi.h"
#include "client.h"

#define TIMEOUT		8000		/* ms, more than the driver's own limits */
#define NO_ANSWER	0xFFFFU		/* no UDI status */
#define HZ48		48000U

void	play_tests(void);		/* test.c */
void	capture_tests(void);		/* capture.c */
void	fault_tests(void);		/* faults.c */

typedef struct tap tap_t;

/* ---- requests ------------------------------------------------------------- */
void	step(void);			/* a bit of UDI, or time passes */
/* Send and wait. The answer replaces *cb. */
unsigned call(int unit, int kind, void *cb);
/* Wait for a request sent before. */
unsigned answer(int unit, int kind, void *cb);
unsigned bind(int unit, udi_x_audio_bind_cb_t *b);
int	idle(int unit, int kind);	/* 1: no answer is there yet */

typedef struct {
	int unit;
	unsigned endpoint, format, channels, rate, frames, periods, flags;
	/* after opening */
	unsigned stream, bytes;		/* bytes: of a period */
	/* after each stream request */
	unsigned long position;
	unsigned xruns;
} pcm_t;
unsigned open_pcm(pcm_t *p);
void	send_op(pcm_t *p, int kind, unsigned op);
unsigned answer_op(pcm_t *p, int kind);
unsigned pcm_op(pcm_t *p, unsigned op);		/* send_op and answer_op */
/* Send START with INTx off, and run UDI until the device has it. The driver does
 * not know yet, nor of any period, until tap_intx(t, 1) and UDI run again. */
int	start_unseen(const tap_t *t, pcm_t *p);
/* 1 if the next data request that comes back has these. It waits. */
int	returned(pcm_t *p, unsigned tag, unsigned status, unsigned frames,
		 unsigned flags, unsigned long position);
/* 1 if the next event is this one. It waits. */
int	event(int unit, unsigned type, unsigned id, int value0, snd_event_t *e);
int	no_event(int unit);
/* A check with its name: mk_pass or mk_fail with the line of the source. */
#define CHECK(ok, ...) \
	((ok) ? mk_pass(__VA_ARGS__) : (mk_printf("%s:%d\n", __FILE__, __LINE__), \
					mk_fail(__VA_ARGS__)))
/* A condition inside a check: 1, or says where it went wrong. */
#define REQUIRE(ok) \
	do { \
		if (!(ok)) { \
			mk_printf("not true, %s:%d: %s\n", __FILE__, __LINE__, #ok); \
			return 0; \
		} \
	} while (0)

/* ---- the device, behind the driver's back ---------------------------------- */
struct tap {
	const mk_pci_dev_t *dev;
	volatile mk_u8 *common, *config;
};
typedef struct {
	unsigned size;
	volatile mk_u8 *desc, *avail, *used;
} ring_t;
int	tap(tap_t *t, int n);			/* the nth virtio-sound-pci */
ring_t	tap_ring(const tap_t *t, unsigned queue);
#define AVAIL_IDX(r)	(*(volatile mk_u16 *)((r)->avail + 2))
#define USED_IDX(r)	(*(volatile mk_u16 *)((r)->used + 2))
/* Entry idx of the used ring: le32 id, le32 length. */
#define USED_ENTRY(r, idx)	((volatile mk_u32 *)((r)->used + 4 + 8 * ((idx) % (r)->size)))
/* Descriptor n of the chain that starts at head: its memory and length. */
volatile mk_u8 *tap_part(const ring_t *r, unsigned head, unsigned n, unsigned *len);
unsigned tap_head(const ring_t *r, unsigned idx);	/* of entry idx in avail */
/* INTx off: the driver sees the rings only when its timer looks, every 50 ms. */
void	tap_intx(const tap_t *t, int on);
unsigned tap_status(const tap_t *t);			/* device_status */
/* Wait without running UDI until the device has used entry idx. */
int	tap_used(const ring_t *r, unsigned idx);

mk_u32	get32(const volatile mk_u8 *p);
void	set32(volatile mk_u8 *p, mk_u32 v);
int	filled(const mk_u8 *p, unsigned value, unsigned long size);

#endif
