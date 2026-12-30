/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef SND_CLIENT_H
#define SND_CLIENT_H

/* A udi_x_audio client that does nothing by itself. The test decides when it
 * binds to the driver, sees every field of the control blocks and may have
 * several stream requests out. A unit is one device, in the order in which
 * they were found. */
#define SND_UNITS	4
#define SND_BUFFERS	24		/* data requests at once, per unit */
#define SND_EVENTS	32

/* What to send, each with its own control block. */
enum { SND_BIND, SND_UNBIND, SND_ENDPOINT, SND_TERMINAL, SND_CONTROL,
       SND_STREAM, SND_STREAM2, SND_KINDS };

int	snd_units(void);
/* Send the visible part of *cb, a udi_x_audio_*_cb_t of the right type (0 for
 * SND_UNBIND). 0 if that control block is in use. */
int	snd_send(int unit, int kind, const void *cb);
/* 1 once the answer is there. *cb, if not 0, gets the visible part. */
int	snd_done(int unit, int kind, udi_status_t *status, void *cb);

/* A data request, with a buffer of size bytes for playback. For capture up to
 * size bytes arrive at data. 0 if all are in use. */
int	snd_play(int unit, unsigned stream, unsigned tag, const void *data,
		 unsigned long size, unsigned flags);
int	snd_record(int unit, unsigned stream, unsigned tag, void *data, unsigned long size);
typedef struct {
	unsigned tag, stream, flags, frames;
	unsigned long position, bytes;	/* bytes: of the buffer that came */
	udi_status_t status;
} snd_ack_t;
int	snd_returned(int unit, snd_ack_t *ack);		/* 1: the oldest */

typedef struct {
	unsigned event, flags, id;
	int value[2];
} snd_event_t;
int	snd_event(int unit, snd_event_t *event);	/* 1: the oldest */
/* Keep the driver's event control blocks (1), or give them back (0). */
void	snd_hold(int unit, int hold);

#endif
