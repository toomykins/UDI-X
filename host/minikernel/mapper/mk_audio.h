/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_AUDIO_H
#define MK_AUDIO_H

/* Test client for one audio function. One request at a time, and up to
 * MK_AUDIO_BUFFERS playback buffers next to it. */
#define MK_AUDIO_BUFFERS 12

enum mk_audio_status {
	MK_AUDIO_OK,
	MK_AUDIO_UNSUPPORTED,	/* UDI_STAT_NOT_SUPPORTED */
	MK_AUDIO_INVALID,	/* UDI_STAT_NOT_UNDERSTOOD */
	MK_AUDIO_UNAVAILABLE,	/* UDI_STAT_RESOURCE_UNAVAIL */
	MK_AUDIO_ABORTED,	/* UDI_STAT_ABORTED */
	MK_AUDIO_FAILED		/* anything else */
};

/* The values of the UDI_X_AUDIO_* constants the test needs. */
#define MK_AUDIO_PLAYBACK	0
#define MK_AUDIO_S16		1
#define MK_AUDIO_S32		3
#define MK_AUDIO_RATE_44100	0x20
#define MK_AUDIO_RATE_48000	0x40
#define MK_AUDIO_VOLUME		1
#define MK_AUDIO_MUTE		2
enum mk_audio_control_op { MK_AUDIO_INFO, MK_AUDIO_GET, MK_AUDIO_SET };
enum mk_audio_stream_op {
	MK_AUDIO_OPEN, MK_AUDIO_START, MK_AUDIO_STOP, MK_AUDIO_DRAIN,
	MK_AUDIO_FLUSH, MK_AUDIO_POSITION, MK_AUDIO_CLOSE
};

struct mk_audio_endpoint {
	unsigned direction, formats, rates, channels_min, channels_max;
	unsigned period_min, period_max, period_align, periods_max;	/* frames, bytes */
};
struct mk_audio_control {
	unsigned usage, values;		/* INFO */
	int min, max, step;		/* INFO, volume: 1/256 dB */
	int value[2];
};
struct mk_audio_stream {
	unsigned stream;		/* set by OPEN */
	unsigned endpoint, format, channels, periods, rate, period_frames;
	unsigned long position;		/* frames, set by every request */
	unsigned xruns;
};
/* A playback buffer the driver has returned. */
struct mk_audio_ack {
	unsigned tag, frames, discontinuity;
	unsigned long position;
	enum mk_audio_status status;
};

/* 1 once a client is bound to the driver, with the number of endpoints and
 * controls. Their IDs count from 0. */
int mk_audio_ready(unsigned *endpoints, unsigned *controls);

/* Queue a request. 0 if queued, -1 if not bound or busy. The structure must
 * stay valid until mk_audio_done returns 1. */
int mk_audio_endpoint(unsigned id, struct mk_audio_endpoint *endpoint);
int mk_audio_control(enum mk_audio_control_op op, unsigned id, struct mk_audio_control *control);
int mk_audio_stream(enum mk_audio_stream_op op, struct mk_audio_stream *stream);
int mk_audio_done(enum mk_audio_status *status);

/* Queue one buffer for playback; data must stay valid until it is returned.
 * last marks the end of the stream. 0 if queued, -1 if none is free. */
int mk_audio_play(unsigned stream, unsigned tag, const void *data, unsigned long size, int last);
/* 1 and the oldest returned buffer, or 0. */
int mk_audio_returned(struct mk_audio_ack *ack);

/* XRUN and error events so far. */
unsigned mk_audio_faults(void);

#endif
