/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_AUDIO_H
#define MK_AUDIO_H

/* Test client for one audio function. One request at a time, and up to
 * MK_AUDIO_BUFFERS playback and capture buffers next to it. */
#define MK_AUDIO_BUFFERS 12

enum mk_audio_status {
	MK_AUDIO_OK,
	MK_AUDIO_UNSUPPORTED,	/* UDI_STAT_NOT_SUPPORTED */
	MK_AUDIO_INVALID,	/* UDI_STAT_NOT_UNDERSTOOD */
	MK_AUDIO_UNAVAILABLE,	/* UDI_STAT_RESOURCE_UNAVAIL */
	MK_AUDIO_ABORTED,	/* UDI_STAT_ABORTED */
	MK_AUDIO_TERMINATED,	/* UDI_STAT_TERMINATED: unbound */
	MK_AUDIO_HARDWARE,	/* UDI_STAT_HW_PROBLEM */
	MK_AUDIO_FAILED		/* anything else */
};

/* The values of the UDI_X_AUDIO_* constants the test needs. */
#define MK_AUDIO_PLAYBACK	0
#define MK_AUDIO_CAPTURE	1
#define MK_AUDIO_S16		1
#define MK_AUDIO_S32		3
#define MK_AUDIO_RATE_44100	0x20
#define MK_AUDIO_RATE_48000	0x40
#define MK_AUDIO_VOLUME		1
#define MK_AUDIO_MUTE		2
#define MK_AUDIO_INPUT_SELECT	5
#define MK_AUDIO_ON_ENDPOINT	1	/* what a control's target is */
#define MK_AUDIO_ON_TERMINAL	2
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
	unsigned target_kind, target;	/* INFO: MK_AUDIO_ON_*, its ID */
	int min, max, step;		/* INFO, volume: 1/256 dB */
	int value[2];
};
struct mk_audio_stream {
	unsigned stream;		/* set by OPEN */
	unsigned endpoint, format, channels, periods, rate, period_frames;
	unsigned long position;		/* frames, set by every request */
	unsigned xruns;
};
/* A buffer the driver has returned. */
struct mk_audio_ack {
	unsigned tag, frames, discontinuity;
	unsigned long position, bytes;	/* bytes: capture, in the driver's buffer */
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
/* Queue one buffer for capture. data must have room for a period, and holds it
 * once the buffer is returned with MK_AUDIO_OK. 0 if queued, -1 if none is
 * free. */
int mk_audio_record(unsigned stream, unsigned tag, void *data, unsigned long size);
/* 1 and the oldest returned buffer, or 0. Buffers come back in the order of
 * their completion, also after the client has been unbound. */
int mk_audio_returned(struct mk_audio_ack *ack);

/* XRUN and error events so far. */
unsigned mk_audio_faults(void);

#endif
