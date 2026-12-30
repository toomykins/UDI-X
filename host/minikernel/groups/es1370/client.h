/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef CLIENT_H
#define CLIENT_H

/* The udi_x_audio client of this group: one request at a time, given as the
 * interface's own control block, and up to CLIENT_BUFFERS data requests of
 * any stream next to it. */
#define UDI_VERSION 0x101
#include <udi.h>
#include <udi_x_audio.h>

#define CLIENT_BUFFERS	16

/* What the driver said when it bound, or 0. */
const udi_x_audio_bind_cb_t *client_bound(void);

/* Send a copy of *cb, without its gcb. 0 if sent, -1 if not bound or busy. */
enum client_request { CLIENT_ENDPOINT, CLIENT_TERMINAL, CLIENT_CONTROL, CLIENT_STREAM };
int client_send(enum client_request kind, void *cb);
/* 1 once the answer has been copied to *cb. */
int client_done(udi_status_t *status);

/* A buffer to play or, with dir UDI_X_AUDIO_DIR_CAPTURE, to fill. data stays
 * in use until the buffer is returned. 0 if queued, -1 if there are too many. */
int client_data(unsigned stream, unsigned dir, unsigned tag, void *data,
		unsigned long size, unsigned flags);
struct client_ack {
	unsigned stream, tag, frames, flags;
	unsigned long position, bytes;		/* bytes: capture */
	udi_status_t status;
};
/* 1 and the oldest returned buffer, or 0. */
int client_returned(struct client_ack *ack);

/* Events since the start. */
struct client_events {
	unsigned xruns, errors, others;		/* events */
	unsigned long lost;			/* frames, of all XRUN events */
};
extern struct client_events client_events;

#endif
