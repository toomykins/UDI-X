/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef QT_INPUT_H
#define QT_INPUT_H

/* An input client that sets LEDs, sees the flags of each batch and can keep
 * the driver waiting. One keyboard and one mouse, or a game controller in the
 * place of the mouse. Unlike mk_input.h it goes on
 * after a batch that says that something was lost. */
enum qt_input_device { QT_KEYBOARD, QT_MOUSE };

struct qt_input_info {			/* from the bind */
	unsigned kinds, buttons, leds, max_requests, bus;
};
/* NULL if there is none. */
const struct qt_input_info *qt_input_info(enum qt_input_device device);

struct qt_input {
	unsigned page, usage, flags;
	int value;
	unsigned batch;			/* the driver's number of the batch */
};
/* The next event. 1, or 0 if there is none. */
int qt_input_read(enum qt_input_device device, struct qt_input *event);
/* The UDI_X_INPUT_* flags of all batches since the last call. */
unsigned qt_input_flags(enum qt_input_device device);

/* Keep the control blocks of the events, or return them all. */
void qt_input_hold(enum qt_input_device device, int hold);
unsigned qt_input_held(enum qt_input_device device);

/* Send a control request. 0, or -1 if 16 are under way. */
int qt_input_control(enum qt_input_device device, unsigned op, unsigned argument);
/* The udi_status_t of the requests in the order of their ends. 1, or 0 if
 * none has ended. Also after the unbind. */
int qt_input_controlled(enum qt_input_device device, unsigned long *status);

/* Suspend or resume the driver, as the management agent does, and return its
 * udi_status_t. */
unsigned long qt_input_power(enum qt_input_device device, int resume);

#endif
