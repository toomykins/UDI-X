/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef NVEC_ADAPTER_H
#define NVEC_ADAPTER_H
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_X_INPUT_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_input.h>
#include "nvec.h"

/* Private single-region interface. The owner provides two dedicated
 * generic CBs (8 bytes of scratch on work), and completes every request
 * operation with nvec_gpio_done after the GPIO write has drained. */
struct nvec_adapter;
struct nvec_owner {
	unsigned long (*now_us)(struct nvec_adapter *);
	void (*request)(struct nvec_adapter *, int asserted);
	void (*ready)(struct nvec_adapter *);
	void (*stopped)(struct nvec_adapter *, udi_status_t);
};
#define NVEC_EVENTS 5
struct nvec_adapter {
	udi_init_context_t init;
	struct nvec core;
	const struct nvec_owner *owner;
	udi_cb_t *work, *timer;
	udi_pio_handle_t map;
	udi_status_t error;
	unsigned status, data, op, busy, pending, ticking, stopping, ready;
	struct { unsigned offset, value; } actions[8];
	unsigned head, tail;
	udi_index_t event_idx;
	udi_x_input_event_cb_t *pool[NVEC_EVENTS];
	udi_x_input_bind_cb_t *unbind;
	udi_x_input_ctrl_cb_t *control;
	unsigned led_failed;
	void (*oem_done)(struct nvec_adapter *, udi_status_t);
	unsigned binding, bound, available, dropped, gone;
	udi_ubit16_t seq;
	unsigned char seen[32];
	unsigned buttons, lid_seen, closed;
	int dx, dy, wheel;
#ifdef NVEC_TOUCH
	unsigned contacts, dirty, serial, tracking[2];
#endif
};
/* Work and timer contexts point at the adapter. Child channel context
 * has a pointer to the adapter as its first member. */
struct nvec_channel { struct nvec_adapter *adapter; udi_ubit32_t child_ID; };
unsigned nvec_kinds(const struct nvec_adapter *);
extern udi_x_input_provider_ops_t nvec_input_ops;
void nvec_open(struct nvec_adapter *, const struct nvec_owner *,
               udi_cb_t *, udi_cb_t *, udi_index_t);
void nvec_irq(struct nvec_adapter *);
void nvec_gpio_done(struct nvec_adapter *, udi_status_t);
void nvec_close(struct nvec_adapter *);
#endif
