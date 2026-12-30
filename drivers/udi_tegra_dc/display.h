/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef PAZ_DISPLAY_H
#define PAZ_DISPLAY_H
#include "scanout.h"

/* Private single-region adapter. The owner holds the reserved mapping
 * and exclusive DC0 access until the child has unbound. */
struct paz_display {
	udi_init_context_t init;
	udi_boolean_t client_map;
	struct paz_scanout fb;
	udi_ubit8_t snapshot[PAZ_SCRATCH];
	udi_pio_handle_t map;
	udi_status_t (*sync)(const struct paz_scanout *,
	                     const udi_x_display_flush_cb_t *);
	void (*attached)(struct paz_display *, udi_status_t);
	void (*present)(struct paz_display *, udi_x_display_flip_cb_t *);
	void (*release)(struct paz_display *, udi_x_display_bind_cb_t *);
	udi_ubit32_t front;
	udi_boolean_t valid, bound, attaching, cancelled;
};
void paz_attach(struct paz_display *, udi_cb_t *);
void paz_invalidate(struct paz_display *);
extern udi_x_display_provider_ops_t paz_display_ops;
#endif
