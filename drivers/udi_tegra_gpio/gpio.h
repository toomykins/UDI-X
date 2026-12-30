/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef TEGRA_GPIO_H
#define TEGRA_GPIO_H
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

#define TG_PINS 224
#define TG_SCRATCH 12
struct tg_controller {
	udi_index_t regset;
	udi_ubit8_t claimed[TG_PINS / 8];
};
struct tg_line;
typedef void tg_done(struct tg_line *, udi_status_t, unsigned);
struct tg_line {
	struct tg_controller *controller;
	udi_cb_t *work;
	udi_pio_handle_t map;
	tg_done *done;
	unsigned pin, output, low, state, saved, step, value, reg;
};
/* Zero-initialize controller and lines. Each accepted operation completes
 * once through done, possibly inline. A rejected operation has no callback.
 * One serialized region, one dedicated scratch CB per active line. */
udi_status_t tg_acquire(struct tg_controller *, struct tg_line *, udi_cb_t *,
                        unsigned pin, unsigned output, unsigned active_low,
                        unsigned initial, tg_done *);
unsigned tg_claimed(const struct tg_line *);
udi_status_t tg_get(struct tg_line *, tg_done *);
udi_status_t tg_set(struct tg_line *, unsigned logical, tg_done *);
udi_status_t tg_release(struct tg_line *, tg_done *);
#endif
