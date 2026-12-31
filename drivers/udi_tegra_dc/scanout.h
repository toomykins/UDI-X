/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef TEGRA_SCANOUT_H
#define TEGRA_SCANOUT_H
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_X_DISPLAY_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>

#define PAZ_WIDTH 1024U
#define PAZ_HEIGHT 600U
#define PAZ_PITCH 2048U
#define PAZ_BYTES (PAZ_PITCH * PAZ_HEIGHT)

/* The owner supplies a reserved RAM mapping. Never map an address
 * obtained from window registers on the strength of the address alone. */
struct paz_scanout {
	udi_ubit8_t *pixels;
	udi_ubit32_t bus;
	udi_size_t length;
};
enum paz_field {
	COMMAND, OPTIONS, SWAP, CONTROL, DEPTH, POSITION, SIZE, SOURCE,
	PITCH, TILING, START, X_OFFSET, Y_OFFSET, PAZ_FIELDS
};
#define PAZ_SCRATCH (4 * PAZ_FIELDS)
extern udi_pio_trans_t paz_capture[];
extern const udi_ubit16_t paz_capture_count;
udi_status_t paz_validate(const void *snapshot, const struct paz_scanout *fb);
udi_status_t paz_flush(const void *snapshot, const struct paz_scanout *fb,
                       const udi_x_display_flush_cb_t *cb);
#endif
