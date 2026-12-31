/* SPDX-License-Identifier: BSD-3-Clause */
#include "scanout.h"

#define IN(r, i) { UDI_PIO_IN + UDI_PIO_R##r, UDI_PIO_4BYTE, (i) * 4 }
#define OUT(r, i) { UDI_PIO_OUT + UDI_PIO_R##r, UDI_PIO_4BYTE, (i) * 4 }
#define SET(r, v) { UDI_PIO_LOAD_IMM + UDI_PIO_R##r, UDI_PIO_2BYTE, (v) }
#define SAVE(field, i) IN(2, i), SET(3, (field) * 4), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R3, UDI_PIO_4BYTE, UDI_PIO_R2 }

/* One serialized transaction, exclusive DC0 access. Select active state
 * and window A, then restore both selectors. No update or activation. */
udi_pio_trans_t paz_capture[] = {
	IN(0, 0x040), IN(1, 0x042),
	SET(2, 1), OUT(2, 0x040),
	SET(2, 16), OUT(2, 0x042),
	SAVE(COMMAND, 0x032), SAVE(OPTIONS, 0x700), SAVE(SWAP, 0x701),
	SAVE(CONTROL, 0x702), SAVE(DEPTH, 0x703), SAVE(POSITION, 0x704),
	SAVE(SIZE, 0x705), SAVE(SOURCE, 0x706), SAVE(PITCH, 0x70a),
	SAVE(TILING, 0x70d), SAVE(START, 0x800),
	SAVE(X_OFFSET, 0x806), SAVE(Y_OFFSET, 0x808),
	OUT(1, 0x042), OUT(0, 0x040), IN(2, 0x040),
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }
};
const udi_ubit16_t paz_capture_count = sizeof paz_capture / sizeof paz_capture[0];

static int owned(const struct paz_scanout *fb)
{
	return fb && fb->length >= PAZ_BYTES &&
	       !(fb->bus & 3) && fb->bus >= 0x10000000UL &&
	       fb->bus <= 0x20000000UL - PAZ_BYTES;
}

udi_status_t paz_validate(const void *snapshot, const struct paz_scanout *fb)
{
	const udi_ubit8_t *p = snapshot;
#define FIELD(i) UDI_ATTR32_GET(p + 4 * (i))
	if (!snapshot || !owned(fb) || FIELD(START) != fb->bus)
		return UDI_STAT_CANNOT_BIND;
	if ((FIELD(COMMAND) & 0x60) != 0x20 ||
	    (FIELD(OPTIONS) & ~0x40UL) != 0x40000000UL ||
	    FIELD(SWAP) || FIELD(CONTROL) || FIELD(DEPTH) != 6 ||
	    FIELD(POSITION) || FIELD(TILING) || FIELD(X_OFFSET) ||
	    FIELD(Y_OFFSET) || FIELD(PITCH) != PAZ_PITCH ||
	    FIELD(SIZE) != ((PAZ_HEIGHT << 16) | PAZ_WIDTH) ||
	    FIELD(SOURCE) != ((PAZ_HEIGHT << 16) | PAZ_PITCH))
		return UDI_STAT_NOT_SUPPORTED;
	return UDI_OK;
#undef FIELD
}

/* The caller retains the validated mapping until unbind, handles cache
 * maintenance and owns data_buf disposal and the UDI acknowledgement. */
udi_status_t paz_flush(const void *snapshot, const struct paz_scanout *fb,
                       const udi_x_display_flush_cb_t *cb)
{
	unsigned i, y;
	udi_size_t bytes = 0;
	if (paz_validate(snapshot, fb) != UDI_OK)
		return UDI_STAT_CANNOT_BIND;
	if (!cb || cb->connector || !cb->n_rects ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* Validate the entire batch before modifying a single pixel. */
	for (i = 0; i < cb->n_rects; ++i) {
		const udi_x_display_rect_t *r = &cb->rect[i];
		if (!r->w || !r->h || r->x >= PAZ_WIDTH || r->y >= PAZ_HEIGHT ||
		    r->w > PAZ_WIDTH - r->x || r->h > PAZ_HEIGHT - r->y)
			return UDI_STAT_NOT_UNDERSTOOD;
		bytes += 2U * r->w * r->h;
	}
	if (!cb->data_buf)
		return UDI_OK;
	if (!fb->pixels || cb->data_buf->buf_size != bytes)
		return UDI_STAT_NOT_UNDERSTOOD;
	bytes = 0;
	for (i = 0; i < cb->n_rects; ++i) {
		const udi_x_display_rect_t *r = &cb->rect[i];
		for (y = 0; y < r->h; ++y) {
			udi_size_t dst = (r->y + y) * PAZ_PITCH + r->x * 2U;
			udi_buf_read(cb->data_buf, bytes, r->w * 2U, fb->pixels + dst);
			bytes += r->w * 2U;
		}
	}
	return UDI_OK;
}
