/* SPDX-License-Identifier: BSD-2-Clause */
#include "display.h"

/* Nominal LTN101NT05 timing. This driver leaves U-Boot's DC timing alone. */
static const udi_x_display_mode_t native = {
	54030, PAZ_WIDTH, 1048, 1184, 1344, PAZ_HEIGHT, 603, 609, 670,
	UDI_X_DISPLAY_MODE_NATIVE | UDI_X_DISPLAY_MODE_PREFERRED,
	0, 60001, 0, UDI_X_DISPLAY_ASPECT_NONE, 0
};

static void captured(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st,
                     udi_ubit16_t result)
{
	struct paz_display *d = cb->context;
	(void)buf;
	(void)result;
	udi_pio_unmap(d->map);
	d->map = UDI_NULL_PIO_HANDLE;
	d->attaching = FALSE;
	if (d->cancelled)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		st = paz_validate(cb->scratch, &d->fb);
	if (st == UDI_OK) {
		udi_memcpy(d->snapshot, cb->scratch, PAZ_SCRATCH);
		d->valid = TRUE;
	}
	d->attached(d, st);
}

static void mapped(udi_cb_t *cb, udi_pio_handle_t h)
{
	struct paz_display *d = cb->context;
	if (h == UDI_NULL_PIO_HANDLE || d->cancelled) {
		if (h != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(h);
		d->attaching = FALSE;
		d->attached(d, d->cancelled ? UDI_STAT_TERMINATED : UDI_STAT_CANNOT_BIND);
		return;
	}
	d->map = h;
	udi_pio_trans(captured, cb, h, 0, NULL, NULL);
}

void paz_attach(struct paz_display *d, udi_cb_t *work)
{
	if (d->attaching || d->bound) {
		d->attached(d, UDI_STAT_BUSY);
		return;
	}
	d->valid = d->cancelled = FALSE;
	d->attaching = TRUE;
	work->context = d;
	udi_pio_map(mapped, work, 0, 0, 0x40000, paz_capture, paz_capture_count,
	            UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

void paz_invalidate(struct paz_display *d)
{
	d->cancelled = TRUE;
	d->valid = FALSE;
}

static void channel(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void bind_display(udi_x_display_bind_cb_t *cb)
{
	struct paz_display *d = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;
	if (cb->fw_buf)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION)
		st = UDI_STAT_ATTR_MISMATCH;
	else if (!d->valid || d->bound ||
	         (!d->client_map && (!d->sync || !d->fb.pixels)))
		st = UDI_STAT_CANNOT_BIND;
	else if (!!(cb->client_flags & UDI_X_DISPLAY_CLIENT_MAPS_FB) != !!d->client_map)
		st = UDI_STAT_NOT_SUPPORTED;
	cb->meta_version = UDI_X_DISPLAY_VERSION;
	if (st == UDI_OK) {
		d->bound = TRUE;
		cb->max_req = 1;
		cb->n_ind = cb->instance_flags = 0;
		cb->caps = d->client_map ? UDI_X_DISPLAY_CAP_FB_MAPPABLE :
		           UDI_X_DISPLAY_CAP_FLUSH_DATA;
		cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
		cb->fb_offset = 0;
		cb->fb_size = PAZ_BYTES;
		if (d->present) {
			cb->fb_size *= 2;
			cb->caps |= UDI_X_DISPLAY_CAP_FLIP;
		}
		cb->fb_region = UDI_X_REGION_NONE;
		cb->max_width = PAZ_WIDTH;
		cb->max_height = PAZ_HEIGHT;
		cb->pitch_align = 2;
		cb->vendor_id = cb->device_id = 0;
		cb->n_connectors = cb->n_pipes = cb->n_planes = 1;
		cb->fb_regset = d->client_map ? 1 : UDI_X_DISPLAY_NO_REGSET;
		cb->fb_flags = cb->reserved = 0;
	}
	udi_x_display_bind_ack(cb, st);
}

static void unbind_display(udi_x_display_bind_cb_t *cb)
{
	struct paz_display *d = UDI_GCB(cb)->context;
	if (d->release) {
		d->release(d, cb);
		return;
	}
	d->bound = FALSE;
	udi_x_display_unbind_ack(cb);
}

static udi_status_t check(udi_cb_t *cb, unsigned connector)
{
	struct paz_display *d = cb->context;
	if (!d->valid || !d->bound)
		return UDI_STAT_INVALID_STATE;
	return connector ? UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
}

static void connector(udi_x_display_conn_cb_t *cb)
{
	udi_status_t st = check(UDI_GCB(cb), cb->connector);
	cb->edid_buf = NULL;
	if (st == UDI_OK) {
		cb->epoch = 1;
		cb->sink_id = 0;
		cb->width_mm = 223;
		cb->height_mm = 125;
		cb->n_modes = cb->pipe_mask = 1;
		cb->backlight_max = cb->backlight = 0;
		cb->type = UDI_X_DISPLAY_CONN_LVDS;
		cb->status = UDI_X_DISPLAY_CONNECTED;
		cb->flags = UDI_X_DISPLAY_CONN_INTERNAL | UDI_X_DISPLAY_CONN_ACTIVE;
		cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
		cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
		cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	}
	udi_x_display_connector_ack(cb, st);
}

static void modes(udi_x_display_modes_cb_t *cb)
{
	udi_status_t st = check(UDI_GCB(cb), cb->connector);
	cb->count = 0;
	cb->total = st == UDI_OK;
	if (st == UDI_OK && !cb->start) {
		cb->mode[0] = native;
		cb->count = 1;
	}
	udi_x_display_modes_ack(cb, st);
}

static void modeset(udi_x_display_modeset_cb_t *cb)
{
	udi_status_t st = check(UDI_GCB(cb), cb->connector);
	if (st == UDI_OK) {
		/* vrefresh is informational. The mapper rounds it to Hz. */
		udi_x_display_mode_t mode = cb->mode;
		mode.vrefresh_mhz = native.vrefresh_mhz;
		if (cb->flags || cb->format != UDI_X_DISPLAY_FMT_RGB565 ||
		    cb->width != PAZ_WIDTH || cb->height != PAZ_HEIGHT ||
		    udi_memcmp(&mode, &native, sizeof native))
			st = UDI_STAT_NOT_SUPPORTED;
		else if (cb->fb_offset != ((struct paz_display *)UDI_GCB(cb)->context)->front || (cb->pitch && cb->pitch != PAZ_PITCH))
			st = UDI_STAT_INVALID_STATE;
		else {
			cb->pitch = PAZ_PITCH;
			cb->pipe = 0;
		}
	}
	udi_x_display_modeset_ack(cb, st);
}

static void flush(udi_x_display_flush_cb_t *cb)
{
	struct paz_display *d = UDI_GCB(cb)->context;
	udi_status_t st = check(UDI_GCB(cb), cb->connector);
	if (st == UDI_OK && (!!cb->data_buf == !!d->client_map))
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK)
		st = paz_flush(d->snapshot, &d->fb, cb);
	if (st == UDI_OK && !d->client_map)
		st = d->sync(&d->fb, cb);
	if (cb->data_buf)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	udi_x_display_flush_ack(cb, st);
}

static void flip(udi_x_display_flip_cb_t *cb)
{
	struct paz_display *d = UDI_GCB(cb)->context;
	udi_status_t st = check(UDI_GCB(cb), cb->connector);
	if (st == UDI_OK && (!d->present || cb->flags ||
	    (cb->fb_offset && cb->fb_offset != PAZ_BYTES)))
		st = UDI_STAT_NOT_SUPPORTED;
	if (st != UDI_OK)
		udi_x_display_flip_ack(cb, st);
	else
		d->present(d, cb);
}

static void control(udi_x_display_ctrl_cb_t *cb)
{
	udi_x_display_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void returned(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

udi_x_display_provider_ops_t paz_display_ops = {
	channel, bind_display, unbind_display, connector, modes, modeset,
	flip, flush, control, returned
};
