/* SPDX-License-Identifier: BSD-2-Clause */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "display.h"

static udi_ubit32_t dc[0x809];
static udi_ubit8_t scratch[PAZ_SCRATCH], ram[PAZ_BYTES + 2];
static udi_ubit8_t payload[] = {0, 248, 224, 7, 31, 0, 255, 255, 1, 2};
static udi_buf_t buf;
static udi_x_display_flush_cb_t cb;

void udi_buf_read(udi_buf_t *b, udi_size_t off, udi_size_t n, void *dst)
{
	assert(b == &buf && off + n <= sizeof payload);
	memcpy(dst, payload + off, n);
}

static void capture(void)
{
	unsigned i, writes = 0;
	udi_ubit32_t r[4] = {0,0,0,0};
	dc[0x40] = 4;
	dc[0x42] = 32;
	for (i = 0; i < paz_capture_count; ++i) {
		udi_pio_trans_t *p = &paz_capture[i];
		unsigned v = p->operand, k = p->pio_op & 7;
		if (p->pio_op == UDI_PIO_END_IMM)
			break;
		assert(k < 4);
		if (p->pio_op == UDI_PIO_LOAD_IMM + k) {
			r[k] = v;
			continue;
		}
		assert(p->tran_size == UDI_PIO_4BYTE);
		if (p->pio_op == UDI_PIO_STORE + UDI_PIO_SCRATCH + k) {
			assert(v < 4 && r[k] <= sizeof scratch - 4);
			UDI_ATTR32_SET(scratch + r[k], r[v]);
			continue;
		}
		assert(!(v & 3) && v < sizeof dc);
		v /= 4;
		if (p->pio_op == UDI_PIO_OUT + k) {
			assert(v == 0x40 || v == 0x42);
			dc[v] = r[k];
			writes++;
		} else {
			assert(p->pio_op == UDI_PIO_IN + k);
			if (v >= 0x700)
				assert(dc[0x40] == 1 && dc[0x42] == 16);
			r[k] = dc[v];
		}
	}
	assert(i + 1 == paz_capture_count && writes == 4);
	assert(dc[0x40] == 4 && dc[0x42] == 32);
}

static void provider_test(struct paz_scanout fb);

int main(void)
{
	struct paz_scanout fb;
	unsigned i;
	fb.bus = 0x20000000UL - PAZ_BYTES;
	fb.pixels = ram + 1;
	fb.length = PAZ_BYTES;
	dc[0x032] = 32;
	dc[0x700] = 0x40000040;
	dc[0x703] = 6;
	dc[0x705] = (600U << 16) | 1024;
	dc[0x706] = (600U << 16) | 2048;
	dc[0x70a] = 2048;
	dc[0x800] = fb.bus;
	capture();
	assert(paz_validate(scratch, &fb) == UDI_OK);
	for (i = 0; i < PAZ_FIELDS; i++) {
		unsigned mask = i == COMMAND ? 32 : 1;
		scratch[4*i] ^= mask;
		assert(paz_validate(scratch, &fb) != UDI_OK);
		scratch[4*i] ^= mask;
	}
	fb.length--;
	assert(paz_validate(scratch, &fb) != UDI_OK);
	fb.length++;
	fb.bus += 4;
	dc[0x800] = fb.bus;
	capture();
	assert(paz_validate(scratch, &fb) != UDI_OK);
	fb.bus -= 4;
	dc[0x800] = fb.bus;
	capture();
	assert(paz_validate(scratch, &fb) == UDI_OK);
	memset(ram, 0xaa, sizeof ram);
	cb.n_rects = 2;
	cb.rect[0].w = cb.rect[0].h = 2;
	cb.rect[1].x = 1024;
	cb.rect[1].y = 599;
	cb.rect[1].w = cb.rect[1].h = 1;
	cb.data_buf = &buf;
	buf.buf_size = sizeof payload;
	assert(paz_flush(scratch, &fb, &cb) != UDI_OK);
	cb.rect[1].x--;
	fb.bus -= 4;
	assert(paz_flush(scratch, &fb, &cb) == UDI_STAT_CANNOT_BIND);
	fb.bus += 4;
	buf.buf_size--;
	assert(paz_flush(scratch, &fb, &cb) != UDI_OK);
	for (i = 0; i < sizeof ram; i++)
		assert(ram[i] == 0xaa);
	buf.buf_size++;
	assert(paz_flush(scratch, &fb, &cb) == UDI_OK);
	assert(!memcmp(ram + 1, payload, 4));
	assert(!memcmp(ram + 2049, payload + 4, 4));
	assert(!memcmp(ram + PAZ_BYTES - 1, payload + 8, 2));
	assert(ram[0] == 0xaa && ram[5] == 0xaa && ram[PAZ_BYTES + 1] == 0xaa);
	provider_test(fb);
	puts("Paz00 DC0 capture, ownership, RGB565 and bounds tests passed");
	return 0;
}

static udi_status_t status, sync_status;
static unsigned releases, syncs, unmaps, cancel_capture;
static struct paz_display display;

void *udi_memcpy(void *dst, const void *src, udi_size_t n)
{
	return memcpy(dst, src, n);
}

udi_sbit8_t udi_memcmp(const void *p, const void *q, udi_size_t n)
{
	return memcmp(p, q, n) != 0;
}

void udi_pio_map(udi_pio_map_call_t *fn, udi_cb_t *work, udi_ubit32_t set,
                 udi_ubit32_t off, udi_ubit32_t len, udi_pio_trans_t *list,
                 udi_ubit16_t n, udi_ubit16_t flags, udi_ubit32_t pace,
                 udi_index_t domain)
{
	assert(!set && !off && len == 0x40000 && !pace && !domain);
	assert(list == paz_capture && n == paz_capture_count);
	assert(flags == (UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER));
	fn(work, (udi_pio_handle_t)&display);
}

void udi_pio_trans(udi_pio_trans_call_t *fn, udi_cb_t *work,
                   udi_pio_handle_t h, udi_index_t label,
                   udi_buf_t *b, void *mem)
{
	assert(h == (udi_pio_handle_t)&display && !label && !b && !mem);
	assert(work->scratch == scratch);
	capture();
	if (cancel_capture)
		paz_invalidate(&display);
	fn(work, NULL, UDI_OK, 0);
}

void udi_pio_unmap(udi_pio_handle_t h)
{
	assert(h == (udi_pio_handle_t)&display);
	unmaps++;
}

void udi_buf_free(udi_buf_t *b)
{
	assert(b == &buf);
	releases++;
}

void udi_cb_free(udi_cb_t *b) { assert(b); }
void udi_channel_event_complete(udi_channel_event_cb_t *b, udi_status_t st)
{
	assert(b && st == UDI_OK);
}

#define ACK(name, type) \
void udi_x_display_##name##_ack(udi_x_display_##type##_cb_t *b, udi_status_t st) \
{ assert(b->gcb.context == &display); status = st; }

ACK(bind, bind)
ACK(connector, conn)
ACK(modes, modes)
ACK(modeset, modeset)
ACK(flush, flush)
ACK(flip, flip)
ACK(ctrl, ctrl)

void udi_x_display_unbind_ack(udi_x_display_bind_cb_t *b)
{
	assert(b->gcb.context == &display);
	status = UDI_OK;
}

static void attached(struct paz_display *d, udi_status_t st)
{
	assert(d == &display && d->map == UDI_NULL_PIO_HANDLE);
	status = st;
}

static udi_status_t sync_pixels(const struct paz_scanout *fb,
                                const udi_x_display_flush_cb_t *req)
{
	assert(fb->pixels == ram + 1 && req->data_buf == &buf);
	assert(!memcmp(fb->pixels, payload, 4));
	++syncs;
	return sync_status;
}

static void provider_test(struct paz_scanout fb)
{
	static udi_cb_t work;
	static udi_x_display_bind_cb_t b;
	static udi_x_display_conn_cb_t c;
	static udi_x_display_modes_cb_t m;
	static udi_x_display_modeset_cb_t s;
	udi_x_display_provider_ops_t *ops = &paz_display_ops;
	work.scratch = scratch;
	display.fb = fb;
	display.attached = attached;
	display.sync = sync_pixels;
	dc[0x703] = 12;
	paz_attach(&display, &work);
	assert(!display.valid && status == UDI_STAT_NOT_SUPPORTED && unmaps == 1);
	dc[0x703] = 6;
	paz_attach(&display, &work);
	assert(display.valid && status == UDI_OK && unmaps == 2);
	b.gcb.context = c.gcb.context = m.gcb.context = s.gcb.context = &display;
	cb.gcb.context = &display;
	b.fw_buf = &buf;
	ops->bind_req_op(&b);
	assert(status == UDI_STAT_ATTR_MISMATCH && !b.fw_buf && releases == 1);
	b.client_flags = UDI_X_DISPLAY_CLIENT_MAPS_FB;
	ops->bind_req_op(&b);
	assert(status == UDI_STAT_NOT_SUPPORTED && !display.bound);
	b.client_flags = 0;
	ops->bind_req_op(&b);
	assert(status == UDI_OK && b.fb_size == PAZ_BYTES && display.bound);
	assert(b.caps == UDI_X_DISPLAY_CAP_FLUSH_DATA);
	assert(b.formats == UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565));
	ops->connector_req_op(&c);
	assert(status == UDI_OK && c.type == UDI_X_DISPLAY_CONN_LVDS && c.n_modes == 1);
	c.connector = 1;
	ops->connector_req_op(&c);
	assert(status != UDI_OK);
	ops->modes_req_op(&m);
	assert(status == UDI_OK && m.total == 1 && m.count == 1);
	s.mode = m.mode[0];
	m.start = 1;
	ops->modes_req_op(&m);
	assert(status == UDI_OK && m.count == 0);
	s.width = 1024;
	s.height = 600;
	s.format = UDI_X_DISPLAY_FMT_RGB565;
	ops->modeset_req_op(&s);
	assert(status == UDI_OK && s.pitch == 2048);
	s.pitch = 4096;
	ops->modeset_req_op(&s);
	assert(status == UDI_STAT_INVALID_STATE);
	s.pitch = 0;
	s.mode.clock_khz++;
	ops->modeset_req_op(&s);
	assert(status == UDI_STAT_NOT_SUPPORTED);
	memset(ram, 0xaa, sizeof ram);
	ops->flush_req_op(&cb);
	assert(status == UDI_OK && syncs == 1 && !cb.data_buf && releases == 2);
	ops->flush_req_op(&cb);
	assert(status == UDI_STAT_NOT_SUPPORTED && syncs == 1);
	cb.data_buf = &buf;
	sync_status = UDI_STAT_HW_PROBLEM;
	ops->flush_req_op(&cb);
	assert(status == sync_status && syncs == 2 && !cb.data_buf && releases == 3);
	paz_invalidate(&display);
	ram[1] = 0xaa;
	cb.data_buf = &buf;
	ops->flush_req_op(&cb);
	assert(status == UDI_STAT_INVALID_STATE && syncs == 2 && releases == 4);
	assert(ram[1] == 0xaa && !cb.data_buf);
	ops->unbind_req_op(&b);
	assert(status == UDI_OK && !display.bound);
	cancel_capture = 1;
	paz_attach(&display, &work);
	assert(status == UDI_STAT_TERMINATED && !display.valid && unmaps == 3);
	puts("Paz00 UDI display provider lifecycle tests passed");
}
