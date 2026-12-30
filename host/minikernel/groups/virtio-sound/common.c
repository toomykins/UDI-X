/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#include "common.h"
#include "virtio_hw.h"

/* ---- requests ------------------------------------------------------------- */

void
step(void)
{
	if (!mk_udi_poll())
		mk_idle();
}

unsigned
answer(int unit, int kind, void *cb)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	udi_status_t status;

	while (!snd_done(unit, kind, &status, cb)) {
		if (mk_ticks >= until) {
			mk_printf("virtio-sound: request kind %d: no answer\n", kind);
			return NO_ANSWER;
		}
		step();
	}
	return status;
}

unsigned
call(int unit, int kind, void *cb)
{
	if (!snd_send(unit, kind, cb)) {
		mk_printf("virtio-sound: request kind %d is still out\n", kind);
		return NO_ANSWER;
	}
	return answer(unit, kind, cb);
}

int
idle(int unit, int kind)
{
	udi_status_t status;

	return !snd_done(unit, kind, &status, NULL);
}

unsigned
bind(int unit, udi_x_audio_bind_cb_t *b)
{
	memset(b, 0, sizeof *b);
	b->meta_version = UDI_X_AUDIO_VERSION;
	return call(unit, SND_BIND, b);
}

unsigned
open_pcm(pcm_t *p)
{
	udi_x_audio_stream_cb_t cb;
	unsigned status;

	memset(&cb, 0, sizeof cb);
	cb.op = UDI_X_AUDIO_ST_OPEN;
	cb.endpoint = (udi_ubit16_t)p->endpoint;
	cb.format = (udi_ubit8_t)p->format;
	cb.channels = (udi_ubit8_t)p->channels;
	cb.rate = p->rate;
	cb.period_frames = p->frames;
	cb.periods = (udi_ubit16_t)p->periods;
	cb.flags = (udi_ubit16_t)p->flags;
	status = call(p->unit, SND_STREAM, &cb);
	if (status != UDI_OK)
		return status;
	p->stream = cb.stream;
	p->periods = cb.periods;
	p->bytes = p->frames * p->channels *
		   (p->format == UDI_X_AUDIO_FMT_U8 ? 1 : p->format == UDI_X_AUDIO_FMT_S16 ? 2 : 4);
	p->position = p->xruns = 0;
	return UDI_OK;
}

void
send_op(pcm_t *p, int kind, unsigned op)
{
	udi_x_audio_stream_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.op = (udi_ubit8_t)op;
	cb.stream = (udi_ubit16_t)p->stream;
	if (!snd_send(p->unit, kind, &cb))
		mk_fail("virtio-sound: stream request %u not accepted", op);
}

unsigned
answer_op(pcm_t *p, int kind)
{
	udi_x_audio_stream_cb_t cb;
	unsigned status;

	memset(&cb, 0, sizeof cb);
	status = answer(p->unit, kind, &cb);
	p->position = (unsigned long)cb.pos_hi << 32 | cb.pos_lo;
	p->xruns = cb.xruns;
	return status;
}

unsigned
pcm_op(pcm_t *p, unsigned op)
{
	send_op(p, SND_STREAM, op);
	return answer_op(p, SND_STREAM);
}

int
start_unseen(const tap_t *t, pcm_t *p)
{
	ring_t r = tap_ring(t, 0);
	unsigned seen = AVAIL_IDX(&r);
	mk_u64 until = mk_ticks + TIMEOUT;

	tap_intx(t, 0);
	send_op(p, SND_STREAM, UDI_X_AUDIO_ST_START);
	while (AVAIL_IDX(&r) == (mk_u16)seen) {
		REQUIRE(mk_ticks < until);
		step();
	}
	return tap_used(&r, seen);
}

int
returned(pcm_t *p, unsigned tag, unsigned status, unsigned frames, unsigned flags,
	 unsigned long position)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	snd_ack_t a;

	while (!snd_returned(p->unit, &a)) {
		if (mk_ticks >= until) {
			mk_printf("virtio-sound: buffer %u does not come back\n", tag);
			return 0;
		}
		step();
	}
	if (a.stream == p->stream && a.tag == tag && a.status == status && a.frames == frames &&
	    a.flags == flags && a.position == position)
		return 1;
	mk_printf("virtio-sound: stream %u buffer %u: status %u, %u frames, flags %u at %lu\n",
		  a.stream, a.tag, (unsigned)a.status, a.frames, a.flags, a.position);
	mk_printf("virtio-sound: expected %u %u: status %u, %u frames, flags %u at %lu\n",
		  p->stream, tag, status, frames, flags, position);
	return 0;
}

int
event(int unit, unsigned type, unsigned id, int value0, snd_event_t *e)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!snd_event(unit, e)) {
		if (mk_ticks >= until) {
			mk_printf("virtio-sound: no event %u\n", type);
			return 0;
		}
		step();
	}
	if (e->event == type && e->id == id && e->value[0] == value0)
		return 1;
	mk_printf("virtio-sound: event %u id %u value %d, expected %u %u %d\n", e->event, e->id,
		  e->value[0], type, id, value0);
	return 0;
}

int
no_event(int unit)
{
	snd_event_t e;

	if (!snd_event(unit, &e))
		return 1;
	mk_printf("virtio-sound: unexpected event %u id %u value %d\n", e.event, e.id, e.value[0]);
	return 0;
}

/* ---- the device ------------------------------------------------------------- */

int
tap(tap_t *t, int n)
{
	mk_u32 p, head;

	t->dev = mk_pci_by_id(VIRTIO_PCI_VENDOR, 0x1059, n);
	t->common = t->config = 0;
	if (!t->dev)
		return 0;
	for (p = mk_pci_read(t->dev->bdf, 0x34, 1); p; p = head >> 8 & 0xFF) {
		volatile mk_u8 *at;

		head = mk_pci_read(t->dev->bdf, p, 4);
		if ((head & 0xFF) != PCI_CAP_ID_VNDR)
			continue;
		if (head >> 24 != VIRTIO_PCI_CAP_COMMON_CFG && head >> 24 != VIRTIO_PCI_CAP_DEVICE_CFG)
			continue;
		at = mk_mmio_map(t->dev->bar[mk_pci_read(t->dev->bdf, p + VIRTIO_PCI_CAP_BAR, 1)].base +
				 mk_pci_read(t->dev->bdf, p + VIRTIO_PCI_CAP_OFFSET, 4),
				 mk_pci_read(t->dev->bdf, p + VIRTIO_PCI_CAP_LENGTH, 4));
		if (head >> 24 == VIRTIO_PCI_CAP_COMMON_CFG)
			t->common = at;
		else
			t->config = at;
	}
	return t->common && t->config;
}

ring_t
tap_ring(const tap_t *t, unsigned queue)
{
	ring_t r;

	*(volatile mk_u16 *)(t->common + VIRTIO_PCI_Q_SELECT) = (mk_u16)queue;
	r.size = *(volatile mk_u16 *)(t->common + VIRTIO_PCI_Q_SIZE);
	r.desc = (volatile mk_u8 *)(mk_uptr)*(volatile mk_u32 *)(t->common + VIRTIO_PCI_Q_DESCLO);
	r.avail = (volatile mk_u8 *)(mk_uptr)*(volatile mk_u32 *)(t->common + VIRTIO_PCI_Q_AVAILLO);
	r.used = (volatile mk_u8 *)(mk_uptr)*(volatile mk_u32 *)(t->common + VIRTIO_PCI_Q_USEDLO);
	return r;
}

unsigned
tap_head(const ring_t *r, unsigned idx)
{
	return *(volatile mk_u16 *)(r->avail + 4 + 2 * (idx % r->size));
}

volatile mk_u8 *
tap_part(const ring_t *r, unsigned head, unsigned n, unsigned *len)
{
	volatile mk_u8 *d = r->desc + 16 * head;

	while (n-- > 0)
		d = r->desc + 16 * *(volatile mk_u16 *)(d + 14);
	if (len)
		*len = get32(d + 8);
	return (volatile mk_u8 *)(mk_uptr)get32(d);
}

void
tap_intx(const tap_t *t, int on)
{
	mk_u32 cmd = mk_pci_read(t->dev->bdf, 4, 2);

	mk_pci_write(t->dev->bdf, 4, 2, on ? cmd & ~0x400U : cmd | 0x400);
}

unsigned
tap_status(const tap_t *t)
{
	return t->common[VIRTIO_PCI_STATUS];
}

int
tap_used(const ring_t *r, unsigned idx)
{
	mk_u64 until = mk_ticks + 2000;

	while ((mk_u16)(USED_IDX(r) - idx) == 0 || (mk_u16)(USED_IDX(r) - idx) > r->size) {
		if (mk_ticks >= until) {
			mk_printf("virtio-sound: the device does not use entry %u\n", idx);
			return 0;
		}
		mk_idle();
	}
	return 1;
}

mk_u32
get32(const volatile mk_u8 *p)
{
	return p[0] | (mk_u32)p[1] << 8 | (mk_u32)p[2] << 16 | (mk_u32)p[3] << 24;
}

void
set32(volatile mk_u8 *p, mk_u32 v)
{
	p[0] = (mk_u8)v;
	p[1] = (mk_u8)(v >> 8);
	p[2] = (mk_u8)(v >> 16);
	p[3] = (mk_u8)(v >> 24);
}

int
filled(const mk_u8 *p, unsigned value, unsigned long size)
{
	unsigned long i;

	for (i = 0; i < size; i++)
		if (p[i] != value) {
			mk_printf("virtio-sound: byte %lu is %02x, not %02x\n", i, p[i], value);
			return 0;
		}
	return 1;
}
