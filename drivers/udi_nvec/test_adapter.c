/* SPDX-License-Identifier: BSD-3-Clause */
/* Deterministic UDI callbacks. PIO and GPIO completions are deliberately
 * deferred to exercise serialization and shutdown while work is pending. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "adapter.h"

static struct nvec_adapter a;
static struct nvec_channel ch;
static udi_cb_t worker, timer;
static udi_ubit8_t scratch[8];
static udi_pio_trans_t *list;
static unsigned size, label, reg[64], elapsed, delays, gpio, line;
static unsigned ignore_delay, ready, stopped, freed, allocs, unbound, mapped;
static udi_status_t error;
static udi_timer_tick_call_t *tick;
static udi_pio_trans_call_t *done;
static udi_x_input_event_cb_t events[NVEC_EVENTS], *sent[16];
static unsigned count;
static udi_x_input_bind_cb_t bind;

void *udi_memset(void *s, udi_ubit8_t v, udi_size_t n)
{
	return memset(s, v, n);
}

static unsigned long now_us(struct nvec_adapter *p)
{
	assert(p == &a);
	return elapsed;
}

void udi_timer_start_repeating(udi_timer_tick_call_t *fn, udi_cb_t *cb,
                               udi_time_t period)
{
	assert(cb == &timer && !tick && !period.seconds);
	assert(period.nanoseconds == 1000000);
	tick = fn;
}

void udi_timer_cancel(udi_cb_t *cb)
{
	assert(cb == &timer && tick);
	tick = NULL;
}

void udi_pio_map(udi_pio_map_call_t *fn, udi_cb_t *cb, udi_ubit32_t set,
                 udi_ubit32_t off, udi_ubit32_t len, udi_pio_trans_t *p,
                 udi_ubit16_t n, udi_ubit16_t flags, udi_ubit32_t pace,
                 udi_index_t domain)
{
	assert(!mapped && !set && !off && len == 256 && !pace && !domain);
	assert(flags == (UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN));
	mapped = 1;
	list = p;
	size = n;
	fn(cb, (udi_pio_handle_t)p);
}

void udi_pio_unmap(udi_pio_handle_t h)
{
	assert(mapped && h == (udi_pio_handle_t)list && !done && !gpio);
	mapped = 0;
}

void udi_pio_trans(udi_pio_trans_call_t *fn, udi_cb_t *cb, udi_pio_handle_t h,
                   udi_index_t start, udi_buf_t *buf, void *mem)
{
	assert(mapped && h == (udi_pio_handle_t)list && cb == &worker);
	assert(!done && !gpio && !buf && !mem);
	label = start;
	done = fn;
}

/* Execute the adapter's PIO subset and check each posted write drains. */
static void run_pio(void)
{
	unsigned i, posted = 0, r[3] = {0,0,0};
	udi_pio_trans_call_t *fn = done;
	done = NULL;
	for (i = 0; i < size; i++)
		if (list[i].pio_op == UDI_PIO_LABEL && list[i].operand == label)
			break;
	for (++i; i < size; ++i) {
		unsigned op = list[i].pio_op, v = list[i].operand;
		switch (op) {
		case UDI_PIO_IN:
			assert(list[i].tran_size == UDI_PIO_4BYTE);
			assert(v == 0x24 || v == 0x28);
			r[0] = reg[v/4];
			break;
		case UDI_PIO_LOAD_IMM: r[0] = v; break;
		case UDI_PIO_LOAD + UDI_PIO_SCRATCH:
			assert(r[0] <= 4 && v <= 2 && list[i].tran_size == UDI_PIO_4BYTE);
			r[v] = UDI_ATTR32_GET(scratch + r[0]);
			break;
		case UDI_PIO_OUT_IND + UDI_PIO_R2:
			assert(!posted && v == 1 && r[1] < 256 && !(r[1] % 4));
			assert(list[i].tran_size == UDI_PIO_4BYTE);
			reg[r[1]/4] = r[2];
			posted = r[1] + 1;
			break;
		case UDI_PIO_IN_IND + UDI_PIO_R2:
			assert(v == 1 && posted == r[1] + 1);
			assert(list[i].tran_size == UDI_PIO_4BYTE);
			r[2] = reg[r[1]/4];
			posted = 0;
			break;
		case UDI_PIO_DELAY:
			assert(v == 33);
			if (!ignore_delay)
			elapsed += v;
			++delays;
			break;
		case UDI_PIO_END:
		case UDI_PIO_END_IMM:
			assert(!posted && !v);
			fn(&worker, NULL, UDI_OK, op == UDI_PIO_END ? r[0] : 0);
			return;
		default: assert(0);
		}
	}
	assert(0);
}

static void pump(void)
{
	unsigned limit = 32;
	while (done || gpio) {
		assert(limit--);
		if (done)
			run_pio();
		else {
			line = gpio - 1;
			gpio = 0;
			nvec_gpio_done(&a, UDI_OK);
		}
	}
}

static void request(struct nvec_adapter *p, int on)
{
	assert(p == &a && !done && !gpio);
	gpio = 1 + on;
}

static void online(struct nvec_adapter *p)
{
	assert(p == &a && tick);
	++ready;
}

static void offline(struct nvec_adapter *p, udi_status_t st)
{
	assert(p == &a && !tick && !mapped && !line);
	++stopped;
	error = st;
}

static const struct nvec_owner owner = {now_us, request, online, offline};

void udi_cb_alloc(udi_cb_alloc_call_t *fn, udi_cb_t *cb, udi_index_t id,
                  udi_channel_t chan)
{
	assert(id == 3 && chan == cb->channel && allocs < NVEC_EVENTS);
	fn(cb, UDI_GCB(&events[allocs++]));
}

void udi_cb_free(udi_cb_t *cb)
{
	assert(cb);
	++freed;
}

void udi_channel_event_complete(udi_channel_event_cb_t *cb, udi_status_t st)
{
	assert(cb && st == UDI_OK);
}

void udi_x_input_bind_ack(udi_x_input_bind_cb_t *b, udi_status_t st)
{
	assert(b == &bind && st == UDI_OK && b->bus_type == UDI_X_INPUT_BUS_I2C);
	assert(b->kinds == (UDI_X_INPUT_KIND_KEYBOARD | UDI_X_INPUT_KIND_SWITCH) && b->n_ind == NVEC_EVENTS);
}

void udi_x_input_unbind_ack(udi_x_input_bind_cb_t *b)
{
	assert(b == &bind);
	++unbound;
}

void udi_x_input_ctrl_ack(udi_x_input_ctrl_cb_t *cb, udi_status_t st)
{
	assert(cb && st == UDI_STAT_NOT_SUPPORTED);
}

void udi_x_input_event_ind(udi_x_input_event_cb_t *cb)
{
	assert(count < 16 && cb->frame_seq == count);
	sent[count++] = cb;
}

static void irq(unsigned s, unsigned d)
{
	reg[10] = s;
	reg[9] = d;
	nvec_irq(&a);
	pump();
}

static void key(unsigned scan)
{
	irq(12, 0x8a);
	irq(8, 0x80);
	irq(8, scan);
	reg[10] = 24;
	tick(timer.context, 0);
	pump();
}

int main(void)
{
	static const unsigned char cmds[][8] = {
		{2,5,244}, {3,4,0,1}, {4,5,3,1,1},
		{3,5,4,1}, {4,6,1,255,3}, {2,5,244},
		{7,1,1,1,0,0,2,0}, {2,1,0}, {4,6,1,244,1}, {3,6,3,3}
	};
	unsigned i, j;
	udi_pio_trans_call_t *fn;
	elapsed = 0xfffffff0U;
	worker.scratch = scratch;
	nvec_open(&a, &owner, &worker, &timer, 3);
	pump();
	assert(line && tick && reg[0] == 0x2c00 && reg[8] == 4);
	assert(reg[15] == 30 && reg[11] == 0x45 && !reg[12]);
	for (i = 0; i < 8; ++i) {
		assert(line && !ready);
		/* Deliver the next IRQ before the address ACK has drained. */
		reg[10] = 12;
		reg[9] = 0x8a;
		nvec_irq(&a);
		run_pio();
		run_pio();
		assert(done);
		reg[10] = 0;
		nvec_irq(&a);
		pump();
		assert(!a.busy && !a.pending);
		irq(8, 1);
		irq(14, 0);
		if (!i)
			assert(elapsed == 17);
		assert(!line && delays == i + 1 && reg[9] == cmds[i][0]);
		for (j = 1; j <= cmds[i][0]; ++j) {
			irq(10, 0);
			assert(reg[9] == cmds[i][j]);
		}
		irq(26, 0);
		irq(12, 0x8a);
		irq(8, cmds[i][1]); irq(8, 2);
		irq(8, cmds[i][2]); irq(8, 0);
		irq(24, 0);
	}
	assert(ready == 1 && tick && !line);
	ch.adapter = &a;
	bind.gcb.context = &ch;
	bind.meta_version = UDI_X_INPUT_VERSION;
	nvec_input_ops.bind_req_op(&bind);
	key(0x1c); key(0x9c); key(0x14); key(0x94);
	assert(count == 4 && sent[0]->ev[0].page == 7);
	assert(sent[0]->ev[0].usage == 40 && sent[0]->ev[0].value == 1);
	assert(sent[1]->ev[0].value == 0 && sent[2]->ev[0].usage == 23);
	key(0x1e);
	assert(count == 4);
	nvec_input_ops.event_res_op(sent[0]);
	assert(count == 5 && sent[4]->flags == UDI_X_INPUT_DROPPED);
	assert(sent[4]->ev[0].usage == 4 && sent[4]->ev[0].value);
	nvec_irq(&a);
	nvec_close(&a);
	pump();
	assert(stopped == 1 && !error && !reg[8] && count == 6);
	assert(sent[5]->flags == UDI_X_INPUT_GONE && !sent[5]->count);
	nvec_input_ops.unbind_req_op(&bind);
	assert(!unbound);
	for (i = 1; i < count; ++i)
		nvec_input_ops.event_res_op(sent[i]);
	assert(unbound == 1 && freed == NVEC_EVENTS);
	nvec_open(&a, &owner, &worker, &timer, 3);
	pump();
	nvec_irq(&a);
	fn = done;
	done = NULL;
	fn(&worker, NULL, UDI_STAT_HW_PROBLEM, 0);
	pump();
	assert(error == UDI_STAT_HW_PROBLEM && stopped == 2 && !reg[8]);
	nvec_open(&a, &owner, &worker, &timer, 3);
	pump();
	ignore_delay = 1;
	irq(12, 0x8a); irq(8, 1); irq(14, 0);
	assert(error == UDI_STAT_NOT_SUPPORTED && stopped == 3 && !reg[9]);
	nvec_open(&a, &owner, &worker, &timer, 3);
	pump();
	for (i = 0; i < 6; ++i) {
		/* Five tries for a silent EC, each with a fresh port. */
		assert(stopped == 3 && reg[8] == 4);
		elapsed += 1000000;
		reg[10] = 0;
		tick(timer.context, 0);
		pump();
	}
	assert(error == UDI_STAT_HW_PROBLEM && stopped == 4 && !reg[8]);
	puts("NVEC PIO and input adapter tests passed");
	return 0;
}
