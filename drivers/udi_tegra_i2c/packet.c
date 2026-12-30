/* SPDX-License-Identifier: BSD-2-Clause */
#include "packet.h"
#define B2 UDI_PIO_2BYTE
#define B4 UDI_PIO_4BYTE
#define LOAD(r, off) \
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, B2, off}, \
	{UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, B4, r}
#define SEND(off) LOAD(UDI_PIO_R2, off), \
	{UDI_PIO_OUT_IND + UDI_PIO_R2, B4, UDI_PIO_R1}
#define END {UDI_PIO_END_IMM, B2, 0}
enum { READ = 1, WRITE, SEND_THREE, SEND_FOUR, WAIT };
static udi_pio_trans_t ops[] = {
	{UDI_PIO_LABEL, 0, WAIT},
	{UDI_PIO_DELAY, 0, 10},
	{UDI_PIO_LABEL, 0, READ},
	LOAD(UDI_PIO_R1, 0),
	{UDI_PIO_IN_IND + UDI_PIO_R2, B4, UDI_PIO_R1},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, B2, 4},
	{UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R0, B4, UDI_PIO_R2},
	END,
	{UDI_PIO_LABEL, 0, WRITE},
	LOAD(UDI_PIO_R1, 0), SEND(4), END,
	{UDI_PIO_LABEL, 0, SEND_FOUR},
	LOAD(UDI_PIO_R1, 0), SEND(4), SEND(8), SEND(12),
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, B2, 16},
	{UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, B4, UDI_PIO_R2},
	{UDI_PIO_OUT_IND + UDI_PIO_R2, B4, UDI_PIO_R1}, END,
	{UDI_PIO_LABEL, 0, SEND_THREE},
	LOAD(UDI_PIO_R1, 0), SEND(4), SEND(8), SEND(12), END
};
enum { CHECK_SW, CHECK_IRQ, CONFIGURE, VERIFY, CHECK_FIFO, CLEAR,
       WRITE_REG, WAIT_REG, ACK_REG, READ_DATA, WAIT_DATA, COUNT, POP, ACK, DRAIN };

static void finish(struct ti_bus *b, udi_status_t st)
{
	b->busy = 0;
	if (st != UDI_OK)
		b->fault = 1;
	b->done(b, st);
}

static void complete(udi_cb_t *, udi_buf_t *, udi_status_t, udi_ubit16_t);

static void issue(struct ti_bus *b, unsigned phase, unsigned op,
                  unsigned off, udi_ubit32_t val)
{
	udi_ubit8_t *s = b->work->scratch;
	b->phase = phase;
	UDI_ATTR32_SET(s, off);
	UDI_ATTR32_SET(s + 4, val);
	udi_pio_trans(complete, b->work, b->map, op, NULL, NULL);
}

static void packet(struct ti_bus *b, unsigned read)
{
	udi_ubit8_t *s = b->work->scratch;
	UDI_ATTR32_SET(s + 8, read ? b->count - 1 : 0);
	UDI_ATTR32_SET(s + 12, (read ? 0xa0000UL : 0x30000UL) | b->addr);
	UDI_ATTR32_SET(s + 16, b->reg);
	b->left = 500;
	issue(b, read ? READ_DATA : WRITE_REG, read ? SEND_THREE : SEND_FOUR,
	      b->fifo, b->header);
}

static void complete(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	struct ti_bus *b = cb->context;
	udi_ubit8_t *s = cb->scratch;
	udi_ubit32_t v = UDI_ATTR32_GET(s + 4);
	unsigned f = b->fifo, cfg = b->id == 3 ? 0x40 : 0;
	unsigned i;
	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		finish(b, st);
		return;
	}
	switch (b->phase) {
	case CHECK_SW:
		if (!(v & (1UL << 26)) || (v & (1UL << 30)))
			break;
		issue(b, CHECK_IRQ, READ, f + 20, 0);
		return;
	case CHECK_IRQ:
		if (v)
			break;
		issue(b, CONFIGURE, WRITE, cfg, 0x2c00);
		return;
	case CONFIGURE:
		issue(b, VERIFY, READ, cfg, 0);
		return;
	case VERIFY:
		if (v == 0x2c00) {
			finish(b, UDI_OK);
			return;
		}
		break;
	case CHECK_FIFO:
		if ((v & 255) != 0x80)
			break;
		issue(b, CLEAR, WRITE, f + 24, 0xfc);
		return;
	case CLEAR:
		packet(b, 0);
		return;
	case WRITE_REG:
	case READ_DATA:
		issue(b, b->phase == WRITE_REG ? WAIT_REG : WAIT_DATA, WAIT, f + 24, 0);
		return;
	case WAIT_REG:
	case WAIT_DATA:
		if (v & 0x3c)
			break;
		if (!(v & 0x80)) {
			if (--b->left)
				issue(b, b->phase, WAIT, f + 24, 0);
			else
				finish(b, UDI_STAT_TIMEOUT);
		} else if (!b->count)
			issue(b, ACK, WRITE, f + 24, 0x80);
		else if (b->phase == WAIT_REG)
			issue(b, ACK_REG, WRITE, f + 24, 0x80);
		else
			issue(b, COUNT, READ, f + 16, 0);
		return;
	case ACK_REG:
		packet(b, 1);
		return;
	case COUNT:
		if ((v & 15) != (b->count + 3) / 4)
			break;
		issue(b, POP, READ, f + 4, 0);
		return;
	case POP:
		for (i = 0; i < 4 && b->pos < b->count; i++, v >>= 8)
			b->data[b->pos++] = v & 255;
		if (b->pos < b->count)
			issue(b, POP, READ, f + 4, 0);
		else
			issue(b, ACK, WRITE, f + 24, 0x80);
		return;
	case ACK:
		issue(b, DRAIN, READ, f + 24, 0);
		return;
	case DRAIN:
		if (!(v & 0xbc)) {
			finish(b, UDI_OK);
			return;
		}
		break;
	}
	finish(b, UDI_STAT_HW_PROBLEM);
}

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct ti_bus *b = cb->context;
	b->map = map;
	if (map == UDI_NULL_PIO_HANDLE)
		finish(b, UDI_STAT_CANNOT_BIND);
	else if (b->id == 3)
		issue(b, CHECK_SW, READ, 8, 0);
	else
		issue(b, CHECK_IRQ, READ, b->fifo + 20, 0);
}

void ti_open(struct ti_bus *b, udi_cb_t *work, unsigned id, void *owner, ti_done *done)
{
	udi_memset(b, 0, sizeof *b);
	b->owner = owner;
	b->done = done;
	if (id != 0 && id != 1 && id != 3) {
		finish(b, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	b->id = id;
	b->header = 0x10010UL | (id << 12);
	b->fifo = id == 3 ? 0x60 : 0x50;
	b->work = work;
	b->busy = 1;
	work->context = b;
	udi_pio_map(mapped, work, 0, 0, id == 3 ? 512 : 256,
	            ops, sizeof ops / sizeof ops[0],
	            UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

udi_status_t ti_read(struct ti_bus *b, unsigned addr, unsigned reg,
                     unsigned count, ti_done *done)
{
	if (!count || count > sizeof b->data || addr < 8 || addr > 119 ||
	    reg > 255 || !done)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (b->fault || b->map == UDI_NULL_PIO_HANDLE)
		return UDI_STAT_INVALID_STATE;
	if (b->busy)
		return UDI_STAT_BUSY;
	b->busy = 1;
	b->done = done;
	b->addr = addr << 1;
	b->reg = reg;
	b->count = count;
	b->pos = 0;
	issue(b, CHECK_FIFO, READ, b->fifo + 16, 0);
	return UDI_OK;
}

void ti_close(struct ti_bus *b)
{
	if (!b->busy && b->map != UDI_NULL_PIO_HANDLE) {
		udi_pio_unmap(b->map);
		b->map = UDI_NULL_PIO_HANDLE;
	}
}

