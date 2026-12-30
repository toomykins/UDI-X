/* SPDX-License-Identifier: BSD-2-Clause */
#include "gpio.h"

enum { FREE, SNAPSHOT, CONFIGURE, READY, GET, SET, RESTORE, FAULT };
enum { CNF, OE, OUT, IN };
enum { READ_LINE = 1, WRITE_LINE };
#define LOAD(r, off) \
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, off }, \
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, UDI_PIO_4BYTE, r }

/* The upper alias is write-only. Drain it by reading the corresponding
 * ordinary port register, then check only the bit owned by this line. */
static udi_pio_trans_t ops[] = {
	{ UDI_PIO_LABEL, 0, WRITE_LINE },
	LOAD(UDI_PIO_R1, 4),
	LOAD(UDI_PIO_R2, 8),
	{ UDI_PIO_OUT_IND + UDI_PIO_R2, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_LABEL, 0, READ_LINE },
	LOAD(UDI_PIO_R1, 0),
	{ UDI_PIO_IN_IND + UDI_PIO_R2, UDI_PIO_4BYTE, UDI_PIO_R1 },
	{ UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R2 }
};

static void advance(struct tg_line *l);
static void completed(udi_cb_t *, udi_buf_t *, udi_status_t, udi_ubit16_t);

static unsigned mask(const struct tg_line *l)
{
	return 1u << (l->pin % 8);
}

static void access_line(struct tg_line *l, unsigned reg, unsigned write,
                        unsigned raw)
{
	udi_ubit8_t *s = l->work->scratch;
	unsigned off = (l->pin / 32) * 0x80 + ((l->pin / 8) % 4) * 4 + reg * 16;
	l->reg = reg;
	UDI_ATTR32_SET(s, off);
	if (write) {
		UDI_ATTR32_SET(s + 4, off + 0x800);
		UDI_ATTR32_SET(s + 8, mask(l) * (0x100u | raw));
	}
	udi_pio_trans(completed, l->work, l->map,
	              write ? WRITE_LINE : READ_LINE, NULL, NULL);
}

static void finish(struct tg_line *l, unsigned state, udi_status_t st, unsigned v)
{
	if (state == FREE) {
		if (l->map != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(l->map);
		l->map = UDI_NULL_PIO_HANDLE;
		l->controller->claimed[l->pin / 8] &= ~mask(l);
	}
	l->state = state;
	l->done(l, st, v);
}

static void completed(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st,
                      udi_ubit16_t result)
{
	struct tg_line *l = cb->context;
	unsigned raw = !!(result & mask(l));
	(void)buf;
	if (l->state == GET) {
		finish(l, READY, st, st == UDI_OK ? raw ^ l->low : 0);
		return;
	}
	if (l->state == SNAPSHOT) {
		if (st != UDI_OK) {
			finish(l, FREE, st, 0);
			return;
		}
		l->saved |= raw << l->reg;
	} else {
		if (st == UDI_OK && raw != l->value)
			st = UDI_STAT_HW_PROBLEM;
		if (st != UDI_OK) {
			/* Retain ownership on failed writes. Only release may
			 * retry restoration, including after a partial setup. */
			finish(l, FAULT, st, 0);
			return;
		}
#ifdef PAZ_PANEL
		if (l->state == RESTORE) {
			finish(l, FREE, UDI_OK, 0);
			return;
		}
#endif
		if (l->state == SET) {
			finish(l, READY, UDI_OK, raw ^ l->low);
			return;
		}
	}
	++l->step;
	advance(l);
}

static void advance(struct tg_line *l)
{
	unsigned reg;
	if (l->state == SNAPSHOT) {
		if (l->step < 3) {
			access_line(l, l->step, 0, 0);
			return;
		}
#ifdef PAZ_PANEL
		/* Do not blank an inherited display, even briefly. Only claim
		 * an already configured GPIO output with its latch low. */
		if (l->saved != 3 || !l->output || l->low || l->value)
			finish(l, FREE, UDI_STAT_CANNOT_BIND, 0);
		else
			finish(l, READY, UDI_OK, 0);
		return;
#endif
		l->state = CONFIGURE;
		l->step = l->output ? 0 : 1;
	}
	if (l->state == CONFIGURE) {
		/* Preload OUT before enabling a driver. Never touch OUT
		 * when acquiring an input. Select GPIO last. */
		if (l->step == 3) {
			finish(l, READY, UDI_OK, 0);
			return;
		}
		reg = OUT - l->step;
		if (reg != OUT)
			l->value = reg == CNF || l->output;
	} else {
		/* Return an SFIO pin to its peripheral first. For a saved
		 * input disable OE before restoring the old output latch. */
		static const unsigned order[4][3] = {
			{CNF, OE, OUT}, {OE, OUT, CNF},
			{CNF, OUT, OE}, {OUT, OE, CNF}
		};
		if (l->step == 3) {
			finish(l, FREE, UDI_OK, 0);
			return;
		}
		reg = order[l->saved & 3][l->step];
		l->value = (l->saved >> reg) & 1;
	}
	access_line(l, reg, 1, l->value);
}

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct tg_line *l = cb->context;
	l->map = map;
	if (map == UDI_NULL_PIO_HANDLE) {
		finish(l, FREE, UDI_STAT_CANNOT_BIND, 0);
		return;
	}
	advance(l);
}

udi_status_t tg_acquire(struct tg_controller *c, struct tg_line *l,
                        udi_cb_t *work, unsigned pin, unsigned output,
                        unsigned active_low, unsigned initial, tg_done *done)
{
	if (!c || !l || !work || !work->scratch || !done || pin >= TG_PINS ||
	    output > 1 || active_low > 1 || initial > 1)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (l->state != FREE || (c->claimed[pin / 8] & (1u << (pin % 8))))
		return UDI_STAT_BUSY;
	l->pin = pin;
	c->claimed[pin / 8] |= mask(l);
	l->controller = c;
	l->work = work;
	work->context = l;
	l->output = output;
	l->low = active_low;
	l->value = initial ^ active_low;
	l->done = done;
	l->saved = l->step = 0;
	l->state = SNAPSHOT;
	udi_pio_map(mapped, work, c->regset, 0, 0x1000, ops, sizeof ops / sizeof ops[0],
	            UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	return UDI_OK;
}

udi_status_t tg_get(struct tg_line *l, tg_done *done)
{
	if (!l || !done)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (l->state != READY)
		return UDI_STAT_INVALID_STATE;
	l->done = done;
	l->state = GET;
	access_line(l, l->output ? OUT : IN, 0, 0);
	return UDI_OK;
}

udi_status_t tg_set(struct tg_line *l, unsigned logical, tg_done *done)
{
	if (!l || !done || logical > 1)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (l->state != READY || !l->output)
		return UDI_STAT_INVALID_STATE;
	l->done = done;
	l->state = SET;
	l->value = logical ^ l->low;
	access_line(l, OUT, 1, l->value);
	return UDI_OK;
}

udi_status_t tg_release(struct tg_line *l, tg_done *done)
{
	if (!l || !done)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (l->state != READY && l->state != FAULT)
		return UDI_STAT_INVALID_STATE;
	l->done = done;
#ifdef PAZ_PANEL
	/* A cold claim made no direction or mux changes. */
	if (l->state == READY && !l->value) {
		finish(l, FREE, UDI_OK, 0);
		return UDI_OK;
	}
#endif
	l->state = RESTORE;
#ifdef PAZ_PANEL
	l->step = 0;
	l->value = 0;
	access_line(l, OUT, 1, 0);
#else
	l->step = 0;
	advance(l);
#endif
	return UDI_OK;
}

unsigned tg_claimed(const struct tg_line *l)
{
	return l && l->state != FREE;
}
