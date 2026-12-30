/* SPDX-License-Identifier: BSD-2-Clause */
/* Tegra20 I2C target and NVEC keyboard. See PROVENANCE.md. */
#include "nvec.h"

enum { CONFIG = 0, TARGET = 0x20, DATA = 0x24, STATUS = 0x28,
       ADDRESS = 0x2c, ADDRESS2 = 0x30, DELAY_COUNT = 0x3c };
enum { READ = 2, ADDRESS_PHASE = 4, IRQ = 8, END = 16 };
enum { IDLE, RECEIVING, TURNAROUND, SENDING, RESTING, FAILED };
/* Silence within a transfer before the port is reset, in us. */
#define SILENCE 100000UL
enum { STALLS = 16, TRIES = 5 };
/* Unanswered port resets before the EC is started from the beginning. */
enum { QUIET = 2 };
/* Every request can collide with input from the EC. Ask for the battery
 * seldom, and while someone types or points only when it is overdue. */
#define POWER_FIRST 2000000UL
#define POWER_EVERY 10000000UL
#define POWER_OVERDUE 120000000UL
#define POWER_EXPIRY 300000000UL
#define INPUT_REST 2000000UL

/* First byte is the length on the wire. The second enable matters on Paz00. */
static const unsigned char setup[][8] = {
	{2,5,0xf4}, {3,4,0,1}, {4,5,3,1,1},
	{3,5,4,1}, {4,6,1,0xff,3}, {2,5,0xf4},
	{7,1,1,1,0,0,2,0}, {2,1,0}, /* lid reporting and current state */
#ifdef NVEC_ELAN
#define PS(c) {4,6,1,c,1}
#define INFO {4,6,1,0xe9,4}
	PS(0xf6), PS(0xf5), PS(0xe6), PS(0xe6), PS(0xe6), INFO,
	/* Sliced firmware query 01, high pair first. */
	PS(0xe6), PS(0xe8), PS(0), PS(0xe8), PS(0), PS(0xe8), PS(0),
	PS(0xe8), PS(1), INFO,
	/* Only after exact identity. Select v3 absolute mode and verify. */
	PS(0xf8), PS(0), PS(0xf8), PS(0x10), PS(0xf8), PS(0x0b), PS(0xe6),
	PS(0xf8), PS(0), PS(0xf8), PS(0x10), INFO,
#ifdef NVEC_TOUCH
	PS(0xf8), PS(0), INFO, /* v3 firmware ID also reports axis maxima */
#endif
	PS(0xf4), {3,6,3,6}
#undef PS
#undef INFO
#else
	{4,6,1,0xf4,1}, {3,6,3,3} /* PS/2 defaults after reset, 3-byte stream */
#endif
};
#define STEPS (sizeof setup / sizeof setup[0])
static const unsigned char noop[] = {2,7,2};

/* Physical positions, USB HID page 7. Unmapped positions emit nothing. */
static unsigned usage(unsigned code, int extended)
{
	static const unsigned char normal[] = {
		53,41,30,31,32,33,34,35,36,37,38,39,45,46,42,43,
		20,26,8,21,23,28,24,12,18,19,47,48,40,224,4,22,
		7,9,10,11,13,14,15,51,52,53,225,49,29,27,6,25,
		5,17,16,54,55,56,229,85,226,44,57,58,59,60,61,62,
		63,64,65,66,67,0,0,95,96,97,86,92,93,94,87,89,
		90,91,98,99,118,102,100,68,69
	};
	if (!extended)
		return code < sizeof normal ? normal[code] : 0;
	switch (code) {
	case 0x1d: return 228;
	case 0x20: return 127;
	case 0x30: return 128;
	case 0x35: return 84;
	case 0x37: return 70;
	case 0x38: return 230;
	case 0x41: case 0x4b: return 80;
	case 0x47: return 74;
	case 0x48: return 82;
	case 0x49: return 75;
	case 0x4d: return 79;
	case 0x4f: return 77;
	case 0x50: return 81;
	case 0x51: return 78;
	case 0x52: return 73;
	case 0x53: return 76;
	case 0x5b: return 227;
	case 0x5d: return 41;
	case 0x5e: return 86;
	default: return 0;
	}
}

static void change(struct nvec *n, unsigned key, int down)
{
	unsigned char *byte = &n->held[key >> 3];
	unsigned mask = 1u << (key & 7);
	if (key && !!(*byte & mask) != down) {
		*byte ^= mask;
		n->io->key(n->arg, key, down);
	}
}

/* TIMERUS wraps at 32 bits even when the host test uses LP64. */
static unsigned long elapsed_us(unsigned long now, unsigned long then)
{
	return (now - then) & 0xffffffffUL;
}

static void put(struct nvec *n, unsigned reg, unsigned value)
{
	n->io->write(n->arg, reg, value);
	(void)n->io->read(n->arg, reg); /* flush posted write */
}

static void port(struct nvec *n)
{
	put(n, CONFIG, 0x2c00);
	put(n, TARGET, 4);
	put(n, DELAY_COUNT, 0x1e);
	put(n, ADDRESS, 0x45);
	put(n, ADDRESS2, 0);
}

void nvec_start(struct nvec *n, const struct nvec_io *io, void *arg,
                unsigned long now)
{
	unsigned i;
	n->io = io;
	n->arg = arg;
	n->phase = IDLE;
	n->lid_known = n->lid_enabled = n->closed = 0;
	n->led = LED_IDLE;
	n->power.next = n->power.outstanding = 0;
	for (i = 0; i < NVEC_POWER_BYTES; ++i)
		n->power.data[i] = 0;
	n->power.data[0] = 1;
	n->pointer_enabled = n->reset_ok = n->buttons = n->used = 0;
#ifdef NVEC_ELAN
	n->fingers = n->head = 0;
	n->x = n->y = n->first_y = n->scroll = n->wheel = 0;
#endif
	n->pending = n->step = n->count = n->pos = 0;
	for (i = 0; i < sizeof n->held; ++i)
		n->held[i] = 0;
	n->stalls = n->tries = n->unproven = n->ready = n->revival = 0;
	n->pause = 0;
	n->input = now - INPUT_REST;
	n->power.first = 7;
	io->request(arg, 0);
	port(n);
	n->activity = n->started = now;
	io->request(arg, 1);
}

void nvec_stop(struct nvec *n)
{
	unsigned i;
	n->io->request(n->arg, 0);
	put(n, TARGET, 0);
	n->phase = FAILED;
	for (i = 1; i < 256; ++i)
		change(n, i, 0);
}

/* Let go of the bus, rest, then repeat the whole start: the EC may have
 * lost its setup, and a port reset alone does not always bring it back. */
static enum nvec_result revive(struct nvec *n, unsigned long now)
{
	unsigned i;
	n->io->request(n->arg, 0);
	put(n, TARGET, 0);
	n->phase = RESTING;
	n->pause = 100000UL << (n->revival < 6 ? n->revival : 6);
	++n->revival;
	n->started = n->activity = now;
	n->step = n->count = n->pos = n->pending = 0;
	n->stalls = n->tries = n->unproven = 0;
	for (i = 1; i < 256; ++i)
		change(n, i, 0);
	if (n->buttons)
		n->io->pointer(n->arg, 0, 0, 0);
	n->pointer_enabled = n->reset_ok = n->buttons = n->used = 0;
#ifdef NVEC_ELAN
	n->fingers = n->head = 0;
	n->scroll = 0;
#endif
	n->power.outstanding = 0;
	if (n->led == LED_ACTIVE)
		n->led = LED_QUEUED;
	return NVEC_PROGRESS;
}

static enum nvec_result fail(struct nvec *n, unsigned long now)
{
	if (n->ready)
		return revive(n, now);
	n->phase = FAILED;
	n->io->request(n->arg, 0);
	return NVEC_RESET;
}

static void restore(struct nvec *n, unsigned long now)
{
	unsigned i;
	n->phase = IDLE;
	n->count = n->pos = 0;
	n->activity = n->started = now;
	n->io->request(n->arg, 0);
	put(n, TARGET, 0);
	port(n);
	if (n->step < STEPS) {
		n->pending = 0;
		n->io->request(n->arg, 1);
		return;
	}
	/* A release may be among what was lost. Ask for a reading at once:
	 * only a complete message shows that the EC can reach us again. */
	++n->unproven;
	for (i = 1; i < 256; ++i)
		change(n, i, 0);
	if (n->power.outstanding) {
		if (n->power.outstanding == 2)
			n->power.data[1] &= 1;
		n->power.outstanding = n->pending = 0;
	}
	n->power.last = now - POWER_OVERDUE;
	if (n->led == LED_ACTIVE && !n->pending)
		n->io->request(n->arg, 1);
}

/* The paz00 EC at times stops in the middle of a transfer (seen after
 * three bytes of a reply). That costs one message, not the keyboard.
 * Drop it, let go of the bus and ask again for what was lost. A battery
 * or LED request already fetched has its own deadline. */
static enum nvec_result recover(struct nvec *n, unsigned long now)
{
	if (++n->stalls > STALLS || (n->step < STEPS && ++n->tries > (n->ready ? 1 : TRIES)))
		return fail(n, now);
	restore(n, now);
	return NVEC_PROGRESS;
}

static void lid(struct nvec *n, unsigned state)
{
	unsigned closed = !!(state & 2);
	if (!n->lid_known || n->closed != closed) {
		n->lid_known = 1;
		n->closed = closed;
		n->io->lid(n->arg, closed);
	}
}

#ifdef NVEC_ELAN
/* PS/2 replies are assumed to include ACK and any requested data. */
static int elan_ok(struct nvec *n, unsigned step, const unsigned char *p, unsigned len)
{
	if (p[3])
		return 0;
	(void)n;
	if (step == STEPS - 1)
		return len == 4;
	if (len != 4u + setup[step][4] || p[4] != 0xfa)
		return 0;
	switch (step) {
	case 13: return p[5] == 0x3c && p[6] == 3 && (!p[7] || p[7] == 0xc8);
	case 23: return p[5] == 0x15 && p[6] == 5 && !p[7];
	case 35: return p[5] == 0x0b;
#ifdef NVEC_TOUCH
	case 38:
		n->xmax = (p[5] & 15u) * 256 + p[6];
		n->ymax = (p[5] >> 4) * 256 + p[7];
		return n->xmax && n->ymax && n->xmax < 4095 && n->ymax < 4095;
#endif
	default: return 1;
	}
}

static void lose_contact(struct nvec *n)
{
	n->head = n->fingers = n->used = 0;
	n->scroll = 0;
#ifdef NVEC_TOUCH
	n->buttons = 0;
	n->io->pointer(n->arg, 0, 0, 0);
#endif
}

static void pointer(struct nvec *n, unsigned char byte)
{
	unsigned char *p = n->packet;
	unsigned count, head, tail;
	int x, y, dx = 0, dy = 0;
	p[n->used++] = byte;
	if (n->used < 6)
		return;
	n->used = 0;
	count = p[0] >> 6;
	head = (p[0] & 12) == 4 && (p[3] & 0xcf) == 2;
	tail = (p[0] & 12) == 12 && (p[3] & 0xce) == 12;
	if (p[0] == 0xc4 && p[1] == 255 && p[2] == 255 &&
	    p[3] == 2 && p[4] == 255 && p[5] == 255)
		return;
	if ((!head && !tail) || (count == 2 && tail && !n->head)) {
		lose_contact(n);
		return;
	}
	x = (p[1] & 15) * 256 + p[2];
	y = (p[4] & 15) * 256 + p[5];
#ifdef NVEC_TOUCH
	if (count && ((unsigned)x > n->xmax || (unsigned)y > n->ymax)) {
		lose_contact(n);
		return;
	}
	if (count == 2 && head)
		n->first_x = x;
#endif
	if (count == 2 && head) {
		n->first_y = y;
		n->head = 1;
		return;
	}
	n->head = 0;
	n->buttons = p[0] & 3;
	n->wheel = 0;
#ifdef NVEC_TOUCH
	if (count == 2) {
		n->point_x[0] = n->first_x;
		n->point_y[0] = n->first_y;
		n->point_x[1] = x;
		n->point_y[1] = y;
	} else if (count) {
		n->point_x[0] = x;
		n->point_y[0] = y;
	}
#endif
	if (count == 2)
		y = (y + n->first_y) / 2;
	if (count == 1 && n->fingers == 1) {
		dx = x - n->x;
		dy = n->y - y;
	}
	if (count == 2 && n->fingers == 2) {
		n->scroll += y - n->y;
		if (n->scroll >= 64 || n->scroll <= -64) {
			n->wheel = n->scroll / 64;
			n->scroll -= n->wheel * 64;
		}
	} else
		n->scroll = 0;
	n->x = x;
	n->y = y;
	n->fingers = count;
	n->io->pointer(n->arg, n->buttons, dx, dy);
}
#else
/* Standard PS/2 relative mode. NVEC may split or combine packets.
 * Never reinterpret a stream negotiated for Elantech absolute mode. */
static void pointer(struct nvec *n, unsigned char byte)
{
	unsigned f;
	int x, y;
	if (!n->used && !(byte & 8))
		return;
	n->packet[n->used++] = byte;
	if (n->used < 3)
		return;
	n->used = 0;
	f = n->packet[0];
	x = (f & 64) ? 0 : (int)n->packet[1] - ((f & 16) ? 256 : 0);
	y = (f & 128) ? 0 : ((f & 32) ? 256 : 0) - (int)n->packet[2];
	n->buttons = f & 7;
	n->io->pointer(n->arg, n->buttons, x, y);
}

#endif

/* One optional request per interval. A missing reply invalidates only
 * that sample. Never let a battery poll drive a controller reset. */
static const unsigned char queries[][2] = {
	{1,0}, {2,0}, {2,1}, {2,3}, {2,6}, {2,7}, {2,10}
};

/* LED commands and a busy EC can postpone polling. Expire fields
 * independently of poll progress, including at the point of use. */
static void expire_power(struct nvec_power *b, unsigned long now)
{
	unsigned i;
	for (i = 0; i < sizeof queries / sizeof queries[0]; ++i) {
		if ((b->data[1] & (1u << i)) &&
		    elapsed_us(now, b->sampled[i]) >= POWER_EXPIRY) {
			if (i == 1) b->data[1] &= 1;
			else b->data[1] &= ~(1u << i);
		}
	}
}

void nvec_power_snapshot(struct nvec *n, unsigned long now, unsigned char *out)
{
	unsigned i;
	expire_power(&n->power, now);
	out[0] = n->power.data[0];
	out[1] = n->power.data[1];
	/* Dependent readings have no meaning without a current slot status. */
	if (!(out[1] & 2)) out[1] &= 1;
	for (i = 2; i < NVEC_POWER_BYTES; ++i)
		out[i] = out[1] & (1u << ((i-2)/2)) ? n->power.data[i] : 0;
}

static void power_reply(struct nvec *n, unsigned char *p, unsigned len,
                        unsigned long now)
{
	struct nvec_power *b = &n->power;
	unsigned field;
	if (!n->pending || !b->outstanding || len < 4 || p[1] != len - 2 ||
	    p[0] != b->query[1] || p[2] != b->query[2])
		return;
	field = b->outstanding - 1;
	b->outstanding = n->pending = 0;
	if (elapsed_us(now, b->last) >= 1000000UL ||
	    p[3] || len != (field == 0 ? 8u : 6u)) {
		if (field == 1)
			b->data[1] &= 1;
		return;
	}
	if (!field && n->lid_enabled)
		lid(n, p[6]);
	if (field == 1) {
		if (!(p[4] & 1))
			b->data[1] &= 1;
		else if (p[5] > 100) {
			b->data[1] &= 1;
			return;
		}
	}
	b->sampled[field] = now;
	b->data[2 + 2 * field] = p[4];
	b->data[3 + 2 * field] = p[5];
	b->data[1] |= 1u << field;
}

static enum nvec_result message(struct nvec *n, unsigned long now)
{
	unsigned char *p = n->rx;
	unsigned len = n->count;
	unsigned scan;
	n->phase = IDLE;
	if (len < 2)
		return recover(n, now);
	n->stalls = n->unproven = 0;
	if (n->step == STEPS)
		n->revival = 0;
	if (p[0] & 0x80) {
		if (p[0] != 0xc5)
			n->input = now;
		if ((p[0] == 0x80 && len == 2) || (p[0] == 0xa0 && len == 3)) {
			scan = p[len - 1];
			change(n, usage(scan & 127, len == 3), !(scan & 128));
		}
		if (p[0] == 0xc5 && len == 6 && p[1] == 4 && n->lid_enabled)
			lid(n, p[4]);
		if (p[0] == 0xc1 && n->pointer_enabled) {
			unsigned i;
			if (p[1] != len - 2) {
#ifdef NVEC_ELAN
				lose_contact(n);
#else
				n->used = 0;
#endif
			} else
				for (i = 2; i < len; ++i)
					pointer(n, p[i]);
		}
		return NVEC_PROGRESS;
	}
	if (n->led == LED_ACTIVE && n->pending && len >= 4 &&
	    p[0] == n->led_cmd[1] && p[1] == len - 2 && p[2] == n->led_cmd[2]) {
		n->pending = 0;
		n->led = p[3] ? LED_ERROR : LED_OK;
	} else if (n->step == STEPS)
		power_reply(n, p, len, now);
	if (n->step < STEPS && n->pending && len >= 4 && p[1] == len - 2 &&
	    p[0] == setup[n->step][1] && p[2] == setup[n->step][2]) {
		if (p[3] && n->step < 6 && n->step != 4)
			return fail(n, now);
		switch (n->step) {
		case 4:
			n->reset_ok = !p[3] && len == 7 && p[4] == 0xfa &&
			              p[5] == 0xaa && !p[6];
			break;
		case 6:
			n->lid_enabled = !p[3];
			break;
		case 7:
			if (n->lid_enabled && !p[3] && len == 8)
				lid(n, p[6]);
			break;
#ifdef NVEC_ELAN
		default:
			if (n->step >= 8) {
				if (!elan_ok(n, n->step, p, len))
					n->step = STEPS - 1;
				else if (n->step == STEPS - 1)
					n->pointer_enabled = 1;
			}
			break;
#else
		case 8:
			if (p[3] || len != 5 || p[4] != 0xfa)
				n->step = STEPS - 1;
			break;
		case 9:
			n->pointer_enabled = !p[3];
			break;
#endif
		}
		n->pending = n->tries = 0;
		++n->step;
		if (n->step == 8 && !n->reset_ok)
			n->step = STEPS;
		if (n->step == STEPS) {
			n->power.last = now;
			n->started = now;
			if (n->ready)
				return NVEC_PROGRESS;
			n->ready = 1;
			return NVEC_READY;
		}
		n->activity = n->started = now;
		n->io->request(n->arg, 1);
	}
	return NVEC_PROGRESS;
}

/* False when the EC did not even fetch the request. */
static int poll_power(struct nvec *n, unsigned long now)
{
	struct nvec_power *b = &n->power;
	unsigned i, heard = 1;
	unsigned long since = elapsed_us(now, b->last);
	expire_power(b, now);
	if (b->outstanding && since >= 1000000UL) {
		if (!n->pending) {
			n->io->request(n->arg, 0);
			heard = elapsed_us(now, n->activity) < 1000000UL;
		}
		if (b->outstanding == 2)
			b->data[1] &= 1;
		b->outstanding = n->pending = 0;
		if (!heard)
			return 0;
	}
	if (n->led == LED_ACTIVE) {
		if (elapsed_us(now, n->led_start) >= 1000000UL) {
			if (!n->pending)
				n->io->request(n->arg, 0);
			n->pending = 0;
			n->led = LED_TIMEOUT;
		}
		return 1;
	}
	if (!b->outstanding && n->led == LED_QUEUED) {
		n->led_start = now;
		n->led = LED_ACTIVE;
		n->io->request(n->arg, 1);
		return 1;
	}
	if (b->outstanding || since < (b->first ? POWER_FIRST : POWER_EVERY))
		return 1;
	if (since < POWER_OVERDUE && elapsed_us(now, n->input) < INPUT_REST)
		return 1;
	b->last = now;
	if (b->first)
		--b->first;
	i = b->next;
	if (i >= 2 && (!(b->data[1] & 2) || !(b->data[4] & 1)))
		i = 0;
	b->next = (i + 1) % (sizeof queries / sizeof queries[0]);
	b->data[1] &= ~(1u << i);
	b->outstanding = i + 1;
	b->query[0] = 2;
	b->query[1] = queries[i][0];
	b->query[2] = queries[i][1];
	n->io->request(n->arg, 1);
	return 1;
}

enum nvec_result nvec_service(struct nvec *n, unsigned long now)
{
	unsigned s, value;
	const unsigned char *tx = n->pending ? noop : n->step < STEPS ?
		setup[n->step] : n->led == LED_ACTIVE ? n->led_cmd :
		n->power.outstanding ? n->power.query : noop;
	if (n->phase == FAILED)
		return NVEC_RESET;
	if (n->phase == RESTING) {
		if (elapsed_us(now, n->started) < n->pause)
			return NVEC_IDLE;
		n->phase = IDLE;
		port(n);
		n->activity = n->started = now;
		n->io->request(n->arg, 1);
		return NVEC_PROGRESS;
	}
	if (n->phase == TURNAROUND) {
		if (elapsed_us(now, n->activity) >= SILENCE)
			return recover(n, now);
		if (elapsed_us(now, n->turnaround) < 33)
			return NVEC_DELAY;
		put(n, DATA, tx[0]);
		n->io->request(n->arg, 0);
		n->pos = 1;
		n->phase = SENDING;
		return NVEC_PROGRESS;
	}
	s = n->io->read(n->arg, STATUS) & 0x1e;
	if (!(s & IRQ)) {
		/* Only without an interrupt is it the EC that is silent. With
		 * one, this service came late. */
		if (n->step < STEPS && elapsed_us(now, n->started) >= 1000000UL)
			return recover(n, now);
		if (n->phase != IDLE && elapsed_us(now, n->activity) >= SILENCE)
			return recover(n, now);
		/* Silence alone never ends the driver: the EC may come back. */
		if (n->unproven && n->phase == IDLE && elapsed_us(now, n->started) >= 1000000UL) {
			if (n->unproven > QUIET)
				return revive(n, now);
			restore(n, now);
			return NVEC_PROGRESS;
		}
		if (n->step == STEPS && n->phase == IDLE)
			if (!poll_power(n, now)) {
				restore(n, now);
				return NVEC_PROGRESS;
			}
		return NVEC_IDLE;
	}
	n->activity = now;
	if (s == (IRQ | ADDRESS_PHASE)) {
		/* A new address also ends whatever the EC left unfinished. */
		if (n->phase != IDLE && ++n->stalls > STALLS)
			return fail(n, now);
		(void)n->io->read(n->arg, DATA);
		put(n, DATA, 0);
		n->count = 0;
		n->phase = RECEIVING;
	} else if (s == (IRQ | READ | ADDRESS_PHASE)) {
		if (n->phase != RECEIVING || n->count != 1 || n->rx[0] != 1)
			return recover(n, now);
		n->turnaround = now;
		n->phase = TURNAROUND;
		return NVEC_DELAY;
	} else if (s == (IRQ | READ) && n->phase == SENDING) {
		if (n->pos > tx[0])
			return recover(n, now);
		put(n, DATA, tx[n->pos++]);
	} else if (s == (IRQ | READ | END) && n->phase == SENDING) {
		if (n->pos != tx[0] + 1u)
			return recover(n, now);
		if (tx != noop)
			n->pending = 1;
		n->phase = IDLE;
	} else if (s == IRQ && n->phase == RECEIVING) {
		value = n->io->read(n->arg, DATA);
		if (n->count == sizeof n->rx)
			return recover(n, now);
		n->rx[n->count++] = (unsigned char)value;
	} else if (s == (IRQ | END) && n->phase == RECEIVING) {
		(void)n->io->read(n->arg, DATA); /* clear terminal IRQ */
		return message(n, now);
	} else {
		return recover(n, now);
	}
	return NVEC_PROGRESS;
}
