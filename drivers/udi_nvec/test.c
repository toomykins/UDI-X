/* SPDX-License-Identifier: BSD-2-Clause */
/* Synthetic Tegra register and EC peer. No device access. */
#include <assert.h>
#include <stdio.h>
#include "nvec.h"

static struct nvec n;
static unsigned long now;
static unsigned regs[16], pending, posted, asserted, events, last, down;

static unsigned long get(void *arg, unsigned reg)
{
	assert(arg == regs && reg < 64 && !(reg % 4));
	assert(!pending || posted == reg);
	pending = 0;
	return regs[reg / 4];
}

static void put(void *arg, unsigned reg, unsigned value)
{
	assert(arg == regs && reg < 64 && !(reg % 4) && !pending);
	/* The owner resets the controller here. */
	assert(reg || (!regs[8] && !asserted));
	posted = reg;
	pending = 1;
	regs[reg / 4] = value;
}

static void request(void *arg, int on)
{
	assert(arg == regs && !pending);
	asserted = on;
}

static void key(void *arg, unsigned usage, int pressed)
{
	assert(arg == regs && !pending);
	++events;
	last = usage;
	down = pressed;
}

static unsigned lid_events, motions;
static void lid(void *arg, int closed)
{
	assert(arg == regs && closed == (int)(lid_events % 2));
	++lid_events;
}
static void pointer(void *arg, unsigned buttons, int x, int y)
{
	if (!buttons && !x && !y)
		return; /* let go when the EC is started again */
	assert(arg == regs && buttons == 1 && x == -2 && y == -3);
	++motions;
}
static const struct nvec_io io = {get, put, request, key, lid, pointer};

static void start(void)
{
	nvec_start(&n, &io, regs, now);
	assert(regs[0] == 0x2c00 && regs[8] == 4 && regs[15] == 30);
	assert(regs[11] == 0x45 && regs[12] == 0 && asserted);
}

static enum nvec_result step(unsigned status, unsigned data)
{
	assert(!pending);
	regs[10] = status;
	regs[9] = data;
	return nvec_service(&n, now);
}

static void send(unsigned data)
{
	assert(step(8, data) == NVEC_PROGRESS);
}

static void address(void)
{
	assert(step(12, 0x8a) == NVEC_PROGRESS && regs[9] == 0);
}

static void fetch(const unsigned char *packet)
{
	unsigned i;
	address();
	send(1);
	assert(step(14, 0) == NVEC_DELAY);
	now = (now + 32) & 0xffffffffUL;
	assert(nvec_service(&n, now) == NVEC_DELAY);
	assert(nvec_service(&n, ++now) == NVEC_PROGRESS);
	assert(!asserted && regs[9] == packet[0]);
	for (i = 1; i <= packet[0]; ++i) {
		assert(step(10, 0) == NVEC_PROGRESS);
		assert(regs[9] == packet[i]);
	}
	assert(step(26, 0) == NVEC_PROGRESS);
}

static void keyboard(unsigned extended, unsigned code)
{
	address();
	send(extended ? 0xa0 : 0x80);
	if (extended)
		send(0xe0);
	send(code);
	assert(step(24, 0) == NVEC_PROGRESS);
}

static const unsigned char noop[] = {2,7,2};
static void setup(const unsigned char (*commands)[8], int first)
{
	unsigned i;
	for (i = 0; i < 10; ++i) {
		assert(asserted);
		fetch(commands[i]);
		if (!i && first) {
			fetch(noop);
			address(); send(0xc5); send(4); send(1);
			send(0); send(2); send(0);
			assert(step(24, 0) == NVEC_PROGRESS && !asserted);
		}
		address();
		send(commands[i][1]); send(i == 4 ? 5 : i == 7 ? 6 : i == 8 ? 3 : 2);
		send(commands[i][2]); send(0);
		if (i == 4) {
			send(250); send(170); send(0);
		}
		if (i == 7) {
			send(1); send(0); send(0); send(0);
		}
		if (i == 8)
			send(250);
		assert(step(24, 0) == (i == 9 && first ? NVEC_READY : NVEC_PROGRESS));
	}
}

int main(void)
{
	static const unsigned char commands[][8] = {
		{2,5,244}, {3,4,0,1}, {4,5,3,1,1},
		{3,5,4,1}, {4,6,1,255,3}, {2,5,244},
		{7,1,1,1,0,0,2,0}, {2,1,0}, {4,6,1,244,1}, {3,6,3,3}
	};
	unsigned i;
	now = 0xffffffffUL - 15; /* timer wraps during the first turnaround */
	start();
	setup(commands, 1);
	assert(!asserted && !events && lid_events == 1 && n.pointer_enabled);
	for (i = 0; i < 2; i++) {
		address(); send(0xc5); send(4); send(1); send(0); send(2); send(0);
		assert(step(24, 0) == NVEC_PROGRESS && lid_events == 2);
	}
	address(); send(0xc1); send(2); send(0); send(0x19);
	assert(step(24, 0) == NVEC_PROGRESS && !motions);
	address(); send(0xc1); send(2); send(254); send(3);
	assert(step(24, 0) == NVEC_PROGRESS && motions == 1);
	fetch(noop);
	{
		static const unsigned char ac[] = {2,1,0}, slot[] = {2,2,0};
		static const unsigned char current[] = {2,2,3};
		unsigned char sample[NVEC_POWER_BYTES];
		now += 5000000;
		assert(step(0, 0) == NVEC_IDLE && asserted);
		fetch(ac);
		address(); send(1); send(6); send(0); send(0);
		send(1); send(0); send(2); send(0);
		assert(step(24, 0) == NVEC_PROGRESS && n.power.data[1] == 1);
		now += 5000000;
		assert(step(0, 0) == NVEC_IDLE && asserted);
		fetch(slot);
		address(); send(2); send(4); send(0); send(0); send(5); send(71);
		assert(step(24, 0) == NVEC_PROGRESS && n.power.data[1] == 3);
		assert(n.power.data[4] == 5 && n.power.data[5] == 71);
		now += 5000000;
		assert(step(0, 0) == NVEC_IDLE && asserted);
		/* Not even fetched: the port is set up again. */
		now += 1000000;
		regs[8] = 0;
		assert(step(0, 0) == NVEC_PROGRESS && !asserted && !n.power.outstanding);
		assert(regs[8] == 4 && n.unproven == 1);
		/* A response can arrive before another idle service call. */
		assert(step(0, 0) == NVEC_IDLE && asserted);
		fetch(current);
		now += 1000000;
		address(); send(2); send(4); send(3); send(0); send(10); send(0);
		assert(step(24, 0) == NVEC_PROGRESS && !n.power.outstanding);
		nvec_power_snapshot(&n, now, sample);
		assert(sample[1] == 3 && !sample[8]);
		/* A poll delayed by other EC work cannot keep old readings
		 * valid, including across a 32-bit timer wrap. */
		n.power.sampled[0] = 0xff000000UL;
		n.power.sampled[1] = 0xff000000UL + 5000000;
		n.power.sampled[2] = 0xff000000UL + 10000000;
		n.power.data[1] |= 4;
		n.power.data[6] = 42;
		now = (0xff000000UL + 299999999) & 0xffffffffUL;
		nvec_power_snapshot(&n, now, sample);
		assert(sample[1] == 7 && sample[2] && sample[6] == 42);
		nvec_power_snapshot(&n, ++now, sample);
		assert(sample[1] == 6 && !sample[2] && sample[6] == 42);
		now += 5000000;
		nvec_power_snapshot(&n, now, sample);
		assert(!sample[1] && !sample[4] && !sample[5] && !sample[6]);
	}
	keyboard(0, 0x1c); keyboard(0, 0x1c);
	assert(events == 1 && last == 40 && down);
	keyboard(0, 0x9c);
	assert(events == 2 && last == 40 && !down);
	keyboard(0, 0x14); keyboard(0, 0x94);
	assert(events == 4 && last == 23 && !down);
	keyboard(1, 0x48);
	assert(events == 5 && last == 82 && down);
	/* An oversized message costs only itself. */
	address();
	for (i = 0; i < 34; ++i)
		send(0);
	regs[8] = 0;
	assert(step(8, 0) == NVEC_PROGRESS && regs[8] == 4);
	keyboard(1, 0xc8);
	assert(events == 6 && last == 82 && !down);
	/* The stop seen on paz00: a reply ends after three bytes. The next
	 * key comes either with a new address or after the port reset. */
	address(); send(2); send(4); send(0);
	keyboard(0, 0x1c);
	assert(events == 7 && last == 40 && down && !n.stalls);
	address(); send(2); send(4); send(0);
	now = (now + 99999) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_IDLE);
	++now;
	regs[8] = 0;
	assert(step(0, 0) == NVEC_PROGRESS && regs[8] == 4 && !asserted);
	keyboard(0, 0x9c);
	assert(events == 8 && !down);
	keyboard(1, 0x48);
	assert(events == 9 && last == 82 && down);
	/* Silent after the reset: ask, and reset again until it answers.
	 * The held key does not stay down. */
	address(); send(0x80);
	now = (now + 100000) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_PROGRESS && events == 10 && !down);
	for (i = 0; i < 2; ++i) {
		assert(step(0, 0) == NVEC_IDLE && asserted);
		now = (now + 999999) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_IDLE);
		now = (now + 1) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && !asserted && n.unproven == i + 2);
	}
	assert(step(0, 0) == NVEC_IDLE && asserted);
	keyboard(1, 0x48);
	assert(events == 11 && last == 82 && down && !n.unproven);
	now = (now + 1000000) & 0xffffffffUL;
	/* Heard, but the battery request was never fetched. */
	assert(step(0, 0) == NVEC_PROGRESS && n.unproven == 1 && !down);
	/* An EC that never finishes a transfer, or never speaks again, is
	 * started from the beginning, less and less often, for ever. */
	for (i = 0; i < 16; ++i) {
		address();
		now = (now + 100000) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && n.step);
	}
	address();
	now = (now + 100000) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_PROGRESS && !n.step && !asserted && !regs[8]);
	assert(events == 12 && last == 82 && !down && !n.pointer_enabled);
	for (i = 0; i < 40; ++i) {
		unsigned long rest = 100000UL << (i < 6 ? i : 6);
		assert(n.pause == rest);
		now = (now + rest - 1) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_IDLE && !asserted && !regs[8]);
		now = (now + 1) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && asserted && regs[8] == 4);
		now = (now + 1000000) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && asserted && regs[8] == 4);
		now = (now + 1000000) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && !asserted && !regs[8]);
	}
	now = (now + n.pause) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_PROGRESS && asserted);
	setup(commands, 0);
	assert(n.pointer_enabled && n.step == 10 && n.revival);
	keyboard(1, 0x48);
	assert(events == 13 && last == 82 && down && !n.revival);
	/* Typing puts the battery off, but not for ever. */
	assert(!n.power.outstanding);
	n.power.first = 0;
	n.power.last = now;
	for (i = 0; i < 119; ++i) {
		now = (now + 1000000) & 0xffffffffUL;
		keyboard(1, 0x48);
		assert(step(0, 0) == NVEC_IDLE && !asserted);
	}
	now = (now + 1000000) & 0xffffffffUL;
	keyboard(1, 0xc8);
	assert(step(0, 0) == NVEC_IDLE && asserted);
	nvec_stop(&n);
	now = 0xfffffff0UL;
	start();
	now = (now + 999999) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_IDLE);
	++now;
	assert(step(0, 0) == NVEC_PROGRESS && asserted);
	for (i = 0; i < 4; ++i) {
		now = (now + 1000000) & 0xffffffffUL;
		assert(step(0, 0) == NVEC_PROGRESS && asserted);
	}
	now = (now + 1000000) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_RESET && !asserted);
	nvec_stop(&n);
	/* The same stop at startup: the command is sent again. */
	now = 0xfffffff0UL;
	start();
	fetch(commands[0]);
	assert(!asserted);
	address(); send(5); send(2); send(244);
	now = (now + 100000) & 0xffffffffUL;
	assert(step(0, 0) == NVEC_PROGRESS && asserted);
	fetch(commands[0]);
	address(); send(5); send(2); send(244); send(0);
	assert(step(24, 0) == NVEC_PROGRESS && asserted && n.step == 1);
	nvec_stop(&n);
	start();
	fetch(commands[0]);
	address(); send(5); send(2); send(244); send(1);
	assert(step(24, 0) == NVEC_RESET);
	nvec_stop(&n);
	puts("NVEC register, startup, keyboard and recovery tests passed");
	return 0;
}
