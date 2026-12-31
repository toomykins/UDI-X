/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * More frames at once than a card has buffers for, while the kernel is busy with something
 * else. Some are lost then, on real cards too. But those that come must be whole and in order,
 * and the card must go on afterwards. class Flood in outside.py is at the other end.
 */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));
static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));

void
host_write(const char *text, size_t size)
{
	char one[2] = { 0, 0 };

	while (size--) {
		one[0] = *text++;
		print(one);
	}
}

void host_stop(void) { end(1); }
uint64_t host_time_us(void) { return kit_cpu_clock_us(0); }
void *host_map(uint64_t physical, size_t size) { (void)size; return (void *)(uintptr_t)physical; }

#ifdef WITH_IRQ
int host_irq_on(unsigned irq, int level) { (void)level; irq_mask(irq, 0); return 1; }
void host_irq_off(unsigned irq) { irq_mask(irq, 1); }
void host_idle(uint64_t until) { kit_cpu_halt(until, 1000); }
#endif

static void
number(const char *before, unsigned n)
{
	char digits[11], *p = digits + 10;

	*p = 0;
	do
		*--p = (char)('0' + n % 10);
	while ((n /= 10) != 0);
	print(before);
	print(p);
}

static void
must(int right, const char *what, unsigned n)
{
	if (right)
		return;
	print("test: FAIL: ");
	print(what);
	number(" ", n);
	print("\n");
	end(1);
}

#define TYPE		0x88B5		/* give it back with its data turned over */
#define TYPE_END	0x88B6
#define TYPE_FLOOD	0x88B7		/* one of many, with its number */
#define TYPE_AWAY	0x88B8		/* do not call the kit for 100 ms */

static unsigned char frame[1518];

void
kernel_main(void)
{
	uint8_t us[6];
	unsigned i, last = 0, came = 0;
	uint64_t since;
	long size;

	print("test: begin\n");
	kit_dma_memory(dma, (uintptr_t)dma, sizeof dma);
#ifdef WITH_IRQ
	irq_start(1000);
#endif
	kit_start(heap, sizeof heap);
	must(kit_net_count() == 1 && kit_net_address(0, us) == 0, "no card", 0);
	for (since = host_time_us(); kit_net_link(0) != 1; kit_run(10))
		must(host_time_us() - since < 10000000, "no link", 0);
	/* the host waits for this one */
	for (i = 0; i < 6; i++) {
		frame[i] = 0xFF;
		frame[6 + i] = us[i];
	}
	frame[12] = TYPE >> 8;
	frame[13] = TYPE & 0xFF;
	for (since = host_time_us(); kit_net_send(0, frame, 60) != 0; kit_run(1))
		must(host_time_us() - since < 1000000, "the first frame was not sent", 0);

	for (since = host_time_us();;) {
		kit_idle();
		while ((size = kit_net_receive(0, frame, sizeof frame)) > 0) {
			unsigned type = (unsigned)frame[12] << 8 | frame[13];
			unsigned n = (unsigned)frame[14] << 8 | frame[15];

			since = host_time_us();
			if (type == TYPE_END) {
				number("test: of the flood came ", came);
				print("\ntest: end\n");
				end(0);
			} else if (type == TYPE_AWAY) {
				while (host_time_us() - since < 100000)
					;
			} else if (type == TYPE_FLOOD) {
				must(n > last, "out of order: frame", n);
				must(size == 60 + (long)(n * 397 % 1455), "another size: frame", n);
				for (i = 16; i < (unsigned)size; i++)
					must(frame[i] == (unsigned char)(n * 17 + i * 3), "wrong data: frame", n);
				last = n;
				came++;
			} else if (type == TYPE) {
				for (i = 0; i < 6; i++) {
					frame[i] = frame[6 + i];
					frame[6 + i] = us[i];
				}
				for (i = 14; i < (unsigned)size; i++)
					frame[i] ^= 0xFF;
				must(kit_net_send(0, frame, (size_t)size) == 0, "kit_net_send()", n);
			}
		}
		must(host_time_us() - since < 20000000, "nothing came for 20 seconds, after frame", last);
	}
}
