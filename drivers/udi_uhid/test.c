/* SPDX-License-Identifier: BSD-3-Clause */
/* hidmouse.h alone: layouts, refusals, and damaged and random descriptors.
 * tests/components.sh builds it with the address and undefined-behaviour
 * sanitizers. Fuzzed input is in heap blocks of the exact size for them. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t udi_ubit8_t, udi_boolean_t;
typedef uint16_t udi_ubit16_t;
typedef uint32_t udi_ubit32_t;
typedef int32_t udi_sbit32_t;
typedef size_t udi_size_t;
#define TRUE 1
#define FALSE 0
#define udi_memset memset
#define PAGE_GDESKTOP 1
#define PAGE_BUTTON 9
#define GD_X 0x30
#define GD_Y 0x31
#define GD_WHEEL 0x38
#include "hidmouse.h"

static const uint8_t boot[] = {	/* three bytes and a wheel, no IDs */
	5,1,9,2,0xa1,1,9,1,0xa1,0,5,9,0x19,1,0x29,3,0x15,0,0x25,1,0x95,3,0x75,1,
	0x81,2,0x95,1,0x75,5,0x81,1,5,1,9,0x30,9,0x31,9,0x38,0x15,0x81,0x25,0x7f,
	0x75,8,0x95,3,0x81,6,0xc0,0xc0};
static const uint8_t ids[] = {	/* ID 1 keys, ID 2 mouse with 16-bit axes, ID 1 again */
	5,1,9,6,0xa1,1,0x85,1,5,7,0x19,0xe0,0x29,0xe7,0x75,1,0x95,8,0x81,2,0xc0,
	9,2,0xa1,1,0x85,2,5,9,0x19,1,0x29,5,0x75,1,0x95,5,0x81,2,0x75,3,0x95,1,0x81,3,
	0xa4,5,1,9,0x30,9,0x31,0x75,16,0x95,2,0x81,6,0xb4,
	0x85,1,0x75,8,0x95,1,0x81,3,0x85,2,5,1,9,0x38,0x75,8,0x95,1,0x81,6,0xc0};

/* Absolute axes: the descriptor of QEMU's usb-tablet has this structure. */
static const uint8_t tablet[] = {
	5,1,9,2,0xa1,1,9,1,0xa1,0,5,9,0x19,1,0x29,3,0x15,0,0x25,1,0x95,3,0x75,1,
	0x81,2,0x95,1,0x75,5,0x81,1,5,1,9,0x30,9,0x31,0x15,0,0x26,0xff,0x7f,
	0x75,16,0x95,2,0x81,2,9,0x38,0x15,0x81,0x25,0x7f,0x75,8,0x95,1,0x81,6,
	0xc0,0xc0};
#define T_APP	3	/* offsets in it: the application's usage */
#define T_MIN	39	/* the axes' limits, size and flags */
#define T_MAX	41
#define T_SIZE	44
#define T_FLAGS	48
static const uint8_t two[] = {	/* ID 1 a joystick, ID 2 a pointer with signed 12-bit axes */
	5,1,9,4,0xa1,1,0x85,1,0x15,0,0x26,0xff,3,0x75,16,0x95,2,9,0x30,9,0x31,0x81,2,
	5,9,0x19,1,0x29,3,0x75,1,0x95,3,0x81,2,0x95,5,0x81,1,0xc0,
	5,1,9,1,0xa1,1,0x85,2,0x16,0,0xf8,0x26,0xff,7,0x75,12,0x95,2,9,0x30,9,0x31,0x81,2,
	5,9,0x19,1,0x29,2,0x75,1,0x95,2,0x81,2,0x95,6,0x81,1,0xc0};

static unsigned position(const uint8_t *report, const hm_layout_t *l, unsigned axis)
{
	udi_ubit16_t v = 0xAAAA;	/* never a scaled value */

	return hm_get_abs(report, l, axis, 0x7FFF, &v) ? v : 0xAAAA;
}

static void absolute(void)
{
	static const uint8_t r[] = {5, 0x34, 0x12, 0xff, 0x7f, 0xff};
	static const uint8_t low[] = {2, 0x00, 0x08, 0x00, 0}, high[] = {2, 0xff, 0xf7, 0x7f, 3};
	uint8_t d[sizeof tablet], none[] = {0, 0, 0x80, 0, 0, 0};
	hm_layout_t l;
	unsigned i;

	assert(hm_parse_abs(tablet, sizeof tablet, 64, &l) && !l.id && l.bytes == 6);
	assert(l.x.bit == 8 && l.y.bit == 24 && l.wheel.bit == 40 && l.button[2].bit == 2);
	assert(position(r, &l, 0) == 0x1234 && position(r, &l, 1) == 0x7fff);
	assert(position(none, &l, 0) == 0xAAAA && position(none, &l, 1) == 0);
	assert(hm_get(r, &l.wheel, 1) == -1);
	assert(!hm_parse(tablet, sizeof tablet, 64, &l));	/* not a mouse */
	assert(!hm_parse_abs(boot, sizeof boot, 64, &l));	/* not a tablet */

	assert(hm_parse_abs(two, sizeof two, 64, &l) && l.id == 2 && l.bytes == 5);
	assert(l.x.bit == 8 && l.y.bit == 20 && l.button[1].bit == 33 && !l.button[2].size);
	/* X -2048 and Y 0, then both 2047 */
	assert(position(low, &l, 0) == 0 && position(low, &l, 1) == 2048 * 0x7fff / 4095);
	assert(position(high, &l, 0) == 0x7fff && position(high, &l, 1) == 0x7fff);

#define BAD(at, value) \
	(memcpy(d, tablet, sizeof d), d[at] = (value), !hm_parse_abs(d, sizeof d, 64, &l))
	assert(!BAD(T_APP, 1) && BAD(T_APP, 4) && BAD(T_APP, 5));	/* joystick, game pad */
	assert(BAD(T_APP + 2, 0));		/* no application */
	assert(!BAD(T_MIN, 0xff) && BAD(T_SIZE, 1) && BAD(T_SIZE, 17));
	assert(BAD(T_FLAGS, 1) && BAD(T_FLAGS, 0));	/* constant, array */
	assert(BAD(sizeof tablet - 1, 0xa0));		/* collections do not balance */
	memcpy(d, tablet, sizeof d);
	d[T_MAX] = d[T_MAX + 1] = 0;			/* an empty range */
	assert(!hm_parse_abs(d, sizeof d, 64, &l));
	d[T_MAX] = d[T_MAX + 1] = 0xff;			/* 65535, not -1 */
	assert(hm_parse_abs(d, sizeof d, 64, &l) && l.max[0] == 65535);
	assert(position(none, &l, 0) == 0x7fff / 2);
	assert(!hm_parse_abs(tablet, sizeof tablet, 5, &l));	/* too long a report */
	for (i = 0; i < sizeof tablet; i++)			/* cut short */
		assert(!hm_parse_abs(tablet, i, 64, &l));
}

static uint32_t seed = 0x2545F491;

static unsigned rnd(unsigned n)
{
	seed ^= seed << 13;
	seed ^= seed >> 17;
	seed ^= seed << 5;
	return seed % n;
}

/* What an accepted layout promises. Then decode a random report, and one that
 * is all ones, of exactly the length that the driver demands. */
static void check_layout(const hm_layout_t *l, int is_abs)
{
	const hm_field_t *f[3 + HM_BUTTONS] = {&l->x, &l->y, &l->wheel};
	uint8_t *report;
	unsigned i, k, v;
	udi_sbit32_t s;

	assert(l->bytes > 0 && l->bytes <= 64 && l->x.size && l->y.size);
	for (i = 0; i < HM_BUTTONS; i++)
		f[3 + i] = &l->button[i];
	report = malloc(l->bytes);
	assert(report);
	for (k = 0; k < 2; k++) {
		for (i = 0; i < l->bytes; i++)
			report[i] = k ? 0xff : (uint8_t)rnd(256);
		for (i = 0; i < 3 + HM_BUTTONS; i++) {
			if (!f[i]->size)
				continue;
			assert(f[i]->id == l->id && f[i]->bit >= (l->id ? 8 : 0));
			assert(f[i]->bit + f[i]->size <= 8 * l->bytes && f[i]->size <= 16);
			s = hm_get(report, f[i], i < 3);
			assert(s >= -0x8000 && s <= 0xffff);
		}
		for (i = 0; is_abs && i < 2; i++) {
			assert(l->min[i] < l->max[i]);
			v = position(report, l, i);
			assert(v <= 0x7fff || v == 0xAAAA);
		}
	}
	free(report);
}

static void fuzz(void)
{
	/* the first bytes of the items that the parser knows, and of some others */
	static const uint8_t item[] = {
		4,5,6,7,8,9,10,11,0x14,0x15,0x16,0x17,0x18,0x19,0x24,0x25,0x26,0x27,0x28,0x29,
		0x74,0x75,0x76,0x77,0x80,0x81,0x81,0x81,0x84,0x85,0x90,0x91,0x94,0x95,0x96,0x97,
		0xa0,0xa1,0xa1,0xa4,0xb0,0xb1,0xb4,0xc0,0xc0,0xc1,0xfe,0x44,0x55,0x65};
	static const struct { const uint8_t *d; unsigned n; } base[] = {
		{tablet, sizeof tablet}, {two, sizeof two}, {boot, sizeof boot}, {ids, sizeof ids}};
	unsigned long round, accepted[2] = {0, 0};
	uint8_t d[256], *exact;
	unsigned n, i, k, p;
	hm_layout_t l;

	for (round = 0; round < 400000; round++) {
		if (round % 8 == 0) {			/* random items or bytes */
			n = rnd(sizeof d) + 1;
			for (i = 0; i < n; i++)
				d[i] = rnd(4) ? item[rnd(sizeof item)] : (uint8_t)rnd(256);
		} else {				/* damage a good one */
			k = rnd(4);
			n = base[k].n;
			memcpy(d, base[k].d, n);
			for (i = rnd(6) + 1; i; i--) {
				p = rnd(n);
				switch (rnd(6)) {
				case 0: d[p] = (uint8_t)rnd(256); break;
				case 1: d[p] ^= (uint8_t)(1u << rnd(8)); break;
				case 2: d[p] = item[rnd(sizeof item)]; break;
				case 3:				/* insert */
					memmove(d + p + 1, d + p, n - p);
					d[p] = item[rnd(sizeof item)];
					n++;
					break;
				case 4:				/* delete */
					memmove(d + p, d + p + 1, n - p - 1);
					n -= n > 1;
					break;
				default: n = p + 1;		/* cut */
				}
			}
		}
		exact = malloc(n);
		assert(exact);
		memcpy(exact, d, n);
		for (k = 0; k < 2; k++)
			if (k ? hm_parse_abs(exact, n, 64, &l) : hm_parse(exact, n, 64, &l)) {
				check_layout(&l, k);
				accepted[k]++;
			}
		free(exact);
	}
	assert(accepted[0] > 10000 && accepted[1] > 10000);	/* not all refused */
	printf("PASS fuzzed report descriptors: %lu, accepted %lu as mice and %lu as tablets\n",
	       round, accepted[0], accepted[1]);
}

int main(void)
{
	hm_layout_t l;
	uint8_t d[80];
	const uint8_t r[] = {2, 5, 0x34, 0x12, 0xfe, 0xff, 0x80};
	unsigned i, j;

	assert(hm_parse(boot, sizeof boot, 64, &l) && !l.id && l.bytes == 4);
	assert(l.x.bit == 8 && l.y.bit == 16 && l.wheel.bit == 24 && l.button[2].bit == 2);
	assert(hm_parse(ids, sizeof ids, 64, &l) && l.id == 2 && l.bytes == 7);
	assert(hm_get(r, &l.x, 1) == 0x1234 && hm_get(r, &l.y, 1) == -2);
	assert(hm_get(r, &l.wheel, 1) == -128);
	assert(hm_get(r, &l.button[0], 0) == 1 && !hm_get(r, &l.button[1], 0) &&
	       hm_get(r, &l.button[2], 0) == 1);

	memcpy(d, boot, sizeof boot);	/* absolute axes: a tablet */
	d[49] = 2;
	assert(!hm_parse(d, sizeof boot, 64, &l));
	assert(!hm_parse(boot, sizeof boot, 3, &l));	/* too long a report */
	for (i = 0; i < 48; i++)			/* cut short */
		assert(!hm_parse(boot, i, 64, &l));
	for (i = 0; i < sizeof ids; i++)		/* any damaged byte */
		for (j = 0; j < 256; j++) {
			memcpy(d, ids, sizeof ids);
			d[i] = (uint8_t)j;
			if (hm_parse(d, sizeof ids, 64, &l))
				assert(l.bytes <= 64 && l.x.bit + l.x.size <= 8 * l.bytes &&
				       l.y.bit + l.y.size <= 8 * l.bytes &&
				       l.wheel.bit + l.wheel.size <= 8 * l.bytes);
		}
	puts("PASS mouse report descriptors: layouts, IDs, refusals, damage");
	absolute();
	puts("PASS tablet report descriptors: layouts, ranges, refusals");
	fuzz();
	return 0;
}
