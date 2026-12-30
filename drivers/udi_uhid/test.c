/* SPDX-License-Identifier: BSD-2-Clause */
/* hidmouse.h alone: layouts, refusals and damaged descriptors. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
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
	return 0;
}
