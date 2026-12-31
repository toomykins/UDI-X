/* SPDX-License-Identifier: BSD-3-Clause */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gpio.h"

static struct tg_controller controller;
static struct tg_line lines[4];
static udi_cb_t work[4];
static udi_ubit8_t scratch[4][TG_SCRATCH];
static udi_pio_trans_t *program;
static unsigned size, maps, count, value, fail_write, writes, logreg[3];
static unsigned char regs[0x400], before[0x400];
static udi_status_t status;

static void done(struct tg_line *l, udi_status_t st, unsigned v)
{
	assert(l >= lines && l < lines + 4);
	++count;
	status = st;
	value = v;
}

void udi_pio_map(udi_pio_map_call_t *fn, udi_cb_t *cb, udi_ubit32_t set,
                 udi_ubit32_t off, udi_ubit32_t len, udi_pio_trans_t *p,
                 udi_ubit16_t n, udi_ubit16_t flags, udi_ubit32_t pace,
                 udi_index_t domain)
{
	assert(!set && !off && len == 4096 && !pace && !domain);
	assert(flags == (UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN));
	program = p;
	size = n;
	maps++;
	fn(cb, (udi_pio_handle_t)cb);
}

void udi_pio_unmap(udi_pio_handle_t h)
{
	assert(h && maps);
	maps--;
}

void udi_pio_trans(udi_pio_trans_call_t *fn, udi_cb_t *cb, udi_pio_handle_t h,
                   udi_index_t start, udi_buf_t *buf, void *mem)
{
	unsigned i, r[3] = {0,0,0}, pending = 0;
	udi_ubit8_t *s = cb->scratch;
	assert(h == (udi_pio_handle_t)cb && !buf && !mem);
	for (i = 0; i < size; ++i)
		if (program[i].pio_op == UDI_PIO_LABEL && program[i].operand == start)
			break;
	for (++i; i < size; ++i) {
		unsigned op = program[i].pio_op, v = program[i].operand;
		unsigned addr, mask;
		switch (op) {
		case UDI_PIO_LABEL: break;
		case UDI_PIO_LOAD_IMM: r[0] = v; break;
		case UDI_PIO_LOAD + UDI_PIO_SCRATCH:
			assert(r[0] <= 8 && v < 3 && program[i].tran_size == UDI_PIO_4BYTE);
			r[v] = UDI_ATTR32_GET(s + r[0]);
			break;
		case UDI_PIO_OUT_IND + UDI_PIO_R2:
			assert(v == 1 && program[i].tran_size == UDI_PIO_4BYTE);
			assert(r[1] >= 0x800 && r[1] < 0xc00 && !(r[1] % 4));
			addr = r[1] - 0x800;
			mask = r[2] >> 8;
			assert(mask && mask <= 128 && !(mask & (mask - 1)));
			assert(!(r[2] & 255 & ~mask));
			assert(!pending);
			pending = addr + 1;
			logreg[writes++ % 3] = addr;
			if (!fail_write)
				regs[addr] = (regs[addr] & ~mask) | (r[2] & mask);
			break;
		case UDI_PIO_IN_IND + UDI_PIO_R2:
			assert(v == 1 && program[i].tran_size == UDI_PIO_4BYTE);
			assert(r[1] < sizeof regs && !(r[1] % 4));
			assert(!pending || pending == r[1] + 1);
			pending = 0;
			r[2] = regs[r[1]];
			break;
		case UDI_PIO_END:
			assert(!pending && v == 2);
			fn(cb, NULL, UDI_OK, r[2]);
			return;
		default: assert(0);
		}
	}
	assert(0);
}

#define CLAIM(i,p,o,l,v) tg_acquire(&controller, &lines[i], &work[i], p, o, l, v, done)
#define OK(call) do { unsigned n = count; assert((call) == UDI_OK); \
	assert(count == n + 1 && status == UDI_OK); } while (0)

int main(void)
{
	unsigned i, j;
	for (i = 0; i < 4; ++i)
		work[i].scratch = scratch[i];
	assert(CLAIM(0,224,1,0,0) == UDI_STAT_NOT_UNDERSTOOD && !maps);
	/* PV2 NVEC, PV1 power, PV5 CD and PH1 WP share a controller. */
	OK(CLAIM(0,170,1,0,1));
	assert(logreg[0] == 0x2a4 && logreg[1] == 0x294 && logreg[2] == 0x284);
	assert(regs[0x2a4] == 4 && regs[0x294] == 4 && regs[0x284] == 4);
	assert(CLAIM(1,170,0,0,0) == UDI_STAT_BUSY);
	OK(CLAIM(1,169,1,0,1));
	OK(CLAIM(2,173,0,1,0));
	OK(CLAIM(3,57,0,0,0));
	OK(tg_set(&lines[0], 0, done));
	assert(regs[0x2a4] == 2 && regs[0x294] == 6 && regs[0x284] == 38);
	OK(tg_get(&lines[2], done)); assert(value == 1);
	regs[0x2b4] = 32;
	OK(tg_get(&lines[2], done)); assert(value == 0);
	regs[0xbc] = 2;
	OK(tg_get(&lines[3], done)); assert(value == 1);
	assert(tg_set(&lines[2], 1, done) == UDI_STAT_INVALID_STATE);
	assert(tg_set(&lines[0], 2, done) == UDI_STAT_NOT_UNDERSTOOD);
	OK(tg_set(&lines[0], 1, done));
	assert(regs[0x2a4] == 6);
	for (i = 0; i < 4; ++i)
		OK(tg_release(&lines[i], done));
	assert(!maps && !regs[0x284] && !regs[0x294] && !regs[0x2a4]);
	fail_write = 1;
	assert(CLAIM(0,170,1,0,1) == UDI_OK && status == UDI_STAT_HW_PROBLEM);
	assert(tg_claimed(&lines[0]));
	assert(CLAIM(1,170,0,0,0) == UDI_STAT_BUSY);
	fail_write = 0;
	OK(tg_release(&lines[0], done));
	assert(!tg_claimed(&lines[0]));
	for (i = 0; i < TG_PINS; ++i) {
		for (j = 0; j < 8; ++j) {
			unsigned port = i / 32 * 128 + (i / 8 % 4) * 4;
			memset(regs, 0x5a, sizeof regs);
			regs[port] = j & 1 ? 255 : 0;
			regs[port + 16] = j & 2 ? 255 : 0;
			regs[port + 32] = j & 4 ? 255 : 0;
			memcpy(before, regs, sizeof regs);
			OK(CLAIM(0,i,1,1,0));
			OK(tg_get(&lines[0], done)); assert(!value);
			OK(tg_set(&lines[0], 1, done));
			OK(tg_get(&lines[0], done)); assert(value == 1);
			OK(tg_release(&lines[0], done));
			assert(!maps && !memcmp(before, regs, sizeof regs));
		}
	}
	puts("Tegra20 GPIO: shared lines, polarity, fault recovery and 1792 restore cases passed");
	return 0;
}
