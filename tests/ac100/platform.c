/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#define _POSIX_C_SOURCE 200809L
#include <time.h>
#include "fixture.h"

static udi_ubit32_t (*read_reg)(unsigned);
static void (*write_reg)(unsigned, udi_ubit32_t);
static unsigned char ram[0x100000];
static udi_pio_trans_t *program;
static unsigned count;

void udi_pio_map(udi_pio_map_call_t *done, udi_cb_t *cb, udi_ubit32_t set,
                 udi_ubit32_t offset, udi_ubit32_t length, udi_pio_trans_t *list,
                 udi_ubit16_t n, udi_ubit16_t attr, udi_ubit32_t pace, udi_index_t domain)
{
	assert(!program && !set && !offset && !pace && !domain);
	assert(attr == (UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN));
	assert(length == (read_reg ? 256 : sizeof ram));
	program = list;
	count = n;
	done(cb, &program);
}

void udi_pio_unmap(udi_pio_handle_t map)
{
	assert(program && map == &program);
	program = NULL;
}

/* Execute only the linear transfers used by these four drivers. Reject
 * unsupported instructions and accesses outside the modeled registers. */
void udi_pio_trans(udi_pio_trans_call_t *done, udi_cb_t *cb, udi_pio_handle_t map,
                   udi_index_t label, udi_buf_t *buf, void *memory)
{
	udi_ubit32_t r[8] = {0};
	udi_ubit8_t *scratch = cb->scratch, *mem = memory;
	unsigned size = scratch ? scratch_capacity(cb) : 0;
	assert(program && map == &program && !buf);
	for (unsigned i = 0; i < count; ++i) {
		unsigned op = program[i].pio_op, arg = program[i].operand;
		unsigned k = op & 7, width = program[i].tran_size;
		if (op == UDI_PIO_LABEL) {
			if (arg == label)
				label = 0;
			continue;
		}
		if (label)
			continue;
		if (op == UDI_PIO_END_IMM) {
			done(cb, NULL, UDI_OK, arg);
			return;
		}
		if (op == UDI_PIO_DELAY) {
			assert(arg == 10);
			continue;
		}
		if (op == UDI_PIO_REP_IN_IND) {
			assert(width == UDI_PIO_1BYTE && mem && !read_reg);
			assert(arg == UDI_PIO_REP_ARGS(UDI_PIO_MEM, 1, 1, 0, 1, 2));
			assert(r[0] <= sizeof ram && r[2] <= sizeof ram - r[0]);
			assert(r[1] >= 12 && r[1] <= 4108 && r[2] <= 4108 - r[1]);
			memcpy(mem + r[1], ram + r[0], r[2]);
			continue;
		}
		if (op == UDI_PIO_LOAD_IMM + k) {
			assert(width == UDI_PIO_2BYTE);
			r[k] = arg;
			continue;
		}
		assert(width == UDI_PIO_4BYTE);
		switch (op - k) {
		case UDI_PIO_LOAD + UDI_PIO_MEM:
			assert(mem && arg < 8 && r[k] <= 8);
			r[arg] = UDI_ATTR32_GET(mem + r[k]);
			break;
		case UDI_PIO_LOAD + UDI_PIO_SCRATCH:
			assert(arg < 8 && size >= 4 && r[k] <= size - 4);
			r[arg] = UDI_ATTR32_GET(scratch + r[k]);
			break;
		case UDI_PIO_STORE + UDI_PIO_SCRATCH:
			assert(arg < 8 && size >= 4 && r[k] <= size - 4);
			UDI_ATTR32_SET(scratch + r[k], r[arg]);
			break;
		case UDI_PIO_IN_IND:
			assert(arg < 8 && read_reg);
			r[k] = read_reg(r[arg]);
			break;
		case UDI_PIO_OUT_IND:
			assert(arg < 8 && write_reg);
			write_reg(r[arg], r[k]);
			break;
		case UDI_PIO_IN:
			assert(read_reg);
			r[k] = read_reg(arg);
			break;
		case UDI_PIO_OUT:
			assert(write_reg);
			write_reg(arg, r[k]);
			break;
		default:
			abort();
		}
	}
	abort();
}

static unsigned seconds, millis, latched;
static udi_ubit32_t clock_read(unsigned reg)
{
	if (!latched) {
		assert(reg == 0x10);
		latched = 1;
		return millis;
	}
	assert(reg == 0x0c);
	latched = 0;
	return seconds;
}

void udi_x_mono_now(udi_x_mono_t *t) { t->sec = 1; t->nsec = 0; }
void udi_x_rtc_bind_ack(udi_x_rtc_bind_cb_t *cb, udi_status_t st)
{
	assert(cb->resolution_ms == 1 && cb->max_req == 1);
	reply(st);
}
void udi_x_rtc_time_ack(udi_x_rtc_time_cb_t *cb, udi_status_t st)
{
	assert(cb && !latched);
	reply(st);
}
void udi_x_rtc_unbind_ack(udi_x_rtc_bind_cb_t *cb) { assert(cb); reply(UDI_OK); }

static void test_clock(void)
{
	static const unsigned edges[] = {0, 951782400, 0x7fffffff, 0x80000000, 0xffffffff};
	udi_x_rtc_provider_ops_t *ops =
	    (udi_x_rtc_provider_ops_t *)rtc_init.ops_init_list[1].ops_vector;
	udi_x_rtc_bind_cb_t bind = {0};
	udi_x_rtc_time_cb_t req = {0};
	read_reg = clock_read;
	write_reg = NULL;
	start(&rtc_init, 0x7000e000, 16, UDI_STAT_CANNOT_BIND);
	start(&rtc_init, 0x7000e000, 256, UDI_OK);
	UDI_GCB(&bind)->context = UDI_GCB(&req)->context = region;
	bind.meta_version = UDI_X_RTC_VERSION;
	ops->bind_req_op(&bind);
	expect_reply(UDI_OK);
	req.op = UDI_X_RTC_GET_TIME;
	for (unsigned i = 0; i < 2048; ++i) {
		struct tm t;
		seconds = i < sizeof edges / sizeof *edges ? edges[i] : i * 2654435761u;
		millis = i % 1000;
		time_t raw = seconds;
		assert(gmtime_r(&raw, &t));
		ops->time_req_op(&req);
		expect_reply(UDI_OK);
		assert(req.time.year == 1900 + t.tm_year && req.time.month == 1 + t.tm_mon);
		assert(req.time.day == t.tm_mday && req.time.wday == t.tm_wday);
		assert(req.time.hour == t.tm_hour && req.time.min == t.tm_min);
		assert(req.time.sec == t.tm_sec && req.time.msec == millis);
	}
	millis = 1000;
	ops->time_req_op(&req);
	expect_reply(UDI_STAT_HW_PROBLEM);
	req.op = UDI_X_RTC_SET_TIME;
	ops->time_req_op(&req);
	expect_reply(UDI_STAT_NOT_SUPPORTED);
	ops->unbind_req_op(&bind);
	expect_reply(UDI_OK);
	stop(UDI_OK);
	puts("PASS Tegra RTC latch, 2048 UTC samples and invalid requests");
}

static unsigned pwm, mismatch;
static udi_ubit32_t pwm_read(unsigned reg)
{
	assert(!reg);
	return pwm ^ mismatch;
}
static void pwm_write(unsigned reg, udi_ubit32_t value)
{
	assert(!reg);
	pwm = value;
}

static void test_backlight(void)
{
	static const unsigned duty[] = {
		0, 16, 32, 48, 64, 80, 96, 112, 129, 145, 161, 177, 193, 209, 225, 241, 256
	};
	const unsigned inherited = 0x8065081d;
	unsigned char level;
	read_reg = pwm_read;
	write_reg = pwm_write;
	pwm = 0;
	start(&pwm_init, 0x7000a000, 256, UDI_STAT_CANNOT_BIND);
	pwm = inherited;
	start(&pwm_init, 0x7000a000, 256, UDI_OK);
	gio_open();
	xfer(UDI_GIO_OP_READ, 0, &level, 1, UDI_OK);
	assert(level == 6);
	for (level = 0; level <= 16; ++level) {
		xfer(UDI_GIO_OP_WRITE, 0, &level, 1, UDI_OK);
		assert(pwm == (0x8000081d | (duty[level] << 16)));
	}
	xfer(UDI_GIO_OP_WRITE, 0, &level, 1, UDI_STAT_NOT_UNDERSTOOD);
	level = 4;
	mismatch = 1;
	xfer(UDI_GIO_OP_WRITE, 0, &level, 1, UDI_STAT_HW_PROBLEM);
	mismatch = 0;
	xfer(UDI_GIO_OP_WRITE, 0, &level, 1, UDI_STAT_INVALID_STATE);
	gio_close();
	stop(UDI_OK);
	assert(pwm == inherited);
	puts("PASS Tegra PWM levels, readback failure and restore on unbind");
}

static void test_log(void)
{
	unsigned char data[12];
	const unsigned capacity = 29092;
	read_reg = NULL;
	write_reg = NULL;
	start(&ramoops_init, 0x0f000000, sizeof ram, UDI_OK);
	gio_open();
	UDI_ATTR32_SET(ram, 0x43474244);
	UDI_ATTR32_SET(ram + 4, 2);
	UDI_ATTR32_SET(ram + 8, capacity);
	memcpy(ram + 12, "AB", 2);
	memcpy(ram + 12 + capacity - 2, "YZ", 2);
	xfer(UDI_GIO_OP_READ, 0, data, 12, UDI_OK);
	assert(!memcmp(data, ram, 12));
	xfer(UDI_GIO_OP_READ, 12 + capacity - 4, data, 4, UDI_OK);
	assert(!memcmp(data, "YZAB", 4));
	xfer(UDI_GIO_OP_WRITE, 12, data, 1, UDI_STAT_NOT_SUPPORTED);
	xfer(UDI_GIO_OP_READ, 12 + capacity - 3, data, 4, UDI_STAT_NOT_UNDERSTOOD);
	UDI_ATTR32_SET(ram + 8, capacity + 1);
	xfer(UDI_GIO_OP_READ, 0, data, 12, UDI_STAT_HW_PROBLEM);
	ram[0] = 0;
	UDI_ATTR32_SET(ram + 8, 2);
	xfer(UDI_GIO_OP_READ, 0, data, 12, UDI_STAT_HW_PROBLEM);
	gio_close();
	stop(UDI_OK);
	puts("PASS ramoops ring wrap, read-only policy and corrupt headers");
}

/* Tegra I2C1 in packet mode, with an ALC5632 at 0x1e. */
static unsigned config, status, regnum, words, packet[4], ready, nack;
static udi_ubit32_t codec_read(unsigned reg)
{
	switch (reg) {
	case 0: return config;
	case 0x64: return 0; /* interrupts masked */
	case 0x68: return status;
	case 0x60: return 0x80 | ready; /* TX slots and RX count */
	case 0x54:
		assert(ready);
		ready = 0;
		if (regnum == 0x7c) return 0xec10;
		if (regnum == 0x7e) return 0x015c;
		return regnum;
	default: abort();
	}
}

static void codec_write(unsigned reg, udi_ubit32_t v)
{
	if (reg == 0) {
		assert(v == 0x2c00);
		config = v;
	} else if (reg == 0x68) {
		assert(v == 0xfc || v == 0x80);
		status &= ~v;
	} else {
		assert(reg == 0x50 && words < 4 && !status);
		packet[words++] = v;
		if (words < 3) return;
		assert(packet[0] == 0x10010);
		if (packet[2] == 0x3003c) {
			assert(packet[1] == 0);
			if (words == 3) return;
			regnum = packet[3];
		} else {
			assert(packet[2] == 0xa003c && packet[1] == 1);
			ready = 1;
		}
		words = 0;
		status = nack ? 8 : 0x80;
	}
}

static void test_codec(void)
{
	static const unsigned char expected[] = {
		0x10,0xec,0x5c,1, 2,0,4,0, 0x34,0,0x3a,0, 0x3c,0,0x3e,0
	};
	unsigned char data[sizeof expected];
	read_reg = codec_read;
	write_reg = codec_write;
	start(&normal_init, 0x7000c000, 256, UDI_OK);
	gio_open();
	xfer(UDI_GIO_OP_READ, 0, data, sizeof data, UDI_OK);
	assert(!memcmp(data, expected, sizeof data));
	nack = 1;
	xfer(UDI_GIO_OP_READ, 0, data, sizeof data, UDI_STAT_HW_PROBLEM);
	xfer(UDI_GIO_OP_READ, 0, data, sizeof data, UDI_STAT_INVALID_STATE);
	gio_close();
	stop(UDI_OK);
	puts("PASS Tegra I2C codec ID, packet data and fault handling");
}

void test_platform(void)
{
	test_clock();
	test_backlight();
	test_log();
	test_codec();
	assert(!program);
}
