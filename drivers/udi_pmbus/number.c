/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pmbus/number.c -- the number formats of PMBus, for h->sensor, in
 * integers. Everything but fan speeds becomes thousandths.
 */

#include "pmbus.h"

#define LARGEST		0x7FFFFFFFL

/* a * b / div, through a product of 64 bits */
static udi_ubit32_t
ratio(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t div)
{
	udi_ubit32_t al = a & 0xFFFF, ah = a >> 16, bl = b & 0xFFFF, bh = b >> 16;
	udi_ubit32_t low = al * bl;
	udi_ubit32_t mid = ah * bl + (low >> 16);
	udi_ubit32_t mid2 = al * bh + (mid & 0xFFFF);
	udi_ubit32_t high = ah * bh + (mid >> 16) + (mid2 >> 16);
	udi_ubit32_t quotient = 0, top;
	unsigned i;

	low = (mid2 << 16) | (low & 0xFFFF);
	low += div / 2;
	if (low < div / 2)
		high++;
	if (high >= div)
		return 0xFFFFFFFFUL;
	for (i = 0; i < 32; i++) {
		top = high >> 31;
		high = high << 1 | low >> 31;
		low <<= 1;
		quotient <<= 1;
		if (top != 0 || high >= div) {
			high -= div;
			quotient |= 1;
		}
	}
	return quotient;
}

udi_sbit32_t
pmbus_ratio(udi_sbit32_t n, udi_ubit32_t mul, udi_ubit32_t div)
{
	udi_ubit32_t size = n < 0 ? 0 - (udi_ubit32_t)n : (udi_ubit32_t)n;

	size = ratio(size, mul, div);
	if (size > (udi_ubit32_t)LARGEST)
		size = (udi_ubit32_t)LARGEST;
	return n < 0 ? -(udi_sbit32_t)size : (udi_sbit32_t)size;
}

static udi_ubit32_t
power_of_10(int n)
{
	udi_ubit32_t p = 1;

	while (n-- > 0)
		p *= 10;
	return p;
}

/* A shunt of n microohms makes m n / 1000 times as large. m * n fits, as
 * pmbus.c limits n. */
static udi_ubit32_t
slope(const pmbus_t *h, const pmbus_format_t *f)
{
	return f->shunt ? f->m * h->shunt : f->m;
}

static udi_ubit32_t
unit(const pmbus_t *h, const pmbus_format_t *f)
{
	/* A fan's speed is in whole revolutions. */
	return (h->sensor->quantity == HWMON_FAN ? 1UL : 1000UL) *
	       (f->shunt ? 1000UL : 1UL);
}

udi_sbit32_t
pmbus_decode(const pmbus_t *h, unsigned raw)
{
	const pmbus_format_t *f = &h->sensor->format[h->variant];
	udi_sbit32_t y = (udi_sbit32_t)raw;

	if (f->is_signed && raw >= 0x8000)
		y -= 0x10000L;
	if (f->m == 0) {
		if (h->exponent < 0)
			return pmbus_ratio(y, 1000, 1UL << -h->exponent);
		return pmbus_ratio(y, 1000UL << h->exponent, 1);
	}
	if (f->R > 0)
		return pmbus_ratio(y, unit(h, f), slope(h, f) * power_of_10(f->R));
	/* 16 bits times 1000 at most */
	y = y * (udi_sbit32_t)power_of_10(-f->R) - (udi_sbit32_t)f->b;
	return pmbus_ratio(y, unit(h, f), slope(h, f));
}

udi_sbit32_t
pmbus_encode(const pmbus_t *h, udi_sbit32_t value)
{
	const pmbus_format_t *f = &h->sensor->format[h->variant];
	udi_sbit32_t y;

	if (f->m == 0) {
		if (h->exponent < 0)
			return pmbus_ratio(value, 1UL << -h->exponent, 1000);
		return pmbus_ratio(value, 1, 1000UL << h->exponent);
	}
	if (f->R > 0)
		return pmbus_ratio(value, slope(h, f) * power_of_10(f->R), unit(h, f));
	y = pmbus_ratio(value, slope(h, f), unit(h, f));
	/* Far beyond what fits in 16 bits it does not matter how far. */
	if (y < LARGEST - (udi_sbit32_t)f->b)
		y += (udi_sbit32_t)f->b;
	return pmbus_ratio(y, 1, power_of_10(-f->R));
}
