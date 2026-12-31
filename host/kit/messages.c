/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the kit prints, and how it stops. Also the odds and ends that the environment
 * wants from its host, and the four functions that compilers call on their own. */
#include "kit.h"

/* ---- numbers of 64 bits, which udi_snprintf does not know ---- */

static char *
next_text(void)
{
	static char text[4][24];
	static unsigned turn;

	return text[turn++ % 4];
}

const char *
kit_number(uint64_t value)
{
	char *p = next_text() + 23;
	uint32_t digit;

	*p = 0;
	do {
		value = kit_divide(value, 10, &digit);
		*--p = (char)('0' + digit);
	} while (value != 0);
	return p;
}

const char *
kit_address(uint64_t value)
{
	char *p = next_text() + 23;

	*p = 0;
	do {
		*--p = "0123456789abcdef"[value & 15];
		value >>= 4;
	} while (value != 0);
	*--p = 'x';
	*--p = '0';
	return p;
}

/* ---- printing ---- */

static void
print(const char *format, va_list arguments)
{
	char line[400];
	udi_size_t n = udi_vsnprintf(line, sizeof line, format, arguments);

	host_write(line, n < sizeof line ? n : sizeof line - 1);
}

void
kit_print(const char *format, ...)
{
	va_list arguments;

	va_start(arguments, format);
	print(format, arguments);
	va_end(arguments);
}

/* This may run with the kit's variables in any state: see kit_check_variables(). */
void
kit_stop(const char *format, ...)
{
	va_list arguments;

	kit_print("\n" KIT_SAYS "STOP: ");
	va_start(arguments, format);
	print(format, arguments);
	va_end(arguments);
	kit_print("\n");
	host_stop();
	/* host_stop() must not return. If it does, nothing may go on all the same. */
	for (;;)
		cpu_pause();
}

int
osdep_printf(const char *format, ...)
{
	va_list arguments;

	va_start(arguments, format);
	print(format, arguments);
	va_end(arguments);
	return 0;
}

void osdep_write(const char *text, udi_size_t size) { host_write(text, size); }

udi_boolean_t
osdep_log(const char *text, udi_size_t size)
{
	kit_print("udi log: ");
	host_write(text, size);
	kit_print("\n");
	return 0;				/* the log call is done */
}

void
osdep_assert_fail(const char *what, const char *file, int line)
{
	const char *name = file, *busy = kit_binding();

	for (; *file; file++)
		if (*file == '/')
			name = file + 1;
	kit_stop("this must always be true, and is not: %s (%s, line %u%s%s).\n"
		 "  Memory that something else has written to can be the reason, or a fault in UDI-X.",
		 what, name, (udi_ubit32_t)line, busy ? ", while starting " : "", busy ? busy : "");
}

/* ---- odds and ends ---- */

void
__udi_assert(const char *what, const char *file, int line)
{
	osdep_assert_fail(what, file, line);
}

void
_udi_get_limits_t(udi_limits_t *l)
{
	l->max_legal_alloc = 128 * 1024;
	l->max_safe_alloc = UDI_MIN_ALLOC_LIMIT;
	l->max_trace_log_formatted_len = _OSDEP_TRLOG_LIMIT;
	l->max_instance_attr_len = UDI_MIN_INSTANCE_ATTR_LIMIT;
	l->min_curtime_res = 1000000000UL / _OSDEP_CLK_TCK;
	l->min_timer_res = l->min_curtime_res;
}

udi_ubit32_t
udi_strtou32(const char *s, char **end, int base)
{
	udi_ubit32_t v = 0;
	int digit;

	while (*s == ' ' || *s == '\t')
		s++;
	if ((base == 0 || base == 16) && s[0] == '0' && (s[1] | 0x20) == 'x') {
		s += 2;
		base = 16;
	} else if (base == 0) {
		base = s[0] == '0' ? 8 : 10;
	}
	for (;; s++) {
		if (*s >= '0' && *s <= '9')
			digit = *s - '0';
		else if ((*s | 0x20) >= 'a' && (*s | 0x20) <= 'z')
			digit = (*s | 0x20) - 'a' + 10;
		else
			break;
		if (digit >= base)
			break;
		v = v * (udi_ubit32_t)base + (udi_ubit32_t)digit;
	}
	if (end != NULL)
		*end = (char *)s;
	return v;
}

/* Compilers call these for structures, whatever the flags say. build.py keeps the names
 * inside the object, so a kernel may have its own. */
void *
memset(void *to, int byte, size_t size)
{
	unsigned char *p = to;

	while (size--)
		*p++ = (unsigned char)byte;
	return to;
}

void *
memcpy(void *to, const void *from, size_t size)
{
	unsigned char *p = to;
	const unsigned char *q = from;

	while (size--)
		*p++ = *q++;
	return to;
}

void *
memmove(void *to, const void *from, size_t size)
{
	unsigned char *p = to;
	const unsigned char *q = from;

	if (p <= q)
		return memcpy(to, from, size);
	while (size--)
		p[size] = q[size];
	return to;
}

int
memcmp(const void *a, const void *b, size_t size)
{
	const unsigned char *p = a, *q = b;

	for (; size--; p++, q++)
		if (*p != *q)
			return *p < *q ? -1 : 1;
	return 0;
}
