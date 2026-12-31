/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usb.h"

int pc_usb_speed, pc_usb_gone;
uint8_t pc_usb_device[18], pc_usb_config[512];
unsigned pc_usb_config_size;

static const char *const names[] = { "ok", "stall", "timeout", "error", "gone" };
static int halted[256];

/* What the script has in store: failures of coming transfers, and IN data. */
static struct { int left, result; } failure[256];	/* by endpoint, 0: control */
#define ITEMS 64
static struct item { unsigned endpoint, size; int result; uint8_t *data; } items[ITEMS];
static unsigned n_items;
static struct { int space, write, left, result; uint32_t address; } bad;	/* one register */

static int result_of(const char *name)
{
	int i;

	for (i = 0; i < 4; i++)
		if (!strcmp(names[i], name))
			return i;
	pc_fatal("no such result: %s", name);
}

static int fails(unsigned endpoint)
{
	if (failure[endpoint].result && !failure[endpoint].left--) {
		int r = failure[endpoint].result;

		failure[endpoint].result = 0;
		return r;
	}
	return 0;
}

static int register_fails(const struct pc_usb_register *r, unsigned length, int write)
{
	int result = 0;

	if (bad.result && bad.space == r->space && bad.write == write && bad.address >= r->address &&
	    bad.address < r->address + length && !bad.left--) {
		result = bad.result;
		bad.result = 0;
		pc_log("%s %s %04x.%u ! %s", write ? "W" : "R", pc_space_name(r->space), r->address, length,
		       names[result]);
	}
	return result;
}

static const char *ending(int result)
{
	static char text[24];

	snprintf(text, sizeof text, result ? " ! %s" : "%s", result ? names[result] : "");
	return text;
}

/* The driver's own time limits, when they are new for the endpoint. */
static void limit(unsigned endpoint, unsigned ms)
{
	static unsigned known[256];		/* plus one */

	if (known[endpoint] != ms + 1)
		pc_log("TIMEOUT %02x %u", endpoint, ms);
	known[endpoint] = ms + 1;
}

int pc_usb_control(const uint8_t setup[8], uint8_t *data, unsigned timeout, unsigned *actual)
{
	unsigned length = setup[6] | setup[7] << 8;
	int in = setup[0] & 0x80, result;
	struct pc_usb_register r = { 0 };
	char what[64];

	*actual = 0;
	if (pc_usb_gone) {
		pc_log("C on a device that is gone");
		return PC_USB_GONE;
	}
	limit(0, timeout);
	result = fails(0);
	if (!result && pc_usb_decode(setup, data, &r)) {
		result = register_fails(&r, r.size ? r.size : length, !in);
		if (!result && r.size) {
			pc_write(r.space, r.address, r.value, r.size, r.enabled, r.quiet);
			return PC_USB_OK;
		}
		if (result)
			return result;
		if (in)
			pc_read(r.space, r.address, data, length, r.quiet);
		else
			pc_write(r.space, r.address, data, length, r.enabled, r.quiet);
		*actual = length;
		return PC_USB_OK;
	}
	snprintf(what, sizeof what, "C %02x %02x %04x %04x %u", setup[0], setup[1], setup[2] | setup[3] << 8,
		 setup[4] | setup[5] << 8, length);
	pc_log_bytes(what, data, in ? 0 : length, ending(result));
	if (!result && in) {
		memset(data, 0, length);
		*actual = length;
	}
	return result;
}

int pc_usb_out(unsigned endpoint, const uint8_t *data, unsigned size, unsigned timeout)
{
	int result = pc_usb_gone ? PC_USB_GONE : halted[endpoint] ? PC_USB_STALL : fails(endpoint);
	char what[16];

	limit(endpoint, timeout);
	if (result == PC_USB_STALL)
		halted[endpoint] = 1;
	snprintf(what, sizeof what, "OUT %02x", endpoint);
	pc_log_bytes(what, data, size, ending(result));
	if (!result && pc_usb_sent)
		pc_usb_sent(endpoint, data, size);
	return result;
}

static void drop(unsigned i)
{
	free(items[i].data);
	n_items--;
	memmove(&items[i], &items[i + 1], (n_items - i) * sizeof items[0]);
}

unsigned pc_usb_last_rate;

int pc_usb_in(unsigned endpoint, uint8_t *data, unsigned size, unsigned timeout, unsigned *actual, int *result)
{
	unsigned i;

	*actual = 0;
	*result = pc_usb_gone ? PC_USB_GONE : halted[endpoint] ? PC_USB_STALL : PC_USB_OK;
	if (*result)
		return 1;
	for (i = 0; i < n_items && items[i].endpoint != endpoint; i++)
		;
	if (i == n_items)
		return 0;
	limit(endpoint, timeout);
	if (items[i].size > size)
		pc_log("! %u bytes for an IN transfer of %u", items[i].size, size);
	*result = items[i].result;
	if (*result == PC_USB_STALL)
		halted[endpoint] = 1;
	if (!*result) {
		*actual = items[i].size < size ? items[i].size : size;
		memcpy(data, items[i].data, *actual);
		if (pc_usb_rate)
			pc_usb_last_rate = pc_usb_rate(data, *actual);
	}
	drop(i);
	return 1;
}

void pc_usb_clear_halt(unsigned endpoint)
{
	pc_log("CLEAR_HALT %02x", endpoint);
	halted[endpoint] = 0;
}

int pc_bus_operation(int n, char **word)
{
	unsigned endpoint, i;

	if (!strcmp(word[0], "speed") && n == 2) {
		pc_usb_speed = atoi(word[1]);
	} else if (!strcmp(word[0], "device") && n == 2) {
		if (pc_hex(word[1], pc_usb_device, sizeof pc_usb_device) != sizeof pc_usb_device)
			pc_fatal("a device descriptor has 18 bytes");
	} else if (!strcmp(word[0], "config") && n == 2) {
		pc_usb_config_size = pc_hex(word[1], pc_usb_config, sizeof pc_usb_config);
	} else if (!strcmp(word[0], "in") && n == 4) {		/* in 81 ok BYTES */
		if (n_items == ITEMS)
			pc_fatal("too much IN data");
		items[n_items].endpoint = (unsigned)strtoul(word[1], NULL, 16);
		items[n_items].result = result_of(word[2]);
		items[n_items].data = malloc(strlen(word[3]) / 2 + 1);
		items[n_items].size = pc_hex(word[3], items[n_items].data, (unsigned)strlen(word[3]) / 2);
		n_items++;
	} else if (!strcmp(word[0], "fail") && n == 4) {	/* fail 00 LEFT stall */
		endpoint = (unsigned)strtoul(word[1], NULL, 16) & 0xff;
		failure[endpoint].left = atoi(word[2]);
		failure[endpoint].result = result_of(word[3]);
	} else if (!strcmp(word[0], "failreg") && n == 6) {	/* failreg PLA e813 r|w LEFT stall */
		bad.space = pc_space(word[1]);
		bad.address = (uint32_t)strtoul(word[2], NULL, 16);
		bad.write = word[3][0] == 'w';
		bad.left = atoi(word[4]);
		bad.result = result_of(word[5]);
	} else if (!strcmp(word[0], "taken") && n == 1) {	/* nothing may be left over */
		while (n_items) {
			pc_log("! nobody took IN data on %02x", items[0].endpoint);
			drop(0);
		}
		for (i = 0; i < 256; i++)
			if (failure[i].result) {
				pc_log("! no transfer came to fail on %02x", i);
				failure[i].result = 0;
			}
		if (bad.result)
			pc_log("! no access came to fail at %04x", bad.address);
		bad.result = 0;
	} else {
		return 0;
	}
	return 1;
}
