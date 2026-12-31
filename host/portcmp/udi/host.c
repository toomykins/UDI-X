/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The qtest host (../../qtest) with the scripted device instead of QEMU: this
 * file replaces its qemu.c. The run's directory holds the file "script" and gets
 * "log". Register accesses of a PCI driver would arrive in qt_bus_access.
 */
#include <stdio.h>
#include <string.h>
#include "qtest.h"
#include "device.h"
#include "../../qtest/osdep/host.h"

uint64_t qt_now(void) { return pc_clock; }

void qt_clock_step(uint64_t ns)
{
	pc_clock += ns;
	mk_ticks = (unsigned long)(pc_clock / 1000000);
}

void qt_qemu_start(void)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "w");	/* main.c reads it */

	if (!f)
		qt_fatal("cannot write in %s", qt_path(""));
	fclose(f);
	pc_open(qt_path("script"), qt_path("log"));
}

void qt_qemu_stop(void) { }
void qt_qemu_finish(void) { }

static void none(const char *what) __attribute__((noreturn));
static void none(const char *what) { qt_fatal("portcmp has no %s yet", what); }
void qt_bus_access(uint64_t address, bool port, uint8_t *bytes, unsigned width, bool write)
{
	(void)address, (void)port, (void)bytes, (void)width, (void)write;
	none("registers on a bus");
}
uint64_t qt_read(uint64_t address, unsigned width, enum qt_order order)
{
	(void)address, (void)width, (void)order;
	none("registers on a bus");
}
void qt_write(uint64_t address, unsigned width, enum qt_order order, uint64_t value)
{
	(void)address, (void)width, (void)order, (void)value;
	none("registers on a bus");
}
uint32_t qt_in(unsigned port, unsigned width) { (void)port, (void)width; none("ports"); }
void qt_out(unsigned port, unsigned width, uint32_t value) { (void)port, (void)width, (void)value; none("ports"); }
void *qt_ram(uint64_t address, size_t size) { (void)address, (void)size; none("DMA memory"); }
bool qt_line_edge(unsigned line) { (void)line; return false; }
bool qt_line_level(unsigned line) { (void)line; return false; }
void qt_line_check(unsigned line, const char *user) { (void)line, (void)user; }
