/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_fwcfg with a device that is late or fails, as late.c makes it look. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "fwcfg_gio.h"
#include "fault.h"

#define MS		5000UL
#define PATTERN		"opt/org.udi-x/pattern"
#define PATTERN_SEED	11
#define PATTERN_SIZE	20000U
#define LEN		9000U		/* three blocks of the driver */
#define REQUESTS	4

extern udi_init_t fwcfg_late_init_info;	/* the other udi_fwcfg has it without "late" */
static mk_u8 buf[REQUESTS][LEN];
static int items, vmci, genid;		/* giomap units */
static mk_u32 key;			/* of the pattern file */

static unsigned long
where(mk_u32 off)
{
	return (unsigned long)key << 32 | off;
}

/* The key of a file, 0 if there is none */
static unsigned
lookup(const char *name, mk_u32 *k)
{
	mk_u8 e[FWCFG_ENTRY_SIZE];
	unsigned st;

	memset(e, 0, sizeof e);
	udi_strcpy((char *)e, name);
	st = mk_gio(items, FWCFG_OP_LOOKUP, 0, e, sizeof e, MS);
	*k = e[FWCFG_ENTRY_KEY] | (mk_u32)e[FWCFG_ENTRY_KEY + 1] << 8 |
	     (mk_u32)e[FWCFG_ENTRY_KEY + 2] << 16 | (mk_u32)e[FWCFG_ENTRY_KEY + 3] << 24;
	return st;
}

/* The operations differ in the direction, so each unit accepts only one. */
static void
find_units(void)
{
	mk_u8 b[FWCFG_ENTRY_SIZE];
	int u;

	items = vmci = genid = -1;
	for (u = 0; u < mk_gio_units(); u++) {
		memset(b, 'x', sizeof b);
		b[1] = 0;
		if (mk_gio(u, FWCFG_OP_LOOKUP, 0, b, FWCFG_ENTRY_SIZE, MS) == UDI_OK)
			items = u;
		else if (mk_gio(u, VMGENID_OP_GET, 0, b, VMGENID_SIZE, MS) == UDI_OK)
			genid = u;
		else if (mk_gio(u, VMCOREINFO_OP_SET, 0, 0, 0, MS) == UDI_OK)
			vmci = u;
	}
}

static int
is_pattern(const mk_u8 *p, mk_u32 off)
{
	mk_u32 i;

	for (i = 0; i < LEN; i++)
		if (p[i] != mk_pattern(PATTERN_SEED, off + i))
			return mk_fail("fwcfg fault: byte %u is %02x", off + i, p[i]);
	return 1;
}

static int
reads(mk_u32 off)
{
	unsigned st;

	memset(buf[0], 0xEE, LEN);
	st = mk_gio(items, UDI_GIO_OP_READ, where(off), buf[0], LEN, MS);
	return st == UDI_OK ? is_pattern(buf[0], off) :
			      mk_fail("fwcfg fault: a read has status %x", st);
}

static unsigned
set_note(void)
{
	static const mk_u32 header[3] = { 6, 1000, 1 };

	memset(buf[1], 0, 1020);
	memcpy(buf[1], header, sizeof header);
	memcpy(buf[1] + sizeof header, "UDI-X", 6);
	return mk_gio(vmci, VMCOREINFO_OP_SET, 0, buf[1], 1020, MS);
}

static void
unload(void)
{
	_udi_MA_destroy_driver_by_name("udi_fwcfg");
}

static unsigned
load(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	while (m->info != &fwcfg_late_init_info)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* Unbind and unload the driver, then load it and offer it the device again. */
static unsigned
reload(void)
{
	unload();
	return load();
}

/* The same, and all has to work, with or without vmcoreinfo. */
static int
again(int with_vmci)
{
	unsigned st = reload();

	if (st != UDI_OK || mk_bound("udi_fwcfg") != 1)
		return mk_fail("fwcfg fault: bound again with status %x", st);
	find_units();
	if (items < 0 || (vmci >= 0) != with_vmci)
		return mk_fail("fwcfg fault: %d units after a reload", mk_gio_units());
	return reads(1);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
late(void)
{
	mk_u64 start = mk_ticks;
	unsigned st = 0;

	fwcfg_hold = FOREVER;
	if (mk_gio_start(items, 0, UDI_GIO_OP_READ, where(5), buf[0], LEN) != 0)
		return mk_fail("fwcfg late: read not sent");
	mk_udi_run(300);
	if (mk_gio_done(items, 0, 0, 0))
		return mk_fail("fwcfg late: read answered too early");
	fwcfg_hold = 0;
	mk_udi_run(100);
	if (!mk_gio_done(items, 0, &st, 0) || st != UDI_OK)
		return mk_fail("fwcfg late: status %x", st);
	return is_pattern(buf[0], 5) &&
	       mk_pass("fwcfg late: a read of %lu ms", mk_ticks - start);
}

/* The device refuses one request, and the one after it works. */
static int
errors(void)
{
	udi_size_t heap;
	unsigned st;

	fwcfg_fault = F_ERROR;
	st = mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
	fwcfg_fault = F_NONE;
	if (st != UDI_STAT_HW_PROBLEM || !reads(3))
		return mk_fail("fwcfg error: read has status %x", st);
	heap = mk_udi_heap_used();
	fwcfg_fault = F_ERROR;
	st = set_note();
	fwcfg_fault = F_NONE;
	if (st != UDI_STAT_DATA_ERROR || mk_udi_heap_used() != heap)
		return mk_fail("fwcfg error: note has status %x, heap %lu -> %lu", st,
			       (unsigned long)heap, (unsigned long)mk_udi_heap_used());
	return mk_pass("fwcfg error: a read and a note fail, and nothing is kept");
}

/* A bind that fails, at any point, frees everything. */
static int
binds(void)
{
	udi_size_t heap[3];
	unsigned st;
	int f, k;

	for (f = F_BUS; f <= F_BIND_LAST; f++) {
		fwcfg_fault = f;
		for (k = 0; k < 3; k++) {
			st = reload();
			if (st == UDI_OK || mk_bound("udi_fwcfg") || mk_gio_units())
				return mk_fail("fwcfg bind fault %d: status %x, %d bound", f, st,
					       mk_bound("udi_fwcfg"));
			heap[k] = mk_udi_heap_used();
		}
		if (heap[1] != heap[2])
			return mk_fail("fwcfg bind fault %d: heap %lu -> %lu", f,
				       (unsigned long)heap[1], (unsigned long)heap[2]);
	}
	fwcfg_fault = F_NONE;
	return again(1) && mk_pass("fwcfg bind: refused with each of %d faults, and nothing kept",
				   F_BIND_LAST);
}

/* What the device says about itself is wrong, but the driver copes. */
static int
odd(void)
{
	mk_u32 k;
	unsigned st;

	/* F_REGS_IO would do more than F_DMA_SIGNATURE, so it comes later. */
	fwcfg_fault = F_DMA_SIGNATURE;
	if (!again(0))
		return 0;
	fwcfg_fault = F_REGS_IO;
	st = mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
	fwcfg_fault = F_NONE;
	if (st != UDI_STAT_HW_PROBLEM || !reads(7))
		return mk_fail("fwcfg without DMA: a failed read has status %x", st);

	fwcfg_fault = F_COUNT;
	if (!again(1) || lookup("no/such/file", &k) != UDI_OK || k != 0)
		return mk_fail("fwcfg: a directory without an end");
	fwcfg_fault = F_KEYS;
	st = lookup(PATTERN, &k);
	fwcfg_fault = F_NONE;
	if (st != UDI_OK || k != 0 || lookup(PATTERN, &k) != UDI_OK || k != key)
		return mk_fail("fwcfg: status %x, key %x from a spoilt directory", st, k);
	return again(1) && mk_pass("fwcfg copes with odd registers and directories");
}

/* An unbind waits for the device, as its memory is in use. */
static int
unbind(void)
{
	udi_size_t heap[2];
	mk_u64 start;
	unsigned st;
	int k, n;

	for (n = 0; n < 2; n++) {
		fwcfg_hold = 200;
		for (k = 0; k < REQUESTS; k++)
			if (mk_gio_start(items, k, UDI_GIO_OP_READ, where(0), buf[k], LEN) != 0)
				return mk_fail("fwcfg unbind: request %d not sent", k);
		start = mk_ticks;
		mk_udi_run(20);
		unload();
		if (fwcfg_hold != 0 || mk_ticks - start < 200)
			return mk_fail("fwcfg unbind did not wait for the device");
		if (mk_bound("udi_fwcfg") || mk_bound("giomap"))
			return mk_fail("fwcfg unbind did not finish");
		for (k = 0; k < REQUESTS; k++)
			if (!mk_gio_done(items, k, &st, 0) || st != UDI_STAT_TERMINATED)
				return mk_fail("fwcfg unbind: request %d: status %x", k, st);
		if (load() != UDI_OK)
			return mk_fail("fwcfg unbind: does not bind again");
		find_units();
		if (vmci < 0 || !reads(2))
			return mk_fail("fwcfg unbind: does not work again");
		heap[n] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("fwcfg unbind: heap %lu -> %lu", (unsigned long)heap[0],
			       (unsigned long)heap[1]);
	return mk_pass("fwcfg unbind waits for DMA, %d requests terminated", REQUESTS);
}

/* The driver gives up and leaves all memory that the device may use. The
 * device ends the operation when the driver is on its way out. */
static int
timeout(void)
{
	mk_u64 start, took;
	unsigned st = set_note(), st2;

	if (st != UDI_OK)
		return mk_fail("fwcfg timeout: note has status %x", st);
	start = mk_ticks;
	fwcfg_hold = FOREVER;
	st = mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
	took = mk_ticks - start;
	if (st != UDI_STAT_TIMEOUT || took < 900 || took > 4000)
		return mk_fail("fwcfg timeout: status %x after %lu ms", st, took);
	fwcfg_hold = 0;
	st = mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
	st2 = set_note();
	if (st != UDI_STAT_HW_PROBLEM || st2 != UDI_STAT_HW_PROBLEM)
		return mk_fail("fwcfg after a timeout: status %x and %x", st, st2);
	if (fwcfg_late_ends != 0 || !again(1) || fwcfg_late_ends != 1)
		return mk_fail("fwcfg after a timeout: DMA ended %d times", fwcfg_late_ends);
	return mk_pass("fwcfg timeout: refuses requests until it is loaded again");
}

/* The access that starts DMA fails, once for a read and once for a note. The
 * device has done it all the same, so the host reads the note from then on. The
 * driver must leave its descriptor both times, and the note too. */
static int
kick(void)
{
	udi_size_t heap[3];
	unsigned st, st2;
	int k;

	heap[0] = mk_udi_heap_used();
	for (k = 0; k < 2; k++) {
		fwcfg_fault = F_KICK_IO;
		st = k ? set_note() :
			 mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
		fwcfg_fault = F_NONE;
		st2 = mk_gio(items, UDI_GIO_OP_READ, where(0), buf[0], LEN, MS);
		if (st != UDI_STAT_HW_PROBLEM || st2 != UDI_STAT_HW_PROBLEM)
			return mk_fail("fwcfg start of DMA: status %x, then %x", st, st2);
		if (!again(1))
			return 0;
		heap[k + 1] = mk_udi_heap_used();
	}
	if (heap[1] <= heap[0] || heap[2] - heap[1] <= heap[1] - heap[0])
		return mk_fail("fwcfg start of DMA: heap %lu, %lu, %lu", (unsigned long)heap[0],
			       (unsigned long)heap[1], (unsigned long)heap[2]);
	return mk_pass("fwcfg start of DMA: fails, and the memory stays");
}

static void
test(void)
{
	mk_udi_report();
	find_units();
	if (items < 0 || vmci < 0 || lookup(PATTERN, &key) != UDI_OK || key == 0) {
		mk_fail("fwcfg fault: %d units, key %x", mk_gio_units(), key);
		return;
	}
	(void)(late() && errors() && binds() && odd() && unbind() && timeout() && kick());
}

#ifdef __x86_64__
static const mk_isa_dev_t isa[] = {
	{ .vendor = 0x5145, .device = 0x0002, .reg = { { 0x510, 12, 0 } } }, { 0 }
};
MK_GROUP = { .name = "fwcfg-fault", .test = test, .isa = isa };
#else
MK_GROUP = { .name = "fwcfg-fault", .test = test, .compatible = "qemu,fw-cfg-mmio" };
#endif
