/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Between the driver and PIO. QEMU's mailbox answers before the doorbell's store
 * has ended and never fails, and this host calls back before udi_pio_trans()
 * returns. build.sh lets the driver call the two functions here instead, which can
 * delay a list, not run it, or change what it found. The word numbers are those
 * of the trans memory in cxlmem.c. One device only.
 */
#define UDI_VERSION	0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_PCI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "group.h"
#include "fault.h"

/* cxlmem.c */
#define M_OFFSET	0
#define M_COUNT		1
#define M_CTRL		3
#define M_RETURN	4
#define M_LENGTH	5
#define M_DATA		8
#define L_SEND		1
#define L_CHECK		2

struct fault fault = { 0, 0, 0, 0, 0, 0, 0, 0, { 0 } };

static struct call {
	udi_cb_t	*gcb;		/* NULL: free */
	udi_pio_trans_call_t *callback;
	udi_pio_handle_t handle;
	udi_index_t	start;
	udi_buf_t	*buf;
	udi_ubit32_t	*mem;
	int		kind;
} calls[2];				/* the engine's and the poll's */

static udi_pio_map_call_t *map_callback;
static udi_ubit32_t map_length, map_regset;
static udi_pio_handle_t mailbox, status;
static udi_cb_t *poll;			/* only it uses these status registers */

void fault_pio_map(udi_pio_map_call_t *callback, udi_cb_t *gcb, udi_ubit32_t regset,
		   udi_ubit32_t offset, udi_ubit32_t length, udi_pio_trans_t *list,
		   udi_ubit16_t list_length, udi_ubit16_t attributes, udi_ubit32_t pace,
		   udi_index_t domain);
void fault_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
		     udi_index_t start, udi_buf_t *buf, void *mem);

/* ---- mapping: which window is which ------------------------------------------ */

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	if (map_regset == 2 && map_length > 0x100)
		mailbox = handle;
	else if (map_regset == 2 && map_length == 8)
		status = status == UDI_NULL_PIO_HANDLE ? handle : status;
	(*map_callback)(gcb, handle);
}

void
fault_pio_map(udi_pio_map_call_t *callback, udi_cb_t *gcb, udi_ubit32_t regset,
	      udi_ubit32_t offset, udi_ubit32_t length, udi_pio_trans_t *list,
	      udi_ubit16_t list_length, udi_ubit16_t attributes, udi_ubit32_t pace,
	      udi_index_t domain)
{
	if (regset == UDI_PCI_CONFIG_SPACE) {	/* the first one of a bind */
		mailbox = status = UDI_NULL_PIO_HANDLE;
		poll = NULL;
	}
	map_callback = callback;
	map_length = length;
	map_regset = regset == UDI_PCI_CONFIG_SPACE ? 99 : regset;
	udi_pio_map(mapped, gcb, regset, offset, length, list, list_length, attributes, pace,
		    domain);
}

/* ---- trans lists ---------------------------------------------------------------- */

static void
ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	struct call *c = calls, copy;
	udi_ubit32_t i;

	while (c->gcb != gcb)
		c++;
	copy = *c;
	c->gcb = NULL;
	switch (copy.kind) {
	case FAULT_WAIT:
		result = 2;
		break;
	case FAULT_REFUSED:
		result = 1;
		break;
	case FAULT_RETURN:
		copy.mem[M_RETURN] = fault.value;
		break;
	case FAULT_LENGTH:
		copy.mem[M_LENGTH] = fault.value;
		break;
	case FAULT_ONES:
		copy.mem[M_CTRL] = 0xFFFFFFFFUL;
		if (copy.handle == mailbox)
			copy.mem[M_DATA] = copy.mem[M_DATA + 1] = 0xFFFFFFFFUL;
		else
			for (i = 0; i < copy.mem[M_COUNT]; i++)
				copy.mem[M_DATA + i] = 0xFFFFFFFFUL;
		break;
	case FAULT_BITS:
		copy.mem[M_DATA] = (copy.mem[M_DATA] & fault.mask) | fault.value;
		break;
	}
	(*copy.callback)(gcb, buf, st, result);
}

static void
run(struct call *c)
{
	struct call copy = *c;

	if (c->kind != FAULT_PIO) {
		udi_pio_trans(ran, c->gcb, c->handle, c->start, c->buf, c->mem);
		return;
	}
	c->gcb = NULL;
	(*copy.callback)(copy.gcb, copy.buf, UDI_STAT_HW_PROBLEM, 0);
}

static void
timeout(udi_cb_t *gcb)
{
	struct call *c = calls;

	while (c->gcb != gcb)
		c++;
	run(c);
}

/* Is this one of the lists that the fault is about? */
static int
concerns(udi_pio_handle_t handle, udi_index_t start, const udi_ubit32_t *mem)
{
	switch (fault.kind) {
	case FAULT_NONE:
		return 0;
	case FAULT_WAIT:
	case FAULT_REFUSED:
	case FAULT_RETURN:
	case FAULT_LENGTH:
		return handle == mailbox && (start == L_SEND || start == L_CHECK);
	case FAULT_BITS:
		/* the control word of a decoder */
		return handle != mailbox && start == 1 && mem[M_COUNT] == 1 &&
		       mem[M_OFFSET] >= 0x130 && mem[M_OFFSET] % 0x20 == 0x10 &&
		       mem[M_OFFSET] < 0x200;
	default:
		return 1;
	}
}

void
fault_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
		udi_index_t start, udi_buf_t *buf, void *mem)
{
	struct call *c = calls;
	udi_ubit32_t *w = mem;
	udi_time_t t;
	unsigned i;

	while (c->gcb != NULL)
		if (++c == calls + 2)
			mk_panic("fault: three lists at once");
	c->gcb = gcb;
	c->callback = callback;
	c->handle = handle;
	c->start = start;
	c->buf = buf;
	c->mem = mem;
	c->kind = FAULT_NONE;
	if (handle == status)
		poll = gcb;
	if (gcb == poll) {
		if (fault.kind == FAULT_ONES)
			c->kind = FAULT_ONES;
	} else {
		fault.lists++;
		if (handle == mailbox && start == L_SEND)
			for (i = 0; i < sizeof fault.payload; i++)
				fault.payload[i] = (unsigned char)(w[M_DATA + i / 4] >>
								   (8 * (i % 4)));
		if (concerns(handle, start, mem)) {
			if (fault.nth > 1) {
				fault.nth--;
			} else if (fault.times > 0) {
				fault.times--;
				fault.hits++;
				c->kind = fault.kind;
			}
		}
	}
	if (fault.ms == 0) {
		run(c);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = fault.ms * 1000000UL;
	udi_timer_start(timeout, gcb, t);
}
