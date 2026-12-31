/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The program of a PD with a disk driver. It starts the UDI environment and serves
 * one client with the block protocol of sDDF, the seL4 Device Driver Framework: a
 * queue of requests, a queue of responses, a region for the data, and a page that
 * describes the disk. The driver offers SCSI, so ../../../udiref-2001-09-30/mapper/
 * common/disk/smap_disk.c turns the requests into SCSI commands.
 *
 * In sDDF's terms this is a driver and its virtualiser in one: it takes offsets into
 * the client's data region, checks them, and copies the data. No device ever gets an
 * address from the client.
 *
 * The client can write all of the queues and the data at any time. So we keep our
 * positions to ourselves, read each field of a request once, and check our copy.
 * That is why sDDF's own functions for the queues are not used here: they take both
 * positions from the shared memory.
 *
 * Requests are carried out one at a time and in order. So BLK_REQ_BARRIER needs
 * nothing more, but we flush the disk's cache for it too.
 *
 * If the PD can be restarted after a fault, our positions and a list of the requests
 * that we took are in memory that the restart leaves alone. The new start answers
 * what is still in the list with an error. Then every request gets one answer, and
 * the client decides whether to send it again.
 */
#include <sddf/blk/queue.h>
#include <sddf/blk/storage_info.h>
#include "pd.h"
#include "osdep.h"
#include "smap_disk.h"
#include "blk.h"

#ifndef BLK_DRIVER
#error "BLK_DRIVER must be the driver's shortname"
#endif

/* Microkit's tool sets these from the system description. */
blk_storage_info_t *pd_info;
unsigned long pd_info_channel;
blk_req_queue_t *pd_requests;
blk_resp_queue_t *pd_responses;
unsigned char *pd_data;
unsigned long pd_requests_size, pd_responses_size, pd_data_size;
struct blk_control *pd_control;		/* only if the board file has it */
struct blk_kept *pd_kept;		/* the same */
unsigned long pd_kept_size;

#define PIECE	(SMAP_MAX_XFER / BLK_TRANSFER_SIZE)	/* blocks in one SCSI command */

static smap_u32 unit;			/* the disk, for smap_disk.h */
static uint64_t capacity;		/* in blocks of BLK_TRANSFER_SIZE */
static uint32_t sectors;		/* of the disk in such a block */

/* What a restart must find. A new region is all 0, which is right for the first start.
 * Each step below is one write of 32 bits, so a fault comes before or after it. */
struct blk_kept {
	uint32_t taken, answered;	/* our positions in the queues */
	uint32_t ids[BLK_QUEUE];	/* of the requests between them, by position */
};
static struct blk_kept *kept;

static int lying;			/* the client's positions make no sense */
static int tell;			/* there is something new for the client */

/* The request in progress: our copy */
static struct {
	int active;
	uint32_t code, id, count;
	uint64_t offset, block;
	uint32_t done, piece;		/* blocks: finished, under way */
} job;

static struct {
	uint32_t refused, protected, failed, most, lies, outstanding;
} counts;

/* ---- requests ------------------------------------------------------------------ */

static void
answer(blk_resp_status_t status)
{
	blk_resp_t *r = &pd_responses->buffers[kept->answered % BLK_QUEUE];

	r->status = status;
	r->success_count = (uint16_t)job.done;
	r->id = job.id;
	job.active = 0;
	/* Until the next line the request is in the list, and after a fault its answer
	 * is an error, at the same place. After it, this answer stands. */
	pd_point(PD_ANSWERING);
	blk_set(&kept->answered, kept->answered + 1);
	pd_point(PD_ANSWERED);
	blk_set(&pd_responses->tail, kept->answered);
	pd_point(PD_SHOWN);
	tell = 1;
	if (status == BLK_RESP_OK)
		pd_alive();
}

/* Show the client our positions again, and answer what was taken before the restart.
 * The driver has reset the disk by now, so such a request can do nothing any more. We
 * do not know how much of it was done. */
static void
recover(void)
{
	uint32_t lost = kept->taken - kept->answered;

	blk_set(&pd_requests->head, kept->taken);
	blk_set(&pd_responses->tail, kept->answered);
	if (lost > BLK_QUEUE)
		pd_panic("the list of taken requests is damaged");
#ifdef FAULT_LIST			/* the client must miss an answer */
	return;
#endif
#ifdef FAULT_TWICE			/* and must notice a second one */
	if (lost == 0 && kept->answered != 0) {
		/* It gets a place in the list, or the next restart would call it damaged. */
		job.id = kept->ids[(kept->answered - 1) % BLK_QUEUE];
		kept->ids[kept->taken % BLK_QUEUE] = job.id;
		blk_set(&kept->taken, kept->taken + 1);
		answer(BLK_RESP_ERR_UNSPEC);
		return;
	}
#endif
	while (kept->answered != kept->taken) {
		job.id = kept->ids[kept->answered % BLK_QUEUE];
		job.done = 0;
		answer(BLK_RESP_ERR_UNSPEC);
	}
	if (pd_restarted())
		pd_say("disk: started again, %u requests answered with an error\n", lost);
}

/* It did not work: `result' is an error of smap_disk.h. */
static void
answer_error(int result)
{
	if (!smap_ready(unit)) {
		answer(BLK_RESP_ERR_NO_DEVICE);
	} else if (result == -5) {	/* the driver reports a read-only disk */
		counts.protected++;
		answer(BLK_RESP_ERR_INVALID_PARAM);
	} else {
		counts.failed++;
		answer(BLK_RESP_ERR_IO);
	}
}

static int
valid(void)
{
	switch (job.code) {
	case BLK_REQ_READ:
	case BLK_REQ_WRITE:
		break;
	case BLK_REQ_FLUSH:
	case BLK_REQ_BARRIER:
		return 1;
	default:
		return 0;
	}
	/* No sum here can be too large for its type, whatever the client asks. */
	if (job.count == 0)
		return 0;
#ifndef FAULT_RANGE
	if (job.block >= capacity || job.count > capacity - job.block)
		return 0;
#endif
#ifndef FAULT_OFFSET
	if (job.offset > pd_data_size ||
	    (uint64_t)job.count * BLK_TRANSFER_SIZE > pd_data_size - job.offset)
		return 0;
#endif
	/* sDDF asks for this, because its drivers give the address to the device. */
	return job.offset % BLK_TRANSFER_SIZE == 0;
}

static void
next_piece(void)
{
	uint64_t sector = (job.block + job.done) * sectors;
	int result;

	if (job.code == BLK_REQ_FLUSH || job.code == BLK_REQ_BARRIER) {
#ifdef FAULT_FLUSH			/* the test must see what the disk was told */
		answer(BLK_RESP_OK);
		return;
#endif
		result = smap_start(unit, SMAP_OP_FLUSH, 0, 0, 0, NULL);
	} else {
#ifdef FAULT_REREAD			/* trust the shared memory after the check */
		job.offset = pd_requests->buffers[(kept->taken - 1) % BLK_QUEUE].io_or_offset;
#endif
		job.piece = job.count - job.done < PIECE ? job.count - job.done : PIECE;
		result = smap_start(unit, job.code == BLK_REQ_READ ? SMAP_OP_READ : SMAP_OP_WRITE,
				    (smap_u32)sector, (smap_u32)(sector >> 32), job.piece * sectors,
				    pd_data + job.offset + (uint64_t)job.done * BLK_TRANSFER_SIZE);
	}
	if (result != 0)
		answer_error(result);
}

/* The next request of the client, if there is one and room for its response */
static int
take(void)
{
	uint32_t waiting = blk_get(&pd_requests->tail) - kept->taken;
	uint32_t unread = kept->answered - blk_get(&pd_responses->head);
	const volatile blk_req_t *r = &pd_requests->buffers[kept->taken % BLK_QUEUE];

#ifndef FAULT_INDEX
	if (waiting > BLK_QUEUE || unread > BLK_QUEUE) {
		/* Take nothing until the client has put it right. */
		if (!lying && counts.lies++ == 0)
			pd_say("disk: the client's position in a queue is impossible\n");
		lying = 1;
		return 0;
	}
#endif
	lying = 0;
	if (waiting == 0 || unread >= BLK_QUEUE ||
	    *(const volatile unsigned char *)&pd_requests->plugged)
		return 0;
	if (waiting > counts.most)
		counts.most = waiting;
	job.code = (uint32_t)r->code;
	job.offset = r->io_or_offset;
	job.block = r->block_number;
	job.count = r->count;
	job.id = r->id;
	job.done = 0;
	job.active = 1;
	/* Until taken changes, the request is still in the client's queue. After that it
	 * is in the list. */
	kept->ids[kept->taken % BLK_QUEUE] = job.id;
	pd_point(PD_TAKING);
	blk_set(&kept->taken, kept->taken + 1);
	pd_point(PD_TAKEN);
	blk_set(&pd_requests->head, kept->taken);
	if (!smap_ready(unit)) {
		answer(BLK_RESP_ERR_NO_DEVICE);
	} else if (!valid()) {
		counts.refused++;
		answer(BLK_RESP_ERR_INVALID_PARAM);
	} else {
		next_piece();
	}
	return 1;
}

static int
work(void)
{
	int result;

	if (!job.active)
		return take();
	result = smap_poll(unit, NULL);
	if (result == -7)
		return 0;		/* still under way */
	if (result < 0) {
		answer_error(result);
	} else if (job.code == BLK_REQ_FLUSH || job.code == BLK_REQ_BARRIER) {
		answer(BLK_RESP_OK);
	} else {
		job.done += job.piece;
		if (job.done == job.count)
			answer(BLK_RESP_OK);
		else
			next_piece();
	}
	return 1;
}

/* ---- the disk ------------------------------------------------------------------- */

/* The disk's serial number, from its page of the SCSI INQUIRY data */
static void
serial_number(char *to)
{
	static const smap_u8 inquiry[6] = { 0x12, 1, 0x80, 0, 4 + BLK_MAX_SERIAL_NUMBER };
	static smap_u8 page[4 + BLK_MAX_SERIAL_NUMBER];
	smap_u32 got, i;

	if (smap_cdb(unit, inquiry, sizeof inquiry, 1, page, sizeof page, &got, NULL) != 0 || got < 4)
		got = 4;
	for (i = 0; i < page[3] && 4 + i < got; i++)
		to[i] = (char)page[4 + i];
	to[i] = 0;
}

/* The driver knows whether the disk can be written. If it does not say, we take it
 * as read-only. */
static int
read_only(void)
{
	static const smap_u8 mode_sense[6] = { 0x1a, 0, 0x3f, 0, 4 };
	static smap_u8 header[4];
	smap_u32 got;

	return smap_cdb(unit, mode_sense, sizeof mode_sense, 1, header, sizeof header, &got, NULL) != 0 ||
	       got < sizeof header || (header[2] & 0x80) != 0;
}

/* Tell the client which disk there is, if any. */
static void
describe(void)
{
	smap_u32 size, low, high;

	tell = 1;
	for (unit = 0; unit < smap_units() && !smap_ready(unit); unit++)
		;
	if (smap_info(unit, &size, &low, &high, NULL) != 0 || size > BLK_TRANSFER_SIZE) {
		pd_say("disk: there is none that we can use\n");
		blk_storage_set_ready(pd_info, false);
		return;
	}
	sectors = BLK_TRANSFER_SIZE / size;
	capacity = ((uint64_t)high << 32 | low) / sectors;
	serial_number(pd_info->serial_number);
	pd_info->read_only = read_only();
	pd_info->sector_size = (uint16_t)size;
	pd_info->block_size = 1;
	pd_info->queue_depth = BLK_QUEUE;
	pd_info->capacity = capacity;	/* less than a block may be left at the end */
	blk_storage_set_ready(pd_info, true);
	pd_say("disk: %s: %lu blocks of %u bytes%s\n", pd_info->serial_number, capacity,
	       BLK_TRANSFER_SIZE, pd_info->read_only ? ", read-only" : "");
}

/* ---- the test's commands ----------------------------------------------------------- */

/* Not for a PD that can be restarted: it would carry out the old commands again. */

static uint32_t asked;			/* commands that we have seen */
static int loaded = 1;			/* the driver, as osdep_start() does it */

static void
unload(void)
{
	if (!job.active)
		(void)take();
	/* Nothing in here can bring an interrupt, so the first request stays open. */
	while (osdep_poll())
		;
	counts.outstanding = blk_get(&pd_requests->tail) - kept->taken + (uint32_t)job.active;
	osdep_unload(BLK_DRIVER);
	blk_storage_set_ready(pd_info, false);
	while (work())			/* no request may be lost */
		;
}

static int
command(void)
{
	struct blk_state *s;
	uint32_t result = 0;

	if (pd_control == NULL || blk_get(&pd_control->asked) == asked)
		return 0;
	s = &pd_control->state;
	asked++;
	switch (*(volatile uint32_t *)&pd_control->op) {
	case BLK_UNLOAD:
		if (loaded)
			unload();
		else
			result = 1;
		loaded = 0;
		break;
	case BLK_LOAD:
		result = loaded ? 1 : osdep_load(BLK_DRIVER);
		if (!loaded)
			describe();
		loaded = 1;
		break;
	default:
		break;
	}
	s->result = result;
	s->bound = osdep_bound(BLK_DRIVER);
	s->taken = kept->taken;
	s->answered = kept->answered;
	s->refused = counts.refused;
	s->protected = counts.protected;
	s->failed = counts.failed;
	s->most = counts.most;
	counts.most = 0;
	s->lies = counts.lies;
	s->outstanding = counts.outstanding;
	s->interrupts = osdep_interrupts();
	s->unclaimed = osdep_unclaimed();
	s->blocked = osdep_blocked();
	s->heap = (uint32_t)osdep_heap_used();
	s->stack = (uint32_t)pd_stack_used();
	blk_set(&pd_control->answered, asked);
	tell = 1;
	return 1;
}

void
pd_main(void)
{
	static struct blk_kept own;	/* enough without a supervisor */
	int did;

	if (pd_requests_size < sizeof *pd_requests + BLK_QUEUE * sizeof (blk_req_t) ||
	    pd_responses_size < sizeof *pd_responses + BLK_QUEUE * sizeof (blk_resp_t) ||
	    (pd_kept != NULL && pd_kept_size < sizeof *pd_kept))
		pd_panic("the regions are too small for the queues");
	kept = pd_kept != NULL ? pd_kept : &own;
	osdep_start();
	recover();
	describe();
	for (;;) {
		did = osdep_poll();
		did |= command();
		did |= work();
		if (tell)
			pd_notify((unsigned)pd_info_channel);
		tell = 0;
		if (!did)
			osdep_idle();
	}
}
