/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The client PD of the restart test. It keeps eight requests waiting at a disk whose
 * driver is stopped again and again, and sends those that come back with an error once
 * more. test.py made the image, and computes from our last lines what must be in it.
 *
 * Block b of the image holds the bytes b * 4096 and on of a pattern. `holds' has the
 * number of that pattern for each block.
 */
#include <sddf/blk/queue.h>
#include <sddf/blk/storage_info.h>
#include "pd.h"
#include "restart.h"
#include "blk.h"

#define SLOTS	8U			/* requests at a time, each with its own ... */
#define AREA	64U			/* ... blocks of the disk, and ... */
#define BUFFER	24U			/* ... blocks of the data region */
#define SPARE	3U			/* blocks at the end that nobody writes */
#define BLOCKS	(SLOTS * AREA + SPARE)
#define SIZE	((uint64_t)BLK_TRANSFER_SIZE)

/* Microkit's tool sets these from the system description. */
blk_storage_info_t *pd_info;
unsigned long pd_info_channel;
blk_req_queue_t *pd_requests;
blk_resp_queue_t *pd_responses;
unsigned char *pd_data;
extern const struct restart_life *pd_life;	/* osdep/restart.c has it for all PDs */

static blk_queue_handle_t queue;
static uint32_t holds[BLOCKS];
static uint32_t sent, answers, done, errors;	/* requests */

static struct {
	uint32_t step, code, block, count, id;	/* id 0: no request is open */
} slots[SLOTS];

/* The last line: the host waits for it, and stops the machine. */
#define fail(...)	do { pd_say("FAIL: " __VA_ARGS__); pd_say("\n"); return 0; } while (0)
#define check(call)	do { if (!(call)) return 0; } while (0)

/* The bytes of mk_pattern() in ../../../minikernel/kernel/group.c. */
static uint32_t
scramble(uint32_t seed, uint32_t i)
{
	i = (i + seed * 0x9E3779B9U) * 2654435761U;
	i ^= i >> 15;
	return i * 2246822507U;
}

static void
fill(unsigned char *to, uint32_t seed, uint32_t block, uint32_t count)
{
	uint32_t i;

	for (i = 0; i < count * BLK_TRANSFER_SIZE; i++)
		to[i] = (unsigned char)(scramble(seed, block * BLK_TRANSFER_SIZE + i) >> 24);
}

static int
right(const unsigned char *data, uint32_t block, uint32_t count)
{
	uint32_t i, seed;

	for (i = 0; i < count * BLK_TRANSFER_SIZE; i++) {
		seed = holds[block + i / BLK_TRANSFER_SIZE];
		if (data[i] != (unsigned char)(scramble(seed, block * BLK_TRANSFER_SIZE + i) >> 24))
			fail("block %u is wrong at byte %u", block + i / BLK_TRANSFER_SIZE,
			     i % BLK_TRANSFER_SIZE);
	}
	return 1;
}

/* ---- requests ------------------------------------------------------------------- */

/* Send the slot's request, for the first time or again. */
static int
send(uint32_t slot)
{
	uint64_t offset = slot * BUFFER * SIZE;
	uint32_t i;

	/* What a read must overwrite */
	if (slots[slot].code == BLK_REQ_READ)
		for (i = 0; i < slots[slot].count * BLK_TRANSFER_SIZE; i++)
			pd_data[offset + i] = 0;
	slots[slot].id = ++sent;
	if (blk_enqueue_req(&queue, (blk_req_code_t)slots[slot].code, offset, slots[slot].block,
			    (uint16_t)slots[slot].count, sent) != 0)
		fail("the queue of requests is full");
	pd_notify((unsigned)pd_info_channel);
	return 1;
}

/* The mapper answers in the order of the requests, and we number them. So the next
 * answer is for the next number, or something was lost or came twice. */
static int
next_answer(uint32_t *slot, int *again)
{
	blk_resp_status_t status;
	uint16_t count;
	uint32_t id;

	while (blk_dequeue_resp(&queue, &status, &count, &id) != 0)
		pd_wait(PD_FOREVER);
	answers++;
	if (id < answers)
		fail("request %u was answered twice", id);
	if (id > answers)
		fail("request %u was never answered, the next answer is for %u", answers, id);
	for (*slot = 0; *slot < SLOTS && slots[*slot].id != id; ++*slot)
		;
	if (*slot == SLOTS)
		fail("an answer for request %u, which is not open", id);
	slots[*slot].id = 0;
	*again = status == BLK_RESP_ERR_UNSPEC && count == 0;
	if (*again)
		errors++;
	else if (status != BLK_RESP_OK || count != slots[*slot].count)
		fail("request %u of type %u: status %u after %u of %u blocks", id, slots[*slot].code,
		     status, count, slots[*slot].count);
	else
		done++;
	return 1;
}

/* ---- the load --------------------------------------------------------------------- */

/* test.py computes the same writes. */
static int
next_step(uint32_t slot)
{
	uint32_t step = slots[slot].step, seed = 77 + slot;

	slots[slot].count = 1 + (scramble(seed, 2 * step) >> 24) % BUFFER;
	slots[slot].block = slot * AREA +
			    (scramble(seed, 2 * step + 1) >> 24) % (AREA - slots[slot].count + 1);
	switch (step % 4) {
	case 1:
		slots[slot].code = BLK_REQ_WRITE;
		fill(pd_data + slot * BUFFER * SIZE, 1000 + SLOTS * step + slot, slots[slot].block,
		     slots[slot].count);
		break;
	case 2:
		slots[slot].code = step % 8 == 2 ? BLK_REQ_FLUSH : BLK_REQ_BARRIER;
		slots[slot].count = 0;
		break;
	default:
		slots[slot].code = BLK_REQ_READ;
		break;
	}
	return send(slot);
}

static int
step_done(uint32_t slot)
{
	uint32_t i;

	if (slots[slot].code == BLK_REQ_READ)
		check(right(pd_data + slot * BUFFER * SIZE, slots[slot].block, slots[slot].count));
	if (slots[slot].code == BLK_REQ_WRITE)
		for (i = 0; i < slots[slot].count; i++)
			holds[slots[slot].block + i] = 1000 + SLOTS * slots[slot].step + slot;
	slots[slot].step++;
	return 1;
}

static int
load(void)
{
	uint32_t slot, open = SLOTS;
	int again;

	for (slot = 0; slot < SLOTS; slot++)
		check(next_step(slot));
	while (open > 0) {
		check(next_answer(&slot, &again));
		if (again) {
			check(send(slot));
			continue;
		}
		check(step_done(slot));
		/* The driver must also work after the last stop. */
		if (__atomic_load_n(&pd_life->left, __ATOMIC_RELAXED) != 0 || slots[slot].step % 4 != 0)
			check(next_step(slot));
		else
			open--;
	}
	return 1;
}

/* One request, when no other is open and no stop is to come */
static int
one(uint32_t code, uint32_t block, uint32_t count)
{
	uint32_t slot;
	int again;

	slots[0].code = code;
	slots[0].block = block;
	slots[0].count = count;
	check(send(0));
	check(next_answer(&slot, &again));
	if (again)
		fail("request %u was answered with an error after the last stop", sent);
	return code != BLK_REQ_READ || right(pd_data, block, count);
}

static int
test(void)
{
	uint32_t steps[SLOTS], i, n;

	check(load());
	for (i = 0; i < SLOTS; i++)
		steps[i] = slots[i].step;
	for (i = 0; i < BLOCKS; i += n) {
		n = BLOCKS - i < BUFFER ? BLOCKS - i : BUFFER;
		check(one(BLK_REQ_READ, i, n));
	}
	pd_say("client: all %u blocks read back\n", BLOCKS);
#ifdef FAULT_STRAY			/* a write that the host does not know of */
	fill(pd_data, 6, 300, 1);
	check(one(BLK_REQ_WRITE, 300, 1));
#endif
	check(one(BLK_REQ_FLUSH, 0, 0));
	for (i = 0; i < SLOTS; i++)
		pd_say("client: slot %u: %u steps\n", i, steps[i]);
	pd_say("client: %u requests, %u answers: %u done, %u errors, all sent again\n", sent, answers,
	       done, errors);
	return 1;
}

void
pd_main(void)
{
	uint32_t i;

	for (i = 0; i < BLOCKS; i++)
		holds[i] = 1;
	blk_queue_init(&queue, pd_requests, pd_responses, BLK_QUEUE);
	while (!blk_storage_is_ready(pd_info))
		pd_wait(PD_FOREVER);
	pd_say("client: serial %s, %lu blocks\n", pd_info->serial_number, pd_info->capacity);
	if (test())
		pd_say("client: done\n");
	for (;;)
		pd_wait(PD_FOREVER);
}
