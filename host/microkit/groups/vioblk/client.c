/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The client PD of the disk test. It speaks sDDF's block protocol with two disks, with
 * sDDF's own functions, and has no device, timer or UDI. test.py made the images,
 * knows which blocks are written here, and compares the whole image at the end.
 *
 * Block b of an image holds the bytes b * 4096 and on of a pattern. `holds' has the
 * number of that pattern for each block of the disk that we write.
 */
#include <sddf/blk/queue.h>
#include <sddf/blk/storage_info.h>
#include "pd.h"
#include "blk.h"

#define SLOTS	8U			/* requests at a time, each with its own ... */
#define AREA	64U			/* ... blocks of the disk, and ... */
#define BUFFER	24U			/* ... blocks of the data region */
#define SPARE	3U			/* blocks at the end that nobody writes */
#define BLOCKS	(SLOTS * AREA + SPARE)
#define STEPS	24U			/* requests of a slot in one round */
#define ROUNDS	2U
#define RO_BLOCKS 256U
#define SIZE	((uint64_t)BLK_TRANSFER_SIZE)

/* Microkit's tool sets these from the system description. */
blk_storage_info_t *pd_rw_info, *pd_ro_info;
unsigned long pd_rw_info_channel, pd_ro_info_channel;
blk_req_queue_t *pd_rw_requests, *pd_ro_requests;
blk_resp_queue_t *pd_rw_responses, *pd_ro_responses;
unsigned char *pd_rw_data, *pd_ro_data;
unsigned long pd_rw_data_size, pd_ro_data_size;
struct blk_control *pd_rw_control, *pd_ro_control;

struct disk {
	blk_queue_handle_t queue;
	blk_storage_info_t *info;
	unsigned char *data;
	uint64_t data_size;
	struct blk_control *control;
	unsigned channel;
	uint32_t asked, ids;
	uint32_t read, written, flushed;	/* blocks and flushes that were done */
};
static struct disk rw, ro;
static uint32_t holds[BLOCKS];

/* The last lines: the host waits for them, and stops the machine. */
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

/* Are these the bytes that the disk should hold from `block' on? */
static int
right(const struct disk *d, const unsigned char *data, uint32_t block, uint32_t count)
{
	uint32_t i, seed;

	for (i = 0; i < count * BLK_TRANSFER_SIZE; i++) {
		seed = d == &ro ? 2 : holds[block + i / BLK_TRANSFER_SIZE];
		if (data[i] != (unsigned char)(scramble(seed, block * BLK_TRANSFER_SIZE + i) >> 24))
			fail("block %u of the %s disk is wrong at byte %u",
			     block + i / BLK_TRANSFER_SIZE, d == &ro ? "read-only" : "writable",
			     i % BLK_TRANSFER_SIZE);
	}
	return 1;
}

/* ---- requests ------------------------------------------------------------------- */

static void notify(const struct disk *d) { pd_notify(d->channel); }

/* Put it into the queue. The other PD hears of it with notify(). */
static int
put(struct disk *d, uint32_t code, uint64_t offset, uint64_t block, uint32_t count)
{
	if (blk_enqueue_req(&d->queue, (blk_req_code_t)code, offset, block, (uint16_t)count,
			    ++d->ids) != 0)
		fail("the queue of requests is full");
	return 1;
}

struct response {
	blk_resp_status_t status;
	uint16_t done;
	uint32_t id;
};

static struct response
next_response(struct disk *d)
{
	struct response r;

	while (blk_dequeue_resp(&d->queue, &r.status, &r.done, &r.id) != 0)
		pd_wait(PD_FOREVER);
	return r;
}

/* The next response must be this one, to the last request. */
static int
expect(struct disk *d, uint32_t code, blk_resp_status_t status, uint32_t done)
{
	struct response r = next_response(d);

	if (r.id != d->ids || r.status != status || r.done != done)
		fail("request %u of type %u: response %u with status %u and %u blocks, not %u and %u",
		     d->ids, code, r.id, r.status, r.done, status, done);
	if (code == BLK_REQ_READ)
		d->read += done;
	else if (code == BLK_REQ_WRITE)
		d->written += done;
	else if (status == BLK_RESP_OK)
		d->flushed++;
	return 1;
}

/* One request, and nothing else meanwhile */
static int
one(struct disk *d, uint32_t code, uint64_t offset, uint64_t block, uint32_t count,
    blk_resp_status_t status)
{
	check(put(d, code, offset, block, count));
	notify(d);
	return expect(d, code, status,
		      status == BLK_RESP_OK && code <= BLK_REQ_WRITE ? count : 0);
}

static struct blk_state
ask(struct disk *d, enum blk_op op)
{
	d->control->op = op;
	blk_set(&d->control->asked, ++d->asked);
	notify(d);
	while (blk_get(&d->control->answered) != d->asked)
		pd_wait(PD_FOREVER);
	return d->control->state;
}

/* The disk works, and the blocks from `block' on are right. */
static int
works(struct disk *d, uint32_t block, uint32_t count)
{
	check(one(d, BLK_REQ_READ, 0, block, count, BLK_RESP_OK));
	return right(d, d->data, block, count);
}

static int
read_all(struct disk *d, uint32_t blocks)
{
	uint32_t block, n;

	for (block = 0; block < blocks; block += n) {
		n = blocks - block < BUFFER ? blocks - block : BUFFER;
		check(works(d, block, n));
	}
	return 1;
}

/* ---- many requests at a time ------------------------------------------------------ */

static struct {
	uint32_t step, code, block, count, id;
} slots[SLOTS];

/* test.py computes the same writes. */
static int
next_step(uint32_t slot)
{
	uint32_t step = slots[slot].step, seed = 77 + slot;
	uint32_t count = 1 + (scramble(seed, 2 * step) >> 24) % BUFFER;
	uint32_t block = slot * AREA + (scramble(seed, 2 * step + 1) >> 24) % (AREA - count + 1);
	uint64_t offset = slot * BUFFER * SIZE;

	switch (step % 4) {
	case 1:
		slots[slot].code = BLK_REQ_WRITE;
		fill(rw.data + offset, 1000 + slot * 64 + step, block, count);
		break;
	case 2:
		slots[slot].code = step % 8 == 2 ? BLK_REQ_FLUSH : BLK_REQ_BARRIER;
		count = 0;
		break;
	default:
		slots[slot].code = BLK_REQ_READ;
		break;
	}
	slots[slot].block = block;
	slots[slot].count = count;
	check(put(&rw, slots[slot].code, offset, block, count));
	slots[slot].id = rw.ids;
	return 1;
}

static int
step_done(struct response r)
{
	uint32_t slot, i;

	for (slot = 0; slot < SLOTS && slots[slot].id != r.id; slot++)
		;
	if (slot == SLOTS)
		fail("a response to request %u, which is not open", r.id);
	if (r.status != BLK_RESP_OK || r.done != slots[slot].count)
		fail("request %u of type %u: status %u after %u of %u blocks", r.id,
		     slots[slot].code, r.status, r.done, slots[slot].count);
	slots[slot].id = 0;
	if (slots[slot].code == BLK_REQ_READ) {
		check(right(&rw, rw.data + slot * BUFFER * SIZE, slots[slot].block, r.done));
		rw.read += r.done;
	} else if (slots[slot].code == BLK_REQ_WRITE) {
		for (i = 0; i < r.done; i++)
			holds[slots[slot].block + i] = 1000 + slot * 64 + slots[slot].step;
		rw.written += r.done;
	} else {
		rw.flushed++;
	}
	if (++slots[slot].step % STEPS == 0)
		return 1;
	check(next_step(slot));
	notify(&rw);
	return 1;
}

static int
many_requests(void)
{
	struct blk_state before = ask(&rw, BLK_STATE), s;
	uint32_t slot, i;

	for (slot = 0; slot < SLOTS; slot++)
		check(next_step(slot));
	notify(&rw);			/* only now, so all of them wait */
	for (i = 0; i < SLOTS * STEPS; i++)
		check(step_done(next_response(&rw)));
	s = ask(&rw, BLK_STATE);
	if (s.most != SLOTS || s.failed != 0 || s.refused != before.refused)
		fail("at most %u requests waited, %u failed, %u were refused", s.most, s.failed,
		     s.refused - before.refused);
	pd_say("client: %u requests, up to %u of them waiting, all as expected\n",
	       SLOTS * STEPS, s.most);
	return 1;
}

/* ---- a client that lies --------------------------------------------------------------- */

/* Every combination of these must be refused, or is a correct request. */
static int
bad_requests(void)
{
	const uint64_t size = rw.data_size;
	const uint64_t block[] = { 0, BLOCKS - 1, BLOCKS, BLOCKS + 1, 0xffffffffU, 1UL << 32,
				   /* times 4096, 8 and 512 this is 0 in 64 bits */
				   1UL << 52, 1UL << 61, 1UL << 55, ~0UL - 7, ~0UL };
	const uint64_t offset[] = { 0, 1, 512, size - SIZE, size - 1, size, size + SIZE,
				    1UL << 32, 1UL << 63, ~0UL - SIZE + 1, ~0UL };
	const uint32_t count[] = { 0, 1, 2, 16, 192, 193, 65535 };
	const uint32_t code[] = { 4, 99, 0x80000000U, 0xffffffffU };
	struct blk_state before = ask(&rw, BLK_STATE), after;
	uint32_t b, o, c, good = 0, bad = 0;
	int valid;

	for (b = 0; b < sizeof block / sizeof block[0]; b++)
		for (o = 0; o < sizeof offset / sizeof offset[0]; o++)
			for (c = 0; c < sizeof count / sizeof count[0]; c++) {
				/* In 128 bits no sum here is too large. */
				valid = count[c] != 0 && offset[o] % SIZE == 0 &&
					(unsigned __int128)offset[o] + count[c] * SIZE <= size &&
					(unsigned __int128)block[b] + count[c] <= BLOCKS;
				check(one(&rw, BLK_REQ_READ, offset[o], block[b], count[c],
					  valid ? BLK_RESP_OK : BLK_RESP_ERR_INVALID_PARAM));
				good += (uint32_t)valid;
				if (valid)
					continue;
				check(one(&rw, BLK_REQ_WRITE, offset[o], block[b], count[c],
					  BLK_RESP_ERR_INVALID_PARAM));
				bad += 2;
			}
	for (c = 0; c < sizeof code / sizeof code[0]; c++, bad++)
		check(one(&rw, code[c], 0, 0, 1, BLK_RESP_ERR_INVALID_PARAM));
	after = ask(&rw, BLK_STATE);
	if (after.refused - before.refused != bad || after.failed != 0)
		fail("%u requests refused, not %u, and %u failed", after.refused - before.refused,
		     bad, after.failed);
	pd_say("client: %u bad requests refused, %u good ones among them done\n", bad, good);
	return works(&rw, 0, BUFFER);
}

/* While the index is `wrong', the other PD must take nothing and live. */
static int
wrong_index(uint32_t *index, uint32_t wrong)
{
	struct blk_state before = ask(&rw, BLK_STATE), s;
	uint32_t was;

	/* A good request, but it must wait. */
	if (index != &rw.queue.req_queue->tail)
		check(put(&rw, BLK_REQ_READ, 0, 0, 1));
	was = *index;
	blk_set(index, wrong);
	notify(&rw);
	s = ask(&rw, BLK_STATE);
	if (s.taken != before.taken || s.answered != before.answered)
		fail("%u requests taken with an index of %x instead of %x", s.taken - before.taken,
		     wrong, was);
	if (s.lies != before.lies + 1)
		fail("an index of %x instead of %x was not noticed", wrong, was);
	blk_set(index, was);
	if (index == &rw.queue.req_queue->tail)
		return works(&rw, 0, 1);
	notify(&rw);
	return expect(&rw, BLK_REQ_READ, BLK_RESP_OK, 1);
}

static int
wrong_indexes(void)
{
	static const uint32_t off[] = { BLK_QUEUE + 1, 0xffff, 0x80000000U, ~0U };
	blk_req_queue_t *q = rw.queue.req_queue;
	struct blk_state s;
	blk_req_t *r;
	uint32_t i;

	for (i = 0; i < sizeof off / sizeof off[0]; i++) {
		check(wrong_index(&q->tail, q->tail + off[i]));
		/* This one counts the other way: we would have read more than there is. */
		check(wrong_index(&rw.queue.resp_queue->head, rw.queue.resp_queue->tail - off[i]));
	}
	/* The index that is the other PD's own: it must not read it. */
	r = &q->buffers[q->tail % BLK_QUEUE];
	r->code = BLK_REQ_READ;
	r->io_or_offset = 0;
	r->block_number = 0;
	r->count = 1;
	r->id = ++rw.ids;
	q->head = 0x12345678;
	blk_set(&q->tail, q->tail + 1);
	notify(&rw);
	check(expect(&rw, BLK_REQ_READ, BLK_RESP_OK, 1));
	if (blk_get(&q->head) != q->tail)
		fail("the queue's head is %x, not %x", q->head, q->tail);
	/* sDDF's plug: nothing is taken until it is pulled. */
	s = ask(&rw, BLK_STATE);
	blk_queue_plug_req(&rw.queue);
	check(put(&rw, BLK_REQ_READ, 0, 0, 1));
	notify(&rw);
	if (ask(&rw, BLK_STATE).taken != s.taken)
		fail("a request was taken from a plugged queue");
	blk_queue_unplug_req(&rw.queue);
	notify(&rw);
	check(expect(&rw, BLK_REQ_READ, BLK_RESP_OK, 1));
	pd_say("client: %u impossible indexes and a plug, and nothing was taken meanwhile\n", 2 * i);
	return 1;
}

/* Change a request that was already checked, while it is being carried out. We run only
 * when the other PD waits for the disk. If the host is busy, QEMU's disk can be so far
 * ahead that the request is over first. Then nothing was tested, so try again. */
static int
changed_later(void)
{
	const uint32_t count = SLOTS * BUFFER, tries = 100;
	blk_req_queue_t *q = rw.queue.req_queue;
	volatile blk_req_t *r;
	uint32_t try;
	int open = 0;

	for (try = 0; try < tries && !open; try++) {
		r = &q->buffers[q->tail % BLK_QUEUE];
		check(put(&rw, BLK_REQ_READ, 0, 0, count));
		notify(&rw);
		r->io_or_offset = rw.data_size;
		r->block_number = 5;
		r->count = 65535;
		open = blk_queue_empty_resp(&rw.queue);
		check(expect(&rw, BLK_REQ_READ, BLK_RESP_OK, count));
		check(right(&rw, rw.data, 0, count));
	}
	if (!open)
		fail("%u requests were over before they could be changed", try);
	pd_say("client: a request changed while it was carried out, without effect (try %u)\n", try);
	return 1;
}

static uint32_t
rubbish(void)
{
	static uint32_t i;

	i++;				/* the upper bits are the better ones */
	return scramble(4711, 2 * i) >> 16 | (scramble(4711, 2 * i + 1) & 0xffff0000U);
}

/* Fill both queues with rubbish: everything, or all but the positions. */
static int
rubbish_in_queues(void)
{
	blk_req_queue_t *q = rw.queue.req_queue;
	blk_resp_queue_t *a = rw.queue.resp_queue;
	struct blk_state s = ask(&rw, BLK_STATE), after;
	uint32_t round, i, n, sum = 0;

	for (round = 0; round < 200; round++) {
		for (i = 0; i < 0x1000 / 4; i++) {
			((volatile uint32_t *)q)[i] = rubbish();
			((volatile uint32_t *)a)[i] = rubbish();
		}
		n = 0;
		if (round % 2) {
			n = 1 + rubbish() % BLK_QUEUE;
			/* No flush, as that could be correct. */
			for (i = 0; i < BLK_QUEUE; i++)
				((volatile uint32_t *)&q->buffers[i].code)[0] =
					rubbish() % 2 ? rubbish() % 2 : rubbish() | 4;
			a->head = s.answered;
			*(volatile unsigned char *)&q->plugged = 0;
			blk_set(&q->tail, s.taken + n);
		}
		notify(&rw);
		after = ask(&rw, BLK_STATE);
		if (after.taken != s.taken + n || after.answered != s.answered + n ||
		    after.refused != s.refused + n)
			fail("round %u: of %u requests of rubbish %u were taken, %u answered, %u refused",
			     round, n, after.taken - s.taken, after.answered - s.answered,
			     after.refused - s.refused);
		sum += n;
		s = after;
	}
	q->head = s.taken;
	q->plugged = false;
	blk_set(&q->tail, s.taken);
	blk_set(&a->tail, s.answered);
	blk_set(&a->head, s.answered);
	pd_say("client: rubbish in the queues %u times, %u requests of it refused\n", round, sum);
	return 1;
}

static int
lies(void)
{
	struct blk_state before = ask(&rw, BLK_STATE), s;

	check(bad_requests());
	check(wrong_indexes());
	check(changed_later());
	check(rubbish_in_queues());
	check(works(&rw, 0, BUFFER));
	s = ask(&rw, BLK_STATE);
	if (s.bound != 1 || s.failed != 0 || s.heap != before.heap)
		fail("bound to %u, %u requests failed, %u bytes of heap in use, %u before", s.bound,
		     s.failed, s.heap, before.heap);
	pd_say("client: the driver's PD works as before, with the same %u bytes of heap\n", s.heap);
	return 1;
}

/* ---- the read-only disk ------------------------------------------------------------------ */

static int
read_only_disk(void)
{
	struct blk_state s;

	check(read_all(&ro, RO_BLOCKS));
	fill(ro.data, 3, 7, 1);
	check(one(&ro, BLK_REQ_WRITE, 0, 7, 1, BLK_RESP_ERR_INVALID_PARAM));
	s = ask(&ro, BLK_STATE);
	if (s.protected != 1 || s.refused != 0 || !ro.info->read_only || rw.info->read_only)
		fail("the driver refused %u writes, and we %u. Read-only: %u, the other disk: %u",
		     s.protected, s.refused, ro.info->read_only, rw.info->read_only);
	check(works(&ro, 0, BUFFER));
	pd_say("client: the driver refused a write to the read-only disk, which is as it was\n");
	return 1;
}

/* ---- without the driver ------------------------------------------------------------------- */

/* Eight writes are open when the driver is unbound. The device has the first 16 blocks
 * of the first one. These are written, and the rest is not. */
static int
unload(uint32_t round, uint32_t *heap)
{
	struct blk_state before = ask(&rw, BLK_STATE), s;
	uint32_t slot, count, block, first = rw.ids + 1, seed, i;
	struct response r;

	for (slot = 0; slot < SLOTS; slot++) {
		count = slot == 0 ? BUFFER : 4;
		fill(rw.data + slot * BUFFER * SIZE, 5000 + round, slot * AREA + round, count);
		check(put(&rw, BLK_REQ_WRITE, slot * BUFFER * SIZE, slot * AREA + round, count));
	}
	s = ask(&rw, BLK_UNLOAD);
	if (s.bound != 0 || s.outstanding != SLOTS || s.blocked == before.blocked ||
	    blk_storage_is_ready(rw.info))
		fail("the unbind: bound to %u, %u requests open, %u waits", s.bound, s.outstanding,
		     s.blocked - before.blocked);
	for (slot = 0; slot < SLOTS; slot++) {
		r = next_response(&rw);
		if (r.id != first + slot || r.status != BLK_RESP_ERR_NO_DEVICE ||
		    r.done != (slot == 0 ? 16 : 0))
			fail("response %u for request %u of the unbind: status %u, %u blocks", slot,
			     r.id - first, r.status, r.done);
		block = slot * AREA + round;
		seed = 5000 + round;
		for (i = 0; i < r.done; i++)
			holds[block + i] = seed;
		rw.written += r.done;
	}
	check(one(&rw, BLK_REQ_READ, 0, 0, 1, BLK_RESP_ERR_NO_DEVICE));
	check(one(&rw, BLK_REQ_FLUSH, 0, 0, 0, BLK_RESP_ERR_NO_DEVICE));
	if (ask(&rw, BLK_UNLOAD).result == 0)
		fail("a second unbind was accepted");
	s = ask(&rw, BLK_STATE);
	if (*heap != 0 && s.heap != *heap)
		fail("%u bytes of memory in use, %u after the first unbind", s.heap, *heap);
	*heap = s.heap;
	pd_say("client: unbound with %u requests open, all answered, %u bytes of heap in use\n",
	       SLOTS, s.heap);
	check(works(&ro, 100, BUFFER));	/* the other PD does not notice */
	return 1;
}

/* ---- the whole test ------------------------------------------------------------------------ */

static void
connect(struct disk *d, blk_storage_info_t *info, unsigned long channel, blk_req_queue_t *requests,
	blk_resp_queue_t *responses, unsigned char *data, unsigned long data_size,
	struct blk_control *control)
{
	blk_queue_init(&d->queue, requests, responses, BLK_QUEUE);
	d->info = info;
	d->channel = (unsigned)channel;
	d->data = data;
	d->data_size = data_size;
	d->control = control;
}

static void
ready(const struct disk *d, const char *name)
{
	while (!blk_storage_is_ready(d->info))
		pd_wait(PD_FOREVER);
	pd_say("client: %s: serial %s, %lu blocks, sectors of %u bytes\n", name,
	       d->info->serial_number, d->info->capacity, d->info->sector_size);
}

static int
rounds(void)
{
	uint32_t round, heap = 0;

	for (round = 1; round <= ROUNDS; round++) {
		check(many_requests());
		if (round == 1) {
			check(lies());
			check(read_only_disk());
		}
		check(unload(round, &heap));
		if (ask(&rw, BLK_LOAD).bound != 1)
			fail("the driver does not bind again");
		ready(&rw, "rw");
	}
	check(read_all(&rw, BLOCKS));
	pd_say("client: all %u blocks read back\n", BLOCKS);
#ifdef FAULT_STRAY			/* a write that the host does not know of */
	fill(rw.data, 6, 300, 1);
	check(one(&rw, BLK_REQ_WRITE, 0, 300, 1, BLK_RESP_OK));
#endif
	return one(&rw, BLK_REQ_FLUSH, 0, 0, 0, BLK_RESP_OK);
}

/* An interrupt that seL4 had taken before the unbind reaches the driver's PD after
 * its answer. That PD has the higher priority, so by now it has seen it. */
static void
totals(void)
{
	struct blk_state s, t = ask(&ro, BLK_STATE);

	(void)ask(&rw, BLK_UNLOAD);
	s = ask(&rw, BLK_STATE);
	pd_say("client: rw: %u blocks read, %u written, %u flushes, %u interrupts\n", rw.read,
	       rw.written, rw.flushed, s.interrupts);
	pd_say("client: ro: %u blocks read, %u written, %u flushes, %u interrupts\n", ro.read,
	       ro.written, ro.flushed, t.interrupts);
	pd_say("client: %u interrupts that no driver claimed, at most %u bytes of the driver's stack\n",
	       s.unclaimed + t.unclaimed, s.stack);
	pd_say("client: done, %lu bytes of its own stack used\n", pd_stack_used());
}

void
pd_main(void)
{
	uint32_t i;

	for (i = 0; i < BLOCKS; i++)
		holds[i] = 1;
	connect(&rw, pd_rw_info, pd_rw_info_channel, pd_rw_requests, pd_rw_responses, pd_rw_data,
		pd_rw_data_size, pd_rw_control);
	connect(&ro, pd_ro_info, pd_ro_info_channel, pd_ro_requests, pd_ro_responses, pd_ro_data,
		pd_ro_data_size, pd_ro_control);
	ready(&rw, "rw");
	ready(&ro, "ro");
	if (rounds())
		totals();
	for (;;)
		pd_wait(PD_FOREVER);
}
