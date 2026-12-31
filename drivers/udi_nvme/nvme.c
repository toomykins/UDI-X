/*
 * drivers/udi_nvme/nvme.c -- UDI 1.01 PCI driver for NVM Express
 * controllers (PCIe transport): the controller core.  The namespaces are
 * presented to the OS by a separate front end (nvme_scsi.c: udi_scsi,
 * one target per namespace); nvme.h is the interface between the two.
 *
 * Written from the NVM Express Base Specification 1.4 / 2.0, the NVM
 * Command Set Specification and the NVMe over PCIe Transport
 * Specification.  No code from any other NVMe driver.  The register
 * script engine is udi_ehci's (itself udi_atl1e's).  Strict ISO C90, one
 * region.
 *
 * Bring-up (bind), every wait a udi_timer, never a spin:
 *   1. PCI identity (configuration space); the PCI binding owns the
 *      command register (memory decode, bus master).
 *   2. CAP, VS, CC, CSTS.  CAP.MPSMIN must allow 4 KiB pages, CAP.CSS
 *      the NVM command set.  CAP.TO bounds every CSTS.RDY wait.
 *   3. Disable: if enabled, wait for RDY 1 (a controller still coming
 *      up), clear CC.EN, wait for RDY 0.
 *   4. Admin queues (16 entries, one 4 KiB page each), INTMS = 1, CC =
 *      EN, MPS 4 KiB, NVM, round robin, IOSQES 6, IOCQES 4; wait for RDY.
 *   5. Identify Controller (MDTS, VWC, ONCS, NN), the active namespace
 *      list (CNS 02; 1..NN before NVMe 1.1), Identify Namespace for each.
 *      A namespace is presented if its format has no metadata and 512 B
 *      to 4 KiB blocks.
 *   6. Set Features Number of Queues (1 + 1), Create I/O CQ 1 (IEN,
 *      vector 0), Create I/O SQ 1.  One queue pair, NVME_IOQ_DEPTH (64)
 *      entries: the SQ is exactly one 4 KiB page.
 *   7. The write policy (below), the interrupt (INTx: the original host offers
 *      no MSI/MSI-X), a 10 ms tick, then the bind completes and one
 *      udi_scsi child per namespace is enumerated.
 *
 * Data: every command's data goes through the driver's own DMA pages
 * (NVME_DATA_PAGES, 4 KiB each; the original host's DMA objects are single pages):
 * written from the request's udi_buf_t before submission, copied back
 * after completion.  PRP1 is the first page, PRP2 the second or a PRP
 * list (128 bytes per command slot in one page).  A request larger than
 * MDTS or NVME_MAX_XFER_PAGES (64 KiB) runs as a sequence of commands.
 * A request waits (FIFO) for pages and a command slot.
 *
 * Interrupts: INTx has no status register on NVMe, so the preprocessing
 * claims the line when INTMS bit 0 is clear and sets it (the controller
 * then deasserts); the region drains both completion queues and rings
 * the head doorbells, and writes INTMC only if it found completions.  A
 * claim that finds nothing (a shared line, or an env that polls the ISR)
 * leaves the vector masked until the next submission or tick, so a
 * polled ISR costs one register read per poll, not a busy loop.  The
 * vector is unmasked on every submission and, while commands are out,
 * every tick; the tick drains the queues too, so a lost interrupt costs
 * 10 ms, and no interrupt at all still works.
 *
 * Recovery: a command past its deadline gets an Abort; if it has not
 * completed NVME_ABORT_GRACE_MS later (or the controller reports CSTS.CFS,
 * or an admin command times out) the controller is reset (CC.EN 0, the
 * whole bring-up from step 3 without the Identify) and every command it
 * dropped is resubmitted; the timed-out one at most NVME_MAX_RETRIES
 * times.  NVME_MAX_RESETS failed resets in a row, or all-ones registers
 * (the device is gone), fail every request from then on.
 *
 * Unbind: the children are gone first; the I/O queue pair is deleted,
 * then a normal shutdown (CC.SHN 01, CSTS.SHST 10 within RTD3E, at least
 * 5 s), INTMS, interrupt detach, bus unbind, and everything is freed.
 *
 * Writes: READ-ONLY unless the controller is QEMU's (PCI 1b36:0010), the
 * driver is built -DNVME_WRITE_ENABLE, or the instance attribute
 * %nvme_writes (ubit32 or boolean) is nonzero; the attribute also turns
 * writes off on QEMU.  The front end refuses writes with DATA PROTECT.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#include "nvme.h"

#ifndef NVME_TICK_MS
#define NVME_TICK_MS		10
#endif
#ifndef NVME_IO_TIMEOUT_MS
#define NVME_IO_TIMEOUT_MS	30000	/* when the front end gives none */
#endif
#ifndef NVME_ADM_TIMEOUT_MS
#define NVME_ADM_TIMEOUT_MS	10000
#endif
#ifndef NVME_ABORT_GRACE_MS
#define NVME_ABORT_GRACE_MS	3000
#endif
#ifndef NVME_SHN_MIN_MS
#define NVME_SHN_MIN_MS		5000
#endif
#ifndef NVME_MAX_RETRIES
#define NVME_MAX_RETRIES	2
#endif
#ifndef NVME_MAX_RESETS
#define NVME_MAX_RESETS		3
#endif
#define NVME_HEALTH_TICKS	100	/* CSTS check */

/* meta, ops and cb indices (udiprops.txt) */
#define NVME_META_BUS		1
#define NVME_META_SCSI		2
#define NVME_OPS_BUS		1
#define NVME_OPS_SCSI		2
#define NVME_OPS_IRQ		3
#define NVME_CB_BUS_BIND	1
#define NVME_CB_INTR		2
#define NVME_CB_INTR_EVENT	3
#define NVME_CB_INTR_DETACH	4
#define NVME_CB_GCB		5
#define NVME_NUM_INTR_EVENT_CBS	4

#define NO_REQ			0xFF

/* ---- small helpers ----------------------------------------------------- */

void
nvme_put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

udi_ubit32_t
nvme_get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | ((udi_ubit32_t)p[1] << 8) |
	       ((udi_ubit32_t)p[2] << 16) | ((udi_ubit32_t)p[3] << 24);
}

/* a dword the controller writes (completion entries): no caching */
static udi_ubit32_t
dev_get32(const udi_ubit8_t *p)
{
	const volatile udi_ubit8_t *v = p;

	return (udi_ubit32_t)v[0] | ((udi_ubit32_t)v[1] << 8) |
	       ((udi_ubit32_t)v[2] << 16) | ((udi_ubit32_t)v[3] << 24);
}

static udi_ubit32_t
ms_ticks(udi_ubit32_t ms)
{
	return (ms + NVME_TICK_MS - 1) / NVME_TICK_MS + 1;
}

/* t reached (wrap-safe) */
static int
tick_reached(nvme_rdata_t *rd, udi_ubit32_t t)
{
	return (udi_ubit32_t)(rd->ticks - t) < 0x80000000UL;
}

/* ASCII field of Identify data, trailing blanks dropped */
static void
id_string(char *out, const udi_ubit8_t *f, int n)
{
	int i;

	while (n > 0 && (f[n - 1] == ' ' || f[n - 1] == 0))
		n--;
	for (i = 0; i < n; i++)
		out[i] = (f[i] >= 0x20 && f[i] < 0x7F) ? (char)f[i] : '?';
	out[n] = 0;
}

static int
pages_free_count(nvme_rdata_t *rd)
{
	udi_ubit32_t m = rd->pgfree;
	int n = 0;

	while (m != 0) {
		m &= m - 1;
		n++;
	}
	return n;
}

/* ---- register script engine (udi_ehci's) ---------------------------------
 *
 * A script is a list of 16-byte entries {op, offset, a, b} in eng.mem
 * that one PIO transaction list interprets: register writes, reads (the
 * value lands in the entry's a), RMW, and POLL ([off] & a) == b, which
 * gives back to the region (a 1 ms timer) between rounds of reads, for
 * at most poll_ms rounds.
 */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8

#define VM_HDR		16
#define VM_MAXENT	24
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	4	/* register reads per poll round */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

/*
 * Doorbells (and INTMC): mem holds {offset, value} pairs, offset 0 ends
 * the list (0 is CAP, never written).
 */
static udi_pio_trans_t db_list[] = {
	IMM(R6, 0),
	LABEL(1),
	LDM(R6, R1),
	SKIPNZ(R1), ENDI(0),
	ADDI(R6, 4), LDM(R6, R2), ADDI(R6, 4),
	{ UDI_PIO_OUT_IND + R2, B4, R1 },
	BR(1)
};

/*
 * Interrupt preprocessing.  Label 0 arms (no event).  Labels 1-3 read
 * INTMS: all ones (gone) or bit 0 already set (our vector is masked, so
 * the line is not ours) is UNCLAIMED; else INTMS = 1 masks the vector,
 * the controller deasserts, and the event goes to the region (which
 * drains the queues and writes INTMC).
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R1, NVME_INTMS),
	IMM(R0, 0),
	{ UDI_PIO_IN_IND + R0, B4, R1 },
	MOV(R2, R0), ADDI(R2, 1),
	SKIPNZ(R2), BR(9),			/* ~0: gone */
	MOV(R2, R0), { UDI_PIO_AND_IMM + R2, B4, 1 },
	SKIPZ(R2), BR(9),			/* masked: not ours */
	IMM(R0, 1),
	{ UDI_PIO_OUT_IND + R0, B4, R1 },	/* INTMS = 1 */
	IMM(R1, 1),
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static void
s_begin(nvme_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(nvme_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAXENT - 1);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))

static udi_ubit32_t
s_val(nvme_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	nvme_rdata_t *rd = gcb->context;
	nvme_eng_t *e = &rd->eng;

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(nvme_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	nvme_rdata_t *rd = gcb->context;
	nvme_eng_t *e = &rd->eng;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		eng_wait(e, e->mem[e->mem[0] / 4 - 2]);
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (e->poll_ms > 0) {
			e->poll_ms--;
			e->mem[0] -= 16;		/* re-run that poll */
			eng_wait(e, 1);
			return;
		}
		e->timed_out = TRUE;
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("nvme: register script failed (%d)\n",
				 (int)result);
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* run the built script; done(rd, status) when finished */
static void
eng_run(nvme_rdata_t *rd, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	nvme_eng_done_t *done)
{
	nvme_eng_t *e = &rd->eng;

	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->timed_out = FALSE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- doorbells -------------------------------------------------------- */

static void db_flush(nvme_rdata_t *rd);
static void teardown_finish(nvme_rdata_t *rd);
static void stop_continue(nvme_rdata_t *rd);

static void
db_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t res)
{
	nvme_rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)res;
	rd->db_busy = FALSE;
	if (rd->free_wait) {
		rd->free_wait = FALSE;
		teardown_finish(rd);
		return;
	}
	if (rd->db_again) {
		rd->db_again = FALSE;
		db_flush(rd);
	}
}

/* write every dirty doorbell (and INTMC), in that order */
static void
db_flush(nvme_rdata_t *rd)
{
	udi_ubit32_t *m = rd->db_mem;
	int n = 0;

	if (rd->db_busy) {
		rd->db_again = TRUE;
		return;
	}
	if (rd->gone || rd->pg == NULL || m == NULL) {
		rd->db_asq = rd->db_iosq = rd->db_acq = rd->db_iocq = FALSE;
		rd->db_unmask = FALSE;
		return;
	}
	if (rd->db_asq) {
		m[n++] = NVME_SQ_TDBL(0, rd->dstrd);
		m[n++] = rd->asq_tail;
	}
	if (rd->db_iosq) {
		m[n++] = NVME_SQ_TDBL(1, rd->dstrd);
		m[n++] = rd->iosq_tail;
	}
	if (rd->db_acq) {
		m[n++] = NVME_CQ_HDBL(0, rd->dstrd);
		m[n++] = rd->acq_head;
	}
	if (rd->db_iocq) {
		m[n++] = NVME_CQ_HDBL(1, rd->dstrd);
		m[n++] = rd->iocq_head;
	}
	if (rd->db_unmask && rd->intr_attached) {
		m[n++] = NVME_INTMC;
		m[n++] = 1;
	}
	rd->db_asq = rd->db_iosq = rd->db_acq = rd->db_iocq = FALSE;
	rd->db_unmask = FALSE;
	if (n == 0)
		return;
	m[n] = 0;
	/* entries and data before the doorbell */
	udi_dma_mem_barrier(rd->pg[PG_ASQ].dmah);
	rd->db_busy = TRUE;
	udi_pio_trans(db_done, rd->db_gcb, rd->dbh, 0, NULL, m);
}

/* ---- pages and slots ------------------------------------------------------ */

static udi_ubit8_t *
pg_va(nvme_rdata_t *rd, int i)
{
	return rd->pg[i].va;
}

static void
put_bus(udi_ubit8_t *p, nvme_rdata_t *rd, int i, udi_ubit32_t off)
{
	nvme_put32(p, rd->pg[i].bus_lo + off);
	nvme_put32(p + 4, rd->pg[i].bus_hi);
}

static void
pages_free(nvme_rdata_t *rd, nvme_req_t *r)
{
	int i;

	for (i = 0; i < r->npg; i++)
		rd->pgfree |= 1UL << r->pg[i];
	r->npg = 0;
}

static int
pages_take(nvme_rdata_t *rd, nvme_req_t *r, int n)
{
	int i, k = 0;

	if (pages_free_count(rd) < n)
		return 0;
	for (i = 0; i < NVME_DATA_PAGES && k < n; i++)
		if (rd->pgfree & (1UL << i)) {
			rd->pgfree &= ~(1UL << i);
			r->pg[k++] = (udi_ubit8_t)i;
		}
	r->npg = (udi_ubit8_t)n;
	return 1;
}

static int
slot_limit(nvme_rdata_t *rd)
{
	int n = rd->ioq_depth - 1;

	return n < NVME_NSLOT ? n : NVME_NSLOT;
}

static void
slot_take(nvme_rdata_t *rd, nvme_req_t *r)
{
	int s;

	for (s = 0; s < NVME_NSLOT; s++)
		if (rd->slot_req[s] == NO_REQ)
			break;
	udi_assert(s < NVME_NSLOT);
	rd->slot_req[s] = (udi_ubit8_t)(r - rd->req);
	rd->slot_gen[s] = (udi_ubit8_t)((rd->slot_gen[s] + 1) & 0xFF);
	rd->nslot++;
	r->slot = (udi_ubit8_t)s;
	r->cid = (udi_ubit16_t)(((udi_ubit16_t)rd->slot_gen[s] << 6) | s);
}

static void
slot_free(nvme_rdata_t *rd, nvme_req_t *r)
{
	if (r->slot == NO_REQ)
		return;
	rd->slot_req[r->slot] = NO_REQ;
	rd->nslot--;
	r->slot = NO_REQ;
}

/* ---- requests --------------------------------------------------------------- */

static void rq_kick(nvme_rdata_t *rd);
static void ctrl_reset(nvme_rdata_t *rd, const char *why);

int
nvme_ready(nvme_rdata_t *rd)
{
	return rd->cstate == C_LIVE || rd->cstate == C_RESET;
}

nvme_req_t *
nvme_req_get(nvme_rdata_t *rd, udi_scsi_io_cb_t *io, int ns)
{
	nvme_req_t *r;
	int i;

	for (i = 0; i < NVME_NREQ; i++)
		if (rd->req[i].state == R_FREE)
			break;
	if (i == NVME_NREQ)
		return NULL;
	r = &rd->req[i];
	udi_memset(r, 0, sizeof *r);
	r->state = R_FE;
	r->ns = (udi_ubit8_t)ns;
	r->next = NO_REQ;
	r->slot = NO_REQ;
	r->io = io;
	rd->ns[ns].active++;
	return r;
}

udi_ubit8_t *
nvme_req_resp(nvme_rdata_t *rd, nvme_req_t *r)
{
	return rd->resp + (r - rd->req) * NVME_RESP_LEN;
}

void
nvme_req_put(nvme_rdata_t *rd, nvme_req_t *r)
{
	nvme_ns_t *ns = &rd->ns[r->ns];

	udi_assert(r->npg == 0 && r->slot == NO_REQ);
	r->state = R_FREE;
	r->io = NULL;
	if (ns->active > 0 && --ns->active == 0 && ns->unbind_cb != NULL)
		nvme_fe_ns_quiet(rd, r->ns);
	nvme_fe_req_freed(rd);
	if (rd->unbind_mgmt != NULL)
		stop_continue(rd);
}

/* the request whose front-end cb is io */
static nvme_req_t *
req_of_io(nvme_rdata_t *rd, udi_scsi_io_cb_t *io)
{
	int i;

	for (i = 0; i < NVME_NREQ; i++)
		if (rd->req[i].state != R_FREE && rd->req[i].io == io)
			return &rd->req[i];
	return NULL;
}

static void
req_finish(nvme_rdata_t *rd, nvme_req_t *r, nvme_status_t st)
{
	pages_free(rd, r);
	slot_free(rd, r);
	r->state = R_FE;
	if (st != NVME_ST_OK)
		rd->n_errors++;
	r->done(rd, r, st);
}

/* resource queue (FIFO of requests waiting for pages and a slot) */
static void
rq_add(nvme_rdata_t *rd, nvme_req_t *r)
{
	udi_ubit8_t i = (udi_ubit8_t)(r - rd->req);

	r->state = R_WAIT;
	r->next = NO_REQ;
	if (rd->rq_head == NO_REQ)
		rd->rq_head = i;
	else
		rd->req[rd->rq_tail].next = i;
	rd->rq_tail = i;
}

static nvme_status_t
dead_status(nvme_rdata_t *rd)
{
	return rd->gone ? NVME_ST_GONE :
	       rd->unbind_mgmt != NULL ? NVME_ST_ABORTED : NVME_ST_HW;
}

/* the SQ entry for r's current chunk */
static void
submit(nvme_rdata_t *rd, nvme_req_t *r)
{
	udi_ubit8_t *e = pg_va(rd, PG_IOSQ) + rd->iosq_tail * NVME_SQE_SIZE;
	int i;

	slot_take(rd, r);
	udi_memset(e, 0, NVME_SQE_SIZE);
	nvme_put32(e + 4 * SQE_CDW0, r->opc | ((udi_ubit32_t)r->cid << 16));
	nvme_put32(e + 4 * SQE_NSID, rd->ns[r->ns].nsid);
	if (r->npg > 0)
		put_bus(e + 4 * SQE_PRP1, rd, PG_DATA + r->pg[0], 0);
	if (r->npg == 2)
		put_bus(e + 4 * SQE_PRP2, rd, PG_DATA + r->pg[1], 0);
	else if (r->npg > 2) {
		udi_ubit8_t *l = pg_va(rd, PG_PRP) + r->slot * NVME_PRP_STRIDE;

		for (i = 1; i < r->npg; i++)
			put_bus(l + 8 * (i - 1), rd, PG_DATA + r->pg[i], 0);
		put_bus(e + 4 * SQE_PRP2, rd, PG_PRP,
			(udi_ubit32_t)r->slot * NVME_PRP_STRIDE);
	}
	switch (r->opc) {
	case NVME_CMD_READ:
	case NVME_CMD_WRITE:
		nvme_put32(e + 4 * SQE_CDW10, r->slba_lo);
		nvme_put32(e + 4 * (SQE_CDW10 + 1), r->slba_hi);
		nvme_put32(e + 4 * (SQE_CDW10 + 2),
			   (r->c_nlb - 1) | r->rw_flags);
		break;
	default:
		nvme_put32(e + 4 * SQE_CDW10, r->cdw10);
		nvme_put32(e + 4 * (SQE_CDW10 + 1), r->cdw11);
		break;
	}
	rd->iosq_tail = (udi_ubit16_t)((rd->iosq_tail + 1) % rd->ioq_depth);
	rd->db_iosq = TRUE;
	rd->db_unmask = TRUE;
	r->state = R_HW;
	r->timed_out = FALSE;
	r->abort_sent = FALSE;
	r->deadline = rd->ticks + ms_ticks(r->timeout_ms);
	rd->n_cmds++;
}

/*
 * Start r's next chunk if pages and a slot are free.  A request that
 * still holds its pages (resubmission) only needs a slot.  0: wait.
 */
static int
chunk_start(nvme_rdata_t *rd, nvme_req_t *r)
{
	nvme_ns_t *ns = &rd->ns[r->ns];
	udi_ubit32_t nlb = 0, bytes, max, n, i;
	int npg;

	if (rd->nslot >= slot_limit(rd))
		return 0;
	if (r->npg == 0) {
		if (r->opc == NVME_CMD_READ || r->opc == NVME_CMD_WRITE) {
			max = (udi_ubit32_t)rd->max_pages *
				(NVME_PAGE >> ns->lba_shift);
			if (max > 65536UL)
				max = 65536UL;
			nlb = r->nlb_left < max ? r->nlb_left : max;
			bytes = nlb << ns->lba_shift;
		} else
			bytes = r->fill != NULL ? r->out_bytes : 0;
		npg = (int)((bytes + NVME_PAGE - 1) / NVME_PAGE);
		if (npg > 0 && !pages_take(rd, r, npg))
			return 0;
		r->c_nlb = nlb;
		r->c_bytes = bytes;
		if (r->dir == NVME_DIR_OUT && bytes > 0) {
			if (r->fill != NULL) {
				udi_memset(pg_va(rd, PG_DATA + r->pg[0]), 0,
					   NVME_PAGE);
				r->fill(rd, r, pg_va(rd, PG_DATA + r->pg[0]));
			} else
				for (i = 0; i < (udi_ubit32_t)npg; i++) {
					n = bytes - i * NVME_PAGE;
					if (n > NVME_PAGE)
						n = NVME_PAGE;
					udi_buf_read(r->io->data_buf,
						     r->buf_off + i * NVME_PAGE,
						     n, pg_va(rd, PG_DATA +
							      r->pg[i]));
				}
		}
	}
	submit(rd, r);
	return 1;
}

/* start what the resources allow, in order; fail all if dead */
static void
rq_kick(nvme_rdata_t *rd)
{
	nvme_req_t *r;
	int started = 0;

	if (rd->kicking)
		return;		/* nested (a done callback): the outer loop */
	rd->kicking = TRUE;
	while (rd->rq_head != NO_REQ) {
		r = &rd->req[rd->rq_head];
		if (rd->cstate == C_DEAD) {
			rd->rq_head = r->next;
			req_finish(rd, r, dead_status(rd));
			continue;
		}
		if (rd->cstate != C_LIVE && rd->cstate != C_STOP)
			break;
		if (!rd->ioq_up || !chunk_start(rd, r))
			break;
		rd->rq_head = r->next;
		started = 1;
	}
	rd->kicking = FALSE;
	if (started)
		db_flush(rd);
}

void
nvme_req_io(nvme_rdata_t *rd, nvme_req_t *r)
{
	r->retries = 0;
	r->npg = 0;
	r->slot = NO_REQ;
	if (r->timeout_ms == 0)
		r->timeout_ms = NVME_IO_TIMEOUT_MS;
#ifdef NVME_IO_TIMEOUT_MAX_MS
	if (r->timeout_ms > NVME_IO_TIMEOUT_MAX_MS)
		r->timeout_ms = NVME_IO_TIMEOUT_MAX_MS;
#endif
	if (r->opc != NVME_CMD_READ && r->opc != NVME_CMD_WRITE)
		r->nlb_left = 0;
	rq_add(rd, r);
	rq_kick(rd);
}

static void copy_next(nvme_rdata_t *rd, nvme_req_t *r);

/* the chunk is done (and copied out): the next one, or the end */
static void
chunk_advance(nvme_rdata_t *rd, nvme_req_t *r)
{
	udi_ubit32_t lo;

	pages_free(rd, r);
	r->buf_off += r->c_bytes;
	if (r->opc == NVME_CMD_READ || r->opc == NVME_CMD_WRITE) {
		lo = r->slba_lo + r->c_nlb;
		r->slba_hi += lo < r->slba_lo;
		r->slba_lo = lo;
		r->nlb_left -= r->c_nlb;
	}
	if (r->nlb_left > 0) {
		rq_add(rd, r);
		rq_kick(rd);
		return;
	}
	req_finish(rd, r, NVME_ST_OK);
	rq_kick(rd);
}

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	nvme_rdata_t *rd = ((nvme_chan_t *)gcb->context)->rd;
	nvme_req_t *r = req_of_io(rd, io);

	io->data_buf = new_buf;
	udi_assert(r != NULL && r->state == R_COPY);
	copy_next(rd, r);
}

/* read data from the pages into the request's buffer, a page a call */
static void
copy_next(nvme_rdata_t *rd, nvme_req_t *r)
{
	udi_ubit32_t done = (udi_ubit32_t)r->copy_i * NVME_PAGE, n;
	udi_ubit8_t k;

	if (done >= r->c_bytes) {
		chunk_advance(rd, r);
		return;
	}
	n = r->c_bytes - done;
	if (n > NVME_PAGE)
		n = NVME_PAGE;
	k = r->copy_i++;
	udi_buf_write(copy_done, UDI_GCB(r->io), pg_va(rd, PG_DATA + r->pg[k]),
		      n, r->io->data_buf, r->buf_off + done, n,
		      UDI_NULL_BUF_PATH);
}

/* a completion for an I/O command */
static void
io_complete(nvme_rdata_t *rd, nvme_req_t *r, nvme_status_t st,
	    udi_ubit32_t dw0)
{
	slot_free(rd, r);
	r->dw0 = dw0;
	if (st == ((NVME_SCT_GENERIC << 8) | NVME_SC_ABORT_REQ) &&
	    r->timed_out) {
		/* our Abort took it: try again, holding its pages */
		if (r->retries++ < NVME_MAX_RETRIES) {
			udi_debug_printf("nvme: cid %u aborted after a "
					 "timeout: retry %u\n", (unsigned)r->cid,
					 (unsigned)r->retries);
			rq_add(rd, r);
			rq_kick(rd);
			return;
		}
		st = NVME_ST_TIMEOUT;
	}
	if (st != NVME_ST_OK) {
		req_finish(rd, r, st);
		rq_kick(rd);
		return;
	}
	rd->resets = 0;
	if (r->dir == NVME_DIR_IN && r->c_bytes > 0) {
		r->state = R_COPY;
		r->copy_i = 0;
		copy_next(rd, r);
		return;
	}
	chunk_advance(rd, r);
}

/* ---- admin commands ---------------------------------------------------------- */

static void
adm_submit(nvme_rdata_t *rd, udi_ubit8_t opc, udi_ubit32_t nsid, int prp_pg,
	   udi_ubit32_t cdw10, udi_ubit32_t cdw11, nvme_adm_done_t *done)
{
	udi_ubit8_t *e = pg_va(rd, PG_ASQ) + rd->asq_tail * NVME_SQE_SIZE;

	udi_assert(!rd->adm_busy);
	rd->adm_cid = (udi_ubit16_t)((rd->adm_cid + 1) & 0x7FFF);
	udi_memset(e, 0, NVME_SQE_SIZE);
	nvme_put32(e + 4 * SQE_CDW0, opc | ((udi_ubit32_t)rd->adm_cid << 16));
	nvme_put32(e + 4 * SQE_NSID, nsid);
	if (prp_pg >= 0)
		put_bus(e + 4 * SQE_PRP1, rd, prp_pg, 0);
	nvme_put32(e + 4 * SQE_CDW10, cdw10);
	nvme_put32(e + 4 * (SQE_CDW10 + 1), cdw11);
	rd->asq_tail = (udi_ubit16_t)((rd->asq_tail + 1) % NVME_AQ_DEPTH);
	rd->db_asq = TRUE;
	rd->db_unmask = TRUE;
	rd->adm_busy = TRUE;
	rd->adm_done = done;
	rd->adm_deadline = rd->ticks + ms_ticks(NVME_ADM_TIMEOUT_MS);
	db_flush(rd);
}

/* ---- completion queues --------------------------------------------------------- */

static nvme_status_t
cqe_status(udi_ubit32_t dw3)
{
	return (nvme_status_t)((CQE_SCT(dw3) << 8) | CQE_SC(dw3));
}

/* drain both completion queues; the number of entries taken */
static int
cq_scan(nvme_rdata_t *rd)
{
	udi_ubit8_t *q, *c;
	udi_ubit32_t dw0, dw3;
	udi_ubit16_t cid, s;
	nvme_adm_done_t *f;
	nvme_req_t *r;
	int n, taken = 0;

	if (rd->gone || rd->pg == NULL)
		return 0;
	udi_dma_mem_barrier(rd->pg[PG_ACQ].dmah);
	/* admin */
	q = pg_va(rd, PG_ACQ);
	for (n = 0; n < NVME_AQ_DEPTH; n++) {
		c = q + rd->acq_head * NVME_CQE_SIZE;
		dw3 = dev_get32(c + 4 * CQE_STATUS);
		if (((dw3 & CQE_P) != 0) != (rd->acq_phase != 0))
			break;
		dw0 = dev_get32(c + 4 * CQE_DW0);
		if (++rd->acq_head == NVME_AQ_DEPTH) {
			rd->acq_head = 0;
			rd->acq_phase ^= 1;
		}
		rd->db_acq = TRUE;
		taken++;
		cid = (udi_ubit16_t)(dw3 & 0xFFFF);
		if (!rd->adm_busy || cid != rd->adm_cid) {
			udi_debug_printf("nvme: stray admin completion, cid "
					 "%u\n", (unsigned)cid);
			continue;
		}
		rd->adm_busy = FALSE;
		f = rd->adm_done;
		rd->adm_done = NULL;
		if (f != NULL)
			f(rd, cqe_status(dw3), dw0);
		if (rd->pg == NULL)
			return taken;	/* freed by an unbind finishing */
	}
	/* I/O */
	if (rd->ioq_up) {
		q = pg_va(rd, PG_IOCQ);
		for (n = 0; n < rd->ioq_depth; n++) {
			c = q + rd->iocq_head * NVME_CQE_SIZE;
			dw3 = dev_get32(c + 4 * CQE_STATUS);
			if (((dw3 & CQE_P) != 0) != (rd->iocq_phase != 0))
				break;
			dw0 = dev_get32(c + 4 * CQE_DW0);
			if (++rd->iocq_head == rd->ioq_depth) {
				rd->iocq_head = 0;
				rd->iocq_phase ^= 1;
			}
			rd->db_iocq = TRUE;
			taken++;
			cid = (udi_ubit16_t)(dw3 & 0xFFFF);
			s = (udi_ubit16_t)(cid & 0x3F);
			if (s >= NVME_NSLOT || rd->slot_req[s] == NO_REQ ||
			    rd->req[rd->slot_req[s]].cid != cid ||
			    rd->req[rd->slot_req[s]].state != R_HW) {
				udi_debug_printf("nvme: stray completion, cid "
						 "%u\n", (unsigned)cid);
				continue;
			}
			r = &rd->req[rd->slot_req[s]];
			io_complete(rd, r, cqe_status(dw3), dw0);
			if (!rd->ioq_up)
				break;	/* a reset began */
		}
	}
	db_flush(rd);
	return taken;
}

/* ---- bring-up, reset and shutdown steps ------------------------------------------ */

enum {
	S_IDLE, S_PCI, S_CAP, S_DIS_RDY, S_DISABLE, S_ENABLE, S_IDCTRL,
	S_NSLIST, S_IDNS, S_NQ, S_MKCQ, S_MKSQ, S_ATTR, S_INTR, S_HEALTH,
	S_DELSQ, S_DELCQ, S_SHN, S_DETACH, S_UNBIND, S_CAP_DB
};

static void step(nvme_rdata_t *rd, udi_status_t st);
static void adm_step(nvme_rdata_t *rd, nvme_status_t st, udi_ubit32_t dw0);
static void bind_fail(nvme_rdata_t *rd, const char *why);
static void ctrl_dead(nvme_rdata_t *rd, const char *why);
static void teardown(nvme_rdata_t *rd);
static void reset_done(nvme_rdata_t *rd);
static void intr_start(nvme_rdata_t *rd);

static udi_ubit32_t
cc_config(void)
{
	return NVME_CC_CSS_NVM | NVME_CC_MPS(0) | NVME_CC_AMS_RR |
	       NVME_CC_IOSQES(NVME_SQES_LOG) | NVME_CC_IOCQES(NVME_CQES_LOG);
}

/* bring-up, reset or stop failed at step `why` */
static void
init_fail(nvme_rdata_t *rd, const char *why)
{
	rd->step = S_IDLE;
	if (!rd->bind_done) {
		bind_fail(rd, why);
		return;
	}
	if (rd->cstate == C_STOP) {
		/* the queues may still exist: shut down regardless */
		udi_debug_printf("nvme: stop: %s\n", why);
		rd->ioq_up = FALSE;
		rd->step = S_SHN;
		step(rd, UDI_OK);
		return;
	}
	if (rd->gone || rd->resets >= NVME_MAX_RESETS) {
		ctrl_dead(rd, why);
		return;
	}
	udi_debug_printf("nvme: reset failed: %s; again\n", why);
	rd->cstate = C_LIVE;	/* so ctrl_reset runs */
	ctrl_reset(rd, why);
}

/* step S_CAP: read the controller's capabilities and state */
static void
start_cap(nvme_rdata_t *rd)
{
	nvme_eng_t *e = &rd->eng;

	rd->step = S_CAP;
	s_begin(e);
	R32(e, NVME_CAP_LO);
	R32(e, NVME_CAP_HI);
	R32(e, NVME_VS);
	R32(e, NVME_CC);
	R32(e, NVME_CSTS);
	eng_run(rd, rd->vm, 0, step);
}

/* the doorbell handle is mapped: on with S_CAP */
static void
db_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	nvme_rdata_t *rd = gcb->context;

	rd->dbh = h;
	rd->step = S_CAP_DB;
	step(rd, UDI_OK);
}

/* program the admin queues and set CC.EN */
static void
start_enable(nvme_rdata_t *rd)
{
	nvme_eng_t *e = &rd->eng;

	udi_memset(pg_va(rd, PG_ACQ), 0, NVME_PAGE);
	udi_memset(pg_va(rd, PG_ASQ), 0, NVME_PAGE);
	rd->asq_tail = rd->acq_head = 0;
	rd->acq_phase = 1;
	rd->adm_busy = FALSE;
	rd->adm_done = NULL;
	rd->step = S_ENABLE;
	s_begin(e);
	W32(e, NVME_INTMS, 1);
	W32(e, NVME_AQA, (NVME_AQ_DEPTH - 1) |
	    ((udi_ubit32_t)(NVME_AQ_DEPTH - 1) << 16));
	W32(e, NVME_ASQ_LO, rd->pg[PG_ASQ].bus_lo);
	W32(e, NVME_ASQ_HI, rd->pg[PG_ASQ].bus_hi);
	W32(e, NVME_ACQ_LO, rd->pg[PG_ACQ].bus_lo);
	W32(e, NVME_ACQ_HI, rd->pg[PG_ACQ].bus_hi);
	udi_dma_mem_barrier(rd->pg[PG_ACQ].dmah);
	W32(e, NVME_CC, cc_config() | NVME_CC_EN);
	POLL(e, NVME_CSTS, NVME_CSTS_RDY | NVME_CSTS_CFS, NVME_CSTS_RDY);
	R32(e, NVME_CSTS);
	eng_run(rd, rd->vm, rd->to_ms, step);
}

static void
parse_idctrl(nvme_rdata_t *rd)
{
	const udi_ubit8_t *d = pg_va(rd, PG_ID);
	udi_ubit8_t mdts = d[IDC_MDTS];

	rd->vid = (udi_ubit16_t)(d[IDC_VID] | (d[IDC_VID + 1] << 8));
	id_string(rd->sn, d + IDC_SN, 20);
	id_string(rd->mn, d + IDC_MN, 40);
	id_string(rd->fr, d + IDC_FR, 8);
	rd->nn = nvme_get32(d + IDC_NN);
	rd->oncs = (udi_ubit16_t)(d[IDC_ONCS] | (d[IDC_ONCS + 1] << 8));
	rd->vwc = d[IDC_VWC] & 1;
	rd->rtd3e = nvme_get32(d + IDC_RTD3E);
	rd->max_pages = NVME_MAX_XFER_PAGES;
	if (mdts != 0 && mdts < 5 && (1U << mdts) < rd->max_pages)
		rd->max_pages = (udi_ubit8_t)(1U << mdts);
	udi_debug_printf("nvme: %04x \"%s\" sn \"%s\" fw \"%s\", NVMe "
			 "%u.%u, %u namespace%s, MDTS %u, %s%s\n",
			 (unsigned)rd->vid, rd->mn, rd->sn, rd->fr,
			 (unsigned)(rd->vs >> 16),
			 (unsigned)((rd->vs >> 8) & 0xFF), (unsigned)rd->nn,
			 rd->nn == 1 ? "" : "s", (unsigned)mdts,
			 rd->vwc ? "write cache" : "no write cache",
			 (rd->oncs & NVME_ONCS_DSM) ? ", DSM" : "");
}

/* Identify Namespace in PG_ID: present it if usable */
static void
parse_idns(nvme_rdata_t *rd, udi_ubit32_t nsid)
{
	const udi_ubit8_t *d = pg_va(rd, PG_ID);
	nvme_ns_t *ns = &rd->ns[rd->nns];
	udi_ubit32_t lbaf, lo, hi;
	unsigned fmt, ms, lbads;

	lo = nvme_get32(d + IDN_NSZE);
	hi = nvme_get32(d + IDN_NSZE + 4);
	fmt = d[IDN_FLBAS] & 0x0F;
	if (fmt > d[IDN_NLBAF])
		fmt = 0;
	lbaf = nvme_get32(d + IDN_LBAF + 4 * fmt);
	ms = (unsigned)(lbaf & 0xFFFF);
	lbads = (unsigned)((lbaf >> 16) & 0xFF);
	if ((lo == 0 && hi == 0) || ms != 0 || lbads < 9 || lbads > 12) {
		udi_debug_printf("nvme: namespace %u not presented (size "
				 "%u%s, %u-byte metadata, 2^%u-byte blocks)\n",
				 (unsigned)nsid, (unsigned)lo,
				 hi ? "+" : "", ms, lbads);
		return;
	}
	udi_memset(ns, 0, sizeof *ns);
	ns->nsid = nsid;
	ns->blocks_lo = lo;
	ns->blocks_hi = hi;
	ns->lba_shift = (udi_ubit8_t)lbads;
	ns->dlfeat = d[IDN_DLFEAT];
	udi_memcpy(ns->nguid, d + IDN_NGUID, 16);
	udi_memcpy(ns->eui64, d + IDN_EUI64, 8);
	udi_debug_printf("nvme: namespace %u: %u%s blocks of %u bytes\n",
			 (unsigned)nsid, (unsigned)lo, hi ? " (+hi)" : "",
			 1U << lbads);
	rd->nns++;
}

/* the next admin command of the bring-up, from rd->step */
static void
adm_next(nvme_rdata_t *rd)
{
	udi_ubit32_t depth = rd->ioq_depth - 1UL;

	switch (rd->step) {
	case S_IDCTRL:
		adm_submit(rd, NVME_ADM_IDENTIFY, 0, PG_ID, NVME_CNS_CTRL, 0,
			   adm_step);
		return;
	case S_NSLIST:
		adm_submit(rd, NVME_ADM_IDENTIFY, 0, PG_ID, NVME_CNS_ACTIVE_NS,
			   0, adm_step);
		return;
	case S_IDNS:
		adm_submit(rd, NVME_ADM_IDENTIFY, rd->nsids[rd->id_i], PG_ID,
			   NVME_CNS_NS, 0, adm_step);
		return;
	case S_NQ:
		adm_submit(rd, NVME_ADM_SET_FEATURES, 0, -1,
			   NVME_FEAT_NUM_QUEUES, 0, adm_step);
		return;
	case S_MKCQ:
		udi_memset(pg_va(rd, PG_IOCQ), 0, NVME_PAGE);
		rd->iocq_head = 0;
		rd->iocq_phase = 1;
		adm_submit(rd, NVME_ADM_CREATE_CQ, 0, PG_IOCQ, 1 | depth << 16,
			   NVME_Q_PC | NVME_CQ_IEN, adm_step);
		return;
	case S_MKSQ:
		rd->iosq_tail = 0;
		adm_submit(rd, NVME_ADM_CREATE_SQ, 0, PG_IOSQ, 1 | depth << 16,
			   NVME_Q_PC | (1UL << 16), adm_step);
		return;
	case S_DELSQ:
		adm_submit(rd, NVME_ADM_DELETE_SQ, 0, -1, 1, 0, adm_step);
		return;
	case S_DELCQ:
		adm_submit(rd, NVME_ADM_DELETE_CQ, 0, -1, 1, 0, adm_step);
		return;
	default:
		return;
	}
}

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	nvme_rdata_t *rd = gcb->context;
	const char *why;

#ifdef NVME_WRITE_ENABLE
	rd->writable = TRUE;
	why = "build -DNVME_WRITE_ENABLE";
#else
	rd->writable = rd->is_qemu;
	why = rd->is_qemu ? "QEMU's controller" : "default";
#endif
	if ((type == UDI_ATTR_UBIT32 && len == 4) ||
	    (type == UDI_ATTR_BOOLEAN && len >= 1)) {
		rd->writable = type == UDI_ATTR_UBIT32 ? rd->attr_val != 0 :
			*(udi_ubit8_t *)&rd->attr_val != 0;
		why = "instance attribute %nvme_writes";
	}
	udi_debug_printf("nvme: %s (%s)\n", rd->writable ? "WRITES ALLOWED" :
			 "read-only", why);
	rd->step = S_INTR;
	intr_start(rd);
}

/* the bring-up (or reset) reached a live I/O queue pair */
static void
ioq_live(nvme_rdata_t *rd)
{
	rd->ioq_up = TRUE;
	if (rd->bind_done) {
		reset_done(rd);
		return;
	}
	rd->step = S_ATTR;
	rd->attr_val = 0;
	udi_instance_attr_get(attr_got, rd->attr_gcb, "%nvme_writes", 0,
			      &rd->attr_val, sizeof rd->attr_val);
}

/* admin command of a step finished */
static void
adm_step(nvme_rdata_t *rd, nvme_status_t st, udi_ubit32_t dw0)
{
	const udi_ubit8_t *d;
	udi_ubit32_t v;
	int i;

	switch (rd->step) {
	case S_IDCTRL:
		if (st != NVME_ST_OK) {
			init_fail(rd, "Identify Controller");
			return;
		}
		parse_idctrl(rd);
		rd->id_i = 0;
		if (rd->vs >= 0x00010100UL) {
			rd->step = S_NSLIST;
		} else {
			for (i = 0; i < NVME_MAX_NS &&
			     (udi_ubit32_t)i < rd->nn; i++)
				rd->nsids[i] = (udi_ubit32_t)i + 1;
			for (; i < NVME_MAX_NS; i++)
				rd->nsids[i] = 0;
			rd->step = rd->nsids[0] ? S_IDNS : S_NQ;
		}
		adm_next(rd);
		return;
	case S_NSLIST:
		if (st != NVME_ST_OK) {
			init_fail(rd, "Identify active namespace list");
			return;
		}
		d = pg_va(rd, PG_ID);
		for (i = 0; i < NVME_MAX_NS; i++) {
			v = nvme_get32(d + 4 * i);
			rd->nsids[i] = v;
			if (v == 0)
				break;
		}
		for (; i < NVME_MAX_NS; i++)
			rd->nsids[i] = 0;
		if (nvme_get32(d + 4 * NVME_MAX_NS) != 0)
			udi_debug_printf("nvme: more than %d namespaces: the "
					 "rest are not presented\n",
					 NVME_MAX_NS);
		rd->step = rd->nsids[0] ? S_IDNS : S_NQ;
		if (rd->step == S_NQ)
			udi_debug_printf("nvme: no active namespace\n");
		adm_next(rd);
		return;
	case S_IDNS:
		if (st != NVME_ST_OK)
			udi_debug_printf("nvme: Identify namespace %u failed "
					 "(0x%03x)\n",
					 (unsigned)rd->nsids[rd->id_i],
					 (unsigned)st);
		else
			parse_idns(rd, rd->nsids[rd->id_i]);
		if (++rd->id_i < NVME_MAX_NS && rd->nsids[rd->id_i] != 0) {
			adm_next(rd);
			return;
		}
		rd->step = S_NQ;
		adm_next(rd);
		return;
	case S_NQ:
		if (st != NVME_ST_OK) {
			init_fail(rd, "Set Features (Number of Queues)");
			return;
		}
		(void)dw0;
		rd->step = S_MKCQ;
		adm_next(rd);
		return;
	case S_MKCQ:
		if (st != NVME_ST_OK) {
			udi_debug_printf("nvme: Create I/O CQ: 0x%03x\n",
					 (unsigned)st);
			init_fail(rd, "Create I/O Completion Queue");
			return;
		}
		rd->step = S_MKSQ;
		adm_next(rd);
		return;
	case S_MKSQ:
		if (st != NVME_ST_OK) {
			udi_debug_printf("nvme: Create I/O SQ: 0x%03x\n",
					 (unsigned)st);
			init_fail(rd, "Create I/O Submission Queue");
			return;
		}
		rd->step = S_IDLE;
		ioq_live(rd);
		return;
	case S_DELSQ:
		if (st != NVME_ST_OK)
			udi_debug_printf("nvme: Delete I/O SQ: 0x%03x\n",
					 (unsigned)st);
		rd->step = S_DELCQ;
		adm_next(rd);
		return;
	case S_DELCQ:
		if (st != NVME_ST_OK)
			udi_debug_printf("nvme: Delete I/O CQ: 0x%03x\n",
					 (unsigned)st);
		rd->ioq_up = FALSE;
		rd->step = S_SHN;
		step(rd, UDI_OK);
		return;
	default:
		return;
	}
}

/* register-script steps (and the shutdown's start) */
static void
step(nvme_rdata_t *rd, udi_status_t st)
{
	nvme_eng_t *e = &rd->eng;
	udi_ubit32_t to, ms;

	switch (rd->step) {
	case S_PCI:
		if (st != UDI_OK) {
			init_fail(rd, "PCI configuration");
			return;
		}
		rd->pci_id = s_val(e, 0);
		rd->pci_class = s_val(e, 1);
		rd->is_qemu = rd->pci_id == NVME_PCI_QEMU_ID;
		udi_debug_printf("nvme: PCI %04x:%04x class %06x\n",
				 (unsigned)(rd->pci_id & 0xFFFF),
				 (unsigned)(rd->pci_id >> 16),
				 (unsigned)(rd->pci_class >> 8));
		start_cap(rd);
		return;
	case S_CAP:
		if (st != UDI_OK) {
			init_fail(rd, "register read");
			return;
		}
		rd->cap_lo = s_val(e, 0);
		rd->cap_hi = s_val(e, 1);
		rd->vs = s_val(e, 2);
		rd->cc = s_val(e, 3);
		rd->csts = s_val(e, 4);
		if (rd->cap_lo == 0xFFFFFFFFUL && rd->cap_hi == 0xFFFFFFFFUL &&
		    rd->csts == 0xFFFFFFFFUL) {
			rd->gone = TRUE;
			init_fail(rd, "registers read all ones: device gone");
			return;
		}
		if (NVME_CAP_MPSMIN(rd->cap_hi) != 0 ||
		    !NVME_CAP_CSS_NVM(rd->cap_hi)) {
			udi_debug_printf("nvme: CAP 0x%08x%08x\n",
					 (unsigned)rd->cap_hi,
					 (unsigned)rd->cap_lo);
			init_fail(rd, "no 4 KiB pages or no NVM command set");
			return;
		}
		rd->dstrd = (udi_ubit8_t)NVME_CAP_DSTRD(rd->cap_hi);
		to = NVME_CAP_TO(rd->cap_lo);
		rd->to_ms = (to ? to : 1) * 500UL;
		to = NVME_CAP_MQES(rd->cap_lo) + 1;	/* entries */
		rd->ioq_depth = (udi_ubit16_t)(to < NVME_IOQ_DEPTH ? to :
					       NVME_IOQ_DEPTH);
		if (to < NVME_AQ_DEPTH) {
			init_fail(rd, "CAP.MQES too small");
			return;
		}
		if (rd->dbh == UDI_NULL_PIO_HANDLE) {
			/* SQ/CQ 0 and 1 doorbells at the controller's stride */
			udi_pio_map(db_mapped, rd->attr_gcb, UDI_PCI_BAR_0, 0,
				    NVME_CQ_HDBL(1, rd->dstrd) + 4, db_list,
				    NELEM(db_list), UDI_PIO_LITTLE_ENDIAN, 0,
				    0);
			return;
		}
		/* FALLTHROUGH */
	case S_CAP_DB:
		if (!rd->bind_done)
			udi_debug_printf("nvme: CAP 0x%08x%08x VS %u.%u.%u, "
					 "timeout %u ms, doorbell stride %u, "
					 "%u-entry I/O queue\n",
					 (unsigned)rd->cap_hi,
					 (unsigned)rd->cap_lo,
					 (unsigned)(rd->vs >> 16),
					 (unsigned)((rd->vs >> 8) & 0xFF),
					 (unsigned)(rd->vs & 0xFF),
					 (unsigned)rd->to_ms,
					 4U << rd->dstrd,
					 (unsigned)rd->ioq_depth);
		if ((rd->cc & NVME_CC_EN) && !(rd->csts & NVME_CSTS_RDY) &&
		    !(rd->csts & NVME_CSTS_CFS)) {
			/* still coming up: let it finish first */
			rd->step = S_DIS_RDY;
			s_begin(e);
			POLL(e, NVME_CSTS, NVME_CSTS_RDY, NVME_CSTS_RDY);
			eng_run(rd, rd->vm, rd->to_ms, step);
			return;
		}
		/* FALLTHROUGH */
	case S_DIS_RDY:
		if ((rd->cc & NVME_CC_EN) || (rd->csts & NVME_CSTS_RDY) ||
		    rd->step == S_DIS_RDY) {
			rd->step = S_DISABLE;
			s_begin(e);
			W32(e, NVME_CC, 0);
			POLL(e, NVME_CSTS, NVME_CSTS_RDY, 0);
			eng_run(rd, rd->vm, rd->to_ms, step);
			return;
		}
		start_enable(rd);
		return;
	case S_DISABLE:
		if (st != UDI_OK) {
			init_fail(rd, "CSTS.RDY stayed 1 after CC.EN 0");
			return;
		}
		start_enable(rd);
		return;
	case S_ENABLE:
		rd->csts = s_val(e, 8);
		if (st != UDI_OK || (rd->csts & NVME_CSTS_CFS)) {
			udi_debug_printf("nvme: enable: CSTS 0x%08x after %u "
					 "ms\n", (unsigned)rd->csts,
					 (unsigned)rd->to_ms);
			if (rd->csts == 0xFFFFFFFFUL)
				rd->gone = TRUE;
			init_fail(rd, "controller not ready");
			return;
		}
		rd->step = rd->bind_done ? S_NQ : S_IDCTRL;
		adm_next(rd);
		return;
	case S_HEALTH:
		rd->step = S_IDLE;
		rd->csts = s_val(e, 0);
		if (rd->cstate == C_RESET) {
			start_cap(rd);	/* asked for while this ran */
			return;
		}
		if (rd->unbind_mgmt != NULL) {
			stop_continue(rd);
			return;
		}
		if (st != UDI_OK)
			return;
		if (rd->csts == 0xFFFFFFFFUL) {
			rd->gone = TRUE;
			ctrl_dead(rd, "registers read all ones: device gone");
			return;
		}
		if ((rd->csts & NVME_CSTS_CFS) && rd->cstate == C_LIVE)
			ctrl_reset(rd, "controller fatal status");
		return;
	case S_SHN:
		/* normal shutdown notification; RTD3E, at least 5 s */
		ms = rd->rtd3e / 1000;
		if (ms < NVME_SHN_MIN_MS)
			ms = NVME_SHN_MIN_MS;
		if (ms > 60000)
			ms = 60000;
		rd->step = S_DETACH;
		s_begin(e);
		W32(e, NVME_CC, cc_config() | NVME_CC_EN | NVME_CC_SHN_NORMAL);
		POLL(e, NVME_CSTS, NVME_CSTS_SHST_MASK, NVME_CSTS_SHST_DONE);
		W32(e, NVME_INTMS, 1);
		eng_run(rd, rd->vm, ms, step);
		return;
	case S_DETACH:
		if (st != UDI_OK)
			udi_debug_printf("nvme: shutdown did not complete\n");
		else
			udi_debug_printf("nvme: shutdown complete\n");
		teardown(rd);
		return;
	default:
		return;
	}
}

/* ---- reset, death ---------------------------------------------------------------- */

static void
ctrl_reset(nvme_rdata_t *rd, const char *why)
{
	nvme_req_t *r;
	int i;

	if (rd->cstate != C_LIVE)
		return;
	rd->n_resets++;
	rd->resets++;
	udi_debug_printf("nvme: controller reset (%s), #%u\n", why,
			 (unsigned)rd->n_resets);
	rd->cstate = C_RESET;
	rd->ioq_up = FALSE;
	rd->abort_req = NO_REQ;
	/* the reset drops every command: resubmit them afterwards */
	for (i = 0; i < NVME_NREQ; i++) {
		r = &rd->req[i];
		if (r->state != R_HW)
			continue;
		slot_free(rd, r);
		if (r->timed_out)
			r->retries++;
		r->state = R_RESUB;
	}
	rd->adm_busy = FALSE;
	rd->adm_done = NULL;
	if (rd->eng.busy)
		return;		/* step() of the running script starts it */
	start_cap(rd);
}

/* the reset is over: the dropped commands go again */
static void
reset_done(nvme_rdata_t *rd)
{
	nvme_req_t *r;
	int i;

	rd->cstate = rd->unbind_mgmt != NULL ? C_STOP : C_LIVE;
	udi_debug_printf("nvme: reset done\n");
	for (i = 0; i < NVME_NREQ; i++) {
		r = &rd->req[i];
		if (r->state != R_RESUB)
			continue;
		if (r->retries > NVME_MAX_RETRIES) {
			req_finish(rd, r, NVME_ST_TIMEOUT);
			continue;
		}
		rq_add(rd, r);
	}
	rd->db_unmask = TRUE;
	rq_kick(rd);
	db_flush(rd);
	if (rd->unbind_mgmt != NULL)
		stop_continue(rd);
}

/* the controller is unusable: every request fails from now on */
static void
ctrl_dead(nvme_rdata_t *rd, const char *why)
{
	nvme_req_t *r;
	int i;

	udi_debug_printf("nvme: controller failed: %s\n", why);
	rd->cstate = C_DEAD;
	rd->ioq_up = FALSE;
	rd->adm_busy = FALSE;
	rd->adm_done = NULL;
	for (i = 0; i < NVME_NREQ; i++) {
		r = &rd->req[i];
		if (r->state == R_HW || r->state == R_RESUB) {
			slot_free(rd, r);
			req_finish(rd, r, dead_status(rd));
		}
	}
	rq_kick(rd);
	if (rd->unbind_mgmt != NULL)
		stop_continue(rd);
}

/* ---- the tick -------------------------------------------------------------------- */

static void
abort_done(nvme_rdata_t *rd, nvme_status_t st, udi_ubit32_t dw0)
{
	(void)rd;
	if (st != NVME_ST_OK || (dw0 & NVME_ABORT_NOT_DONE))
		udi_debug_printf("nvme: Abort: %s\n", st != NVME_ST_OK ?
				 "failed" : "command not aborted");
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	nvme_rdata_t *rd = context;
	nvme_eng_t *e = &rd->eng;
	nvme_req_t *r;
	int i;

	rd->ticks += 1 + nmissed;
	if (rd->gone || rd->cstate == C_DEAD)
		return;
	cq_scan(rd);
	/* admin command overdue */
	if (rd->adm_busy && tick_reached(rd, rd->adm_deadline)) {
		rd->adm_busy = FALSE;
		rd->adm_done = NULL;
		udi_debug_printf("nvme: admin command timed out (step %d)\n",
				 rd->step);
		rd->n_timeouts++;
		if (rd->cstate == C_LIVE)
			ctrl_reset(rd, "admin command timeout");
		else
			init_fail(rd, "admin command timeout");
		return;
	}
	if (rd->cstate == C_LIVE || rd->cstate == C_STOP) {
		for (i = 0; i < NVME_NREQ; i++) {
			r = &rd->req[i];
			if (r->state != R_HW || !tick_reached(rd, r->deadline))
				continue;
			if (!r->timed_out) {
				r->timed_out = TRUE;
				rd->n_timeouts++;
				udi_debug_printf("nvme: cid %u (opcode 0x%02x) "
						 "timed out\n", (unsigned)r->cid,
						 (unsigned)r->opc);
				r->deadline = rd->ticks +
					ms_ticks(NVME_ABORT_GRACE_MS);
				if (rd->abort_req == NO_REQ)
					rd->abort_req = (udi_ubit8_t)i;
			} else {
				ctrl_reset(rd, "command timeout");
				return;
			}
		}
		if (rd->abort_req != NO_REQ && !rd->adm_busy) {
			r = &rd->req[rd->abort_req];
			rd->abort_req = NO_REQ;
			if (r->state == R_HW && !r->abort_sent) {
				r->abort_sent = TRUE;
				rd->n_aborts++;
				adm_submit(rd, NVME_ADM_ABORT, 0, -1,
					   1 | ((udi_ubit32_t)r->cid << 16), 0,
					   abort_done);
			}
		}
	}
	if ((rd->cstate == C_LIVE || rd->cstate == C_STOP) &&
	    (rd->nslot > 0 || rd->adm_busy)) {
		rd->db_unmask = TRUE;
		db_flush(rd);
	}
	if (rd->cstate == C_LIVE && rd->ticks % NVME_HEALTH_TICKS == 0 &&
	    rd->step == S_IDLE && !e->busy) {
		rd->step = S_HEALTH;
		s_begin(e);
		R32(e, NVME_CSTS);
		eng_run(rd, rd->vm, 0, step);
	}
}

static void
tick_start(nvme_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_on)
		return;
	t.seconds = 0;
	t.nanoseconds = NVME_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
}

/* ---- interrupts --------------------------------------------------------------- */

static void intr_channel_got(udi_cb_t *gcb, udi_channel_t ch);
static void intr_attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void intr_event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
intr_start(nvme_rdata_t *rd)
{
	udi_channel_spawn(intr_channel_got, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, NVME_OPS_IRQ, rd);
}

static void
intr_channel_got(udi_cb_t *gcb, udi_channel_t ch)
{
	nvme_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(intr_attach_cb_got, gcb, NVME_CB_INTR, gcb->channel);
}

static void
intr_attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nvme_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	udi_intr_attach_req(a);
}

/* the bind is complete */
static void
bind_complete(nvme_rdata_t *rd)
{
	rd->bind_done = TRUE;
	rd->cstate = C_LIVE;
	rd->step = S_IDLE;
	rd->db_unmask = TRUE;
	db_flush(rd);
	udi_debug_printf("nvme: ready: %u namespace%s presented, %s\n",
			 (unsigned)rd->nns, rd->nns == 1 ? "" : "s",
			 rd->intr_attached ? "INTx" : "polled (10 ms)");
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

static void
nvme_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("nvme: no interrupt (%d): polling\n",
				 (int)st);
		bind_complete(rd);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_cb = 0;
	udi_cb_alloc(intr_event_cb_got, rd->bind_gcb, NVME_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
intr_event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nvme_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cb < NVME_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(intr_event_cb_got, gcb, NVME_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	bind_complete(rd);
}

static void
nvme_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	/*
	 * Nothing in the queues: a shared line, or the env polls the ISR.
	 * Stay masked then; the next submission or the tick unmasks.
	 */
	if (cq_scan(rd) > 0 && (rd->cstate == C_LIVE ||
				rd->cstate == C_STOP)) {
		rd->db_unmask = TRUE;
		db_flush(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
nvme_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- unbind ------------------------------------------------------------------- */

static void detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

/* the stop waits for every request to finish, then shuts down */
static void
stop_continue(nvme_rdata_t *rd)
{
	int i;

	if (rd->unbind_mgmt == NULL || rd->step != S_IDLE || rd->eng.busy)
		return;
	if (rd->cstate == C_RESET)
		return;			/* reset_done calls again */
	for (i = 0; i < NVME_NREQ; i++)
		if (rd->req[i].state != R_FREE)
			return;		/* nvme_req_put calls again */
	if (rd->cstate == C_DEAD || rd->gone || !rd->ioq_up) {
		rd->step = S_DETACH;
		teardown(rd);
		return;
	}
	rd->cstate = C_STOP;
	rd->step = S_DELSQ;
	adm_next(rd);
}

static void
free_all(nvme_rdata_t *rd)
{
	int i;

	if (rd->pg != NULL) {
		for (i = 0; i < NVME_NPAGE; i++)
			if (rd->pg[i].dmah != UDI_NULL_DMA_HANDLE)
				udi_dma_free(rd->pg[i].dmah);
		udi_mem_free(rd->pg);
		rd->pg = NULL;
	}
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	/* (after an attach request the preprocessing handle is the
	   bridge's: rd->isr is NULL then) */
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	if (rd->vm != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->vm);
	if (rd->cfg != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->cfg);
	if (rd->dbh != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->dbh);
	rd->isr = rd->vm = rd->cfg = rd->dbh = UDI_NULL_PIO_HANDLE;
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	if (rd->eng.mem != NULL)
		udi_mem_free(rd->eng.mem);
	rd->eng.mem = NULL;
	if (rd->db_mem != NULL)
		udi_mem_free(rd->db_mem);
	rd->db_mem = NULL;
	if (rd->req != NULL)
		udi_mem_free(rd->req);
	rd->req = NULL;
	if (rd->resp != NULL)
		udi_mem_free(rd->resp);
	rd->resp = NULL;
	if (rd->ns != NULL)
		udi_mem_free(rd->ns);
	rd->ns = NULL;
	if (rd->eng.gcb != NULL)
		udi_cb_free(rd->eng.gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->db_gcb != NULL)
		udi_cb_free(rd->db_gcb);
	if (rd->attr_gcb != NULL)
		udi_cb_free(rd->attr_gcb);
	rd->eng.gcb = rd->tick_gcb = rd->db_gcb = rd->attr_gcb = NULL;
}

/* everything is off: free it all, then ack the UNBIND (or fail the bind) */
static void
teardown_finish(nvme_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_cb_t *a;

	if (rd->db_busy) {
		rd->free_wait = TRUE;	/* db_done calls again */
		return;
	}
	udi_debug_printf("nvme: unbound (%u commands, %u interrupts, %u "
			 "timeouts, %u aborts, %u resets, %u errors)\n",
			 (unsigned)rd->n_cmds, (unsigned)rd->n_intr,
			 (unsigned)rd->n_timeouts, (unsigned)rd->n_aborts,
			 (unsigned)rd->n_resets, (unsigned)rd->n_errors);
	free_all(rd);
	rd->step = S_IDLE;
	m = rd->unbind_mgmt;
	rd->unbind_mgmt = NULL;
	if (m != NULL) {
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	}
	a = rd->active_cb;
	rd->active_cb = NULL;
	if (a != NULL)
		udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t),
					   UDI_STAT_CANNOT_BIND);
}

/*
 * Stop the tick, detach the interrupt, unbind from the bus, free
 * everything; then ack the UNBIND (or fail the bind).
 */
static void
teardown(nvme_rdata_t *rd)
{
	switch (rd->step) {
	case S_DETACH:
		if (rd->tick_on) {
			udi_timer_cancel(rd->tick_gcb);
			rd->tick_on = FALSE;
		}
		if (rd->intr_attached) {
			udi_cb_alloc(detach_cb_got, rd->bind_gcb,
				     NVME_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		/* FALLTHROUGH */
	case S_UNBIND:
		if (rd->bus_bound) {
			rd->step = S_UNBIND;
			rd->bus_bound = FALSE;
			udi_bus_unbind_req(UDI_MCB(rd->bind_gcb,
						   udi_bus_bind_cb_t));
			return;
		}
		break;
	default:
		return;
	}
	teardown_finish(rd);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
nvme_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->intr_attached = FALSE;
	rd->step = S_UNBIND;
	teardown(rd);
}

static void
nvme_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (rd->step == S_UNBIND)
		teardown_finish(rd);
}

static void
bind_fail(nvme_rdata_t *rd, const char *why)
{
	udi_debug_printf("nvme: bind failed: %s\n", why);
	rd->cstate = C_DEAD;
	rd->ioq_up = FALSE;
	rd->step = S_DETACH;
	teardown(rd);
}

/* ---- management ---------------------------------------------------------------- */

static void
nvme_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
nvme_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos < rd->nns && rd->unbind_mgmt == NULL) {
			nvme_fe_enum_attrs(rd, rd->enum_pos, cb);
			rd->enum_pos++;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, NVME_OPS_SCSI);
			return;
		}
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* namespaces do not come and go (yet): park it */
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
nvme_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    !rd->bind_done) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("nvme: unbind\n");
	rd->unbind_mgmt = cb;
	if (rd->enum_new != NULL) {
		e = rd->enum_new;
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	nvme_fe_flush_waiting(rd);
	if (rd->cstate == C_LIVE)
		rd->cstate = C_STOP;
	stop_continue(rd);
}

static void
nvme_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------------------ */

static void bind_alloc(udi_cb_t *gcb, void *mem);
static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);

static void
nvme_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->active_cb = UDI_GCB(cb);
	rd->cstate = C_DOWN;
	rd->vm = rd->cfg = rd->isr = rd->dbh = UDI_NULL_PIO_HANDLE;
	rd->abort_req = NO_REQ;
	rd->rq_head = rd->rq_tail = NO_REQ;
	rd->init_i = 0;
	bind_alloc(UDI_GCB(cb), NULL);
}

/* the tables, one allocation each (all under UDI_MIN_ALLOC_LIMIT) */
static void
bind_alloc(udi_cb_t *gcb, void *mem)
{
	nvme_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);
	int i;

	switch (rd->init_i++) {
	case 0:
		udi_mem_alloc(bind_alloc, gcb, NVME_NREQ * sizeof (nvme_req_t),
			      0);
		return;
	case 1:
		rd->req = mem;
		udi_mem_alloc(bind_alloc, gcb, NVME_NREQ * NVME_RESP_LEN, 0);
		return;
	case 2:
		rd->resp = mem;
		udi_mem_alloc(bind_alloc, gcb,
			      NVME_NPAGE * sizeof (nvme_page_t), 0);
		return;
	case 3:
		rd->pg = mem;
		for (i = 0; i < NVME_NPAGE; i++)
			rd->pg[i].dmah = UDI_NULL_DMA_HANDLE;
		udi_mem_alloc(bind_alloc, gcb, NVME_MAX_NS * sizeof (nvme_ns_t),
			      0);
		return;
	case 4:
		rd->ns = mem;
		udi_mem_alloc(bind_alloc, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	case 5:
		rd->eng.mem = mem;
		udi_mem_alloc(bind_alloc, gcb, 16 * sizeof (udi_ubit32_t),
			      UDI_MEM_MOVABLE);
		return;
	default:
		rd->db_mem = mem;
		for (i = 0; i < NVME_NSLOT; i++)
			rd->slot_req[i] = NO_REQ;
		rd->pgfree = NVME_DATA_PAGES == 32 ? 0xFFFFFFFFUL :
			(1UL << NVME_DATA_PAGES) - 1;
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		return;
	}
}

static void
nvme_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	nvme_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	rd->bind_gcb = UDI_GCB(cb);
	if (st != UDI_OK) {
		udi_dma_constraints_free(constraints);
		udi_debug_printf("nvme: bus bind failed (%d)\n", (int)st);
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		rd->active_cb = NULL;
		return;
	}
	rd->bus_bound = TRUE;
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, NVME_CB_GCB,
		     UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nvme_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->eng.gcb = new_cb;
		break;
	case 1:
		rd->tick_gcb = new_cb;
		break;
	case 2:
		rd->db_gcb = new_cb;
		break;
	default:
		rd->attr_gcb = new_cb;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, NVME_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	nvme_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, NVME_DOORBELL,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	nvme_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 64 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_64 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* pages */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, NVME_DOORBELL,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	case 1:
		rd->isr = h;
		/* (the doorbell handle waits for CAP.DSTRD: db_map) */
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->cfg = h;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	nvme_rdata_t *rd = gcb->context;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints");
		return;
	}
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, NVME_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	nvme_rdata_t *rd = gcb->context;
	nvme_page_t *g = &rd->pg[rd->init_i];
	nvme_eng_t *e = &rd->eng;

	(void)gap;
	(void)must_swap;
	g->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_64) ||
	    sg->scgth_elements.el64p[0].block_length < NVME_PAGE ||
	    (sg->scgth_elements.el64p[0].block_busaddr.first_32 &
	     (NVME_PAGE - 1)) != 0) {
		udi_debug_printf("nvme: DMA page %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, "DMA memory");
		return;
	}
	g->va = mem;
	g->bus_lo = sg->scgth_elements.el64p[0].block_busaddr.first_32;
	g->bus_hi = sg->scgth_elements.el64p[0].block_busaddr.second_32;
	if (++rd->init_i < NVME_NPAGE) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, NVME_PAGE, 0);
		return;
	}
	/* everything allocated: the tick, then the controller */
	tick_start(rd);
	rd->cstate = C_INIT;
	rd->step = S_PCI;
	s_begin(e);
	R32(e, 0x00);
	R32(e, 0x08);
	eng_run(rd, rd->cfg, 0, step);
}

/* ---- init tables ----------------------------------------------------------------- */

static udi_mgmt_ops_t nvme_mgmt_ops = {
	nvme_usage_ind,
	nvme_enumerate_req,
	nvme_devmgmt_req,
	nvme_final_cleanup_req
};

static udi_bus_device_ops_t nvme_bus_dev_ops = {
	nvme_bus_channel_event_ind,
	nvme_bus_bind_ack,
	nvme_bus_unbind_ack,
	nvme_intr_attach_ack,
	nvme_intr_detach_ack
};

static udi_intr_handler_ops_t nvme_intr_ops = {
	nvme_intr_channel_event_ind,
	nvme_intr_event_ind
};

static const udi_ubit8_t nvme_flags[8] = { 0 };

static udi_primary_init_t nvme_primary_init = {
	&nvme_mgmt_ops,
	nvme_flags,
	0,			/* mgmt scratch */
	NVME_FE_N_ATTR,		/* enumeration attr list length */
	sizeof (nvme_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t nvme_ops_init_list[] = {
	{ NVME_OPS_BUS, NVME_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nvme_bus_dev_ops, nvme_flags },
	{ NVME_OPS_SCSI, NVME_META_SCSI, NVME_FE_META_OPS_NUM,
	  NVME_FE_CHAN_CONTEXT, (udi_ops_vector_t *)&nvme_fe_ops, nvme_flags },
	{ NVME_OPS_IRQ, NVME_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nvme_intr_ops, nvme_flags },
	{ 0 }
};

static udi_cb_init_t nvme_cb_init_list[] = {
	{ NVME_CB_BUS_BIND, NVME_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ NVME_CB_INTR, NVME_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ NVME_CB_INTR_EVENT, NVME_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ NVME_CB_INTR_DETACH, NVME_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0,
	  0, NULL },
	{ 0 }
};

static udi_gcb_init_t nvme_gcb_init_list[] = {
	{ NVME_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&nvme_primary_init,
	NULL,			/* secondary regions */
	nvme_ops_init_list,
	nvme_cb_init_list,
	nvme_gcb_init_list,
	NULL			/* cb_select_list */
};
