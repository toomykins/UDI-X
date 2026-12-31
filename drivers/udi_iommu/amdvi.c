/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * AMD-Vi: a device table with 32 bytes for each of the 65536 functions, I/O
 * page tables, a command buffer and an event log. Section numbers are those of
 * AMD's I/O Virtualization Technology specification, 48882.
 *
 * The unit is a PCI function, but its registers are not behind a BAR. Their
 * address is in a capability and in the ACPI table IVRS, so the driver binds
 * to a node of the platform bus. The function sends the interrupt, as an MSI
 * that is the host's to set up.
 */
#include "iommu.h"

#define R_DEVTAB	0x0000	/* these are 64 bits */
#define R_COMMANDS	0x0008
#define R_EVENTS	0x0010
#define  SLOTS_256	0x08000000UL	/* upper half of the last two */
#define R_CONTROL	0x0018
#define  C_ENABLE	0x0001
#define  C_LOG		0x0004
#define  C_LOG_INTR	0x0008
#define  C_DONE_INTR	0x0010
#define  C_COHERENT	0x0400
#define  C_COMMANDS	0x1000
#define  C_KEEP		0x0FE2	/* about the bus and timeouts: the firmware's */
#define R_FEATURES	0x0030
#define  F_FORGET_ALL	0x40
#define R_COMMAND_HEAD	0x2000
#define R_COMMAND_TAIL	0x2008
#define R_EVENT_HEAD	0x2010
#define R_EVENT_TAIL	0x2018
#define R_STATUS	0x2020
#define  S_INTR		0x0007	/* the driver's INTR_*. Write 1 to clear */
#define  S_LOG_RUNS	0x0008
#define  S_COMMANDS_RUN	0x0010
#define REG_SIZE	0x4000

#define TABLE_PAGES	512	/* 65536 entries */

/* ---- PIO -------------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANSWER(v)	IMM(R0, v), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }

/* Interrupt preprocessing: acknowledge, and return what it was. */
static udi_pio_trans_t intr_list[] = {
	ANSWER(UDI_INTR_NO_EVENT),			/* 0: arming */
	{ UDI_PIO_END_IMM, B2, 0 },
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, R_STATUS },
	{ UDI_PIO_AND_IMM + R0, B4, S_INTR },
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, R_STATUS },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	ANSWER(UDI_INTR_UNCLAIMED),
	{ UDI_PIO_END_IMM, B2, 0 }
};

/* ---- bind ------------------------------------------------------------------------- */

enum { P_FEATURES, P_CONTROL };		/* steps of probe */

static void
probe(job_t *j)
{
	(void)step_read(j, R_FEATURES);
	(void)step_read(j, R_CONTROL);
}

static udi_status_t
check(rdata_t *rd)
{
	udi_ubit32_t features = rd->op.step[P_FEATURES].value;

	/* Without it, 65536 commands would be needed for the same. */
	if (features == 0xFFFFFFFFUL || !(features & F_FORGET_ALL)) {
		udi_debug_printf("iommu: AMD-Vi unit without INVALIDATE_ALL, "
				 "features %08x\n", (unsigned)features);
		return UDI_STAT_CANNOT_BIND;
	}
	rd->levels = 4;			/* each unit can do 4 */
	rd->width = 48;
	rd->leaf_level = 3;		/* a page may be of any level */
	rd->control = rd->op.step[P_CONTROL].value;
	rd->keep = (rd->control & C_KEEP) | C_COHERENT;
	return UDI_OK;
}

static void
write64(job_t *j, udi_ubit32_t reg, udi_ubit32_t lo, udi_ubit32_t hi)
{
	(void)step_write(j, reg, lo);
	(void)step_write(j, reg + 4, hi);
}

static void
stop(rdata_t *rd, job_t *j)
{
	rd->control = rd->keep;
	(void)step_write(j, R_CONTROL, rd->control);
	(void)step_poll(j, R_STATUS, S_LOG_RUNS | S_COMMANDS_RUN, 0);
}

static void
init(rdata_t *rd)
{
	(void)rd;			/* zeroes let everything pass */
}

static void
start(rdata_t *rd, job_t *j)
{
	write64(j, R_DEVTAB, rd->table.bus | (TABLE_PAGES - 1), 0);
	write64(j, R_COMMANDS, rd->shared.bus + RING_AT, SLOTS_256);
	write64(j, R_EVENTS, rd->shared.bus + LOG_AT, SLOTS_256);
	write64(j, R_COMMAND_HEAD, 0, 0);
	write64(j, R_COMMAND_TAIL, 0, 0);
	write64(j, R_EVENT_HEAD, 0, 0);
	write64(j, R_EVENT_TAIL, 0, 0);
	(void)step_write(j, R_STATUS, S_INTR);
	rd->control = rd->keep | C_LOG | C_COMMANDS;
	if (rd->d.n_irq != 0)
		rd->control |= C_LOG_INTR | C_DONE_INTR;
	/* The unit takes commands only once it is enabled. It passes everything
	 * then, as before. */
	(void)step_write(j, R_CONTROL, rd->control);
	rd->control |= C_ENABLE;
	(void)step_write(j, R_CONTROL, rd->control);
	(void)step_poll(j, R_STATUS, S_LOG_RUNS | S_COMMANDS_RUN,
			S_LOG_RUNS | S_COMMANDS_RUN);
	rd->log_head = 0;
}

static void
enable(rdata_t *rd, job_t *j)
{
	(void)rd;
	(void)j;
}

/* ---- commands, section 2.4 ------------------------------------------------------------ */

#define CMD_WAIT	0x10000000UL	/* in the second word */
#define  WAIT_WRITE	0x1		/* in the first */
#define  WAIT_INTR	0x2
#define CMD_ENDPOINT	0x20000000UL
#define CMD_PAGES	0x30000000UL
#define  PAGES_ALL	0x3		/* in the third: a range, and links too */
#define CMD_ALL		0x80000000UL

static void
forget_all(rdata_t *rd)
{
	command(rd, 0, CMD_ALL, 0, 0);
}

static void
forget_endpoint(rdata_t *rd, udi_ubit32_t ep, udi_ubit32_t did)
{
	(void)did;
	command(rd, ep, CMD_ENDPOINT, 0, 0);
}

static void
forget_domain(rdata_t *rd, udi_ubit32_t did)
{
	/* the address that stands for all */
	command(rd, 0, CMD_PAGES | did, 0xFFFFF000UL | PAGES_ALL, 0x7FFFFFFFUL);
}

static void
write_done(rdata_t *rd)
{
	command(rd, (rd->shared.bus + DONE_AT) | WAIT_WRITE |
		(rd->armed && rd->d.n_irq != 0 ? WAIT_INTR : 0), CMD_WAIT, rd->number, 0);
}

static void
doorbell(rdata_t *rd, job_t *j)
{
	(void)step_write(j, R_COMMAND_TAIL, (udi_ubit32_t)rd->tail * 16);
}

/* ---- the device table, section 2.2.2.1 --------------------------------------------------- */

#define D_VALID		0x1
#define D_TRANSLATE	0x2
#define D_LEVELS(n)	((udi_ubit32_t)(n) << 9)
#define HI_READ		0x20000000UL	/* upper half, also in page tables */
#define HI_WRITE	0x40000000UL
#define HI_SNOOP	0x10000000UL	/* pages only */

static volatile udi_ubit32_t *
entry(rdata_t *rd, udi_ubit32_t ep)
{
	return (udi_ubit32_t *)rd->table.va + 8 * ep;
}

static udi_boolean_t
own_entry(rdata_t *rd, udi_ubit32_t ep)
{
	(void)rd;
	(void)ep;
	return TRUE;
}

static udi_ubit32_t
get_did(rdata_t *rd, udi_ubit32_t ep)
{
	return from_le32(entry(rd, ep)[2]) & 0xFFFF;
}

/* A valid entry without levels and without permissions stops everything. An
 * entry goes through this state, as levels 0 with permissions pass it. */
static void
block(rdata_t *rd, udi_ubit32_t ep)
{
	volatile udi_ubit32_t *e = entry(rd, ep);

	e[1] = 0;
	udi_dma_mem_barrier(rd->table.dmah);
	e[0] = to_le32(D_VALID | D_TRANSLATE);
	e[2] = 0;
}

static void
attach(rdata_t *rd, udi_ubit32_t ep, const domain_t *dom)
{
	volatile udi_ubit32_t *e = entry(rd, ep);

	e[2] = to_le32(DID(rd, dom));
	e[0] = to_le32(D_VALID | D_TRANSLATE |
		       (dom->bypass ? 0 : D_LEVELS(rd->levels) | dom->root));
	udi_dma_mem_barrier(rd->table.dmah);
	e[1] = to_le32(HI_READ | HI_WRITE);
}

static void
release(rdata_t *rd, udi_ubit32_t ep)
{
	entry(rd, ep)[0] = to_le32(rd->bypass ? 0 : D_VALID | D_TRANSLATE);
}

static void
unattached(rdata_t *rd)
{
	udi_ubit32_t ep;

	for (ep = 0; ep < 0x10000; ep++)
		if (get_did(rd, ep) < DID_FIRST)
			release(rd, ep);
}

/* ---- page tables, section 2.2.3 -------------------------------------------------------------- */

#define PT_PRESENT	0x1

static void
leaf(udi_ubit32_t e[2], u64_t phys, udi_ubit32_t flags, int level)
{
	(void)level;			/* "next level 0" marks a page */
	e[0] = phys.lo | PT_PRESENT;
	e[1] = phys.hi | HI_SNOOP | (flags & VIOMMU_MAP_READ ? HI_READ : 0) |
		(flags & VIOMMU_MAP_WRITE ? HI_WRITE : 0);
}

static void
link(udi_ubit32_t e[2], udi_ubit32_t bus, int level)
{
	e[0] = bus | PT_PRESENT | D_LEVELS(level);
	e[1] = HI_READ | HI_WRITE;
}

static udi_boolean_t
is_leaf(udi_ubit32_t lo, int level)
{
	return level == 1 || (lo >> 9 & 7) == 0;
}

/* ---- the event log, section 2.5 ------------------------------------------------------------------ */

/* The second word of an event */
#define E_CODE(v)	((v) >> 28)
#define  E_PAGE_FAULT	2
#define  E_BAD_COMMAND	5
#define  E_COMMAND_READ	6
#define E_DOMAIN(v)	((v) & 0xFFFF)
#define E_PRESENT	0x00100000UL	/* the permissions stopped it */
#define E_WRITE		0x00200000UL	/* means something only then */

static void
first_faults(rdata_t *rd, job_t *j)
{
	rd->fault_left = 1;
	/* An interrupt that comes from here on starts another look. */
	rd->log_stopped = rd->overflow;
	rd->overflow = FALSE;
	/* In this order: once the log has stopped, the tail is final. */
	rd->fault_step = step_read(j, R_STATUS);
	(void)step_read(j, R_EVENT_TAIL);
}

static void
take_event(rdata_t *rd, udi_ubit32_t *e)
{
	udi_ubit32_t w1 = from_le32(e[1]), reason = VIOMMU_FAULT_UNKNOWN;
	udi_ubit32_t flags = VIOMMU_FAULT_ADDRESS;
	u64_t address;

	address.lo = from_le32(e[2]);
	address.hi = from_le32(e[3]);
	switch (E_CODE(w1)) {
	case E_BAD_COMMAND:
	case E_COMMAND_READ:
		broken(rd, "AMD-Vi event", w1);
		return;
	case E_PAGE_FAULT:
		reason = E_DOMAIN(w1) < DID_FIRST ? VIOMMU_FAULT_DOMAIN : VIOMMU_FAULT_MAPPING;
		if (w1 & E_PRESENT)
			flags |= w1 & E_WRITE ? VIOMMU_FAULT_WRITE : VIOMMU_FAULT_READ;
		break;
	default:			/* the address is one of a table */
		flags = 0;
		address.hi = address.lo = 0;
		break;
	}
	keep_fault(rd, reason, flags, from_le32(e[0]) & 0xFFFF, address);
}

static void
next_faults(rdata_t *rd, job_t *j)
{
	udi_ubit32_t *log = (udi_ubit32_t *)((udi_ubit8_t *)rd->shared.va + LOG_AT);
	udi_ubit32_t tail, status;

	if (rd->fault_left == 0)
		return;
	rd->fault_left = 0;
	status = j->step[rd->fault_step].value;
	tail = j->step[rd->fault_step + 1].value / 16;
	if (tail >= RING_SLOTS) {	/* it is gone, or not sane */
		broken(rd, "AMD-Vi event log tail", tail * 16);
		return;
	}
	udi_dma_mem_barrier(rd->shared.dmah);
	while (rd->log_head != tail) {
		take_event(rd, log + 4 * rd->log_head);
		rd->log_head = (udi_ubit16_t)((rd->log_head + 1) % RING_SLOTS);
	}
	if (!(status & INTR_OVERFLOW) && !rd->log_stopped) {
		(void)step_write(j, R_EVENT_HEAD, (udi_ubit32_t)rd->log_head * 16);
		return;
	}
	/* The log has stopped. It starts again from the beginning. */
	lost_fault(rd);
	(void)step_write(j, R_CONTROL, rd->control & ~(udi_ubit32_t)C_LOG);
	(void)step_poll(j, R_STATUS, S_LOG_RUNS, 0);
	rd->log_head = 0;
	write64(j, R_EVENT_HEAD, 0, 0);
	write64(j, R_EVENT_TAIL, 0, 0);
	(void)step_write(j, R_STATUS, INTR_OVERFLOW);
	(void)step_write(j, R_CONTROL, rd->control);
}

const hw_t amdvi_hw = {
	"AMD-Vi", REG_SIZE, intr_list, sizeof intr_list / sizeof intr_list[0], TABLE_PAGES,
	probe, check, init, start, enable, stop,
	forget_all, forget_endpoint, forget_domain, write_done, doorbell,
	own_entry, get_did, block, attach, release, unattached,
	leaf, link, is_leaf, first_faults, next_faults
};
