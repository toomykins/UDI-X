/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Intel VT-d in legacy mode: a root table with an entry for each bus, context
 * tables with an entry for each function, second-level page tables, queued
 * invalidation and the primary fault log. Section numbers are those of the
 * Intel specification, revision 3.
 *
 * Buses without an attached endpoint share one context table, so that 256
 * buses do not take 1 MiB.
 */
#include "iommu.h"

#define R_CAP		0x08	/* 64 bits */
#define  CAP_FAULT_REG(lo, hi)	(((lo) >> 24 | ((hi) & 3) << 8) * 16)
#define  CAP_WIDTH(lo)	(((lo) >> 16 & 0x3F) + 1)
#define  CAP_SAGAW(lo)	((lo) >> 8 & 0x1F)	/* bit 1: 3 levels, 2: 4, 3: 5 */
#define  CAP_HI_2M	0x04
#define  CAP_HI_1G	0x08
#define  CAP_FAULT_REGS(hi)	(((hi) >> 8 & 0xFF) + 1)
#define R_ECAP		0x10	/* 64 bits */
#define  ECAP_QI	0x02
#define  ECAP_PT	0x40
#define R_GCMD		0x18
#define R_GSTS		0x1C
#define  G_TE		0x80000000UL
#define  G_SRTP		0x40000000UL
#define  G_QIE		0x04000000UL
#define  G_KEEP		0x02800000UL	/* interrupt remapping is not ours */
#define R_RTADDR	0x20	/* 64 bits */
#define R_FSTS		0x34
#define  FSTS_PFO	0x01
#define  FSTS_PPF	0x02
#define  FSTS_ERRORS	0x70	/* of the queue */
#define  FSTS_CLEAR	0x71
#define  FSTS_FIRST(v)	((v) >> 8 & 0xFF)
#define R_FECTL		0x38
#define R_FEDATA	0x3C
#define R_FEADDR	0x40
#define R_FEUADDR	0x44
#define R_IQH		0x80	/* 64 bits, as are the next two */
#define R_IQT		0x88
#define R_IQA		0x90
#define R_ICS		0x9C
#define R_IECTL		0xA0
#define R_IEDATA	0xA4
#define R_IEADDR	0xA8
#define R_IEUADDR	0xAC
#define  MASKED		0x80000000UL	/* FECTL and IECTL */
#define REG_SIZE	0x1000

/* The last word of a fault record */
#define FAULT_F		0x80000000UL	/* write 1 to clear */
#define FAULT_IS_READ	0x40000000UL

/* ---- PIO -------------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ANSWER(v)	IMM(R0, v), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }

/* Interrupt preprocessing. The end of a command is acknowledged. Faults stay
 * in their registers, so their interrupt is masked until those were read. */
static udi_pio_trans_t intr_list[] = {
	ANSWER(UDI_INTR_NO_EVENT),			/* 0: arming */
	{ UDI_PIO_END_IMM, B2, 0 },
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R3, 0),
	IN(R0, R_FSTS), ANDI(R0, FSTS_ERRORS | FSTS_PPF | FSTS_PFO),
	IN(R1, R_FECTL),
	{ UDI_PIO_CSKIP + R1, B4, UDI_PIO_NNEG }, BR(5),	/* it is masked */
	SKIPNZ(R0), BR(5),
	IMM(R2, 1), { UDI_PIO_SHIFT_LEFT + R2, B4, 31 },
	OUT(R2, R_FECTL),
	ORI(R3, INTR_FAULT),
	LABEL(5),
	IN(R0, R_ICS), ANDI(R0, 1),
	SKIPNZ(R0), BR(6),
	OUT(R0, R_ICS),
	ORI(R3, INTR_DONE),
	LABEL(6),
	SKIPNZ(R3), BR(9),
	{ UDI_PIO_END, B2, R3 },
	LABEL(9),
	ANSWER(UDI_INTR_UNCLAIMED),
	{ UDI_PIO_END_IMM, B2, 0 }
};

/* ---- bind ------------------------------------------------------------------------- */

enum { P_CAP_LO, P_CAP_HI, P_ECAP, P_GSTS };	/* steps of probe */

static void
probe(job_t *j)
{
	(void)step_read(j, R_CAP);
	(void)step_read(j, R_CAP + 4);
	(void)step_read(j, R_ECAP);
	(void)step_read(j, R_GSTS);
}

static udi_status_t
check(rdata_t *rd)
{
	const step_t *s = rd->op.step;
	udi_ubit32_t lo = s[P_CAP_LO].value, hi = s[P_CAP_HI].value;
	udi_ubit32_t ecap = s[P_ECAP].value, sagaw = CAP_SAGAW(lo);

	if (ecap == 0xFFFFFFFFUL && lo == ecap) {
		udi_debug_printf("iommu: no VT-d unit answers\n");
		return UDI_STAT_CANNOT_BIND;
	}
	rd->levels = sagaw & 4 ? 4 : 3;
	rd->width = CAP_WIDTH(lo);
	if (rd->width > 12 + 9 * (udi_ubit32_t)rd->levels)
		rd->width = 12 + 9 * (udi_ubit32_t)rd->levels;
	rd->top_width = sagaw & 8 ? 3 : sagaw & 4 ? 2 : 1;
	rd->leaf_level = !(hi & CAP_HI_2M) ? 1 : !(hi & CAP_HI_1G) ? 2 : 3;
	rd->fault_reg = CAP_FAULT_REG(lo, hi);
	rd->fault_regs = CAP_FAULT_REGS(hi);
	rd->keep = s[P_GSTS].value & G_KEEP;
	rd->control = s[P_GSTS].value & (G_KEEP | G_TE | G_QIE);
	/* Without pass-through, binding would stop every device that no client
	 * has attached yet. Register-based invalidation is not implemented. */
	if (!(sagaw & 6) || !(ecap & ECAP_QI) || !(ecap & ECAP_PT) || rd->width < 32 ||
	    rd->fault_reg + 16 * rd->fault_regs > REG_SIZE) {
		udi_debug_printf("iommu: VT-d unit without what the driver needs, "
				 "capabilities %08x:%08x, %08x\n", (unsigned)hi,
				 (unsigned)lo, (unsigned)ecap);
		return UDI_STAT_CANNOT_BIND;
	}
	return UDI_OK;
}

/* Change bits of the global command, and wait until the unit has done it. The
 * command holds all that is to stay on. */
static void
global(rdata_t *rd, job_t *j, udi_ubit32_t bit, udi_boolean_t on)
{
	if (on)
		rd->control |= bit;
	else
		rd->control &= ~bit;
	(void)step_write(j, R_GCMD, rd->control);
	(void)step_poll(j, R_GSTS, bit, on ? bit : 0);
}

#define Q_WAIT		0x5	/* a command, see below */
#define Q_STATUS	0x20

static void
stop(rdata_t *rd, job_t *j)
{
	int i;

	(void)step_write(j, R_FECTL, MASKED);
	(void)step_write(j, R_IECTL, MASKED);
	if (rd->control & G_TE)
		global(rd, j, G_TE, FALSE);
	if (rd->queue_error) {
		/* The queue can only be switched off when it is empty. It has
		 * stopped, so its commands can be replaced by harmless ones.
		 * It goes on once the error is cleared. QEMU's model also
		 * wants a write of the tail, which is the same as before after
		 * a round through the ring. */
		for (i = 0; i < RING_SLOTS; i++)
			command(rd, Q_WAIT | Q_STATUS, rd->number, rd->shared.bus + DONE_AT, 0);
		udi_dma_mem_barrier(rd->shared.dmah);
		(void)step_write(j, R_FSTS, FSTS_ERRORS);
		(void)step_write(j, R_IQT, (udi_ubit32_t)rd->tail * 16);
		(void)step_write(j, R_IQT + 4, 0);
		(void)step_poll(j, R_IQH, 0xFFFFFFFFUL, (udi_ubit32_t)rd->tail * 16);
	}
	if (rd->control & G_QIE)
		global(rd, j, G_QIE, FALSE);
}

static void
start(rdata_t *rd, job_t *j)
{
	(void)step_write(j, R_IQT, 0);
	(void)step_write(j, R_IQT + 4, 0);
	(void)step_write(j, R_IQA, rd->shared.bus + RING_AT);	/* 256 slots */
	(void)step_write(j, R_IQA + 4, 0);
	global(rd, j, G_QIE, TRUE);
	(void)step_write(j, R_RTADDR, rd->root_bus);
	(void)step_write(j, R_RTADDR + 4, 0);
	(void)step_write(j, R_GCMD, rd->control | G_SRTP);	/* it does not stay */
	(void)step_poll(j, R_GSTS, G_SRTP, G_SRTP);
	(void)step_write(j, R_FSTS, FSTS_CLEAR);
	(void)step_write(j, R_ICS, 1);
	if (!rd->have_msi)
		return;
	/* Both events send the same message. next_faults() unmasks them. */
	(void)step_write(j, R_FEDATA, rd->msi_data);
	(void)step_write(j, R_FEADDR, rd->msi_address);
	(void)step_write(j, R_FEUADDR, 0);
	(void)step_write(j, R_IEDATA, rd->msi_data);
	(void)step_write(j, R_IEADDR, rd->msi_address);
	(void)step_write(j, R_IEUADDR, 0);
}

static void
enable(rdata_t *rd, job_t *j)
{
	global(rd, j, G_TE, TRUE);
}

/* ---- commands, section 6.5.2 --------------------------------------------------------- */

#define Q_CONTEXT	0x1	/* type */
#define Q_IOTLB		0x2
#define Q_ALL		0x10	/* granularity, of the first two */
#define Q_DOMAIN	0x20
#define Q_FUNCTION	0x30
#define Q_DRAIN		0xC0	/* IOTLB: reads and writes that run */
#define Q_INTERRUPT	0x10	/* wait, as is Q_STATUS */

static void
forget_all(rdata_t *rd)
{
	command(rd, Q_CONTEXT | Q_ALL, 0, 0, 0);
	command(rd, Q_IOTLB | Q_ALL | Q_DRAIN, 0, 0, 0);
}

static void
forget_endpoint(rdata_t *rd, udi_ubit32_t ep, udi_ubit32_t did)
{
	command(rd, Q_CONTEXT | Q_FUNCTION | did << 16, ep, 0, 0);
}

static void
forget_domain(rdata_t *rd, udi_ubit32_t did)
{
	command(rd, Q_IOTLB | Q_DOMAIN | Q_DRAIN | did << 16, 0, 0, 0);
}

static void
write_done(rdata_t *rd)
{
	command(rd, Q_WAIT | Q_STATUS, rd->number, rd->shared.bus + DONE_AT, 0);
	/* The specification allows both flags in one command. QEMU's model
	 * aborts on it. */
	if (rd->armed && rd->have_msi)
		command(rd, Q_WAIT | Q_INTERRUPT, 0, 0, 0);
}

static void
doorbell(rdata_t *rd, job_t *j)
{
	(void)step_write(j, R_IQT, (udi_ubit32_t)rd->tail * 16);
	(void)step_write(j, R_IQT + 4, 0);
}

/* ---- context tables, section 9.3 ------------------------------------------------------- */

#define C_PRESENT	0x1
#define C_BYPASS	0x8	/* translation type 2 */

static udi_ubit32_t
context_table(rdata_t *rd, udi_ubit32_t ep)
{
	return from_le32(rd->root[4 * (ep >> 8)]) & ~0xFFFUL;
}

/* The entry of an endpoint, or the one that it shares with other buses. */
static udi_ubit32_t *
context(rdata_t *rd, udi_ubit32_t ep)
{
	return page_va(rd, context_table(rd, ep)) + 4 * (ep & 0xFF);
}

static udi_boolean_t
own_entry(rdata_t *rd, udi_ubit32_t ep)
{
	udi_ubit32_t *root = rd->root + 4 * (ep >> 8), table;

	if (context_table(rd, ep) != rd->others_bus)
		return TRUE;
	table = page_alloc(rd);
	if (table == 0)
		return FALSE;
	udi_memcpy(page_va(rd, table), rd->others, PAGE);
	udi_dma_mem_barrier(page_handle(rd, table));
	/* Both have the same entries, so nothing has to be forgotten. */
	entry_set(root, table | C_PRESENT, 0, page_handle(rd, rd->root_bus));
	return TRUE;
}

static udi_ubit32_t
get_did(rdata_t *rd, udi_ubit32_t ep)
{
	const udi_ubit32_t *e = context(rd, ep);

	return from_le32(e[0]) & C_PRESENT ? from_le32(e[2]) >> 8 & 0xFFFF : 0;
}

static void
block(rdata_t *rd, udi_ubit32_t ep)
{
	entry_clear(context(rd, ep));
}

static void
write_context(rdata_t *rd, udi_ubit32_t table, udi_ubit32_t ep, udi_ubit32_t lo,
	      udi_ubit32_t width, udi_ubit32_t did)
{
	udi_ubit32_t *e = page_va(rd, table) + 4 * (ep & 0xFF);
	volatile udi_ubit32_t *v = e;

	v[2] = to_le32(width | did << 8);
	entry_set(e, lo, 0, page_handle(rd, table));
}

static void
attach(rdata_t *rd, udi_ubit32_t ep, const domain_t *dom)
{
	udi_ubit32_t table = context_table(rd, ep);

	if (dom->bypass)
		write_context(rd, table, ep, C_PRESENT | C_BYPASS, rd->top_width,
			      DID(rd, dom));
	else
		write_context(rd, table, ep, C_PRESENT | dom->root,
			      (udi_ubit32_t)rd->levels - 2, DID(rd, dom));
}

static void
write_other(rdata_t *rd, udi_ubit32_t table, udi_ubit32_t ep)
{
	write_context(rd, table, ep, rd->bypass ? C_PRESENT | C_BYPASS : 0, rd->top_width,
		      DID_BYPASS);
}

static void
release(rdata_t *rd, udi_ubit32_t ep)
{
	write_other(rd, context_table(rd, ep), ep);
}

static void
unattached(rdata_t *rd)
{
	udi_ubit32_t ep;

	for (ep = 0; ep < 256; ep++)
		write_other(rd, rd->others_bus, ep);
	for (ep = 0; ep < 0x10000; ep++) {
		if (context_table(rd, ep) == rd->others_bus)
			ep |= 0xFF;		/* on to the next bus */
		else if (get_did(rd, ep) < DID_FIRST)
			release(rd, ep);
	}
}

static void
init(rdata_t *rd)
{
	udi_ubit32_t root = page_alloc(rd), others = page_alloc(rd);
	int bus;

	/* the first chunk has room for both */
	rd->root = page_va(rd, root);
	rd->root_bus = root;
	rd->others = page_va(rd, others);
	rd->others_bus = others;
	for (bus = 0; bus < 256; bus++)
		entry_set(rd->root + 4 * bus, others | C_PRESENT, 0, page_handle(rd, root));
	unattached(rd);
	rd->old_faults = TRUE;
}

/* ---- page tables, section 9.8 -------------------------------------------------------------- */

#define PT_READ		0x1
#define PT_WRITE	0x2
#define PT_LARGE	0x80

static void
leaf(udi_ubit32_t e[2], u64_t phys, udi_ubit32_t flags, int level)
{
	e[0] = phys.lo | (flags & VIOMMU_MAP_READ ? PT_READ : 0) |
		(flags & VIOMMU_MAP_WRITE ? PT_WRITE : 0) | (level > 1 ? PT_LARGE : 0);
	e[1] = phys.hi;
}

static void
link(udi_ubit32_t e[2], udi_ubit32_t bus, int level)
{
	(void)level;
	e[0] = bus | PT_READ | PT_WRITE;
	e[1] = 0;
}

static udi_boolean_t
is_leaf(udi_ubit32_t lo, int level)
{
	return level == 1 || (lo & PT_LARGE) != 0;
}

/* ---- faults, section 7.2.1 --------------------------------------------------------------------- */

static void
read_record(rdata_t *rd, job_t *j)
{
	udi_ubit32_t reg = rd->fault_reg + 16 * (udi_ubit32_t)rd->fault_at;

	rd->fault_step = step_read(j, reg);
	(void)step_read(j, reg + 4);
	(void)step_read(j, reg + 8);
	(void)step_read(j, reg + 12);
}

static void
first_faults(rdata_t *rd, job_t *j)
{
	rd->fault_left = 0;
	rd->fault_step = step_read(j, R_FSTS);
}

static void
take_record(rdata_t *rd, const step_t *r)
{
	udi_ubit32_t reason = r[3].value & 0xFF;
	u64_t address;

	address.lo = r[0].value & ~0xFFFUL;	/* the page only */
	address.hi = r[1].value;
	keep_fault(rd, reason == 1 || reason == 2 ? VIOMMU_FAULT_DOMAIN :
		   reason >= 4 && reason <= 7 ? VIOMMU_FAULT_MAPPING : VIOMMU_FAULT_UNKNOWN,
		   VIOMMU_FAULT_ADDRESS | (r[3].value & FAULT_IS_READ ?
					   VIOMMU_FAULT_READ : VIOMMU_FAULT_WRITE),
		   r[2].value & 0xFFFF, address);
}

static void
next_faults(rdata_t *rd, job_t *j)
{
	const step_t *r;
	step_t record[4];
	udi_ubit32_t status;

	if (rd->fault_step < 0)
		return;
	r = &j->step[rd->fault_step];
	if (rd->fault_left == 0) {		/* the status */
		status = r->value;
		if (status & FSTS_ERRORS) {
			rd->queue_error = TRUE;
			broken(rd, "VT-d fault status", status);
			rd->fault_step = -1;
			return;
		}
		rd->overflow = (status & FSTS_PFO) != 0;
		if (status & FSTS_PPF) {
			rd->fault_at = (udi_ubit16_t)(FSTS_FIRST(status) % rd->fault_regs);
			rd->fault_left = (udi_ubit16_t)rd->fault_regs;
			read_record(rd, j);
			return;
		}
	} else {
		udi_memcpy(record, r, sizeof record);	/* the steps come over it */
		if (record[3].value & FAULT_F) {
			if (!rd->old_faults)
				take_record(rd, record);
			(void)step_write(j, rd->fault_reg + 16 * (udi_ubit32_t)rd->fault_at + 12,
					 FAULT_F);
			rd->fault_at = (udi_ubit16_t)((rd->fault_at + 1) % rd->fault_regs);
			if (--rd->fault_left > 0) {
				read_record(rd, j);
				return;
			}
			/* All were in use. The first may be again, and does not
			 * interrupt if that was before the last was cleared. */
			rd->fault_again = TRUE;
		}
	}
	rd->fault_step = -1;
	rd->old_faults = FALSE;
	if (rd->overflow) {
		lost_fault(rd);
		(void)step_write(j, R_FSTS, FSTS_PFO);
	}
	if (rd->armed && rd->have_msi) {
		/* A fault from after the last look interrupts now. */
		(void)step_write(j, R_FECTL, 0);
		(void)step_write(j, R_IECTL, 0);
	}
}

const hw_t vtd_hw = {
	"VT-d", REG_SIZE, intr_list, sizeof intr_list / sizeof intr_list[0], 0,
	probe, check, init, start, enable, stop,
	forget_all, forget_endpoint, forget_domain, write_done, doorbell,
	own_entry, get_did, block, attach, release, unattached,
	leaf, link, is_leaf, first_faults, next_faults
};
