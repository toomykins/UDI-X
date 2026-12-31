/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_smmuv3/smmuv3.c -- UDI driver for Arm's System MMU version 3,
 * the IOMMU of AArch64 systems. A udi_gio provider with the operations of
 * drivers/udi_vioiommu/viommu_gio.h. See PROVENANCE.md for the differences.
 * One region, strict C90.
 *
 * In memory there are
 *   the stream table, with an entry (STE) for each endpoint,
 *   page tables for each domain, and for stage 1 a context descriptor (CD),
 *   a queue of commands, with which the driver makes the SMMU forget what it
 *   has cached, and a queue of events, in which the SMMU reports faults.
 *
 * The stream table has two levels. At first all entries of the upper one lead
 * to the same lower page, whose entries treat an endpoint as one that is not
 * attached. A group of 64 endpoints gets a page of its own with the first
 * ATTACH to one of them.
 *
 * The driver serves one request at a time, in steps. Each step ends by naming
 * the next (cont), which run() calls at once, when memory has arrived, or when
 * the SMMU has executed the commands. The SMMU is done with them when it has
 * consumed the SYNC at the end of the batch. A timer looks at the queue in case
 * an interrupt got lost, and gives up after VIOMMU_SECONDS. The tables may still
 * be in use then, so the driver changes nothing more until the unbind switches
 * the SMMU off.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gio/gio_events.h"
#include "../udi_vioiommu/viommu_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5
#define CB_EVENT	6

/* ---- registers, 32 bits wide or pairs of them -------------------------- */

#define R_IDR0		0x00
#define  IDR0_S2P	0x00000001UL	/* translates in stage 2 */
#define  IDR0_S1P	0x00000002UL
#define  IDR0_TTF_AA64	0x00000008UL	/* page tables of AArch64 */
#define  IDR0_COHACC	0x00000010UL	/* reads tables through the caches */
#define  IDR0_HYP	0x00000200UL
#define  IDR0_TT_BE	0x00600000UL	/* TTENDIAN: 3 is big-endian only */
#define  IDR0_STALL	0x03000000UL	/* STALL_MODEL */
#define  IDR0_STALL_OPT	0x00000000UL	/* may stall a transaction after a fault */
#define  IDR0_STALL_ALL	0x02000000UL	/* always does */
#define  IDR0_2LEVEL	0x08000000UL
#define R_IDR1		0x04
#define  IDR1_PRESET	0x60000000UL	/* fixed addresses of tables or queues */
#define R_IDR5		0x14
#define  IDR5_4K	0x00000010UL
#define R_CR0		0x20
#define  CR0_SMMUEN	0x01
#define  CR0_EVENTQEN	0x04
#define  CR0_CMDQEN	0x08
#define  CR0_MASK	0x1F
#define R_CR0ACK	0x24
#define R_CR1		0x28
#define  CR1_CACHED	0x0D75		/* tables and queues: inner shareable, write-back */
#define R_CR2		0x2C
#define  CR2_RECINVSID	0x2		/* report endpoints beyond the table */
#define  CR2_PTM	0x4		/* ignore the CPUs' TLB invalidations */
#define R_GBPA		0x44
#define  GBPA_ABORT	0x00100000UL
#define  GBPA_UPDATE	0x80000000UL
#define R_IRQ_CTRL	0x50
#define  IRQ_GERROR	0x1
#define  IRQ_EVENTQ	0x4
#define  IRQ_MASK	0x7
#define R_IRQ_CTRLACK	0x54
#define R_GERROR	0x60		/* an error is active if its bit differs */
#define R_GERRORN	0x64		/* from the one here */
#define  GE_CMDQ	0x001UL
#define  GE_EVENTQ_ABT	0x004UL
#define  GE_SFM		0x100UL		/* the SMMU has given up */
#define R_GERROR_IRQ	0x68
#define R_STRTAB	0x80
#define R_STRTAB_CFG	0x88
#define R_CMDQ		0x90
#define R_CMDQ_PROD	0x98
#define R_CMDQ_CONS	0x9C
#define  CONS_ERR(v)	((v) >> 24 & 0x7F)
#define  CERROR_ILL	1
#define R_EVENTQ	0xA0
#define R_EVENTQ_IRQ	0xB0
#define P1_EVENTQ_PROD	0xA8		/* in page 1, at 0x10000 */
#define P1_EVENTQ_CONS	0xAC
#define  OVERFLOW	0x80000000UL	/* the same way as in GERROR */
#define MAP_SIZE	0x100B0UL
#define REG_SIZE	0x20000UL

#define BASE_ALLOC	0x40000000UL	/* upper half of the bases: allocate in caches */

/* ---- PIO --------------------------------------------------------------- */

/* words of the trans memory */
#define M_VALUE		0	/* in: L_CR0, L_IRQ, L_GBPA */
#define M_ACK		1	/* out: these and L_ACK, three in their order */
#define M_IDR0		4	/* out: L_ID */
#define M_IDR1		5
#define M_IDR5		6
#define M_CR0		7
#define M_GBPA		8
#define M_CR1		9	/* in: L_PROGRAM */
#define M_STRTAB	10	/* two */
#define M_STRTAB_CFG	12
#define M_CMDQ		13	/* two */
#define M_EVENTQ	15	/* two */
#define M_DO		17	/* in: L_RUN, DO_* */
#define M_PROD		18	/* in */
#define M_CONS		19	/* in */
#define M_ERRORS	20	/* in */
#define M_GERROR	21	/* out, and the rest */
#define M_GERRORN	22
#define M_CMDQ_CONS	23
#define M_EVENTQ_PROD	24
#define M_WORDS		25

#define DO_PROD		1
#define DO_CONS		2
#define DO_ERRORS	4

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STORE(w, R1)
#define ZERO(reg)	IMM(R1, 0), OUT(R1, reg)
/* Page 1 is beyond the 16 bits of an operand. */
#define PAGE1(reg)	IMM(R2, 1), SHL(R2, 16), ADDI(R2, reg)
#define PUT1(reg, w)	PAGE1(reg), LOAD(R1, w), { UDI_PIO_OUT_IND + R1, B4, R2 }
#define GET1(w, reg)	PAGE1(reg), { UDI_PIO_IN_IND + R1, B4, R2 }, STORE(w, R1)
#define ZERO1(reg)	PAGE1(reg), IMM(R1, 0), { UDI_PIO_OUT_IND + R1, B4, R2 }
#define UNLESS(bit, n)	LOAD(R0, M_DO), ANDI(R0, bit), SKIPNZ(R0), BR(n)

/* Entry points, of which there can be 7. */
#define L_ID		1
#define L_CR0		2
#define L_IRQ		3
#define L_GBPA		4
#define L_ACK		5
#define L_PROGRAM	6
#define L_RUN		7

static udi_pio_trans_t list[] = {
	LABEL(L_ID),
	GET(M_IDR0, R_IDR0), GET(M_IDR1, R_IDR1), GET(M_IDR5, R_IDR5),
	GET(M_CR0, R_CR0), GET(M_GBPA, R_GBPA),
	ENDI(0),

	LABEL(L_CR0), PUT(R_CR0, M_VALUE), BR(L_ACK),
	LABEL(L_IRQ), PUT(R_IRQ_CTRL, M_VALUE), BR(L_ACK),
	LABEL(L_GBPA), PUT(R_GBPA, M_VALUE),
	LABEL(L_ACK),
	GET(M_ACK, R_CR0ACK), GET(M_ACK + 1, R_IRQ_CTRLACK), GET(M_ACK + 2, R_GBPA),
	ENDI(0),

	/* The SMMU is off. No MSI: address 0 selects the interrupt lines. */
	LABEL(L_PROGRAM),
	PUT(R_CR1, M_CR1),
	IMM(R1, CR2_RECINVSID | CR2_PTM), OUT(R1, R_CR2),
	PUT(R_STRTAB, M_STRTAB), PUT(R_STRTAB + 4, M_STRTAB + 1),
	PUT(R_STRTAB_CFG, M_STRTAB_CFG),
	PUT(R_CMDQ, M_CMDQ), PUT(R_CMDQ + 4, M_CMDQ + 1),
	ZERO(R_CMDQ_PROD), ZERO(R_CMDQ_CONS),
	PUT(R_EVENTQ, M_EVENTQ), PUT(R_EVENTQ + 4, M_EVENTQ + 1),
	ZERO1(P1_EVENTQ_PROD), ZERO1(P1_EVENTQ_CONS),
	ZERO(R_GERROR_IRQ), ZERO(R_GERROR_IRQ + 4),
	ZERO(R_EVENTQ_IRQ), ZERO(R_EVENTQ_IRQ + 4),
	/* forget old errors */
	IN(R1, R_GERROR), OUT(R1, R_GERRORN),
	ENDI(0),

	LABEL(L_RUN),
	UNLESS(DO_ERRORS, 20), PUT(R_GERRORN, M_ERRORS),
	LABEL(20),
	UNLESS(DO_PROD, 21), PUT(R_CMDQ_PROD, M_PROD),
	LABEL(21),
	UNLESS(DO_CONS, 22), PUT1(P1_EVENTQ_CONS, M_CONS),
	LABEL(22),
	GET(M_GERROR, R_GERROR), GET(M_GERRORN, R_GERRORN),
	GET(M_CMDQ_CONS, R_CMDQ_CONS), GET1(M_EVENTQ_PROD, P1_EVENTQ_PROD),
	ENDI(0)
};

/*
 * Interrupt preprocessing. The SMMU's lines carry pulses: there is nothing to
 * clear, and nothing in the registers says whether a pulse was the SMMU's. So
 * the list claims each, and run() finds out what has changed.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define PIO_ORDER	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- structures in memory, as 64-bit words ----------------------------- */

#define PAGE		4096
#define PAGE_BITS	12

/* STE, 8 words. The names give the 32-bit half as well. */
#define STE_SIZE	64
#define STE_WORDS	8
#define STE0_LO_V	0x1UL
#define STE0_LO_BYPASS	(4UL << 1)
#define STE0_LO_STAGE1	(5UL << 1)
#define STE0_LO_STAGE2	(6UL << 1)
#define STE1_LO_CACHED	0xD4UL		/* CD fetches: as CR1_CACHED */
#define STE1_LO_S1STALLD 0x08000000UL	/* do not stall */
#define STE1_HI_SHCFG	0x1000UL	/* keep the shareability of the endpoint */
#define STE2_HI_SL0(n)	((udi_ubit32_t)(n) << 6)
#define STE2_HI_CACHED	0x3500UL	/* page table walks */
#define STE2_HI_PS(n)	((udi_ubit32_t)(n) << 16)
#define STE2_HI_AA64	0x00080000UL
#define STE2_HI_R	0x04000000UL	/* report faults */

/* CD, 8 words */
#define CD_SIZE		64
#define CD0_LO_CACHED	0x3500UL
#define CD0_LO_EPD1	0x40000000UL	/* no table for the upper addresses */
#define CD0_LO_V	0x80000000UL
#define CD0_HI_AA64	0x0200UL
#define CD0_HI_R	0x2000UL	/* report faults */
#define CD0_HI_A	0x4000UL	/* and abort them */
#define CD0_HI_ASET	0x8000UL	/* the ASID is not one of the CPUs' */
#define CD3_WB_DEVICE	0x04FFUL	/* MAIR: 0 is write-back, 1 device nGnRE */
#define CD3_NC_DEVICE	0x0444UL	/* 0 is non-cacheable */

/* The upper stream table: a pointer and the size of what it leads to. */
#define GROUP_BITS	6
#define GROUP		64
#define L1_SPAN		7		/* GROUP_BITS + 1 */
#define STRTAB_2LEVEL	(0x10000UL | GROUP_BITS << 6)
#define MAX_SID_BITS	16		/* a PCI segment */

/* page table entries */
#define PTE_LO_V	0x001UL
#define PTE_LO_TABLE	0x002UL		/* or a page, on the last level */
#define PTE_LO_SH_INNER	0x300UL
#define PTE_LO_SH_OUTER	0x200UL
#define PTE_LO_AF	0x400UL
#define PTE_LO_S1_DEVICE 0x004UL	/* AttrIndx 1 */
#define PTE_LO_S1_USER	0x040UL
#define PTE_LO_S1_RO	0x080UL
#define PTE_LO_S1_NG	0x800UL		/* tagged with the ASID */
#define PTE_HI_S1_XN	0x00600000UL
#define PTE_LO_S2_WB	0x03CUL
#define PTE_LO_S2_NC	0x014UL
#define PTE_LO_S2_DEVICE 0x004UL
#define PTE_LO_S2_R	0x040UL
#define PTE_LO_S2_W	0x080UL
#define PTE_HI_S2_XN	0x00400000UL
/* Bits for software: where a mapping begins and ends. UNMAP must not split one. */
#define PTE_HI_FIRST	0x00800000UL
#define PTE_HI_LAST	0x01000000UL

/* commands, 4 words of 32 bits */
#define CMD_CFGI_STE	0x03
#define CMD_CFGI_ALL	0x04
#define CMD_NH_ASID	0x11
#define CMD_NH_VA	0x12
#define CMD_EL2_ALL	0x20
#define CMD_S12_VMALL	0x28
#define CMD_S2_IPA	0x2A
#define CMD_NSNH_ALL	0x30
#define CMD_SYNC	0x46
#define SYNC_IRQ	0x1000UL
#define CMD_LEAF	1UL

/* events, 8 words of 32 bits */
#define EVENT_SIZE	32
#define EV_UUT		0x01		/* unsupported transaction */
#define EV_BAD_STREAMID	0x02
#define EV_BAD_STE	0x04
#define EV_DISABLED	0x06
#define EV_FORBIDDEN	0x07
#define EV_WALK_EABT	0x0B
#define EV_TRANSLATION	0x10
#define EV_PERMISSION	0x13
#define EV_TLB_CONFLICT	0x20
#define EV3_READ	0x8UL

/* ---- limits ------------------------------------------------------------ */

#define DOMAINS		64		/* context descriptors in a page */
#define MAX_TABLES	2048		/* page tables of all domains */
#define CMDQ_BITS	8		/* a page */
#define EVENTQ_BITS	7
#define MAX_VA		8		/* more entries: forget the whole domain */
#define BATCH		(MAX_VA + 1)

#define CTL_MS		1		/* how often to look at an acknowledgement */
#define CTL_LIMIT	1000
#define TICK_MS		100
#define TICK_LIMIT	(VIOMMU_SECONDS * 1000 / TICK_MS)

#define MAX_IRQS	4
#define EVENT_CBS	2

/* ---- state ------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	hi, lo;
} u64_t;

/* A page of DMA memory: a page table, a group of the stream table, or a queue. */
#define CHUNK		64
typedef struct table {
	struct table	*next;
	udi_dma_handle_t dmah;
	udi_boolean_t	have_dma;
	void		*va;
	u64_t		bus;
	udi_ubit32_t	group;			/* its number */
	/* for page tables */
	struct table	**link;			/* what points to it in the list */
	struct table	*above;
	udi_ubit16_t	above_i;		/* its entry there */
	udi_ubit16_t	used;			/* entries */
	union {
		struct table **chunk[512 / CHUNK];	/* the tables below, or NULL */
		udi_ubit8_t	domain[GROUP];	/* index + 1, or 0: not attached */
	} u;
} table_t;

typedef struct {
	udi_ubit32_t	id;
	udi_ubit32_t	refs;		/* endpoints */
	udi_boolean_t	used, bypass;
	table_t		*root;		/* the first of all its tables */
} domain_t;

typedef struct rdata rdata_t;
typedef void cont_t(rdata_t *rd);

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *mem_gcb;
	udi_dma_constraints_t constraints, l1_constraints;
	udi_boolean_t	have_constraints, have_l1_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*w;		/* trans memory */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel[MAX_IRQS];
	udi_ubit32_t	n_irqs;
	udi_ubit8_t	n_channels, n_attached, n_event_cbs;
	udi_ubit8_t	attr[8];
	udi_boolean_t	swap;		/* the CPU is big-endian */

	/* what the SMMU can do */
	udi_ubit32_t	idr0, gbpa;
	udi_boolean_t	stage2;
	udi_ubit8_t	sid_bits, pa_code, pa_bits, va_bits, top;	/* top: first level */
	udi_ubit8_t	cmdq_bits, eventq_bits;

	table_t		*shared, *cds, *cmdq, *eventq;
	table_t		*groups;
	udi_dma_handle_t l1_dmah;
	udi_boolean_t	have_l1;
	udi_ubit8_t	*l1;		/* NULL: the table has one level */
	u64_t		l1_bus;
	udi_boolean_t	bypass;		/* for endpoints that are not attached */

	/* switching the SMMU on and off */
	udi_ubit8_t	step;
	udi_index_t	ctl_label;	/* 0: none is running */
	udi_ubit32_t	ctl_mask, ctl_want;
	udi_ubit32_t	ctl_tries;
	udi_boolean_t	programmed;	/* it knows our tables */
	udi_boolean_t	stuck;		/* and cannot be stopped */

	/* the registers in operation */
	udi_boolean_t	io_busy, io_done, look_again, timer_on;
	udi_ubit8_t	wait_look;	/* cont waits: 1 for a look, 2 for this one */
	udi_ubit32_t	todo;		/* DO_* */
	udi_ubit32_t	cmdq_prod, eventq_cons, errors;

	/* the batch of commands */
	udi_ubit32_t	cmd[BATCH][4];
	udi_ubit8_t	n_cmd, cmd_errors;
	udi_boolean_t	cmd_busy;
	udi_ubit32_t	age;

	/* the request, see run() */
	gio_children_t	g;
	gio_child_t	child;
	gio_events_t	ev;
	udi_boolean_t	running, rerun;
	udi_boolean_t	allocating;
	cont_t		*cont;
	cont_t		*alloc_cont;
	udi_boolean_t	failed;
	udi_status_t	fail_status;
	udi_ubit32_t	endpoint, flags;
	domain_t	*dom, *old;
	u64_t		start, end, pos, phys;
	udi_status_t	result;
	table_t		*table;		/* new, or NULL: no memory */
	table_t		*above;		/* what it is for */
	udi_ubit16_t	above_i;
	table_t		*dead;		/* page tables that the SMMU may have cached */
	u64_t		va[MAX_VA];
	udi_ubit32_t	n_va;
	udi_ubit32_t	n_tables;
	domain_t	domain[DOMAINS];

	/* faults, as VIOMMU_OP_FAULT returns them */
	udi_ubit8_t	fault[VIOMMU_FAULTS][VIOMMU_FAULT_SIZE];
	udi_ubit8_t	fault_head, fault_n;
	udi_boolean_t	untold;		/* some are from before this client */
	udi_ubit8_t	reply[VIOMMU_GEOMETRY_SIZE];

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_requests, n_intr, n_late, n_faults;
};

/* what UDI guarantees for the primary region's data */
typedef char rdata_fits[sizeof (rdata_t) <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

static void run(rdata_t *rd);
static void begin(rdata_t *rd);
static void advance(rdata_t *rd);
static void leave(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- 64-bit numbers in C90 --------------------------------------------- */

static u64_t
make64(udi_ubit32_t hi, udi_ubit32_t lo)
{
	u64_t v;

	v.hi = hi;
	v.lo = lo;
	return v;
}

static udi_boolean_t
below(u64_t a, u64_t b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

static u64_t
add(u64_t a, u64_t b)
{
	a.lo += b.lo;
	a.hi += b.hi + (a.lo < b.lo);
	return a;
}

static u64_t
subtract(u64_t a, u64_t b)
{
	a.hi -= b.hi + (a.lo < b.lo);
	a.lo -= b.lo;
	return a;
}

/* 2^n - 1, for n from 1 to 63 */
static u64_t
ones(unsigned n)
{
	if (n >= 32)
		return make64((1UL << (n - 32)) - 1, 0xFFFFFFFFUL);
	return make64(0, (1UL << n) - 1);
}

static udi_boolean_t
aligned(u64_t a, u64_t mask)
{
	return !(a.lo & mask.lo) && !(a.hi & mask.hi);
}

static udi_ubit32_t
get_le32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
	       (udi_ubit32_t)p[3] << 24;
}

static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static u64_t
get_le64(const udi_ubit8_t *p)
{
	return make64(get_le32(p + 4), get_le32(p));
}

/* ---- memory that the SMMU reads ---------------------------------------- */

static udi_ubit32_t
swap32(const rdata_t *rd, udi_ubit32_t v)
{
	return rd->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

/*
 * Word i of a table. The SMMU may read it at any time, so it must change at
 * once. A 32-bit CPU needs two steps, with the half that has the valid bit
 * first when it goes and last when it comes. Its tables are all below 4 GiB, so
 * one valid pointer to a table can replace another.
 */
static void
put64(const rdata_t *rd, void *table, unsigned i, u64_t v)
{
	udi_ubit32_t lo = swap32(rd, v.lo), hi = swap32(rd, v.hi);
	volatile udi_ubit32_t *half = (udi_ubit32_t *)table + 2 * i;

	if (sizeof (unsigned long) == 8)
		((volatile unsigned long *)table)[i] = rd->swap ?
			(unsigned long)lo << 16 << 16 | hi :
			(unsigned long)hi << 16 << 16 | lo;
	else if (v.lo & 1) {
		half[1] = hi;
		half[0] = lo;
	} else {
		half[0] = lo;
		half[1] = hi;
	}
}

static u64_t
load64(const rdata_t *rd, const void *table, unsigned i)
{
	const udi_ubit32_t *half = (const udi_ubit32_t *)table + 2 * i;

	return make64(swap32(rd, half[1]), swap32(rd, half[0]));
}

static void
free_table(table_t *t)
{
	if (t == NULL)
		return;
	if (t->have_dma)
		udi_dma_free(t->dmah);
	udi_mem_free(t);
}

/* ---- pages, one at a time ---------------------------------------------- */

static void
allocated(rdata_t *rd)
{
	rd->allocating = FALSE;
	rd->cont = rd->alloc_cont;
	run(rd);
}

/* Whether the memory is one piece that the SMMU can address. */
static udi_boolean_t
one_piece(const udi_scgth_t *sg, udi_size_t size, u64_t mask, u64_t *bus)
{
	udi_ubit32_t length;

	if (sg->scgth_num_elements != 1)
		return FALSE;
	if (sg->scgth_format & UDI_SCGTH_64) {
		*bus = make64(sg->scgth_elements.el64p[0].block_busaddr.second_32,
			      sg->scgth_elements.el64p[0].block_busaddr.first_32);
		length = sg->scgth_elements.el64p[0].block_length;
	} else {
		*bus = make64(0, sg->scgth_elements.el32p[0].block_busaddr);
		length = sg->scgth_elements.el32p[0].block_length;
	}
	return length >= size && aligned(*bus, mask);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	table_t *t = rd->table;

	(void)gap;
	(void)single;
	t->dmah = h;
	t->have_dma = TRUE;
	t->va = mem;
	rd->swap = must_swap;
	if (mem == NULL || !one_piece(sg, PAGE, ones(PAGE_BITS), &t->bus) ||
	    below(ones(rd->pa_bits), t->bus)) {
		free_table(t);
		rd->table = NULL;
	}
	allocated(rd);
}

static void
got_node(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->table = mem;
	udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

/* A page of zeroes for rd->table, then cont. */
static void
new_table(rdata_t *rd, cont_t *cont)
{
	udi_assert(rd->table == NULL);
	rd->alloc_cont = cont;
	rd->allocating = TRUE;
	udi_mem_alloc(got_node, rd->mem_gcb, sizeof (table_t), 0);
}

static table_t *
take_table(rdata_t *rd)
{
	table_t *t = rd->table;

	rd->table = NULL;
	return t;
}

static void
got_chunk(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->above->u.chunk[rd->above_i / CHUNK] = mem;
	allocated(rd);
}

/* ---- commands ---------------------------------------------------------- */

static void tick(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* Add to the batch, for submit(). */
static void
command(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t w1, udi_ubit32_t w2, udi_ubit32_t w3)
{
	udi_ubit32_t *c = rd->cmd[rd->n_cmd++];

	c[0] = op;
	c[1] = w1;
	c[2] = w2;
	c[3] = w3;
}

static void
write_command(rdata_t *rd, udi_ubit32_t at, const udi_ubit32_t *c)
{
	udi_ubit32_t *q = (udi_ubit32_t *)rd->cmdq->va +
			  4 * (at & ((1UL << rd->cmdq_bits) - 1));
	int i;

	for (i = 0; i < 4; i++)
		q[i] = swap32(rd, c[i]);
}

/* The queue is empty and has room for the batch: got_ids() saw to that. */
static void
send_batch(rdata_t *rd)
{
	udi_ubit32_t mask = (2UL << rd->cmdq_bits) - 1;
	int i;

	for (i = 0; i < rd->n_cmd; i++) {
		write_command(rd, rd->cmdq_prod, rd->cmd[i]);
		rd->cmdq_prod = (rd->cmdq_prod + 1) & mask;
	}
	udi_dma_mem_barrier(rd->cmdq->dmah);
	rd->todo |= DO_PROD;
}

/* Send the batch, and call cont when the SMMU has executed it. */
static void
submit(rdata_t *rd, cont_t *cont)
{
	command(rd, CMD_SYNC | (rd->n_attached != 0 ? SYNC_IRQ : 0), 0, 0, 0);
	send_batch(rd);
	rd->cmd_busy = TRUE;
	rd->cmd_errors = 0;
	rd->age = 0;
	rd->cont = cont;
	start_timer(rd, TICK_MS);
}

static void
batch_done(rdata_t *rd)
{
	if (rd->cmd_errors == 1) {
		/* Nobody knows what became of the others: once more. */
		rd->cmd_errors++;
		send_batch(rd);
		return;
	}
	rd->cmd_busy = FALSE;
	rd->n_cmd = 0;
	stop_timer(rd);
}

/* ---- faults ------------------------------------------------------------ */

static void
lose_fault(rdata_t *rd)
{
	udi_ubit8_t *f;

	if (rd->fault_n == 0)
		return;
	f = rd->fault[(rd->fault_head + rd->fault_n - 1) % VIOMMU_FAULTS];
	put_le32(f + 12, get_le32(f + 12) + 1);
}

/* Keep the first faults and count the others: the first one says most about
 * what went wrong. */
static void
keep_fault(rdata_t *rd, const udi_ubit32_t *event)
{
	udi_ubit32_t type = swap32(rd, event[0]) & 0xFF, reason, flags = 0;
	udi_ubit8_t *f;

	rd->n_faults++;
	if (!rd->child.bound)
		rd->untold = TRUE;
	if (rd->fault_n == VIOMMU_FAULTS) {
		lose_fault(rd);
		return;
	}
	if (type == EV_BAD_STREAMID || type == EV_BAD_STE || type == EV_DISABLED)
		reason = VIOMMU_FAULT_DOMAIN;
	else if (type >= EV_TRANSLATION && type <= EV_PERMISSION)
		reason = VIOMMU_FAULT_MAPPING;
	else {
		reason = VIOMMU_FAULT_UNKNOWN;
		udi_debug_printf("udi_smmuv3: event %02x of endpoint %x\n",
				 (unsigned)type, (unsigned)swap32(rd, event[1]));
	}
	if (reason == VIOMMU_FAULT_MAPPING || type == EV_UUT || type == EV_FORBIDDEN ||
	    type == EV_WALK_EABT || type == EV_TLB_CONFLICT)
		flags = VIOMMU_FAULT_ADDRESS |
			(swap32(rd, event[3]) & EV3_READ ? VIOMMU_FAULT_READ :
			 VIOMMU_FAULT_WRITE);
	f = rd->fault[(rd->fault_head + rd->fault_n) % VIOMMU_FAULTS];
	rd->fault_n++;
	udi_memset(f, 0, VIOMMU_FAULT_SIZE);
	put_le32(f, reason);
	put_le32(f + 4, flags);
	put_le32(f + 8, swap32(rd, event[1]));
	if (flags & VIOMMU_FAULT_ADDRESS) {
		put_le32(f + 16, swap32(rd, event[4]));
		put_le32(f + 20, swap32(rd, event[5]));
	}
	gio_events_send(&rd->ev, VIOMMU_EVENT_FAULT);
}

static void
take_events(rdata_t *rd, udi_ubit32_t prod)
{
	udi_ubit32_t size = 1UL << rd->eventq_bits, mask = 2 * size - 1;
	udi_ubit32_t n = (prod - rd->eventq_cons) & mask;

	if (n == 0 && !((prod ^ rd->eventq_cons) & OVERFLOW))
		return;
	udi_dma_mem_barrier(rd->eventq->dmah);
	if (n > size) {
		udi_debug_printf("udi_smmuv3: impossible event queue index %x\n",
				 (unsigned)prod);
		n = 0;
		lose_fault(rd);
	}
	for (; n > 0; n--)
		keep_fault(rd, (udi_ubit32_t *)rd->eventq->va + EVENT_SIZE / 4 *
			   ((prod - n) & (size - 1)));
	if ((prod ^ rd->eventq_cons) & OVERFLOW)
		lose_fault(rd);
	rd->eventq_cons = prod & (mask | OVERFLOW);
	rd->todo |= DO_CONS;
}

/* ---- the registers in operation ---------------------------------------- */

static void
fail(rdata_t *rd, udi_status_t st)
{
	if (rd->failed)
		return;
	udi_debug_printf("udi_smmuv3: the device failed, status %x\n", (unsigned)st);
	rd->failed = TRUE;
	rd->fail_status = st;
	rd->cmd_busy = FALSE;
	rd->wait_look = 0;
	stop_timer(rd);
}

static udi_status_t
dead_status(const rdata_t *rd)
{
	return rd->fail_status == UDI_STAT_NOT_RESPONDING ? UDI_STAT_NOT_RESPONDING :
	       UDI_STAT_HW_PROBLEM;
}

/* The SMMU has stopped at a command. Replace an illegal one, which must have
 * been damaged in memory, and let it go on. */
static void
command_error(rdata_t *rd, udi_ubit32_t cons)
{
	static const udi_ubit32_t nothing[4] = { CMD_SYNC, 0, 0, 0 };

	udi_debug_printf("udi_smmuv3: error %u at command %x\n",
			 (unsigned)CONS_ERR(cons), (unsigned)(cons & 0xFFFFF));
	if (!rd->cmd_busy || rd->cmd_errors != 0) {
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->cmd_errors = 1;
	if (CONS_ERR(cons) == CERROR_ILL) {
		write_command(rd, cons, nothing);
		udi_dma_mem_barrier(rd->cmdq->dmah);
	}
}

/* L_RUN has read the registers. */
static void
look(rdata_t *rd)
{
	udi_ubit32_t gerror = rd->w[M_GERROR], cons = rd->w[M_CMDQ_CONS];
	udi_ubit32_t active = gerror ^ rd->w[M_GERRORN];

	if (rd->wait_look == 2)
		rd->wait_look = 0;
	if (rd->failed)
		return;
	if (gerror == 0xFFFFFFFFUL) {
		fail(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	/* Faults first: a client that gets the answer to an UNMAP then has
	 * those from before it. */
	take_events(rd, rd->w[M_EVENTQ_PROD]);
	if (active != 0) {
		rd->errors = gerror;
		rd->todo |= DO_ERRORS;
		if (active & GE_EVENTQ_ABT)
			lose_fault(rd);
		if (active & GE_SFM) {
			fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (active & GE_CMDQ) {
			command_error(rd, cons);
			return;
		}
	}
	if (rd->cmd_busy && !(rd->todo & DO_PROD) &&
	    (cons & ((2UL << rd->cmdq_bits) - 1)) == rd->cmdq_prod)
		batch_done(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	rd->io_busy = FALSE;
	if (rd->ctl_label != 0) {
		rd->io_done = st == UDI_OK;
		advance(rd);
	} else if (rd->unbind != NULL)
		leave(rd);
	else {
		if (st == UDI_OK)
			rd->io_done = TRUE;
		else
			fail(rd, UDI_STAT_HW_PROBLEM);
		run(rd);
	}
}

static void
start_io(rdata_t *rd, udi_index_t label)
{
	rd->io_busy = TRUE;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->w);
}

/* The end of the request, or of the first commands during the bind. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	if (rd->bound_cb != NULL) {
		bind_fail(rd, "no answer to commands", UDI_STAT_CANNOT_BIND);
		return;
	}
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

/* Do whatever can be done now. Callbacks may come back here before the call
 * that causes them returns, and then only make the loop go on. */
static void
run(rdata_t *rd)
{
	cont_t *cont;

	rd->rerun = TRUE;
	if (rd->running)
		return;
	rd->running = TRUE;
	while (rd->rerun) {
		rd->rerun = FALSE;
		if (rd->io_done) {
			rd->io_done = FALSE;
			look(rd);
		}
		if (rd->cont != NULL && !rd->allocating && !rd->cmd_busy &&
		    rd->wait_look == 0) {
			cont = rd->cont;
			rd->cont = NULL;
			rd->rerun = TRUE;
			if (rd->failed && cont != begin)
				finish(rd, rd->fail_status);
			else
				cont(rd);
		}
		if ((rd->todo != 0 || rd->look_again) && !rd->io_busy &&
		    !rd->io_done && !rd->failed && rd->unbind == NULL) {
			rd->w[M_DO] = rd->todo;
			rd->w[M_PROD] = rd->cmdq_prod;
			rd->w[M_CONS] = rd->eventq_cons;
			rd->w[M_ERRORS] = rd->errors;
			rd->todo = 0;
			rd->look_again = FALSE;
			if (rd->wait_look != 0)
				rd->wait_look = 2;
			start_io(rd, L_RUN);
		}
	}
	rd->running = FALSE;
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->ctl_label != 0) {
		start_io(rd, L_ACK);
		return;
	}
	if (!rd->cmd_busy)
		return;
	rd->n_late++;
	if (rd->ev.unbind != NULL)
		fail(rd, UDI_STAT_TERMINATED);
	else if (++rd->age > TICK_LIMIT)
		fail(rd, UDI_STAT_TIMEOUT);
	else
		start_timer(rd, TICK_MS);
	rd->look_again = TRUE;
	run(rd);
}

/* ---- page tables ------------------------------------------------------- */

/* The bits of an address below what an entry on this level covers. */
static u64_t
level_mask(int level)
{
	return ones((unsigned)(PAGE_BITS + 9 * (3 - level)));
}

static unsigned
index_of(u64_t a, int level)
{
	unsigned shift = (unsigned)(PAGE_BITS + 9 * (3 - level));

	if (shift >= 32)
		return a.hi >> (shift - 32) & 511;
	return (a.lo >> shift | a.hi << (31 - shift) << 1) & 511;
}

static table_t *
table_below(const table_t *t, unsigned i)
{
	return t->u.chunk[i / CHUNK] == NULL ? NULL : t->u.chunk[i / CHUNK][i % CHUNK];
}

/* Find the first page or block that covers *pos or something behind it up to
 * end. *pos moves there if it was unmapped. */
static udi_boolean_t
find_leaf(rdata_t *rd, u64_t *pos, u64_t end, table_t **where, unsigned *i, int *level)
{
	table_t *t, *next;
	u64_t mask;
	int l;

	while (!below(end, *pos)) {
		t = rd->dom->root;
		for (l = rd->top; ; l++) {
			*i = index_of(*pos, l);
			next = l < 3 ? table_below(t, *i) : NULL;
			if (next == NULL)
				break;
			t = next;
		}
		if (load64(rd, t->va, *i).lo & PTE_LO_V) {
			*where = t;
			*level = l;
			return TRUE;
		}
		mask = level_mask(l);
		pos->lo |= mask.lo;
		pos->hi |= mask.hi;
		*pos = add(*pos, make64(0, 1));
	}
	return FALSE;
}

static u64_t
leaf_entry(const rdata_t *rd, int level)
{
	u64_t e = rd->phys;
	udi_boolean_t coherent = (rd->idr0 & IDR0_COHACC) != 0;

	e.lo |= PTE_LO_V | (level == 3 ? PTE_LO_TABLE : 0) | PTE_LO_AF |
		(coherent ? PTE_LO_SH_INNER : PTE_LO_SH_OUTER);
	if (rd->stage2) {
		e.hi |= PTE_HI_S2_XN;
		e.lo |= rd->flags & VIOMMU_MAP_MMIO ? PTE_LO_S2_DEVICE :
			coherent ? PTE_LO_S2_WB : PTE_LO_S2_NC;
		e.lo |= rd->flags & VIOMMU_MAP_READ ? PTE_LO_S2_R : 0;
		e.lo |= rd->flags & VIOMMU_MAP_WRITE ? PTE_LO_S2_W : 0;
	} else {
		/* Stage 1 has no page that can only be written. */
		e.hi |= PTE_HI_S1_XN;
		e.lo |= PTE_LO_S1_USER | PTE_LO_S1_NG;
		e.lo |= rd->flags & VIOMMU_MAP_MMIO ? PTE_LO_S1_DEVICE : 0;
		e.lo |= rd->flags & VIOMMU_MAP_WRITE ? 0 : PTE_LO_S1_RO;
	}
	return e;
}

static void
free_page_tables(rdata_t *rd, table_t *t)
{
	table_t *next;
	unsigned i;

	for (; t != NULL; t = next) {
		next = t->next;
		for (i = 0; i < NELEM(t->u.chunk); i++)
			if (t->u.chunk[i] != NULL)
				udi_mem_free(t->u.chunk[i]);
		free_table(t);
		rd->n_tables--;
	}
}

/* Take a table out if it is empty, and then perhaps the one above. The SMMU
 * may still go through them, so they are freed after the next SYNC. */
static void
prune(rdata_t *rd, table_t *t)
{
	table_t *above;

	for (; t->used == 0 && t != rd->dom->root; t = above) {
		above = t->above;
		put64(rd, above->va, t->above_i, make64(0, 0));
		udi_dma_mem_barrier(above->dmah);
		above->u.chunk[t->above_i / CHUNK][t->above_i % CHUNK] = NULL;
		above->used--;
		*t->link = t->next;
		if (t->next != NULL)
			t->next->link = t->link;
		t->next = rd->dead;
		rd->dead = t;
	}
}

static void forget(rdata_t *rd);

/* Clear what is mapped from pos to end, a table in each step. Then make the
 * SMMU forget it, and answer with rd->result. */
static void
clear_step(rdata_t *rd)
{
	table_t *t, *last = NULL;
	unsigned i;
	int level;

	while (find_leaf(rd, &rd->pos, rd->end, &t, &i, &level)) {
		if (last != NULL && t != last) {
			udi_dma_mem_barrier(last->dmah);
			prune(rd, last);
			rd->cont = clear_step;
			return;
		}
		last = t;
		put64(rd, t->va, i, make64(0, 0));
		t->used--;
		if (rd->n_va < MAX_VA)
			rd->va[rd->n_va] = rd->pos;
		rd->n_va++;
		rd->pos = add(rd->pos, add(level_mask(level), make64(0, 1)));
	}
	if (last != NULL) {
		udi_dma_mem_barrier(last->dmah);
		prune(rd, last);
	}
	forget(rd);
}

/* the last step of a request */
static void
done(rdata_t *rd)
{
	table_t *dead = rd->dead;

	rd->dead = NULL;
	free_page_tables(rd, dead);
	finish(rd, rd->result);
}

/* The commands that drop a whole domain from the TLB. */
static void
forget_domain(rdata_t *rd, const domain_t *d)
{
	udi_ubit32_t tag = (udi_ubit32_t)(d - rd->domain) + 1;

	if (rd->stage2)
		command(rd, CMD_S12_VMALL, tag, 0, 0);
	else
		command(rd, CMD_NH_ASID, tag << 16, 0, 0);
}

static void
forget(rdata_t *rd)
{
	udi_ubit32_t tag = (udi_ubit32_t)(rd->dom - rd->domain) + 1, i;

	if (rd->n_va == 0 && rd->dead == NULL) {
		done(rd);
		return;
	}
	/* Commands for single addresses only cover the last level. */
	if (rd->dead != NULL || rd->n_va > MAX_VA || rd->n_va >= 1UL << rd->cmdq_bits)
		forget_domain(rd, rd->dom);
	else
		for (i = 0; i < rd->n_va; i++)
			command(rd, rd->stage2 ? CMD_S2_IPA : CMD_NH_VA,
				rd->stage2 ? tag : tag << 16,
				rd->va[i].lo | CMD_LEAF, rd->va[i].hi);
	submit(rd, done);
}

/* No memory for a table. Take back what was mapped so far. */
static void
map_undo(rdata_t *rd)
{
	rd->result = VIOMMU_STAT(VIOMMU_S_NOMEM);
	rd->n_va = 0;
	prune(rd, rd->above);
	if (!below(rd->start, rd->pos)) {
		forget(rd);
		return;
	}
	rd->end = subtract(rd->pos, make64(0, 1));
	rd->pos = rd->start;
	rd->cont = clear_step;
}

static void map_step(rdata_t *rd);

static void
map_link(rdata_t *rd)
{
	table_t *t = take_table(rd);
	u64_t e;

	if (t == NULL) {
		map_undo(rd);
		return;
	}
	rd->n_tables++;
	t->next = rd->dom->root->next;
	if (t->next != NULL)
		t->next->link = &t->next;
	t->link = &rd->dom->root->next;
	rd->dom->root->next = t;
	t->above = rd->above;
	t->above_i = rd->above_i;
	rd->above->used++;
	rd->above->u.chunk[rd->above_i / CHUNK][rd->above_i % CHUNK] = t;
	udi_dma_mem_barrier(t->dmah);
	e = t->bus;
	e.lo |= PTE_LO_V | PTE_LO_TABLE;
	put64(rd, rd->above->va, rd->above_i, e);
	udi_dma_mem_barrier(rd->above->dmah);
	rd->cont = map_step;
}

/* Fill entries of one table, or get one that is missing. */
static void
map_step(rdata_t *rd)
{
	table_t *t = rd->dom->root, *next;
	u64_t mask, last, e;
	unsigned i;
	int l;

	for (l = rd->top; ; l++, t = next) {
		i = index_of(rd->pos, l);
		mask = level_mask(l);
		last = add(rd->pos, mask);
		next = l < 3 ? table_below(t, i) : NULL;
		/* levels 1 and 2 have blocks of 1 GiB and 2 MiB */
		if (l > 0 && next == NULL && aligned(rd->pos, mask) &&
		    aligned(rd->phys, mask) && !below(rd->end, last))
			break;
		if (next != NULL)
			continue;
		rd->above = t;
		rd->above_i = (udi_ubit16_t)i;
		if (t->u.chunk[i / CHUNK] == NULL) {
			rd->alloc_cont = map_step;
			rd->allocating = TRUE;
			udi_mem_alloc(got_chunk, rd->mem_gcb, CHUNK * sizeof (table_t *), 0);
		} else if (rd->n_tables >= MAX_TABLES)
			map_undo(rd);
		else
			new_table(rd, map_link);
		return;
	}
	for (;;) {
		e = leaf_entry(rd, l);
		if (!below(rd->start, rd->pos))
			e.hi |= PTE_HI_FIRST;
		if (!below(last, rd->end))
			e.hi |= PTE_HI_LAST;
		put64(rd, t->va, i, e);
		t->used++;
		rd->pos = add(last, make64(0, 1));
		rd->phys = add(rd->phys, add(mask, make64(0, 1)));
		last = add(rd->pos, mask);
		if (++i == 512 || below(rd->end, last) ||
		    (l < 3 && table_below(t, i) != NULL))
			break;
	}
	udi_dma_mem_barrier(t->dmah);
	/* The SMMU does not cache that there was nothing: no commands. */
	rd->cont = below(rd->end, rd->pos) ? done : map_step;
}

static void
begin_map(rdata_t *rd)
{
	table_t *t;
	unsigned i;
	int level;

	rd->pos = rd->start;
	if (find_leaf(rd, &rd->pos, rd->end, &t, &i, &level)) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
		return;
	}
	rd->pos = rd->start;
	rd->cont = map_step;
}

/* Each mapping that the range touches must lie in it. */
static void
begin_unmap(rdata_t *rd)
{
	table_t *t;
	u64_t pos = rd->start, mask, e = { 0, 0 };
	unsigned i;
	int level;
	udi_boolean_t first = TRUE;

	while (find_leaf(rd, &pos, rd->end, &t, &i, &level)) {
		e = load64(rd, t->va, i);
		mask = level_mask(level);
		if ((first && !(e.hi & PTE_HI_FIRST)) || !aligned(pos, mask) ||
		    below(rd->end, add(pos, mask))) {
			finish(rd, VIOMMU_STAT(VIOMMU_S_RANGE));
			return;
		}
		first = FALSE;
		pos = add(pos, add(mask, make64(0, 1)));
	}
	if (!first && !(e.hi & PTE_HI_LAST)) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_RANGE));
		return;
	}
	rd->pos = rd->start;
	rd->n_va = 0;
	rd->cont = clear_step;
}

/* ---- domains ----------------------------------------------------------- */

static domain_t *
find_domain(rdata_t *rd, udi_ubit32_t id)
{
	int i;

	for (i = 0; i < DOMAINS; i++)
		if (rd->domain[i].used && rd->domain[i].id == id)
			return &rd->domain[i];
	return NULL;
}

/* The SMMU does not use it any more. */
static void
free_domain(rdata_t *rd, domain_t *d)
{
	free_page_tables(rd, d->root);
	d->root = NULL;
	d->used = FALSE;
}

/* The context descriptor for stage 1. Nothing refers to it yet. */
static void
write_cd(rdata_t *rd, const domain_t *d)
{
	udi_ubit32_t slot = (udi_ubit32_t)(d - rd->domain);
	udi_ubit8_t *cd = (udi_ubit8_t *)rd->cds->va + slot * CD_SIZE;
	udi_boolean_t coherent = (rd->idr0 & IDR0_COHACC) != 0;
	int i;

	for (i = 2; i < CD_SIZE / 8; i++)
		put64(rd, cd, (unsigned)i, make64(0, 0));
	put64(rd, cd, 1, d->root->bus);
	put64(rd, cd, 3, make64(0, coherent ? CD3_WB_DEVICE : CD3_NC_DEVICE));
	put64(rd, cd, 0, make64((slot + 1) << 16 | CD0_HI_ASET | CD0_HI_A | CD0_HI_R |
				CD0_HI_AA64 | rd->pa_code,
				CD0_LO_V | CD0_LO_EPD1 | (coherent ? CD0_LO_CACHED : 0) |
				(64U - rd->va_bits)));
	udi_dma_mem_barrier(rd->cds->dmah);
}

/* ---- the stream table -------------------------------------------------- */

/* The entry for an endpoint in domain d, or in none. */
static void
make_ste(const rdata_t *rd, const domain_t *d, u64_t ste[STE_WORDS])
{
	udi_ubit32_t slot;

	udi_memset(ste, 0, STE_WORDS * sizeof ste[0]);
	ste[1].hi = STE1_HI_SHCFG;
	if (d == NULL ? rd->bypass : d->bypass)
		ste[0].lo = STE0_LO_V | STE0_LO_BYPASS;
	if (d == NULL || d->bypass)
		return;
	slot = (udi_ubit32_t)(d - rd->domain);
	if (rd->stage2) {
		ste[0].lo = STE0_LO_V | STE0_LO_STAGE2;
		ste[2].lo = slot + 1;
		ste[2].hi = (64U - rd->va_bits) | STE2_HI_SL0(2 - rd->top) |
			    (rd->idr0 & IDR0_COHACC ? STE2_HI_CACHED : 0) |
			    STE2_HI_PS(rd->pa_code) | STE2_HI_AA64 | STE2_HI_R;
		ste[3] = d->root->bus;
	} else {
		ste[0] = add(rd->cds->bus, make64(0, slot * CD_SIZE));
		ste[0].lo |= STE0_LO_V | STE0_LO_STAGE1;
		if (rd->idr0 & IDR0_COHACC)
			ste[1].lo |= STE1_LO_CACHED;
		if ((rd->idr0 & IDR0_STALL) == IDR0_STALL_OPT)
			ste[1].lo |= STE1_LO_S1STALLD;
	}
}

/* An entry that is valid must become invalid, or keep words 1 to 7. */
static void
write_ste(rdata_t *rd, table_t *t, unsigned i, const u64_t ste[STE_WORDS])
{
	udi_ubit8_t *at = (udi_ubit8_t *)t->va + i * STE_SIZE;
	unsigned k;

	if (!(ste[0].lo & STE0_LO_V)) {
		put64(rd, at, 0, ste[0]);
		udi_dma_mem_barrier(t->dmah);
	}
	for (k = 1; k < STE_WORDS; k++)
		put64(rd, at, k, ste[k]);
	udi_dma_mem_barrier(t->dmah);
	put64(rd, at, 0, ste[0]);
	udi_dma_mem_barrier(t->dmah);
}

static void
fill_group(rdata_t *rd, table_t *t)
{
	u64_t ste[STE_WORDS];
	unsigned i;

	make_ste(rd, NULL, ste);
	for (i = 0; i < GROUP; i++)
		if (t->u.domain[i] == 0)
			write_ste(rd, t, i, ste);
}

static table_t *
find_group(const rdata_t *rd, udi_ubit32_t n)
{
	table_t *t;

	for (t = rd->groups; t != NULL && t->group != n; t = t->next)
		;
	return t;
}

static void
link_group(rdata_t *rd, udi_ubit32_t n, table_t *t)
{
	u64_t e = t->bus;

	e.lo |= L1_SPAN;
	put64(rd, rd->l1, n, e);
	udi_dma_mem_barrier(rd->l1_dmah);
}

static domain_t *
domain_of(rdata_t *rd, udi_ubit32_t endpoint)
{
	table_t *t = find_group(rd, endpoint / GROUP);
	udi_ubit8_t n = t == NULL ? 0 : t->u.domain[endpoint % GROUP];

	return n == 0 ? NULL : &rd->domain[n - 1];
}

/* ---- ATTACH and DETACH ------------------------------------------------- */

static void
free_old(rdata_t *rd)
{
	free_domain(rd, rd->old);
	finish(rd, UDI_OK);
}

/* The endpoint has left rd->old. A domain ends with its last endpoint. */
static void
drop_old(rdata_t *rd)
{
	if (rd->old == NULL || rd->old->refs != 0)
		finish(rd, UDI_OK);
	else if (rd->old->bypass)
		free_old(rd);
	else {
		forget_domain(rd, rd->old);
		submit(rd, free_old);
	}
}

/* The endpoint's entry is invalid, and the SMMU knows it. */
static void
switch_endpoint(rdata_t *rd)
{
	table_t *t = find_group(rd, rd->endpoint / GROUP);
	unsigned i = rd->endpoint % GROUP;
	u64_t ste[STE_WORDS];

	if (rd->old != NULL)
		rd->old->refs--;
	if (rd->dom != NULL)
		rd->dom->refs++;
	t->u.domain[i] = (udi_ubit8_t)(rd->dom == NULL ? 0 : rd->dom - rd->domain + 1);
	make_ste(rd, rd->dom, ste);
	write_ste(rd, t, i, ste);
	/* This also covers the upper table and the context descriptor. */
	command(rd, CMD_CFGI_STE, rd->endpoint, 0, 0);
	submit(rd, drop_old);
}

/* Move the endpoint from domain old to dom. Either may be NULL. */
static void
stop_endpoint(rdata_t *rd)
{
	table_t *t = find_group(rd, rd->endpoint / GROUP);
	udi_ubit8_t *at = (udi_ubit8_t *)t->va + rd->endpoint % GROUP * STE_SIZE;
	u64_t ste = load64(rd, at, 0);

	if (!(ste.lo & STE0_LO_V)) {
		switch_endpoint(rd);
		return;
	}
	ste.lo &= ~STE0_LO_V;
	put64(rd, at, 0, ste);
	udi_dma_mem_barrier(t->dmah);
	command(rd, CMD_CFGI_STE, rd->endpoint, 0, 0);
	submit(rd, switch_endpoint);
}

static void
attach_group(rdata_t *rd)
{
	table_t *t = take_table(rd);

	if (t == NULL) {
		if (rd->dom->refs == 0)
			free_domain(rd, rd->dom);
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
		return;
	}
	t->group = rd->endpoint / GROUP;
	t->next = rd->groups;
	rd->groups = t;
	/* The same contents as in the shared page, so the SMMU may take either
	 * until an entry changes. */
	fill_group(rd, t);
	link_group(rd, t->group, t);
	stop_endpoint(rd);
}

static void
attach_endpoint(rdata_t *rd)
{
	if (find_group(rd, rd->endpoint / GROUP) == NULL)
		new_table(rd, attach_group);
	else
		stop_endpoint(rd);
}

static void
attach_root(rdata_t *rd)
{
	domain_t *d = rd->dom;

	d->root = take_table(rd);
	if (d->root == NULL) {
		d->used = FALSE;
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
		return;
	}
	rd->n_tables++;
	if (!rd->stage2)
		write_cd(rd, d);
	attach_endpoint(rd);
}

static void
begin_attach(rdata_t *rd, udi_ubit32_t id)
{
	domain_t *d = find_domain(rd, id);
	udi_boolean_t bypass = (rd->flags & VIOMMU_ATTACH_BYPASS) != 0;
	int i;

	rd->old = domain_of(rd, rd->endpoint);
	rd->dom = d;
	if (d != NULL) {
		if (d->bypass != bypass)
			finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
		else if (d == rd->old)
			finish(rd, UDI_OK);
		else
			attach_endpoint(rd);
		return;
	}
	for (i = 0; i < DOMAINS && rd->domain[i].used; i++)
		;
	if (i == DOMAINS || (!bypass && rd->n_tables >= MAX_TABLES)) {
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOMEM));
		return;
	}
	rd->dom = d = &rd->domain[i];
	d->id = id;
	d->refs = 0;
	d->bypass = bypass;
	d->used = TRUE;
	if (bypass)
		attach_endpoint(rd);
	else
		new_table(rd, attach_root);
}

/* ---- requests ---------------------------------------------------------- */

static void
set_bypass(rdata_t *rd, udi_boolean_t on)
{
	table_t *t;

	if (on == rd->bypass) {
		finish(rd, UDI_OK);
		return;
	}
	rd->bypass = on;
	if (rd->l1 != NULL)
		fill_group(rd, rd->shared);
	for (t = rd->groups; t != NULL; t = t->next)
		fill_group(rd, t);
	command(rd, CMD_CFGI_ALL, 0, 31, 0);
	rd->result = UDI_OK;
	submit(rd, done);
}

static void
read_fault(rdata_t *rd)
{
	udi_memset(rd->reply, 0, sizeof rd->reply);
	if (rd->fault_n == 0)
		put_le32(rd->reply, VIOMMU_FAULT_NONE);
	else {
		udi_memcpy(rd->reply, rd->fault[rd->fault_head], VIOMMU_FAULT_SIZE);
		rd->fault_head = (udi_ubit8_t)((rd->fault_head + 1) % VIOMMU_FAULTS);
		rd->fault_n--;
	}
	gio_events_reply(rd, rd->reply, VIOMMU_FAULT_SIZE, rd->path);
}

static void
geometry(rdata_t *rd)
{
	u64_t last = ones(rd->va_bits);

	udi_memset(rd->reply, 0, sizeof rd->reply);
	put_le32(rd->reply, 0x40201000UL);	/* 4 KiB, 2 MiB, 1 GiB */
	put_le32(rd->reply + 16, last.lo);
	put_le32(rd->reply + 20, last.hi);
	put_le32(rd->reply + 28, 0xFFFFFFFFUL);
	put_le32(rd->reply + 32, VIOMMU_CAN_MAP | VIOMMU_CAN_MMIO | VIOMMU_CAN_BYPASS);
	put_le32(rd->reply + 36, rd->bypass);
	gio_events_reply(rd, rd->reply, VIOMMU_GEOMETRY_SIZE, rd->path);
}

/* Check the range of MAP and UNMAP, and take it. */
static udi_status_t
take_range(rdata_t *rd, udi_ubit32_t op, const udi_ubit8_t *arg)
{
	u64_t mask = ones(PAGE_BITS), size;

	rd->start = get_le64(arg + 8);
	rd->end = get_le64(arg + 16);
	if (!below(rd->start, rd->end) || !aligned(rd->start, mask) ||
	    (rd->end.lo & mask.lo) != mask.lo || below(ones(rd->va_bits), rd->end))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (op == VIOMMU_OP_UNMAP)
		return UDI_OK;
	rd->phys = get_le64(arg + 24);
	size = subtract(rd->end, rd->start);
	if (!aligned(rd->phys, mask) || below(ones(rd->pa_bits), rd->phys) ||
	    below(ones(rd->pa_bits), add(rd->phys, size)))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (!(rd->flags & (VIOMMU_MAP_READ | VIOMMU_MAP_WRITE)))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
begin_mapping(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t id)
{
	rd->dom = find_domain(rd, id);
	rd->result = UDI_OK;
	if (rd->dom == NULL)
		finish(rd, VIOMMU_STAT(VIOMMU_S_NOENT));
	else if (rd->dom->bypass)
		finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
	else if (op == VIOMMU_OP_MAP)
		begin_map(rd);
	else
		begin_unmap(rd);
}

/* the operations with an argument for the driver */
static const struct {
	udi_ubit8_t	op, size, flags_at, flags;
} requests[] = {
	{ VIOMMU_OP_ATTACH, VIOMMU_ATTACH_SIZE, 8, VIOMMU_ATTACH_BYPASS },
	{ VIOMMU_OP_DETACH, VIOMMU_DETACH_SIZE, 0, 0 },
	{ VIOMMU_OP_MAP, VIOMMU_MAP_SIZE, 4,
	  VIOMMU_MAP_READ | VIOMMU_MAP_WRITE | VIOMMU_MAP_MMIO },
	{ VIOMMU_OP_UNMAP, VIOMMU_UNMAP_SIZE, 0, 0 },
	{ VIOMMU_OP_BYPASS, VIOMMU_BYPASS_SIZE, 0, 0 }
};

static void
begin(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t arg[VIOMMU_MAP_SIZE];
	udi_ubit32_t id;
	udi_status_t st = UDI_OK;
	unsigned i;

	for (i = 0; i < NELEM(requests) && requests[i].op != cb->op; i++)
		;
	if (i == NELEM(requests)) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (len != requests[i].size) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	udi_memset(arg, 0, sizeof arg);
	udi_buf_read(cb->data_buf, 0, len, arg);
	id = get_le32(arg);
	rd->endpoint = get_le32(arg + 4);
	rd->flags = requests[i].flags_at == 0 ? 0 : get_le32(arg + requests[i].flags_at);
	if (cb->op == VIOMMU_OP_MAP || cb->op == VIOMMU_OP_UNMAP)
		st = take_range(rd, cb->op, arg);
	if (cb->op == VIOMMU_OP_BYPASS && id > 1)
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (rd->flags & ~(udi_ubit32_t)requests[i].flags)
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK && rd->failed)
		st = dead_status(rd);
	if (st == UDI_OK && (cb->op == VIOMMU_OP_ATTACH || cb->op == VIOMMU_OP_DETACH) &&
	    rd->endpoint >> rd->sid_bits != 0)
		st = VIOMMU_STAT(VIOMMU_S_NOENT);
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	rd->n_requests++;
	switch (cb->op) {
	case VIOMMU_OP_ATTACH:
		begin_attach(rd, id);
		break;
	case VIOMMU_OP_DETACH:
		rd->old = find_domain(rd, id);
		rd->dom = NULL;
		if (rd->old == NULL)
			finish(rd, VIOMMU_STAT(VIOMMU_S_NOENT));
		else if (rd->old != domain_of(rd, rd->endpoint))
			finish(rd, VIOMMU_STAT(VIOMMU_S_INVAL));
		else
			stop_endpoint(rd);
		break;
	case VIOMMU_OP_BYPASS:
		set_bypass(rd, id != 0);
		break;
	default:
		begin_mapping(rd, cb->op, id);
		break;
	}
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->ev;
}

/* A client that leaves while the driver stays leaves its domains behind. */
void
gio_events_quiet(void *rdata)
{
	rdata_t *rd = rdata;

	rd->untold = rd->fault_n != 0;
	gio_events_stopped(rdata);
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (gio_events_refuse(&rd->ev, &rd->g))
		return;
	/* gio_events.c drops what was due before the bind. */
	if (rd->untold) {
		rd->untold = FALSE;
		gio_events_send(&rd->ev, VIOMMU_EVENT_FAULT);
	}
	if (cb->op != VIOMMU_OP_GEOMETRY && cb->op != VIOMMU_OP_FAULT) {
		rd->cont = begin;
		run(rd);
	} else if (len != (cb->op == VIOMMU_OP_FAULT ? VIOMMU_FAULT_SIZE :
			   VIOMMU_GEOMETRY_SIZE))
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op == VIOMMU_OP_GEOMETRY)
		geometry(rd);
	else if (rd->fault_n != 0 || rd->failed)
		read_fault(rd);
	else {
		/* There may be one whose interrupt is late or lost. */
		rd->cont = read_fault;
		rd->look_again = TRUE;
		rd->wait_look = 1;
		run(rd);
	}
}

/* ---- interrupts -------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* The lines are for events, commands, errors and page requests, in an order
 * that only the firmware knows. Look at everything. */
static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (!rd->g.open)
		return;
	rd->look_again = TRUE;
	run(rd);
}

/* ---- switching on and off ---------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_smmuv3: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* Write a register and wait until the SMMU acknowledges the value. */
static void
ctl(rdata_t *rd, udi_index_t label, udi_ubit32_t value)
{
	rd->ctl_label = label;
	rd->ctl_tries = 0;
	rd->ctl_mask = label == L_CR0 ? CR0_MASK : label == L_IRQ ? IRQ_MASK : GBPA_UPDATE;
	rd->ctl_want = label == L_GBPA ? 0 : value;
	rd->w[M_VALUE] = value;
	start_io(rd, label);
}

/* What endpoints can do while the SMMU is off. */
static udi_ubit32_t
gbpa(const rdata_t *rd)
{
	return (rd->gbpa & ~GBPA_ABORT) | (rd->bypass ? 0 : GBPA_ABORT) | GBPA_UPDATE;
}

enum {
	/* on */
	S_ABORT, S_OFF, S_QUIET, S_PROGRAM, S_COMMANDS, S_FLUSH, S_EVENTS, S_ATTACH,
	S_INTERRUPTS, S_ON, S_READY,
	/* off */
	S_STOP_GBPA, S_STOP, S_STOP_QUIET, S_STOPPED
};

static void
program(rdata_t *rd)
{
	udi_ubit32_t *w = rd->w;
	u64_t strtab = rd->l1 != NULL ? rd->l1_bus : rd->shared->bus;

	w[M_CR1] = rd->idr0 & IDR0_COHACC ? CR1_CACHED : 0;
	w[M_STRTAB] = strtab.lo;
	w[M_STRTAB + 1] = strtab.hi | BASE_ALLOC;
	w[M_STRTAB_CFG] = rd->sid_bits | (rd->l1 != NULL ? STRTAB_2LEVEL : 0);
	w[M_CMDQ] = rd->cmdq->bus.lo | rd->cmdq_bits;
	w[M_CMDQ + 1] = rd->cmdq->bus.hi | BASE_ALLOC;
	w[M_EVENTQ] = rd->eventq->bus.lo | rd->eventq_bits;
	w[M_EVENTQ + 1] = rd->eventq->bus.hi | BASE_ALLOC;
	rd->programmed = TRUE;
	rd->ctl_label = L_PROGRAM;
	start_io(rd, L_PROGRAM);
}

static void attach_interrupts(rdata_t *rd);

static void
next_step(rdata_t *rd)
{
	udi_channel_event_cb_t *cb;

	rd->ctl_label = 0;
	switch (rd->step++) {
	case S_ABORT:
		/* Somebody else's tables are in use. Without them nobody knows
		 * where endpoints may write. */
		if (rd->w[M_CR0] & CR0_SMMUEN) {
			udi_debug_printf("udi_smmuv3: it was in use, all "
					 "endpoints are stopped\n");
			ctl(rd, L_GBPA, gbpa(rd));
			break;
		}
		rd->step++;
		/* fall through */
	case S_OFF:
		ctl(rd, L_CR0, 0);
		break;
	case S_QUIET:
		ctl(rd, L_IRQ, 0);
		break;
	case S_PROGRAM:
		program(rd);
		break;
	case S_COMMANDS:
		ctl(rd, L_CR0, CR0_CMDQEN);
		break;
	case S_FLUSH:
		command(rd, CMD_CFGI_ALL, 0, 31, 0);
		command(rd, CMD_NSNH_ALL, 0, 0, 0);
		if (rd->idr0 & IDR0_HYP)
			command(rd, CMD_EL2_ALL, 0, 0, 0);
		submit(rd, next_step);
		run(rd);
		break;
	case S_EVENTS:
		ctl(rd, L_CR0, CR0_CMDQEN | CR0_EVENTQEN);
		break;
	case S_ATTACH:
		attach_interrupts(rd);
		break;
	case S_INTERRUPTS:
		ctl(rd, L_IRQ, rd->n_attached != 0 ? IRQ_GERROR | IRQ_EVENTQ : 0);
		break;
	case S_ON:
		ctl(rd, L_CR0, CR0_CMDQEN | CR0_EVENTQEN | CR0_SMMUEN);
		break;
	case S_READY:
		udi_debug_printf("udi_smmuv3: stage %d, %u-bit addresses to %u bits, "
				 "%u-bit endpoints in a %s table, bypass %s\n",
				 rd->stage2 ? 2 : 1, rd->va_bits, rd->pa_bits,
				 rd->sid_bits, rd->l1 != NULL ? "2-level" : "linear",
				 rd->bypass ? "on" : "off");
		rd->g.open = TRUE;
		cb = rd->bound_cb;
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, UDI_OK);
		/* The first events may have come before anybody listened. */
		rd->look_again = TRUE;
		run(rd);
		break;
	case S_STOP_GBPA:
		ctl(rd, L_GBPA, gbpa(rd));
		break;
	case S_STOP:
		ctl(rd, L_CR0, 0);
		break;
	case S_STOP_QUIET:
		ctl(rd, L_IRQ, 0);
		break;
	default:
		rd->programmed = FALSE;
		leave(rd);
		break;
	}
}

/* An access of ctl() or program() has ended. */
static void
advance(rdata_t *rd)
{
	/* If nothing answers there is nothing to wait for. A reset or a clock may
	 * still bring the SMMU back with our tables, so it counts as not off. */
	udi_boolean_t ok = rd->io_done && (rd->ctl_label == L_PROGRAM ||
					   rd->w[M_ACK] != 0xFFFFFFFFUL);

	rd->io_done = FALSE;
	if (ok && (rd->ctl_label == L_PROGRAM ||
		   (rd->w[M_ACK + rd->ctl_label - L_CR0] & rd->ctl_mask) ==
		   rd->ctl_want)) {
		next_step(rd);
		return;
	}
	if (ok && ++rd->ctl_tries < CTL_LIMIT) {
		start_timer(rd, CTL_MS);
		return;
	}
	udi_debug_printf("udi_smmuv3: no acknowledgement in step %d\n", rd->step - 1);
	rd->ctl_label = 0;
	if (rd->step <= S_READY) {
		bind_fail(rd, "the device does not react", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->step - 1 == S_STOP)
		rd->stuck = TRUE;
	next_step(rd);
}

/* ---- bind, in the order of the functions ------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_IRQS; i++)
		rd->intr_channel[i] = UDI_NULL_CHANNEL;
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->ev.cb_idx = CB_EVENT;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_t channel = rd->intr_channel[rd->n_attached - 1];

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, channel);
	else
		attach_interrupts(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->n_event_cbs = 0;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT,
		     rd->intr_channel[rd->n_attached++]);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->n_attached;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->n_channels++] = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, rd->n_attached,
			  OPS_INTR, rd);
}

/* One after the other. Without any, the timer finds the ends of commands. */
static void
attach_interrupts(rdata_t *rd)
{
	if (rd->n_attached < rd->n_irqs)
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, MAP_SIZE, intr_list,
			    NELEM(intr_list), PIO_ORDER, 0, 0);
	else
		next_step(rd);
}

/* The memory is there. Fill the stream table. */
static void
tables_ready(rdata_t *rd)
{
	udi_ubit32_t i;

	fill_group(rd, rd->shared);
	if (rd->l1 == NULL)
		rd->groups = rd->shared;	/* the only one, 0 */
	else
		for (i = 0; i < 1UL << (rd->sid_bits - GROUP_BITS); i++)
			link_group(rd, i, rd->shared);
	rd->step = S_ABORT;
	next_step(rd);
}

static void
got_l1(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
       udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	udi_size_t size = (udi_size_t)8 << (rd->sid_bits - GROUP_BITS);

	(void)gap;
	(void)single;
	(void)must_swap;
	rd->l1_dmah = h;
	rd->have_l1 = TRUE;
	if (mem == NULL || !one_piece(sg, size, make64(0, (udi_ubit32_t)size - 1),
				      &rd->l1_bus) ||
	    below(ones(rd->pa_bits), rd->l1_bus)) {
		bind_fail(rd, "no memory for the stream table", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->l1 = mem;
	tables_ready(rd);
}

static void
got_l1_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints", st);
		return;
	}
	rd->l1_constraints = c;
	rd->have_l1_constraints = TRUE;
	udi_dma_mem_alloc(got_l1, gcb, c, UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, (udi_size_t)8 << (rd->sid_bits - GROUP_BITS), 0);
}

static void
got_first_tables(rdata_t *rd)
{
	udi_dma_constraints_attr_spec_t align;
	table_t *t = take_table(rd);

	if (t == NULL) {
		bind_fail(rd, "no memory that the device reaches",
			  UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (rd->shared == NULL)
		rd->shared = t;
	else if (rd->cds == NULL)
		rd->cds = t;
	else if (rd->cmdq == NULL)
		rd->cmdq = t;
	else
		rd->eventq = t;
	if (rd->eventq == NULL) {
		new_table(rd, got_first_tables);
		return;
	}
	if (rd->sid_bits <= GROUP_BITS) {
		tables_ready(rd);
		return;
	}
	/* The upper table must be aligned to its size, up to two pages. */
	align.attr_type = UDI_DMA_ELEMENT_ALIGNMENT_BITS;
	align.attr_value = PAGE_BITS + 1;
	udi_dma_constraints_attr_set(got_l1_constraints, rd->bus_gcb, rd->constraints,
				     &align, 1, UDI_DMA_CONSTRAINTS_COPY);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	rd->constraints = c;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints", st);
		return;
	}
	new_table(rd, got_first_tables);
}

/* Whether the driver can use this SMMU. NULL: yes */
static const char *
got_ids(rdata_t *rd)
{
	static const udi_ubit8_t sizes[] = { 32, 36, 40, 42, 44, 48, 52 };
	udi_ubit32_t idr1 = rd->w[M_IDR1], idr5 = rd->w[M_IDR5];
	udi_ubit32_t cmdqs = idr1 >> 21 & 31, eventqs = idr1 >> 16 & 31, sids = idr1 & 63;

	rd->idr0 = rd->w[M_IDR0];
	rd->gbpa = rd->w[M_GBPA] & ~GBPA_UPDATE;
	if (rd->idr0 == 0xFFFFFFFFUL || !(rd->idr0 & (IDR0_S1P | IDR0_S2P)))
		return "no SMMUv3";
	if (!(rd->idr0 & IDR0_TTF_AA64) || (rd->idr0 & IDR0_TT_BE) == IDR0_TT_BE ||
	    !(idr5 & IDR5_4K))
		return "no little-endian page tables of AArch64 with 4 KiB pages";
	if ((rd->idr0 & IDR0_STALL) == IDR0_STALL_ALL)
		return "faults would stall the endpoints";
	if (idr1 & IDR1_PRESET)
		return "tables or queues at preset addresses";
	if (sids > GROUP_BITS && !(rd->idr0 & IDR0_2LEVEL))
		return "no 2-level stream table";
	if (cmdqs < 2 || (idr5 & 7) >= NELEM(sizes))
		return "odd identification registers";
	rd->sid_bits = (udi_ubit8_t)(sids > MAX_SID_BITS ? MAX_SID_BITS : sids);
	rd->cmdq_bits = (udi_ubit8_t)(cmdqs > CMDQ_BITS ? CMDQ_BITS : cmdqs);
	rd->eventq_bits = (udi_ubit8_t)(eventqs > EVENTQ_BITS ? EVENTQ_BITS : eventqs);
	/* Pages of 4 KiB do not reach further than 48 bits. */
	rd->pa_code = (udi_ubit8_t)((idr5 & 7) > 5 ? 5 : idr5 & 7);
	rd->pa_bits = sizes[rd->pa_code];
	rd->va_bits = 48;
	rd->stage2 = !(rd->idr0 & IDR0_S1P);
	if (rd->stage2) {
		/* Its addresses are no longer than physical ones. Level 0 needs
		 * 44 bits, and level 1 covers 39. */
		rd->va_bits = rd->pa_bits;
		if (rd->pa_bits < 44) {
			rd->top = 1;
			rd->va_bits = rd->pa_bits > 39 ? 39 : rd->pa_bits;
		}
	}
	rd->bypass = !(rd->w[M_CR0] & CR0_SMMUEN) && !(rd->gbpa & GBPA_ABORT);
	return NULL;
}

static void
ids_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const char *why = st == UDI_OK ? got_ids(rd) : "access failed";
	udi_dma_constraints_attr_spec_t attr[5];

	(void)buf;
	(void)result;
	if (why != NULL) {
		udi_debug_printf("udi_smmuv3: IDR0 %08x, IDR1 %08x, IDR5 %08x\n",
				 (unsigned)rd->w[M_IDR0], (unsigned)rd->w[M_IDR1],
				 (unsigned)rd->w[M_IDR5]);
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
		return;
	}
	attr[0].attr_type = UDI_DMA_ADDRESSABLE_BITS;
	attr[0].attr_value = rd->pa_bits;
	/* See put64(): link_group() replaces an address that is in use, so its
	 * upper half must stay the same. */
	if (sizeof (unsigned long) < 8 && rd->pa_bits > 32)
		attr[0].attr_value = 32;
	attr[1].attr_type = UDI_DMA_SCGTH_FORMAT;
	attr[1].attr_value = UDI_SCGTH_32 | UDI_SCGTH_64 | UDI_SCGTH_DRIVER_MAPPED;
	attr[2].attr_type = UDI_DMA_ELEMENT_ALIGNMENT_BITS;
	attr[2].attr_value = PAGE_BITS;
	attr[3].attr_type = UDI_DMA_SCGTH_MAX_ELEMENTS;
	attr[3].attr_value = 1;
	rd->have_constraints = FALSE;		/* attr_set consumes them */
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attr, 4, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	udi_pio_trans(ids_read, rd->io_gcb, h, L_ID, NULL, rd->w);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->n_irqs = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->n_irqs > MAX_IRQS)
		rd->n_irqs = MAX_IRQS;
	udi_pio_map(regs_mapped, gcb, 0, 0, MAP_SIZE, list, NELEM(list), PIO_ORDER, 0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) < REG_SIZE) {
		bind_fail(rd, "less than two pages of registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_words(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->w = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->timer_gcb == NULL)
		rd->timer_gcb = new_cb;
	else {
		rd->mem_gcb = new_cb;
		udi_mem_alloc(got_words, gcb, M_WORDS * sizeof (udi_ubit32_t),
			      UDI_MEM_MOVABLE);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- unbind ------------------------------------------------------------ */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->n_attached - 1);
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_attached--;
	leave(rd);
}

/* No client is left. Switch the SMMU off, detach the interrupts, last first,
 * and unbind. */
static void
leave(rdata_t *rd)
{
	stop_timer(rd);
	if (rd->io_busy)
		return;			/* io_done() comes back */
	if (rd->programmed) {
		rd->step = S_STOP_GBPA;
		next_step(rd);
	} else if (rd->n_attached != 0)
		udi_cb_alloc(got_detach, rd->mem_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
free_tables(rdata_t *rd)
{
	table_t *t, *next;
	int i;

	for (i = 0; i < DOMAINS; i++)
		if (rd->domain[i].used)
			free_domain(rd, &rd->domain[i]);
	for (t = rd->groups; t != NULL; t = next) {
		next = t->next;
		if (t != rd->shared)
			free_table(t);
	}
	free_page_tables(rd, rd->dead);
	free_table(rd->shared);
	free_table(rd->cds);
	free_table(rd->cmdq);
	free_table(rd->eventq);
	free_table(rd->table);
	if (rd->have_l1)
		udi_dma_free(rd->l1_dmah);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	/* The environment closes only bind channels by itself. */
	for (i = 0; i < rd->n_channels; i++)
		udi_channel_close(rd->intr_channel[i]);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->stuck)
		udi_debug_printf("udi_smmuv3: it does not stop, its memory is lost\n");
	else
		free_tables(rd);
	if (rd->have_l1_constraints)
		udi_dma_constraints_free(rd->l1_constraints);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->w != NULL)
		udi_mem_free(rd->w);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->mem_gcb != NULL)
		udi_cb_free(rd->mem_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_smmuv3: unbound after %u requests, %u interrupts, "
			 "%u looks by the timer, %u faults\n", (unsigned)rd->n_requests,
			 (unsigned)rd->n_intr, (unsigned)rd->n_late,
			 (unsigned)rd->n_faults);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management -------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->g.open)
			break;
		a = gio_children_string(cb->attr_list, "gio_type", "iommu");
		(void)gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->g.open = FALSE;
	rd->unbind = cb;
	leave(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
