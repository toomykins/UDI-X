/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The IOMMU of sun4m. A table in memory has a word for each page of the window at
 * the end of the SBus addresses. The driver puts in a table of its own and gives
 * the old one back when it goes.
 */
#include "sun4m.h"
#include "sun4m_gio.h"

/* 32 bits, big-endian */
#define CTRL		0x0000
#define  CTRL_CHIP(v)	((v) >> 24)	/* implementation and version, read-only */
#define  CTRL_ZERO	0xFFE0		/* some of the bits that read as zero */
#define  CTRL_RANGE	0x001CUL
#define  CTRL_RANGE_64M	0x0008UL
#define  CTRL_ENABLE	0x0001UL
#define BASE		0x0004		/* physical address of the table >> 4 */
#define FLUSH_ALL	0x0014
#define AFSR		0x1000
#define AFAR		0x1004
#define SIZE		0x1008

#define PTE_CACHE	0x80UL
#define PTE_WRITE	0x04UL
#define PTE_VALID	0x02UL
#define PTE_FRAME(n)	((n) << 8)	/* 24 bits */
#define FRAME_MAX	0xFFFFFFUL

/* 64 MiB, as in NetBSD. The table is aligned to its size. */
#define WINDOW		0xFC000000UL
#define PAGE_BITS	12
#define TABLE_BITS	16
#define TABLE_SIZE	(1UL << TABLE_BITS)
#define PAGES		(TABLE_SIZE / 4)

#define W_CTRL		0
#define W_BASE		1
#define W_AFSR		1		/* of an interrupt, where 0 is the bridge's */
#define W_AFAR		2

#define L_PROBE		1
#define L_SWITCH	2
#define L_FLUSH		3

#define CHECK_CTRL	ANDI(R0, CTRL_ZERO), SKIPZ(R0), ENDI(1)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	IN(R0, B4, CTRL), IN(R1, B4, BASE),
	STORE(W_CTRL, R0), STORE(W_BASE, R1),
	CHECK_CTRL,
	ENDI(0),

	/* Put in a table, and forget an error from before. */
	LABEL(L_SWITCH),
	LOAD(R0, W_CTRL), LOAD(R1, W_BASE), IMM(R3, 0),
	OUT(R3, B4, FLUSH_ALL),
	OUT(R1, B4, BASE), OUT(R0, B4, CTRL),
	OUT(R3, B4, FLUSH_ALL),
	IN(R2, B4, AFAR), IN(R2, B4, AFSR), OUT(R3, B4, AFSR),
	IN(R2, B4, BASE), XOR(R2, R1), SKIPZ(R2), ENDI(1),
	ENDI(0),

	LABEL(L_FLUSH),
	IMM(R3, 0), OUT(R3, B4, FLUSH_ALL),
	IN(R0, B4, CTRL),		/* now the write has arrived */
	CHECK_CTRL,
	ENDI(0)
};

/* Bit 31 of the AFSR says that there was an error. */
#define TAKE_ERROR \
	IN(R0, B4, AFSR), IF_ALL_ONES(R0, R1), BR(9),		\
	MOV(R1, R0), SHR(R1, 31), SKIPNZ(R1), BR(9),		\
	IN(R2, B4, AFAR), IMM(R3, 0), OUT(R3, B4, AFSR)

static udi_pio_trans_t intr_list[] = {
	INTR_LABELS,
	TAKE_ERROR, STORE(W_AFSR, R0), STORE(W_AFAR, R2),
	ENDI(1),
	LABEL(3),
	TAKE_ERROR,
	INTR_END
};

static const sun4m_set_t *
set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t only = { SIZE, reg_list, NELEM(reg_list) };

	(void)s;
	return i == 0 ? &only : NULL;
}

static udi_ubit8_t
interrupts(sun4m_t *s)
{
	(void)s;
	return 1;
}

/* ---- the table ------------------------------------------------------------------- */

static udi_ubit32_t
entry(sun4m_iommu_t *m, udi_ubit32_t v)
{
	return m->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

static void
table_synced(udi_cb_t *gcb)
{
	sun4m_t *s = sun4m_of(gcb);

	sun4m_pio(s, 0, L_FLUSH, s->u.iommu.flushed);
}

/* Show n changed entries to the IOMMU. */
static void
publish(sun4m_t *s, udi_ubit32_t first, udi_ubit32_t n, sun4m_fn_t *flushed)
{
	s->u.iommu.flushed = flushed;
	udi_dma_mem_barrier(s->u.iommu.dma);
	udi_dma_sync(table_synced, sun4m_gcb(s), s->u.iommu.dma, first * 4, n * 4,
		     UDI_DMA_OUT);
}

/* ---- bind and unbind ---------------------------------------------------------------- */

static void
got_table(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	sun4m_t *s = sun4m_of(gcb);
	sun4m_iommu_t *m = &s->u.iommu;
	udi_ubit32_t lo, hi = 0, length;

	(void)gap;
	if (mem == NULL) {
		sun4m_refuse(s, "no memory for the table", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	m->table = mem;
	m->dma = h;
	m->swap = must_swap;
	if (sg->scgth_format & UDI_SCGTH_32) {
		lo = sg->scgth_elements.el32p[0].block_busaddr;
		length = sg->scgth_elements.el32p[0].block_length;
	} else {
		lo = sg->scgth_elements.el64p[0].block_busaddr.first_32;
		hi = sg->scgth_elements.el64p[0].block_busaddr.second_32;
		length = sg->scgth_elements.el64p[0].block_length;
	}
	if (!single || sg->scgth_num_elements != 1 || length < TABLE_SIZE || hi > 0xF ||
	    lo & (TABLE_SIZE - 1)) {
		sun4m_refuse(s, "unsuitable memory for the table",
			     UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	m->table_base = hi << 28 | lo >> 4;
	s->size = PAGES << PAGE_BITS;
	sun4m_done(s);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	sun4m_t *s = sun4m_of(gcb);

	if (st != UDI_OK) {
		sun4m_refuse(s, "DMA constraints refused", st);
		return;
	}
	s->constraints = constraints;
	udi_dma_mem_alloc(got_table, gcb, constraints,
			  UDI_DMA_OUT | UDI_DMA_BIG_ENDIAN,
			  1, TABLE_SIZE, 0);
}

static void
probed(sun4m_t *s)
{
	/* The IOMMU reads the table at physical addresses, of 36 bits. */
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 36 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT,
		  UDI_SCGTH_32 | UDI_SCGTH_64 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, TABLE_BITS }
	};

	s->u.iommu.control = sun4m_words(s)[W_CTRL];
	s->u.iommu.base = sun4m_words(s)[W_BASE];
	if (!s->ok) {
		sun4m_refuse(s, "no such chip", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_dma_constraints_attr_set(got_constraints, sun4m_gcb(s), s->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
probe(sun4m_t *s)
{
	sun4m_pio(s, 0, L_PROBE, probed);
}

static void
switched(sun4m_t *s)
{
	if (!s->ok)
		sun4m_refuse(s, "it does not keep the address of the table",
			     UDI_STAT_HW_PROBLEM);
	else
		sun4m_done(s);
}

static void
start_synced(udi_cb_t *gcb)
{
	sun4m_t *s = sun4m_of(gcb);
	sun4m_iommu_t *m = &s->u.iommu;

	sun4m_words(s)[W_CTRL] = (m->control & ~CTRL_RANGE) | CTRL_RANGE_64M | CTRL_ENABLE;
	sun4m_words(s)[W_BASE] = m->table_base;
	sun4m_pio(s, 0, L_SWITCH, switched);
}

static void
start(sun4m_t *s)
{
	udi_memset(s->u.iommu.table, 0, TABLE_SIZE);
	udi_dma_mem_barrier(s->u.iommu.dma);
	udi_dma_sync(start_synced, sun4m_gcb(s), s->u.iommu.dma, 0, TABLE_SIZE,
		     UDI_DMA_OUT);
}

static void
restored(sun4m_t *s)
{
	if (s->u.iommu.table != NULL)
		udi_dma_free(s->u.iommu.dma);
	sun4m_done(s);
}

static void
finish(sun4m_t *s)
{
	if (!s->started) {
		restored(s);
		return;
	}
	sun4m_words(s)[W_CTRL] = s->u.iommu.control;
	sun4m_words(s)[W_BASE] = s->u.iommu.base;
	sun4m_pio(s, 0, L_SWITCH, restored);
}

static void
client(sun4m_t *s)
{
	s->u.iommu.faults = s->u.iommu.status = s->u.iommu.address = 0;
	udi_memset(s->u.iommu.table, 0, TABLE_SIZE);
	publish(s, 0, PAGES, sun4m_done);
}

/* ---- interrupts and requests ------------------------------------------------------------ */

static void
intr(sun4m_t *s, udi_ubit8_t i, const udi_ubit32_t *word)
{
	(void)i;
	s->u.iommu.faults++;
	s->u.iommu.status = word[W_AFSR];
	s->u.iommu.address = word[W_AFAR];
	sun4m_event(s, SUN4M_IOMMU_EVENT_FAULT);
}

static void
changed(sun4m_t *s)
{
	sun4m_answer(s, s->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

/* Look at the page numbers of a MAP, or put them into the table. */
static udi_boolean_t
frames(sun4m_t *s, udi_ubit32_t *pte, udi_ubit32_t n, udi_boolean_t enter)
{
	sun4m_iommu_t *m = &s->u.iommu;
	udi_ubit32_t flags = sun4m_params(s)->offset_hi, i, frame;
	udi_ubit8_t bytes[4];

	for (i = 0; i < n; i++) {
		udi_buf_read(s->req->data_buf, i * 4, 4, bytes);
		frame = sun4m_get32(bytes);
		if (enter)
			pte[i] = entry(m, PTE_FRAME(frame) | PTE_VALID |
				       (flags & SUN4M_IOMMU_WRITE ? PTE_WRITE : 0) |
				       (flags & SUN4M_IOMMU_CACHE ? PTE_CACHE : 0));
		else if (frame > FRAME_MAX)
			return FALSE;
	}
	return TRUE;
}

static void
change(sun4m_t *s, udi_boolean_t map)
{
	sun4m_iommu_t *m = &s->u.iommu;
	const udi_gio_rw_params_t *p = sun4m_params(s);
	udi_size_t length = sun4m_length(s);
	udi_ubit32_t n = map ? length / 4 : p->offset_hi;
	udi_ubit32_t first = (p->offset_lo - WINDOW) >> PAGE_BITS, i;

	if (p->offset_lo < WINDOW || p->offset_lo & ((1UL << PAGE_BITS) - 1) ||
	    n == 0 || n > PAGES - first ||
	    (map ? length % 4 != 0 || n > SUN4M_IOMMU_PAGES ||
	     p->offset_hi & ~(udi_ubit32_t)(SUN4M_IOMMU_WRITE | SUN4M_IOMMU_CACHE) :
	     length != 0)) {
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = first; i < first + n; i++)
		if ((m->table[i] == 0) != map) {
			sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
	if (!map) {
		udi_memset(&m->table[first], 0, n * 4);
	} else if (!frames(s, &m->table[first], n, FALSE)) {
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
		return;
	} else {
		(void)frames(s, &m->table[first], n, TRUE);
	}
	publish(s, first, n, changed);
}

static void
request(sun4m_t *s)
{
	sun4m_iommu_t *m = &s->u.iommu;
	udi_boolean_t info = s->req->op == SUN4M_IOMMU_INFO;

	switch (s->req->op) {
	case SUN4M_IOMMU_MAP:
	case SUN4M_IOMMU_UNMAP:
		change(s, s->req->op == SUN4M_IOMMU_MAP);
		return;
	case SUN4M_IOMMU_INFO:
	case SUN4M_IOMMU_FAULTS:
		if (sun4m_params(s)->offset_lo != 0 || sun4m_params(s)->offset_hi != 0 ||
		    sun4m_length(s) != 12) {
			sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		sun4m_put32(s->reply, info ? WINDOW : m->faults);
		sun4m_put32(s->reply + 4, info ? s->size : m->status);
		sun4m_put32(s->reply + 8, info ? CTRL_CHIP(m->control) : m->address);
		if (!info)
			m->faults = m->status = m->address = 0;
		sun4m_reply(s, 12);
		return;
	default:
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

const sun4m_kind_t sun4m_iommu = {
	"sun4m-iommu", SUN4M_IOMMU_TYPE, "IOMMU", 1, intr_list, NELEM(intr_list), 0,
	set, interrupts, probe, start, finish, client, request, NULL, intr
};
