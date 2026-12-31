/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pcnet/lance.c -- descriptor rings of the LANCE family. See
 * lance.h. Written from AMD's Am79C970A data sheet. Strict C90.
 *
 * In both layouts all flags that matter, with OWN, are in one byte. It is
 * written last and read first, each with a single access.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "lance.h"

#define SLOT		2048		/* two buffers per page */
#define RX_BUF		1536		/* what the chip may use of one */
#define MIN_FRAME	60		/* without FCS */
#define FCS		4

#define RX_RING		0x100		/* offsets in the first page */
#define TX_RING		0x400

/* flags */
#define F_OWN		0x80		/* the chip's */
#define F_ERR		0x40
#define F_MORE		0x10		/* transmit: several collisions */
#define F_ONE		0x08		/* transmit: one */
#define F_STP		0x02
#define F_ENP		0x01

const lance_layout_t lance_16bit = { 8, 3, 6, 6, 24, 0 };
const lance_layout_t lance_16bit_be = { 8, 3, 6, 6, 24, 1 };
const lance_layout_t lance_32bit = { 16, 7, 8, 10, 32, 0 };

/* The offset of a little-endian structure's byte in the layout. Structures
 * begin at even addresses. */
#define AT(r, offset)	((offset) ^ (r)->lay->swap)

static void
put8(const lance_ring_t *r, udi_ubit8_t *p, int at, udi_ubit8_t v)
{
	p[AT(r, at)] = v;
}

static void
put16(const lance_ring_t *r, udi_ubit8_t *p, int at, udi_ubit16_t v)
{
	put8(r, p, at, (udi_ubit8_t)(v & 0xFF));
	put8(r, p, at + 1, (udi_ubit8_t)(v >> 8));
}

static void
put32(const lance_ring_t *r, udi_ubit8_t *p, int at, udi_ubit32_t v)
{
	put16(r, p, at, (udi_ubit16_t)(v & 0xFFFF));
	put16(r, p, at + 2, (udi_ubit16_t)(v >> 16));
}

static void
put_bytes(const lance_ring_t *r, udi_ubit8_t *p, int at, const udi_ubit8_t *from,
	  int n)
{
	int i;

	for (i = 0; i < n; i++)
		put8(r, p, at + i, from[i]);
}

static udi_ubit16_t
get16(const lance_ring_t *r, const udi_ubit8_t *p, int at)
{
	return (udi_ubit16_t)(p[AT(r, at)] | p[AT(r, at + 1)] << 8);
}

/* Buffers 0 to LANCE_NRX - 1 receive, the others send. */
static lance_page_t *
buffer(lance_ring_t *r, int i, udi_ubit32_t *offset)
{
	*offset = (udi_ubit32_t)(i & 1) * SLOT;
	return &r->page[1 + i / 2];
}

static udi_ubit8_t *
descriptor(const lance_ring_t *r, int ring, int i)
{
	return r->page[0].va + ring + i * r->lay->size;
}

/* Fill in a descriptor and, behind a barrier, give it to the chip. */
static void
give(lance_ring_t *r, udi_ubit8_t *d, int buf, udi_ubit32_t len, udi_ubit8_t flags)
{
	udi_ubit32_t offset;
	lance_page_t *p = buffer(r, buf, &offset);

	if (r->lay->addr_bits == 32) {
		put32(r, d, 0, p->bus + offset);
		put8(r, d, 6, 0);
		put32(r, d, 8, 0);
	} else {
		put16(r, d, 0, (udi_ubit16_t)((p->bus + offset) & 0xFFFF));
		put8(r, d, 2, (udi_ubit8_t)((p->bus >> 16) & 0xFF));
		put16(r, d, 6, 0);
	}
	/* The size is negative. This also sets the upper bits as required. */
	put16(r, d, 4, (udi_ubit16_t)(0x10000UL - len));
	udi_dma_mem_barrier(p->dmah);
	udi_dma_mem_barrier(r->page[0].dmah);
	*(volatile udi_ubit8_t *)(d + AT(r, r->lay->flags)) = (udi_ubit8_t)(F_OWN | flags);
}

/* The flags once the chip has let go of the descriptor, else F_OWN. */
static udi_ubit8_t
take(const lance_ring_t *r, const udi_ubit8_t *d)
{
	udi_ubit8_t flags = *(const volatile udi_ubit8_t *)(d + AT(r, r->lay->flags));

	if (flags & F_OWN)
		return F_OWN;
	udi_dma_mem_barrier(r->page[0].dmah);	/* then read the rest */
	return flags;
}

udi_boolean_t
lance_reachable(const lance_ring_t *r)
{
	int i;

	if (r->lay->addr_bits == 32)
		return TRUE;
	for (i = 1; i < LANCE_PAGES; i++)
		if (r->page[i].bus >> 24 != r->page[0].bus >> 24)
			return FALSE;
	return TRUE;
}

void
lance_rebuild(lance_ring_t *r, const udi_ubit8_t *mac, const udi_ubit8_t *filter,
	      udi_ubit16_t mode)
{
	udi_ubit8_t *ib = r->page[0].va;
	udi_ubit32_t rx = r->page[0].bus + RX_RING, tx = r->page[0].bus + TX_RING;
	int i;

	udi_memset(ib, 0, LANCE_PAGE);
	put16(r, ib, 0, mode);
	if (r->lay->addr_bits == 32) {
		put8(r, ib, 2, LANCE_RX_LOG << 4);
		put8(r, ib, 3, LANCE_TX_LOG << 4);
		put_bytes(r, ib, 4, mac, 6);
		put_bytes(r, ib, 12, filter, 8);
		put32(r, ib, 20, rx);
		put32(r, ib, 24, tx);
	} else {
		put_bytes(r, ib, 2, mac, 6);
		put_bytes(r, ib, 8, filter, 8);
		put32(r, ib, 16, (rx & 0xFFFFFFUL) | (udi_ubit32_t)LANCE_RX_LOG << 29);
		put32(r, ib, 20, (tx & 0xFFFFFFUL) | (udi_ubit32_t)LANCE_TX_LOG << 29);
	}
	for (i = 0; i < LANCE_NRX; i++)
		give(r, descriptor(r, RX_RING, i), i, RX_BUF, 0);
	/* The chip looks at the ones constant of idle descriptors, too. */
	for (i = 0; i < LANCE_NTX; i++)
		put16(r, descriptor(r, TX_RING, i), 4, 0xF000);
	r->rx_next = r->tx_put = r->tx_n = 0;
	udi_dma_mem_barrier(r->page[0].dmah);
}

int
lance_rx(lance_ring_t *r, udi_ubit8_t **frame, udi_ubit16_t *len)
{
	udi_ubit8_t *d = descriptor(r, RX_RING, r->rx_next);
	udi_ubit8_t flags = take(r, d);
	udi_ubit32_t offset;
	udi_ubit16_t n;
	lance_page_t *p;

	if (flags & F_OWN)
		return LANCE_RX_NONE;
	if (flags & F_ERR)
		return LANCE_RX_BAD;
	/* The chip goes on in the next buffer. Until it is done with that one,
	 * this one is not final: QEMU clears OWN first and sets ENP later. */
	if (!(flags & F_ENP))
		return take(r, descriptor(r, RX_RING, (r->rx_next + 1) % LANCE_NRX)) &
		       F_OWN ? LANCE_RX_NONE : LANCE_RX_PART;
	n = get16(r, d, r->lay->count);
	if (!(flags & F_STP) || n < LANCE_HEADER + FCS || n > LANCE_MAX_FRAME + FCS)
		return LANCE_RX_BAD;
	p = buffer(r, r->rx_next, &offset);
	udi_dma_mem_barrier(p->dmah);
	*frame = p->va + offset;
	*len = (udi_ubit16_t)(n - FCS);
	return LANCE_RX_FRAME;
}

void
lance_rx_next(lance_ring_t *r)
{
	give(r, descriptor(r, RX_RING, r->rx_next), r->rx_next, RX_BUF, 0);
	r->rx_next = (udi_ubit8_t)((r->rx_next + 1) % LANCE_NRX);
}

/* A frame comes from one of buf and bytes. */
static udi_ubit8_t
transmit(lance_ring_t *r, udi_buf_t *buf, const udi_ubit8_t *bytes, udi_size_t len)
{
	udi_ubit8_t slot = r->tx_put;
	udi_ubit32_t offset;
	lance_page_t *p = buffer(r, LANCE_NRX + slot, &offset);

	udi_assert(!lance_tx_full(r) && len <= LANCE_MAX_FRAME);
	if (buf != NULL)
		udi_buf_read(buf, 0, len, p->va + offset);
	else
		udi_memcpy(p->va + offset, bytes, len);
	if (len < MIN_FRAME) {		/* a LANCE does not pad */
		udi_memset(p->va + offset + len, 0, MIN_FRAME - len);
		len = MIN_FRAME;
	}
	give(r, descriptor(r, TX_RING, slot), LANCE_NRX + slot, (udi_ubit32_t)len,
	     F_STP | F_ENP);
	udi_dma_mem_barrier(r->page[0].dmah);	/* before the doorbell */
	r->tx_put = (udi_ubit8_t)((slot + 1) % LANCE_NTX);
	r->tx_n++;
	return slot;
}

udi_ubit8_t
lance_tx(lance_ring_t *r, udi_buf_t *buf, udi_size_t len)
{
	return transmit(r, buf, NULL, len);
}

udi_ubit8_t
lance_tx_bytes(lance_ring_t *r, const udi_ubit8_t *frame, udi_size_t len)
{
	return transmit(r, NULL, frame, len);
}

udi_boolean_t
lance_tx_done(lance_ring_t *r, udi_boolean_t force, udi_ubit8_t *slot,
	      udi_ubit16_t *errors, udi_ubit8_t *collisions)
{
	udi_ubit8_t *d, flags;

	if (r->tx_n == 0)
		return FALSE;
	*slot = (udi_ubit8_t)((r->tx_put + LANCE_NTX - r->tx_n) % LANCE_NTX);
	d = descriptor(r, TX_RING, *slot);
	flags = take(r, d);
	if ((flags & F_OWN) && !force)
		return FALSE;
	*errors = (udi_ubit16_t)(flags & F_ERR ?
				 (get16(r, d, r->lay->errors) & 0xFC00) | F_ERR : 0);
	*collisions = (udi_ubit8_t)(flags & F_MORE ? 2 : flags & F_ONE ? 1 : 0);
	r->tx_n--;
	return TRUE;
}

/* The upper 6 bits of the little-endian CRC-32 of the address select the bit. */
void
lance_filter_add(udi_ubit8_t *filter, const udi_ubit8_t *addr)
{
	udi_ubit32_t crc = 0xFFFFFFFFUL;
	int i, bit;

	for (i = 0; i < 6; i++) {
		crc ^= addr[i];
		for (bit = 0; bit < 8; bit++)
			crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320UL : 0);
	}
	crc >>= 26;
	filter[crc >> 3] |= (udi_ubit8_t)(1 << (crc & 7));
}
