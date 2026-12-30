/*
 * tests/models/ne2k.c -- an NE2000 (RTL8029, PCI 10ec:8029)
 * behind the mock's I/O BAR, for the Acess2 UDI ne2000 driver
 * (third_party/acess2).
 *
 * The register behaviour is a port of QEMU's hw/net/ne2000.c,
 * including its quirks.
 *   - registers answer 1-byte accesses only; the data port (0x10) takes
 *     1, 2 or 4 bytes, its width set by DCR bit 0 for 1/2-byte access;
 *   - reading 0x1f resets the chip (ISR = RST, PROM reloaded);
 *   - unicast receive matches the PROM (mem[0,2,4,..]), not PAR0-5;
 *   - transmit completes at once when CR.TXP is written (TSR = PTX,
 *     ISR |= PTX); the frame goes to a wire queue the test reads;
 *   - a frame arriving while the chip is stopped or its ring is full is
 *     dropped (QEMU's receive returns -1 and the sender drops it); drops
 *     are counted so a test can fail on them.
 * INTA# follows QEMU's ne2000_update_irq: (ISR & IMR & 0x7f) != 0.
 * There is no DMA and no link state (QEMU has none either).
 *
 * Register logic from QEMU hw/net/ne2000.c:
 *   Copyright (c) 2003-2004 Fabrice Bellard
 *   Permission is hereby granted, free of charge, to any person obtaining
 *   a copy of this software and associated documentation files (the
 *   "Software"), to deal in the Software without restriction, including
 *   without limitation the rights to use, copy, modify, merge, publish,
 *   distribute, sublicense, and/or sell copies of the Software, and to
 *   permit persons to whom the Software is furnished to do so, subject to
 *   the following conditions: The above copyright notice and this
 *   permission notice shall be included in all copies or substantial
 *   portions of the Software.  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT
 *   WARRANTY OF ANY KIND, EXPRESS OR IMPLIED.
 * Adaptation to the host mock: Copyright (c) 2026, contributors to
 * this port; BSD-style terms as the UDI reference implementation.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "nic.h"

#define PMEM_SIZE	(32 * 1024)
#define PMEM_START	(16 * 1024)
#define PMEM_END	(PMEM_SIZE + PMEM_START)
#define MEM_SIZE	PMEM_END
#define MAX_ETH_FRAME	1514

#define E8390_STOP	0x01
#define E8390_TRANS	0x04
#define E8390_RREAD	0x08
#define E8390_RWRITE	0x10

#define ENISR_RX	0x01
#define ENISR_TX	0x02
#define ENISR_RDC	0x40
#define ENISR_RESET	0x80
#define ENRSR_RXOK	0x01
#define ENRSR_PHY	0x20
#define ENTSR_PTX	0x01

static struct {
	uint8_t		cmd;
	uint32_t	start, stop;
	uint8_t		boundary, tsr, tpsr;
	uint16_t	tcnt, rcnt;
	uint32_t	rsar;
	uint8_t		rsr, rxcr, isr, dcfg, imr;
	uint8_t		phys[6], curpag, mult[8];
	uint8_t		macaddr[6];
	uint8_t		mem[MEM_SIZE];
} s;

/* Frames the driver transmitted, waiting for the test to read them. */
#define QLEN	64
struct frame { uint32_t len; uint8_t b[MAX_ETH_FRAME]; };
static struct frame	wire[QLEN];
static unsigned		wire_h, wire_n;
static unsigned long	n_tx, n_rx, n_rx_dropped, n_bad_width, n_resets,
			n_io;

static void
ne2k_reset(void)
{
	int i;

	n_resets++;
	s.isr = ENISR_RESET;
	memcpy(s.mem, s.macaddr, 6);
	s.mem[14] = 0x57;
	s.mem[15] = 0x57;
	for (i = 15; i >= 0; i--) {	/* duplicate PROM data */
		s.mem[2 * i] = s.mem[i];
		s.mem[2 * i + 1] = s.mem[i];
	}
}

int
model_ne2k_irq_level(void)
{
	return ((s.isr & s.imr) & 0x7f) != 0;
}

static int
buffer_full(void)
{
	int avail, index, boundary;

	if (s.stop <= s.start)
		return 1;
	index = s.curpag << 8;
	boundary = s.boundary << 8;
	if (index < boundary)
		avail = boundary - index;
	else
		avail = (s.stop - s.start) - (index - boundary);
	return avail < (MAX_ETH_FRAME + 4);
}

/* QEMU ne2000_receive: -1 refused (stopped or ring full), 0 filtered */
static int
ne2k_receive(const uint8_t *buf, uint32_t size_)
{
	static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	uint32_t size = size_, total_len, next, avail, len, index;
	uint8_t *p;

	if ((s.cmd & E8390_STOP) || buffer_full())
		return -1;
	if (s.rxcr & 0x10) {
		/* promiscuous */
	} else if (!memcmp(buf, bcast, 6)) {
		if (!(s.rxcr & 0x04))
			return 0;
	} else if (buf[0] & 0x01) {
		return 0;	/* multicast: the test sends none */
	} else if (s.mem[0] == buf[0] && s.mem[2] == buf[1] &&
		   s.mem[4] == buf[2] && s.mem[6] == buf[3] &&
		   s.mem[8] == buf[4] && s.mem[10] == buf[5]) {
		/* match (against the PROM, as QEMU does) */
	} else {
		return 0;
	}
	index = s.curpag << 8;
	if (index >= PMEM_END)
		index = s.start;
	total_len = size + 4;
	next = index + ((total_len + 4 + 255) & ~0xffu);
	if (next >= s.stop)
		next -= (s.stop - s.start);
	p = s.mem + index;
	s.rsr = ENRSR_RXOK;
	if (buf[0] & 0x01)
		s.rsr |= ENRSR_PHY;
	p[0] = s.rsr;
	p[1] = next >> 8;
	p[2] = total_len;
	p[3] = total_len >> 8;
	index += 4;
	while (size > 0) {
		if (index <= s.stop)
			avail = s.stop - index;
		else
			break;
		len = size;
		if (len > avail)
			len = avail;
		memcpy(s.mem + index, buf, len);
		buf += len;
		index += len;
		if (index == s.stop)
			index = s.start;
		size -= len;
	}
	s.curpag = next >> 8;
	s.isr |= ENISR_RX;
	n_rx++;
	return 1;
}

static void
ioport_write(uint32_t addr, uint32_t val)
{
	int offset, page, index;

	addr &= 0xf;
	if (addr == 0) {
		s.cmd = val;
		if (!(val & E8390_STOP)) {
			s.isr &= ~ENISR_RESET;
			if ((val & (E8390_RREAD | E8390_RWRITE)) && s.rcnt == 0)
				s.isr |= ENISR_RDC;
			if (val & E8390_TRANS) {
				index = s.tpsr << 8;
				if (index >= PMEM_END)
					index -= PMEM_SIZE;
				if (index + s.tcnt <= PMEM_END && wire_n < QLEN) {
					struct frame *f =
					    &wire[(wire_h + wire_n) % QLEN];

					f->len = s.tcnt > MAX_ETH_FRAME ?
						 MAX_ETH_FRAME : s.tcnt;
					memcpy(f->b, s.mem + index, f->len);
					wire_n++;
					n_tx++;
				}
				s.tsr = ENTSR_PTX;
				s.isr |= ENISR_TX;
				s.cmd &= ~E8390_TRANS;
			}
		}
		return;
	}
	page = s.cmd >> 6;
	offset = addr | (page << 4);
	switch (offset) {
	case 0x01: if (val << 8 <= PMEM_END) s.start = val << 8; break;
	case 0x02: if (val << 8 <= PMEM_END) s.stop = val << 8; break;
	case 0x03: if (val << 8 < PMEM_END) s.boundary = val; break;
	case 0x0f: s.imr = val; break;
	case 0x04: s.tpsr = val; break;
	case 0x05: s.tcnt = (s.tcnt & 0xff00) | val; break;
	case 0x06: s.tcnt = (s.tcnt & 0x00ff) | (val << 8); break;
	case 0x08: s.rsar = (s.rsar & 0xff00) | val; break;
	case 0x09: s.rsar = (s.rsar & 0x00ff) | (val << 8); break;
	case 0x0a: s.rcnt = (s.rcnt & 0xff00) | val; break;
	case 0x0b: s.rcnt = (s.rcnt & 0x00ff) | (val << 8); break;
	case 0x0c: s.rxcr = val; break;
	case 0x0e: s.dcfg = val; break;
	case 0x07: s.isr &= ~(val & 0x7f); break;
	case 0x17: if (val << 8 < PMEM_END) s.curpag = val; break;
	default:
		if (offset >= 0x11 && offset <= 0x16)
			s.phys[offset - 0x11] = val;
		else if (offset >= 0x18 && offset <= 0x1f)
			s.mult[offset - 0x18] = val;
		break;
	}
}

static uint32_t
ioport_read(uint32_t addr)
{
	int offset, page;

	addr &= 0xf;
	if (addr == 0)
		return s.cmd;
	page = s.cmd >> 6;
	offset = addr | (page << 4);
	switch (offset) {
	case 0x04: return s.tsr;
	case 0x03: return s.boundary;
	case 0x07: return s.isr;
	case 0x08: return s.rsar & 0xff;
	case 0x09: return s.rsar >> 8;
	case 0x17: return s.curpag;
	case 0x0c: return s.rsr;
	case 0x21: return s.start >> 8;
	case 0x22: return s.stop >> 8;
	case 0x0a: return 0x50;		/* RTL8029 ID */
	case 0x0b: return 0x43;
	case 0x33: return 0;
	case 0x35: return 0x40;
	case 0x36: return 0x40;
	default:
		if (offset >= 0x11 && offset <= 0x16)
			return s.phys[offset - 0x11];
		if (offset >= 0x18 && offset <= 0x1f)
			return s.mult[offset - 0x18];
		return 0;
	}
}

static int
mem_ok(uint32_t a, uint32_t n)
{
	return a < 32 || (a >= PMEM_START && a + n <= MEM_SIZE);
}

static void
dma_update(int len)
{
	s.rsar += len;
	if (s.rsar == s.stop)
		s.rsar = s.start;
	if (s.rcnt <= len) {
		s.rcnt = 0;
		s.isr |= ENISR_RDC;
	} else {
		s.rcnt -= len;
	}
}

static uint32_t
asic_read(uint32_t width)
{
	uint32_t a = s.rsar, v;

	if (width == 4) {
		a &= ~1u;
		v = mem_ok(a, 4) ? (uint32_t)s.mem[a] | s.mem[a + 1] << 8 |
		    s.mem[a + 2] << 16 | (uint32_t)s.mem[a + 3] << 24 :
		    0xffffffffu;
		dma_update(4);
	} else if (s.dcfg & 0x01) {
		a &= ~1u;
		v = mem_ok(a, 2) ? (uint32_t)s.mem[a] | s.mem[a + 1] << 8 :
		    0xffff;
		dma_update(2);
	} else {
		v = mem_ok(a, 1) ? s.mem[a] : 0xff;
		dma_update(1);
	}
	return v;
}

static void
asic_write(uint32_t width, uint32_t val)
{
	uint32_t a = s.rsar, i, n;

	if (s.rcnt == 0)
		return;
	n = width == 4 ? 4 : (s.dcfg & 0x01) ? 2 : 1;
	if (n > 1)
		a &= ~1u;
	if (mem_ok(a, n))
		for (i = 0; i < n; i++)
			s.mem[a + i] = val >> (8 * i);
	dma_update(n);
}

/* The 256-byte I/O BAR: QEMU ne2000_read/ne2000_write. */
uint32_t
model_ne2k_io_read(uint32_t off, uint32_t width)
{
	uint32_t v;

	n_io++;
	if (off < 0x10 && width == 1)
		v = ioport_read(off);
	else if (off == 0x10)
		v = asic_read(width);
	else if (off == 0x1f && width == 1) {
		ne2k_reset();
		v = 0;
	} else {
		n_bad_width++;
		v = width == 4 ? 0xffffffffu : (1u << (8 * width)) - 1;
	}
	return v;
}

void
model_ne2k_io_write(uint32_t off, uint32_t width, uint32_t val)
{
	n_io++;
	if (off < 0x10 && width == 1)
		ioport_write(off, val & 0xff);
	else if (off == 0x10)
		asic_write(width, val);
	else if (off == 0x1f && width == 1)
		;			/* end of reset pulse */
	else
		n_bad_width++;
}

void *
model_ne2k_init(const uint8_t mac[6])
{
	memset(&s, 0, sizeof s);
	memcpy(s.macaddr, mac, 6);
	ne2k_reset();
	return NULL;		/* no MMIO BAR */
}

/* ---- the test's side of the wire ---------------------------------- */

/* Put a frame on the wire to the chip: always 0 (the wire took it); a
 * frame the chip cannot take is dropped and counted, as on QEMU. */
int
model_ne2k_inject(const uint8_t *frame, uint32_t len)
{
	if (len > MAX_ETH_FRAME || ne2k_receive(frame, len) < 0)
		n_rx_dropped++;
	return 0;
}

int
model_ne2k_wire_get(uint8_t *buf, uint32_t max)
{
	struct frame *f;
	uint32_t n;

	if (wire_n == 0)
		return 0;
	f = &wire[wire_h];
	n = f->len < max ? f->len : max;
	memcpy(buf, f->b, n);
	wire_h = (wire_h + 1) % QLEN;
	wire_n--;
	return (int)n;
}

void
model_ne2k_tick(void)
{
}

unsigned long
model_ne2k_rx_dropped(void)
{
	return n_rx_dropped;
}

/* Accesses QEMU would not decode (wrong width or offset): 0 expected. */
unsigned long
model_ne2k_bad_width(void)
{
	return n_bad_width;
}

void
model_ne2k_dump(FILE *f)
{
	fprintf(f, "ne2k: cmd %02x isr %02x imr %02x rxcr %02x dcfg %02x "
		"start %02x stop %02x bnry %02x curr %02x; tx %lu, rx %lu "
		"(dropped %lu), %lu resets, %lu io, %lu bad-width\n",
		s.cmd, s.isr, s.imr, s.rxcr, s.dcfg, s.start >> 8, s.stop >> 8,
		s.boundary, s.curpag, n_tx, n_rx, n_rx_dropped, n_resets, n_io,
		n_bad_width);
}
