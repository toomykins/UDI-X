/*
 * tests/models/tulip.c -- a register-level model of the DEC
 * 21143 ("Tulip") for the Linux host mock, just enough for shrkudi:
 *
 *   CSR0  bus mode; SWR (bit 0) resets the model; DSL = descriptor skip
 *   CSR1  Tx poll demand: walk the Tx ring from the current descriptor,
 *         gather frames, put them on the "wire", clear OWN, set CSR5 TI
 *   CSR2  Rx poll demand: retry delivering pending injected frames
 *   CSR3/4 Rx/Tx ring base (resets the current descriptor)
 *   CSR5  status, write-1-to-clear; NIS/AIS computed on read
 *   CSR6  operating mode; setting ST/SR starts the Tx/Rx process
 *   CSR9  93C46 serial ROM (64 x 16 bit, MAC at word 10) bit-banged by
 *         shrk_srom_read_pio; MII management port exactly as QEMU's
 *         hw/net/tulip.c tulip_mii(): one PHY at address 1 with QEMU's
 *         register defaults (BMSR 0xf02c), every other address reads 0;
 *         bits are sampled and MDI shifted only on an MDC rising edge,
 *         and MDI is driven only while CSR9 MII (read mode) is set
 *   CSR12 link: 0x00 = 10 Mbit link up (LINK10M_L is active low),
 *         0x80 = no link
 *   other CSRs: plain storage
 *
 * HOW ACCESSES ARE SEEN: the BAR is one page kept PROT_NONE.  Each access
 * by the osdep's volatile PIO accessors faults (SIGSEGV).  The handler
 * makes the page accessible, fills it from the register shadow (computing
 * read side effects such as the SROM data-out bit), and sets the x86 trap
 * flag so exactly that one instruction runs; the following SIGTRAP reads
 * back what was written, applies write side effects, and re-protects the
 * page.  This needs x86-64 Linux and single 4-byte accesses, which is what
 * the osdep's 4-byte trans-list IN/OUT produce.  Faults elsewhere are not
 * ours: the default action is restored and the fault re-raised.
 *
 * DMA: descriptors and buffers are bus addresses in the mock's DMA arena
 * (bus = VA truncated to 32 bits); any bus address outside a known arena
 * is a device-side "master abort": CSR5 FBE is set, the access is counted
 * and logged, and the ring processing stops.  With PCI command bus master
 * (bit 2) clear, the device does no DMA at all: like QEMU, the access
 * silently fails (counted as "no-master"), so rings never advance.
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#define _GNU_SOURCE
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <unistd.h>
#include <execinfo.h>

#include "nic.h"

#define PAGE		4096u
#define NCSR		16

/* CSR5 */
#define ST_NIS	0x00010000u
#define ST_AIS	0x00008000u
#define ST_FBE	0x00002000u
#define ST_RU	0x00000080u
#define ST_RI	0x00000040u
#define ST_TU	0x00000004u
#define ST_TI	0x00000001u
/* QEMU tulip_update_int: which status bits feed NIS and AIS */
#define ST_NORMAL	(ST_TI | ST_TU | ST_RI | 0x00000800u /* GTE */ | \
			 0x00004000u /* ERI */)
#define ST_ABNORMAL	(0x08000000u /* LC */ | 0x04000000u /* GPI */ | \
			 ST_FBE | 0x00001000u /* LNF */ | 0x00000400u /* ETI */ | \
			 0x00000200u /* RWT */ | 0x00000100u /* RPS */ | ST_RU | \
			 0x00000020u /* UNF */ | 0x00000010u /* LNP_ANC */ | \
			 0x00000008u /* TJT */ | 0x00000002u /* TPS */)
/* CSR6 */
#define OM_ST	0x00002000u
#define OM_SR	0x00000002u
/* CSR9 */
#define ROM_SR		0x00000800u
#define ROM_SDOUT	0x00000008u
#define ROM_SDIN	0x00000004u
#define ROM_SCLK	0x00000002u
#define ROM_SCS		0x00000001u
/* descriptors */
#define D_OWN	0x80000000u
#define T_IC	0x80000000u
#define T_LS	0x40000000u
#define T_FS	0x20000000u
#define T_SET	0x08000000u
#define T_ER	0x02000000u	/* TER / RER */
#define T_CH	0x01000000u	/* TCH / RCH */
#define R_FS	0x00000200u
#define R_LS	0x00000100u
#define R_MF	0x00000400u

/* ---- state ----------------------------------------------------------- */

static uint8_t	*page;			/* the BAR, normally PROT_NONE */
static uint32_t	csr[NCSR];		/* register shadow */
static uint32_t	tx_cur, rx_cur;		/* current descriptor (bus) */
static int	link_up = 1;

/* pending single-step */
static volatile int	step_active;
static volatile uint32_t step_off;
static volatile int	step_write;

/* SROM */
static uint16_t	srom[64];
static int	sr_cs, sr_clk, sr_nbits, sr_phase, sr_dout;
static uint32_t	sr_shift;
static unsigned	sr_addr, sr_bit;

/* MII management (QEMU tulip_mii) */
#define CSR9_MDI	0x00080000u
#define CSR9_MII	0x00040000u
#define CSR9_MDO	0x00020000u
#define CSR9_MDC	0x00010000u
static const uint16_t mdi_reset[32] = {	/* QEMU tulip_mdi_default */
	0x3100, 0xf02c, 0x7810, 0x0000, 0x0501, 0x4181, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0003, 0x0000, 0x0001, 0x0000, 0x3b40, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
};
static const uint16_t mdi_mask[32] = {	/* QEMU tulip_mdi_mask (read-only) */
	0x0000, 0xffff, 0xffff, 0xffff, 0xc01f, 0xffff, 0xffff, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0fff, 0x0000, 0xffff, 0xffff, 0x0000, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
};
static uint16_t	mdi[32];
static uint32_t	mii_word, mii_bitcnt, old_csr9;

/* DMA arenas (bus -> VA) */
#define MAX_ARENA 1024		/* DMA mappings */
static struct { uintptr_t va; uint32_t bus; uintptr_t size; } arenas[MAX_ARENA];
static int narenas;

/* wire (Tx frames) and pending Rx frames: small FIFOs */
#define FIFO_N	64
#define FRAME_MAX 1600
typedef struct { uint32_t len; uint8_t data[FRAME_MAX]; } frame_t;
static frame_t	wire[FIFO_N];
static unsigned	wire_head, wire_tail;
static frame_t	rxq[FIFO_N];
static unsigned	rxq_head, rxq_tail;
static uint8_t	txacc[FRAME_MAX * 2];	/* frame being gathered */
static uint32_t	txacc_len;

/* statistics */
static unsigned long n_traps, n_tx_frames, n_tx_setup, n_rx_frames,
		     n_bad_bus, n_wire_drops, n_srom_words,
		     n_mii_reads, n_mii_reads_phy1, n_mii_writes, n_no_master;

/* ---- bus address translation ---------------------------------------- */

void
model_tulip_add_arena(uintptr_t va, uint32_t bus, uintptr_t size)
{
	if (narenas < MAX_ARENA) {
		arenas[narenas].va = va;
		arenas[narenas].bus = bus;
		arenas[narenas].size = size;
		narenas++;
	}
}

static void *
bus_va(uint32_t bus, uint32_t len)
{
	int i;

	if (!model_bus_master()) {
		n_no_master++;
		return NULL;
	}
	for (i = 0; i < narenas; i++)
		/* a DMA object never crosses a page: no cross-grant runs */
		if (bus >= arenas[i].bus &&
		    (uint64_t)bus + len <= (uint64_t)arenas[i].bus + arenas[i].size)
			return (void *)(arenas[i].va + (bus - arenas[i].bus));
	n_bad_bus++;
	csr[5] |= ST_FBE;
	return NULL;
}

void
model_tulip_del_arena(uintptr_t va)
{
	int i;

	for (i = 0; i < narenas; i++)
		if (arenas[i].va == va) {
			arenas[i] = arenas[--narenas];
			return;
		}
}

/* ---- MII management port: a port of QEMU's tulip_mii() --------------- */

static void
mii_clock(void)
{
	uint32_t changed = old_csr9 ^ csr[9];
	unsigned op, phy, reg;

	if (!(changed & CSR9_MDC) || !(csr[9] & CSR9_MDC))
		return;			/* MDC rising edges only */
	mii_bitcnt++;
	mii_word <<= 1;
	if ((csr[9] & CSR9_MDO) &&
	    (mii_bitcnt < 16 || !(csr[9] & CSR9_MII)))
		mii_word |= 1;		/* op/address/write-data bits */
	if (mii_bitcnt >= 16 && (csr[9] & CSR9_MII)) {
		if (mii_word & 0x8000)
			csr[9] |= CSR9_MDI;
		else
			csr[9] &= ~CSR9_MDI;
	}
	if (mii_word == 0xffffffffu) {
		mii_bitcnt = 0;		/* preamble */
	} else if (mii_bitcnt == 16) {
		op = (mii_word >> 12) & 0x0f;
		phy = (mii_word >> 7) & 0x1f;
		reg = (mii_word >> 2) & 0x1f;
		if (op == 6) {
			n_mii_reads++;
			if (phy == 1)
				n_mii_reads_phy1++;
			mii_word = phy == 1 ? mdi[reg] : 0;
		}
	} else if (mii_bitcnt == 32) {
		op = (mii_word >> 28) & 0x0f;
		phy = (mii_word >> 23) & 0x1f;
		reg = (mii_word >> 18) & 0x1f;
		if (op == 5) {
			n_mii_writes++;
			if (phy == 1)
				mdi[reg] = (uint16_t)((mdi[reg] & ~mdi_mask[reg]) |
				    (mii_word & 0xffff & mdi_mask[reg]));
		}
	}
}

/* ---- SROM (93C46, read command only) -------------------------------- */

static void
srom_init(const uint8_t mac[6])
{
	memset(srom, 0, sizeof srom);
	srom[9] = 0x0103;	/* byte 18: format version 3, byte 19: 1 chip */
	srom[10] = mac[0] | (mac[1] << 8);
	srom[11] = mac[2] | (mac[3] << 8);
	srom[12] = mac[4] | (mac[5] << 8);
}

/*
 * Called for every CSR9 write.  On a rising SCLK edge with chip select:
 * shift in the start bit, the 2-bit opcode and the 6-bit address, then
 * shift out a dummy 0 followed by D15..D0 (the bit is valid after the
 * rising edge, which is when shrk_srom_read_pio samples SDOUT).
 */
static void
srom_write(uint32_t v)
{
	int cs = (v & ROM_SR) && (v & ROM_SCS);
	int clk = (v & ROM_SCLK) != 0;
	int din = (v & ROM_SDIN) != 0;

	if (!cs) {
		sr_cs = 0;
		sr_clk = clk;
		sr_phase = 0;
		sr_nbits = 0;
		sr_shift = 0;
		sr_dout = 0;
		return;
	}
	if (!sr_cs) {			/* chip select edge: start over */
		sr_cs = 1;
		sr_phase = 0;
		sr_nbits = 0;
		sr_shift = 0;
	}
	if (clk && !sr_clk) {		/* rising edge */
		switch (sr_phase) {
		case 0:			/* wait for start bit */
			if (din) {
				sr_phase = 1;
				sr_nbits = 0;
				sr_shift = 0;
			}
			break;
		case 1:			/* opcode (2) + address (6) */
			sr_shift = (sr_shift << 1) | (uint32_t)din;
			if (++sr_nbits == 8) {
				sr_addr = sr_shift & 0x3f;
				sr_phase = ((sr_shift >> 6) == 2) ? 2 : 3;
				sr_bit = 0;
				sr_dout = 0;	/* dummy zero */
				n_srom_words++;
			}
			break;
		case 2:			/* data out, MSB first */
			if (sr_bit < 16)
				sr_dout = (srom[sr_addr] >> (15 - sr_bit)) & 1;
			else
				sr_dout = 0;
			sr_bit++;
			break;
		default:		/* unsupported command: ignore */
			break;
		}
	}
	sr_clk = clk;
}

/* ---- rings ----------------------------------------------------------- */

static uint32_t
next_desc(uint32_t cur, uint32_t base, const uint32_t *d)
{
	uint32_t dsl = (csr[0] >> 2) & 0x1f;	/* skip, in longwords */

	if (d[1] & T_ER)
		return base;
	if (d[1] & T_CH)
		return d[3];
	return cur + 16 + dsl * 4;
}

static void
wire_put(const uint8_t *p, uint32_t len)
{
	if (wire_head - wire_tail >= FIFO_N || len > FRAME_MAX) {
		n_wire_drops++;
		return;
	}
	wire[wire_head % FIFO_N].len = len;
	memcpy(wire[wire_head % FIFO_N].data, p, len);
	wire_head++;
}

static void
tx_process(void)
{
	int guard;

	if (!(csr[6] & OM_ST) || tx_cur == 0)
		return;
	for (guard = 0; guard < 4096; guard++) {
		uint32_t *d = bus_va(tx_cur, 16);
		uint32_t c, l1, l2;

		if (d == NULL)
			return;
		if (!(d[0] & D_OWN)) {
			csr[5] |= ST_TU;	/* suspended: nothing owned */
			return;
		}
		c = d[1];
		l1 = c & 0x7ff;
		l2 = (c >> 11) & 0x7ff;
		if (c & T_SET) {
			/* setup frame: address filter; not transmitted */
			n_tx_setup++;
		} else {
			uint8_t *b;

			if (c & T_FS)
				txacc_len = 0;
			if (l1) {
				b = bus_va(d[2], l1);
				if (b == NULL)
					return;
				if (txacc_len + l1 <= sizeof txacc)
					memcpy(txacc + txacc_len, b, l1);
				txacc_len += l1;
			}
			if (l2 && !(c & T_CH)) {
				b = bus_va(d[3], l2);
				if (b == NULL)
					return;
				if (txacc_len + l2 <= sizeof txacc)
					memcpy(txacc + txacc_len, b, l2);
				txacc_len += l2;
			}
			if (c & T_LS) {
				if (txacc_len <= sizeof txacc)
					wire_put(txacc, txacc_len);
				n_tx_frames++;
				txacc_len = 0;
			}
		}
		d[0] = 0;			/* done, no errors */
		if (c & T_IC)
			csr[5] |= ST_TI;
		tx_cur = next_desc(tx_cur, csr[4], d);
	}
}

static uint32_t
crc32_le(const uint8_t *p, uint32_t n)
{
	uint32_t c = 0xffffffffu;
	int k;

	while (n--) {
		c ^= *p++;
		for (k = 0; k < 8; k++)
			c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
	}
	return ~c;
}

static void
rx_process(void)
{
	int guard;

	if (!(csr[6] & OM_SR) || rx_cur == 0)
		return;
	for (guard = 0; guard < FIFO_N && rxq_tail != rxq_head; guard++) {
		frame_t *f = &rxq[rxq_tail % FIFO_N];
		uint32_t *d = bus_va(rx_cur, 16);
		uint32_t l1, l2, flen, crc;
		uint8_t *b, *b2 = NULL, whole[FRAME_MAX];

		if (d == NULL)
			return;
		if (!(d[0] & D_OWN)) {
			csr[5] |= ST_RU;	/* no buffer: frame waits */
			return;
		}
		l1 = d[1] & 0x7ff;
		l2 = (d[1] & T_CH) ? 0 : (d[1] >> 11) & 0x7ff;
		flen = f->len + 4;		/* + CRC */
		if (flen > l1 + l2) {
			/* multi-descriptor frames not modelled: drop */
			fprintf(stderr, "[tulip] rx frame %u > buffers %u: "
				"dropped\n", flen, l1 + l2);
			rxq_tail++;
			continue;
		}
		if (l1 > flen)
			l1 = flen;
		b = bus_va(d[2], l1);
		if (b != NULL && flen > l1)
			b2 = bus_va(d[3], flen - l1);
		if (b == NULL || (flen > l1 && b2 == NULL))
			return;
		memcpy(whole, f->data, f->len);
		crc = crc32_le(f->data, f->len);
		memcpy(whole + f->len, &crc, 4);
		memcpy(b, whole, l1);
		if (flen > l1)			/* then the second buffer */
			memcpy(b2, whole + l1, flen - l1);
		d[0] = (flen << 16) | R_FS | R_LS |
		       ((f->data[0] & 1) ? R_MF : 0);	/* OWN cleared */
		csr[5] |= ST_RI;
		n_rx_frames++;
		rxq_tail++;
		rx_cur = next_desc(rx_cur, csr[3], d);
	}
}

/* ---- register semantics ---------------------------------------------- */

static void
reset(void)
{
	memset(csr, 0, sizeof csr);
	csr[5] = 0;
	tx_cur = rx_cur = 0;
	txacc_len = 0;
	sr_cs = sr_clk = sr_phase = sr_nbits = sr_dout = 0;
	mii_word = mii_bitcnt = old_csr9 = 0;	/* PHY registers survive SWR */
}

/*
 * CSR5 with NIS/AIS as QEMU's tulip_update_int computes them: from the
 * status bits that CSR7 enables, not from all status bits.
 */
static uint32_t
csr5_summary(void)
{
	uint32_t v = csr[5] & ~(ST_NIS | ST_AIS);
	uint32_t ie = v & csr[7];

	if (ie & ST_NORMAL)
		v |= ST_NIS;
	if (ie & ST_ABNORMAL)
		v |= ST_AIS;
	return v;
}

/* The INTA# level: QEMU asserts it iff CSR5 & CSR7 & (AIS | NIS). */
int
model_tulip_irq_level(void)
{
	return (csr5_summary() & csr[7] & (ST_AIS | ST_NIS)) != 0;
}

static uint32_t
csr_read(unsigned n)
{
	uint32_t v;

	switch (n) {
	case 5:
		v = csr5_summary();
		/* process states: Tx suspended (6) / Rx waiting (3) if on */
		if (csr[6] & OM_ST)
			v |= 6u << 20;
		if (csr[6] & OM_SR)
			v |= 3u << 17;
		return v;
	case 8:
		return 0;		/* no missed frames */
	case 9:
		v = csr[9] & ~ROM_SDOUT;	/* MDI as mii_clock left it */
		if ((csr[9] & ROM_SR) && sr_dout)
			v |= ROM_SDOUT;
		return v;
	case 12:
		return link_up ? 0x00000000u : 0x00000080u;
	default:
		return csr[n];
	}
}

static void
csr_write(unsigned n, uint32_t v)
{
	uint32_t old;

	switch (n) {
	case 0:
		if (v & 1) {
			reset();
			return;
		}
		csr[0] = v;
		return;
	case 1:
		tx_process();
		return;
	case 2:
		rx_process();
		return;
	case 3:
		csr[3] = v;
		rx_cur = v;
		return;
	case 4:
		csr[4] = v;
		tx_cur = v;
		return;
	case 5:
		csr[5] &= ~(v & 0x0001ffffu);	/* write 1 to clear */
		return;
	case 6:
		old = csr[6];
		csr[6] = v;
		if ((v & OM_ST) && !(old & OM_ST))
			tx_process();
		if ((v & OM_SR) && !(old & OM_SR))
			rx_process();
		return;
	case 9:
		/* as QEMU: a write does not clear MII read data */
		csr[9] = (csr[9] & CSR9_MDI) | (v & ~CSR9_MDI);
		srom_write(v);
		mii_clock();
		old_csr9 = csr[9];
		return;
	default:
		csr[n] = v;
		return;
	}
}

/* ---- trap machinery -------------------------------------------------- */

static struct sigaction old_segv, old_trap;

static void
fill_page(void)
{
	unsigned i;

	for (i = 0; i < NCSR; i++) {
		uint32_t v = csr_read(i);

		memcpy(page + 8 * i, &v, 4);
	}
}

static void
on_segv(int sig, siginfo_t *si, void *ctx)
{
	ucontext_t *uc = ctx;
	uint8_t *a = si->si_addr;

	if (page == NULL || a < page || a >= page + PAGE || step_active) {
		/* not ours: report, then crash as if we weren't here */
		char m[96];
		int n = snprintf(m, sizeof m, "[tulip] foreign SIGSEGV addr %p "
				 "rip 0x%llx\n", (void *)a, (unsigned long long)
				 uc->uc_mcontext.gregs[REG_RIP]);

		void *bt[32];

		if (n > 0)
			(void)!write(2, m, (size_t)n);
		/* frame 2 is the faulting function (0 here, 1 the trampoline) */
		backtrace_symbols_fd(bt, backtrace(bt, 32), 2);
		sigaction(SIGSEGV, &old_segv, NULL);
		raise(sig);
		return;
	}
	n_traps++;
	step_off = (uint32_t)(a - page);
	step_write = (uc->uc_mcontext.gregs[REG_ERR] & 2) != 0;
	step_active = 1;
	mprotect(page, PAGE, PROT_READ | PROT_WRITE);
	fill_page();
	uc->uc_mcontext.gregs[REG_EFL] |= 0x100;	/* TF: one step */
}

static void
on_trap(int sig, siginfo_t *si, void *ctx)
{
	ucontext_t *uc = ctx;

	if (!step_active) {
		sigaction(SIGTRAP, &old_trap, NULL);
		raise(sig);
		return;
	}
	(void)si;
	uc->uc_mcontext.gregs[REG_EFL] &= ~0x100L;
	if (step_write) {
		uint32_t off = step_off & ~3u, v;

		memcpy(&v, page + off, 4);
		if ((off & 7) == 0 && off / 8 < NCSR)
			csr_write(off / 8, v);
	}
	mprotect(page, PAGE, PROT_NONE);
	step_active = 0;
}

/* ---- I/O BAR (BAR0): the same CSRs through port I/O ------------------ */

/*
 * The 21143's CSRs are also decoded in I/O space (BAR0, 128 bytes, CSRn
 * at 8*n), as QEMU's tulip does.  Only 4-byte accesses at CSR offsets are meaningful.
 */
static unsigned long n_io_csr;

uint32_t
model_tulip_io_read(uint32_t off)
{
	n_io_csr++;
	if ((off & 7) == 0 && off / 8 < NCSR)
		return csr_read(off / 8);
	return 0;
}

void
model_tulip_io_write(uint32_t off, uint32_t v)
{
	n_io_csr++;
	if ((off & 7) == 0 && off / 8 < NCSR)
		csr_write(off / 8, v);
}

unsigned long
model_tulip_io_accesses(void)
{
	return n_io_csr;
}

/* ---- API ------------------------------------------------------------- */

void *
model_tulip_init(const uint8_t mac[6])
{
	struct sigaction sa;

	page = mmap(NULL, PAGE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (page == MAP_FAILED) {
		perror("tulip: mmap");
		exit(70);
	}
	reset();
	memcpy(mdi, mdi_reset, sizeof mdi);
	srom_init(mac);
	memset(&sa, 0, sizeof sa);
	sa.sa_flags = SA_SIGINFO | SA_NODEFER;
	sigemptyset(&sa.sa_mask);
	sa.sa_sigaction = on_segv;
	sigaction(SIGSEGV, &sa, &old_segv);
	sa.sa_sigaction = on_trap;
	sigaction(SIGTRAP, &sa, &old_trap);
	return page;
}

void
model_tulip_set_link(int up)
{
	link_up = up;
}

int
model_tulip_inject(const uint8_t *frame, uint32_t len)
{
	if (rxq_head - rxq_tail >= FIFO_N || len > FRAME_MAX - 4)
		return -1;
	rxq[rxq_head % FIFO_N].len = len;
	memcpy(rxq[rxq_head % FIFO_N].data, frame, len);
	rxq_head++;
	rx_process();
	return 0;
}

/* Device-side work that a real chip would do on its own: retry Rx. */
void
model_tulip_tick(void)
{
	rx_process();
}

int
model_tulip_wire_get(uint8_t *buf, uint32_t max)
{
	frame_t *f;
	uint32_t n;

	if (wire_tail == wire_head)
		return 0;
	f = &wire[wire_tail % FIFO_N];
	n = f->len < max ? f->len : max;
	memcpy(buf, f->data, n);
	wire_tail++;
	return (int)n;
}

unsigned
model_tulip_rx_pending(void)
{
	return rxq_head - rxq_tail;
}

void
model_tulip_dump(FILE *f)
{
	unsigned i;

	fprintf(f, "tulip CSRs:\n");
	for (i = 0; i < NCSR; i++)
		fprintf(f, "  CSR%-2u = 0x%08x%s", i, csr_read(i),
			(i % 4 == 3) ? "\n" : "");
	fprintf(f, "tulip: %lu traps, %lu SROM words, %lu setup frames, "
		"%lu tx frames, %lu rx frames, %lu bad bus addrs, "
		"%lu wire drops\n", n_traps, n_srom_words, n_tx_setup,
		n_tx_frames, n_rx_frames, n_bad_bus, n_wire_drops);
	fprintf(f, "tulip MII: %lu reads (%lu at phy 1), %lu writes; "
		"BMCR 0x%04x; %lu DMA attempts without bus master\n",
		n_mii_reads, n_mii_reads_phy1, n_mii_writes, mdi[0],
		n_no_master);
}

unsigned long
model_tulip_no_master(void)
{
	return n_no_master;
}

unsigned long
model_tulip_mii_reads(void)
{
	return n_mii_reads_phy1;
}

unsigned long
model_tulip_bad_bus(void)
{
	return n_bad_bus;
}
