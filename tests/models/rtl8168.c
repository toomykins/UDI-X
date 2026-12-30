/*
 * tests/models/rtl8168.c -- a register-level model of the
 * Realtek RTL8168H (PCI 10ec:8168 rev 0x15, TXCFG XID 0x541) for the
 * Linux host harness: the chip of the development host, so the same
 * driver can later be run on its silicon through linux-vfio.
 *
 * Written from the same public facts as the driver (OpenBSD re(4)
 * register map and usage; no Linux source).  Where those facts leave the
 * chip's behaviour open the model picks one and marks it ASSUMED.
 *
 * Modelled:
 *   - 256-byte register file behind BAR2 (any width, any alignment: the
 *     bytes are what count, as with byte enables)
 *   - COMMAND: soft reset (self-clearing after a few reads; rings,
 *     ISR/IMR, RXCFG filter bits, TX/RX enables cleared; IDR, MAR and
 *     config kept), STOPREQ, TX/RX enables
 *   - IDR0-5 writable only inside the EECMD 0xC0 config window (a write
 *     outside it is ignored and counted suspicious)
 *   - TXCFG: hardware revision bits read-only (XID 0x541), QUEUE_EMPTY,
 *     MAC loopback (bits 17-18 = 3): TX frames come back as RX, but
 *     LATE, as on the RTL8168H (laddy, 2026-12-15): TOK is set at once,
 *     the frame lands (ROK) right after the next ISR read, or after
 *     two ticks.  So TOK and ROK race an interrupt handler between its
 *     ISR read and its write-back, as they do on silicon.
 *   - MISC bit 19 (RXDV gate): set at power-on (ASSUMED); while set the
 *     chip receives nothing (frames counted as gated drops)
 *   - PHYAR: the internal PHY (BMCR, BMSR, ID, ANAR, GTCR, page select),
 *     a few reads busy per access; flag polarity as re(4) uses it
 *   - PHYSTAT from the PHY's link; autonegotiation completes AN_TICKS
 *     ticks after a restart.  ASSUMED power-on state: BMCR power-down
 *     set, as a driver that brought the interface down leaves it
 *   - ISR (write 1 to clear), IMR, interrupt level = ISR & IMR; MSI
 *     edges counted at every 0 -> 1 change of that level, wherever it
 *     happens (an IMR 0 -> mask rewrite with events pending is one):
 *     model_rtl8168_irq_edges()
 *   - TX: normal-priority ring from TXLIST, walked on a GTXSTART poll
 *     from where it stopped to the first descriptor it does not own;
 *     FS..LS gather, EOR wraps, OWN cleared, ISR TX_OK; the chip pads
 *     short frames (AUTOPAD)
 *   - RX: ring from RXLIST; receive filter (INDIV/BROAD/MULTI with the
 *     PCIe parts' reversed MAR order/ALLPHYS); frame + FCS written to
 *     the buffer, word 0 = FS|LS|EOR kept|length incl. FCS, OWN cleared,
 *     ISR RX_OK; no descriptor: dropped, ISR RX_DESC_UNAVAIL (ASSUMED:
 *     no internal FIFO holds it); longer than RMS or the buffer: dropped
 *   - DMA through the arenas the harness registers; anything outside is a
 *     master abort (counted; that engine stops until a reset)
 *
 * Not modelled: interrupt moderation timer, MSI-X table, dump-stats,
 * jumbo, checksum offload, VLAN tags, the high-priority ring, ERI/OCP.
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nic.h"

#define BAR_SIZE	4096u		/* BAR2 window; registers 0x00-0xFF */
#define NREG		256u

/* registers */
#define R_IDR0		0x00
#define R_MAR0		0x08
#define R_TXLIST	0x20
#define R_CMD		0x37
#define R_GTXSTART	0x38
#define R_IMR		0x3C
#define R_ISR		0x3E
#define R_TXCFG		0x40
#define R_RXCFG		0x44
#define R_MISSED	0x4C
#define R_EECMD		0x50
#define R_PHYAR		0x60
#define R_PHYSTAT	0x6C
#define R_RMS		0xDA
#define R_RXLIST	0xE4
#define R_MISC		0xF0

#define CMD_TX		0x04
#define CMD_RX		0x08
#define CMD_RESET	0x10
#define CMD_STOPREQ	0x80

#define ISR_ROK		0x0001
#define ISR_TOK		0x0004
#define ISR_RDU		0x0010
#define ISR_LINKCHG	0x0020
#define ISR_SERR	0x8000

#define TXCFG_HWREV	0x7C800000u
#define TXCFG_XID	0x7CF00000u	/* bits 30:20 less IFG (24-25) */
#define TXCFG_QEMPTY	0x00000800u
#define TXCFG_LOOP	0x00060000u
#define XID_8168H	0x541u

#define RXCFG_ALLPHYS	0x1u
#define RXCFG_INDIV	0x2u
#define RXCFG_MULTI	0x4u
#define RXCFG_BROAD	0x8u

#define MISC_RXDV_GATE	0x00080000u

#define D_OWN		0x80000000u
#define D_EOR		0x40000000u
#define D_FS		0x20000000u
#define D_LS		0x10000000u

#define BMCR_RESET	0x8000
#define BMCR_ANEN	0x1000
#define BMCR_PDOWN	0x0800
#define BMCR_ANRESTART	0x0200
#define BMSR_LINK	0x0004
#define BMSR_ANDONE	0x0020

#define RESET_READS	3	/* COMMAND reads with the reset bit still set */
#define PHY_READS	2	/* PHYAR reads before an access completes */
#define AN_TICKS	3
#define FRAME_MAX	9216
#define WIRE_N		512
#define MAX_RING	1024	/* walking further without EOR: an abort */

static uint8_t	r[NREG];
static uint16_t	isr;
static unsigned long n_edges;		/* MSI: 0 -> 1 changes of ISR & IMR */
static int	last_level;
static uint8_t	mac_rom[6];
static int	reset_busy;
static int	phy_busy, phy_is_write;
static uint32_t	phy_arg;
static uint16_t	phy[32];
static int	cable = 1, link, an_timer;
static unsigned	tx_idx, rx_idx;
static int	tx_dead, rx_dead;

typedef struct { uint32_t len; uint8_t data[FRAME_MAX]; } frame_t;
#define LOOPQ_N	8
static frame_t	loopq[LOOPQ_N];		/* looped TX frames not yet landed */
static unsigned	loopq_n;
static unsigned	loopq_age;		/* ticks the oldest has waited */
static frame_t	wire[WIRE_N];
static unsigned	wire_head, wire_tail;

#define MAX_ARENA 1024
static struct { uintptr_t va; uint32_t bus; uintptr_t size; } arenas[MAX_ARENA];
static int	narenas;

static unsigned long n_bad_bus, n_no_master, n_rx_dropped, n_rx_gated,
		     n_rx_filtered, n_rx_toolong, n_rx_frames, n_tx_frames,
		     n_suspicious, n_resets, n_phy_ops, n_logs, n_loop;

/* ---- helpers ------------------------------------------------------------ */

static uint32_t
get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	       (uint32_t)p[3] << 24;
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

#define REG32(o)	get32(&r[o])
#define REG16(o)	((uint16_t)(r[o] | r[(o) + 1] << 8))

static void
logmsg(const char *what, unsigned long long a)
{
	if (n_logs++ < 24)
		fprintf(stderr, "[rtl8168] %s 0x%llx\n", what, a);
}

static void
suspicious(const char *what, unsigned long long a)
{
	n_suspicious++;
	logmsg(what, a);
}

static uint32_t
crc32_le(const uint8_t *p, uint32_t n)
{
	uint32_t c = 0xFFFFFFFFu;
	int k;

	while (n--) {
		c ^= *p++;
		for (k = 0; k < 8; k++)
			c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
	}
	return ~c;
}

/* ether_crc32_be, as re(4)'s multicast hash uses it */
static uint32_t
crc32_be(const uint8_t *p, int n)
{
	uint32_t crc = 0xFFFFFFFFu, carry;
	uint8_t c;
	int i, j;

	for (i = 0; i < n; i++) {
		c = p[i];
		for (j = 0; j < 8; j++) {
			carry = ((crc >> 31) & 1) ^ (c & 1);
			crc <<= 1;
			c >>= 1;
			if (carry)
				crc = (crc ^ 0x04C11DB6u) | carry;
		}
	}
	return crc;
}

/* ---- DMA ---------------------------------------------------------------- */

void
model_rtl8168_add_arena(uintptr_t va, uint32_t bus, uintptr_t size)
{
	if (narenas < MAX_ARENA) {
		arenas[narenas].va = va;
		arenas[narenas].bus = bus;
		arenas[narenas].size = size;
		narenas++;
	}
}

void
model_rtl8168_del_arena(uintptr_t va)
{
	int i;

	for (i = 0; i < narenas; i++)
		if (arenas[i].va == va) {
			arenas[i] = arenas[--narenas];
			return;
		}
}

/* NULL: no DMA (bus master off: retry later; or a master abort: the
 * engine stops) */
static uint8_t *
dma(uint64_t a, uint32_t len, int *dead, const char *what)
{
	int i;

	if (!model_bus_master()) {
		n_no_master++;
		return NULL;
	}
	for (i = 0; i < narenas; i++)
		if (a >= arenas[i].bus &&
		    a + len <= (uint64_t)arenas[i].bus + arenas[i].size)
			return (uint8_t *)(arenas[i].va +
					   (uintptr_t)(a - arenas[i].bus));
	n_bad_bus++;
	if (!*dead)
		logmsg(what, (unsigned long long)a);
	*dead = 1;
	isr |= ISR_SERR;	/* ASSUMED: an abort shows as a system error */
	return NULL;
}

static uint64_t
ring_base(unsigned off)
{
	return (uint64_t)REG32(off + 4) << 32 | REG32(off);
}

/* ---- PHY ---------------------------------------------------------------- */

static void
phy_defaults(void)
{
	memset(phy, 0, sizeof phy);
	phy[0] = BMCR_ANEN | BMCR_PDOWN | 0x0140;	/* ASSUMED: left down */
	phy[1] = 0x7949;		/* 10/100 caps, AN able, ext status */
	phy[2] = 0x001C;		/* Realtek OUI */
	phy[3] = 0xC800;		/* ASSUMED model/revision */
	phy[4] = 0x01E1;
	phy[9] = 0x0200;
	phy[15] = 0x3000;		/* 1000BASE-T full/half */
}

static void
set_link(int up)
{
	if (up != link) {
		link = up;
		isr |= ISR_LINKCHG;
	}
	if (up)
		phy[1] |= BMSR_LINK | BMSR_ANDONE;
	else
		phy[1] &= (uint16_t)~(BMSR_LINK | BMSR_ANDONE);
}

static void
phy_write(unsigned reg, uint16_t v)
{
	n_phy_ops++;
	if (reg == 0x1F) {
		if (v != 0)
			suspicious("PHY page select (only page 0 modelled)", v);
		phy[reg] = v;
		return;
	}
	if (phy[0x1F] != 0)
		return;
	switch (reg) {
	case 0:
		if (v & BMCR_RESET) {
			phy_defaults();
			phy[0] &= (uint16_t)~BMCR_PDOWN;
			set_link(0);
			an_timer = AN_TICKS;
			return;
		}
		phy[0] = v & (uint16_t)~BMCR_ANRESTART;
		if (v & BMCR_PDOWN) {
			set_link(0);
			an_timer = 0;
		} else if ((v & BMCR_ANRESTART) || (!link && an_timer == 0)) {
			set_link(0);
			an_timer = AN_TICKS;
		}
		return;
	case 1: case 2: case 3: case 15:
		return;			/* read-only */
	default:
		phy[reg] = v;
	}
}

static uint16_t
phy_read(unsigned reg)
{
	n_phy_ops++;
	if (phy[0x1F] != 0)
		return 0;
	return phy[reg & 31];
}

/* ---- reset -------------------------------------------------------------- */

static void
soft_reset(void)
{
	n_resets++;
	r[R_CMD] = 0;
	put32(&r[R_RXCFG], REG32(R_RXCFG) & ~0x3Fu);
	isr = 0;
	loopq_n = 0;			/* frames in flight are lost */
	r[R_IMR] = r[R_IMR + 1] = 0;
	tx_idx = rx_idx = 0;
	tx_dead = rx_dead = 0;
}

/* ---- TX ----------------------------------------------------------------- */

static void rx_deliver(const uint8_t *f, uint32_t len);

static void
tx_process(void)
{
	static uint8_t acc[FRAME_MAX];
	uint32_t len = 0, w, n, walked = 0;
	unsigned first = 0;
	uint8_t *d, *b;
	int in_frame = 0;

	if (!(r[R_CMD] & CMD_TX) || tx_dead)
		return;
	for (;;) {
		d = dma(ring_base(R_TXLIST) + 16u * tx_idx, 16, &tx_dead,
			"TX descriptor read abort at");
		if (d == NULL)
			return;
		w = get32(d);
		if (!(w & D_OWN)) {
			if (in_frame)
				suspicious("TX frame without LS, stopped at",
					   tx_idx);
			return;
		}
		if (++walked > MAX_RING) {
			suspicious("TX ring without EOR", tx_idx);
			tx_dead = 1;
			return;
		}
		if (w & D_FS) {
			if (in_frame)
				suspicious("TX FS inside a frame", tx_idx);
			in_frame = 1;
			len = 0;
			first = tx_idx;
		} else if (!in_frame)
			suspicious("TX descriptor without FS", tx_idx);
		n = w & 0xFFFF;
		if (len + n > FRAME_MAX) {
			suspicious("TX frame too long", len + n);
			n = 0;
		}
		b = dma((uint64_t)get32(d + 12) << 32 | get32(d + 8), n,
			&tx_dead, "TX buffer read abort at");
		if (b == NULL)
			return;
		memcpy(acc + len, b, n);
		len += n;
		put32(d, w & ~D_OWN);
		tx_idx = (w & D_EOR) ? 0 : tx_idx + 1;
		if (w & D_LS) {
			(void)first;
			in_frame = 0;
			if (len < 60) {			/* AUTOPAD */
				memset(acc + len, 0, 60 - len);
				len = 60;
			}
			n_tx_frames++;
			isr |= ISR_TOK;
			if ((REG32(R_TXCFG) & TXCFG_LOOP) == TXCFG_LOOP) {
				n_loop++;
				if (loopq_n < LOOPQ_N) {	/* lands later */
					loopq[loopq_n].len = len;
					memcpy(loopq[loopq_n].data, acc, len);
					loopq_n++;
				} else
					rx_deliver(acc, len);
			} else if (wire_head - wire_tail < WIRE_N) {
				frame_t *f = &wire[wire_head++ % WIRE_N];

				f->len = len;
				memcpy(f->data, acc, len);
			}
		}
	}
}

/* ---- RX ----------------------------------------------------------------- */

static int
rx_accept(const uint8_t *f)
{
	uint32_t c = REG32(R_RXCFG), h;
	uint32_t mar0 = REG32(R_MAR0), mar4 = REG32(R_MAR0 + 4), word;

	if (c & RXCFG_ALLPHYS)
		return 1;
	if (!(f[0] & 1))
		return (c & RXCFG_INDIV) && memcmp(f, &r[R_IDR0], 6) == 0;
	if (memcmp(f, "\xff\xff\xff\xff\xff\xff", 6) == 0)
		return (c & RXCFG_BROAD) != 0;
	if (!(c & RXCFG_MULTI))
		return 0;
	/* PCIe parts: MAR0 = swap32(hash bits 32-63), MAR4 = swap32(0-31) */
	h = crc32_be(f, 6) >> 26;
	word = h < 32 ? __builtin_bswap32(mar4) : __builtin_bswap32(mar0);
	return (word >> (h & 31)) & 1;
}

static void
rx_deliver(const uint8_t *f, uint32_t len)
{
	uint8_t *d, *b;
	uint32_t w, bufsz, tot = len + 4, fcs;

	if (!(r[R_CMD] & CMD_RX) || rx_dead) {
		n_rx_dropped++;
		return;
	}
	if (REG32(R_MISC) & MISC_RXDV_GATE) {
		n_rx_gated++;
		n_rx_dropped++;
		return;
	}
	if (!rx_accept(f)) {
		n_rx_filtered++;
		return;
	}
	if (tot > REG16(R_RMS)) {
		n_rx_toolong++;
		n_rx_dropped++;
		return;
	}
	d = dma(ring_base(R_RXLIST) + 16u * rx_idx, 16, &rx_dead,
		"RX descriptor read abort at");
	if (d == NULL) {
		n_rx_dropped++;
		return;
	}
	w = get32(d);
	if (!(w & D_OWN)) {
		isr |= ISR_RDU;
		n_rx_dropped++;
		put32(&r[R_MISSED], REG32(R_MISSED) + 1);
		return;
	}
	bufsz = w & 0x3FFF;
	if (tot > bufsz) {
		/* ASSUMED: RMS no larger than the buffers is the driver's
		 * job; a frame that does not fit is dropped */
		suspicious("RX frame longer than its buffer", tot);
		n_rx_toolong++;
		n_rx_dropped++;
		return;
	}
	b = dma((uint64_t)get32(d + 12) << 32 | get32(d + 8), tot, &rx_dead,
		"RX buffer write abort at");
	if (b == NULL) {
		n_rx_dropped++;
		return;
	}
	memcpy(b, f, len);
	fcs = crc32_le(f, len);
	put32(b + len, fcs);
	put32(d + 4, 0);
	put32(d, (w & D_EOR) | D_FS | D_LS | tot);
	rx_idx = (w & D_EOR) ? 0 : (rx_idx + 1) % MAX_RING;
	n_rx_frames++;
	isr |= ISR_ROK;
}

/* ---- registers ------------------------------------------------------------ */

/* MSI: a message per 0 -> 1 change of ISR & IMR */
static void
edge_check(void)
{
	int lv = (isr & REG16(R_IMR)) != 0;

	if (lv && !last_level)
		n_edges++;
	last_level = lv;
}

/* looped-back frames land (they were queued by tx_process) */
static void
loop_land(void)
{
	unsigned i;

	for (i = 0; i < loopq_n; i++)
		rx_deliver(loopq[i].data, loopq[i].len);
	loopq_n = 0;
	loopq_age = 0;
}

/* refresh the bytes whose value the chip computes */
static void
view(void)
{
	uint32_t t = REG32(R_TXCFG) & ~(TXCFG_XID | TXCFG_QEMPTY);

	r[R_ISR] = (uint8_t)isr;
	r[R_ISR + 1] = (uint8_t)(isr >> 8);
	put32(&r[R_TXCFG], t | XID_8168H << 20 | TXCFG_QEMPTY);
	r[R_PHYSTAT] = link ? 0x13 : 0x00;	/* 1000, link, full */
	if (reset_busy)
		r[R_CMD] |= CMD_RESET;
}

static int
covers(uint32_t off, uint32_t w, uint32_t reg)
{
	return reg >= off && reg < off + w;
}

uint32_t
model_rtl8168_mmio_read(uint32_t off, uint32_t width)
{
	uint32_t v = 0, i;

	if (off + width > NREG)
		return 0xFFFFFFFFu >> (32 - 8 * width);
	if (covers(off, width, R_CMD) && reset_busy && --reset_busy == 0) {
		soft_reset();
	}
	if (covers(off, width, R_PHYAR + 3) && phy_busy && --phy_busy == 0) {
		unsigned reg = (phy_arg >> 16) & 31;

		if (phy_is_write) {
			phy_write(reg, (uint16_t)phy_arg);
			put32(&r[R_PHYAR], phy_arg & 0x7FFFFFFFu);
		} else
			put32(&r[R_PHYAR], 0x80000000u | (phy_arg & 0x1F0000u) |
			      phy_read(reg));
	}
	view();
	for (i = 0; i < width; i++)
		v |= (uint32_t)r[off + i] << (8 * i);
	if (covers(off, width, R_ISR))
		loop_land();		/* just after the handler's read */
	edge_check();
	return v;
}

void
model_rtl8168_mmio_write(uint32_t off, uint32_t width, uint32_t val)
{
	uint8_t nb[4];
	uint32_t i, o;

	if (off + width > NREG) {
		suspicious("write beyond the registers at", off);
		return;
	}
	for (i = 0; i < width; i++)
		nb[i] = (uint8_t)(val >> (8 * i));
	for (i = 0; i < width; i++) {
		o = off + i;
		if (o < 6) {
			if (r[R_EECMD] != 0xC0)
				suspicious("IDR write outside the config "
					   "window at", o);
			else
				r[o] = nb[i];
		} else if (o == R_ISR || o == R_ISR + 1) {
			isr &= (uint16_t)~((uint16_t)nb[i] << (8 * (o - R_ISR)));
		} else if (o == R_CMD) {
			uint8_t c = nb[i];

			if (c & CMD_RESET) {
				reset_busy = RESET_READS;
				r[R_CMD] = CMD_RESET;
			} else if (c & CMD_STOPREQ)
				r[R_CMD] = 0;		/* stops TX and RX */
			else
				r[R_CMD] = c & (CMD_TX | CMD_RX);
		} else if (o == R_GTXSTART) {
			if (nb[i] & 0x40) {
				if (!(r[R_CMD] & CMD_TX))
					suspicious("TX poll with TX off", 0);
				tx_process();
			}
		} else if (o >= R_TXLIST && o < R_TXLIST + 8) {
			if (r[R_CMD] & CMD_TX)
				suspicious("TXLIST written with TX on", o);
			r[o] = nb[i];
		} else if (o >= R_RXLIST && o < R_RXLIST + 8) {
			if (r[R_CMD] & CMD_RX)
				suspicious("RXLIST written with RX on", o);
			r[o] = nb[i];
		} else if (o >= R_PHYAR && o < R_PHYAR + 4) {
			r[o] = nb[i];
			if (o == R_PHYAR + 3) {		/* the access starts */
				phy_arg = REG32(R_PHYAR);
				phy_is_write = (phy_arg & 0x80000000u) != 0;
				if (phy_busy)
					suspicious("PHY access while busy", 0);
				phy_busy = PHY_READS;
			}
		} else if (o == R_PHYSTAT)
			suspicious("PHYSTAT is read-only", nb[i]);
		else
			r[o] = nb[i];
	}
	if (covers(off, width, R_TXLIST) && (REG32(R_TXLIST) & 0xFF))
		suspicious("TX ring not 256-byte aligned", REG32(R_TXLIST));
	if (covers(off, width, R_RXLIST) && (REG32(R_RXLIST) & 0xFF))
		suspicious("RX ring not 256-byte aligned", REG32(R_RXLIST));
	edge_check();
}

/* ---- harness interface ------------------------------------------------------ */

uint32_t
model_rtl8168_bar_size(void)
{
	return BAR_SIZE;
}

void *
model_rtl8168_init(const uint8_t mac[6])
{
	memset(r, 0, sizeof r);
	memcpy(mac_rom, mac, 6);
	memcpy(&r[R_IDR0], mac, 6);		/* loaded from the EEPROM */
	put32(&r[R_MISC], MISC_RXDV_GATE);	/* ASSUMED power-on value */
	put32(&r[R_RXCFG], 0x0000E700u);	/* ASSUMED */
	r[R_RMS] = 0x00;			/* ASSUMED: 0 */
	r[0x52] = 0x0F;				/* CFG1 */
	isr = 0;
	n_edges = 0;
	last_level = 0;
	loopq_n = 0;
	reset_busy = phy_busy = 0;
	wire_head = wire_tail = 0;
	phy_defaults();
	link = 0;
	cable = 1;
	an_timer = 0;
	soft_reset();
	n_resets = 0;
	return NULL;
}

void
model_rtl8168_set_link(int up)
{
	cable = up;
	if (!up)
		set_link(0);
	else if (!link && !(phy[0] & BMCR_PDOWN))
		an_timer = AN_TICKS;
}

int
model_rtl8168_inject(const uint8_t *frame, uint32_t len)
{
	if (!link)
		return 0;		/* nobody on the other end hears it */
	rx_deliver(frame, len);
	edge_check();
	return 0;
}

int
model_rtl8168_wire_get(uint8_t *buf, uint32_t max)
{
	frame_t *f;
	uint32_t n;

	if (wire_tail == wire_head)
		return 0;
	f = &wire[wire_tail % WIRE_N];
	n = f->len < max ? f->len : max;
	memcpy(buf, f->data, n);
	wire_tail++;
	return (int)n;
}

void
model_rtl8168_tick(void)
{
	if (an_timer > 0 && --an_timer == 0 && cable &&
	    !(phy[0] & BMCR_PDOWN))
		set_link(1);
	/* a harness ticks at every idle moment: wait two, so that a
	 * delivered interrupt's ISR read comes first */
	if (loopq_n > 0 && ++loopq_age >= 2)
		loop_land();
	edge_check();
}

int
model_rtl8168_irq_level(void)
{
	return (isr & REG16(R_IMR)) != 0;
}

unsigned long
model_rtl8168_irq_edges(void)
{
	return n_edges;
}

unsigned long
model_rtl8168_bad_bus(void)
{
	return n_bad_bus;
}

unsigned long
model_rtl8168_no_master(void)
{
	return n_no_master;
}

unsigned long
model_rtl8168_rx_dropped(void)
{
	return n_rx_dropped;
}

unsigned long
model_rtl8168_suspicious(void)
{
	return n_suspicious;
}

void
model_rtl8168_dump(FILE *f)
{
	fprintf(f, "[rtl8168] cmd %02x isr %04x imr %04x txcfg %08x rxcfg "
		"%08x misc %08x link %d bmcr %04x tx_idx %u rx_idx %u\n",
		r[R_CMD], isr, REG16(R_IMR), REG32(R_TXCFG), REG32(R_RXCFG),
		REG32(R_MISC), link, phy[0], tx_idx, rx_idx);
	fprintf(f, "[rtl8168] tx %lu rx %lu (loopback %lu) dropped %lu (gated "
		"%lu, too long %lu) filtered %lu resets %lu phy ops %lu "
		"suspicious %lu bad bus %lu no master %lu\n", n_tx_frames,
		n_rx_frames, n_loop, n_rx_dropped, n_rx_gated, n_rx_toolong,
		n_rx_filtered, n_resets, n_phy_ops, n_suspicious, n_bad_bus,
		n_no_master);
}
