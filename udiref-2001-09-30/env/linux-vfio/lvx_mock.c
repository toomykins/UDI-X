/*
 * env/linux-vfio/lvx_mock.c -- a mock of the VFIO backend, for running
 * the env and real UDI drivers with no device and no privileges.
 *
 * The device models in tests/models use the bus master state below.
 *
 *   tulip  DEC 21143 (QEMU `tulip', shrkudi): BAR0 I/O 128 bytes, BAR1
 *          MMIO, mmap-able.  The MMIO page is the model's trapping page
 *          (every volatile access faults and is emulated), so the env's
 *          real mmap PIO path is what runs.  Bus-master DMA.
 *   ne2k   RTL8029 (QEMU `ne2k_pci', Acess2 ne2000): BAR0 I/O 256 bytes,
 *          read/write only -- the env's pread/pwrite PIO path.  No DMA.
 *   rtl8168 RTL8168H (udi_rtl8168): BAR0 I/O 256 bytes (unused), BAR2
 *          MMIO 4 KiB, read/write only (no mmap: the model is called per
 *          access).  Bus-master DMA through the fake IOVAs.
 *
 * What the mock enforces, as vfio-pci + a real device would:
 *   - configuration space as vfio-pci presents it: decode on (vfio-pci
 *     enabled the device), bus master OFF until the env sets it, BAR
 *     writes ignored (VFIO virtualises them), IDs read-only;
 *   - an I/O or MMIO access with that decode off reads all ones, and is
 *     counted;
 *   - DMA chunks get FAKE bus addresses (an IOVA range far from any
 *     heap VA); the tulip model translates only those, so a VA handed
 *     to the device is a bus error, counted ("bad bus");
 *   - INTx exactly as VFIO delivers it: the line (the model's level) is
 *     masked when it fires and signals a real eventfd; it stays masked
 *     until irq_unmask, and an unmask with the level still high fires
 *     again at once.  LVX_MOCK_IRQ=msi gives edge (MSI-like) delivery,
 *     =none no interrupt (the env polls).
 *
 * C99/POSIX.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/eventfd.h>

#include "lvx_glue.h"

#include "nic.h"

#ifdef LVX_NO_TULIP
/* i686: the tulip model needs x86-64 single-stepping; use ne2k or rtl8168. */
static void no_tulip(void) { fprintf(stderr, "mock: no tulip model in "
				     "this build (x86_64 only)\n"); exit(2); }
void *model_tulip_init(const uint8_t mac[6]) { no_tulip(); return 0; }
void model_tulip_add_arena(uintptr_t va, uint32_t bus, uintptr_t size) {}
void model_tulip_del_arena(uintptr_t va) {}
int model_tulip_inject(const uint8_t *f, uint32_t len) { return -1; }
void model_tulip_tick(void) {}
int model_tulip_wire_get(uint8_t *buf, uint32_t max) { return 0; }
int model_tulip_irq_level(void) { return 0; }
unsigned long model_tulip_bad_bus(void) { return 0; }
unsigned long model_tulip_no_master(void) { return 0; }
uint32_t model_tulip_io_read(uint32_t off) { return ~0u; }
void model_tulip_io_write(uint32_t off, uint32_t v) {}
#endif

#define CMD_IO		0x0001u
#define CMD_MEM		0x0002u
#define CMD_MASTER	0x0004u
#define MOCK_IOVA_BASE	0x40000000UL	/* fake bus addresses start here */
#define MOCK_IOVA_END	0xf0000000UL

typedef struct {
	int model;
	uint8_t cfg[256];
	volatile uint8_t *mmio;		/* tulip BAR1 page */
	int nommap;			/* LVX_MOCK_NOMMAP: BAR1 by pread */
	int efd;			/* IRQ eventfd, -1 if none */
	int irq_kind;
	int env_index;
	int masked, prev_level;
	unsigned long edges;		/* rtl8168: model's MSI edges seen */
} mock_dev_t;

static mock_dev_t md;
static const uint8_t mock_mac[6] = { 0x02, 0x00, 0x4c, 0x56, 0x58, 0x01 };
static const uint8_t resp_mac[6] = { 0x02, 0x00, 0x4c, 0x56, 0x58, 0xfe };
static uint32_t resp_ip;		/* network order; 0: no responder */
static unsigned long n_undecoded, n_raised, n_unmask, n_redeliver,
		     n_replies, n_wire_drop, n_chunks;
static unsigned long next_iova = MOCK_IOVA_BASE;

/* Bus mastering as the device sees it (the tulip model gates DMA). */
int
model_bus_master(void)
{
	return (md.cfg[4] & CMD_MASTER) != 0;
}

int
model_io_decode(void)
{
	return (md.cfg[4] & CMD_IO) != 0;
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = v;
	p[1] = v >> 8;
	p[2] = v >> 16;
	p[3] = v >> 24;
}

static int
level(void)
{
	return md.model == LVX_MOCK_TULIP ? model_tulip_irq_level()
	     : md.model == LVX_MOCK_RTL8168 ? model_rtl8168_irq_level()
					  : model_ne2k_irq_level();
}

static void
signal_irq(void)
{
	uint64_t one = 1;

	if (write(md.efd, &one, sizeof one) != (ssize_t)sizeof one)
		perror("mock: eventfd");
}

/* "Time passes" for the device, then the interrupt line is sampled. */
static void
mock_idle(void)
{
	int lv;

	if (md.model == LVX_MOCK_TULIP)
		model_tulip_tick();
	else if (md.model == LVX_MOCK_RTL8168)
		model_rtl8168_tick();
	else
		model_ne2k_tick();
	if (resp_ip != 0) {
		/* the responder is the far end of the wire */
		uint8_t f[1600];
		int n;

		while ((n = lvx_mock_wire_get(f, sizeof f)) > 0)
			;
	}
	if (md.efd < 0)
		return;
	lv = level();
	if (md.irq_kind == LVX_IRQ_INTX) {
		if (lv && !md.masked) {
			md.masked = 1;		/* VFIO masks INTx on delivery */
			n_raised++;
			signal_irq();
		}
	} else if (md.model == LVX_MOCK_RTL8168) {
		/* the model counts every 0 -> 1 change of ISR & IMR itself,
		 * also those inside an ISR (an IMR rewrite): one message each,
		 * and none for a level that merely stays high */
		unsigned long e = model_rtl8168_irq_edges();

		if (e != md.edges) {
			md.edges = e;
			n_raised++;
			signal_irq();
		}
	} else if (lv && !md.prev_level) {
		n_raised++;			/* MSI: an edge */
		signal_irq();
	}
	md.prev_level = lv;
}

void *
lvx_mock_open(int model)
{
	const char *e;

	memset(&md, 0, sizeof md);
	md.model = model;
	md.efd = -1;
	md.nommap = (e = getenv("LVX_MOCK_NOMMAP")) != NULL && *e == '1';
	if (model == LVX_MOCK_TULIP) {
		put32(md.cfg + 0x00, 0x00191011);	/* 1011:0019 21143 */
		put32(md.cfg + 0x08, 0x02000041);	/* Ethernet, rev 0x41 */
		put32(md.cfg + 0x10, 0x0000c001);	/* BAR0 I/O */
		put32(md.cfg + 0x14, 0xfebf0000);	/* BAR1 MMIO */
		md.mmio = model_tulip_init(mock_mac);
	} else if (model == LVX_MOCK_RTL8168) {
		put32(md.cfg + 0x00, 0x816810ec);	/* 10ec:8168 RTL8168H */
		put32(md.cfg + 0x08, 0x02000015);	/* Ethernet, rev 0x15 */
		put32(md.cfg + 0x10, 0x0000c001);	/* BAR0 I/O */
		put32(md.cfg + 0x18, 0xfebc0004);	/* BAR2 64-bit MMIO */
		model_rtl8168_init(mock_mac);
	} else {
		put32(md.cfg + 0x00, 0x802910ec);	/* 10ec:8029 RTL8029 */
		put32(md.cfg + 0x08, 0x02000000);
		put32(md.cfg + 0x10, 0x0000c001);	/* BAR0 I/O */
		model_ne2k_init(mock_mac);
	}
	put32(md.cfg + 0x04, 0x02800000 | CMD_IO | CMD_MEM);	/* enabled */
	put32(md.cfg + 0x3c, 0x0000010b);		/* INTA# */
	lvx_loop_add_idle(mock_idle);
	return &md;
}

const uint8_t *
lvx_mock_mac(void)
{
	return mock_mac;
}

/* ---- backend: regions ----------------------------------------------- */

static int
m_region_info(void *dev, unsigned int r, lvx_region_t *ri)
{
	(void)dev;
	ri->size = 0;
	ri->flags = 0;
	if (r == LVX_REGION_CONFIG) {
		ri->size = 256;
		ri->flags = LVX_RF_READ | LVX_RF_WRITE;
	} else if (r == 0) {
		ri->size = md.model == LVX_MOCK_TULIP ? 128 : 256;
		ri->flags = LVX_RF_READ | LVX_RF_WRITE | LVX_RF_IO;
	} else if (r == 2 && md.model == LVX_MOCK_RTL8168) {
		ri->size = model_rtl8168_bar_size();
		ri->flags = LVX_RF_READ | LVX_RF_WRITE;
	} else if (r == 1 && md.model == LVX_MOCK_TULIP) {
		ri->size = 4096;
		ri->flags = LVX_RF_READ | LVX_RF_WRITE |
			    (md.nommap ? 0 : LVX_RF_MMAP);
	}
	return ri->size ? 0 : -1;
}

static int
width_ok(unsigned long off, unsigned int len)
{
	return (len == 1 || len == 2 || len == 4) && off % len == 0;
}

static int
m_region_read(void *dev, unsigned int r, unsigned long off, void *buf,
	      unsigned int len)
{
	uint8_t *b = buf;
	uint32_t v = 0xffffffffu;
	lvx_region_t ri;
	unsigned int i;

	if (m_region_info(dev, r, &ri) < 0 || !width_ok(off, len) ||
	    off + len > ri.size)
		return -1;
	if (r == LVX_REGION_CONFIG) {
		memcpy(buf, md.cfg + off, len);
		return 0;
	}
	if ((r == 0 && !(md.cfg[4] & CMD_IO)) ||
	    (r >= 1 && !(md.cfg[4] & CMD_MEM))) {
		n_undecoded++;
	} else if (r == 2) {
		v = model_rtl8168_mmio_read((uint32_t)off, len);
	} else if (r == 0 && md.model == LVX_MOCK_RTL8168) {
		return -1;			/* the driver uses BAR2 only */
	} else if (r == 0 && md.model == LVX_MOCK_NE2K) {
		v = model_ne2k_io_read(off, len);
	} else if (r == 0) {
		if (len != 4)
			return -1;
		v = model_tulip_io_read(off);
	} else {
		/* BAR1 without mmap: one access to the trapping page */
		if (len == 4)
			v = *(volatile uint32_t *)(md.mmio + off);
		else if (len == 2)
			v = *(volatile uint16_t *)(md.mmio + off);
		else
			v = md.mmio[off];
	}
	for (i = 0; i < len; i++)
		b[i] = v >> (8 * i);
	return 0;
}

static int
m_region_write(void *dev, unsigned int r, unsigned long off, const void *buf,
	       unsigned int len)
{
	const uint8_t *b = buf;
	uint32_t v = 0;
	lvx_region_t ri;
	unsigned int i;

	if (m_region_info(dev, r, &ri) < 0 || !width_ok(off, len) ||
	    off + len > ri.size)
		return -1;
	for (i = 0; i < len; i++)
		v |= (uint32_t)b[i] << (8 * i);
	if (r == LVX_REGION_CONFIG) {
		/* the command register is writable; IDs, BARs (virtualised
		 * by VFIO) and the rest are not */
		for (i = 0; i < len; i++)
			if (off + i == 4 || off + i == 5)
				md.cfg[off + i] = b[i] &
					(off + i == 4 ? 0x07 : 0x04);
		return 0;
	}
	if ((r == 0 && !(md.cfg[4] & CMD_IO)) ||
	    (r >= 1 && !(md.cfg[4] & CMD_MEM))) {
		n_undecoded++;
	} else if (r == 2) {
		model_rtl8168_mmio_write((uint32_t)off, len, v);
	} else if (r == 0 && md.model == LVX_MOCK_RTL8168) {
		return -1;
	} else if (r == 0 && md.model == LVX_MOCK_NE2K) {
		model_ne2k_io_write(off, len, v);
	} else if (r == 0) {
		if (len != 4)
			return -1;
		model_tulip_io_write(off, v);
	} else if (len == 4) {
		*(volatile uint32_t *)(md.mmio + off) = v;
	} else if (len == 2) {
		*(volatile uint16_t *)(md.mmio + off) = (uint16_t)v;
	} else {
		md.mmio[off] = (uint8_t)v;
	}
	return 0;
}

static void *
m_region_map(void *dev, unsigned int r)
{
	(void)dev;
	if (r == 1 && md.model == LVX_MOCK_TULIP && !md.nommap)
		return (void *)md.mmio;
	return NULL;
}

/* ---- backend: interrupts -------------------------------------------- */

static void
m_irq_ready(void *arg)
{
	uint64_t n;

	(void)arg;
	/* consume the count first: a re-delivery while the ISRs run
	 * makes a new count, and the next wait sees it */
	if (read(md.efd, &n, sizeof n) != (ssize_t)sizeof n)
		return;
	lvx_irq_fire(md.env_index);
	/* MSI: the next message is the next rise after what the ISRs left */
	if (md.irq_kind == LVX_IRQ_MSI && md.efd >= 0)
		md.prev_level = level();
}

static int
m_irq_attach(void *dev, int env_index)
{
	const char *e = getenv("LVX_MOCK_IRQ");

	(void)dev;
	if (e != NULL && strcmp(e, "none") == 0)
		return LVX_IRQ_NONE;
	md.efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
	if (md.efd < 0)
		return LVX_IRQ_NONE;
	md.env_index = env_index;
	md.irq_kind = e != NULL && strcmp(e, "msi") == 0 ? LVX_IRQ_MSI
							 : LVX_IRQ_INTX;
	md.masked = 0;
	md.prev_level = 0;
	md.edges = 0;
	lvx_loop_add_fd(md.efd, m_irq_ready, NULL);
	return md.irq_kind;
}

static void
m_irq_unmask(void *dev)
{
	(void)dev;
	if (md.irq_kind != LVX_IRQ_INTX || !md.masked)
		return;
	n_unmask++;
	md.masked = 0;
	if (level()) {
		/* still asserted: VFIO delivers it again at once */
		n_redeliver++;
		md.masked = 1;
		n_raised++;
		signal_irq();
	}
}

static void
m_irq_detach(void *dev)
{
	(void)dev;
	if (md.efd >= 0) {
		lvx_loop_del_fd(md.efd);
		close(md.efd);
		md.efd = -1;
	}
}

const lvx_backend_t lvx_mock_backend = {
	"mock", m_region_info, m_region_read, m_region_write, m_region_map,
	m_irq_attach, m_irq_unmask, m_irq_detach
};

/* ---- DMA: heap memory at fake bus addresses ------------------------- */

static void *
m_dma_alloc(void *ctx, unsigned long size, unsigned long max_bus,
	    unsigned long *bus, unsigned long *got)
{
	void *va = NULL;

	(void)ctx;
	size = (size + 4095) & ~4095UL;
	if (next_iova + size > MOCK_IOVA_END || next_iova + size - 1 > max_bus)
		return NULL;
	if (posix_memalign(&va, 4096, size) != 0)
		return NULL;
	memset(va, 0x5a, size);		/* garbage, as fresh memory is */
	*bus = next_iova;
	*got = size;
	next_iova += size + 4096;	/* a guard gap between chunks */
	if (md.model == LVX_MOCK_TULIP)
		model_tulip_add_arena((uintptr_t)va, (uint32_t)*bus, size);
	else if (md.model == LVX_MOCK_RTL8168)
		model_rtl8168_add_arena((uintptr_t)va, (uint32_t)*bus, size);
	n_chunks++;
	return va;
}

static void
m_dma_free(void *ctx, void *va, unsigned long bus, unsigned long size)
{
	(void)ctx;
	(void)bus;
	(void)size;
	if (md.model == LVX_MOCK_TULIP)
		model_tulip_del_arena((uintptr_t)va);
	else if (md.model == LVX_MOCK_RTL8168)
		model_rtl8168_del_arena((uintptr_t)va);
	n_chunks--;
	free(va);
}

const lvx_dma_be_t lvx_mock_dma = { "mock", m_dma_alloc, m_dma_free, NULL };

unsigned long
lvx_mock_dma_chunks(void)
{
	return n_chunks;
}

/* ---- the far end of the wire ------------------------------------------ */

static uint16_t
csum(const uint8_t *p, size_t n)
{
	uint32_t s = 0;
	size_t i;

	for (i = 0; i + 1 < n; i += 2)
		s += (uint32_t)p[i] << 8 | p[i + 1];
	if (n & 1)
		s += (uint32_t)p[n - 1] << 8;
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	return (uint16_t)~s;
}

static void
reply(uint8_t *f, int n)
{
	if (n < 60) {
		memset(f + n, 0, 60 - n);
		n = 60;
	}
	if (lvx_mock_inject(f, (uint32_t)n) == 0)
		n_replies++;
}

/* A frame the NIC transmitted: answer it if it is ARP or ping for us. */
static int
respond(uint8_t *f, int n)
{
	uint8_t r[1600];
	uint16_t type;
	int ihl;

	if (n < 14)
		return 0;
	type = (uint16_t)(f[12] << 8 | f[13]);
	if (type == 0x0806 && n >= 42 && f[20] == 0 && f[21] == 1 &&
	    memcmp(f + 38, &resp_ip, 4) == 0) {
		memcpy(r, f + 6, 6);			/* to the asker */
		memcpy(r + 6, resp_mac, 6);
		memcpy(r + 12, f + 12, 8);		/* type, htype..plen */
		r[20] = 0;
		r[21] = 2;				/* reply */
		memcpy(r + 22, resp_mac, 6);
		memcpy(r + 28, &resp_ip, 4);
		memcpy(r + 32, f + 22, 10);		/* asker's MAC + IP */
		reply(r, 42);
		return 1;
	}
	if (type == 0x0800 && n >= 34) {
		ihl = (f[14] & 0x0f) * 4;
		if (f[23] != 1 || memcmp(f + 30, &resp_ip, 4) != 0 ||
		    14 + ihl + 8 > n || f[14 + ihl] != 8)
			return 0;
		memcpy(r, f, (size_t)n);
		memcpy(r, f + 6, 6);
		memcpy(r + 6, resp_mac, 6);
		memcpy(r + 26, f + 30, 4);		/* swap IPs: the IP */
		memcpy(r + 30, f + 26, 4);		/* checksum holds   */
		r[14 + ihl] = 0;			/* echo reply */
		r[14 + ihl + 2] = r[14 + ihl + 3] = 0;
		{
			int tot = f[16] << 8 | f[17];
			uint16_t c;

			if (14 + tot > n)
				return 0;
			c = csum(r + 14 + ihl, (size_t)(tot - ihl));
			r[14 + ihl + 2] = c >> 8;
			r[14 + ihl + 3] = c & 0xff;
		}
		reply(r, n);
		return 1;
	}
	return 0;
}

void
lvx_mock_responder(uint32_t ip)
{
	resp_ip = ip;
}

int
lvx_mock_inject(const uint8_t *frame, uint32_t len)
{
	return md.model == LVX_MOCK_TULIP ? model_tulip_inject(frame, len)
	     : md.model == LVX_MOCK_RTL8168 ? model_rtl8168_inject(frame, len)
					  : model_ne2k_inject(frame, len);
}

int
lvx_mock_wire_get(uint8_t *buf, uint32_t max)
{
	int n = md.model == LVX_MOCK_TULIP ? model_tulip_wire_get(buf, max)
	      : md.model == LVX_MOCK_RTL8168 ? model_rtl8168_wire_get(buf, max)
					   : model_ne2k_wire_get(buf, max);

	if (n > 0 && resp_ip != 0 && !respond(buf, n))
		n_wire_drop++;
	return n;
}

void
lvx_mock_stats(unsigned long st[8])
{
	/* (the RTL8168 model's suspicious accesses count as bad bus) */
	st[0] = md.model == LVX_MOCK_TULIP ? model_tulip_bad_bus()
	      : md.model == LVX_MOCK_RTL8168 ? model_rtl8168_bad_bus() +
					      model_rtl8168_suspicious() : 0;
	st[1] = md.model == LVX_MOCK_TULIP ? model_tulip_no_master()
	      : md.model == LVX_MOCK_RTL8168 ? model_rtl8168_no_master() : 0;
	st[2] = n_undecoded;
	st[3] = n_raised;
	st[4] = n_unmask;
	st[5] = n_redeliver;
	st[6] = n_replies;
	st[7] = n_wire_drop;
}
