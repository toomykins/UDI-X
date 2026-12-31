/*
 * env/linux-vfio/lvx_vfio.c -- the real backend: PCI functions bound to
 * vfio-pci, through the VFIO container/group API.  Every VFIO ioctl of
 * the env is in this file.  C99/POSIX + <linux/vfio.h>.
 *
 * Two IOMMU modes (one per process, chosen at lvx_vfio_init):
 *
 *   type1     VFIO_TYPE1v2_IOMMU.  DMA chunks are anonymous memory
 *             pinned and mapped by VFIO_IOMMU_MAP_DMA at an IOVA this
 *             file allocates from the container's usable ranges
 *             (VFIO_IOMMU_TYPE1_INFO_CAP_IOVA_RANGE: the x86 MSI window
 *             and reserved regions are not in them), under the driver's
 *             addressable-bits limit.  The device only ever sees IOVAs.
 *
 *   noiommu   VFIO_NOIOMMU_IOMMU (vfio.enable_unsafe_noiommu_mode=1),
 *             for machines without an IOMMU (the EeePC 901's 945GSE).
 *             The device sees PHYSICAL addresses.  Chunks are hugetlb
 *             pages (memfd MFD_HUGETLB: physically contiguous, never
 *             migrated or swapped), locked, with the physical address
 *             read from /proc/self/pagemap (needs CAP_SYS_ADMIN, which
 *             no-IOMMU VFIO needs anyway: CAP_SYS_RAWIO).  Chunks above
 *             the driver's limit (e.g. 32-bit DMA) are refused.
 *             NO PROTECTION: a wrong address from the driver or device
 *             writes anywhere in RAM.
 *
 * Interrupts: MSI if the function has it (index VFIO_PCI_MSI_IRQ_INDEX,
 * one vector) unless LVX_IRQ=intx, else INTx; each signals an eventfd in
 * the main loop.  VFIO masks INTx when it fires; irq_unmask re-arms it
 * with VFIO_IRQ_SET_ACTION_UNMASK after the ISRs ran.
 *
 * PIO: BARs flagged mmap-able (and without a sparse-mmap capability,
 * i.e. no MSI-X table in them) are mmap'ed whole; everything else
 * (I/O-port BARs, config space) goes through pread/pwrite on the device
 * fd at the region's offset, one naturally aligned 1/2/4-byte access.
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
/* VFIO region offsets are index << 40: a 32-bit off_t (i686) cannot
 * reach them; pread/pwrite/mmap need the 64-bit variants. */
#define _FILE_OFFSET_BITS 64
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/vfio.h>

#include "lvx_glue.h"

typedef char lvx_off_t_is_64[sizeof(off_t) == 8 ? 1 : -1];

#ifndef VFIO_NOIOMMU_IOMMU
#define VFIO_NOIOMMU_IOMMU 8
#endif
#ifndef MFD_HUGETLB
#define MFD_HUGETLB 0x0004U
#endif

#define MAX_GROUPS	8
#define MAX_RANGES	16
#define MAX_CHUNKS	64

struct lvx_vfio_dev {
	char name[32];
	int fd;
	int group;			/* index into groups[] */
	struct vfio_region_info reg[VFIO_PCI_NUM_REGIONS];
	int reg_ok[VFIO_PCI_NUM_REGIONS];
	int sparse[VFIO_PCI_NUM_REGIONS];
	void *map[VFIO_PCI_NUM_REGIONS];
	int efd;
	int irq_index;			/* VFIO_PCI_*_IRQ_INDEX, -1 none */
	int env_index;
};

static int container = -1;
static int noiommu_mode;
static int iommu_set;
static struct { int num; int fd; } groups[MAX_GROUPS];
static int ngroups;
static lvx_vfio_dev_t *devs[MAX_GROUPS];
static int ndevs;
static struct { uint64_t start, end; } ranges[MAX_RANGES];
static int nranges;
static uint64_t iova_next = 0x100000;	/* first IOVA tried: 1 MiB */
static long hugesz;

static struct {
	void *va;
	unsigned long bus, size;
	int memfd;
} chunks[MAX_CHUNKS];

/* ---- container ------------------------------------------------------ */

int
lvx_vfio_init(int noiommu)
{
	long want = noiommu ? VFIO_NOIOMMU_IOMMU : VFIO_TYPE1v2_IOMMU;

	noiommu_mode = noiommu;
	container = open("/dev/vfio/vfio", O_RDWR | O_CLOEXEC);
	if (container < 0) {
		perror("linux-vfio: /dev/vfio/vfio");
		return -1;
	}
	if (ioctl(container, VFIO_GET_API_VERSION) != VFIO_API_VERSION) {
		fprintf(stderr, "linux-vfio: unknown VFIO API version\n");
		return -1;
	}
	if (ioctl(container, VFIO_CHECK_EXTENSION, want) <= 0) {
		fprintf(stderr, "linux-vfio: %s not supported by the kernel%s\n",
			noiommu ? "no-IOMMU VFIO" : "VFIO type1v2 IOMMU",
			noiommu ? " (vfio.enable_unsafe_noiommu_mode=1?)" : "");
		return -1;
	}
	if (noiommu) {
		FILE *f = fopen("/proc/meminfo", "r");
		char line[128];

		while (f != NULL && fgets(line, sizeof line, f) != NULL)
			if (sscanf(line, "Hugepagesize: %ld kB", &hugesz) == 1)
				hugesz *= 1024;
		if (f != NULL)
			fclose(f);
		if (hugesz <= 0) {
			fprintf(stderr, "linux-vfio: no hugepages\n");
			return -1;
		}
		fprintf(stderr, "linux-vfio: NO-IOMMU mode: the device can "
			"write all of RAM; DMA from %ld KiB hugepages\n",
			hugesz / 1024);
	}
	return 0;
}

static int
set_iommu(void)
{
	struct vfio_iommu_type1_info *info;
	struct vfio_info_cap_header *h;
	struct vfio_iommu_type1_info_cap_iova_range *r;
	unsigned int i, off;
	size_t sz = sizeof *info;

	if (ioctl(container, VFIO_SET_IOMMU, noiommu_mode ? VFIO_NOIOMMU_IOMMU
					     : VFIO_TYPE1v2_IOMMU) < 0) {
		perror("linux-vfio: VFIO_SET_IOMMU");
		return -1;
	}
	iommu_set = 1;
	if (noiommu_mode)
		return 0;
	/* usable IOVA ranges (two calls: the first learns the size) */
	for (;;) {
		info = calloc(1, sz);
		if (info == NULL)
			return -1;
		info->argsz = (uint32_t)sz;
		if (ioctl(container, VFIO_IOMMU_GET_INFO, info) < 0) {
			perror("linux-vfio: VFIO_IOMMU_GET_INFO");
			free(info);
			return -1;
		}
		if (info->argsz <= sz)
			break;
		sz = info->argsz;
		free(info);
	}
	if ((info->flags & VFIO_IOMMU_INFO_CAPS) && info->cap_offset) {
		for (off = info->cap_offset; off != 0 && off + sizeof *h <= sz;
		     off = h->next) {
			h = (void *)((char *)info + off);
			if (h->id != VFIO_IOMMU_TYPE1_INFO_CAP_IOVA_RANGE)
				continue;
			r = (void *)h;
			for (i = 0; i < r->nr_iovas && nranges < MAX_RANGES;
			     i++) {
				ranges[nranges].start = r->iova_ranges[i].start;
				ranges[nranges].end = r->iova_ranges[i].end;
				nranges++;
			}
		}
	}
	if (nranges == 0) {
		/* old kernel: assume everything below the x86 MSI window */
		ranges[0].start = 0;
		ranges[0].end = 0xfedfffffULL;
		nranges = 1;
	}
	free(info);
	return 0;
}

static int
open_group(const char *name)
{
	char path[256], link[256], *p;
	struct vfio_group_status st = { .argsz = sizeof st };
	ssize_t n;
	int num, fd, i;

	snprintf(path, sizeof path, "/sys/bus/pci/devices/%s/iommu_group",
		 name);
	n = readlink(path, link, sizeof link - 1);
	if (n < 0) {
		fprintf(stderr, "linux-vfio: %s: no IOMMU group (bound to "
			"vfio-pci?)\n", name);
		return -1;
	}
	link[n] = 0;
	p = strrchr(link, '/');
	num = atoi(p != NULL ? p + 1 : link);
	for (i = 0; i < ngroups; i++)
		if (groups[i].num == num)
			return i;
	if (ngroups == MAX_GROUPS)
		return -1;
	snprintf(path, sizeof path, noiommu_mode ? "/dev/vfio/noiommu-%d"
		 : "/dev/vfio/%d", num);
	fd = open(path, O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		fprintf(stderr, "linux-vfio: %s: %s\n", path, strerror(errno));
		return -1;
	}
	if (ioctl(fd, VFIO_GROUP_GET_STATUS, &st) < 0 ||
	    !(st.flags & VFIO_GROUP_FLAGS_VIABLE)) {
		fprintf(stderr, "linux-vfio: group %d not viable: bind every "
			"function in it to vfio-pci\n", num);
		close(fd);
		return -1;
	}
	if (ioctl(fd, VFIO_GROUP_SET_CONTAINER, &container) < 0) {
		perror("linux-vfio: VFIO_GROUP_SET_CONTAINER");
		close(fd);
		return -1;
	}
	if (!iommu_set && set_iommu() < 0) {
		close(fd);
		return -1;
	}
	groups[ngroups].num = num;
	groups[ngroups].fd = fd;
	return ngroups++;
}

static int
has_sparse_cap(int fd, unsigned int idx, struct vfio_region_info *ri)
{
	struct vfio_region_info *big;
	struct vfio_info_cap_header *h;
	unsigned int off;
	int found = 0;

	if (!(ri->flags & VFIO_REGION_INFO_FLAG_CAPS) || ri->argsz <= sizeof *ri)
		return 0;
	big = calloc(1, ri->argsz);
	if (big == NULL)
		return 1;
	big->argsz = ri->argsz;
	big->index = idx;
	if (ioctl(fd, VFIO_DEVICE_GET_REGION_INFO, big) == 0)
		for (off = big->cap_offset; off != 0 &&
		     off + sizeof *h <= big->argsz; off = h->next) {
			h = (void *)((char *)big + off);
			if (h->id == VFIO_REGION_INFO_CAP_SPARSE_MMAP)
				found = 1;
		}
	free(big);
	return found;
}

lvx_vfio_dev_t *
lvx_vfio_open(const char *name, unsigned int *bdf)
{
	struct vfio_device_info di = { .argsz = sizeof di };
	unsigned int dom, bus, dev, fn, i;
	lvx_vfio_dev_t *d;
	int g, fd;

	if (sscanf(name, "%x:%x:%x.%x", &dom, &bus, &dev, &fn) != 4 ||
	    bus > 255 || dev > 31 || fn > 7) {
		fprintf(stderr, "linux-vfio: %s: want DDDD:BB:DD.F\n", name);
		return NULL;
	}
	if (ndevs == MAX_GROUPS || (g = open_group(name)) < 0)
		return NULL;
	fd = ioctl(groups[g].fd, VFIO_GROUP_GET_DEVICE_FD, name);
	if (fd < 0) {
		fprintf(stderr, "linux-vfio: %s: VFIO_GROUP_GET_DEVICE_FD: "
			"%s\n", name, strerror(errno));
		return NULL;
	}
	if (ioctl(fd, VFIO_DEVICE_GET_INFO, &di) < 0 ||
	    !(di.flags & VFIO_DEVICE_FLAGS_PCI)) {
		fprintf(stderr, "linux-vfio: %s: not a vfio-pci device\n",
			name);
		close(fd);
		return NULL;
	}
	d = calloc(1, sizeof *d);
	if (d == NULL) {
		close(fd);
		return NULL;
	}
	snprintf(d->name, sizeof d->name, "%s", name);
	d->fd = fd;
	d->group = g;
	d->efd = -1;
	d->irq_index = -1;
	for (i = 0; i < VFIO_PCI_NUM_REGIONS && i < di.num_regions; i++) {
		d->reg[i].argsz = sizeof d->reg[i];
		d->reg[i].index = i;
		if (ioctl(fd, VFIO_DEVICE_GET_REGION_INFO, &d->reg[i]) == 0 &&
		    d->reg[i].size != 0) {
			d->reg_ok[i] = 1;
			d->sparse[i] = has_sparse_cap(fd, i, &d->reg[i]);
		}
	}
	if (!d->reg_ok[VFIO_PCI_CONFIG_REGION_INDEX]) {
		fprintf(stderr, "linux-vfio: %s: no config region\n", name);
		close(fd);
		free(d);
		return NULL;
	}
	/* a clean device: FLR or whatever reset vfio-pci has for it */
	if (di.flags & VFIO_DEVICE_FLAGS_RESET)
		(void)ioctl(fd, VFIO_DEVICE_RESET);
	*bdf = bus << 8 | dev << 3 | fn;
	devs[ndevs++] = d;
	return d;
}

/* ---- regions -------------------------------------------------------- */

static int
v_region_info(void *dev, unsigned int r, lvx_region_t *ri)
{
	lvx_vfio_dev_t *d = dev;
	struct vfio_region_info *v;

	ri->size = 0;
	ri->flags = 0;
	if (r >= VFIO_PCI_NUM_REGIONS || !d->reg_ok[r])
		return -1;
	v = &d->reg[r];
	if (v->size > ULONG_MAX)
		return -1;
	ri->size = (unsigned long)v->size;
	if (v->flags & VFIO_REGION_INFO_FLAG_READ)
		ri->flags |= LVX_RF_READ;
	if (v->flags & VFIO_REGION_INFO_FLAG_WRITE)
		ri->flags |= LVX_RF_WRITE;
	if ((v->flags & VFIO_REGION_INFO_FLAG_MMAP) && !d->sparse[r])
		ri->flags |= LVX_RF_MMAP;
	/* vfio-pci never offers mmap of an I/O-port BAR; that, and the
	 * BAR's own space bit, tell the two apart */
	if (r <= VFIO_PCI_BAR5_REGION_INDEX) {
		uint32_t bar = 0;

		if (pread(d->fd, &bar, 4, (off_t)d->reg[VFIO_PCI_CONFIG_REGION_INDEX]
			  .offset + 0x10 + 4 * r) == 4 && (bar & 1))
			ri->flags |= LVX_RF_IO;
	}
	return 0;
}

static int
v_rw(lvx_vfio_dev_t *d, unsigned int r, unsigned long off, void *buf,
     unsigned int len, int wr)
{
	ssize_t n;

	if (r >= VFIO_PCI_NUM_REGIONS || !d->reg_ok[r] ||
	    (len != 1 && len != 2 && len != 4) || off % len != 0 ||
	    off + len > d->reg[r].size)
		return -1;
	if (wr)
		n = pwrite(d->fd, buf, len, (off_t)(d->reg[r].offset + off));
	else
		n = pread(d->fd, buf, len, (off_t)(d->reg[r].offset + off));
	return n == (ssize_t)len ? 0 : -1;
}

static int
v_region_read(void *dev, unsigned int r, unsigned long off, void *buf,
	      unsigned int len)
{
	return v_rw(dev, r, off, buf, len, 0);
}

static int
v_region_write(void *dev, unsigned int r, unsigned long off, const void *buf,
	       unsigned int len)
{
	return v_rw(dev, r, off, (void *)buf, len, 1);
}

static void *
v_region_map(void *dev, unsigned int r)
{
	lvx_vfio_dev_t *d = dev;
	void *p;

	if (r > VFIO_PCI_BAR5_REGION_INDEX || !d->reg_ok[r] || d->sparse[r] ||
	    !(d->reg[r].flags & VFIO_REGION_INFO_FLAG_MMAP))
		return NULL;
	if (d->map[r] != NULL)
		return d->map[r];
	p = mmap(NULL, d->reg[r].size, PROT_READ | PROT_WRITE, MAP_SHARED,
		 d->fd, (off_t)d->reg[r].offset);
	if (p == MAP_FAILED) {
		fprintf(stderr, "linux-vfio: %s BAR%u mmap: %s\n", d->name, r,
			strerror(errno));
		return NULL;
	}
	d->map[r] = p;
	return p;
}

/* ---- interrupts ----------------------------------------------------- */

static void
v_irq_ready(void *arg)
{
	lvx_vfio_dev_t *d = arg;
	uint64_t n;

	/* consume the count before the ISRs: one that arrives while they
	 * run is a new count the next epoll_wait sees */
	if (read(d->efd, &n, sizeof n) != (ssize_t)sizeof n)
		return;
	lvx_irq_fire(d->env_index);
}

static int
set_irqs(lvx_vfio_dev_t *d, unsigned int index, uint32_t flags, int efd)
{
	char buf[sizeof(struct vfio_irq_set) + sizeof(int32_t)];
	struct vfio_irq_set *s = (void *)buf;

	memset(buf, 0, sizeof buf);
	s->argsz = sizeof(struct vfio_irq_set);
	s->flags = flags;
	s->index = index;
	s->start = 0;
	s->count = 0;
	if (flags & VFIO_IRQ_SET_DATA_EVENTFD) {
		s->argsz = sizeof buf;
		s->count = 1;
		memcpy(s->data, &efd, sizeof(int32_t));
	} else if (!(flags & VFIO_IRQ_SET_ACTION_TRIGGER)) {
		s->count = 1;		/* unmask vector 0 */
	}
	return ioctl(d->fd, VFIO_DEVICE_SET_IRQS, s);
}

static int
irq_count(lvx_vfio_dev_t *d, unsigned int index)
{
	struct vfio_irq_info ii = { .argsz = sizeof ii, .index = index };

	if (ioctl(d->fd, VFIO_DEVICE_GET_IRQ_INFO, &ii) < 0)
		return 0;
	return (int)ii.count;
}

static int
v_irq_attach(void *dev, int env_index)
{
	lvx_vfio_dev_t *d = dev;
	const char *want = getenv("LVX_IRQ");
	unsigned int order[2];
	int i, n = 0;

	if (want != NULL && strcmp(want, "none") == 0)
		return LVX_IRQ_NONE;
	if (want == NULL || strcmp(want, "intx") != 0)
		order[n++] = VFIO_PCI_MSI_IRQ_INDEX;
	if (want == NULL || strcmp(want, "msi") != 0)
		order[n++] = VFIO_PCI_INTX_IRQ_INDEX;
	d->efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
	if (d->efd < 0)
		return LVX_IRQ_NONE;
	d->env_index = env_index;
	/* in the loop before the trigger is armed: nothing is missed */
	if (lvx_loop_add_fd(d->efd, v_irq_ready, d) < 0)
		goto none;
	for (i = 0; i < n; i++) {
		if (irq_count(d, order[i]) < 1)
			continue;
		if (set_irqs(d, order[i], VFIO_IRQ_SET_DATA_EVENTFD |
			     VFIO_IRQ_SET_ACTION_TRIGGER, d->efd) == 0) {
			d->irq_index = (int)order[i];
			return order[i] == VFIO_PCI_MSI_IRQ_INDEX ?
				LVX_IRQ_MSI : LVX_IRQ_INTX;
		}
		fprintf(stderr, "linux-vfio: %s: %s: %s\n", d->name,
			order[i] == VFIO_PCI_MSI_IRQ_INDEX ? "MSI" : "INTx",
			strerror(errno));
	}
	lvx_loop_del_fd(d->efd);
none:
	close(d->efd);
	d->efd = -1;
	return LVX_IRQ_NONE;
}

static void
v_irq_unmask(void *dev)
{
	lvx_vfio_dev_t *d = dev;

	if (d->irq_index == VFIO_PCI_INTX_IRQ_INDEX)
		(void)set_irqs(d, VFIO_PCI_INTX_IRQ_INDEX,
			       VFIO_IRQ_SET_DATA_NONE |
			       VFIO_IRQ_SET_ACTION_UNMASK, -1);
}

static void
v_irq_detach(void *dev)
{
	lvx_vfio_dev_t *d = dev;

	if (d->irq_index >= 0)
		(void)set_irqs(d, (unsigned int)d->irq_index,
			       VFIO_IRQ_SET_DATA_NONE |
			       VFIO_IRQ_SET_ACTION_TRIGGER, -1);
	d->irq_index = -1;
	if (d->efd >= 0) {
		lvx_loop_del_fd(d->efd);
		close(d->efd);
		d->efd = -1;
	}
}

const lvx_backend_t lvx_vfio_backend = {
	"vfio", v_region_info, v_region_read, v_region_write, v_region_map,
	v_irq_attach, v_irq_unmask, v_irq_detach
};

/* ---- DMA -------------------------------------------------------------- */

static int
chunk_slot(void)
{
	int i;

	for (i = 0; i < MAX_CHUNKS; i++)
		if (chunks[i].va == NULL)
			return i;
	return -1;
}

/* An IOVA for size bytes in a usable range, wholly <= max_bus. */
static int
iova_alloc(unsigned long size, unsigned long max_bus, uint64_t *out)
{
	uint64_t a;
	int i;

	for (i = 0; i < nranges; i++) {
		a = iova_next > ranges[i].start ? iova_next : ranges[i].start;
		a = (a + 0xfffffULL) & ~0xfffffULL;	/* 1 MiB granules */
		if (a + size - 1 <= ranges[i].end && a + size - 1 <= max_bus &&
		    a + size > a) {
			*out = a;
			/* a 1 MiB hole after each chunk: an overrun faults
			 * in the IOMMU instead of hitting the next chunk */
			iova_next = a + size + 0x100000;
			return 0;
		}
	}
	return -1;
}

static void *
dma_alloc_type1(unsigned long size, unsigned long max_bus,
		unsigned long *bus, unsigned long *got)
{
	struct vfio_iommu_type1_dma_map m = { .argsz = sizeof m };
	uint64_t iova;
	void *va;
	int s = chunk_slot();

	size = (size + 4095) & ~4095UL;
	if (s < 0 || iova_alloc(size, max_bus, &iova) < 0)
		return NULL;
	va = mmap(NULL, size, PROT_READ | PROT_WRITE,
		  MAP_PRIVATE | MAP_ANONYMOUS | MAP_POPULATE, -1, 0);
	if (va == MAP_FAILED)
		return NULL;
	m.flags = VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE;
	m.vaddr = (uintptr_t)va;
	m.iova = iova;
	m.size = size;
	if (ioctl(container, VFIO_IOMMU_MAP_DMA, &m) < 0) {
		perror("linux-vfio: VFIO_IOMMU_MAP_DMA");
		munmap(va, size);
		return NULL;
	}
	chunks[s].va = va;
	chunks[s].bus = (unsigned long)iova;
	chunks[s].size = size;
	chunks[s].memfd = -1;
	*bus = (unsigned long)iova;
	*got = size;
	return va;
}

/* Physical address of the page at va (must be resident), 0 on failure. */
static uint64_t
virt_to_phys(void *va)
{
	uint64_t e, pfn;
	long pg = sysconf(_SC_PAGESIZE);
	int fd = open("/proc/self/pagemap", O_RDONLY | O_CLOEXEC);
	ssize_t n;

	if (fd < 0)
		return 0;
	n = pread(fd, &e, sizeof e, (off_t)((uintptr_t)va / pg * sizeof e));
	close(fd);
	if (n != (ssize_t)sizeof e || !(e & (1ULL << 63)))
		return 0;
	pfn = e & ((1ULL << 55) - 1);
	if (pfn == 0)		/* hidden: no CAP_SYS_ADMIN */
		return 0;
	return pfn * (uint64_t)pg + (uintptr_t)va % pg;
}

static void *
dma_alloc_noiommu(unsigned long size, unsigned long max_bus,
		  unsigned long *bus, unsigned long *got)
{
	uint64_t pa;
	void *va;
	int fd, s = chunk_slot();

	if (s < 0 || size > (unsigned long)hugesz) {
		if (s >= 0)
			fprintf(stderr, "linux-vfio: DMA chunk of %lu bytes "
				"> one hugepage\n", size);
		return NULL;
	}
	size = (unsigned long)hugesz;
	fd = memfd_create("lvx-dma", MFD_HUGETLB | MFD_CLOEXEC);
	if (fd < 0 || ftruncate(fd, (off_t)size) < 0) {
		fprintf(stderr, "linux-vfio: hugepage: %s (vm.nr_hugepages?)\n",
			strerror(errno));
		if (fd >= 0)
			close(fd);
		return NULL;
	}
	va = mmap(NULL, size, PROT_READ | PROT_WRITE,
		  MAP_SHARED | MAP_POPULATE | MAP_LOCKED, fd, 0);
	if (va == MAP_FAILED) {
		fprintf(stderr, "linux-vfio: hugepage mmap: %s\n",
			strerror(errno));
		close(fd);
		return NULL;
	}
	pa = virt_to_phys(va);
	if (pa == 0 || pa + size - 1 > max_bus || pa + size - 1 > ULONG_MAX) {
		fprintf(stderr, "linux-vfio: hugepage at PA 0x%llx unusable "
			"(limit 0x%lx%s)\n", (unsigned long long)pa, max_bus,
			pa == 0 ? ", no CAP_SYS_ADMIN for pagemap" : "");
		munmap(va, size);
		close(fd);
		return NULL;
	}
	chunks[s].va = va;
	chunks[s].bus = (unsigned long)pa;
	chunks[s].size = size;
	chunks[s].memfd = fd;	/* the page stays allocated while held */
	*bus = (unsigned long)pa;
	*got = size;
	return va;
}

static void *
v_dma_alloc(void *ctx, unsigned long size, unsigned long max_bus,
	    unsigned long *bus, unsigned long *got)
{
	(void)ctx;
	if (container < 0 || !iommu_set)
		return NULL;
	return noiommu_mode ? dma_alloc_noiommu(size, max_bus, bus, got)
			    : dma_alloc_type1(size, max_bus, bus, got);
}

static void
v_dma_free(void *ctx, void *va, unsigned long bus, unsigned long size)
{
	struct vfio_iommu_type1_dma_unmap u = { .argsz = sizeof u };
	int i;

	(void)ctx;
	for (i = 0; i < MAX_CHUNKS; i++)
		if (chunks[i].va == va)
			break;
	if (i == MAX_CHUNKS)
		return;
	if (!noiommu_mode) {
		u.iova = bus;
		u.size = size;
		if (ioctl(container, VFIO_IOMMU_UNMAP_DMA, &u) < 0)
			perror("linux-vfio: VFIO_IOMMU_UNMAP_DMA");
	}
	munmap(va, chunks[i].size);
	if (chunks[i].memfd >= 0)
		close(chunks[i].memfd);
	chunks[i].va = NULL;
}

const lvx_dma_be_t lvx_vfio_dma = { "vfio", v_dma_alloc, v_dma_free, NULL };

/*
 * Shut down: stop every device first (bus master off via the env, then
 * IRQs off and a device reset), and only then give back DMA memory.  In
 * no-IOMMU mode this order is the only protection the memory has.
 */
void
lvx_vfio_close_all(void)
{
	int i;
	unsigned int r;

	lvx_env_quiesce();
	for (i = 0; i < ndevs; i++) {
		lvx_vfio_dev_t *d = devs[i];

		v_irq_detach(d);
		(void)ioctl(d->fd, VFIO_DEVICE_RESET);
		for (r = 0; r < VFIO_PCI_NUM_REGIONS; r++)
			if (d->map[r] != NULL)
				munmap(d->map[r], d->reg[r].size);
		close(d->fd);
		free(d);
		devs[i] = NULL;
	}
	ndevs = 0;
	for (i = 0; i < MAX_CHUNKS; i++)
		if (chunks[i].va != NULL)
			v_dma_free(NULL, chunks[i].va, chunks[i].bus,
				   chunks[i].size);
	for (i = 0; i < ngroups; i++)
		close(groups[i].fd);
	ngroups = 0;
	if (container >= 0)
		close(container);
	container = -1;
	iommu_set = 0;
}
