/*
 * env/linux-vfio/lvx_pio.c -- contract group (d): the device table and
 * the PIO access back-end under env/common's trans-list interpreter.
 *
 * A register set maps to a backend region (VFIO numbering):
 *   UDI_PCI_BAR_0..5      BAR n.  MMIO BARs the backend can mmap are
 *                         accessed with volatile loads and stores in the
 *                         mapping; I/O-port BARs and BARs that cannot be
 *                         mapped go through region_read/region_write
 *                         (VFIO: pread/pwrite on the device fd).
 *   UDI_PCI_CONFIG_SPACE  region 7, read/write only (VFIO virtualises
 *                         parts of it, e.g. the BARs).
 * Mapping a BAR turns on its decode and PCI bus mastering: UDI gives the
 * driver no way to do that, and a bus-master device needs it for DMA.
 *
 * Every access is bounds-checked against the pio handle's length: that is
 * the sandbox edge between the driver and the rest of the device.  An
 * access outside it reads all ones and writes nothing, and is logged once
 * per handle.
 *
 * C90, freestanding.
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
#include <udi_env.h>
#include "lvx_core.h"

lvx_dev_t lvx_devs[LVX_MAX_DEVS];
int lvx_ndevs;

int
lvx_dev_add(const lvx_backend_t *be, void *dev, unsigned int bdf)
{
	lvx_dev_t *d;

	if (lvx_ndevs >= LVX_MAX_DEVS)
		return -1;
	d = &lvx_devs[lvx_ndevs];
	udi_memset(d, 0, sizeof *d);
	d->be = be;
	d->bdev = dev;
	d->bdf = bdf;
	return lvx_ndevs++;
}

/*
 * Ordering.  x86 MMIO is uncached and strongly ordered against other
 * stores, so a compiler barrier around each access keeps the driver's
 * descriptor writes (plain stores to DMA memory) ahead of the doorbell,
 * as Linux writel() does.  Other hosts need real fences (OSDEP_CONTRACT
 * (d)); this env builds for x86 only, and says so.
 */
#if defined(__i386__) || defined(__x86_64__)
#define MMIO_BARRIER()	__asm__ __volatile__("" : : : "memory")
#else
#error "linux-vfio: MMIO fences for this architecture are not written"
#endif

void
lvx_pio_fence(void)
{
	__sync_synchronize();
}

void
lvx_udelay(udi_ubit32_t usec)
{
	lvx_host_udelay(usec);
}

/* ---- configuration space -------------------------------------------- */

udi_ubit32_t
lvx_cfg_read(int dev, unsigned int off, unsigned int width)
{
	lvx_dev_t *d = &lvx_devs[dev];
	udi_ubit8_t b[4];
	udi_ubit32_t v = 0;
	unsigned int i;

	if (d->be->region_read(d->bdev, LVX_REGION_CONFIG, off, b, width) < 0)
		return width == 4 ? 0xffffffffUL : (1UL << (8 * width)) - 1;
	for (i = 0; i < width; i++)
		v |= (udi_ubit32_t)b[i] << (8 * i);
	return v;
}

void
lvx_cfg_write(int dev, unsigned int off, unsigned int width, udi_ubit32_t val)
{
	lvx_dev_t *d = &lvx_devs[dev];
	udi_ubit8_t b[4];
	unsigned int i;

	for (i = 0; i < width; i++)
		b[i] = (udi_ubit8_t)(val >> (8 * i));
	(void)d->be->region_write(d->bdev, LVX_REGION_CONFIG, off, b, width);
}

void
lvx_cmd_enable(int dev, unsigned int bits)
{
	udi_ubit32_t cmd = lvx_cfg_read(dev, 0x04, 2);

	if ((cmd & bits) != bits)
		lvx_cfg_write(dev, 0x04, 2, cmd | bits);
}

/* ---- the access back-end ---------------------------------------------- */

static int
in_bounds(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_size_t size)
{
	if (pio->pio_osinfo.dev >= 0 && off + size >= off &&
	    off + size <= pio->length)
		return 1;
	if (!pio->pio_osinfo.oob_warned) {
		pio->pio_osinfo.oob_warned = 1;
		lvx_printf("linux-vfio: PIO outside the mapping: regset %u "
			   "offset 0x%x size %u (mapping length 0x%x)\n",
			   (udi_ubit32_t)pio->regset_idx, off,
			   (udi_ubit32_t)size, (udi_ubit32_t)pio->length);
	}
	return 0;
}

static void
mmio_access(volatile unsigned char *p, unsigned char *buf, unsigned int n,
	    int wr)
{
	MMIO_BARRIER();
	switch (n) {
	case 4:
		if (wr)
			*(volatile udi_ubit32_t *)p =
				(udi_ubit32_t)buf[0] | (udi_ubit32_t)buf[1] << 8 |
				(udi_ubit32_t)buf[2] << 16 |
				(udi_ubit32_t)buf[3] << 24;
		else {
			udi_ubit32_t v = *(volatile udi_ubit32_t *)p;

			buf[0] = (unsigned char)v;
			buf[1] = (unsigned char)(v >> 8);
			buf[2] = (unsigned char)(v >> 16);
			buf[3] = (unsigned char)(v >> 24);
		}
		break;
	case 2:
		if (wr)
			*(volatile udi_ubit16_t *)p = (udi_ubit16_t)
				(buf[0] | buf[1] << 8);
		else {
			udi_ubit16_t v = *(volatile udi_ubit16_t *)p;

			buf[0] = (unsigned char)v;
			buf[1] = (unsigned char)(v >> 8);
		}
		break;
	default:
		if (wr)
			*p = buf[0];
		else
			buf[0] = *p;
		break;
	}
	MMIO_BARRIER();
}

/* Move `size' bytes between buf and the device, as naturally aligned
 * accesses of at most 4 bytes (8/16/32-byte PIO is not atomic on PCI). */
static void
xfer(_udi_pio_handle_t *pio, udi_ubit32_t off, unsigned char *buf,
     udi_size_t size, int wr)
{
	lvx_pio_t *o = &pio->pio_osinfo;
	lvx_dev_t *d;
	udi_size_t done;
	unsigned long abs;
	unsigned int n;
	int rc;

	if (!in_bounds(pio, off, size)) {
		if (!wr)
			udi_memset(buf, 0xff, size);
		return;
	}
	d = &lvx_devs[o->dev];
	for (done = 0; done < size; done += n) {
		n = size - done > 4 ? 4 : (unsigned int)(size - done);
		abs = o->base + off + done;
		while (n > 1 && abs % n != 0)
			n >>= 1;
		if (o->va != NULL) {
			mmio_access(o->va + off + done, buf + done, n, wr);
			continue;
		}
		rc = wr ? d->be->region_write(d->bdev, o->region, abs,
					      buf + done, n)
			: d->be->region_read(d->bdev, o->region, abs,
					     buf + done, n);
		if (rc < 0 && !wr)
			udi_memset(buf + done, 0xff, n);
	}
}

static void
swap_bytes(unsigned char *b, udi_size_t n)
{
	udi_size_t i;
	unsigned char t;

	for (i = 0; i < n / 2; i++) {
		t = b[i];
		b[i] = b[n - 1 - i];
		b[n - 1 - i] = t;
	}
}

static void
pio_read(udi_ubit32_t off, void *data, udi_size_t size,
	 _udi_pio_handle_t *pio, int whole_word)
{
	unsigned char tmp[32];

	_OSDEP_ASSERT(size <= sizeof tmp);
	xfer(pio, off, tmp, size, 0);
	if (pio->flags & _UDI_PIO_DO_SWAP)
		swap_bytes(tmp, size);
	/* std ops: zero-extend into the whole register word (LE host) */
	if (whole_word && size < sizeof (_OSDEP_PIO_LONGEST_UTYPE))
		*(_OSDEP_PIO_LONGEST_UTYPE *)data = 0;
	udi_memcpy(data, tmp, size);
}

static void
std_read(udi_ubit32_t off, void *data, udi_size_t size, _udi_pio_handle_t *p)
{
	pio_read(off, data, size, p, 1);
}

static void
dir_read(udi_ubit32_t off, void *data, udi_size_t size, _udi_pio_handle_t *p)
{
	pio_read(off, data, size, p, 0);
}

/* Writes take the low `size' bytes of the value (std: the register word,
 * which on a little-endian host starts with them; dir: exact bytes). */
static void
any_write(udi_ubit32_t off, void *value, udi_size_t size,
	  _udi_pio_handle_t *pio)
{
	unsigned char tmp[32];

	_OSDEP_ASSERT(size <= sizeof tmp);
	udi_memcpy(tmp, value, size);
	if (pio->flags & _UDI_PIO_DO_SWAP)
		swap_bytes(tmp, size);
	xfer(pio, off, tmp, size, 1);
}

#define R6(f)	{ f, f, f, f, f, f }
static _udi_pops_t lvx_pops = {
	{ R6(std_read), R6(any_write) },
	{ R6(dir_read), R6(any_write) }
};

/* ---- mapping ----------------------------------------------------------- */

/* The PCI function a node drives: from the pci_unit_address attribute the
 * bridge mapper put on it at enumeration.  No blocking attribute read. */
static int
node_dev(_udi_dev_node_t *node)
{
	udi_queue_t *el, *tmp;
	_udi_node_attr_entry_t *a;
	udi_ubit32_t bdf;
	int i;

	if (node->node_osinfo.dev >= 0)
		return node->node_osinfo.dev;
	UDI_QUEUE_FOREACH(&node->attribute_list, el, tmp) {
		a = (_udi_node_attr_entry_t *)el;
		if (udi_strcmp(a->name, "pci_unit_address") != 0 ||
		    a->attr_type != UDI_ATTR_UBIT32 || a->value_size < 4)
			continue;
		bdf = UDI_ATTR32_GET((udi_ubit8_t *)a->value);
		for (i = 0; i < lvx_ndevs; i++)
			if (lvx_devs[i].bdf == bdf)
				return node->node_osinfo.dev = i;
	}
	return -1;
}

void
lvx_get_pio_mapping(void *handle, _udi_dev_node_t *node)
{
	_udi_pio_handle_t *pio = handle;
	lvx_pio_t *o = &pio->pio_osinfo;
	lvx_region_t ri;
	lvx_dev_t *d;
	unsigned long size;

	pio->pio_ops = &lvx_pops;
	pio->address_type = _UDI_PIO_INVAL_SPACE;
	o->va = NULL;
	o->oob_warned = 0;
	o->base = pio->offset;
	o->dev = node_dev(node);
	if (o->dev < 0) {
		lvx_printf("linux-vfio: udi_pio_map on a node with no PCI "
			   "function: every access will fail\n");
		pio->length = 0;
		return;
	}
	d = &lvx_devs[o->dev];
	if (pio->regset_idx == UDI_PCI_CONFIG_SPACE) {
		o->region = LVX_REGION_CONFIG;
		pio->address_type = _UDI_PIO_CFG_SPACE;
	} else if (pio->regset_idx < 6) {
		o->region = pio->regset_idx;
	} else {
		lvx_printf("linux-vfio: no register set %u\n",
			   (udi_ubit32_t)pio->regset_idx);
		pio->length = 0;
		return;
	}
	if (d->be->region_info(d->bdev, o->region, &ri) < 0 || ri.size == 0) {
		lvx_printf("linux-vfio: register set %u is absent\n",
			   (udi_ubit32_t)pio->regset_idx);
		pio->length = 0;
		return;
	}
	size = ri.size;
	if (pio->offset >= size) {
		pio->length = 0;
	} else if (pio->length > size - pio->offset) {
		lvx_printf("linux-vfio: register set %u: mapping clipped to "
			   "the region (0x%x bytes)\n",
			   (udi_ubit32_t)pio->regset_idx, (udi_ubit32_t)size);
		pio->length = size - pio->offset;
	}
	if (o->region == LVX_REGION_CONFIG)
		return;
	if (ri.flags & LVX_RF_IO) {
		pio->address_type = _UDI_PIO_IO_SPACE;
		lvx_cmd_enable(o->dev, LVX_CMD_IO | LVX_CMD_MASTER);
		return;
	}
	pio->address_type = _UDI_PIO_MEM_SPACE;
	lvx_cmd_enable(o->dev, LVX_CMD_MEM | LVX_CMD_MASTER);
	if ((ri.flags & LVX_RF_MMAP) && !d->bar_tried[o->region]) {
		d->bar_tried[o->region] = 1;
		d->bar_va[o->region] = d->be->region_map(d->bdev, o->region);
		d->bar_size[o->region] = size;
	}
	if (d->bar_va[o->region] != NULL)
		o->va = d->bar_va[o->region] + pio->offset;
}

/* BAR mappings are per device and live until the process ends. */
void
lvx_release_pio_mapping(void *handle)
{
	(void)handle;
}

void
lvx_env_quiesce(void)
{
	int i;
	udi_ubit32_t cmd;

	for (i = 0; i < lvx_ndevs; i++) {
		cmd = lvx_cfg_read(i, 0x04, 2);
		if (cmd != 0xffff && (cmd & LVX_CMD_MASTER))
			lvx_cfg_write(i, 0x04, 2, cmd & ~LVX_CMD_MASTER);
	}
}
