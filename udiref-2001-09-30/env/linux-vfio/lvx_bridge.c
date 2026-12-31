/*
 * env/linux-vfio/lvx_bridge.c -- contract groups (f) and (g): what the
 * common bus-bridge mapper (mapper/common/bridge) asks of the OS.
 *
 * (g) The process's bus is exactly the PCI functions it was given
 *     (lvx_dev_add, one per vfio-pci device): enumeration returns them in
 *     order, identity read from their configuration space, unit address
 *     from the BDF.  Nothing else on the host is visible.
 *
 * (f) An ISR attachment asks the backend to route the function's
 *     interrupt (VFIO: an eventfd, MSI if the function has it, else
 *     INTx) to the main loop, which calls lvx_irq_fire().  That runs the
 *     bridge mapper's ISR (the driver's preprocessing trans list, which
 *     clears the device's interrupt status), then re-arms an INTx line.
 *     Without an interrupt the ISR is polled every millisecond.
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
#include "udi_bridgeP.h"
#include "lvx_core.h"

/* ---- (g) enumeration ------------------------------------------------- */

static int enum_next;

udi_boolean_t
lvx_enumerate_pci(bridge_mapper_child_data_t *cd, udi_enumerate_cb_t *cb,
		  udi_ubit8_t level)
{
	int i;
	udi_ubit32_t class_rev, sub;

	(void)cb;
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		enum_next = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	default:		/* DIRECTED, NEW: nothing appears later */
		return FALSE;
	}
	if (enum_next >= lvx_ndevs)
		return FALSE;
	i = enum_next++;
	class_rev = lvx_cfg_read(i, 0x08, 4);
	sub = lvx_cfg_read(i, 0x2c, 4);
	cd->pci_vendor_id = lvx_cfg_read(i, 0x00, 2);
	cd->pci_device_id = lvx_cfg_read(i, 0x02, 2);
	cd->pci_revision_id = class_rev & 0xff;
	cd->pci_prog_if = (class_rev >> 8) & 0xff;
	cd->pci_sub_class = (class_rev >> 16) & 0xff;
	cd->pci_base_class = (class_rev >> 24) & 0xff;
	cd->pci_subsystem_vendor_id = sub & 0xffff;
	cd->pci_subsystem_id = sub >> 16;
	cd->pci_unit_address = lvx_devs[i].bdf;
	cd->pci_slot = 0xFFFFFFFFUL;	/* unknown: optional attribute */
	cd->osinfo.dev = i;
	return TRUE;
}

/* ---- (f) interrupts --------------------------------------------------- */

#define LVX_NISR	16

typedef struct {
	int used;
	int dev;
	int (*isr)(void *);
	void *ctx;
} lvx_isr_t;

static lvx_isr_t isrs[LVX_NISR];
static unsigned long st_fired, st_unmask, st_unclaimed, st_polled;
static unsigned long last_poll;

udi_status_t
lvx_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
		 void *enum_osinfo, void *attach_osinfo)
{
	int dev = ((lvx_child_t *)enum_osinfo)->dev, s;
	lvx_dev_t *d;
	static const char *kinds[] = { "none (polled)", "INTx", "MSI" };

	(void)gcb;
	if (dev < 0 || dev >= lvx_ndevs)
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (s = 0; s < LVX_NISR && isrs[s].used; s++)
		;
	if (s == LVX_NISR)
		return UDI_STAT_RESOURCE_UNAVAIL;
	d = &lvx_devs[dev];
	isrs[s].dev = dev;
	isrs[s].isr = isr;
	isrs[s].ctx = ctx;
	isrs[s].used = 1;
	((lvx_intr_t *)attach_osinfo)->slot = s;
	if (d->nisr++ == 0) {
		d->irq_kind = d->be->irq_attach(d->bdev, dev);
		if (d->irq_kind < LVX_IRQ_NONE || d->irq_kind > LVX_IRQ_MSI)
			d->irq_kind = LVX_IRQ_NONE;
		lvx_printf("linux-vfio: %02x:%02x.%x interrupt: %s\n",
			   d->bdf >> 8, (d->bdf >> 3) & 0x1f, d->bdf & 7,
			   kinds[d->irq_kind]);
	}
	return UDI_OK;
}

udi_status_t
lvx_unregister_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
		   void *enum_osinfo, void *attach_osinfo)
{
	int s = ((lvx_intr_t *)attach_osinfo)->slot;
	lvx_dev_t *d;

	(void)isr;
	(void)gcb;
	(void)ctx;
	(void)enum_osinfo;
	if (s < 0 || s >= LVX_NISR || !isrs[s].used)
		return UDI_OK;
	d = &lvx_devs[isrs[s].dev];
	isrs[s].used = 0;
	if (--d->nisr == 0 && d->irq_kind != LVX_IRQ_NONE)
		d->be->irq_detach(d->bdev);
	return UDI_OK;
}

void *
lvx_isr_context(void *arg)
{
	return ((lvx_isr_t *)arg)->ctx;
}

/*
 * After the preprocessing list ran.  The line is re-armed by
 * lvx_irq_fire once every ISR on the device has run.  intr_result is the
 * list's own result, the driver's to define (the event's intr_result):
 * not the claim status, which the bridge returns from the ISR itself
 * (run_isrs counts that).
 */
void
lvx_isr_ack(int intr_result)
{
	(void)intr_result;
}

static void
run_isrs(int dev)
{
	int s;

	for (s = 0; s < LVX_NISR; s++)
		if (isrs[s].used && isrs[s].dev == dev &&
		    (isrs[s].isr(&isrs[s]) & UDI_INTR_UNCLAIMED))
			st_unclaimed++;
}

void
lvx_irq_fire(int dev)
{
	lvx_dev_t *d;

	if (dev < 0 || dev >= lvx_ndevs)
		return;
	d = &lvx_devs[dev];
	st_fired++;
	if (d->nisr == 0)
		return;
	run_isrs(dev);
	if (d->irq_kind == LVX_IRQ_INTX) {
		/* the device's status is clear now: re-arm the line.  If it
		 * is still asserted the host delivers it again at once. */
		d->be->irq_unmask(d->bdev);
		st_unmask++;
	}
}

int
lvx_irq_polling(void)
{
	int i;

	for (i = 0; i < lvx_ndevs; i++)
		if (lvx_devs[i].nisr > 0 &&
		    lvx_devs[i].irq_kind == LVX_IRQ_NONE)
			return 1;
	return 0;
}

int
lvx_irq_poll(void)
{
	unsigned long now;
	int i, did = 0;

	if (!lvx_irq_polling())
		return 0;
	now = lvx_host_now_ms();
	if (now == last_poll)
		return 0;
	last_poll = now;
	for (i = 0; i < lvx_ndevs; i++)
		if (lvx_devs[i].nisr > 0 &&
		    lvx_devs[i].irq_kind == LVX_IRQ_NONE) {
			run_isrs(i);
			st_polled++;
			did = 1;
		}
	return did;
}

void
lvx_irq_stats(unsigned long st[4])
{
	st[0] = st_fired;
	st[1] = st_unmask;
	st[2] = st_unclaimed;
	st[3] = st_polled;
}
