/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Interrupts, or the lack of them. A handler here is the bus mapper's: it runs the driver's
 * own short register list, which reads the device's status and answers whether the device
 * wanted something. As PCI interrupts are shared, that must be harmless if it did not. So
 * without interrupts the kit asks every device in every round.
 */
#include "kit.h"
#include "udi_bridgeP.h"

#define HANDLERS	32
static struct {
	const struct kit_known *device;		/* NULL: free */
	int (*handler)(void *);
	void *context;
	unsigned irq;
	int polled;
	volatile unsigned char came;		/* kit_irq() writes this at any time */
	volatile unsigned char ever;		/* this too, and it stays */
	unsigned again;				/* and this: how often since the kit looked */
	int look;				/* the device had more to say: ask it once more */
} handlers[HANDLERS];

static int
count(int polled_only)
{
	int i, n = 0;

	for (i = 0; i < HANDLERS; i++)
		n += handlers[i].device != NULL && (handlers[i].polled || !polled_only);
	return n;
}

int kit_attached(void) { return count(0); }
int kit_polled(void) { return count(1); }

/* Another handler before `end' that waits for the same interrupt */
static int
shared(int slot, int end)
{
	int i;

	for (i = 0; i < end; i++)
		if (i != slot && handlers[i].device != NULL && !handlers[i].polled &&
		    handlers[i].irq == handlers[slot].irq)
			return 1;
	return 0;
}

/* Bit 10 of the command register keeps a PCI device from pulling its interrupt line. A
 * kernel without a handler for it must not be disturbed. */
static void
let_through(int slot)
{
	const struct kit_known *d = handlers[slot].device;
	int level = kit_is_pci(d);

	handlers[slot].polled = handlers[slot].irq == 0 || !host_irq_on(handlers[slot].irq, level);
	if (level)
		kit_pci_set(d, handlers[slot].polled ? 0x400 : 0, handlers[slot].polled ? 0 : 0x400);
}

udi_status_t
osdep_register_isr(int (*handler)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment)
{
	const struct kit_known *d = ((osdep_bridge_child_t *)child)->device;
	udi_index_t which = UDI_MCB(gcb, udi_intr_attach_cb_t)->interrupt_idx;
	int i;

	/* The first interrupt can be unknown, as the device is polled then. */
	if (which > 0 && which < 4 && d->irq[which] == 0 && !kit_is_pci(d))
		kit_print(KIT_SAYS "the driver of %s\n"
			  "  has a use for %u interrupts, and irq[%u] is 0. Some of the device may not work.\n",
			  kit_name_of(d), (udi_ubit32_t)which + 1, (udi_ubit32_t)which);
	if (which >= 4 || (which > 0 && d->irq[which] == 0))
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (i = 0; i < HANDLERS && handlers[i].device != NULL; i++)
		;
	if (i == HANDLERS)
		kit_stop("more than %u interrupts are in use at once", (udi_ubit32_t)HANDLERS);
	handlers[i].handler = handler;
	handlers[i].context = context;
	handlers[i].irq = d->irq[which];
	handlers[i].came = handlers[i].ever = 0;
	handlers[i].again = 0;
	handlers[i].look = 0;
	handlers[i].polled = 1;
	handlers[i].device = d;
	((osdep_intr_t *)attachment)->slot = i;
	let_through(i);
	/* One polled device is enough to keep a CPU from halting for long. So name each. */
	if (handlers[i].polled && !KIT_MISSING(host_irq_on, kit_no_irq_on))
		kit_print(KIT_SAYS "%s is polled: %s\n", kit_name_of(d), handlers[i].irq == 0 ?
			  "the number of its interrupt is not known" : "host_irq_on() returned 0");
	return UDI_OK;
}

udi_status_t
osdep_unregister_isr(int (*handler)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment)
{
	int i, slot = ((osdep_intr_t *)attachment)->slot;

	(void)handler;
	(void)gcb;
	(void)context;
	(void)child;
	if (!handlers[slot].polled && !shared(slot, HANDLERS))
		host_irq_off(handlers[slot].irq);
	/* The kernel may have masked it for this one, and the others need it. They look once,
	 * and then it is let through. */
	for (i = 0; i < HANDLERS; i++)
		if (i != slot && handlers[slot].came && !handlers[slot].polled && handlers[i].device != NULL &&
		    handlers[i].irq == handlers[slot].irq)
			handlers[i].came = 1;
	handlers[slot].device = NULL;
	return UDI_OK;
}

void *osdep_isr_context(void *slot) { return handlers[*(int *)slot].context; }

int
kit_run_interrupts(void)
{
	unsigned char ran[HANDLERS];
	int i, did = 0;

	for (i = 0; i < HANDLERS; i++) {
		int slot = i;

		ran[i] = 0;
		if (handlers[i].device == NULL ||
		    !(handlers[i].polled || handlers[i].came || handlers[i].look))
			continue;
		ran[i] = !handlers[i].polled;
		handlers[i].came = 0;
		handlers[i].again = 0;
		if (!(handlers[i].handler(&slot) & UDI_INTR_UNCLAIMED))
			did = 1;
	}
	/* All handlers of an interrupt have looked. Now it may come again. An edge that came
	 * while it was masked can be lost: an I/O APIC does not keep it. The device waits for us
	 * then, and we for its next edge. So look again, until there was nothing to do. */
	for (i = 0; i < HANDLERS; i++) {
		int slot = i;

		if (!ran[i] || handlers[i].device == NULL)
			continue;
		if (!shared(i, i))
			(void)host_irq_on(handlers[i].irq, kit_is_pci(handlers[i].device));
		if (kit_is_pci(handlers[i].device))
			continue;
		handlers[i].look = !(handlers[i].handler(&slot) & UDI_INTR_UNCLAIMED);
		did |= handlers[i].look;
	}
	return did;
}

/* After a long wait: ask the devices whose interrupts we rely on. If one says that it has
 * interrupted, and the kernel did not call kit_irq(), interrupts do not work. Then the
 * kernel must hear of it, and from here on the device is polled. */
int
kit_find_lost_interrupts(void)
{
	int i, found = 0;

	for (i = 0; i < HANDLERS; i++) {
		int slot = i;

		if (handlers[i].device == NULL || handlers[i].polled || handlers[i].came ||
		    (handlers[i].handler(&slot) & UDI_INTR_UNCLAIMED) || handlers[i].came)
			continue;
		found = 1;
		kit_print(KIT_SAYS "%s has interrupted, but kit_irq(%u) was not called. host_irq_on(%u)\n"
			  "  returned 1, so your handler must run and call it. The kit now polls the device.\n",
			  kit_name_of(handlers[i].device), (udi_ubit32_t)handlers[i].irq,
			  (udi_ubit32_t)handlers[i].irq);
		if (!shared(i, HANDLERS))
			host_irq_off(handlers[i].irq);
		handlers[i].polled = 1;
		if (kit_is_pci(handlers[i].device))
			kit_pci_set(handlers[i].device, 0x400, 0);
	}
	return found;
}

/* Many drivers look at their device from time to time without an interrupt. Then all works,
 * only slowly, and nothing is left for the function above to find. So after a PCI device has
 * worked, this says if kit_irq() was never called for it. */
void
kit_name_silent_interrupt(const struct kit_known *d)
{
	int i;

	for (i = 0; i < HANDLERS; i++)
		if (d != NULL && handlers[i].device == d && !handlers[i].polled && !handlers[i].ever &&
		    kit_is_pci(d))
			kit_print(KIT_SAYS "kit_irq(%u) was not called so far, but %s was in use.\n"
				  "  Its interrupt does not arrive, and all is slower than without interrupts.\n",
				  (udi_ubit32_t)handlers[i].irq, kit_name_of(d));
}

/* 1 if kit_irq() took a note that no kit_pass() has seen yet, or a device had more to say */
int
kit_interrupt_waits(void)
{
	int i;

	for (i = 0; i < HANDLERS; i++)
		if (handlers[i].device != NULL && (handlers[i].came || handlers[i].look))
			return 1;
	return 0;
}

/* The only function that may run at any time, and it touches nothing else. A PCI interrupt
 * that the handler does not mask comes again at once, for ever, and nothing else runs any
 * more. Only here can somebody say so. */
#define STORM	20000U

void
kit_irq(unsigned irq)
{
	int i;

	for (i = 0; i < HANDLERS; i++)
		if (handlers[i].device != NULL && handlers[i].irq == irq) {
			handlers[i].came = handlers[i].ever = 1;
			if (++handlers[i].again == STORM && kit_is_pci(handlers[i].device))
				kit_stop("kit_irq(%u) was called %u times, and the drivers had no turn. Your handler\n"
					 "  must mask the interrupt before it returns. The kit calls host_irq_on(%u) when\n"
					 "  it may come again.", (udi_ubit32_t)irq, (udi_ubit32_t)STORM, (udi_ubit32_t)irq);
		}
}
