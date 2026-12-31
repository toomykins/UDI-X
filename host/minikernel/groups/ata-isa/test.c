/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* IDE channels at fixed ports, without a PCI function: the checks of
 * groups/ata-pci with a CompactFlash card and a disk on the first channel and
 * a CD on the second. Each channel is an instance of udi_ata. */
#define GROUP		"ata-isa"
#define DRIVER		"udi_ata"
#define PCIIDE		1
#define FREED		(2 * 9000)	/* the two channels' memory. No DMA pages. */
#define OWN_GROUP
#include "../ata-pci/test.c"

/* No class: the kernel gives a PCI IDE class the PC's usual ports. */
#define CHANNEL(cmd, ctl, line)							\
	{ .vendor = MK_ISA_VENDOR, .device = 0x0600,				\
	  .reg = { { (cmd), 8, 0 }, { (ctl), 1, 0 } }, .irq = { (line) } }

static const mk_isa_dev_t usual[] = { CHANNEL(0x1F0, 0x3F6, 14), CHANNEL(0x170, 0x376, 15) };
static const mk_isa_dev_t moved[] = { CHANNEL(0x1E8, 0x3EE, 5), CHANNEL(0x168, 0x36E, 7) };

static int
variant(const char *name)
{
	return memcmp(mk_variant(), name, strlen(name) + 1) == 0;
}

/* run.sh gives the machine the same channels. */
static void
setup(void)
{
	const mk_isa_dev_t *isa = variant("moved") || variant("mixed") ? moved : usual;

	/* In "mixed", card and disk are on the PC's own PCI function. */
	if (!variant("mixed")) {
		mk_isa_add(&isa[0]);
		slow_pio = 1;
	}
	mk_isa_add(&isa[1]);
	media[CD].irq = isa[1].irq[0];
	if (variant("moved")) {
		media[CF].irq = media[DISK].irq = isa[0].irq[0];
		cmd_port = 0x1E8;
		ctl_port = 0x3EE;
	}
}

/* One channel without a drive, and ports that nothing answers at. */
static void
absent(void)
{
	mk_udi_run(200);
	mk_udi_report();
	if (mk_bound(DRIVER) != 1 || smap_units() != 0) {
		mk_fail("%d channels bound, %u units", mk_bound(DRIVER), smap_units());
		return;
	}
	mk_pass("the channel without a drive is bound, the absent one is not");
	if (mk_unbind(DRIVER, MS) && !mk_bound(DRIVER))
		mk_pass("the empty channel is unbound");
	else
		mk_fail("the empty channel is still bound");
}

static void
isa_test(void)
{
	if (variant("absent"))
		absent();
	else
		test();
}

MK_GROUP = { .name = GROUP, .test = isa_test, .setup = setup, .use = "scsimap_cd" };
