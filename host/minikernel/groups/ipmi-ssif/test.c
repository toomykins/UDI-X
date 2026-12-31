/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's smbus-ipmi with udi_ssif, udi_i2cbus and udi_i801. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "ipmi_test.h"
#include "strict.h"

static int is(const char *variant) { return !udi_strcmp(mk_variant(), variant); }

/* Real firmware describes the interface in SMBIOS (type 38) and ACPI. */
static mk_attr_t attrs[] = {
	{ 0x8086, 0x2930, "^i2c_slave0", "ipmi-ssif@10" },
	{ 0 }
};

static void
setup(void)
{
	if (is("outside"))
		attrs[0].device = 0x7113;		/* PIIX4 on the pc board */
	if (is("strict")) {
		attrs[0].name = 0;
		strict_setup();
	}
	if (is("absent"))
		attrs[0].value = "ipmi-ssif@11";
}

static void
test(void)
{
	mk_udi_report();
	if (is("strict"))
		strict_test();
	else if (!is("absent"))
		ipmi_ssif_test(is("outside"));
	else
		ipmi_absent_test("udi_ssif");
}

MK_GROUP = { .name = "ipmi-ssif", .test = test, .setup = setup, .attrs = attrs };
