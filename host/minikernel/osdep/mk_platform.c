/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the platform bus (mapper/common/platform) needs from this host: the
 * devices that kernel/virt_dt.c found, with their udi_x_platform attributes. */
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "udi_platform_osdep.h"
#include "plat_dt.h"

#define MAX_NODES	32

/* physical_locator, by device: how an environment node is found again */
static char place[MAX_NODES][UDI_MAX_ATTR_SIZE];

int
mk_plat_place(const char *path)
{
	int i;

	for (i = 0; i < MAX_NODES && mk_plat_dev(i) != NULL; i++)
		if (udi_strcmp(place[i], path) == 0)
			return (int)mk_plat_dev(i)->bdf;
	return -1;
}

udi_ubit32_t
udi_plat_osdep_enumerate(udi_ubit8_t level, _OSDEP_BRIDGE_CHILD_DATA_T *osinfo,
			 udi_instance_attr_list_t *attrs, udi_ubit32_t max)
{
	static int next;
	plat_dt_opts_t opts;
	const mk_plat_dev_t *d;
	udi_ubit32_t n, i;

	if (level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
		next = 0;
	else if (level != UDI_ENUMERATE_NEXT)
		return 0;
	if (next == MAX_NODES || (d = mk_plat_dev(next)) == NULL)
		return 0;
	osinfo->bdf = d->bdf;
	opts.coherent_default = 1;		/* RAM is cached, and QEMU's DMA sees it */
	opts.clock_rate = NULL;
	n = plat_dt_attrs(mk_plat_tree(), d->node, attrs, max, &opts);
	for (i = 0; i < n; i++)
		if (udi_strcmp(attrs[i].attr_name, "physical_locator") == 0)
			udi_strncpy(place[next], (char *)attrs[i].attr_value,
				    UDI_MAX_ATTR_SIZE - 1);
	/* The virtio drivers' preferred match */
	if (d->virtio != 0 && n < max) {
		udi_strcpy(attrs[n].attr_name, "virtio_device_id");
		attrs[n].attr_type = UDI_ATTR_UBIT32;
		attrs[n].attr_length = 4;
		UDI_ATTR32_SET(attrs[n].attr_value, d->virtio);
		n++;
	}
	next++;
	return n;
}
