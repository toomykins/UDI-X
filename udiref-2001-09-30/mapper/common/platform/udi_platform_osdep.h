/*
 * mapper/common/platform/udi_platform_osdep.h -- what an OS supplies to
 * the platform bus mapper (mapper/common/bridge/udi_bridge.c built with
 * -DBRIDGE_MAPPER_PLATFORM=1; see meta/platform/udi_x_platform.h).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause (see
 * fdt.h for the full text).
 */
#ifndef UDI_PLATFORM_OSDEP_H
#define UDI_PLATFORM_OSDEP_H

#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION 0x091
#endif
#include "udi_x_platform.h"

/*
 * The next platform child of this bus instance.  level is
 * UDI_ENUMERATE_START / START_RESCAN (from the first child again) or
 * UDI_ENUMERATE_NEXT.  Fills *osinfo with whatever the OS needs to map
 * the child's register sets and attach its interrupts later (the
 * environment's _OSDEP_GET_PIO_MAPPING and _OSDEP_REGISTER_ISR get it
 * back), and at most `max' enumeration attributes.  Returns how many
 * attributes it wrote; 0 when there are no more children.
 *
 * The host supplies the per-node platform adapter.
 */
udi_ubit32_t udi_plat_osdep_enumerate(udi_ubit8_t level,
				      _OSDEP_BRIDGE_CHILD_DATA_T *osinfo,
				      udi_instance_attr_list_t *attrs,
				      udi_ubit32_t max);

#endif
