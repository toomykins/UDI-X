/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Power management requests, which the kernel's own headers do not offer. */
#include <udi_env.h>

unsigned clock_power(const char *driver, int resume);

/* env/common/udi_MA_util.c exports it, but no header declares it. */
extern void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event,
				  udi_status_t *status, udi_ubit8_t *flags,
				  udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

unsigned
clock_power(const char *driver, int resume)
{
	_udi_driver_t *drv = _udi_driver_lookup_by_name(driver);
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(&drv->node_list),
					      _udi_dev_node_t, drv_node_list),
			      &event, &status, &ack_flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}
