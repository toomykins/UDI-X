/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the management agent does and group.h does not offer. */
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "mk.h"
#include "mk_modules.h"
#include "agent.h"

/* env/common declares it in no header. */
extern void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event,
				  udi_status_t *status, udi_ubit8_t *flags,
				  udi_ubit8_t op, udi_ubit8_t parent_ID);

static _udi_dev_node_t *
node_of(const char *driver)
{
	_udi_driver_t *d = _udi_driver_lookup_by_name(driver);

	return d == NULL || UDI_QUEUE_EMPTY(&d->node_list) ? NULL :
	       UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(&d->node_list), _udi_dev_node_t,
			       drv_node_list);
}

unsigned
agent_power(const char *driver, int resume)
{
	_udi_dev_node_t *node = node_of(driver);
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t flags;

	if (node == NULL)
		return ~0U;
	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(node, &event, &status, &flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

void
agent_unload(const char *driver)
{
	_udi_MA_destroy_driver_by_name(driver);
}

unsigned
agent_load(const char *driver)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	while (udi_strcmp(m->name, driver) != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}
