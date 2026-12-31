/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The modules that are linked into udi.o: load them, bind them to their devices, and say
 * who drives what. tools/gen_sprops.py makes the table from the property files. */
#include "kit.h"
#include <udi_std_sprops.h>
#include "mk_modules.h"

static const char *binding;

const char *kit_binding(void) { return binding; }

/* ---- what the environment wants to know about a module ---- */

void _udi_osdep_sprops_init(_udi_driver_t *driver) { (void)driver; }

void
_udi_osdep_sprops_deinit(_udi_driver_t *driver)
{
	udi_std_sprops_free(driver->drv_osinfo.sprops);
	driver->drv_osinfo.sprops = NULL;
}

_udi_std_mesgfile_t *
osdep_get_std_msgfile(struct _udi_driver *driver, char *name, udi_ubit32_t number)
{
	(void)driver;
	(void)name;
	(void)number;
	return NULL;				/* no files with messages */
}

/* There is no store for attributes, so drivers use their defaults. The interrupts of a
 * device of kit_add_device() are for the bus to say. */
udi_size_t
osdep_attr_get(struct _udi_dev_node *node, const char *name, void *value, udi_size_t size,
	       udi_ubit8_t *type)
{
	const struct kit_known *d = kit_device_of(node);
	udi_ubit32_t irq;

	*type = UDI_ATTR_NONE;
	if (d == NULL || kit_is_pci(d) || size < sizeof irq || udi_strlen(name) != 9 ||
	    udi_strncmp(name, "%isa_irq", 8) != 0 || name[8] < '0' || name[8] > '3')
		return 0;
	irq = d->irq[name[8] - '0'];
	if (irq == 0)
		return 0;
	udi_memcpy(value, &irq, sizeof irq);
	*type = UDI_ATTR_UBIT32;
	return sizeof irq;
}

static osdep_driver_t
properties(const mk_module_t *m)
{
	osdep_driver_t d;

	d.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	if (d.sprops == NULL)
		kit_stop("the properties of %s cannot be read", m->name);
	return d;
}

/* _udi_MA_init() calls this. The environment itself is the first module. */
void
_udi_MA_osdep_init(void)
{
	(void)_udi_MA_meta_load("udi_mgmt", (udi_mei_init_t *)mk_modules[0].info,
				properties(&mk_modules[0]));
}

/* ---- who drives what ---- */

static _udi_dev_node_t *
first_node(const char *driver)
{
	_udi_driver_t *d = _udi_driver_lookup_by_name(driver);

	return d == NULL || UDI_QUEUE_EMPTY(&d->node_list) ? NULL :
	       UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(&d->node_list), _udi_dev_node_t, drv_node_list);
}

static const char *
driver_of_node(const _udi_dev_node_t *node, const struct kit_known *device)
{
	unsigned i;

	for (i = 0; i < mk_nmodules; i++) {
		_udi_driver_t *driver = mk_modules[i].is_meta ? NULL :
			_udi_driver_lookup_by_name(mk_modules[i].name);
		udi_queue_t *e, *next;

		if (driver != NULL)
			UDI_QUEUE_FOREACH(&driver->node_list, e, next) {
				_udi_dev_node_t *n = UDI_BASE_STRUCT(e, _udi_dev_node_t, drv_node_list);

				if (n == node || (device != NULL && kit_device_of(n) == device))
					return mk_modules[i].name;
			}
	}
	return NULL;
}

const char *kit_driver_of(const struct kit_known *d) { return driver_of_node(NULL, d); }

const char *
kit_parent_of(const char *client)
{
	_udi_dev_node_t *node = first_node(client);
	const char *driver = node == NULL ? NULL : driver_of_node(node->parent_node, NULL);

	return driver != NULL ? driver : "?";
}

const struct kit_known *
kit_device_behind(const char *client, int n)
{
	_udi_driver_t *d = _udi_driver_lookup_by_name(client);
	udi_queue_t *e, *next;

	if (d != NULL)
		UDI_QUEUE_FOREACH(&d->node_list, e, next)
			if (n-- == 0) {
				_udi_dev_node_t *node = UDI_BASE_STRUCT(e, _udi_dev_node_t, drv_node_list);

				return node->parent_node == NULL ? NULL : kit_device_of(node->parent_node);
			}
	return NULL;
}

/* ---- loading ---- */

static int
requires(const mk_module_t *m, const char *interface)
{
	const char *p = m->sprops, *end = p + m->sprops_len;
	udi_size_t n = udi_strlen(interface);

	for (; p < end; p += udi_strlen(p) + 1)
		if (udi_strncmp(p, "requires ", 9) == 0 && udi_strncmp(p + 9, interface, n) == 0 &&
		    p[9 + n] == ' ')
			return 1;
	return 0;
}

/* 1 if a driver binds to devices of the bus, and not to what other drivers offer */
static int
for_devices(const mk_module_t *m)
{
	return requires(m, "udi_bridge") && udi_strcmp(m->name, "brdg_map") != 0;
}

static unsigned char *refused;			/* one for each module */

const char *
kit_refused(const char *interface)
{
	unsigned i;

	for (i = 0; i < mk_nmodules; i++)
		if (refused[i] && requires(&mk_modules[i], interface))
			return mk_modules[i].name;
	return NULL;
}

static void
report(const mk_module_t *m)
{
	const struct kit_known *d;
	int found = 0;

	if (!for_devices(m))
		return;
	for (d = kit_devices; d != NULL; d = d->next) {
		const char *driver = kit_driver_of(d);

		if (driver == NULL || udi_strcmp(driver, m->name) != 0)
			continue;
		found = 1;
		if (d->vendor != KIT_TEST_VENDOR)
			kit_print(KIT_SAYS "%s drives %s\n", m->name, kit_name_of(d));
	}
	if (!found)
		kit_print(KIT_SAYS "%s: no device for it was found\n", m->name);
}

/* Interfaces come first in the table, then the bus, the clients and the drivers. Installing
 * a driver binds it to all devices that match, and returns when that is done. */
void
kit_load_modules(void)
{
	unsigned i;

	refused = kit_alloc(mk_nmodules);
	for (i = 1; i < mk_nmodules; i++) {
		const mk_module_t *m = &mk_modules[i];
		_udi_driver_t *driver;
		udi_status_t status;

		binding = m->name;
		if (m->is_meta) {
			if (_udi_MA_meta_load(m->name, (udi_mei_init_t *)m->info, properties(m)) == NULL)
				kit_stop("the interface %s could not be loaded", m->name);
		} else {
			driver = _udi_MA_driver_load(m->name, (udi_init_t *)m->info, properties(m));
			if (driver == NULL)
				kit_stop("the driver %s could not be loaded", m->name);
			status = _udi_MA_install_driver(driver);
			binding = NULL;
			refused[i] = status != UDI_OK;
			if (status == UDI_OK)
				report(m);
			else
				kit_print(KIT_SAYS "%s did not accept its device (UDI status %u)\n",
					  m->name, (udi_ubit32_t)status);
		}
		binding = NULL;
	}
	/* What a driver offers, its clients take in the next rounds. A device that always
	 * has something to say must not keep us here. */
	for (i = 0; i < 1000 && kit_pass(); i++)
		;
}
