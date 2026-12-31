/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The environment's memory, events, timers, run queue, output and modules
 * on Linux, and the main loop. physio.c has the hardware side.
 */
#define _GNU_SOURCE
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "host.h"
#include "mk.h"
#include "mk_udi.h"
#include "mk_modules.h"

volatile mk_u64 mk_ticks;

/* ---- memory ------------------------------------------------------------------ */

/* Plain malloc, so that the address sanitizer sees every block. */
static int alloc_pending;

void *osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok)
{
	void *p = malloc(size ? size : 1);

	(void)sleep_ok;
	if (p == NULL)
		qt_fatal("out of memory");
	/* Not zero where the driver must not rely on it. */
	memset(p, flags & UDI_MEM_NOZERO ? 0xa5 : 0, size);
	return p;
}

void osdep_mem_free(void *mem) { free(mem); }
void osdep_new_alloc(void) { alloc_pending = 1; }

void _udi_get_limits_t(udi_limits_t *l)
{
	l->max_legal_alloc = 128 * 1024;
	l->max_safe_alloc = UDI_MIN_ALLOC_LIMIT;
	l->max_trace_log_formatted_len = _OSDEP_TRLOG_LIMIT;
	l->max_instance_attr_len = UDI_MIN_INSTANCE_ATTR_LIMIT;
	l->min_curtime_res = 1000000000UL / _OSDEP_CLK_TCK;
	l->min_timer_res = l->min_curtime_res;
}

/* ---- timers --------------------------------------------------------------------- */

#define TIMERS 32
static struct {
	bool used;
	uint64_t due;
	void (*fn)(void *);
	void *arg;
} timers[TIMERS];

unsigned long osdep_ticks(void)
{
	return qt_now() / (1000000000UL / _OSDEP_CLK_TCK);
}

/* Declared by the drafts' common header, which env/common does not include. */
struct mono { udi_ubit32_t sec, nsec; };
void udi_x_mono_now(struct mono *t);
void udi_x_mono_now(struct mono *t)
{
	t->sec = (udi_ubit32_t)(qt_now() / 1000000000);
	t->nsec = (udi_ubit32_t)(qt_now() % 1000000000);
}

unsigned long osdep_timer_start(void (*fn)(void *), void *arg, unsigned long ticks)
{
	unsigned i;

	for (i = 0; i < TIMERS && timers[i].used; i++)
		;
	if (i == TIMERS)
		qt_fatal("more than %d timers", TIMERS);
	timers[i].used = true;
	timers[i].due = (osdep_ticks() + ticks) * (1000000000UL / _OSDEP_CLK_TCK);
	timers[i].fn = fn;
	timers[i].arg = arg;
	return i + 1;
}

void osdep_timer_cancel(unsigned long id)
{
	if (id >= 1 && id <= TIMERS)
		timers[id - 1].used = false;
}

static void call(void *function)
{
	((void (*)(void))function)();
}

void qt_after(uint64_t us, void (*function)(void))
{
	osdep_timer_start(call, (void *)function, us / (1000000UL / _OSDEP_CLK_TCK));
}

static int run_timers(void)
{
	int i, ran = 0;

	for (i = 0; i < TIMERS; i++)
		if (timers[i].used && qt_now() >= timers[i].due) {
			timers[i].used = false;		/* it may start again */
			timers[i].fn(timers[i].arg);
			ran = 1;
		}
	return ran;
}

/* ---- the main loop ------------------------------------------------------------------ */

static udi_queue_t run_queue;
static uint64_t step;			/* the next idle step, ns */

void osdep_region_schedule(_udi_region_t *region)
{
	if (!region->in_sched_q) {
		region->in_sched_q = TRUE;
		UDI_ENQUEUE_TAIL(&run_queue, &region->reg_sched_link);
	}
	REGION_UNLOCK(region);
}

static int run_regions(void)
{
	int ran = 0;

	while (!UDI_QUEUE_EMPTY(&run_queue)) {
		_udi_region_t *region = UDI_BASE_STRUCT(UDI_DEQUEUE_HEAD(&run_queue), _udi_region_t,
							reg_sched_link);

		region->in_sched_q = FALSE;
		_udi_run_inactive_region(region);
		ran = 1;
	}
	return ran;
}

int qt_poll(void)
{
	int did = 0;

	if (alloc_pending) {
		alloc_pending = 0;
		while (_udi_alloc_daemon_work())
			did = 1;
	}
	did |= run_regions();
	did |= run_timers();
	did |= qt_run_isrs();
	did |= run_regions();
	if (did)
		step = 0;
	return did;
}

/*
 * Nothing to do now. First let QEMU finish what it has in flight, which may
 * raise an interrupt. Otherwise move the clock, by 10 us and then by twice
 * as much each time, but not past the next UDI timer. Interrupts wait for the
 * end of a step, so its limit is the worst latency a driver sees.
 */
void qt_idle(uint64_t until)
{
	uint64_t most = (qt_case->max_step_us ? qt_case->max_step_us : 1000) * 1000ull, ns;
	int i;

	qt_qemu_finish();
	if (qt_run_isrs()) {
		step = 0;
		return;
	}
	step = step ? step * 2 : 10000;
	if (step > most)
		step = most;
	ns = step;
	for (i = 0; i < TIMERS; i++)
		if (timers[i].used && timers[i].due < until)
			until = timers[i].due;
	if (until <= qt_now())
		return;
	if (ns > until - qt_now())
		ns = until - qt_now();
	qt_clock_step(ns);
}

void qt_run(uint64_t us)
{
	uint64_t end = qt_now() + us * 1000;

	while (qt_now() < end)
		if (!qt_poll())
			qt_idle(end);
	while (qt_poll())
		;
}

void osdep_event_wait(osdep_event_t *event)
{
	uint64_t end = qt_now() + 600 * 1000000000ull;

	while (!event->signalled) {
		if (!qt_poll())
			qt_idle(end);
		if (qt_now() >= end)
			qt_fatal("a bind or enumeration has not ended after 600 virtual seconds");
	}
	event->signalled = 0;
}

/* The class clients wait with these. */
int mk_udi_poll(void) { return qt_poll(); }
void mk_idle(void) { qt_idle(~0ull); }
void mk_udi_run(unsigned long ms) { qt_run(ms * 1000); }
int mk_ramdisk_boot(void) { return 1; }		/* writes are allowed */

/* ---- output and small library functions ------------------------------------------------ */

int osdep_printf(const char *format, ...)
{
	char text[512];
	udi_size_t n;
	va_list ap;

	va_start(ap, format);
	n = udi_vsnprintf(text, sizeof text, format, ap);	/* UDI's own conversions */
	va_end(ap);
	fputs(text, stdout);
	return (int)n;
}

int mk_printf(const char *format, ...)
{
	va_list ap;
	int n;

	va_start(ap, format);
	n = vprintf(format, ap);
	va_end(ap);
	return n;
}

void mk_panic(const char *format, ...)
{
	char text[512];
	va_list ap;

	va_start(ap, format);
	vsnprintf(text, sizeof text, format, ap);
	va_end(ap);
	qt_fatal("%s", text);
}

void osdep_assert_fail(const char *what, const char *file, int line)
{
	qt_fatal("assertion %s failed at %s:%d", what, file, line);
}

void osdep_write(const char *text, udi_size_t size) { fwrite(text, 1, size, stdout); }

void osdep_trace(const char *text, udi_size_t size) { printf("udi trace: %.*s\n", (int)size, text); }

udi_boolean_t osdep_log(const char *text, udi_size_t size)
{
	printf("udi log: %.*s\n", (int)size, text);
	return FALSE;				/* the call is complete */
}

void __udi_assert(const char *what, const char *file, int line)
{
	osdep_assert_fail(what, file, line);
}

udi_ubit32_t udi_strtou32(const char *s, char **end, int base)
{
	return (udi_ubit32_t)strtoul(s, end, base);
}

/* ---- modules ------------------------------------------------------------------------------- */

void _udi_osdep_sprops_init(_udi_driver_t *driver) { (void)driver; }

void _udi_osdep_sprops_deinit(_udi_driver_t *driver)
{
	udi_std_sprops_free(driver->drv_osinfo.sprops);
	driver->drv_osinfo.sprops = NULL;
}

/* All messages are in the property files themselves. */
_udi_std_mesgfile_t *osdep_std_msgfile(struct _udi_driver *driver, char *name, udi_ubit32_t number)
{
	(void)driver;
	(void)name;
	(void)number;
	return NULL;
}

/* Nothing is stored between runs, so drivers use their defaults. */
udi_size_t osdep_attr_get(udi_ubit8_t *type)
{
	*type = UDI_ATTR_NONE;
	return 0;
}

static osdep_driver_t props(const mk_module_t *m)
{
	osdep_driver_t d;

	d.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	if (d.sprops == NULL)
		qt_fatal("%s: cannot parse its properties", m->name);
	return d;
}

void _udi_MA_osdep_init(void)
{
	_udi_MA_meta_load("udi_mgmt", (udi_mei_init_t *)mk_modules[0].info, props(&mk_modules[0]));
}

static void load_driver(const mk_module_t *m)
{
	_udi_driver_t *driver = _udi_MA_driver_load(m->name, (udi_init_t *)m->info, props(m));

	if (driver == NULL || _udi_MA_install_driver(driver) != UDI_OK)
		printf("udi: %s did not bind everywhere\n", m->name);
}

static bool is_bus(const mk_module_t *m)
{
	return !strcmp(m->name, "plat_map") || !strcmp(m->name, "brdg_map");
}

static void load_buses(void)
{
	unsigned i;

	for (i = 1; i < mk_nmodules; i++)
		if (is_bus(&mk_modules[i]))
			load_driver(&mk_modules[i]);
}

/* The drivers come first, as each installed bus then binds all of its
 * children, and with them everything above, before the call returns. */
void qt_udi_start(void)
{
	unsigned i;

	UDI_QUEUE_INIT(&run_queue);
	_udi_alloc_init();
	_udi_MA_init();
	for (i = 1; i < mk_nmodules; i++) {
		const mk_module_t *m = &mk_modules[i];

		if (m->is_meta) {
			if (_udi_MA_meta_load(m->name, (udi_mei_init_t *)m->info, props(m)) == NULL)
				qt_fatal("%s: cannot load", m->name);
		} else if (!is_bus(m)) {
			load_driver(m);
		}
	}
	load_buses();
	while (qt_poll())
		;
	for (i = 1; i < mk_nmodules; i++)
		if (!mk_modules[i].is_meta)
			printf("udi: %s is bound %u times\n", mk_modules[i].name, qt_bound(mk_modules[i].name));
}

/* ---- bindings --------------------------------------------------------------------------------- */

void _udi_MA_unbind(_udi_dev_node_t *node, void (*done)(void *), void *arg);
static unsigned unbinding;

static _udi_driver_t *find_driver(const char *name)
{
	_udi_driver_t *driver = _udi_driver_lookup_by_name(name);

	if (driver == NULL)
		qt_fatal("no driver %s (use the shortname of its udiprops.txt)", name);
	return driver;
}

unsigned qt_bound(const char *name)
{
	udi_queue_t *e, *t;
	unsigned n = 0;

	UDI_QUEUE_FOREACH(&find_driver(name)->node_list, e, t)
		n++;
	return n;
}

static void unbind_done(void *arg)
{
	(void)arg;
	unbinding--;
}

void qt_unbind_start(const char *name)
{
	_udi_dev_node_t *nodes[32], *above;
	udi_queue_t *e, *t;
	unsigned n = 0, i, k, first = 0;

	UDI_QUEUE_FOREACH(&find_driver(name)->node_list, e, t) {
		if (n == 32)
			qt_fatal("%s is bound more than 32 times", name);
		nodes[n++] = UDI_BASE_STRUCT(e, _udi_dev_node_t, drv_node_list);
	}
	/* An instance below another goes with it, as with bus drivers. */
	for (i = 0; i < n; i++) {
		for (above = nodes[i]->parent_node, k = n; above && k == n; above = above->parent_node)
			for (k = 0; k < n && nodes[k] != above; k++)
				;
		if (k == n)
			nodes[first++] = nodes[i];
	}
	unbinding += first;
	for (i = 0; i < first; i++)
		_udi_MA_unbind(nodes[i], unbind_done, NULL);
}

bool qt_unbound(void) { return unbinding == 0; }

/* env/common/udi_MA_util.h has it, among much that needs more headers. */
void _udi_devmgmt_req(_udi_dev_node_t *node, udi_ubit8_t op, udi_ubit8_t parent_ID,
		      _udi_devmgmt_context_t *context);
static unsigned powering;

static void power_done(_udi_devmgmt_context_t *context)
{
	if (context->status != UDI_OK)
		qt_fatal("a driver refuses to suspend or resume: status 0x%x", (unsigned)context->status);
	free(context);
	powering--;
}

void qt_power_start(const char *name, bool resume)
{
	udi_queue_t *e, *t;

	UDI_QUEUE_FOREACH(&find_driver(name)->node_list, e, t) {
		_udi_devmgmt_context_t *context = calloc(1, sizeof *context);

		if (context == NULL)
			qt_fatal("out of memory");
		context->callback = power_done;
		powering++;
		_udi_devmgmt_req(UDI_BASE_STRUCT(e, _udi_dev_node_t, drv_node_list),
				 resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0, context);
	}
}

bool qt_powered(void) { return powering == 0; }

/* What a driver below the bus still holds of its device. */
static void expect_released(const char *driver, const struct qt_child *c)
{
	unsigned maps, isrs;
	unsigned long dma;

	qt_child_holds(c, &maps, &isrs, &dma);
	qt_check(!maps && !isrs && !dma,
		 "after %s, %s has %u register mappings, %u interrupt handlers and %lu bytes of DMA memory", driver,
		 qt_child_name(c), maps, isrs, dma);
}

void qt_unbind(const char *name)
{
	const struct qt_child *held[32];
	udi_queue_t *e, *t;
	unsigned n = 0, i;

	UDI_QUEUE_FOREACH(&find_driver(name)->node_list, e, t)
		if (n < 32)
			held[n++] = qt_node_child(UDI_BASE_STRUCT(e, _udi_dev_node_t, drv_node_list));
	qt_unbind_start(name);
	if (!qt_check(n && QT_WAIT(qt_unbound(), 60000) && !qt_bound(name), "%s unbinds", name))
		qt_fatal("%s is still bound", name);
	while (qt_poll())
		;
	for (i = 0; i < n; i++)
		if (held[i])
			expect_released(name, held[i]);
}

static void remove_buses(void)
{
	unsigned i;

	for (i = 1; i < mk_nmodules; i++)
		if (is_bus(&mk_modules[i]))
			_udi_MA_destroy_driver_by_name(mk_modules[i].name);
	while (qt_poll())
		;
}

void qt_rescan(void)
{
	remove_buses();
	load_buses();
}

/* Whatever the test left bound is unbound here, and nothing may remain. */
void qt_udi_stop(void)
{
	const struct qt_child *c;
	unsigned i;

	remove_buses();
	for (i = 0; (c = qt_child(i)) != NULL; i++)
		expect_released("the end of the run", c);
	qt_check(!qt_dma_in_use(), "no DMA memory is left (%lu bytes)", qt_dma_in_use());
	qt_dma_check("the end of the run");
}
