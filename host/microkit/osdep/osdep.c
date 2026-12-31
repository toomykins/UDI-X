/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The environment's memory, events, timers, run queue, output and modules in a
 * protection domain, and the main loop. physio.c has the hardware side. The heap,
 * the timers and the run queue are those of ../../minikernel/osdep/mk_osdep.c.
 */
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "pd.h"
#include "osdep.h"
#include "mk_modules.h"

/* ---- memory ---------------------------------------------------------------- */

/* First fit in one region, from a free list in address order. Blocks are units of
 * 32 bytes with a header of one unit. Free neighbours are joined. */
#define UNIT		32UL
#define USED		0x55444955UL
#define FREE		0x46524545UL
typedef struct block {
	udi_size_t size;
	struct block *next;
	udi_size_t magic, need;
} block_t;

/* Microkit's tool sets these from the system description. */
block_t *pd_heap;
unsigned long pd_heap_size;

static block_t *free_list;
static unsigned long heap_used;
static int alloc_pending;

static void
heap_init(void)
{
	_OSDEP_ASSERT(sizeof (block_t) <= UNIT && pd_heap_size >= 2 * UNIT);
	free_list = pd_heap;
	free_list->size = pd_heap_size;
	free_list->next = NULL;
	free_list->magic = FREE;
}

void *
osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok)
{
	udi_size_t need = UNIT + ((size + UNIT - 1) & ~(UNIT - 1));
	block_t **from, *b, *rest;

	pd_point(PD_ALLOC);
	for (from = &free_list; (b = *from) != NULL && b->size < need; from = &b->next)
		;
	if (b == NULL) {
		if (sleep_ok == UDI_NOWAIT)
			return NULL;		/* the environment tries again later */
		pd_panic("the heap is full: %lu bytes wanted", (unsigned long)size);
	}
	if (b->size >= need + 2 * UNIT) {
		rest = (block_t *)((udi_size_t)b + need);
		rest->size = b->size - need;
		rest->next = b->next;
		rest->magic = FREE;
		b->size = need;
		*from = rest;
	} else {
		*from = b->next;
	}
	b->magic = USED;
	b->need = need;		/* a block can be a unit larger than that */
	heap_used += need;
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset((char *)b + UNIT, 0, size);
	return (char *)b + UNIT;
}

void
osdep_mem_free(void *mem)
{
	block_t *b, **at, *before = NULL;

	if (mem == NULL)
		return;
	pd_point(PD_FREE);
	b = (block_t *)((udi_size_t)mem - UNIT);
	_OSDEP_ASSERT(b->magic == USED);
	b->magic = FREE;
	heap_used -= b->need;
	for (at = &free_list; *at != NULL && *at < b; at = &(*at)->next)
		before = *at;
	b->next = *at;
	*at = b;
	if (b->next != NULL && (udi_size_t)b + b->size == (udi_size_t)b->next) {
		b->size += b->next->size;
		b->next = b->next->next;
	}
	if (before != NULL && (udi_size_t)before + before->size == (udi_size_t)b) {
		before->size += b->size;
		before->next = b->next;
	}
}

unsigned long osdep_heap_used(void) { return heap_used; }
void osdep_new_alloc(void) { alloc_pending = 1; }

void
_udi_get_limits_t(udi_limits_t *l)
{
	l->max_legal_alloc = 128 * 1024;
	l->max_safe_alloc = UDI_MIN_ALLOC_LIMIT;
	l->max_trace_log_formatted_len = _OSDEP_TRLOG_LIMIT;
	l->max_instance_attr_len = UDI_MIN_INSTANCE_ATTR_LIMIT;
	l->min_curtime_res = 1000000000UL / _OSDEP_CLK_TCK;
	l->min_timer_res = l->min_curtime_res;
}

/* ---- timers ---------------------------------------------------------------- */

/* env/common needs only a few: it runs all UDI timers from them. */
#define TIMERS	32
static struct {
	int used;
	unsigned long due;
	void (*fn)(void *);
	void *arg;
} timers[TIMERS];

unsigned long osdep_ticks(void) { return pd_ms(); }

unsigned long
osdep_timer_start(void (*fn)(void *), void *arg, unsigned long ticks)
{
	int i;

	for (i = 0; i < TIMERS && timers[i].used; i++)
		;
	if (i == TIMERS)
		pd_panic("more than %u timers", (unsigned)TIMERS);
	timers[i].used = 1;
	/* The current tick has begun already, so it does not count. */
	timers[i].due = osdep_ticks() + ticks + 1;
	timers[i].fn = fn;
	timers[i].arg = arg;
	return (unsigned long)i + 1;
}

void
osdep_timer_cancel(unsigned long id)
{
	if (id >= 1 && id <= TIMERS)
		timers[id - 1].used = 0;
}

static int
run_timers(void)
{
	unsigned long now = osdep_ticks();
	int i, ran = 0;

	for (i = 0; i < TIMERS; i++)
		if (timers[i].used && timers[i].due <= now) {
			timers[i].used = 0;	/* it may start again */
			timers[i].fn(timers[i].arg);
			ran = 1;
		}
	return ran;
}

/* ---- the main loop ----------------------------------------------------------- */

static udi_queue_t run_queue;
static unsigned blocked;

void
osdep_region_schedule(_udi_region_t *region)
{
	if (!region->in_sched_q) {
		region->in_sched_q = TRUE;
		UDI_ENQUEUE_TAIL(&run_queue, &region->reg_sched_link);
	}
	REGION_UNLOCK(region);
}

static int
run_regions(void)
{
	_udi_region_t *region;
	int ran = 0;

	while (!UDI_QUEUE_EMPTY(&run_queue)) {
		region = UDI_BASE_STRUCT(UDI_DEQUEUE_HEAD(&run_queue), _udi_region_t,
					 reg_sched_link);
		region->in_sched_q = FALSE;
		_udi_run_inactive_region(region);
		ran = 1;
	}
	return ran;
}

int
osdep_poll(void)
{
	int did = 0;

	if (alloc_pending) {
		alloc_pending = 0;
		while (_udi_alloc_daemon_work())
			did = 1;
	}
	did |= run_regions();
	did |= run_timers();
	did |= osdep_run_isrs();
	did |= run_regions();
	return did;
}

/* Call it when osdep_poll() has found nothing to do. */
void
osdep_idle(void)
{
	unsigned long until = PD_FOREVER;
	int i;

	for (i = 0; i < TIMERS; i++)
		if (timers[i].used && timers[i].due < until)
			until = timers[i].due;
	pd_point(PD_IDLE);
	pd_wait(until);
}

/* What the event waits for happens in the main loop, on this same thread. */
void
osdep_event_wait(osdep_event_t *event)
{
	while (!event->signalled)
		if (!osdep_poll()) {
			blocked++;
			osdep_idle();
		}
	event->signalled = 0;
}

unsigned osdep_blocked(void) { return blocked; }

/* ---- output and small library functions ---------------------------------------- */

int
osdep_printf(const char *format, ...)
{
	char text[256];
	udi_size_t n;
	va_list ap;

	va_start(ap, format);
	n = udi_vsnprintf(text, sizeof text, format, ap);	/* UDI's own conversions */
	va_end(ap);
	pd_log(text, n < sizeof text ? n : sizeof text - 1);
	return (int)n;
}

void
osdep_assert_fail(const char *what, const char *file, int line)
{
	pd_panic("udi: assertion %s failed at %s:%u", what, file, (unsigned)line);
}

void osdep_write(const char *text, udi_size_t size) { pd_log(text, size); }

void
osdep_trace(const char *text, udi_size_t size)
{
	pd_say("udi trace: ");
	pd_log(text, size);
	pd_say("\n");
}

udi_boolean_t
osdep_log(const char *text, udi_size_t size)
{
	pd_say("udi log: ");
	pd_log(text, size);
	pd_say("\n");
	return FALSE;				/* the call is complete */
}

void
__udi_assert(const char *what, const char *file, int line)
{
	osdep_assert_fail(what, file, line);
}

udi_ubit32_t
udi_strtou32(const char *s, char **end, int base)
{
	udi_ubit32_t v = 0;
	int d;

	while (*s == ' ' || *s == '\t')
		s++;
	if ((base == 0 || base == 16) && s[0] == '0' && (s[1] | 0x20) == 'x') {
		s += 2;
		base = 16;
	} else if (base == 0) {
		base = s[0] == '0' ? 8 : 10;
	}
	for (;; s++) {
		if (*s >= '0' && *s <= '9')
			d = *s - '0';
		else if ((*s | 0x20) >= 'a' && (*s | 0x20) <= 'z')
			d = (*s | 0x20) - 'a' + 10;
		else
			break;
		if (d >= base)
			break;
		v = v * (udi_ubit32_t)base + (udi_ubit32_t)d;
	}
	if (end != NULL)
		*end = (char *)s;
	return v;
}

/* ---- modules ------------------------------------------------------------------- */

void _udi_osdep_sprops_init(_udi_driver_t *driver) { (void)driver; }

void
_udi_osdep_sprops_deinit(_udi_driver_t *driver)
{
	udi_std_sprops_free(driver->drv_osinfo.sprops);
	driver->drv_osinfo.sprops = NULL;
}

/* All messages are in the property files themselves. */
_udi_std_mesgfile_t *
osdep_std_msgfile(struct _udi_driver *driver, char *name, udi_ubit32_t number)
{
	(void)driver;
	(void)name;
	(void)number;
	return NULL;
}

/* Nothing is stored between runs, so drivers use their defaults. */
udi_size_t
osdep_attr_get(udi_ubit8_t *type)
{
	*type = UDI_ATTR_NONE;
	return 0;
}

static osdep_driver_t
props(const mk_module_t *m)
{
	osdep_driver_t d;

	/* The parser reads one byte past the length: the literal's NUL. */
	d.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	_OSDEP_ASSERT(d.sprops != NULL);
	return d;
}

/* env/common calls this from _udi_MA_init. */
void
_udi_MA_osdep_init(void)
{
	(void)_udi_MA_meta_load("udi_mgmt", (udi_mei_init_t *)mk_modules[0].info,
				props(&mk_modules[0]));
}

unsigned
osdep_load(const char *name)
{
	const mk_module_t *m;
	_udi_driver_t *driver;

	for (m = mk_modules; m->is_meta || udi_strcmp(m->name, name) != 0; m++)
		if (m == mk_modules + mk_nmodules - 1)
			pd_panic("there is no driver %s", name);
	driver = _udi_MA_driver_load(m->name, (udi_init_t *)m->info, props(m));
	_OSDEP_ASSERT(driver != NULL);
	return _udi_MA_install_driver(driver);
}

void osdep_unload(const char *name) { _udi_MA_destroy_driver_by_name(name); }

unsigned
osdep_bound(const char *name)
{
	_udi_driver_t *driver = _udi_driver_lookup_by_name(name);
	udi_queue_t *e, *t;
	unsigned n = 0;

	if (driver != NULL)
		UDI_QUEUE_FOREACH(&driver->node_list, e, t)
			n++;
	return n;
}

/* The bus is the last module. Loading it binds the drivers to its devices. */
void
osdep_start(void)
{
	const mk_module_t *m;
	unsigned i;

	heap_init();
	osdep_dma_init();
	UDI_QUEUE_INIT(&run_queue);
	_udi_alloc_init();
	_udi_MA_init();
	for (i = 1; i < mk_nmodules; i++) {
		m = &mk_modules[i];
		if (!m->is_meta) {
			if (osdep_load(m->name) != UDI_OK)
				pd_panic("%s failed to install", m->name);
		} else if (_udi_MA_meta_load(m->name, (udi_mei_init_t *)m->info,
					     props(m)) == NULL) {
			pd_panic("%s failed to load", m->name);
		}
	}
	for (i = 1; i < mk_nmodules; i++)
		if (!mk_modules[i].is_meta)
			pd_say("udi: %s is bound %u times\n", mk_modules[i].name,
			       osdep_bound(mk_modules[i].name));
}
