/*
 * host/minikernel/osdep/mk_osdep.c -- the minikernel's UDI osdep, core:
 * (a) memory, (b) events, (c) timers, (h) the run queue and main loop,
 * (i) library odds, (j) output, (k) static modules, nodes, attributes.
 * The physical-I/O groups (d)-(g) are in mk_physio.c.
 *
 * Kernel services come from ../kernel/mk.h, called directly.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "mk.h"
#include "mk_udi.h"
#include "mk_modules.h"
#include "group.h"

/* ================================================== (a) memory ====== */
/*
 * One heap for everything, carved from a physically contiguous run of
 * pages.  The kernel identity-maps RAM, so any heap block is also a DMA
 * buffer whose bus address is its pointer (mk_physio.c relies on this).
 * First fit over an address-ordered free list; blocks are 32-byte units
 * with a 32-byte header; free blocks coalesce with both neighbours.
 *
 * On a PC, ISA DMA reaches only 16 MiB, and the kernel's own variables may
 * fill those. kernel.ld puts low_mem before them. Its blocks are on the same
 * list, but only allocations with a limit get them.
 */
#define HEAP_PAGES	8192			/* 32 MiB */
#define UNIT		32UL
typedef struct blk { udi_size_t size; struct blk *next; udi_size_t magic, need; } blk_t;
#define MAGIC_USED	0x55444955UL
#define MAGIC_FREE	0x46524545UL

static blk_t *free_list;
/* What was asked for. A block can be one UNIT larger if the rest was too small to
 * split off. That depends on what was freed before, so it would look like a leak. */
static udi_size_t heap_used;
static udi_size_t heap_base;
static blk_t *heap_main;	/* the first block that anything may have */
#ifndef MK_VIRT
static udi_ubit8_t low_mem[4UL << 20]
	__attribute__((section(".bss.low_mem"), aligned(MK_PAGE)));
#endif

static void
heap_init(void)
{
	free_list = mk_pages_alloc(HEAP_PAGES);
	_OSDEP_ASSERT(free_list != NULL);
	heap_base = (udi_size_t)free_list;
	free_list->size = HEAP_PAGES * MK_PAGE;
	free_list->next = NULL;
	free_list->magic = MAGIC_FREE;
	heap_main = free_list;
#ifndef MK_VIRT
	/* The kernel's image is between the two: they never coalesce. */
	free_list = (blk_t *)low_mem;
	_OSDEP_ASSERT(free_list < heap_main);
	heap_base = (udi_size_t)free_list;
	free_list->size = sizeof low_mem;
	free_list->next = heap_main;
	free_list->magic = MAGIC_FREE;
#endif
}

/* The first block's address is the heap's lowest: enough for a yes or no. */
int
mk_heap_reaches(udi_size_t limit)
{
	return limit == 0 || limit > heap_base + MK_PAGE;
}

/* `size` bytes whose payload is `align`-aligned (a power of two). */
void *
mk_heap_alloc(udi_size_t size, udi_size_t align)
{
	return mk_heap_alloc_below(size, align, 0);
}

void *
mk_heap_alloc_below(udi_size_t size, udi_size_t align, udi_size_t limit)
{
	udi_size_t need = UNIT + ((size + UNIT - 1) & ~(UNIT - 1));
	blk_t **pp, *b;

	if (align < UNIT)
		align = UNIT;
	for (pp = &free_list; (b = *pp) != NULL; pp = &b->next) {
		udi_size_t pay = (udi_size_t)b + UNIT;
		udi_size_t lead = ((pay + align - 1) & ~(align - 1)) - pay;

		if (limit == 0 && b < heap_main)
			continue;
		if (lead != 0 && lead < UNIT)	/* lead must hold a block */
			lead += align;
		if (limit != 0 && (size > limit || pay + lead > limit - size))
			break;			/* the list is in address order */
		if (b->size < lead + need)
			continue;
		if (lead) {			/* keep the lead as a free block */
			blk_t *nb = (blk_t *)((udi_size_t)b + lead);

			nb->size = b->size - lead;
			nb->next = b->next;
			b->size = lead;
			b->next = nb;
			pp = &b->next;
			b = nb;
		}
		if (b->size >= need + 2 * UNIT) {	/* split the tail off */
			blk_t *rest = (blk_t *)((udi_size_t)b + need);

			rest->size = b->size - need;
			rest->next = b->next;
			rest->magic = MAGIC_FREE;
			b->size = need;
			*pp = rest;
		} else {
			*pp = b->next;
		}
		b->magic = MAGIC_USED;
		b->need = need;
		heap_used += need;
		return (void *)((udi_size_t)b + UNIT);
	}
	return NULL;
}

void
mk_heap_free(void *p)
{
	blk_t *b = (blk_t *)((udi_size_t)p - UNIT), **pp, *prev = NULL;

	if (p == NULL)
		return;
	_OSDEP_ASSERT(b->magic == MAGIC_USED);
	b->magic = MAGIC_FREE;
	heap_used -= b->need;
	for (pp = &free_list; *pp != NULL && *pp < b; pp = &(*pp)->next)
		prev = *pp;
	b->next = *pp;
	*pp = b;
	if (b->next && (udi_size_t)b + b->size == (udi_size_t)b->next) {
		b->size += b->next->size;
		b->next = b->next->next;
	}
	if (prev && (udi_size_t)prev + prev->size == (udi_size_t)b) {
		prev->size += b->size;
		prev->next = b->next;
	}
}

udi_size_t mk_udi_heap_used(void) { return heap_used; }

void *
osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok)
{
	void *p = mk_heap_alloc(size, UNIT);

	if (p == NULL) {
		if (sleep_ok == UDI_NOWAIT)
			return NULL;		/* env queues it for later */
		mk_panic("udi: heap exhausted (%lu bytes)", (unsigned long)size);
	}
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset(p, 0, size);
	return p;
}

void osdep_mem_free(void *mem) { mk_heap_free(mem); }

static int alloc_pending;
void osdep_new_alloc(void) { alloc_pending = 1; }	/* run from the loop */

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

/* ============================================ (b) events (R3) ====== */
void
osdep_event_wait(osdep_event_t *ev)
{
	while (!ev->signalled)
		if (!mk_udi_poll())
			mk_idle();
	ev->signalled = 0;
}

/* ============================================== (c) timers ========= */
/* env/common multiplexes every UDI timer onto a few one-shots of ours. */
#define NTIMERS	32
static struct {
	int		used;
	unsigned long	due;
	void		(*fn)(void *);
	void		*arg;
} timers[NTIMERS];

unsigned long
osdep_timer_start(void (*fn)(void *), void *arg, unsigned long ticks)
{
	int i;

	for (i = 0; i < NTIMERS; i++)
		if (!timers[i].used) {
			timers[i].used = 1;
			timers[i].due = mk_ticks + ticks;
			timers[i].fn = fn;
			timers[i].arg = arg;
			return (unsigned long)i + 1;
		}
	mk_panic("udi: timer table full");
}

void
osdep_timer_cancel(unsigned long id)
{
	if (id >= 1 && id <= NTIMERS)
		timers[id - 1].used = 0;
}

static int
run_timers(void)
{
	int i, ran = 0;

	for (i = 0; i < NTIMERS; i++)
		if (timers[i].used && (long)(mk_ticks - timers[i].due) >= 0) {
			timers[i].used = 0;	/* fn usually re-arms */
			timers[i].fn(timers[i].arg);
			ran = 1;
		}
	return ran;
}

/* =================================== (h) run queue, main loop ====== */
static udi_queue_t run_q;

void
osdep_region_schedule(_udi_region_t *rgn)
{
	if (!rgn->in_sched_q) {
		rgn->in_sched_q = TRUE;
		UDI_ENQUEUE_TAIL(&run_q, &rgn->reg_sched_link);
	}
	REGION_UNLOCK(rgn);
}

static int
run_regions(void)
{
	int ran = 0;

	while (!UDI_QUEUE_EMPTY(&run_q)) {
		_udi_region_t *rgn = UDI_BASE_STRUCT(UDI_DEQUEUE_HEAD(&run_q),
						     _udi_region_t, reg_sched_link);

		rgn->in_sched_q = FALSE;
		_udi_run_inactive_region(rgn);
		ran = 1;
	}
	return ran;
}

int
mk_udi_poll(void)
{
	int did = 0;

	if (alloc_pending) {
		alloc_pending = 0;
		while (_udi_alloc_daemon_work())
			did = 1;
	}
	did |= run_regions();
	did |= run_timers();
	did |= mk_udi_run_isrs();	/* mk_physio.c */
	did |= run_regions();
	return did;
}

void
mk_udi_run(unsigned long ms)
{
	unsigned long end = mk_ticks + ms;

	while ((long)(mk_ticks - end) < 0)
		if (!mk_udi_poll())
			mk_idle();
}

/* When the host does not run QEMU for 50 ms, the clock jumps by 50 and one pass
 * can be all that mk_udi_run(50) does. Here each millisecond has a pass. */
void
mk_udi_work(unsigned long ms)
{
	unsigned long end = mk_ticks_run + ms;

	while ((long)(mk_ticks_run - end) < 0)
		if (!mk_udi_poll())
			mk_idle();
}

/* ======================================== (i) library odds ========= */
udi_ubit32_t
udi_strtou32(const char *s, char **endptr, int base)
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
	if (endptr)
		*endptr = (char *)s;
	return v;
}

void
__udi_assert(const char *expr, const char *file, int line)
{
	osdep_assert_fail(expr, file, line);
}

/* ================================================ (j) output ======= */
int
osdep_printf(const char *fmt, ...)
{
	char buf[256];
	va_list ap;
	udi_size_t n;

	va_start(ap, fmt);
	n = udi_vsnprintf(buf, sizeof buf, fmt, ap);	/* UDI's own % set */
	va_end(ap);
	mk_write(buf, n < sizeof buf ? n : sizeof buf - 1);
	return (int)n;
}

void
osdep_assert_fail(const char *expr, const char *file, int line)
{
	mk_panic("udi: assertion %s failed at %s:%d", expr, file, line);
}

void osdep_write(const char *str, udi_size_t len) { mk_write(str, len); }

udi_boolean_t
osdep_log_data(char *buf, udi_size_t len, struct _udi_cb *cb)
{
	(void)cb;
	mk_write("udi log: ", 9);
	mk_write(buf, len);
	mk_write("\n", 1);
	return 0;				/* complete the log call now */
}

/* ===================== (k) static modules, nodes, attributes ======= */
void _udi_osdep_sprops_init(_udi_driver_t *drv) { (void)drv; }

_udi_std_mesgfile_t *
osdep_get_std_msgfile(struct _udi_driver *drv, char *name, udi_ubit32_t num)
{
	(void)drv; (void)name; (void)num;
	return NULL;			/* no localised message files */
}

void
_udi_osdep_sprops_deinit(_udi_driver_t *drv)
{
	udi_std_sprops_free(drv->drv_osinfo.sprops);
	drv->drv_osinfo.sprops = NULL;
}

/*
 * Custom parameters. There is no persistent attribute store, so driver
 * defaults apply, except to these: an ISA device's interrupt lines and DMA
 * channels are the bus's to say, as no enumeration attribute has them.
 */
udi_size_t
osdep_instance_attr_get(struct _udi_dev_node *node, const char *name,
			void *value, udi_size_t length, udi_ubit8_t *type)
{
	int bdf = mk_udi_node_bdf(node), i, n, v = -1;
	const mk_pci_dev_t *d = bdf < 0 ? NULL : mk_pci_find((mk_u32)bdf);
	udi_ubit32_t answer;

	*type = UDI_ATTR_NONE;			/* set even on lookup failure */
	if (d == NULL || d->isa == NULL || length < sizeof (udi_ubit32_t) ||
	    udi_strlen(name) != 9)
		return 0;
	n = name[8] - '0';
	if (udi_strncmp(name, "%isa_irq", 8) == 0) {
		if (n >= 0 && n < MK_ISA_IRQS && d->isa->irq[n] != 0)
			v = d->isa->irq[n];
	} else if (udi_strncmp(name, "%isa_dma", 8) == 0 && n >= 0) {
		for (i = 0; i < 8 && v < 0; i++)	/* the nth channel */
			if ((d->isa->dma >> i & 1) && n-- == 0)
				v = i;
	}
	if (v < 0)
		return 0;
	answer = (udi_ubit32_t)v;
	udi_memcpy(value, &answer, sizeof answer);
	*type = UDI_ATTR_UBIT32;
	return sizeof (udi_ubit32_t);
}

static _OSDEP_DRIVER_T
props(const mk_module_t *m)
{
	_OSDEP_DRIVER_T d;

	/* The parser reads one byte past len: the literal's NUL. */
	d.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len,
					NULL);
	_OSDEP_ASSERT(d.sprops != NULL);
	return d;
}

/* env/common calls this from _udi_MA_init: load the env module "udi". */
void
_udi_MA_osdep_init(void)
{
	_OSDEP_ASSERT(mk_nmodules > 0 && udi_strcmp(mk_modules[0].name, "udi") == 0);
	(void)_udi_MA_meta_load("udi_mgmt", (udi_mei_init_t *)mk_modules[0].info,
				props(&mk_modules[0]));
}

/*
 * Load every linked module in table order (metas, then mappers, then
 * drivers).  Installing a driver binds it to every node it matches and
 * returns when those binds are done; the PCI bridge mapper is installed
 * first and enumerates every PCI function.
 *
 * scsimap and udi_sd match the same SCSI devices, so a boot gets one of
 * them. The firmware's VGA and IDE functions are present on unrelated
 * boots too. Load their drivers only for the corresponding tests.
 *
 * A drop-in group also gets its own modules, and those it names in `use'.
 * It loses those in `skip', and an ordinary module that has the name of one
 * of its own.
 */
static int
selected(const mk_module_t *m)
{
	const mk_group_t *g = mk_group();
	const char *name = m->name;
	unsigned int i;

	if (m->groups != NULL)
		return g != NULL && mk_word_in(g->name, m->groups);
	if (g != NULL && !m->is_meta) {
		if (mk_word_in(name, g->skip))
			return 0;
		for (i = 0; i < mk_nmodules; i++)
			if (mk_modules[i].groups != NULL &&
			    udi_strcmp(mk_modules[i].name, name) == 0 &&
			    selected(&mk_modules[i]))
				return 0;
		if (mk_word_in(name, g->use))
			return 1;
	}
	if (udi_strcmp(name, "plat_map") == 0)
		return g != NULL && (g->compatible != NULL || mk_plat_dev(0) != NULL);
	if (udi_strcmp(name, "scsimap") == 0)
		return !mk_partition_boot();
	if (udi_strcmp(name, "udi_sd") == 0)
		return mk_partition_boot();
	if (udi_strcmp(name, "bochsfb") == 0)
		return mk_bochs_boot();
	if (udi_strcmp(name, "udi_ata") == 0 || udi_strcmp(name, "scsimap_cd") == 0)
		return mk_ata_boot();
	return 1;
}

/* A misspelt name in a group's lists must not go unnoticed. */
static void
check_names(const char *list)
{
	const char *end;
	unsigned int i;

	for (; list != NULL && *list; list = *end ? end + 1 : end) {
		for (end = list; *end && *end != ' '; end++)
			;
		for (i = 0; i < mk_nmodules; i++)
			if (mk_modules[i].groups == NULL && !mk_modules[i].is_meta &&
			    udi_strlen(mk_modules[i].name) == (udi_size_t)(end - list) &&
			    udi_memcmp(mk_modules[i].name, list, (udi_size_t)(end - list)) == 0)
				break;
		if (i == mk_nmodules)
			mk_panic("group %s: no module named in \"%s\"", mk_group()->name, list);
	}
}

/* Give the bridge's children the attributes that the group has for them. No
 * driver is loaded yet that could bind to them. */
static void
describe(_udi_driver_t *bridge)
{
	const mk_attr_t *a = mk_group() != NULL ? mk_group()->attrs : NULL;
	udi_queue_t *e, *t, *e2, *t2;
	const mk_pci_dev_t *d;
	_udi_dev_node_t *child;
	int found;

	for (; a != NULL && a->name != NULL; a++) {
		found = 0;
		UDI_QUEUE_FOREACH(&bridge->node_list, e, t)
			UDI_QUEUE_FOREACH(&UDI_BASE_STRUCT(e, _udi_dev_node_t,
					  drv_node_list)->child_list, e2, t2) {
				child = UDI_BASE_STRUCT(e2, _udi_dev_node_t, sibling);
				d = mk_pci_find((mk_u32)mk_udi_node_bdf(child));
				if (d == NULL || d->vendor != a->vendor ||
				    d->device != a->device)
					continue;
				found = 1;
				_OSDEP_ASSERT(_udi_instance_attr_set(child, a->name,
						a->value, udi_strlen(a->value) + 1,
						UDI_ATTR_STRING, FALSE) == UDI_OK);
			}
		if (!found)
			mk_panic("group %s: no device %04x:%04x for %s", mk_group()->name,
				 a->vendor, a->device, a->name);
	}
}

int
mk_udi_start(void)
{
	unsigned int i;

	if (mk_group() != NULL) {
		check_names(mk_group()->use);
		check_names(mk_group()->skip);
	}
	heap_init();
	UDI_QUEUE_INIT(&run_q);
	_udi_alloc_init();
	_udi_MA_init();
	for (i = 1; i < mk_nmodules; i++) {
		const mk_module_t *m = &mk_modules[i];

		if (!selected(m))
			continue;
		if (m->is_meta) {
			if (_udi_MA_meta_load(m->name, (udi_mei_init_t *)m->info,
					      props(m)) == NULL)
				return -1;
		} else {
			_udi_driver_t *drv = _udi_MA_driver_load(m->name,
					(udi_init_t *)m->info, props(m));

			if (drv == NULL || _udi_MA_install_driver(drv) != UDI_OK) {
				mk_printf("udi: %s failed to install\n", m->name);
				/* A group may test what a driver refuses. The
				 * agent has unloaded it. */
				if (mk_group() == NULL)
					return -1;
			} else if (udi_strcmp(m->name, "brdg_map") == 0) {
				describe(drv);
			}
		}
	}
	return 0;
}

/* ---- group.h: driver instances ---- */
unsigned
mk_load(const char *name)
{
	const mk_group_t *g = mk_group();
	const mk_module_t *m = mk_modules;
	_udi_driver_t *drv;
	/* A group can keep a driver out of the start to load it itself. */
	int skipped = g != NULL && mk_word_in(name, g->skip);

	while (m->is_meta || udi_strcmp(m->name, name) != 0 ||
	       !(selected(m) || (skipped && m->groups == NULL)))
		if (++m == mk_modules + mk_nmodules)
			return MK_NO_MODULE;
	drv = _udi_MA_driver_load(m->name, (udi_init_t *)m->info, props(m));
	return drv != NULL ? _udi_MA_install_driver(drv) : MK_NO_MODULE;
}

int
mk_bound(const char *driver)
{
	_udi_driver_t *drv = _udi_driver_lookup_by_name(driver);
	udi_queue_t *e, *t;
	int n = 0;

	if (drv != NULL)
		UDI_QUEUE_FOREACH(&drv->node_list, e, t)
			n++;
	return n;
}

extern void _udi_MA_unbind(_udi_dev_node_t *, _udi_generic_call_t *, void *);
static int unbinding;
static void unbound(void *arg) { (void)arg; unbinding = 0; }
int mk_unbind_done(void) { return !unbinding; }

int
mk_unbind_start(const char *driver)
{
	if (mk_bound(driver) == 0 || unbinding)
		return 0;
	unbinding = 1;
	_udi_MA_unbind(UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(
			&_udi_driver_lookup_by_name(driver)->node_list),
			_udi_dev_node_t, drv_node_list), unbound, NULL);
	return 1;
}

static void
print_place(int bdf)
{
	const mk_pci_dev_t *d = mk_pci_find((mk_u32)bdf);

	if (mk_plat_find((mk_u32)bdf) != NULL)
		mk_printf("plat %s", mk_plat_find((mk_u32)bdf)->name);
	else if (d != NULL && d->isa != NULL)
		mk_printf("isa %04x:%04x", d->vendor, d->device);
	else
		mk_printf("pci %02x:%02x.%x", bdf >> 8, (bdf >> 3) & 31, bdf & 7);
}

/* Boot log: every driver and the nodes it is bound to. */
void
mk_udi_report(void)
{
	unsigned int i;

	for (i = 0; i < mk_nmodules; i++) {
		_udi_driver_t *drv;
		udi_queue_t *e, *t;
		unsigned int k = 0;

		if (mk_modules[i].is_meta || !selected(&mk_modules[i]) ||
		    (drv = _udi_driver_lookup_by_name(mk_modules[i].name)) == NULL)
			continue;
		UDI_QUEUE_FOREACH(&drv->node_list, e, t) {
			_udi_dev_node_t *n = UDI_BASE_STRUCT(e, _udi_dev_node_t,
							     drv_node_list);
			_udi_dev_node_t *p = n->parent_node;

			mk_printf("udi: bound %-12s #%u", drv->drv_name, k++);
			if (mk_udi_node_bdf(n) >= 0) {
				mk_printf(" to ");
				print_place(mk_udi_node_bdf(n));
			} else if (p != NULL && mk_udi_node_bdf(p) >= 0) {
				mk_printf(" (child of ");
				print_place(mk_udi_node_bdf(p));
				mk_printf(")");
			}
			mk_printf("\n");
		}
	}
}
