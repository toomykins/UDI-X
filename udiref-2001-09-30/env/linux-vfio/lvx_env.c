/*
 * env/linux-vfio/lvx_env.c -- env core of the linux-vfio UDI environment:
 * memory (a), concurrency (b), time and timers (c), scheduling (h), the
 * little libc env/common lacks (i), debug and log (j), and module loading,
 * static properties and instance attributes (k).  PIO is lvx_pio.c, DMA lvx_dma.c, interrupts and PCI
 * enumeration lvx_bridge.c.
 *
 * C90, freestanding: OS services come from lvx_host_* (lvx_backend.h).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "lvx_core.h"

/* ================================================================ (a) */

/*
 * Every block carries its size, so the tests can watch the live total.
 * The header is two longs (or a double): blocks stay aligned for any
 * env/common structure.
 */
typedef union {
	struct {
		unsigned long size;
		unsigned long magic;
	} h;
	double align_d;
	void *align_p;
} lvx_hdr_t;

#define LVX_HEAP_MAGIC	0x4c56584dUL	/* "LVXM" */
#define LVX_HEAP_DEAD	0x44454144UL	/* "DEAD" */

static unsigned long heap_live;

void *
lvx_mem_alloc(udi_size_t size, int flags, int sleep_ok)
{
	lvx_hdr_t *h = lvx_host_alloc(sizeof (lvx_hdr_t) + size);

	if (h == NULL) {
		if (sleep_ok == UDI_NOWAIT)
			return NULL;	/* the caller queues to the alloc daemon */
		/* R5: a UDI_WAITOK allocation must never return NULL */
		lvx_printf("linux-vfio: out of memory (%u bytes)\n",
			   (udi_ubit32_t)size);
		lvx_host_abort();
	}
	h->h.size = size;
	h->h.magic = LVX_HEAP_MAGIC;
	heap_live += size;
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset(h + 1, 0, size);
	return h + 1;
}

void
lvx_mem_free(void *p)
{
	lvx_hdr_t *h;

	if (p == NULL)
		return;
	h = (lvx_hdr_t *)p - 1;
	if (h->h.magic != LVX_HEAP_MAGIC)
		lvx_assert_fail("heap block magic", __FILE__, __LINE__);
	h->h.magic = LVX_HEAP_DEAD;
	heap_live -= h->h.size;
	lvx_host_free(h);
}

unsigned long
lvx_heap_live(void)
{
	return heap_live;
}

static int alloc_pending;

void
lvx_alloc_kick(void)
{
	alloc_pending = 1;
}

void
_udi_get_limits_t(udi_limits_t *l)
{
	l->max_legal_alloc = 1024UL * 1024UL;
	l->max_safe_alloc = 64UL * 1024UL;
	l->max_trace_log_formatted_len = 512;
	l->max_instance_attr_len = 256;
	l->min_curtime_res = 1000000;	/* 1 ms ticks, in ns */
	l->min_timer_res = 1000000;
}

/* ================================================================ (b) */

void
lvx_lock_init(lvx_lock_t *l)
{
	l->owned = 0;
}

void
lvx_lock_take(lvx_lock_t *l)
{
	if (l->owned)
		lvx_assert_fail("lock taken twice (one thread: a deadlock)",
				__FILE__, __LINE__);
	l->owned = 1;
}

void
lvx_lock_give(lvx_lock_t *l)
{
	if (!l->owned)
		lvx_assert_fail("free lock released", __FILE__, __LINE__);
	l->owned = 0;
}

/*
 * R3: the six blocking waits of env/common.  The work that sets the event
 * runs on this same thread, so pump the main loop until it is set.  The
 * wait is bounded per round so a missed wakeup costs a second, not a
 * hang, and a stuck wait is reported.
 */
void
lvx_event_wait(lvx_event_t *ev)
{
	unsigned long start = lvx_host_now_ms();
	int warned = 0;
	long ms;

	while (!ev->set) {
		if (lvx_env_poll())
			continue;
		if (ev->set)
			break;
		ms = lvx_env_next_ms();
		if (ms < 0 || ms > 1000)
			ms = 1000;
		lvx_host_wait(ms);
		if (!warned && lvx_host_now_ms() - start > 30000UL) {
			lvx_printf("linux-vfio: an env wait has not been "
				   "satisfied for 30 s (deadlock?)\n");
			warned = 1;
		}
	}
	ev->set = 0;
}

/* ================================================================ (c) */

unsigned long
lvx_ticks(void)
{
	return lvx_host_now_ms();
}

/* One-shot timers, a list sorted by deadline.  Ids are never reused. */
typedef struct lvx_tmr {
	struct lvx_tmr *next;
	unsigned long id;
	unsigned long due;
	void (*fn)(void *);
	void *arg;
} lvx_tmr_t;

static lvx_tmr_t *tmr_head;
static unsigned long tmr_seq;

#define TIME_BEFORE(a, b)	((long)((a) - (b)) < 0)

unsigned long
lvx_timer_start(void (*fn)(void *), void *arg, unsigned long ticks)
{
	lvx_tmr_t *t = lvx_mem_alloc(sizeof *t, 0, UDI_WAITOK);
	lvx_tmr_t **pp;

	if (++tmr_seq == 0)
		tmr_seq = 1;
	t->id = tmr_seq;
	t->due = lvx_ticks() + ticks;
	t->fn = fn;
	t->arg = arg;
	for (pp = &tmr_head; *pp != NULL && !TIME_BEFORE(t->due, (*pp)->due);
	     pp = &(*pp)->next)
		;
	t->next = *pp;
	*pp = t;
	return t->id;
}

void
lvx_timer_cancel(unsigned long id)
{
	lvx_tmr_t **pp, *t;

	for (pp = &tmr_head; (t = *pp) != NULL; pp = &t->next)
		if (t->id == id) {
			*pp = t->next;
			lvx_mem_free(t);
			return;
		}
}

static int
run_timers(void)
{
	unsigned long now = lvx_ticks();
	void (*fn)(void *);
	void *arg;
	lvx_tmr_t *t;
	int did = 0;

	while ((t = tmr_head) != NULL && !TIME_BEFORE(now, t->due)) {
		tmr_head = t->next;
		fn = t->fn;
		arg = t->arg;
		lvx_mem_free(t);	/* fn may start timers: unlink first */
		fn(arg);
		did = 1;
	}
	return did;
}

/* ================================================================ (h) */

static udi_queue_t runq;
static int runq_ready;

static void
runq_init(void)
{
	if (!runq_ready) {
		UDI_QUEUE_INIT(&runq);
		runq_ready = 1;
	}
}

/* Called with the region lock held; must release it. */
void
lvx_region_schedule(_udi_region_t *rgn)
{
	runq_init();
	rgn->in_sched_q = TRUE;
	UDI_ENQUEUE_TAIL(&runq, &rgn->reg_sched_link);
	REGION_UNLOCK(rgn);
}

int
lvx_env_poll(void)
{
	udi_queue_t *el;
	_udi_region_t *rgn;
	int did;

	runq_init();
	did = run_timers();
	while (!UDI_QUEUE_EMPTY(&runq)) {
		el = UDI_DEQUEUE_HEAD(&runq);
		rgn = UDI_BASE_STRUCT(el, _udi_region_t, reg_sched_link);
		rgn->in_sched_q = FALSE;
		_udi_run_inactive_region(rgn);
		did = 1;
	}
	if (alloc_pending) {
		alloc_pending = 0;
		while (_udi_alloc_daemon_work())
			;
		did = 1;
	}
	if (lvx_irq_poll())
		did = 1;
	return did;
}

long
lvx_env_next_ms(void)
{
	long ms = -1;

	runq_init();
	if (!UDI_QUEUE_EMPTY(&runq) || alloc_pending)
		return 0;
	if (tmr_head != NULL) {
		ms = (long)(tmr_head->due - lvx_ticks());
		if (ms < 0)
			ms = 0;
	}
	if (lvx_irq_polling() && (ms < 0 || ms > 1))
		ms = 1;			/* a polled ISR: run it every ms */
	return ms;
}

/* ================================================================ (i) */

void
__udi_assert(const char *expr, const char *file, int line)
{
	lvx_assert_fail(expr, file, line);
}

static int
digit_val(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'z')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'Z')
		return c - 'A' + 10;
	return 99;
}

/* UDI Core Spec udi_strtou32: base 0 (prefix decides), 2..36. */
udi_ubit32_t
udi_strtou32(const char *s, char **endptr, int base)
{
	const char *p = s, *digits;
	udi_ubit32_t v = 0;
	int d, neg = 0;

	while (*p == ' ' || *p == '\t' || *p == '\n')
		p++;
	if (*p == '+' || *p == '-')
		neg = *p++ == '-';
	if ((base == 0 || base == 16) && p[0] == '0' &&
	    (p[1] == 'x' || p[1] == 'X') && digit_val(p[2]) < 16) {
		p += 2;
		base = 16;
	} else if (base == 0) {
		base = p[0] == '0' ? 8 : 10;
	}
	digits = p;
	while ((d = digit_val(*p)) < base) {
		v = v * (udi_ubit32_t)base + (udi_ubit32_t)d;
		p++;
	}
	if (endptr != NULL)
		*endptr = (char *)(p == digits ? s : p);
	return neg ? (udi_ubit32_t)0 - v : v;
}

/* ================================================================ (j) */

int
lvx_printf(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	udi_size_t n;

	va_start(ap, fmt);
	n = udi_vsnprintf(buf, sizeof buf, fmt, ap);
	va_end(ap);
	if (n > sizeof buf - 1)
		n = sizeof buf - 1;
	lvx_host_log(buf, n);
	return (int)n;
}

void
lvx_assert_fail(const char *expr, const char *file, int line)
{
	lvx_printf("linux-vfio: assertion failed: %s (%s:%d)\n", expr, file,
		   line);
	lvx_env_quiesce();	/* no DMA into memory that is going away */
	lvx_host_abort();
}

void
lvx_debug_break(void)
{
	lvx_printf("linux-vfio: udi_debug_break\n");
}

void
lvx_log_write(const char *str, udi_size_t len)
{
	lvx_host_log(str, len);
}

/* udi_log_write: print it; 0 lets env/common complete the callback. */
int
lvx_log_data(char *buf, udi_size_t len, struct _udi_cb *cb)
{
	(void)cb;
	lvx_host_log(buf, len);
	if (len == 0 || buf[len - 1] != '\n')
		lvx_host_log("\n", 1);
	return 0;
}

/* ================================================================ (k) */

static const lvx_module_t *env_mod;	/* the "udi" module, for the MA */

static lvx_driver_t
module_info(const lvx_module_t *m)
{
	lvx_driver_t d;

	/* udi_std_sprops_parse copies the text; it reads one byte past
	 * sprops_len, which the generated literal's own NUL provides. */
	d.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len,
					NULL);
	_OSDEP_ASSERT(d.sprops != NULL);
	d.sprops->is_meta = m->is_meta ? TRUE : FALSE;
	return d;
}

/* From _udi_MA_init: the management meta is part of the env. */
void
_udi_MA_osdep_init(void)
{
	extern udi_mei_init_t udi_meta_info;	/* meta/mgmt */

	(void)_udi_MA_meta_load("udi_mgmt", &udi_meta_info,
				module_info(env_mod));
}

void
_udi_osdep_sprops_init(_udi_driver_t *drv)
{
	(void)drv;
}

void
_udi_osdep_sprops_deinit(_udi_driver_t *drv)
{
	if (drv->drv_osinfo.sprops != NULL)
		udi_std_sprops_free(drv->drv_osinfo.sprops);
	drv->drv_osinfo.sprops = NULL;
}

/* Localised message files: none in this env (the defaults are used). */
_udi_std_mesgfile_t *
lvx_get_msgfile(struct _udi_driver *drv, char *name, udi_ubit32_t num)
{
	(void)drv;
	(void)name;
	(void)num;
	return NULL;
}

/*
 * Persistent ("%") and private ("@") instance attributes the env cannot
 * serve itself.  Kept in memory for the life of the process: a driver's
 * own writes read back, and the first read of each gets "none", so the
 * driver uses its default.
 */
#define LVX_NATTR	32
#define LVX_ATTR_NAME	32
#define LVX_ATTR_VAL	64
static struct {
	_udi_dev_node_t *node;
	char name[LVX_ATTR_NAME];
	udi_ubit8_t val[LVX_ATTR_VAL];
	udi_size_t len;
	udi_ubit8_t type;
} attrs[LVX_NATTR];

static int
attr_find(_udi_dev_node_t *node, const char *name)
{
	int i;

	for (i = 0; i < LVX_NATTR; i++)
		if (attrs[i].node == node &&
		    udi_strcmp(attrs[i].name, name) == 0)
			return i;
	return -1;
}

udi_size_t
lvx_attr_get(_udi_dev_node_t *node, const char *name, void *value,
	     udi_size_t length, udi_ubit8_t *type)
{
	int i = attr_find(node, name);

	if (i < 0) {
		*type = UDI_ATTR_NONE;
		return 0;
	}
	*type = attrs[i].type;
	if (length > attrs[i].len)
		length = attrs[i].len;
	udi_memcpy(value, attrs[i].val, length);
	return attrs[i].len;
}

udi_status_t
lvx_attr_set(_udi_dev_node_t *node, const char *name, const void *value,
	     udi_size_t length, udi_ubit8_t type)
{
	int i = attr_find(node, name);

	if (udi_strlen(name) >= LVX_ATTR_NAME || length > LVX_ATTR_VAL)
		return UDI_STAT_NOT_SUPPORTED;
	if (i < 0)
		for (i = 0; i < LVX_NATTR && attrs[i].node != NULL; i++)
			;
	if (i >= LVX_NATTR)
		return UDI_STAT_RESOURCE_UNAVAIL;
	attrs[i].node = node;
	udi_strcpy(attrs[i].name, name);
	udi_memcpy(attrs[i].val, value, length);
	attrs[i].len = length;
	attrs[i].type = type;
	return UDI_OK;
}

/*
 * Load every module of the stack, in table order, and bind.  The first
 * module is the env's own ("udi"); _udi_MA_init calls back
 * _udi_MA_osdep_init, which needs it.  _udi_MA_install_driver blocks
 * (pumping the loop) until each driver's matching nodes are bound.
 */
int
lvx_env_start(const lvx_module_t *mods, unsigned int n)
{
	unsigned int i;
	_udi_driver_t *drv;
	udi_status_t st;

	if (n == 0 || mods[0].is_meta == 0 ||
	    udi_strcmp(mods[0].name, "udi") != 0) {
		lvx_printf("linux-vfio: the module table must start with "
			   "the env module \"udi\"\n");
		return -1;
	}
	runq_init();
	env_mod = &mods[0];
	_udi_alloc_init();
	_udi_MA_init();
	for (i = 1; i < n; i++) {
		if (mods[i].is_meta) {
			if (_udi_MA_meta_load(mods[i].name, mods[i].info,
					      module_info(&mods[i])) == NULL) {
				lvx_printf("linux-vfio: meta %s failed to "
					   "load\n", mods[i].name);
				return -1;
			}
			continue;
		}
		drv = _udi_MA_driver_load(mods[i].name, mods[i].info,
					  module_info(&mods[i]));
		if (drv == NULL) {
			lvx_printf("linux-vfio: driver %s failed to load\n",
				   mods[i].name);
			return -1;
		}
		st = _udi_MA_install_driver(drv);
		if (st != UDI_OK) {
			lvx_printf("linux-vfio: driver %s: install status "
				   "%d\n", mods[i].name, (udi_sbit32_t)st);
			return -1;
		}
	}
	return 0;
}
