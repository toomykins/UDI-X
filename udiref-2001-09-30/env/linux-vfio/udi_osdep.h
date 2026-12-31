/*
 * env/linux-vfio/udi_osdep.h -- OS-dependent definitions of the
 * linux-vfio UDI environment: a Linux user process that owns one or more
 * PCI functions through vfio-pci and runs unmodified UDI drivers on them.
 *
 * Written independently of other environments.  Included by env/common/udi_env.h BEFORE
 * udi_osdep_defaults.h, so everything here overrides a default.
 *
 * Language: strict ISO C90 (this header and the env core are built with
 * -std=c90 -pedantic -ffreestanding).  No libc header is included here:
 * everything OS-side goes through lvx_host.h / lvx_backend.h.
 *
 * Execution model: ONE thread.  The process main loop (lvx_loop.c) waits
 * in epoll for IRQ eventfds, a deadline and class-adapter fds (TAP), and
 * runs the env (timers, region run queue, alloc daemon) between waits.
 * So locks and atomics are bookkeeping (R2), and _OSDEP_EVENT_WAIT pumps
 * that same loop (R3).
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
#ifndef LVX_UDI_OSDEP_H
#define LVX_UDI_OSDEP_H

#define _UDI_PHYSIO_SUPPORTED 1

struct _udi_driver;
struct _udi_dev_node;
struct _udi_region;
struct _udi_cb;
struct _udi_dma_handle;
struct _udi_alloc_marshal;
struct _udi_std_sprops;

/* ------------------------------------------------------ (j) debug, log */
int lvx_printf(const char *fmt, ...);
void lvx_assert_fail(const char *expr, const char *file, int line)
	__attribute__((noreturn));
void lvx_debug_break(void);
void lvx_log_write(const char *str, udi_size_t len);
int lvx_log_data(char *buf, udi_size_t len, struct _udi_cb *cb);

#define _OSDEP_PRINTF			lvx_printf
#define _OSDEP_ASSERT(e) \
	((e) ? (void)0 : lvx_assert_fail(#e, __FILE__, __LINE__))
#define _OSDEP_DEBUG_BREAK		lvx_debug_break()
#define _OSDEP_WRITE_DEBUG(s, n)	lvx_log_write((s), (n))
#define _OSDEP_TRACE_DATA(s, n)		lvx_log_write((s), (n))
#define _OSDEP_LOG_DATA(b, n, cb)	lvx_log_data((b), (n), (cb))

/* ------------------------------------------------- (b) concurrency */
/*
 * One thread: a lock cannot be contended.  `owned' catches a recursive
 * acquisition (a real bug on any threaded host) and an unlock of a free
 * lock.
 */
typedef struct {
	int owned;
} lvx_lock_t;
void lvx_lock_init(lvx_lock_t *l);
void lvx_lock_take(lvx_lock_t *l);
void lvx_lock_give(lvx_lock_t *l);

#define _OSDEP_MUTEX_T			lvx_lock_t
#define _OSDEP_MUTEX_INIT(m, name)	lvx_lock_init(m)
#define _OSDEP_MUTEX_DEINIT(m)		((void)(m))
#define _OSDEP_MUTEX_LOCK(m)		lvx_lock_take(m)
#define _OSDEP_MUTEX_UNLOCK(m)		lvx_lock_give(m)

/*
 * Binary event.  Every caller passes a pointer.  WAIT pumps the main loop
 * (timers, run queue, alloc daemon, IRQs, fds) until the event is set, and
 * consumes it.  A SIGNAL before the WAIT is kept.
 */
typedef struct {
	int set;
} lvx_event_t;
void lvx_event_wait(lvx_event_t *ev);

#define _OSDEP_EVENT_T			lvx_event_t
#define _OSDEP_EVENT_INIT(ev)		((ev)->set = 0)
#define _OSDEP_EVENT_DEINIT(ev)		((void)(ev))
#define _OSDEP_EVENT_SIGNAL(ev)		((ev)->set = 1)
#define _OSDEP_EVENT_WAIT(ev)		lvx_event_wait(ev)

#define _OSDEP_ATOMIC_INT_T		long
#define _OSDEP_ATOMIC_INT_INIT(p, v)	(*(p) = (v))
#define _OSDEP_ATOMIC_INT_DEINIT(p)	((void)(p))
#define _OSDEP_ATOMIC_INT_READ(p)	(*(p))
#define _OSDEP_ATOMIC_INT_INCR(p)	(++*(p))
#define _OSDEP_ATOMIC_INT_DECR(p)	(--*(p))

/* ------------------------------------------------------ (a) memory */
void *lvx_mem_alloc(udi_size_t size, int flags, int sleep_ok);
void lvx_mem_free(void *p);
void lvx_alloc_kick(void);
#define _OSDEP_MEM_ALLOC(size, flags, sleep_ok) \
	lvx_mem_alloc((size), (flags), (sleep_ok))
#define _OSDEP_MEM_FREE(p)		lvx_mem_free(p)
/* Deferred allocations: the main loop drains the alloc daemon, never the
 * caller's stack. */
#define _OSDEP_NEW_ALLOC()		lvx_alloc_kick()

/* -------------------------------------------------- (h) scheduling */
void lvx_region_schedule(struct _udi_region *rgn);	/* unlocks rgn */
#define _OSDEP_REGION_SCHEDULE(rgn)	lvx_region_schedule(rgn)

/* ------------------------------------------------- (c) time, timers */
/*
 * Ticks are milliseconds of CLOCK_MONOTONIC.  The env truncates them to
 * 32 bits in places (wrap after 49 days); its unsigned subtraction copes.
 * The heartbeat thresholds are the defaults' 20 ms and 1 s.
 */
#define _OSDEP_CLK_TCK			1000
#define _OSDEP_SHORT_TIMER_THRESHOLD	20
#define _OSDEP_LONG_TIMER_THRESHOLD	1000
unsigned long lvx_ticks(void);
#define _OSDEP_CURR_TIME_IN_TICKS	lvx_ticks()
#define _OSDEP_GET_CURRENT_TIME(t)	((t) = lvx_ticks())
/* Round up: a UDI timer may fire late, never early. */
#define _OSDEP_TIME_T_TO_TICKS(tt) \
	((unsigned long)(tt).seconds * 1000UL + \
	 ((unsigned long)(tt).nanoseconds + 999999UL) / 1000000UL)

#define _OSDEP_TIMER_T			unsigned long	/* an id, not a ptr */
unsigned long lvx_timer_start(void (*fn)(void *), void *arg,
			      unsigned long ticks);
void lvx_timer_cancel(unsigned long id);
#define _OSDEP_TIMER_START(fn, arg, ticks, repeat) \
	lvx_timer_start((void (*)(void *))(fn), (void *)(arg), (ticks))
#define _OSDEP_TIMER_CANCEL(fn, arg, id)	lvx_timer_cancel(id)
#define _OSDEP_TIMER_CANCEL_SAFE	1

/* -------------------------------------------------------------- (d) PIO */
#define _OSDEP_HOST_IS_BIG_ENDIAN	0	/* x86 / x86_64 hosts only */
#define _OSDEP_BIG_ENDIAN		0

/* Per-mapping OS data (pio->pio_osinfo). */
typedef struct {
	int dev;			/* index in the env's device table */
	unsigned int region;		/* backend region: BAR 0-5, 7 = cfg */
	unsigned long base;		/* region offset of pio->offset     */
	volatile unsigned char *va;	/* mmap'ed BAR + base, else NULL    */
	int oob_warned;			/* out-of-mapping access logged     */
} lvx_pio_t;
#define _OSDEP_PIO_T			lvx_pio_t

void lvx_get_pio_mapping(void *pio, struct _udi_dev_node *node);
void lvx_release_pio_mapping(void *pio);
void lvx_udelay(udi_ubit32_t usec);
void lvx_pio_fence(void);
#define _OSDEP_GET_PIO_MAPPING(pio, node)	lvx_get_pio_mapping((pio), (node))
#define _OSDEP_RELEASE_PIO_MAPPING(pio)		lvx_release_pio_mapping(pio)
#define _OSDEP_PIO_DELAY(us)			lvx_udelay(us)
#define _OSDEP_PIO_BARRIER(pio, op)		lvx_pio_fence()
#define _OSDEP_PIO_SYNC(pio, sz, op)		lvx_pio_fence()
#define _OSDEP_PIO_SYNC_OUT(pio, sz, op)	lvx_pio_fence()

/* -------------------------------------------------------------- (e) DMA */
/*
 * Bus addresses are what the DEVICE sees: an IOVA with an IOMMU, the
 * physical address in no-IOMMU mode.  They are never virtual addresses;
 * lvx_dma.c keeps the two apart (lvx_dma_blk_t).  unsigned long holds a
 * bus address: on ILP32 hosts (the EeePC's Atom N270) the backend refuses
 * memory above 4 GiB.
 */
typedef struct {
	void *mem_blk;			/* udi_dma_mem_alloc block          */
	void *bounce;			/* udi_dma_buf_map bounce block     */
	void *list_blk;			/* DMA_MAPPED s/g list block        */
	void *elems;			/* DRIVER_MAPPED s/g list (heap)    */
	udi_size_t map_off;		/* buffer offset the bounce covers  */
	udi_size_t map_len;		/* ... and its length               */
	unsigned long max_bus;		/* last usable bus address          */
	udi_size_t align;		/* element alignment, bytes         */
	udi_size_t max_elem;		/* longest element, bytes           */
	udi_ubit32_t max_elems;		/* elements per list (0: any)       */
	udi_ubit8_t format;		/* UDI_SCGTH_32 / _64 | MAPPED kind */
	udi_ubit8_t no_partial;
} lvx_dma_t;
#define _OSDEP_DMA_T			lvx_dma_t

udi_status_t lvx_dma_prepare(struct _udi_dma_handle *dmah);
void lvx_dma_release(struct _udi_dma_handle *dmah);
void *lvx_dma_mem_alloc(struct _udi_dma_handle *dmah, udi_size_t size,
			int flags);
void lvx_dma_mem_free(struct _udi_dma_handle *dmah);
udi_boolean_t lvx_dma_buf_map(struct _udi_dma_handle *dmah,
			      struct _udi_alloc_marshal *allocm, int waitflag);
void lvx_dma_buf_map_discard(struct _udi_alloc_marshal *allocm);
void lvx_dma_buf_unmap(struct _udi_dma_handle *dmah);
void lvx_dma_scgth_free(struct _udi_dma_handle *dmah);
void lvx_dma_fence(void);

#define _OSDEP_DMA_PREPARE(dmah, gcb)		lvx_dma_prepare(dmah)
#define _OSDEP_DMA_PREPARE_MIGHT_BLOCK		0
#define _OSDEP_DMA_RELEASE(dmah)		lvx_dma_release(dmah)
#define _OSDEP_DMA_MEM_ALLOC(dmah, sz, fl)	lvx_dma_mem_alloc((dmah), (sz), (fl))
#define _OSDEP_DMA_MEM_FREE(dmah)		lvx_dma_mem_free(dmah)
#define _OSDEP_DMA_BUF_MAP(dmah, am, w)		lvx_dma_buf_map((dmah), (am), (w))
#define _OSDEP_DMA_BUF_MAP_DISCARD(am)		lvx_dma_buf_map_discard(am)
#define _OSDEP_DMA_BUF_UNMAP(dmah)		lvx_dma_buf_unmap(dmah)
#define _OSDEP_DMA_SCGTH_FREE(dmah)		lvx_dma_scgth_free(dmah)
/* Coherent x86: a fence orders CPU stores against the device's view. */
#define _OSDEP_DMA_SYNC(dmah, off, len, fl)	lvx_dma_fence()
#define _OSDEP_DMA_SCGTH_SYNC(dmah)		lvx_dma_fence()
#define _OSDEP_DMA_MEM_BARRIER(dmah)		lvx_dma_fence()

/* ------------------------------------------------ (f) interrupts */
typedef struct {
	int slot;			/* lvx_bridge.c attachment table */
} lvx_intr_t;
#define _OSDEP_INTR_T			lvx_intr_t
#define _OSDEP_ISR_RETURN_T		int
udi_status_t lvx_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
			       void *enum_osinfo, void *attach_osinfo);
udi_status_t lvx_unregister_isr(int (*isr)(void *), udi_cb_t *gcb,
				 void *ctx, void *enum_osinfo,
				 void *attach_osinfo);
void *lvx_isr_context(void *arg);
void lvx_isr_ack(int intr_result);
#define _OSDEP_REGISTER_ISR(isr, gcb, ctx, eo, ao) \
	lvx_register_isr((isr), (gcb), (ctx), (eo), (ao))
#define _OSDEP_UNREGISTER_ISR(isr, gcb, ctx, eo, ao) \
	lvx_unregister_isr((isr), (gcb), (ctx), (eo), (ao))
#define _OSDEP_GET_ISR_CONTEXT(arg)	lvx_isr_context(arg)
#define _OSDEP_GET_EVENT_INFO(arg)	((void *)0)
#define _OSDEP_ISR_RETURN_VAL(r)	(r)
#define _OSDEP_ISR_ACKNOWLEDGE(r)	lvx_isr_ack(r)

/* -------------------------------------------- (g) PCI enumeration */
#define _OSDEP_ENUMERATE_PCI_DEVICE	lvx_enumerate_pci
typedef struct {
	int dev;			/* index in the env's device table */
} lvx_child_t;
#define _OSDEP_BRIDGE_CHILD_DATA_T	lvx_child_t

/* ------------------------- (k) modules, sprops, nodes, attributes */
typedef struct {
	struct _udi_std_sprops *sprops;
} lvx_driver_t;
#define _OSDEP_DRIVER_T			lvx_driver_t

/* The PCI function a node drives is found lazily, at its first
 * udi_pio_map, from its pci_unit_address attribute (no blocking read). */
typedef struct {
	int dev;			/* -1 until known */
} lvx_node_t;
#define _OSDEP_DEV_NODE_T		lvx_node_t
#define _OSDEP_DEV_NODE_INIT(drv, node)	((node)->node_osinfo.dev = -1, 0)
#define _OSDEP_DEV_NODE_DEINIT(node)	((void)(node), 0)

#define _OSDEP_SPROPS_COUNT		_udi_osdep_sprops_count
#define _OSDEP_SPROPS_GET_PROVIDES	_udi_osdep_sprops_get_provides
#define _OSDEP_SPROPS_GET_DEV_NATTR	_udi_osdep_sprops_get_dev_nattr
#define _OSDEP_GET_STD_MSGFILE		lvx_get_msgfile

udi_size_t lvx_attr_get(struct _udi_dev_node *node, const char *name,
			void *value, udi_size_t length, udi_ubit8_t *type);
udi_status_t lvx_attr_set(struct _udi_dev_node *node, const char *name,
			  const void *value, udi_size_t length,
			  udi_ubit8_t type);
#define _OSDEP_INSTANCE_ATTR_GET(n, name, v, len, tp) \
	lvx_attr_get((n), (name), (v), (len), (tp))
#define _OSDEP_INSTANCE_ATTR_SET(n, name, v, len, tp) \
	lvx_attr_set((n), (name), (v), (len), (tp))

#endif /* LVX_UDI_OSDEP_H */
