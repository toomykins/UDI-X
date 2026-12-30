/*
 * host/minikernel/osdep/udi_osdep.h -- UDI OS-dependent definitions for
 * the minikernel: UDI hosted IN the kernel, every driver in one address
 * space, every call a direct function call.
 *
 * env/common/udi_env.h includes this BEFORE udi_osdep_defaults.h, so
 * everything here overrides a default.
 *
 * Execution model: one CPU, one thread, no preemption.  Interrupts only
 * flag work (kernel/intr.c), so locks and atomics are bookkeeping and the
 * one real obligation is that _OSDEP_EVENT_WAIT runs the main loop (R3).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-2-Clause
 */
#ifndef _UDI_OSDEP_H
#define _UDI_OSDEP_H

#define _UDI_PHYSIO_SUPPORTED 1

struct _udi_driver;
struct _udi_dev_node;
struct _udi_region;
struct _udi_cb;
struct _udi_dma_handle;
struct _udi_alloc_marshal;
struct _udi_std_sprops;

/* ------------------------------------------------------ (j) output */
int  osdep_printf(const char *fmt, ...);
void osdep_assert_fail(const char *expr, const char *file, int line)
	__attribute__((noreturn));
void osdep_write(const char *str, udi_size_t len);
udi_boolean_t osdep_log_data(char *buf, udi_size_t len, struct _udi_cb *cb);
#define _OSDEP_PRINTF			osdep_printf
#define _OSDEP_ASSERT(e) \
	((e) ? (void)0 : osdep_assert_fail(#e, __FILE__, __LINE__))
#define _OSDEP_DEBUG_BREAK		osdep_assert_fail("debug break", __FILE__, __LINE__)
#define _OSDEP_WRITE_DEBUG(str, len)	osdep_write((str), (len))
#define _OSDEP_TRACE_DATA(str, len)	osdep_write((str), (len))
#define _OSDEP_LOG_DATA(buf, len, cb)	osdep_log_data((buf), (len), (cb))

/* ------------------------------------------------- (b) concurrency */
typedef struct { int held; } osdep_mutex_t;	/* nesting check only */
#define _OSDEP_MUTEX_T			osdep_mutex_t
#define _OSDEP_MUTEX_INIT(m, name)	((m)->held = 0)
#define _OSDEP_MUTEX_DEINIT(m)		_OSDEP_ASSERT(!(m)->held)
#define _OSDEP_MUTEX_LOCK(m)		(_OSDEP_ASSERT(!(m)->held), (m)->held = 1)
#define _OSDEP_MUTEX_UNLOCK(m)		(_OSDEP_ASSERT((m)->held), (m)->held = 0)

typedef struct { int signalled; } osdep_event_t;	/* callers pass &ev */
void osdep_event_wait(osdep_event_t *ev);
#define _OSDEP_EVENT_T			osdep_event_t
#define _OSDEP_EVENT_INIT(ev)		((ev)->signalled = 0)
#define _OSDEP_EVENT_DEINIT(ev)		((void)(ev))
#define _OSDEP_EVENT_SIGNAL(ev)		((ev)->signalled = 1)
#define _OSDEP_EVENT_WAIT(ev)		osdep_event_wait(ev)

#define _OSDEP_ATOMIC_INT_T		int
#define _OSDEP_ATOMIC_INT_INIT(p, v)	(*(p) = (v))
#define _OSDEP_ATOMIC_INT_DEINIT(p)	((void)0)
#define _OSDEP_ATOMIC_INT_READ(p)	(*(p))
#define _OSDEP_ATOMIC_INT_INCR(p)	((*(p))++)
#define _OSDEP_ATOMIC_INT_DECR(p)	((*(p))--)

/* ------------------------------------------------------ (a) memory */
void *osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok);
void  osdep_mem_free(void *mem);
void  osdep_new_alloc(void);
#define _OSDEP_MEM_ALLOC(size, flags, sleep_ok) \
		osdep_mem_alloc((size), (flags), (sleep_ok))
#define _OSDEP_MEM_FREE(mem)		osdep_mem_free(mem)
#define _OSDEP_NEW_ALLOC()		osdep_new_alloc()

/* --------------------------------------------------- (h) scheduling */
void osdep_region_schedule(struct _udi_region *rgn);	/* unlocks rgn */
#define _OSDEP_REGION_SCHEDULE(rgn)	osdep_region_schedule(rgn)

/* ------------------------------------------------- (c) time, timers */
/* The kernel's 1 kHz tick.  Heartbeat thresholds scaled from 100 Hz.  */
extern volatile unsigned long mk_ticks;
#define _OSDEP_CLK_TCK			1000
#define _OSDEP_SHORT_TIMER_THRESHOLD	20
#define _OSDEP_LONG_TIMER_THRESHOLD	1000
#define _OSDEP_CURR_TIME_IN_TICKS	((unsigned long)mk_ticks)
#define _OSDEP_GET_CURRENT_TIME(t)	((t) = (unsigned long)mk_ticks)
#define _OSDEP_TIME_T_TO_TICKS(tt) \
	((unsigned long)(tt).seconds * _OSDEP_CLK_TCK + \
	 ((unsigned long)(tt).nanoseconds + 999999UL) / 1000000UL)
#define _OSDEP_TIMER_T			unsigned long	/* pointer-sized */
unsigned long osdep_timer_start(void (*fn)(void *), void *arg,
				unsigned long ticks);
void osdep_timer_cancel(unsigned long id);
#define _OSDEP_TIMER_START(fn, arg, ticks, repeat) \
	osdep_timer_start((void (*)(void *))(fn), (void *)(arg), (ticks))
#define _OSDEP_TIMER_CANCEL(fn, arg, id)	osdep_timer_cancel(id)
#define _OSDEP_TIMER_CANCEL_SAFE	1

/* ---------------------------------------------------------- (d) PIO */
#define _OSDEP_HOST_IS_BIG_ENDIAN	0
#define _OSDEP_BIG_ENDIAN		0
typedef struct {
	unsigned long	addr;	/* MMIO VA, I/O port, or config offset */
	unsigned int	bdf;
} osdep_pio_t;
#define _OSDEP_PIO_T			osdep_pio_t
void osdep_get_pio_mapping(void *pio, struct _udi_dev_node *dev);
void osdep_pio_delay(udi_ubit32_t usec);
void osdep_pio_fence(void);
#define _OSDEP_GET_PIO_MAPPING(pio, dev)	osdep_get_pio_mapping((pio), (dev))
#define _OSDEP_RELEASE_PIO_MAPPING(pio)		((void)(pio))
#define _OSDEP_PIO_DELAY(us)			osdep_pio_delay(us)
#define _OSDEP_PIO_BARRIER(pio, op)		osdep_pio_fence()
#define _OSDEP_PIO_SYNC(pio, sz, op)		osdep_pio_fence()
#define _OSDEP_PIO_SYNC_OUT(pio, sz, op)	osdep_pio_fence()

/* ---------------------------------------------------------- (e) DMA */
typedef struct {
	void		*bounce;	/* buf_map: the device-visible copy  */
	void		*elems;		/* scatter/gather element array      */
	udi_size_t	align;		/* ELEMENT_ALIGNMENT_BITS            */
	udi_size_t	max_elem;	/* ELEMENT_LENGTH_BITS (0: no limit) */
	udi_size_t	limit;		/* DATA_ADDRESSABLE_BITS (0: none)   */
	udi_size_t	boundary;	/* ADDR_FIXED_BITS (0: none)         */
	int		one_list;	/* the boundary is for all elements  */
} osdep_dma_t;
#define _OSDEP_DMA_T			osdep_dma_t
udi_status_t osdep_dma_prepare(struct _udi_dma_handle *dmah);
udi_boolean_t osdep_dma_buf_map(struct _udi_dma_handle *dmah,
				struct _udi_alloc_marshal *allocm, int waitflag);
void osdep_dma_buf_map_discard(struct _udi_alloc_marshal *allocm);
void osdep_dma_buf_unmap(struct _udi_dma_handle *dmah);
void osdep_dma_scgth_free(struct _udi_dma_handle *dmah);
void *osdep_dma_mem_alloc(struct _udi_dma_handle *dmah, udi_size_t size, int flags);
void osdep_dma_mem_free(struct _udi_dma_handle *dmah);
#define _OSDEP_DMA_PREPARE(dmah, gcb)		osdep_dma_prepare(dmah)
#define _OSDEP_DMA_PREPARE_MIGHT_BLOCK		0
#define _OSDEP_DMA_RELEASE(dmah)		((void)(dmah))
#define _OSDEP_DMA_BUF_MAP(dmah, am, w)		osdep_dma_buf_map((dmah), (am), (w))
#define _OSDEP_DMA_BUF_MAP_DISCARD(am)		osdep_dma_buf_map_discard(am)
#define _OSDEP_DMA_BUF_UNMAP(dmah)		osdep_dma_buf_unmap(dmah)
#define _OSDEP_DMA_SCGTH_FREE(dmah)		osdep_dma_scgth_free(dmah)
#define _OSDEP_DMA_SYNC(dmah, off, len, fl)	osdep_pio_fence()	/* coherent */
#define _OSDEP_DMA_SCGTH_SYNC(dmah)		osdep_pio_fence()
#define _OSDEP_DMA_MEM_BARRIER(dmah)		osdep_pio_fence()
#define _OSDEP_DMA_MEM_ALLOC(dmah, sz, fl)	osdep_dma_mem_alloc((dmah), (sz), (fl))
#define _OSDEP_DMA_MEM_FREE(dmah)		osdep_dma_mem_free(dmah)

/* ------------------------------------- (f)+(g) interrupts, the bridge */
typedef struct { int slot; } osdep_intr_t;
#define _OSDEP_INTR_T			osdep_intr_t
#define _OSDEP_ISR_RETURN_T		int
udi_status_t osdep_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
				void *enum_osinfo, void *attach_osinfo);
udi_status_t osdep_unregister_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
				  void *enum_osinfo, void *attach_osinfo);
void *osdep_get_isr_context(void *isr_arg);
#define _OSDEP_REGISTER_ISR(isr, gcb, ctx, eo, ao) \
		osdep_register_isr((isr), (gcb), (ctx), (eo), (ao))
#define _OSDEP_UNREGISTER_ISR(isr, gcb, ctx, eo, ao) \
		osdep_unregister_isr((isr), (gcb), (ctx), (eo), (ao))
#define _OSDEP_GET_ISR_CONTEXT(arg)	osdep_get_isr_context(arg)
#define _OSDEP_GET_EVENT_INFO(arg)	NULL
#define _OSDEP_ISR_RETURN_VAL(r)	(r)
#define _OSDEP_ISR_ACKNOWLEDGE(r)	((void)(r))	/* unmask: main loop */
#define _OSDEP_ENUMERATE_PCI_DEVICE	osdep_enumerate_pci_device
typedef struct { unsigned int bdf; } osdep_bridge_child_t;
#define _OSDEP_BRIDGE_CHILD_DATA_T	osdep_bridge_child_t

/* ------------------------------------ (k) driver model, static props */
typedef struct { struct _udi_std_sprops *sprops; } osdep_driver_t;
#define _OSDEP_DRIVER_T			osdep_driver_t
/* The PCI function a node is, found from its pci_unit_address attribute. */
typedef struct { unsigned int bdf; int known; } osdep_dev_node_t;
#define _OSDEP_DEV_NODE_T		osdep_dev_node_t
#define _OSDEP_DEV_NODE_INIT(drv, node)	((node)->node_osinfo.known = 0)
#define _OSDEP_DEV_NODE_DEINIT(node)	((void)(node))
#define _OSDEP_SPROPS_COUNT		_udi_osdep_sprops_count
#define _OSDEP_SPROPS_GET_PROVIDES	_udi_osdep_sprops_get_provides
#define _OSDEP_SPROPS_GET_DEV_NATTR	_udi_osdep_sprops_get_dev_nattr
#define _OSDEP_GET_STD_MSGFILE		osdep_get_std_msgfile	/* none: NULL */
udi_size_t osdep_instance_attr_get(struct _udi_dev_node *node,
				   const char *name, void *value,
				   udi_size_t length, udi_ubit8_t *type);
#define _OSDEP_INSTANCE_ATTR_SET(node, name, value, len, type)	UDI_OK
#define _OSDEP_INSTANCE_ATTR_GET	osdep_instance_attr_get

#endif /* _UDI_OSDEP_H */
