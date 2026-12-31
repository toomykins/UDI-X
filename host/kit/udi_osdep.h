/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The environment's OS-dependent definitions for the kit. env/common/udi_env.h includes
 * this before its defaults. Kernels never see it: they use udikit.h.
 *
 * Everything runs inside the kernel's kit_* calls, on one stack. So locks only check
 * nesting, and a wait runs the main loop (loop.c).
 */
#ifndef _UDI_OSDEP_H
#define _UDI_OSDEP_H

#define _UDI_PHYSIO_SUPPORTED 1

struct _udi_driver;
struct _udi_dev_node;
struct _udi_region;
struct _udi_cb;
struct _udi_std_sprops;
struct _udi_dma_handle;
struct _udi_alloc_marshal;
struct kit_known;

/* Output: messages.c */
int osdep_printf(const char *format, ...);
void osdep_assert_fail(const char *what, const char *file, int line) __attribute__((noreturn));
void osdep_write(const char *text, udi_size_t size);
udi_boolean_t osdep_log(const char *text, udi_size_t size);
#define _OSDEP_PRINTF			osdep_printf
#define _OSDEP_ASSERT(e)		((e) ? (void)0 : osdep_assert_fail(#e, __FILE__, __LINE__))
#define _OSDEP_DEBUG_BREAK		osdep_assert_fail("debug break", __FILE__, __LINE__)
#define _OSDEP_WRITE_DEBUG(text, size)	osdep_write((text), (size))
#define _OSDEP_TRACE_DATA(text, size)	osdep_write((text), (size))
#define _OSDEP_LOG_DATA(text, size, cb)	osdep_log((text), (size))

/* Concurrency: loop.c */
typedef struct { int held; } osdep_mutex_t;
#define _OSDEP_MUTEX_T			osdep_mutex_t
#define _OSDEP_MUTEX_INIT(m, name)	((m)->held = 0)
#define _OSDEP_MUTEX_DEINIT(m)		_OSDEP_ASSERT(!(m)->held)
#define _OSDEP_MUTEX_LOCK(m)		(_OSDEP_ASSERT(!(m)->held), (m)->held = 1)
#define _OSDEP_MUTEX_UNLOCK(m)		(_OSDEP_ASSERT((m)->held), (m)->held = 0)
typedef struct { int signalled; } osdep_event_t;
void osdep_event_wait(osdep_event_t *event);
#define _OSDEP_EVENT_T			osdep_event_t
#define _OSDEP_EVENT_INIT(e)		((e)->signalled = 0)
#define _OSDEP_EVENT_DEINIT(e)		((void)(e))
#define _OSDEP_EVENT_SIGNAL(e)		((e)->signalled = 1)
#define _OSDEP_EVENT_WAIT(e)		osdep_event_wait(e)
#define _OSDEP_ATOMIC_INT_T		int
#define _OSDEP_ATOMIC_INT_INIT(p, v)	(*(p) = (v))
#define _OSDEP_ATOMIC_INT_DEINIT(p)	((void)0)
#define _OSDEP_ATOMIC_INT_READ(p)	(*(p))
#define _OSDEP_ATOMIC_INT_INCR(p)	((*(p))++)
#define _OSDEP_ATOMIC_INT_DECR(p)	((*(p))--)

/* Memory (heap.c) and scheduling (loop.c) */
void *osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok);
void osdep_mem_free(void *memory);
void osdep_new_alloc(void);
void osdep_region_schedule(struct _udi_region *region);		/* unlocks it */
#define _OSDEP_MEM_ALLOC(size, flags, sleep_ok)	osdep_mem_alloc((size), (flags), (sleep_ok))
#define _OSDEP_MEM_FREE(memory)		osdep_mem_free(memory)
#define _OSDEP_NEW_ALLOC()		osdep_new_alloc()
#define _OSDEP_REGION_SCHEDULE(region)	osdep_region_schedule(region)

/* Time in ticks of 1 ms: loop.c */
unsigned long osdep_ticks(void);
#define _OSDEP_CLK_TCK			1000
#define _OSDEP_SHORT_TIMER_THRESHOLD	20
#define _OSDEP_LONG_TIMER_THRESHOLD	1000
#define _OSDEP_CURR_TIME_IN_TICKS	osdep_ticks()
#define _OSDEP_GET_CURRENT_TIME(t)	((t) = osdep_ticks())
#define _OSDEP_TIME_T_TO_TICKS(t)	((unsigned long)(t).seconds * _OSDEP_CLK_TCK + \
					 ((unsigned long)(t).nanoseconds + 999999UL) / 1000000UL)
#define _OSDEP_TIMER_T			unsigned long
unsigned long osdep_timer_start(void (*fn)(void *), void *arg, unsigned long ticks);
void osdep_timer_cancel(unsigned long id);
#define _OSDEP_TIMER_START(fn, arg, ticks, repeat) \
	osdep_timer_start((void (*)(void *))(fn), (void *)(arg), (ticks))
#define _OSDEP_TIMER_CANCEL(fn, arg, id)	osdep_timer_cancel(id)
#define _OSDEP_TIMER_CANCEL_SAFE	1

/* Registers: registers.c. The processors of cpu.h are little-endian. */
#define _OSDEP_HOST_IS_BIG_ENDIAN	0
#define _OSDEP_BIG_ENDIAN		0
typedef struct {
	unsigned long address;		/* virtual, a port, or an offset in configuration space */
	unsigned place;			/* struct kit_known's */
} osdep_pio_t;
#define _OSDEP_PIO_T			osdep_pio_t
void osdep_pio_map(void *pio, struct _udi_dev_node *node);
void osdep_pio_delay(udi_ubit32_t usec);
void osdep_pio_fence(void);
#define _OSDEP_GET_PIO_MAPPING(pio, node)	osdep_pio_map((pio), (node))
#define _OSDEP_RELEASE_PIO_MAPPING(pio)	((void)(pio))
#define _OSDEP_PIO_DELAY(usec)		osdep_pio_delay(usec)
#define _OSDEP_PIO_BARRIER(pio, op)	osdep_pio_fence()
#define _OSDEP_PIO_SYNC(pio, size, op)	osdep_pio_fence()
#define _OSDEP_PIO_SYNC_OUT(pio, size, op)	osdep_pio_fence()

/* DMA: env/linux-vfio/lvx_dma.c, which needs this type, and dma.c. The memory is coherent
 * with the devices or mapped uncached, so ordering is all that is left to do. */
typedef struct {
	void *mem_blk, *bounce, *list_blk, *elems;
	udi_size_t map_off, map_len;
	unsigned long max_bus;
	udi_size_t align, max_elem;
	udi_ubit32_t max_elems;
	udi_ubit8_t format, no_partial;
} lvx_dma_t;
int kit_dma_message(const char *format, ...);		/* what lvx_dma.c wants to print */
udi_status_t osdep_dma_prepare(struct _udi_dma_handle *dma);
udi_status_t lvx_dma_prepare(struct _udi_dma_handle *dma);
void lvx_dma_release(struct _udi_dma_handle *dma);
void *lvx_dma_mem_alloc(struct _udi_dma_handle *dma, udi_size_t size, int flags);
void lvx_dma_mem_free(struct _udi_dma_handle *dma);
udi_boolean_t lvx_dma_buf_map(struct _udi_dma_handle *dma, struct _udi_alloc_marshal *call, int wait);
void lvx_dma_buf_map_discard(struct _udi_alloc_marshal *call);
void lvx_dma_buf_unmap(struct _udi_dma_handle *dma);
void lvx_dma_scgth_free(struct _udi_dma_handle *dma);
#define _OSDEP_DMA_T			lvx_dma_t
#define _OSDEP_DMA_PREPARE(dma, gcb)	osdep_dma_prepare(dma)
#define _OSDEP_DMA_PREPARE_MIGHT_BLOCK	0
#define _OSDEP_DMA_RELEASE(dma)		lvx_dma_release(dma)
#define _OSDEP_DMA_MEM_ALLOC(dma, size, flags)	lvx_dma_mem_alloc((dma), (size), (flags))
#define _OSDEP_DMA_MEM_FREE(dma)	lvx_dma_mem_free(dma)
#define _OSDEP_DMA_BUF_MAP(dma, call, wait)	lvx_dma_buf_map((dma), (call), (wait))
#define _OSDEP_DMA_BUF_MAP_DISCARD(call)	lvx_dma_buf_map_discard(call)
#define _OSDEP_DMA_BUF_UNMAP(dma)	lvx_dma_buf_unmap(dma)
#define _OSDEP_DMA_SCGTH_FREE(dma)	lvx_dma_scgth_free(dma)
#define _OSDEP_DMA_SYNC(dma, offset, size, flags)	osdep_pio_fence()
#define _OSDEP_DMA_SCGTH_SYNC(dma)	osdep_pio_fence()
#define _OSDEP_DMA_MEM_BARRIER(dma)	osdep_pio_fence()

/* The PCI bus mapper (pci.c) and interrupts (interrupts.c) */
typedef struct { struct kit_known *device; } osdep_bridge_child_t;
typedef struct { int slot; } osdep_intr_t;
#define _OSDEP_BRIDGE_CHILD_DATA_T	osdep_bridge_child_t
#define _OSDEP_ENUMERATE_PCI_DEVICE	osdep_enumerate_pci
#define _OSDEP_INTR_T			osdep_intr_t
#define _OSDEP_ISR_RETURN_T		int
udi_status_t osdep_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment);
udi_status_t osdep_unregister_isr(int (*isr)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment);
void *osdep_isr_context(void *slot);
#define _OSDEP_REGISTER_ISR(isr, gcb, context, child, attachment) \
	osdep_register_isr((isr), (gcb), (context), (child), (attachment))
#define _OSDEP_UNREGISTER_ISR(isr, gcb, context, child, attachment) \
	osdep_unregister_isr((isr), (gcb), (context), (child), (attachment))
#define _OSDEP_GET_ISR_CONTEXT(slot)	osdep_isr_context(slot)
#define _OSDEP_GET_EVENT_INFO(slot)	NULL
#define _OSDEP_ISR_RETURN_VAL(result)	(result)
#define _OSDEP_ISR_ACKNOWLEDGE(result)	((void)(result))	/* interrupts.c, after the handler */

/* Drivers and their properties: modules.c */
typedef struct { struct _udi_std_sprops *sprops; } osdep_driver_t;
typedef struct { struct kit_known *device; } osdep_dev_node_t;	/* NULL: not looked up yet */
#define _OSDEP_DRIVER_T			osdep_driver_t
#define _OSDEP_DEV_NODE_T		osdep_dev_node_t
#define _OSDEP_DEV_NODE_INIT(driver, node)	((node)->node_osinfo.device = NULL)
#define _OSDEP_DEV_NODE_DEINIT(node)	((void)(node))
#define _OSDEP_SPROPS_COUNT		_udi_osdep_sprops_count
#define _OSDEP_SPROPS_GET_PROVIDES	_udi_osdep_sprops_get_provides
#define _OSDEP_SPROPS_GET_DEV_NATTR	_udi_osdep_sprops_get_dev_nattr
#define _OSDEP_GET_STD_MSGFILE		osdep_get_std_msgfile
udi_size_t osdep_attr_get(struct _udi_dev_node *node, const char *name, void *value, udi_size_t size, udi_ubit8_t *type);
#define _OSDEP_INSTANCE_ATTR_SET(node, name, value, size, type)	UDI_OK
#define _OSDEP_INSTANCE_ATTR_GET	osdep_attr_get

#endif
