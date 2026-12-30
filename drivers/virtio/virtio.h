/*
 * drivers/virtio/virtio.h -- the virtio transport (virtio-PCI and
 * virtio-MMIO, chosen at bind) and split virtqueue library shared by the
 * UDI virtio drivers (udi_vioblk, udi_viogpu, udi_vioinput, udi_vionet,
 * udi_viorng, udi_vioscsi and udi_vioserial). Compiled into each driver
 * (one copy per driver module, all of it private to that module); it is
 * not a UDI module of its own.  Written from the OASIS VIRTIO 1.2
 * specification (see virtio_hw.h).  Strict ISO C90.
 *
 * What the library does for a driver
 *   - the whole parent side: the udi_bridge bind (it provides the bus
 *     device and interrupt handler ops vectors, vio_bus_device_ops and
 *     vio_intr_handler_ops, for the driver's ops_init_list), DMA
 *     constraints, the transport choice (bus_type "pci": the PCI
 *     capability walk; "platform": a virtio-MMIO register block,
 *     version 2 or legacy 1), PIO handles for the common, notify, ISR and
 *     device-specific configuration structures;
 *   - device initialisation (§3.1.1): reset, ACKNOWLEDGE, DRIVER, feature
 *     negotiation (VIRTIO_F_VERSION_1 always; EVENT_IDX when the driver
 *     asks and the device offers it), FEATURES_OK, queue set-up,
 *     DRIVER_OK;
 *   - INTx through the ISR status register (the interrupt preprocessing
 *     list reads it, which also deasserts the line; MMIO: reads
 *     InterruptStatus and writes it to InterruptACK); queue interrupts and
 *     configuration changes go to the driver's hooks;
 *   - split virtqueues, each in one 4 KiB DMA page (descriptor table,
 *     available ring, used ring; at most 128 entries), with notification
 *     suppression (EVENT_IDX) when negotiated;
 *   - device configuration reads with the config_generation check;
 *   - teardown on UDI_DMGMT_UNBIND: device reset, then the driver frees
 *     its own resources, then interrupt detach, bus unbind, everything
 *     the library allocated freed.
 *
 * Legacy devices.  A transitional device (PCI ids 0x1000-0x103F) that
 * has the modern capabilities is driven through them.  A legacy-only PCI
 * device (no common configuration capability) is reported and the bind
 * fails.  A legacy (version 1) MMIO device is driven through the legacy
 * interface (§4.2.4): vio_legacy() is TRUE, VERSION_1 is not negotiated,
 * and the driver must use the legacy formats where they differ (the
 * virtio-net header is 10 bytes without VIRTIO_NET_F_MRG_RXBUF).
 * Legacy structures are guest-endian; this library writes them little
 * endian, so legacy MMIO is right on little-endian CPUs only.
 *
 * The driver's side of the contract
 *   - its region data starts with a vio_dev_t (the library finds it from
 *     the bind channel's context, which is the region data); vio_dev_t
 *     itself starts with the udi_init_context_t every region's data
 *     must begin with;
 *   - it defines `const vio_driver_t vio_driver` (below): its virtio
 *     device type, wanted features, queues, cb/ops indices and hooks;
 *   - its udiprops.txt has the bridge as meta 1 with parent_bind_ops
 *     naming the ops index whose vector is vio_bus_device_ops; its
 *     device lines name the PCI ids and/or `bus_type string platform
 *     compatible string virtio,mmio' (the library checks the MMIO
 *     slot's DeviceID against the driver's type: an empty slot or
 *     another device type is refused);
 *   - on UDI_DMGMT_UNBIND, once its children are gone, it calls
 *     vio_teardown(v, mgmt_cb); its release hook runs after the device
 *     reset and must free (synchronously) all it allocated; the library
 *     acks the devmgmt.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#ifndef VIRTIO_H
#define VIRTIO_H

#include "virtio_hw.h"

#define VIO_PAGE		4096
#define VIO_MAX_VQ		18	/* a console's 8 ports and control */
#define VIO_VQ_MAX_SIZE		128	/* fits one 4 KiB page */
#define VIO_VQ_OPTIONAL		0x8000	/* in vq_size[]: the device may lack
					   this queue and those after it */
#define VIO_MAX_SEGS		20	/* descriptors in one chain */
#define VIO_CFG_MAX		128	/* bytes in one vio_cfg_xfer read */
#define VIO_NUM_EVENT_CBS	2

typedef struct vio_dev vio_dev_t;
typedef void vio_done_t(vio_dev_t *v, udi_status_t st);

/* one DMA page: 4 KiB, below 4 GiB, coherent */
typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} vio_page_t;

/* one buffer of a chain: dev_writes 1 for device-writable ("in") */
typedef struct {
	udi_ubit32_t	bus;
	udi_ubit32_t	len;
	udi_ubit8_t	dev_writes;
} vio_seg_t;

typedef struct {
	udi_ubit16_t	index;		/* queue number */
	udi_ubit16_t	size;		/* entries, 0: not set up */
	udi_ubit16_t	notify_off;	/* queue_notify_off */
	udi_ubit16_t	avail_off, used_off;	/* in the ring page */
	vio_page_t	ring;
	udi_ubit16_t	free_head, num_free;
	udi_ubit16_t	avail_idx;	/* next available ring index */
	udi_ubit16_t	kicked_idx;	/* avail_idx at the last notify */
	udi_ubit16_t	last_used;	/* used entries consumed */
	void		**cookie;	/* [size], by chain head */
	udi_ubit32_t	n_kicks, n_kicks_saved;
} vio_vq_t;

typedef struct {
	udi_ubit16_t	type;		/* VIRTIO_ID_* */
	const char	*name;		/* for messages */
	udi_ubit32_t	feat_lo, feat_hi;	/* wanted, besides VERSION_1 */
	udi_ubit8_t	nvq;		/* queues 0..nvq-1 to set up */
	udi_ubit16_t	vq_size[VIO_MAX_VQ];	/* wanted entries (power of 2),
						   maybe | VIO_VQ_OPTIONAL */
	udi_index_t	ops_intr;	/* ops index of vio_intr_handler_ops */
	udi_index_t	cb_intr_attach, cb_intr_event, cb_intr_detach;
	udi_index_t	cb_gcb;		/* a generic cb (udi_gcb_init_t) */
	/* features negotiated, queues set up, interrupts attached: the
	 * driver's own bind work; ends with vio_start_done */
	void		(*start)(vio_dev_t *v);
	/* DRIVER_OK is set: the driver may notify queues now */
	void		(*running)(vio_dev_t *v);
	void		(*queue_intr)(vio_dev_t *v);	/* ISR queue bit */
	void		(*config_changed)(vio_dev_t *v);
	/* teardown, the device is reset: free all the driver allocated */
	void		(*release)(vio_dev_t *v);
} vio_driver_t;

extern const vio_driver_t vio_driver;		/* defined by the driver */
extern udi_bus_device_ops_t vio_bus_device_ops;
extern udi_intr_handler_ops_t vio_intr_handler_ops;

/* transports */
#define VIO_T_PCI		0
#define VIO_T_MMIO		1

/* the logical registers of the "common" handle (virtio.c's tables) */
#define VR_STATUS	0
#define VR_DFSEL	1
#define VR_DF		2
#define VR_GFSEL	3
#define VR_GF		4
#define VR_QSEL		5
#define VR_QMAX		6	/* the device's queue size (read) */
#define VR_QNUM		7	/* the size the driver uses (write) */
#define VR_QENABLE	8
#define VR_QDESCLO	9
#define VR_QDESCHI	10
#define VR_QAVAILLO	11
#define VR_QAVAILHI	12
#define VR_QUSEDLO	13
#define VR_QUSEDHI	14
#define VR_GEN		15
#define VR_NUMQ		16
#define VR_QMSIX	17
#define VR_QNOFF	18
#define VR_PAGESZ	19	/* MMIO legacy */
#define VR_QALIGN	20	/* MMIO legacy */
#define VR_QPFN		21	/* MMIO legacy */
#define VR_N		22

typedef struct {
	udi_ubit16_t	off;
	udi_ubit8_t	width;		/* bytes; 0: absent */
} vio_reg_t;

/* engine (one PIO script at a time; see virtio.c) */
#define VIO_E_HDR		16
#define VIO_E_MAXENT		150
#define VIO_E_MEMSIZE		(VIO_E_HDR + 16 * VIO_E_MAXENT)

typedef struct {
	udi_ubit8_t	bar;
	udi_ubit8_t	found;
	udi_ubit32_t	off, len;
} vio_cap_t;

struct vio_dev {
	udi_init_context_t init_context;	/* the env's: region data
						   starts with it */
	const vio_driver_t *drv;
	udi_cb_t	*bind_gcb;	/* the bus bind cb (unbind uses it) */
	udi_cb_t	*active_cb;	/* the channel event being answered */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t cfg, common, notify, isr, devcfg;
	udi_ubit8_t	n_pio;
	vio_cap_t	cap[5];		/* by VIRTIO_PCI_CAP_* (0 unused) */
	udi_ubit8_t	transport;	/* VIO_T_* */
	udi_boolean_t	legacy;		/* MMIO version 1 */
	udi_boolean_t	claimed;	/* the bind reset the device */
	const vio_reg_t	*regs;		/* the transport's register map */
	udi_ubit32_t	mmio_size;	/* MMIO: register block length */
	udi_ubit8_t	pcicfg[256];	/* what was read of config space
					   (and the bind's attribute reads) */
	udi_ubit8_t	cap_p, cap_n;	/* the capability walk */
	udi_ubit32_t	notify_mult;
	udi_ubit16_t	pci_device;
	udi_boolean_t	transitional;
	udi_ubit32_t	dev_feat[2];	/* offered */
	udi_ubit32_t	feat[2];	/* negotiated */
	udi_boolean_t	event_idx;
	udi_ubit16_t	num_queues;
	vio_vq_t	vq[VIO_MAX_VQ];
	udi_ubit8_t	nvq;		/* set up, optional ones included */
	udi_boolean_t	running;	/* DRIVER_OK set */
	udi_boolean_t	broken;		/* NEEDS_RESET seen, or a failure */
	udi_boolean_t	gone;		/* reads all ones: surprise removal */

	/* the bind / teardown step machines */
	udi_ubit8_t	step, si;
	udi_ubit16_t	e_tmp[8];

	/* the control engine */
	udi_cb_t	*e_gcb;
	udi_ubit32_t	*e_mem;
	udi_ubit16_t	e_n;
	udi_boolean_t	e_busy;
	udi_pio_handle_t e_pio;
	udi_ubit32_t	e_poll_ms;
	vio_done_t	*e_done;

	/* notifications */
	udi_cb_t	*k_gcb;
	udi_ubit32_t	*k_mem;
	udi_boolean_t	k_busy;
	udi_ubit32_t	k_pending;	/* queue bits */

	/* allocations (pages, cbs) */
	udi_cb_t	*a_gcb;
	vio_page_t	*pg_out;
	udi_ubit16_t	pg_n, pg_i;
	vio_done_t	*pg_done;

	/* a generic cb for the driver's own use */
	udi_cb_t	*d_gcb;

	/* vio_cfg_xfer */
	udi_ubit8_t	*x_out;
	udi_ubit16_t	x_roff, x_rlen;
	udi_ubit16_t	x_woff;
	udi_ubit8_t	x_w[4], x_nw;
	udi_ubit8_t	x_gen, x_tries;
	vio_done_t	*x_done;
	udi_boolean_t	cfg_pending;	/* config interrupt while busy */

	/* interrupts */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_ev;
	udi_ubit32_t	n_intr;
	udi_ubit8_t	status;		/* last device_status read */
};

/* ---- for the driver ------------------------------------------------------ */

/* the driver's start hook is done: DRIVER_OK, bind completes */
void vio_start_done(vio_dev_t *v, udi_status_t st);

/* n DMA pages into pages[] (n <= what the caller's array holds) */
void vio_pages_alloc(vio_dev_t *v, vio_page_t *pages, udi_ubit16_t n,
		     vio_done_t *done);
void vio_pages_free(vio_page_t *pages, udi_ubit16_t n);

/* features */
udi_boolean_t vio_has(vio_dev_t *v, udi_ubit32_t bit);
/* the device is driven through a legacy interface (MMIO version 1) */
udi_boolean_t vio_legacy(vio_dev_t *v);

/*
 * Device configuration: write nw bytes at woff (nw 0: none; e.g. the
 * input device's select/subsel; 4 aligned bytes are one le32 field and go
 * out in one access), then read rlen bytes at roff into out
 * (8-, 16-, 32-bit accesses by size and alignment, as §4.1.3.1 asks),
 * repeated until config_generation is stable.  FALSE if the engine is
 * busy (the caller retries from its next hook); else done runs later.
 */
udi_boolean_t vio_cfg_xfer(vio_dev_t *v, udi_ubit16_t woff,
			   const udi_ubit8_t *w, udi_ubit8_t nw,
			   udi_ubit16_t roff, udi_ubit16_t rlen,
			   udi_ubit8_t *out, vio_done_t *done);

/* virtqueues */
udi_ubit16_t vio_vq_free(vio_vq_t *q);
/* add one chain (out segments first, then in); FALSE if no room */
udi_boolean_t vio_vq_add(vio_vq_t *q, const vio_seg_t *seg, int nseg,
			 void *cookie);
/* make what was added visible and notify the device if it wants it */
void vio_vq_publish(vio_dev_t *v, vio_vq_t *q);
/* the next completed chain's cookie (its descriptors are free again),
 * or NULL; *len: bytes the device wrote */
void *vio_vq_used(vio_dev_t *v, vio_vq_t *q, udi_ubit32_t *len);
/* every chain still in the queue (after a reset): cookie, or NULL */
void *vio_vq_drain(vio_vq_t *q);

/* UDI_DMGMT_UNBIND: reset, driver release, detach, unbind, free, ack */
void vio_teardown(vio_dev_t *v, udi_mgmt_cb_t *cb);

/* little-endian helpers for rings and headers */
udi_ubit16_t vio_le16(const void *p);
udi_ubit32_t vio_le32(const void *p);
void vio_put16(void *p, udi_ubit16_t v);
void vio_put32(void *p, udi_ubit32_t v);

#endif /* VIRTIO_H */
