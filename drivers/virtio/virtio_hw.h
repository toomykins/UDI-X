/*
 * drivers/virtio/virtio_hw.h -- virtio 1.x constants (OASIS "Virtual I/O
 * Device (VIRTIO) Version 1.2", cs01): the PCI transport (section 4.1),
 * the MMIO transport (4.2, and its legacy interface, 4.2.4), split
 * virtqueues (2.7), and the device types this project drives.
 * Section numbers (§) refer to that specification.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef VIRTIO_HW_H
#define VIRTIO_HW_H

/* ---- PCI identification (§4.1.2) ------------------------------------ */
#define VIRTIO_PCI_VENDOR		0x1AF4
#define VIRTIO_PCI_TRANS_FIRST		0x1000	/* transitional ids */
#define VIRTIO_PCI_TRANS_LAST		0x103F
#define VIRTIO_PCI_MODERN_BASE		0x1040	/* 0x1040 + device type */
#define VIRTIO_PCI_MODERN_LAST		0x107F

/* device types (§5) */
#define VIRTIO_ID_NET			1
#define VIRTIO_ID_BLOCK			2
#define VIRTIO_ID_CONSOLE		3
#define VIRTIO_ID_RNG			4
#define VIRTIO_ID_GPU			16
#define VIRTIO_ID_INPUT			18

/* transitional device ids (§4.1.2.1) */
#define VIRTIO_PCI_TRANS_NET		0x1000
#define VIRTIO_PCI_TRANS_BLOCK		0x1001
#define VIRTIO_PCI_TRANS_RNG		0x1005

/* ---- PCI capabilities (§4.1.4) --------------------------------------- */
#define PCI_CAP_ID_VNDR			0x09
#define VIRTIO_PCI_CAP_COMMON_CFG	1
#define VIRTIO_PCI_CAP_NOTIFY_CFG	2
#define VIRTIO_PCI_CAP_ISR_CFG		3
#define VIRTIO_PCI_CAP_DEVICE_CFG	4
#define VIRTIO_PCI_CAP_PCI_CFG		5
/* struct virtio_pci_cap: cap_vndr, cap_next, cap_len, cfg_type, bar,
 * id, padding[2], le32 offset, le32 length; notify adds le32
 * notify_off_multiplier at 16 */
#define VIRTIO_PCI_CAP_TYPE		3
#define VIRTIO_PCI_CAP_BAR		4
#define VIRTIO_PCI_CAP_OFFSET		8
#define VIRTIO_PCI_CAP_LENGTH		12
#define VIRTIO_PCI_NOTIFY_MULT		16

/* common configuration structure (§4.1.4.3), offsets */
#define VIRTIO_PCI_DFSELECT		0	/* le32 device_feature_select */
#define VIRTIO_PCI_DF			4	/* le32 device_feature (ro) */
#define VIRTIO_PCI_GFSELECT		8	/* le32 driver_feature_select */
#define VIRTIO_PCI_GF			12	/* le32 driver_feature */
#define VIRTIO_PCI_MSIX_CONFIG		16	/* le16 */
#define VIRTIO_PCI_NUM_QUEUES		18	/* le16 (ro) */
#define VIRTIO_PCI_STATUS		20	/* u8 device_status */
#define VIRTIO_PCI_CFG_GENERATION	21	/* u8 (ro) */
#define VIRTIO_PCI_Q_SELECT		22	/* le16 */
#define VIRTIO_PCI_Q_SIZE		24	/* le16 */
#define VIRTIO_PCI_Q_MSIX		26	/* le16 */
#define VIRTIO_PCI_Q_ENABLE		28	/* le16 */
#define VIRTIO_PCI_Q_NOFF		30	/* le16 queue_notify_off (ro) */
#define VIRTIO_PCI_Q_DESCLO		32	/* le64 queue_desc */
#define VIRTIO_PCI_Q_DESCHI		36
#define VIRTIO_PCI_Q_AVAILLO		40	/* le64 queue_driver */
#define VIRTIO_PCI_Q_AVAILHI		44
#define VIRTIO_PCI_Q_USEDLO		48	/* le64 queue_device */
#define VIRTIO_PCI_Q_USEDHI		52
#define VIRTIO_PCI_COMMON_LEN		56	/* what we touch */

/* ISR status (§4.1.4.5) */
#define VIRTIO_ISR_QUEUE		0x01
#define VIRTIO_ISR_CONFIG		0x02

#define VIRTIO_MSI_NO_VECTOR		0xFFFF

/* ---- MMIO transport (§4.2.2): one register block, 32-bit accesses ---- */
#define VIRTIO_MMIO_MAGIC		0x000	/* 0x74726976 "virt" */
#define VIRTIO_MMIO_VERSION		0x004	/* 2 modern, 1 legacy */
#define VIRTIO_MMIO_DEVICE_ID		0x008	/* 0: no device in the slot */
#define VIRTIO_MMIO_VENDOR_ID		0x00C
#define VIRTIO_MMIO_DF			0x010	/* DeviceFeatures */
#define VIRTIO_MMIO_DFSEL		0x014
#define VIRTIO_MMIO_GF			0x020	/* DriverFeatures */
#define VIRTIO_MMIO_GFSEL		0x024
#define VIRTIO_MMIO_GUEST_PAGE_SIZE	0x028	/* legacy only */
#define VIRTIO_MMIO_QSEL		0x030
#define VIRTIO_MMIO_QNUM_MAX		0x034
#define VIRTIO_MMIO_QNUM		0x038
#define VIRTIO_MMIO_QALIGN		0x03C	/* legacy only */
#define VIRTIO_MMIO_QPFN		0x040	/* legacy only */
#define VIRTIO_MMIO_QREADY		0x044	/* modern only */
#define VIRTIO_MMIO_QNOTIFY		0x050
#define VIRTIO_MMIO_ISR			0x060	/* InterruptStatus */
#define VIRTIO_MMIO_ISR_ACK		0x064	/* InterruptACK */
#define VIRTIO_MMIO_STATUS		0x070
#define VIRTIO_MMIO_QDESCLO		0x080	/* modern only, to 0x0A4 */
#define VIRTIO_MMIO_QDESCHI		0x084
#define VIRTIO_MMIO_QAVAILLO		0x090
#define VIRTIO_MMIO_QAVAILHI		0x094
#define VIRTIO_MMIO_QUSEDLO		0x0A0
#define VIRTIO_MMIO_QUSEDHI		0x0A4
#define VIRTIO_MMIO_CFG_GENERATION	0x0FC	/* modern only */
#define VIRTIO_MMIO_CONFIG		0x100	/* device configuration */
#define VIRTIO_MMIO_MAGIC_VALUE		0x74726976UL

/* ---- device status (§2.1) ----------------------------------------------- */
#define VIRTIO_STATUS_ACKNOWLEDGE	0x01
#define VIRTIO_STATUS_DRIVER		0x02
#define VIRTIO_STATUS_DRIVER_OK		0x04
#define VIRTIO_STATUS_FEATURES_OK	0x08
#define VIRTIO_STATUS_NEEDS_RESET	0x40
#define VIRTIO_STATUS_FAILED		0x80

/* ---- reserved feature bits (§6), as bit numbers ----------------------- */
#define VIRTIO_F_INDIRECT_DESC		28
#define VIRTIO_F_EVENT_IDX		29
#define VIRTIO_F_VERSION_1		32
#define VIRTIO_F_ACCESS_PLATFORM	33
#define VIRTIO_F_RING_PACKED		34
#define VIRTIO_F_IN_ORDER		35
#define VIRTIO_F_ORDER_PLATFORM		36
#define VIRTIO_F_SR_IOV			37
#define VIRTIO_F_NOTIFICATION_DATA	38

/* ---- split virtqueue (§2.7) ----------------------------------------------- */
/* struct virtq_desc { le64 addr; le32 len; le16 flags; le16 next; } */
#define VIRTQ_DESC_SIZE			16
#define VIRTQ_DESC_F_NEXT		1
#define VIRTQ_DESC_F_WRITE		2
#define VIRTQ_DESC_F_INDIRECT		4
/* struct virtq_avail { le16 flags; le16 idx; le16 ring[N]; le16 used_event; } */
#define VIRTQ_AVAIL_F_NO_INTERRUPT	1
/* struct virtq_used { le16 flags; le16 idx; { le32 id; le32 len; } ring[N];
 * le16 avail_event; } */
#define VIRTQ_USED_F_NO_NOTIFY		1
#define VIRTQ_DESC_ALIGN		16
#define VIRTQ_AVAIL_ALIGN		2
#define VIRTQ_USED_ALIGN		4

#endif /* VIRTIO_HW_H */
