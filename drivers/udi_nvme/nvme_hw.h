/*
 * drivers/udi_nvme/nvme_hw.h -- NVM Express definitions used by
 * udi_nvme: controller registers, submission and completion queue
 * entries, admin and NVM command set opcodes, Identify data offsets and
 * status codes.
 *
 * Written from the NVM Express Base Specification 1.4 / 2.0, the NVM
 * Command Set Specification 1.0 and the NVMe over PCIe Transport
 * Specification 1.0.  Offsets are byte offsets; field positions are
 * given as the specification numbers them.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef NVME_HW_H
#define NVME_HW_H

/* ---- PCI ------------------------------------------------------------- */

#define NVME_PCI_CLASS		0x01	/* mass storage */
#define NVME_PCI_SUBCLASS	0x08	/* non-volatile memory controller */
#define NVME_PCI_PROGIF		0x02	/* NVM Express */
#define NVME_PCI_QEMU_ID	0x00101b36UL	/* QEMU -device nvme */

/* ---- controller registers (Base 3.1) ----------------------------------- */

#define NVME_CAP_LO		0x00	/* CAP bits 31:0 */
#define NVME_CAP_HI		0x04	/* CAP bits 63:32 */
#define NVME_VS			0x08
#define NVME_INTMS		0x0C
#define NVME_INTMC		0x10
#define NVME_CC			0x14
#define NVME_CSTS		0x1C
#define NVME_NSSR		0x20
#define NVME_AQA		0x24
#define NVME_ASQ_LO		0x28
#define NVME_ASQ_HI		0x2C
#define NVME_ACQ_LO		0x30
#define NVME_ACQ_HI		0x34
#define NVME_DOORBELL		0x1000

/* CAP, low dword */
#define NVME_CAP_MQES(lo)	((lo) & 0xFFFFUL)	/* 0's based */
#define NVME_CAP_CQR		0x00010000UL
#define NVME_CAP_TO(lo)		(((lo) >> 24) & 0xFFUL)	/* 500 ms units */
/* CAP, high dword (bit 32 is bit 0 here) */
#define NVME_CAP_DSTRD(hi)	((hi) & 0xFUL)
#define NVME_CAP_CSS_NVM(hi)	(((hi) >> 5) & 1UL)	/* CAP bit 37 */
#define NVME_CAP_MPSMIN(hi)	(((hi) >> 16) & 0xFUL)	/* CAP 51:48 */
#define NVME_CAP_MPSMAX(hi)	(((hi) >> 20) & 0xFUL)	/* CAP 55:52 */

/* CC */
#define NVME_CC_EN		0x00000001UL
#define NVME_CC_CSS_NVM		0x00000000UL	/* bits 6:4 */
#define NVME_CC_MPS(x)		((unsigned long)(x) << 7)	/* 2^(12+x) */
#define NVME_CC_AMS_RR		0x00000000UL	/* bits 13:11 */
#define NVME_CC_SHN_MASK	0x0000C000UL
#define NVME_CC_SHN_NORMAL	0x00004000UL
#define NVME_CC_SHN_ABRUPT	0x00008000UL
#define NVME_CC_IOSQES(x)	((unsigned long)(x) << 16)
#define NVME_CC_IOCQES(x)	((unsigned long)(x) << 20)

/* CSTS */
#define NVME_CSTS_RDY		0x00000001UL
#define NVME_CSTS_CFS		0x00000002UL
#define NVME_CSTS_SHST_MASK	0x0000000CUL
#define NVME_CSTS_SHST_NORMAL	0x00000000UL
#define NVME_CSTS_SHST_OCCUR	0x00000004UL
#define NVME_CSTS_SHST_DONE	0x00000008UL

/* doorbells (PCIe transport 3.1.2): stride 4 << CAP.DSTRD */
#define NVME_SQ_TDBL(q, dstrd)	(NVME_DOORBELL + \
				 (2UL * (q)) * (4UL << (dstrd)))
#define NVME_CQ_HDBL(q, dstrd)	(NVME_DOORBELL + \
				 (2UL * (q) + 1) * (4UL << (dstrd)))

/* ---- queue entries (Base 4.2, 4.6) -------------------------------------- */

#define NVME_SQE_SIZE		64
#define NVME_CQE_SIZE		16
#define NVME_SQES_LOG		6
#define NVME_CQES_LOG		4

/* submission queue entry, dword indices */
#define SQE_CDW0		0	/* OPC 7:0, FUSE 9:8, PSDT 15:14,
					   CID 31:16 */
#define SQE_NSID		1
#define SQE_MPTR		4	/* 4, 5 */
#define SQE_PRP1		6	/* 6, 7 */
#define SQE_PRP2		8	/* 8, 9 */
#define SQE_CDW10		10

/* completion queue entry, dword indices */
#define CQE_DW0			0
#define CQE_SQ			2	/* SQHD 15:0, SQID 31:16 */
#define CQE_STATUS		3	/* CID 15:0, P 16, SF 31:17 */
#define CQE_P			0x00010000UL
#define CQE_SC(dw3)		(((dw3) >> 17) & 0xFFUL)
#define CQE_SCT(dw3)		(((dw3) >> 25) & 0x7UL)
#define CQE_DNR			0x80000000UL

/* ---- admin commands (Base 5) ------------------------------------------ */

#define NVME_ADM_DELETE_SQ	0x00
#define NVME_ADM_CREATE_SQ	0x01
#define NVME_ADM_GET_LOG	0x02
#define NVME_ADM_DELETE_CQ	0x04
#define NVME_ADM_CREATE_CQ	0x05
#define NVME_ADM_IDENTIFY	0x06
#define NVME_ADM_ABORT		0x08
#define NVME_ADM_SET_FEATURES	0x09
#define NVME_ADM_GET_FEATURES	0x0A

/* Create I/O CQ / SQ CDW11 */
#define NVME_Q_PC		0x00000001UL	/* physically contiguous */
#define NVME_CQ_IEN		0x00000002UL

/* Identify CNS */
#define NVME_CNS_NS		0x00
#define NVME_CNS_CTRL		0x01
#define NVME_CNS_ACTIVE_NS	0x02

/* features */
#define NVME_FEAT_VWC		0x06
#define NVME_FEAT_NUM_QUEUES	0x07

/* ---- NVM command set (NVM Command Set 3) -------------------------------- */

#define NVME_CMD_FLUSH		0x00
#define NVME_CMD_WRITE		0x01
#define NVME_CMD_READ		0x02
#define NVME_CMD_DSM		0x09

#define NVME_RW_FUA		0x40000000UL	/* CDW12 bit 30 */
#define NVME_DSM_AD		0x00000004UL	/* CDW11 bit 2 */
#define NVME_DSM_RANGE_SIZE	16
#define NVME_DSM_MAX_RANGES	256

/* ---- Identify Controller (Base Figure 275 / 5.15.2.2) ------------------- */

#define IDC_VID			0	/* 2 */
#define IDC_SN			4	/* 20, ASCII */
#define IDC_MN			24	/* 40, ASCII */
#define IDC_FR			64	/* 8, ASCII */
#define IDC_MDTS		77	/* 2^n minimum pages, 0 = none */
#define IDC_CNTLID		78	/* 2 */
#define IDC_VER			80	/* 4 */
#define IDC_RTD3E		88	/* 4, microseconds */
#define IDC_SQES		512
#define IDC_CQES		513
#define IDC_NN			516	/* 4 */
#define IDC_ONCS		520	/* 2 */
#define IDC_VWC			525
#define IDC_SGLS		536	/* 4 */

#define NVME_ONCS_DSM		0x0004

/* ---- Identify Namespace (NVM Command Set 4.1.5.1) ------------------------ */

#define IDN_NSZE		0	/* 8 */
#define IDN_NCAP		8	/* 8 */
#define IDN_NUSE		16	/* 8 */
#define IDN_NSFEAT		24
#define IDN_NLBAF		25
#define IDN_FLBAS		26
#define IDN_DLFEAT		33
#define IDN_NGUID		104	/* 16 */
#define IDN_EUI64		120	/* 8 */
#define IDN_LBAF		128	/* 4 each: MS 15:0, LBADS 23:16 */

#define NVME_DLFEAT_ZEROES	0x01	/* bits 2:0 = 001b */

/* ---- status codes (Base 4.6.1.2) ---------------------------------------- */

#define NVME_SCT_GENERIC	0
#define NVME_SCT_CMD		1
#define NVME_SCT_MEDIA		2
#define NVME_SCT_PATH		3

/* generic (SCT 0) */
#define NVME_SC_SUCCESS		0x00
#define NVME_SC_INVALID_OPCODE	0x01
#define NVME_SC_INVALID_FIELD	0x02
#define NVME_SC_CID_CONFLICT	0x03
#define NVME_SC_DATA_XFER	0x04
#define NVME_SC_POWER_LOSS	0x05
#define NVME_SC_INTERNAL	0x06
#define NVME_SC_ABORT_REQ	0x07
#define NVME_SC_ABORT_SQ_DEL	0x08
#define NVME_SC_INVALID_NS	0x0B
#define NVME_SC_SEQ_ERROR	0x0C
#define NVME_SC_LBA_RANGE	0x80
#define NVME_SC_CAP_EXCEEDED	0x81
#define NVME_SC_NS_NOT_READY	0x82
#define NVME_SC_RESERVATION	0x83
#define NVME_SC_FORMAT		0x84

/* media and data integrity (SCT 2) */
#define NVME_SC_WRITE_FAULT	0x80
#define NVME_SC_READ_ERROR	0x81
#define NVME_SC_GUARD		0x82
#define NVME_SC_APPTAG		0x83
#define NVME_SC_REFTAG		0x84
#define NVME_SC_COMPARE		0x85
#define NVME_SC_ACCESS_DENIED	0x86
#define NVME_SC_DEALLOCATED	0x87

/* Abort completion DW0 bit 0: 1 = the command was not aborted */
#define NVME_ABORT_NOT_DONE	0x00000001UL

#endif /* NVME_HW_H */
