/*
 * drivers/udi_ehci/ehci.c -- UDI 1.01 PCI driver for Intel EHCI USB 2.0
 * host controllers (ICH7, ICH9).  Provider of the udi_usbhc metalanguage
 * for high-speed devices, and for full- and low-speed devices behind a
 * high-speed hub (split transactions); full- and low-speed devices on a
 * root port are handed to the companion UHCI controllers.
 *
 * Written from the EHCI specification rev 1.0 (Intel, 2002) and USB 2.0;
 * no code from any other EHCI driver.  The register-script engine is
 * udi_atl1e's; the transfer bookkeeping (endpoint queues, chunks,
 * bounce memory, quarantine) follows this tree's udi_uhci.  Strict ISO
 * C90, one region.
 *
 * Bind (once, from the PCI bridge):
 *   1. PCI command: memory space and bus master on.
 *   2. Capability registers (§2.2): CAPLENGTH, HCSPARAMS, HCCPARAMS.
 *   3. BIOS hand-off (§5.1): USB legacy support capability in the EECP
 *      chain; HC OS Owned; up to 1 s for HC BIOS Owned to clear; every
 *      SMI off.  A BIOS that never lets go is logged and overruled
 *      (-DEHCI_HANDOFF_STRICT fails the bind instead).
 *   4. Stop (Run/Stop 0, HCHalted), HCRESET (§2.3.1), CONFIGFLAG 0.
 *   5. Schedules: a 1024-entry periodic frame list whose entries all
 *      point at one skeleton QH, and an async ring holding only the
 *      head QH (H bit).  Run/Stop, PSE, ASE, ITC 1 ms; CONFIGFLAG 1
 *      routes every port to the EHCI (§4.2); port power on.
 * On a platform node (udi_x_platform 0.9 draft: "generic-ehci",
 * "allwinner,sun8i-h3-ehci") steps 1 and 3 do not exist: there is no
 * configuration space; register set 0 is the node's reg[0] (mapped as
 * far as it reaches, at most 1 KiB), interrupt 0 its first interrupt.
 * See bind_attr_got for the H3's clocks, resets and PHY.  ChipIdea
 * dual-role cores in host mode are platform nodes too, with registers
 * and rules of their own: see "ChipIdea cores" below.
 * With -DEHCI_HANDOFF_ONLY it stops after step 4 instead (the first
 * slice): every port stays with the companions, the controller halted,
 * no udi_usbhc child, and a 250 ms port watch gives back ports that
 * QEMU's EHCI returns to itself on disconnect.
 *
 * Ports (§4.2.2): a connect with LineStatus K is a low-speed device:
 * Port Owner 1 (to the companion) at once, before any reset.  Otherwise
 * the port is reset (50 ms, USB 2.0 7.1.7.5); enabled afterwards means
 * high speed, still disabled means full speed: Port Owner 1.  A port the
 * companion owns is invisible to udi_usbd (no connect, no change).
 *
 * Schedules (§4.8, §4.10): every open endpoint owns one QH, linked
 * after the async head (control, bulk) or after the periodic skeleton
 * (interrupt: S-mask 0x01, polled once a frame) from EP_OPEN to
 * EP_CLOSE.
 *
 * Split transactions (§4.12; USB 2.0 11.14-11.21): a full/low-speed
 * endpoint behind a high-speed hub gets a QH with EPS full/low, the
 * hub's address and port (udi_usbhc tt_hub/tt_port, filled by udi_usbd)
 * and, for control, the C flag; the HC runs the start/complete-split
 * handshake itself (NYET, ERR, Missed Micro-Frame and the split state
 * in the overlay are its business).  Interrupt splits start in one
 * microframe Y of 0..3 (the least loaded in that TT) and complete in
 * Y+2..Y+4 (C-mask 0x1C << Y), once a frame; each TT's periodic load is
 * kept under USB 2.0 11.18.1's 1157 FS byte times a frame (bus times
 * from 5.11.3), and an endpoint that does not fit is refused.
 *
 * Halts: a qTD that halts with no error bit is a STALL.  The transfer
 * completes UDI_USB_STALL; the QH comes off its list and, once the HC
 * has let go of it, gets a fresh overlay and goes back on its list, so
 * the endpoint stays usable.  Its data toggle is the driver's (DTC=1):
 * EP_RESET, which udi_usbd sends after CLEAR_FEATURE(ENDPOINT_
 * HALT), makes the next transfer start with DATA0 (USB 2.0 9.4.5).  A
 * class driver must not have transfers running on the endpoint between
 * its CLEAR_HALT request and the ack: one that ran with the old toggle
 * after the device reset its own would be lost.
 *
 * One transfer per endpoint is on the hardware at a time, in chunks:
 * [SETUP] [one data qTD of up to 16 KiB] [status].  The data qTD points into page-sized bounce buffers (any pages: a qTD has five
 * page pointers); OUT data is copied in before the chunk goes live, IN
 * data copied out after.  QHs use DTC=1: the driver keeps each
 * endpoint's data toggle and puts it in the qTD.
 *
 * A chunk starts by writing the idle QH's overlay Next qTD pointer.  A
 * chunk that ends cleanly (no halt; the overlay idle on its last qTD)
 * leaves the QH linked and idle, ready for the next one.  Anything else
 * (halt, abort, timeout, close) takes the QH off its list first: off
 * the async ring, then the Interrupt on Async Advance doorbell (§4.8.2)
 * proves the HC holds no cached copy; off the periodic list, two ticks
 * (>= 1 frame).  Only then is the overlay reset and the QH linked again
 * (or freed).  Chunk memory of an unclean chunk sits in quarantine for
 * two full ticks as in udi_uhci.
 *
 * Interrupts: the preprocessing list reads USBSTS (BAR0 + CAPLENGTH + 4,
 * CAPLENGTH read at run time), claims USBINT/USBERRINT/PCD/HSE and
 * writes them back.  IAA is never enabled nor cleared there: the
 * doorbell polls it.  A repeating 10 ms timer scans for finished qTDs
 * anyway, times transfers out and polls the ports every 100 ms.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD-style terms as the
 * UDI reference implementation.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_PCI_VERSION
#define UDI_PCI_VERSION		0x101
#endif
#ifndef UDI_USBHC_VERSION
#define UDI_USBHC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_usbhc.h>

#ifdef EHCI_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

/* ---- registers (EHCI 1.0) ---------------------------------------------- */

/*
 * ChipIdea cores (i.MX, Zynq, Tegra20): one port, no companion and no
 * CONFIGFLAG or CTRLDSSEGMENT.  The block starts with 256 bytes of its
 * own, the EHCI capability registers follow, and all accesses here are
 * relative to these.  A reset leaves the controller neither host nor
 * device: USBMODE chooses.  The transaction translator in the root port
 * for full- and low-speed devices is not used: such a device needs a
 * high-speed hub.
 *
 * The Tegra build has separate properties and cannot bind PCI or USB1.
 * It checks its register grant, the whole block.
 */
#define CI_CAP_OFFSET		0x100
#define CI_MIN_LEN		0xAC	/* from there, with USBMODE */
#define CI_ID			0x000	/* of the block; never 0 */
#define CI_HCC_LPM		0x00020000UL	/* in HCCPARAMS: another
						   layout, USBMODE at 0xC8 */
#define CI_TXFILLTUNING		0x24	/* from the operational registers */
#define CI_USBMODE		0x68
#define CI_USBMODE_CM		0x00000003	/* 0 idle, 2 device, 3 host */
#define CI_USBMODE_HOST		0x00000003
#define CI_USBMODE_SDIS		0x00000010	/* a whole packet in the FIFO
						   before it is sent */
#define CI_PS_PHY		0xF2000000UL	/* PTS, STS, PTW, PTS2 */
#define CI_PS_SPEED(x)		(((x) >> 26) & 3)	/* PSPD */
#define CI_PSPD_HIGH		2
#ifdef EHCI_TEGRA20
#ifdef EHCI_HANDOFF_ONLY
#error "Tegra host has no PCI companion handoff"
#endif
#define TEGRA_HOST 1
#define CHIPIDEA(rd) 1
#define CI_KNOWN(rd) 1
#else
#define TEGRA_HOST 0
#define CHIPIDEA(rd) ((rd)->chipidea)
#define CI_KNOWN(rd) ((rd)->ci_known)
#endif
#define EHCI_MAP_LEN		0x400	/* ICH: 1 KiB memory BAR */
#define EHCI_MIN_LEN		0x54	/* CAPLENGTH 0x0C, one port */

/* capability registers, BAR0 + 0 (§2.2) */
#define EHCI_CAPLENGTH		0x00	/* byte; HCIVERSION at 0x02 */
#define EHCI_HCSPARAMS		0x04
#define EHCI_HCCPARAMS		0x08
#define EHCI_HCS_N_PORTS(x)	((x) & 0x0F)
#define EHCI_HCS_PPC		0x00000010
#define EHCI_HCS_N_PCC(x)	(((x) >> 8) & 0x0F)
#define EHCI_HCS_N_CC(x)	(((x) >> 12) & 0x0F)
#define EHCI_HCC_PFLF		0x00000002	/* programmable list size */
#define EHCI_HCC_EECP(x)	(((x) >> 8) & 0xFF)

/* operational registers, BAR0 + CAPLENGTH (§2.3) */
#define EHCI_USBCMD		0x00
#define EHCI_CMD_RS		0x00000001
#define EHCI_CMD_HCRESET	0x00000002
#define EHCI_CMD_PSE		0x00000010
#define EHCI_CMD_ASE		0x00000020
#define EHCI_CMD_IAAD		0x00000040
#define EHCI_CMD_ITC_1MS	0x00080000	/* 8 microframes */
#define EHCI_USBSTS		0x04
#define EHCI_STS_USBINT		0x00000001
#define EHCI_STS_ERRINT		0x00000002
#define EHCI_STS_PCD		0x00000004
#define EHCI_STS_HSE		0x00000010
#define EHCI_STS_IAA		0x00000020
#define EHCI_STS_HCH		0x00001000
#define EHCI_STS_W1C		0x0000003F
/* what the interrupt handler claims and clears (not IAA, not FLR) */
#define EHCI_STS_INTRS		(EHCI_STS_USBINT | EHCI_STS_ERRINT | \
				 EHCI_STS_PCD | EHCI_STS_HSE)
#define EHCI_USBINTR		0x08
#define EHCI_FRINDEX		0x0C
#define EHCI_CTRLDSSEGMENT	0x10
#define EHCI_PERIODICLISTBASE	0x14
#define EHCI_ASYNCLISTADDR	0x18
#define EHCI_CONFIGFLAG		0x40
#define EHCI_PORTSC(n)		(0x44 + 4 * (n))
#define EHCI_PS_CCS		0x00000001
#define EHCI_PS_CSC		0x00000002
#define EHCI_PS_PE		0x00000004
#define EHCI_PS_PEC		0x00000008
#define EHCI_PS_OCA		0x00000010
#define EHCI_PS_OCC		0x00000020
#define EHCI_PS_SUSP		0x00000080
#define EHCI_PS_PR		0x00000100
#define EHCI_PS_LS(x)		(((x) >> 10) & 3)
#define EHCI_PS_LS_K		1		/* low-speed device */
#define EHCI_PS_PP		0x00001000
#define EHCI_PS_PO		0x00002000
#define EHCI_PS_W1C		(EHCI_PS_CSC | EHCI_PS_PEC | EHCI_PS_OCC)

/* PCI configuration space */
#define EHCI_PCI_COMMAND	0x04
#define EHCI_PCI_CMD_MEM	0x0002
#define EHCI_PCI_CMD_MASTER	0x0004
#define EHCI_EC_LEGSUP		1	/* extended capability ID (§2.1.7) */
#define EHCI_LEGSUP_BIOS	0x00010000	/* HC BIOS Owned Semaphore */
/* USBLEGCTLSTS (§2.1.8): enables 0 (all SMIs off), W1C status 31:29 */
#define EHCI_LEGCTL_CLEAR	0xE0000000

#define EHCI_MAX_PORTS		15
#define EHCI_HANDOFF_MS		1000	/* BIOS release budget */
#define EHCI_HANDOFF_POLL_MS	10
#define EHCI_HALT_MS		20	/* 16 microframes = 2 ms, and slack */
#define EHCI_RESET_MS		250
#define EHCI_WATCH_MS		250

/* ---- data structures (§3), 64-bit formats (appendix B) ------------------ */

/* link pointers */
#define EHCI_LINK_T		0x00000001
#define EHCI_LINK_QH		0x00000002	/* Typ 01 */

/* qTD (§3.5): 32 bytes + 5 high buffer dwords */
#define QTD_NEXT		0x00
#define QTD_ALT			0x04
#define QTD_TOKEN		0x08
#define QTD_BUF(i)		(0x0C + 4 * (i))
#define QTD_BUFHI(i)		(0x20 + 4 * (i))
#define TOK_ACTIVE		0x00000080
#define TOK_HALTED		0x00000040
#define TOK_DBE			0x00000020
#define TOK_BABBLE		0x00000010
#define TOK_XACT		0x00000008
#define TOK_MMF			0x00000004
#define TOK_ERRS		(TOK_HALTED | TOK_DBE | TOK_BABBLE | \
				 TOK_XACT | TOK_MMF)
#define TOK_PID_OUT		0x00000000
#define TOK_PID_IN		0x00000100
#define TOK_PID_SETUP		0x00000200
#define TOK_CERR3		0x00000C00
#define TOK_IOC			0x00008000
#define TOK_BYTES(n)		((udi_ubit32_t)(n) << 16)
#define TOK_GET_BYTES(t)	(((t) >> 16) & 0x7FFF)
#define TOK_DT			0x80000000UL

/* QH (§3.6): 48 bytes + 5 high buffer dwords */
#define QH_HLINK		0x00
#define QH_CHARS		0x04
#define QH_CAPS			0x08
#define QH_CUR			0x0C
#define QH_OVL			0x10	/* overlay: a qTD */
#define QHC_EPS_FULL		0x00000000
#define QHC_EPS_LOW		0x00001000
#define QHC_EPS_HIGH		0x00002000
#define QHC_DTC			0x00004000
#define QHC_H			0x00008000
#define QHC_MPS(n)		((udi_ubit32_t)(n) << 16)
#define QHC_C			0x08000000	/* FS/LS control endpoint */
#define QHK_SMASK(m)		((udi_ubit32_t)(m))
#define QHK_CMASK(m)		((udi_ubit32_t)(m) << 8)
#define QHK_HUB(a)		((udi_ubit32_t)(a) << 16)
#define QHK_PORT(p)		((udi_ubit32_t)(p) << 23)
#define QHK_MULT1		0x40000000

#define EHCI_PAGE		4096
#define EHCI_FRAMES		1024

/* iTD (§3.3): 16 dwords, one descriptor slot */
#define ITD_NEXT		0x00
#define ITD_TR(u)		(0x04 + 4 * (u))	/* microframe u */
#define ITD_BP(i)		(0x24 + 4 * (i))	/* buffer page i */
#define ITR_ACTIVE		0x80000000UL
#define ITR_DBE			0x40000000UL
#define ITR_BABBLE		0x20000000UL
#define ITR_XACT		0x10000000UL
#define ITR_LEN(n)		((udi_ubit32_t)(n) << 16)
#define ITR_GET_LEN(t)		(((t) >> 16) & 0xFFF)
#define ITR_IOC			0x00008000UL
#define ITR_PG(p)		((udi_ubit32_t)(p) << 12)
#define ITD_DIR_IN		0x00000800UL		/* page 1 */
#define EHCI_LINK_TYP(l)	(((l) >> 1) & 3)	/* 0 iTD, 1 QH */

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define EHCI_META_BUS		1
#define EHCI_META_HC		2

#define EHCI_OPS_DEV		1
#define EHCI_OPS_HC		2
#define EHCI_OPS_IRQ		3

#define EHCI_CB_BUS_BIND	1
#define EHCI_CB_GCB		2
#define EHCI_CB_INTR		3
#define EHCI_CB_INTR_EVENT	4
#define EHCI_CB_EVENT		5
#define EHCI_CB_INTR_DETACH	6

/* ---- tunables ---------------------------------------------------------- */

#ifndef EHCI_TICK_MS
#define EHCI_TICK_MS		10	/* scan / timeout / quarantine tick */
#endif
#define EHCI_POLL_TICKS		((100 + EHCI_TICK_MS - 1) / EHCI_TICK_MS)

#define EHCI_SLOT		64	/* descriptor slot: a qTD; a QH is 2 */
#define EHCI_SLOTS_PER_PAGE	(EHCI_PAGE / EHCI_SLOT)
#define EHCI_NDESC_PAGES	8	/* 512 slots: iTD rings need room */
#define EHCI_NSLOT		(EHCI_NDESC_PAGES * EHCI_SLOTS_PER_PAGE)
#define EHCI_NBB		16	/* bounce pages */
#define EHCI_PG_FL		0
#define EHCI_PG_DESC		1
#define EHCI_PG_BB		(EHCI_PG_DESC + EHCI_NDESC_PAGES)
#define EHCI_NPAGE		(EHCI_PG_BB + EHCI_NBB)
#define EHCI_DMAP_WORDS		(EHCI_NSLOT / 32)

#define EHCI_CHUNK_PAGES	4
#define EHCI_CHUNK_MAX		(EHCI_CHUNK_PAGES * EHCI_PAGE)

#define EHCI_NEP		32
#define EHCI_NTT		8	/* transaction translators in use */
#define EHCI_TT_FRAME		1157	/* USB 2.0 11.18.1: FS byte times of
					   periodic splits per frame and TT */
#define EHCI_TT_UFRAMES		4	/* start-split microframes 0..3 */
#define EHCI_NXFER		64
/* udi_usbhc limits stated in the bind ack: transfers
   are cut into chunks, so these are policy, not hardware limits */
#define EHCI_MAX_XFER		0x100000UL	/* 1 MiB per call */
#define EHCI_MAX_CTRL		0xFFFFU		/* any wLength */
#define EHCI_MAX_ISOC_PKTS	1024
#define EHCI_NPORTQ		8
#define EHCI_NONE		0xFF
#define EHCI_NUM_INTR_EVENT_CBS	4
#define EHCI_NEV		(EHCI_MAX_PORTS + 1)	/* ports + HC error */

#define EHCI_PORT_RESET_MS	50	/* USB 2.0 7.1.7.5: root port */
#define EHCI_PORT_PR_MS		5	/* §2.3.9: PR clears within 2 ms */
#define EHCI_DOORBELL_MS	100

/* skeleton slots */
#define SK_ASYNC		0	/* async head QH (slots 0-1) */
#define SK_PERIODIC		2	/* periodic skeleton QH (slots 2-3) */
#define SK_N			4

/* software lists */
#define L_ASYNC			0
#define L_PERIODIC		1

/* ---- the register-script interpreter (udi_atl1e's) ---------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	48
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	200	/* register reads per poll round */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 * Entries are 16 bytes {op, offset, a, b}; reads store into a.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16: entry.a = [off] */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

#ifndef EHCI_HANDOFF_ONLY
/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing, raises no
 * event); labels 1-3 read USBSTS at BAR0 + CAPLENGTH + 4.  All ones
 * (device gone) and none of EHCI_STS_INTRS set are UNCLAIMED (the line
 * is shared with the UHCI companions); else those bits are written back
 * and are the intr_result.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
#ifdef EHCI_TEGRA20
	IMM(R2, 0x40), /* validated before interrupt attachment */
#else
	IMM(R1, 0), IMM(R2, 0),
	{ UDI_PIO_IN_IND + R2, B1, R1 },		/* CAPLENGTH */
#endif
	{ UDI_PIO_ADD_IMM + R2, B4, EHCI_USBSTS },
	IMM(R0, 0),
	{ UDI_PIO_IN_IND + R0, B4, R2 },		/* USBSTS */
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B4, 1 },
	SKIPNZ(R1), BR(9),				/* ~0: gone */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, EHCI_STS_INTRS },
	SKIPNZ(R1), BR(9),				/* not ours */
	{ UDI_PIO_OUT_IND + R1, B4, R2 },		/* W1C */
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};
#endif

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

struct ehci_rdata;
typedef void ehci_done_t(struct ehci_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_boolean_t	timed_out;	/* the last run ended in a poll */
	udi_pio_handle_t pio;
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	ehci_done_t	*done;
} ehci_eng_t;

#ifndef EHCI_HANDOFF_ONLY
struct ehci_rdata;
struct ehci_walk;
/* page idx of a walk's set: FALSE past the last */
typedef udi_boolean_t ehci_page_fn_t(struct ehci_rdata *rd, unsigned idx,
				     udi_dma_handle_t *h);
/* a walk's round is over: TRUE to go round again (idx reset) */
typedef udi_boolean_t ehci_end_fn_t(struct ehci_rdata *rd,
				    struct ehci_walk *w);

/*
 * A walk: udi_dma_sync over a set of DMA pages, one page after the
 * other on its own cb, then end().  udi_dma_sync may call back before
 * it returns; the loop in walk_run absorbs that (no recursion).
 */
typedef struct ehci_walk {
	udi_cb_t	*gcb;
	udi_boolean_t	busy, inl, wait, async;
	udi_ubit8_t	flags;		/* UDI_DMA_IN / UDI_DMA_OUT */
	unsigned	idx;
	ehci_page_fn_t	*page;
	ehci_end_fn_t	*end;
} ehci_walk_t;

/* a link word written to a structure the controller can reach */
#define EHCI_LQ		48
typedef struct {
	udi_ubit8_t	*p;
	udi_ubit32_t	v;
} ehci_lq_t;
#endif

#ifndef EHCI_HANDOFF_ONLY
/* CTRL engine operations (after the bind's hand-off) */
#define C_NONE		0
#define C_INIT		1
#define C_STOP		2
#define C_POLL		3
#define C_PORT		4
#define C_DOORBELL	5
#define C_FRAME		6	/* read FRINDEX, schedule isochronous */

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} ehci_page_t;

/* endpoint states */
#define EP_FREE		0
#define EP_OPEN		1
#define EP_CLOSING	2	/* no new transfers; QH off its list */
#define EP_OPENING	3	/* isochronous: ring memory being allocated */

/* QH unlink states */
#define UL_NONE		0	/* linked (or free) */
#define UL_PENDING	1	/* off the async ring, doorbell wanted */
#define UL_RINGING	2	/* the doorbell is ringing for it */
#define UL_FRAME	3	/* off the periodic list, until ul_until */
#define UL_STOP		4	/* waits for the controller to stop */

typedef struct {
	udi_ubit8_t	state;
	udi_ubit32_t	cid;		/* the client's ep_handle (X4) */
	udi_ubit8_t	addr, epn, type, in, list;
	udi_ubit8_t	toggle;		/* next data PID (bulk, interrupt) */
	udi_ubit32_t	kill_qtd;	/* bus address of an aborted data qTD */
	udi_ubit8_t	next;		/* list chain */
	udi_ubit8_t	qhead, qtail;	/* transfer queue (xfer indices) */
	udi_ubit8_t	ul;		/* UL_* */
	udi_ubit16_t	mps;
	udi_ubit16_t	qh;		/* first of its two slots, 0 none */
	udi_ubit32_t	ul_until;
	udi_usbhc_ep_cb_t *ep_cb;	/* ABORT/CLOSE waiting for a copy;
					   isochronous OPEN in progress */
	struct ehci_iso *iso;		/* isochronous ring, else NULL */
	/* periodic split: the TT's bandwidth this endpoint holds */
	udi_ubit8_t	tt;		/* rd->tt index, EHCI_NONE */
	udi_ubit8_t	tt_uf;		/* start-split microframe */
	udi_ubit16_t	tt_cost;	/* FS byte times per frame */
} ehci_ep_t;

/* a transaction translator with periodic splits scheduled through it */
typedef struct {
	udi_ubit8_t	hub, port;	/* port 0: the hub's single TT */
	udi_ubit8_t	users;		/* endpoints holding bandwidth */
	udi_ubit16_t	load[EHCI_TT_UFRAMES];	/* by start microframe */
} ehci_tt_t;

/* transfer states */
#define XS_FREE		0
#define XS_QUEUED	1	/* waiting for its (next) chunk */
#define XS_ACTIVE	2	/* a chunk is on the hardware */
#define XS_COPY		3	/* IN data being copied out */

/* transfer phases */
#define X_SETUP		0	/* control: nothing sent yet */
#define X_DATA		1
#define X_STATUS	2	/* control: only the status stage is left */

typedef struct ehci_xfer_s {
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t	state, phase, ep, next;
	udi_ubit8_t	toggle;		/* control data stage toggle */
	udi_ubit8_t	abort_res;	/* != 0: abort when the copy ends */
	udi_boolean_t	in, short_seen, timed;
	udi_ubit32_t	off;		/* data stage bytes done */
	udi_ubit32_t	deadline;	/* tick (timed) */
	/* the current chunk */
	udi_ubit16_t	c_slot, c_nslot;	/* descriptor slot run */
	udi_ubit16_t	c_setup, c_data, c_stat;	/* qTD slots or 0 */
	udi_ubit16_t	c_last;			/* last qTD slot */
	udi_ubit8_t	c_bb[EHCI_CHUNK_PAGES];	/* bounce pages */
	udi_ubit8_t	c_nbb, c_tog, copy_k;
	udi_ubit32_t	c_len;			/* data bytes */
	udi_ubit32_t	c_actual;
	udi_ubit32_t	c_err;			/* TOK_* error bits */
	udi_boolean_t	c_short, c_stdone, c_clean;
	/* isochronous */
	udi_boolean_t	i_started;
	udi_ubit16_t	i_sched, i_done;	/* packets linked, copied */
	udi_ubit32_t	i_start;		/* microframe of packet 0 */
	udi_ubit32_t	i_uf;			/* of the next to schedule */
	udi_ubit32_t	i_off;			/* its data offset */
} ehci_xfer_t;

/*
 * Isochronous rings (see "isochronous" below).  An entry is one iTD:
 * the packets of one transfer that fall into one frame.
 */
#define EHCI_ISO_RING		16	/* entries (frames ahead), at most */
#define EHCI_ISO_PAGES		48	/* bounce pages an endpoint, at most:
					   The original host grants 96 DMA pages in all
					   by default; 3 x 1024 bytes a
					   microframe gets an 8-frame ring */
#define EHCI_ISO_MARGIN		2	/* frames between FRINDEX and the
					   first one linked (§4.7.2.1) */
#define EHCI_ISO_PPF_MAX	6	/* pages a frame: 8 x 3 x 1024 */
#define EHCI_ISO_BUDGET		6000	/* periodic bytes a microframe:
					   80 % of 7500 (USB 2.0 5.6.4) */
#define EHCI_ISO_AHEAD		8000	/* explicit start: uframes ahead */

#define IR_FREE		0
#define IR_LINKED	1	/* in the frame list */
#define IR_DONE		2	/* retired or its frame over; unlinked */
#define IR_HOLD		3	/* copied (or abandoned): reusable once
				   FRINDEX is past its frame */

typedef struct {
	udi_ubit8_t	state, xi, npk;
	udi_boolean_t	last;		/* holds the transfer's last packet */
	udi_ubit16_t	slot;		/* the iTD */
	udi_ubit16_t	pkt0;		/* first packet (transfer index) */
	udi_ubit32_t	frame;		/* 32-bit frame number */
	udi_ubit32_t	off;		/* data_buf offset of pkt0 */
	udi_ubit32_t	len;		/* bytes asked for (sum of plen) */
	udi_ubit8_t	uf[8];		/* microframe of each packet */
	udi_ubit16_t	plen[8];
} ehci_iso_fr_t;

typedef struct ehci_iso {
	ehci_iso_fr_t	fr[EHCI_ISO_RING];
	ehci_page_t	pg[EHCI_ISO_PAGES];
	udi_ubit8_t	rec[8 * UDI_USB_ISOC_REC];	/* copy-out */
	udi_ubit8_t	ppf, mult, nring;
	udi_ubit8_t	head, n, ncp;	/* oldest, in use, copied (held) */
	udi_ubit8_t	copy_k;		/* 0 records, k: packet k-1 */
	udi_ubit16_t	copy_off;	/* bytes of that packet copied */
	udi_boolean_t	copying;
	udi_boolean_t	next_valid;
	udi_ubit16_t	npg, nslot;	/* allocated (open, free) */
	udi_ubit32_t	ival;		/* microframes between packets */
	udi_ubit32_t	next_uf;	/* ASAP: after the last packet */
	udi_ubit32_t	bw;		/* bytes a microframe reserved */
} ehci_iso_t;
#endif

typedef struct ehci_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* parent channel event (bind) */
	udi_pio_handle_t mmio;		/* BAR0 */
	udi_pio_handle_t cfg;		/* PCI configuration space, or the
					   first bytes of a ChipIdea block */
	udi_index_t	init_i;
#ifndef EHCI_HANDOFF_ONLY
	ehci_walk_t	w_eng;		/* bring-up: schedule out (eng.gcb) */
	ehci_walk_t	w_flush;	/* publish writes, then links */
	ehci_walk_t	w_sweep;	/* controller writes in, then scan */
	udi_ubit8_t	sw_want;	/* SW_* the sweep runs at its end */
	udi_ubit8_t	lq_n;
	ehci_lq_t	lq[EHCI_LQ];	/* links not yet published */
#endif
	udi_boolean_t	platform;	/* platform node: no config space */
	udi_boolean_t	chipidea;	/* a ChipIdea core's node */
	udi_boolean_t	ci_known;	/* its ID register is there */
	udi_boolean_t	ci_sdis;	/* it must not stream */
	udi_ubit32_t	ci_phy;		/* CI_PS_PHY as the platform set it */
	udi_ubit32_t	cap_off;	/* of the capability registers */
	udi_ubit32_t	map_len;	/* register set 0 bytes mapped */
	udi_ubit8_t	attr[40];	/* an enumeration attribute read */
	ehci_eng_t	eng;

	/* hand-off */
	udi_ubit8_t	step;
	udi_ubit8_t	walk;		/* capabilities followed */
	udi_ubit8_t	caplen, nports, ncc;
	udi_ubit8_t	ncomp;		/* ports that have a companion */
	udi_boolean_t	ppc;
	udi_ubit8_t	eecp;		/* chain cursor */
	udi_ubit8_t	legsup;		/* USB legacy support cap, 0 none */
	udi_boolean_t	bios_kept;	/* hand-off timed out */
	udi_timestamp_t	t_os;		/* OS semaphore set */
	udi_ubit16_t	e_tmp[2 + EHCI_MAX_PORTS + 2];
	udi_ubit32_t	before_cmd, before_sts, before_cf;
	udi_boolean_t	stopping;	/* unbind / stop in progress */
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting */
#ifdef EHCI_HANDOFF_ONLY
	udi_boolean_t	watch_armed;	/* watch timer pending on eng.gcb */
	udi_ubit32_t	n_reclaimed;	/* ports given back to companions */
#else
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;	/* for IN buffers we allocate */
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_boolean_t	intr_on;	/* interrupt attached */
	udi_boolean_t	have_path;	/* buf_path allocated */
	udi_mgmt_cb_t	*detach_mgmt;	/* UNBIND, acked when all is freed */
	udi_cb_t	*tick_gcb;
	ehci_page_t	pg[EHCI_NPAGE];

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_boolean_t	want_init, want_stop, want_poll;
	udi_boolean_t	init_for_bind;	/* INIT finishes a usbhc bind */
	udi_boolean_t	attached;	/* parent bind finished */
	udi_usbhc_port_cb_t *port_cb;	/* in progress */
	udi_usbhc_port_cb_t *portq[EHCI_NPORTQ];
	udi_ubit8_t	pq_head, pq_n;
	udi_ubit32_t	portsc[EHCI_MAX_PORTS];

	/* controller */
	udi_boolean_t	hc_running, dead;
	udi_ubit32_t	now;		/* ticks */
	udi_ubit8_t	poll_ticks;
	udi_boolean_t	starved;	/* a chunk waits for memory */
	udi_ubit32_t	n_released;	/* devices given to the companions */

	/* isochronous: FRINDEX extended to 32 bits (microframes) */
	udi_boolean_t	want_frame, fr_seen;
	udi_ubit32_t	fr_uf;
	udi_ubit32_t	fr_tick;	/* rd->now at the last read */
	udi_ubit32_t	iso_bw;		/* reserved, bytes a microframe */

	/* usbhc child */
	udi_boolean_t	bound;
	udi_channel_t	hc_ch;
	udi_usbhc_bind_cb_t *bind_cb;	/* bind in progress */
	udi_usbhc_bind_cb_t *unbind_cb;
	udi_usbhc_event_cb_t *ev_cb[EHCI_NEV];
	udi_boolean_t	ev_busy[EHCI_NEV];

	/* descriptor slots and bounce pages */
	udi_ubit32_t	dmap[EHCI_DMAP_WORDS];
	udi_ubit32_t	qd[3][EHCI_DMAP_WORDS];	/* quarantine generations */
	udi_ubit32_t	bmap, qb[3];
	udi_ubit8_t	list_first[2];

	ehci_tt_t	tt[EHCI_NTT];	/* periodic split budgets */

	/* allocated at bind: rdata must stay under UDI_MIN_ALLOC_LIMIT */
	ehci_ep_t	*ep;		/* [EHCI_NEP] */
	ehci_xfer_t	*xf;		/* [EHCI_NXFER] */
#endif
} ehci_rdata_t;

/* ---- script building and running ---------------------------------------- */

static void
s_begin(ehci_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(ehci_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAXENT - 1);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define W16(e, o, v)	s_op((e), OP_W16, (o), (v), 0)
#define W8(e, o, v)	s_op((e), OP_W8, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value a read entry stored */
static udi_ubit32_t
s_val(ehci_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_eng_t *e = &rd->eng;

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(ehci_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT) {
		if (e->poll_ms > 0) {
			e->poll_ms--;
			e->mem[0] -= 16;		/* re-run that poll */
			eng_wait(e, 1);
			return;
		}
		e->timed_out = TRUE;
		st = UDI_STAT_TIMEOUT;
	} else if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("ehci: register script failed (%d) at "
				 "entry %d\n", (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(ehci_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	ehci_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->timed_out = FALSE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- the hand-off ------------------------------------------------------- */

/* steps */
#define S_CMD		0	/* read PCI command */
#define S_MEM		1	/* memory space on; read capabilities */
#define S_CAPS		2	/* capabilities read */
#define S_WALK		3	/* an extended capability read */
#define S_OWNED		4	/* OS semaphore set, BIOS poll ended */
#define S_SMI		5	/* SMIs off; legacy registers read back */
#define S_STATE		6	/* operational state read */
#define S_HALTED	7	/* Run/Stop 0, HCHalted polled */
#define S_RESET		8	/* reset, ports released, read back */
#define S_WATCH		9	/* port watch: every PORTSC read */
#define S_WATCH_FIX	10	/* ports given back to the companions */
#define S_DONE		11	/* hand-off over */
#define S_CI_ID		12	/* ChipIdea: ID register read */

static void step(ehci_rdata_t *rd, udi_status_t st);
static void bind_fail(ehci_rdata_t *rd, udi_status_t st);
static void handoff_done(ehci_rdata_t *rd);

#ifdef EHCI_HANDOFF_ONLY
static void watch_tick(udi_cb_t *gcb);

static void
watch_arm(ehci_rdata_t *rd)
{
	udi_time_t t;

	if (rd->stopping) {
		if (rd->dmgmt_cb != NULL) {
			udi_mgmt_cb_t *cb = rd->dmgmt_cb;

			rd->dmgmt_cb = NULL;
			udi_devmgmt_ack(cb, 0, UDI_OK);
		}
		return;
	}
	t.seconds = 0;
	t.nanoseconds = EHCI_WATCH_MS * 1000000UL;
	rd->watch_armed = TRUE;
	udi_timer_start(watch_tick, rd->eng.gcb, t);
}

static void
watch_tick(udi_cb_t *gcb)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_eng_t *e = &rd->eng;
	udi_ubit8_t i;

	rd->watch_armed = FALSE;
	rd->step = S_WATCH;
	s_begin(e);
	for (i = 0; i < rd->nports; i++)
		rd->e_tmp[i] = (udi_ubit16_t)R32(e, rd->caplen +
						 EHCI_PORTSC(i));
	eng_run(e, rd->mmio, 0, step);
}

/* the watch's two steps (see the file comment, EHCI_HANDOFF_ONLY) */
static void
watch_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t v, op = rd->caplen;
	udi_ubit8_t i;

	if (st != UDI_OK || rd->step == S_WATCH_FIX) {
		watch_arm(rd);
		return;
	}
	rd->step = S_WATCH_FIX;
	s_begin(e);
	for (i = 0; i < rd->nports; i++) {
		v = s_val(e, rd->e_tmp[i]);
		if (v & EHCI_PS_PO)
			continue;
		if (rd->n_reclaimed < 8 || (rd->n_reclaimed & 63) == 0)
			udi_debug_printf("ehci: port %d came back to the EHCI "
					 "(PORTSC 0x%08x): to its companion "
					 "again (#%u)\n", (int)i + 1,
					 (udi_ubit32_t)v,
					 (unsigned)rd->n_reclaimed + 1);
		rd->n_reclaimed++;
		W32(e, op + EHCI_PORTSC(i), EHCI_PS_PP | EHCI_PS_PO);
	}
	if (e->n == 0) {
		watch_arm(rd);
		return;
	}
	eng_run(e, rd->mmio, 0, step);
}
#endif

/*
 * After a reset of a ChipIdea core: host mode, and the PHY interface that
 * the platform had chosen.  The mode bits must stick, except in QEMU's
 * usb-chipidea, which has neither them nor an ID register and is always
 * a host.  i.MX25 and i.MX6Q: no streaming, as in Linux, so that the
 * transmit FIFO cannot run dry within a packet.  Tegra20: TXFILLTUNING
 * threshold 10 and no scheduler overhead, written whole as Linux does.
 */
static void
ci_after_reset(ehci_rdata_t *rd)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen;

	RMW(e, op + CI_USBMODE, ~(udi_ubit32_t)CI_USBMODE_CM, CI_USBMODE_HOST |
	    (rd->ci_sdis ? CI_USBMODE_SDIS : 0));
	if (CI_KNOWN(rd))
		POLL(e, op + CI_USBMODE, CI_USBMODE_CM, CI_USBMODE_HOST);
	if (TEGRA_HOST)
		W32(e, op + CI_TXFILLTUNING, 10UL << 16);
	else if (CI_KNOWN(rd))
		RMW(e, op + EHCI_PORTSC(0), ~(udi_ubit32_t)(EHCI_PS_W1C |
		    CI_PS_PHY), rd->ci_phy);
}

static void
read_state(ehci_rdata_t *rd)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen;
	udi_ubit8_t i;

	rd->step = S_STATE;
	s_begin(e);
	rd->e_tmp[0] = (udi_ubit16_t)R32(e, op + EHCI_USBCMD);
	rd->e_tmp[1] = (udi_ubit16_t)R32(e, op + EHCI_USBSTS);
	if (!CHIPIDEA(rd))
		rd->e_tmp[2] = (udi_ubit16_t)R32(e, op + EHCI_CONFIGFLAG);
	for (i = 0; i < rd->nports; i++)
		rd->e_tmp[3 + i] = (udi_ubit16_t)R32(e, op + EHCI_PORTSC(i));
	eng_run(e, rd->mmio, 0, step);
}

static void
step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t v, w, op = rd->caplen;
	udi_ubit8_t i, n;

#ifdef EHCI_HANDOFF_ONLY
	if (rd->step == S_WATCH || rd->step == S_WATCH_FIX) {
		watch_step(rd, st);
		return;
	}
#endif
	if (st != UDI_OK) {
		udi_debug_printf("ehci: hand-off failed at step %d (%s)\n",
				 (int)rd->step, e->timed_out ?
				 "timed out" : "register access failed");
		bind_fail(rd, st);
		return;
	}
	switch (rd->step) {
	case S_CI_ID:
		v = s_val(e, rd->e_tmp[0]);
		rd->ci_known = v != 0;
		udi_debug_printf("ehci: ChipIdea core, ID 0x%08x%s\n",
				 (udi_ubit32_t)v,
				 rd->ci_known ? "" : " (not implemented)");
		rd->step = S_MEM;
		step(rd, UDI_OK);
		return;
	case S_CMD:
		rd->step = S_MEM;
		v = s_val(e, rd->e_tmp[0]) & 0xFFFF;
		w = v | EHCI_PCI_CMD_MEM;
#ifndef EHCI_HANDOFF_ONLY
		w |= EHCI_PCI_CMD_MASTER;
#endif
		s_begin(e);
		if (w != v) {
			W16(e, EHCI_PCI_COMMAND, w);
			eng_run(e, rd->cfg, 0, step);
			return;
		}
		/* FALLTHROUGH */
	case S_MEM:
		rd->step = S_CAPS;
		s_begin(e);
		rd->e_tmp[0] = R32(e, EHCI_CAPLENGTH);
		rd->e_tmp[1] = R32(e, EHCI_HCSPARAMS);
		rd->e_tmp[2] = R32(e, EHCI_HCCPARAMS);
		eng_run(e, rd->mmio, 0, step);
		return;
	case S_CAPS:
		v = s_val(e, rd->e_tmp[0]);
		w = s_val(e, rd->e_tmp[1]);
		rd->caplen = (udi_ubit8_t)(v & 0xFF);
		rd->nports = (udi_ubit8_t)EHCI_HCS_N_PORTS(w);
		rd->ncc = (udi_ubit8_t)EHCI_HCS_N_CC(w);
		i = (udi_ubit8_t)(rd->ncc * EHCI_HCS_N_PCC(w));
		rd->ncomp = i < rd->nports ? i : rd->nports;
		rd->ppc = (w & EHCI_HCS_PPC) != 0;
		rd->eecp = (udi_ubit8_t)EHCI_HCC_EECP(s_val(e, rd->e_tmp[2]));
		udi_debug_printf("ehci: EHCI %x.%02x, %d ports, %d companion "
				 "controllers, %s port power, EECP 0x%02x\n",
				 (unsigned)(v >> 24), (unsigned)((v >> 16) &
				 0xFF), (int)rd->nports, (int)rd->ncc,
				 rd->ppc ? "switched" : "fixed",
				 (unsigned)rd->eecp);
		if (CHIPIDEA(rd) && (rd->caplen != 0x40 || rd->nports != 1 ||
		    rd->ncc)) {
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (CHIPIDEA(rd) && !TEGRA_HOST &&
		    (s_val(e, rd->e_tmp[2]) & CI_HCC_LPM)) {
			udi_debug_printf("ehci: ChipIdea core with LPM "
					 "registers: not supported\n");
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->caplen < 0x0C || (rd->caplen & 3) != 0 ||
		    rd->nports == 0 ||
		    (udi_ubit32_t)rd->caplen + EHCI_PORTSC(rd->nports) >
		    rd->map_len) {
			udi_debug_printf("ehci: implausible capability "
					 "registers (CAPLENGTH 0x%02x)\n",
					 (unsigned)rd->caplen);
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
#ifndef EHCI_HANDOFF_ONLY
		if (s_val(e, rd->e_tmp[2]) & EHCI_HCC_PFLF)
			udi_debug_printf("ehci: programmable frame list: "
					 "using 1024 entries\n");
#endif
		if (CHIPIDEA(rd))
			udi_debug_printf("ehci: the root port requires high speed, use a hub for FS/LS\n");
		else if (rd->ncc == 0)
			udi_debug_printf("ehci: no companion controllers: "
					 "full- and low-speed devices will "
					 "not be reachable\n");
		if (rd->platform) {
			/* no PCI configuration space: no EECP chain, no
			   BIOS hand-off (the firmware left it reset) */
			udi_debug_printf("ehci: platform node, %d bytes of "
					 "registers: no BIOS hand-off\n",
					 (int)rd->map_len);
			read_state(rd);
			return;
		}
		rd->walk = 0;
		/* FALLTHROUGH */
	case S_WALK:
		if (rd->step == S_WALK) {
			v = s_val(e, rd->e_tmp[0]);
			if ((v & 0xFF) == EHCI_EC_LEGSUP) {
				rd->legsup = rd->eecp;
				udi_debug_printf("ehci: legacy support at "
						 "0x%02x: USBLEGSUP 0x%08x, "
						 "USBLEGCTLSTS 0x%08x\n",
						 (unsigned)rd->legsup,
						 (udi_ubit32_t)v,
						 (udi_ubit32_t)s_val(e,
						 rd->e_tmp[1]));
				rd->step = S_OWNED;
				rd->t_os = udi_time_current();
				s_begin(e);
				/* byte write: never touch the BIOS byte */
				W8(e, rd->legsup + 3, 1);
				rd->e_tmp[0] = R32(e, rd->legsup);
				eng_run(e, rd->cfg, 0, step);
				return;
			}
			rd->eecp = (udi_ubit8_t)((v >> 8) & 0xFC);
		}
		rd->step = S_WALK;
		if (rd->eecp >= 0x40 && rd->walk++ < 16) {
			s_begin(e);
			rd->e_tmp[0] = R32(e, rd->eecp);
			rd->e_tmp[1] = R32(e, rd->eecp + 4);
			eng_run(e, rd->cfg, 0, step);
			return;
		}
		udi_debug_printf("ehci: no legacy support capability: no BIOS "
				 "hand-off\n");
		read_state(rd);
		return;
	case S_OWNED:
		/* poll HC BIOS Owned every 10 ms, by the clock */
		if (s_val(e, rd->e_tmp[0]) & EHCI_LEGSUP_BIOS) {
			udi_time_t t = udi_time_since(rd->t_os);

			if (t.seconds * 1000UL + t.nanoseconds / 1000000UL <
			    EHCI_HANDOFF_MS) {
				s_begin(e);
				WAIT(e, EHCI_HANDOFF_POLL_MS);
				rd->e_tmp[0] = R32(e, rd->legsup);
				eng_run(e, rd->cfg, 0, step);
				return;
			}
			e->timed_out = TRUE;
		}
		if (e->timed_out) {
#ifdef EHCI_HANDOFF_STRICT
			udi_debug_printf("ehci: the BIOS did not release the "
					 "controller in %d ms\n",
					 EHCI_HANDOFF_MS);
			bind_fail(rd, UDI_STAT_TIMEOUT);
			return;
#else
			udi_debug_printf("ehci: the BIOS did not release the "
					 "controller in %d ms; taking it, "
					 "SMIs off\n", EHCI_HANDOFF_MS);
			rd->bios_kept = TRUE;
#endif
		}
		rd->step = S_SMI;
		s_begin(e);
		W32(e, rd->legsup + 4, EHCI_LEGCTL_CLEAR);
		rd->e_tmp[0] = R32(e, rd->legsup);
		rd->e_tmp[1] = R32(e, rd->legsup + 4);
		eng_run(e, rd->cfg, 0, step);
		return;
	case S_SMI:
		v = s_val(e, rd->e_tmp[0]);
		w = s_val(e, rd->e_tmp[1]);
		udi_debug_printf("ehci: %s: USBLEGSUP 0x%08x, USBLEGCTLSTS "
				 "0x%08x\n", (v & EHCI_LEGSUP_BIOS) ?
				 "taken, BIOS still claims it" : "OS owned",
				 (udi_ubit32_t)v, (udi_ubit32_t)w);
		read_state(rd);
		return;
	case S_STATE:
		rd->before_cmd = s_val(e, rd->e_tmp[0]);
		rd->before_sts = s_val(e, rd->e_tmp[1]);
		rd->before_cf = CHIPIDEA(rd) ? 0 : s_val(e, rd->e_tmp[2]);
		if (CHIPIDEA(rd)) {
			rd->ci_phy = s_val(e, rd->e_tmp[3]) & CI_PS_PHY;
			udi_debug_printf("ehci: found USBCMD 0x%08x USBSTS 0x%08x\n",
				(udi_ubit32_t)rd->before_cmd, (udi_ubit32_t)rd->before_sts);
		}
		else
			udi_debug_printf("ehci: found USBCMD 0x%08x USBSTS 0x%08x "
				 "CONFIGFLAG %d\n",
				 (udi_ubit32_t)rd->before_cmd,
				 (udi_ubit32_t)rd->before_sts,
				 (udi_ubit32_t)(rd->before_cf & 1));
		for (i = 0; i < rd->nports; i++) {
			v = s_val(e, rd->e_tmp[3 + i]);
			if (v & EHCI_PS_CCS)
				udi_debug_printf("ehci: port %d: device "
						 "present, owner %s%s "
						 "(PORTSC 0x%08x)\n",
						 (int)i + 1,
						 (v & EHCI_PS_PO) ?
						 "companion" : "EHCI",
						 (v & EHCI_PS_PE) ?
						 ", enabled" : "",
						 (udi_ubit32_t)v);
		}
		rd->step = S_HALTED;
		s_begin(e);
		W32(e, op + EHCI_USBINTR, 0);
		RMW(e, op + EHCI_USBCMD, ~(udi_ubit32_t)EHCI_CMD_RS, 0);
		POLL(e, op + EHCI_USBSTS, EHCI_STS_HCH, EHCI_STS_HCH);
		eng_run(e, rd->mmio, EHCI_HALT_MS, step);
		return;
	case S_HALTED:
		rd->step = S_RESET;
		s_begin(e);
		W32(e, op + EHCI_USBCMD, EHCI_CMD_HCRESET);
		POLL(e, op + EHCI_USBCMD, EHCI_CMD_HCRESET, 0);
		if (CHIPIDEA(rd))
			ci_after_reset(rd);
		W32(e, op + EHCI_USBINTR, 0);
		W32(e, op + EHCI_USBSTS, EHCI_STS_W1C);
		if (!CHIPIDEA(rd))
			W32(e, op + EHCI_CONFIGFLAG, 0);
		if (rd->ppc && !CHIPIDEA(rd))
			for (i = 0; i < rd->nports; i++)
				W32(e, op + EHCI_PORTSC(i),
				    EHCI_PS_PP | EHCI_PS_PO);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, op + EHCI_USBSTS);
		if (!CHIPIDEA(rd))
			rd->e_tmp[1] = (udi_ubit16_t)R32(e, op + EHCI_CONFIGFLAG);
		else if (TEGRA_HOST) {
			rd->e_tmp[1] = (udi_ubit16_t)R32(e, op + 0x24);
			rd->e_tmp[3] = (udi_ubit16_t)R32(e, op + 0x20);
		}
		for (i = 0; i < rd->nports; i++)
			rd->e_tmp[2 + i] = (udi_ubit16_t)R32(e,
						op + EHCI_PORTSC(i));
		eng_run(e, rd->mmio, EHCI_RESET_MS, step);
		return;
	case S_RESET:
		v = s_val(e, rd->e_tmp[0]);
		w = CHIPIDEA(rd) ? 0 : s_val(e, rd->e_tmp[1]);
		if (TEGRA_HOST)
			udi_debug_printf("ehci: Tegra TXFILLTUNING 0x%08x "
					 "BURSTSIZE 0x%08x\n",
				(udi_ubit32_t)s_val(e, rd->e_tmp[1]),
				(udi_ubit32_t)s_val(e, rd->e_tmp[3]));
		n = 0;
		for (i = 0; i < rd->nports; i++)
			if (s_val(e, rd->e_tmp[2 + i]) & EHCI_PS_PO)
				n++;
		/* Port Owner sticks only where there is a companion: none
		   in QEMU's aw-h3-ehci (N_CC 0), three for the six ports
		   of its cubieboard (N_CC * N_PCC) */
		if (!(v & EHCI_STS_HCH) || (w & 1) || n < rd->ncomp) {
			udi_debug_printf("ehci: release failed: USBSTS "
					 "0x%08x, CONFIGFLAG %d, %d of %d "
					 "ports with the companions\n",
					 (udi_ubit32_t)v,
					 (udi_ubit32_t)(w & 1), (int)n,
					 (int)rd->nports);
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->step = S_DONE;
		handoff_done(rd);
		return;
	}
}

#ifdef EHCI_HANDOFF_ONLY

/* ---- first slice: halted, every port on the companions ------------------ */

static void
handoff_done(ehci_rdata_t *rd)
{
	udi_debug_printf("ehci: halted, CONFIGFLAG 0: all %d ports on the "
			 "companions\n", (int)rd->nports);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	watch_arm(rd);
}

static void
bind_fail(ehci_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
ehci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	if (level == UDI_ENUMERATE_RELEASE)
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
	else
		udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
ehci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op,
		 udi_ubit8_t parent_id)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	/* the controller stays halted with every port on the companions */
	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_UNBIND && !rd->stopping) {
		rd->stopping = TRUE;
		if (rd->watch_armed) {
			udi_timer_cancel(rd->eng.gcb);
			rd->watch_armed = FALSE;
		} else if (rd->eng.busy && rd->step >= S_WATCH) {
			rd->dmgmt_cb = cb;	/* acked by watch_arm */
			return;
		}
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);

static void
ehci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
ehci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA in this slice */
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	udi_cb_alloc(bind_gcb_got, UDI_GCB(cb), EHCI_CB_GCB,
		     UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ehci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng.gcb = new_cb;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ehci_rdata_t *rd = gcb->context;

	rd->eng.mem = mem;
	rd->init_i = 0;
	rd->platform = FALSE;
	rd->map_len = EHCI_MAP_LEN;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, EHCI_MAP_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_eng_t *e = &rd->eng;

	if (rd->init_i++ == 0) {
		rd->mmio = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	}
	rd->cfg = h;
	rd->step = S_CMD;
	s_begin(e);
	rd->e_tmp[0] = R16(e, EHCI_PCI_COMMAND);
	eng_run(e, rd->cfg, 0, step);
}

static void
ehci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)cb;
	(void)st;
}

static void
ehci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	(void)cb;
}

/*
 * udiprops.txt names the udi_usbhc child ops (index 2); this build
 * enumerates no child, so they are never reached.  Stubs that refuse.
 */
static void
ehci_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ehci_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_usbhc_bind_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
ehci_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_usbhc_unbind_ack(cb);
}

static void
ehci_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	cb->status = cb->change = 0;
	udi_usbhc_port_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
ehci_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
ehci_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	cb->actual = 0;
	cb->result = UDI_USB_ERROR;
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
}

static void
ehci_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

#else /* !EHCI_HANDOFF_ONLY */

static void ctrl_sched(ehci_rdata_t *rd);
static void ctrl_step(ehci_rdata_t *rd, udi_status_t st);
static void hc_error(ehci_rdata_t *rd, udi_ubit32_t sts);
static void ep_kick(ehci_rdata_t *rd, udi_ubit8_t ei);
static void kick_all(ehci_rdata_t *rd);
static void chunk_after(ehci_rdata_t *rd, ehci_xfer_t *x);
static void unbind_continue(ehci_rdata_t *rd);
static void unbind_finish(ehci_rdata_t *rd);
static void free_all(ehci_rdata_t *rd);
static void attach_continue(ehci_rdata_t *rd, udi_status_t st);
static void bind_finish(ehci_rdata_t *rd, udi_status_t st);
static void ul_finish(ehci_rdata_t *rd, udi_ubit8_t ei);
static void ep_cb_maybe_done(ehci_rdata_t *rd, udi_ubit8_t ei);
static udi_boolean_t iso_abort_all(ehci_rdata_t *rd, udi_ubit8_t ei,
				   udi_ubit8_t res);
static void iso_xfer_abort(ehci_rdata_t *rd, struct ehci_xfer_s *x,
			   udi_ubit8_t res);
static void iso_close_maybe(ehci_rdata_t *rd, udi_ubit8_t ei);
static void iso_run(ehci_rdata_t *rd, udi_boolean_t fresh);
static void tt_release(ehci_rdata_t *rd, ehci_ep_t *ep);

/* ---- little-endian DMA access ------------------------------------------ */

/*
 * Descriptor words are shared with the controller, which reads and
 * writes them as whole 32-bit words: every access is one aligned 32-bit
 * load or store, the byte order fixed through a byte array.
 */
typedef union {
	udi_ubit32_t	w;
	udi_ubit8_t	b[4];
} ehci_le32_t;

static udi_ubit32_t
rd32(const void *p)
{
	ehci_le32_t u;

	u.w = *(const volatile udi_ubit32_t *)p;
	return (udi_ubit32_t)u.b[0] | ((udi_ubit32_t)u.b[1] << 8) |
	       ((udi_ubit32_t)u.b[2] << 16) | ((udi_ubit32_t)u.b[3] << 24);
}

static void
wr32(void *p, udi_ubit32_t v)
{
	ehci_le32_t u;

	u.b[0] = (udi_ubit8_t)(v & 0xFF);
	u.b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	u.b[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	u.b[3] = (udi_ubit8_t)((v >> 24) & 0xFF);
	*(volatile udi_ubit32_t *)p = u.w;
}

static udi_boolean_t
tick_reached(ehci_rdata_t *rd, udi_ubit32_t t)
{
	return (rd->now - t) < 0x80000000UL;
}

/* ---- descriptor slots and bounce pages ---------------------------------- */

static udi_ubit8_t *
slot_va(ehci_rdata_t *rd, udi_ubit16_t s)
{
	return (udi_ubit8_t *)rd->pg[EHCI_PG_DESC + s / EHCI_SLOTS_PER_PAGE].va
	       + (s % EHCI_SLOTS_PER_PAGE) * EHCI_SLOT;
}

static udi_ubit32_t
slot_bus(ehci_rdata_t *rd, udi_ubit16_t s)
{
	return rd->pg[EHCI_PG_DESC + s / EHCI_SLOTS_PER_PAGE].bus +
	       (udi_ubit32_t)(s % EHCI_SLOTS_PER_PAGE) * EHCI_SLOT;
}

static void
slot_bar(ehci_rdata_t *rd, udi_ubit16_t s)
{
	udi_dma_mem_barrier(rd->pg[EHCI_PG_DESC +
				   s / EHCI_SLOTS_PER_PAGE].dmah);
}

static void
desc_bar_all(ehci_rdata_t *rd)
{
	unsigned i;

	for (i = 0; i < EHCI_NDESC_PAGES; i++)
		udi_dma_mem_barrier(rd->pg[EHCI_PG_DESC + i].dmah);
}

static udi_ubit8_t *
bb_va(ehci_rdata_t *rd, udi_ubit8_t b)
{
	return rd->pg[EHCI_PG_BB + b].va;
}

static udi_ubit32_t
bb_bus(ehci_rdata_t *rd, udi_ubit8_t b)
{
	return rd->pg[EHCI_PG_BB + b].bus;
}

static void
bb_bar(ehci_rdata_t *rd, udi_ubit8_t b)
{
	udi_dma_mem_barrier(rd->pg[EHCI_PG_BB + b].dmah);
}

/* ---- cache coherence: udi_dma_sync ---------------
 *
 * The driver is correct on a non-coherent SoC (the H3) without relying
 * on uncached udi_dma_mem_alloc memory:
 *
 *   - Writes the controller can see.  Descriptors are filled while the
 *     controller cannot reach them (a new chunk's qTDs, an iTD, a QH
 *     being (re)linked, OUT data in bounce pages) with plain stores.  The
 *     one word that makes them reachable -- a QH's overlay Next qTD, a
 *     horizontal link, a frame-list entry, an iTD's Next -- goes through
 *     lwrite into a FIFO of links (rd->lq).  The flush walk syncs every
 *     DMA page UDI_DMA_OUT, then stores the oldest link, then syncs again,
 *     until the FIFO is empty: whatever a link points at reached memory
 *     before the link did, and links reach it in program order.  Reads of
 *     a link word go through lread (the newest queued value wins).  The
 *     async doorbell and the periodic unlink wait (UL_PENDING, UL_FRAME)
 *     count only from a flushed state (links_published).
 *   - Reads of what the controller wrote.  qTD tokens, QH overlays and
 *     iTD transaction words are read only after a sweep: the descriptor
 *     pages synced UDI_DMA_IN | UDI_DMA_OUT on the sweep cb (tick,
 *     interrupt, FRINDEX read, stop, isochronous close).  IN data is
 *     synced UDI_DMA_IN on the transfer's cb before each udi_buf_write.
 *   - Bring-up: the schedule (frame list, skeleton QHs) is synced out
 *     before the controller is started.
 */

/* sweep work (rd->sw_want) */
#define SW_SCAN		0x01	/* chunks, then isochronous rings */
#define SW_ISO		0x02	/* isochronous rings (then unbind_continue) */
#define SW_ISO_FRESH	0x04	/* isochronous rings after a FRINDEX read */

static void walk_cb(udi_cb_t *gcb);
static void sweep_req(ehci_rdata_t *rd, udi_ubit8_t what);

static void
walk_run(ehci_rdata_t *rd, ehci_walk_t *w)
{
	udi_dma_handle_t h;

	while (w->busy) {
		if (!w->page(rd, w->idx, &h)) {
			if (w->end(rd, w))
				continue;	/* (it reset idx) */
			return;			/* busy is FALSE, or a new walk
						   started inside end() runs */
		}
		w->wait = TRUE;
		w->inl = TRUE;
		udi_dma_sync(walk_cb, w->gcb, h, 0, EHCI_PAGE, w->flags);
		w->inl = FALSE;
		if (w->wait)
			return;			/* walk_cb goes on */
		w->idx++;
	}
}

static void
walk_cb(udi_cb_t *gcb)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_walk_t *w = gcb == rd->w_flush.gcb ? &rd->w_flush :
			 gcb == rd->w_sweep.gcb ? &rd->w_sweep : &rd->w_eng;

	w->wait = FALSE;
	if (w->inl)
		return;			/* came back inside udi_dma_sync */
	w->idx++;
	w->async = TRUE;
	walk_run(rd, w);
}

static void
walk_start(ehci_rdata_t *rd, ehci_walk_t *w)
{
	w->busy = TRUE;
	w->async = FALSE;
	w->idx = 0;
	walk_run(rd, w);
}

/* the frame list and the descriptor pages */
static udi_boolean_t
pages_sched(ehci_rdata_t *rd, unsigned idx, udi_dma_handle_t *h)
{
	if (idx >= EHCI_PG_BB)
		return FALSE;
	*h = rd->pg[idx].dmah;
	return TRUE;
}

/* the descriptor pages */
static udi_boolean_t
pages_desc(ehci_rdata_t *rd, unsigned idx, udi_dma_handle_t *h)
{
	if (idx >= EHCI_NDESC_PAGES)
		return FALSE;
	*h = rd->pg[EHCI_PG_DESC + idx].dmah;
	return TRUE;
}

/* every DMA page: schedule, bounce, isochronous rings */
static udi_boolean_t
pages_all(ehci_rdata_t *rd, unsigned idx, udi_dma_handle_t *h)
{
	ehci_iso_t *iso;
	unsigned i;

	if (idx < EHCI_NPAGE) {
		*h = rd->pg[idx].dmah;
		return TRUE;
	}
	idx -= EHCI_NPAGE;
	for (i = 0; i < EHCI_NEP; i++) {
		if ((iso = rd->ep[i].iso) == NULL ||
		    rd->ep[i].state == EP_OPENING)
			continue;
		if (idx < iso->npg) {
			*h = iso->pg[idx].dmah;
			return TRUE;
		}
		idx -= iso->npg;
	}
	return FALSE;
}

/* every link stored and synced out */
static udi_boolean_t
links_published(ehci_rdata_t *rd)
{
	return rd->lq_n == 0 && !rd->w_flush.busy;
}

static udi_boolean_t
flush_end(ehci_rdata_t *rd, ehci_walk_t *w)
{
	ehci_lq_t *q = rd->lq;
	unsigned i;

	if (rd->lq_n > 0) {
		/* everything before it is out: the oldest link, then
		   another round publishes it */
		wr32(q[0].p, q[0].v);
		for (i = 1; i < rd->lq_n; i++)
			q[i - 1] = q[i];
		rd->lq_n--;
		w->idx = 0;
		return TRUE;
	}
	w->busy = FALSE;
	if (w->async) {
		/* waiting for this: a doorbell, isochronous entries,
		   an UNBIND */
		ctrl_sched(rd);
		if (rd->ep == NULL)
			return FALSE;		/* unbound */
		for (i = 0; i < EHCI_NEP; i++)
			if (rd->ep[i].iso != NULL) {
				sweep_req(rd, SW_ISO);
				break;
			}
	}
	return FALSE;
}

static void
flush_req(ehci_rdata_t *rd)
{
	if (rd->w_flush.gcb != NULL && !rd->w_flush.busy)
		walk_start(rd, &rd->w_flush);
}

/* a link word of a structure the controller may reach */
static void
lwrite(ehci_rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t v)
{
	if (rd->lq_n == EHCI_LQ) {
		/* cannot happen with an environment whose syncs complete;
		   keep the order at least */
		udi_debug_printf("ehci: link FIFO full\n");
		wr32(rd->lq[0].p, rd->lq[0].v);
		udi_memmove(rd->lq, rd->lq + 1,
			    (EHCI_LQ - 1) * sizeof rd->lq[0]);
		rd->lq_n--;
	}
	rd->lq[rd->lq_n].p = p;
	rd->lq[rd->lq_n].v = v;
	rd->lq_n++;
	flush_req(rd);
}

/* a link word as the driver last set it */
static udi_ubit32_t
lread(ehci_rdata_t *rd, udi_ubit8_t *p)
{
	unsigned i;

	for (i = rd->lq_n; i-- > 0;)
		if (rd->lq[i].p == p)
			return rd->lq[i].v;
	return rd32(p);
}

static void scan_qh(ehci_rdata_t *rd);

static udi_boolean_t
sweep_end(ehci_rdata_t *rd, ehci_walk_t *w)
{
	udi_ubit8_t want = rd->sw_want;

	rd->sw_want = 0;
	w->busy = FALSE;
	if (!rd->hc_running || rd->dead)
		want &= (udi_ubit8_t)~SW_SCAN;	/* as the tick: running only */
	if (want & SW_SCAN)
		scan_qh(rd);
	if (want & SW_ISO_FRESH)
		iso_run(rd, TRUE);
	else if (want & (SW_SCAN | SW_ISO))
		iso_run(rd, FALSE);
	if (want & SW_ISO)
		unbind_continue(rd);
	if (w->async && rd->dmgmt_cb != NULL)
		ctrl_sched(rd);			/* an UNBIND waits for this */
	return FALSE;
}

/* sync what the controller wrote in, then do `what' */
static void
sweep_req(ehci_rdata_t *rd, udi_ubit8_t what)
{
	rd->sw_want |= what;
	if (rd->w_sweep.gcb != NULL && !rd->w_sweep.busy)
		walk_start(rd, &rd->w_sweep);
}

static udi_boolean_t
eng_sync_end(ehci_rdata_t *rd, ehci_walk_t *w)
{
	w->busy = FALSE;
	rd->eng.busy = FALSE;
	ctrl_step(rd, UDI_OK);
	return FALSE;
}

/* the CTRL engine's next step once the schedule is synced out */
static void
eng_sync(ehci_rdata_t *rd)
{
	udi_assert(!rd->eng.busy);
	rd->eng.busy = TRUE;
	rd->w_eng.gcb = rd->eng.gcb;
	walk_start(rd, &rd->w_eng);
}

#define MAP_BIT(i)	((udi_ubit32_t)1 << ((i) % 32))

/* First fit: n contiguous free slots inside one descriptor page. */
static int
map_alloc(udi_ubit32_t *map, unsigned n)
{
	unsigned p, i, run, bit, k;

	for (p = 0; p < EHCI_NDESC_PAGES; p++) {
		run = 0;
		for (i = 0; i < EHCI_SLOTS_PER_PAGE; i++) {
			bit = p * EHCI_SLOTS_PER_PAGE + i;
			if (map[bit / 32] & MAP_BIT(bit)) {
				run = 0;
				continue;
			}
			if (++run == n) {
				for (k = bit + 1 - n; k <= bit; k++)
					map[k / 32] |= MAP_BIT(k);
				return (int)(bit + 1 - n);
			}
		}
	}
	return -1;
}

static void
map_set(udi_ubit32_t *map, unsigned first, unsigned n)
{
	for (; n > 0; n--, first++)
		map[first / 32] |= MAP_BIT(first);
}

static void
map_clear(udi_ubit32_t *map, unsigned first, unsigned n)
{
	for (; n > 0; n--, first++)
		map[first / 32] &= ~MAP_BIT(first);
}

/* n bounce pages anywhere (a qTD takes any five pages) */
static udi_boolean_t
bb_alloc(ehci_rdata_t *rd, udi_ubit8_t *out, unsigned n)
{
	unsigned i, k = 0;
	udi_ubit32_t m = rd->bmap;

	for (i = 0; i < EHCI_NBB && k < n; i++)
		if (!(m & MAP_BIT(i))) {
			m |= MAP_BIT(i);
			out[k++] = (udi_ubit8_t)i;
		}
	if (k < n)
		return FALSE;
	rd->bmap = m;
	return TRUE;
}

static void
chunk_free(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	unsigned k;

	map_clear(rd->dmap, x->c_slot, x->c_nslot);
	for (k = 0; k < x->c_nbb; k++)
		rd->bmap &= ~MAP_BIT(x->c_bb[k]);
	x->c_nslot = 0;
	x->c_nbb = 0;
}

/* chunk memory into quarantine: reusable two full ticks from now */
static void
chunk_quarantine(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	unsigned k;

	map_set(rd->qd[0], x->c_slot, x->c_nslot);
	for (k = 0; k < x->c_nbb; k++)
		rd->qb[0] |= MAP_BIT(x->c_bb[k]);
	x->c_nslot = 0;
	x->c_nbb = 0;
}

/* once per tick: the oldest generation becomes free */
static void
q_age(ehci_rdata_t *rd)
{
	unsigned w;
	udi_boolean_t any = rd->qb[2] != 0;

	for (w = 0; w < EHCI_DMAP_WORDS; w++) {
		if (rd->qd[2][w] != 0)
			any = TRUE;
		rd->dmap[w] &= ~rd->qd[2][w];
		rd->qd[2][w] = rd->qd[1][w];
		rd->qd[1][w] = rd->qd[0][w];
		rd->qd[0][w] = 0;
	}
	rd->bmap &= ~rd->qb[2];
	rd->qb[2] = rd->qb[1];
	rd->qb[1] = rd->qb[0];
	rd->qb[0] = 0;
	if (any)
		rd->starved = TRUE;	/* let waiting chunks retry */
}

/* the controller is halted: nothing it saw can be in use */
static void
q_flush(ehci_rdata_t *rd)
{
	unsigned g, w;

	for (g = 0; g < 3; g++) {
		for (w = 0; w < EHCI_DMAP_WORDS; w++) {
			rd->dmap[w] &= ~rd->qd[g][w];
			rd->qd[g][w] = 0;
		}
		rd->bmap &= ~rd->qb[g];
		rd->qb[g] = 0;
	}
}

/* ---- schedule ---------------------------------------------------------- */

/* a QH's overlay to idle: no current qTD, nothing next */
static void
qh_idle(udi_ubit8_t *qh)
{
	unsigned i;

	wr32(qh + QH_CUR, 0);
	wr32(qh + QH_OVL + QTD_NEXT, EHCI_LINK_T);
	wr32(qh + QH_OVL + QTD_ALT, EHCI_LINK_T);
	wr32(qh + QH_OVL + QTD_TOKEN, 0);
	for (i = 0; i < 5; i++) {
		wr32(qh + QH_OVL + QTD_BUF(i), 0);
		wr32(qh + QH_OVL + QTD_BUFHI(i), 0);
	}
}

/*
 * The skeleton (§4.8, §4.6): the async head QH (H, halted overlay, a
 * ring of one) and the periodic skeleton QH (S-mask 0: never executes,
 * only links on) that every frame-list entry points at.  Only called
 * while the controller is stopped and nothing is linked.
 */
static void
sched_init(ehci_rdata_t *rd)
{
	udi_ubit8_t *fl = rd->pg[EHCI_PG_FL].va, *p;
	unsigned i;

	udi_memset(rd->dmap, 0, sizeof rd->dmap);
	udi_memset(rd->qd, 0, sizeof rd->qd);
	rd->lq_n = 0;		/* links into the old schedule: void */
	rd->bmap = 0;
	udi_memset(rd->qb, 0, sizeof rd->qb);
	for (i = 0; i < EHCI_NDESC_PAGES; i++)
		udi_memset(rd->pg[EHCI_PG_DESC + i].va, 0, EHCI_PAGE);
	i = (unsigned)map_alloc(rd->dmap, SK_N);
	udi_assert(i == 0);

	p = slot_va(rd, SK_ASYNC);
	wr32(p + QH_HLINK, slot_bus(rd, SK_ASYNC) | EHCI_LINK_QH);
	wr32(p + QH_CHARS, QHC_H | QHC_EPS_HIGH | QHC_MPS(64));
	wr32(p + QH_CAPS, QHK_MULT1);
	qh_idle(p);
	wr32(p + QH_OVL + QTD_TOKEN, TOK_HALTED);

	p = slot_va(rd, SK_PERIODIC);
	wr32(p + QH_HLINK, EHCI_LINK_T);
	wr32(p + QH_CHARS, QHC_EPS_HIGH | QHC_MPS(64));
	wr32(p + QH_CAPS, QHK_MULT1);		/* S-mask 0 */
	qh_idle(p);

	rd->list_first[L_ASYNC] = rd->list_first[L_PERIODIC] = EHCI_NONE;
	for (i = 0; i < EHCI_FRAMES; i++)
		wr32(fl + 4 * i, slot_bus(rd, SK_PERIODIC) | EHCI_LINK_QH);
	udi_dma_mem_barrier(rd->pg[EHCI_PG_FL].dmah);
	desc_bar_all(rd);
}

static udi_ubit16_t
list_head(udi_ubit8_t list)
{
	return list == L_ASYNC ? SK_ASYNC : SK_PERIODIC;
}

/* link the endpoint's QH right after its list's skeleton QH */
static void
qh_link(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_ubit16_t h = list_head(ep->list);
	udi_ubit8_t *sk = slot_va(rd, h), *qh = slot_va(rd, ep->qh);

	wr32(qh + QH_HLINK, lread(rd, sk + QH_HLINK));
	slot_bar(rd, ep->qh);
	lwrite(rd, sk + QH_HLINK, slot_bus(rd, ep->qh) | EHCI_LINK_QH);
	ep->next = rd->list_first[ep->list];
	rd->list_first[ep->list] = ei;
}

/*
 * Take the QH off its list: the predecessor skips it.  The controller
 * may still hold it (async: until the doorbell; periodic: until the
 * frame ends), so nothing in it changes until ul_finish.
 */
static void
qh_unlink(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_ubit16_t prev = list_head(ep->list);
	udi_ubit8_t *pp = &rd->list_first[ep->list];

	while (*pp != ei) {
		udi_assert(*pp != EHCI_NONE);
		prev = rd->ep[*pp].qh;
		pp = &rd->ep[*pp].next;
	}
	*pp = ep->next;
	ep->next = EHCI_NONE;
	lwrite(rd, slot_va(rd, prev) + QH_HLINK,
	       lread(rd, slot_va(rd, ep->qh) + QH_HLINK));
	if (rd->dead) {
		ep->ul = UL_STOP;		/* until it has stopped */
	} else if (!rd->hc_running) {
		ep->ul = UL_FRAME;		/* nothing to wait for */
		ep->ul_until = rd->now;
	} else if (ep->list == L_ASYNC) {
		ep->ul = UL_PENDING;
		ctrl_sched(rd);			/* rings the doorbell */
	} else {
		ep->ul = UL_FRAME;
		ep->ul_until = rd->now + 2;
	}
}

/* the QH is out of the hardware's hands: reset it, link or free it */
static void
ul_finish(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];

	ep->ul = UL_NONE;
	ep_cb_maybe_done(rd, ei);		/* an ABORT waits for this */
	if (ep->qh == 0)
		return;
	/* An aborted qTD may have moved packets: the overlay has the toggle
	 * that comes next, if the HC had loaded that qTD at all. */
	if (ep->kill_qtd != 0) {
		udi_ubit8_t *qh = slot_va(rd, ep->qh);

		slot_bar(rd, ep->qh);
		if (rd32(qh + QH_CUR) == ep->kill_qtd)
			ep->toggle = (rd32(qh + QH_OVL + QTD_TOKEN) & TOK_DT) != 0;
		ep->kill_qtd = 0;
	}
	qh_idle(slot_va(rd, ep->qh));
	slot_bar(rd, ep->qh);
	if (ep->state == EP_OPEN && rd->hc_running && !rd->dead) {
		qh_link(rd, ei);
		ep_kick(rd, ei);
		return;
	}
	map_clear(rd->dmap, ep->qh, 2);
	ep->qh = 0;
	if (ep->state == EP_CLOSING && ep->qhead == EHCI_NONE &&
	    ep->ep_cb == NULL)
		ep->state = EP_FREE;
}

/* the QH must be reset before its next chunk (halt, abort, timeout) */
static void
ep_restart(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];

	if (ep->ul == UL_NONE && ep->qh != 0)
		qh_unlink(rd, ei);
}

/* ---- transfers ---------------------------------------------------------- */

static ehci_ep_t *
ep_of_handle(ehci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	for (i = 0; h != 0 && i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN && rd->ep[i].cid == h)
			return &rd->ep[i];
	return NULL;
}

/* an EP_OPEN's client-chosen handle is usable: non-zero, not in use */
static udi_boolean_t
cid_free(ehci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	if (h == 0)
		return FALSE;
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].cid == h)
			return FALSE;
	return TRUE;
}

static ehci_xfer_t *
xfer_of(ehci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < EHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL && UDI_GCB(rd->xf[i].cb) == gcb)
			return &rd->xf[i];
	return NULL;
}

static udi_ubit8_t
qtd_result(udi_ubit32_t err)
{
	if (err & TOK_BABBLE)
		return UDI_USB_BABBLE;
	if (err & TOK_DBE)
		return UDI_USB_DATABUF;
	if (err & (TOK_XACT | TOK_MMF))
		return UDI_USB_TIMEOUT;	/* no (timely) handshake, Cerr 0 */
	return UDI_USB_STALL;		/* halted, nothing else: STALL */
}

/* one qTD: next, alternate next, token, buffer pages */
static void
qtd_fill(ehci_rdata_t *rd, udi_ubit16_t s, udi_ubit32_t next,
	 udi_ubit32_t alt, udi_ubit32_t tok, const udi_ubit32_t *pages,
	 unsigned npages)
{
	udi_ubit8_t *p = slot_va(rd, s);
	unsigned i;

	wr32(p + QTD_NEXT, next);
	wr32(p + QTD_ALT, alt);
	for (i = 0; i < 5; i++) {
		wr32(p + QTD_BUF(i), i < npages ? pages[i] : 0);
		wr32(p + QTD_BUFHI(i), 0);
	}
	wr32(p + QTD_TOKEN, tok);
}

/*
 * Build the next chunk of x and hand it to the endpoint's idle QH.
 * Slots: [SETUP packet, SETUP qTD] [data qTD] [status qTD].
 * FALSE: no descriptor or bounce memory now (retried later).
 */
static udi_boolean_t
chunk_start(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	ehci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit32_t mps = ep->mps, data, maxc, pages[EHCI_CHUNK_PAGES];
	udi_ubit32_t tok, l, nxt;
	udi_boolean_t ctl = ep->type == UDI_USB_EP_CONTROL;
	udi_boolean_t setup = ctl && x->phase == X_SETUP;
	udi_boolean_t status, has_data;
	udi_ubit8_t *qh = slot_va(rd, ep->qh);
	unsigned nslot, nbb, k;
	udi_ubit16_t s, q;
	int r;

	if (x->phase == X_STATUS) {
		data = 0;
		has_data = FALSE;
		status = TRUE;
	} else {
		maxc = (EHCI_CHUNK_MAX / mps) * mps;
		data = cb->length - x->off;
		if (data > maxc)
			data = maxc;
		has_data = data > 0 || !ctl;	/* bulk: zero-length packet */
		status = ctl && x->off + data >= cb->length;
	}
	nslot = (setup ? 2 : 0) + (has_data ? 1 : 0) + (status ? 1 : 0);
	nbb = (data + EHCI_PAGE - 1) / EHCI_PAGE;
	r = map_alloc(rd->dmap, nslot);
	if (r < 0)
		return FALSE;
	s = (udi_ubit16_t)r;
	if (nbb > 0 && !bb_alloc(rd, x->c_bb, nbb)) {
		map_clear(rd->dmap, s, nslot);
		return FALSE;
	}
	x->c_slot = s;
	x->c_nslot = (udi_ubit16_t)nslot;
	x->c_nbb = (udi_ubit8_t)nbb;
	x->c_len = data;
	x->c_actual = x->c_err = 0;
	x->c_short = x->c_stdone = x->c_clean = FALSE;
	q = s;
	x->c_setup = setup ? (udi_ubit16_t)(q + 1) : 0;
	if (setup)
		q = (udi_ubit16_t)(q + 2);
	x->c_data = has_data ? q++ : 0;
	x->c_stat = status ? q++ : 0;
	x->c_last = (udi_ubit16_t)(q - 1);

	for (k = 0; k < nbb; k++) {
		pages[k] = bb_bus(rd, x->c_bb[k]);
		if (!x->in) {
			l = data - k * EHCI_PAGE;
			if (l > EHCI_PAGE)
				l = EHCI_PAGE;
			udi_buf_read(cb->data_buf, x->off + k * EHCI_PAGE, l,
				     bb_va(rd, x->c_bb[k]));
			bb_bar(rd, x->c_bb[k]);
		}
	}

	if (setup) {
		udi_ubit8_t *pkt = slot_va(rd, s);
		udi_ubit32_t pb = slot_bus(rd, s);

		udi_memcpy(pkt, cb->setup, 8);
		udi_memset(pkt + 8, 0, EHCI_SLOT - 8);
		x->toggle = 1;			/* data stage starts DATA1 */
		nxt = slot_bus(rd, x->c_data ? x->c_data : x->c_stat);
		qtd_fill(rd, x->c_setup, nxt, EHCI_LINK_T,
			 TOK_ACTIVE | TOK_PID_SETUP | TOK_CERR3 |
			 TOK_BYTES(8), &pb, 1);
	}
	x->c_tog = ctl ? x->toggle : ep->toggle;
	if (has_data) {
		tok = TOK_ACTIVE | TOK_CERR3 | TOK_BYTES(data) |
		      (x->in ? TOK_PID_IN : TOK_PID_OUT) |
		      (x->c_tog ? TOK_DT : 0);
		if (!status)
			tok |= TOK_IOC;
		nxt = status ? slot_bus(rd, x->c_stat) : EHCI_LINK_T;
		/* a short IN goes on to the status stage (or ends) */
		qtd_fill(rd, x->c_data, nxt, nxt, tok, pages, nbb);
	}
	if (status) {
		/* opposite direction to the data stage, DATA1, no data */
		tok = TOK_ACTIVE | TOK_CERR3 | TOK_IOC | TOK_DT |
		      (cb->length > 0 && x->in ? TOK_PID_OUT : TOK_PID_IN);
		qtd_fill(rd, x->c_stat, EHCI_LINK_T, EHCI_LINK_T, tok,
			 NULL, 0);
	}
	if (setup)
		x->phase = X_DATA;
	DPRINTF(("ehci: ep %d.%d chunk off %d len %d%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)x->off, (int)data,
		 setup ? " setup" : "", status ? " status" : ""));
	/* the qTDs (and OUT data) before the QH points at them */
	slot_bar(rd, s);
	slot_bar(rd, x->c_last);
	x->state = XS_ACTIVE;
	/* published after the qTDs and the OUT data (lwrite) */
	lwrite(rd, qh + QH_OVL + QTD_NEXT,
	       slot_bus(rd, setup ? x->c_setup : has_data ? x->c_data :
			x->c_stat));
	return TRUE;
}

/* has the chunk stopped?  The last qTD retired, or any one halted. */
static udi_boolean_t
chunk_stopped(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	udi_ubit32_t t;

	slot_bar(rd, x->c_last);
	if (!(rd32(slot_va(rd, x->c_last) + QTD_TOKEN) & TOK_ACTIVE))
		return TRUE;
	if (x->c_setup != 0 &&
	    (rd32(slot_va(rd, x->c_setup) + QTD_TOKEN) & TOK_HALTED))
		return TRUE;
	if (x->c_data != 0 && x->c_data != x->c_last) {
		t = rd32(slot_va(rd, x->c_data) + QTD_TOKEN);
		if (t & TOK_HALTED)
			return TRUE;
		/* a short bulk/interrupt IN ends the chunk at the data */
		if (!(t & TOK_ACTIVE) && x->c_stat == 0)
			return TRUE;
	}
	return FALSE;
}

/*
 * Evaluate the stopped chunk: bytes moved, error, short, the next data
 * toggle (counted from packets: the HC toggles once per packet it
 * completes), and whether the QH is idle after our last qTD (clean).
 */
static void
chunk_eval(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	ehci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit8_t *qh = slot_va(rd, ep->qh);
	udi_ubit32_t t, left, moved = 0, npkt, ot, on, oc, last;

	if (x->c_setup != 0) {
		t = rd32(slot_va(rd, x->c_setup) + QTD_TOKEN);
		if (t & TOK_HALTED)
			x->c_err = (t & TOK_ERRS) | TOK_HALTED;
	}
	if (x->c_data != 0 && !x->c_err) {
		t = rd32(slot_va(rd, x->c_data) + QTD_TOKEN);
		left = TOK_GET_BYTES(t);
		if (!(t & TOK_ACTIVE)) {
			moved = left <= x->c_len ? x->c_len - left : 0;
			if (t & TOK_HALTED) {
				x->c_err = (t & TOK_ERRS) | TOK_HALTED;
				npkt = moved / ep->mps;
				if (TEGRA_HOST && (t & TOK_ERRS) != TOK_HALTED)
					udi_debug_printf("ehci: ep %d.%d error, "
						"qTD 0x%08x of %d bytes\n",
						(int)ep->addr, (int)ep->epn,
						t, (int)x->c_len);
			} else if (left > 0) {
				x->c_short = TRUE;	/* IN only */
				npkt = moved / ep->mps + 1;
			} else
				npkt = x->c_len == 0 ? 1 :
					(x->c_len + ep->mps - 1) / ep->mps;
			if (npkt & 1)
				x->c_tog ^= 1;
			if (ep->type == UDI_USB_EP_CONTROL)
				x->toggle = x->c_tog;
			else
				ep->toggle = x->c_tog;
		}
	}
	if (x->c_stat != 0 && !x->c_err) {
		t = rd32(slot_va(rd, x->c_stat) + QTD_TOKEN);
		if (t & TOK_HALTED)
			x->c_err = (t & TOK_ERRS) | TOK_HALTED;
		else if (!(t & TOK_ACTIVE))
			x->c_stdone = TRUE;
	}
	if (x->c_err)
		x->c_short = FALSE;
	x->c_actual = moved;

	/* clean: the HC retired the qTD it stopped on and found no next */
	last = x->c_short && x->c_stat == 0 ? x->c_data : x->c_last;
	slot_bar(rd, ep->qh);
	ot = rd32(qh + QH_OVL + QTD_TOKEN);
	on = rd32(qh + QH_OVL + QTD_NEXT);
	oc = rd32(qh + QH_CUR);
	x->c_clean = !x->c_err && !(ot & (TOK_ACTIVE | TOK_HALTED)) &&
		(on & EHCI_LINK_T) && oc == slot_bus(rd, (udi_ubit16_t)last);
	DPRINTF(("ehci: ep %d.%d chunk done act %d err 0x%x%s%s\n",
		 (int)ep->addr, (int)ep->epn, (int)moved, (unsigned)x->c_err,
		 x->c_short ? " short" : "", x->c_clean ? " clean" : ""));
}

static void copy_next(ehci_rdata_t *rd, ehci_xfer_t *x);
static void copy_synced(udi_cb_t *gcb);

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_xfer_t *x = xfer_of(rd, gcb);

	udi_assert(x != NULL && x->state == XS_COPY);
	x->cb->data_buf = new_buf;
	x->copy_k++;
	copy_next(rd, x);
}

/* copy the chunk's IN data out, one bounce page per udi_buf_write */
static void
copy_next(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit32_t at = (udi_ubit32_t)x->copy_k * EHCI_PAGE, n;

	if (at >= x->c_actual) {
		x->state = XS_QUEUED;
		chunk_after(rd, x);
		unbind_continue(rd);
		return;
	}
	n = x->c_actual - at;
	if (n > EHCI_PAGE)
		n = EHCI_PAGE;
	/* what the controller wrote, in; copy_synced writes it out */
	udi_dma_sync(copy_synced, UDI_GCB(cb),
		     rd->pg[EHCI_PG_BB + x->c_bb[x->copy_k]].dmah, 0, n,
		     UDI_DMA_IN);
}

static void
copy_synced(udi_cb_t *gcb)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_xfer_t *x = xfer_of(rd, gcb);
	udi_usbhc_xfer_cb_t *cb;
	udi_buf_t *dst;
	udi_ubit32_t at, n, doff;
	udi_size_t dlen = 0;

	udi_assert(x != NULL && x->state == XS_COPY);
	cb = x->cb;
	dst = cb->data_buf;
	at = (udi_ubit32_t)x->copy_k * EHCI_PAGE;
	n = x->c_actual - at;
	if (n > EHCI_PAGE)
		n = EHCI_PAGE;
	doff = x->off + at;
	if (dst != NULL && dst->buf_size > doff) {
		dlen = dst->buf_size - doff;
		if (dlen > n)
			dlen = n;
	}
	udi_buf_write(copy_done, UDI_GCB(cb), bb_va(rd, x->c_bb[x->copy_k]),
		      n, dst, dst != NULL ? doff : 0, dlen, rd->buf_path);
}

/* the chunk of x has stopped: evaluate, copy IN data out, go on */
static void
chunk_done(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	chunk_eval(rd, x);
	if (!x->in || x->c_actual == 0) {
		x->state = XS_QUEUED;
		chunk_after(rd, x);
		return;
	}
	x->state = XS_COPY;
	x->copy_k = 0;
	copy_next(rd, x);
}

static void
xq_remove(ehci_rdata_t *rd, ehci_ep_t *ep, udi_ubit8_t xi)
{
	udi_ubit8_t *pp = &ep->qhead, prev = EHCI_NONE;

	while (*pp != xi) {
		udi_assert(*pp != EHCI_NONE);
		prev = *pp;
		pp = &rd->xf[*pp].next;
	}
	*pp = rd->xf[xi].next;
	if (ep->qtail == xi)
		ep->qtail = prev;
}

static udi_boolean_t
ep_copying(ehci_rdata_t *rd, ehci_ep_t *ep)
{
	udi_ubit8_t xi;

	for (xi = ep->qhead; xi != EHCI_NONE; xi = rd->xf[xi].next)
		if (rd->xf[xi].state == XS_COPY)
			return TRUE;
	return FALSE;
}

/* an ABORT or CLOSE that waited for a copy, or an ABORT for the unlink */
static void
ep_cb_maybe_done(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	if (cb == NULL || ep_copying(rd, ep))
		return;
	if (cb->op == UDI_USBHC_EP_ABORT && ep->type != UDI_USB_EP_ISOC &&
	    ep->ul != UL_NONE)
		return;
	if (ep->type == UDI_USB_EP_ISOC && ep->state == EP_CLOSING) {
		iso_close_maybe(rd, ei);	/* once the ring drained */
		return;
	}
	ep->ep_cb = NULL;
	if (ep->state == EP_CLOSING && ep->qhead == EHCI_NONE &&
	    ep->ul == UL_NONE && ep->qh == 0)
		ep->state = EP_FREE;
	udi_usbhc_ep_ack(cb, UDI_OK);
}

/* complete x with result and ack it to the client */
static void
xfer_finish(ehci_rdata_t *rd, ehci_xfer_t *x, udi_ubit8_t result)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit8_t ei = x->ep;

	udi_assert(x->state == XS_QUEUED && x->c_nslot == 0);
	xq_remove(rd, &rd->ep[ei], (udi_ubit8_t)(x - rd->xf));
	cb->result = result;
	cb->actual = x->off;
	x->cb = NULL;
	x->state = XS_FREE;
	DPRINTF(("ehci: xfer done result %d actual %d\n", (int)result,
		 (int)cb->actual));
	ep_kick(rd, ei);
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
	ep_cb_maybe_done(rd, ei);
}

/* the stopped chunk is evaluated (and copied): free it and go on */
static void
chunk_after(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_boolean_t ctl = rd->ep[x->ep].type == UDI_USB_EP_CONTROL;
	udi_boolean_t kick = FALSE, sok;
	udi_ubit8_t fin = EHCI_NONE;	/* NONE: go on with x */

	if (x->c_clean) {
		chunk_free(rd, x);
		kick = rd->starved;
	} else {
		chunk_quarantine(rd, x);
		ep_restart(rd, x->ep);
	}
	x->off += x->c_actual;
	if (x->c_short)
		x->short_seen = TRUE;
	sok = (cb->flags & UDI_USBHC_XFER_SHORT_OK) != 0;
	if (x->abort_res)
		fin = x->abort_res;
	else if (x->c_err)
		fin = qtd_result(x->c_err);
	else if (x->c_stdone)
		fin = x->short_seen && !sok ? UDI_USB_SHORT : UDI_USB_OK;
	else if (x->c_short) {
		/* short IN: the data stage is over */
		if (ctl)
			x->phase = X_STATUS;
		else
			fin = sok ? UDI_USB_OK : UDI_USB_SHORT;
	} else if (x->off < cb->length)
		x->phase = X_DATA;
	else if (ctl)
		x->phase = X_STATUS;
	else
		fin = UDI_USB_OK;
	if (fin != EHCI_NONE)
		xfer_finish(rd, x, fin);	/* kicks the next transfer */
	else
		ep_kick(rd, x->ep);
	if (kick)
		kick_all(rd);
}

/*
 * Take an active chunk off the hardware: the QH comes off its list (its
 * memory and the chunk's stay untouched until the controller is
 * provably done with them), the chunk goes into quarantine.
 */
static void
chunk_kill(ehci_rdata_t *rd, ehci_xfer_t *x)
{
	ehci_ep_t *ep = &rd->ep[x->ep];

	if (ep->type != UDI_USB_EP_CONTROL && x->c_data != 0 && ep->qh != 0)
		ep->kill_qtd = slot_bus(rd, x->c_data);
	ep_restart(rd, x->ep);
	chunk_quarantine(rd, x);
	x->state = XS_QUEUED;
}

/* abort one transfer with result res (ABORTED, TIMEOUT, ERROR) */
static void
xfer_abort(ehci_rdata_t *rd, ehci_xfer_t *x, udi_ubit8_t res)
{
	if (rd->ep[x->ep].type == UDI_USB_EP_ISOC) {
		iso_xfer_abort(rd, x, res);
		return;
	}
	if (x->state == XS_COPY) {
		if (!x->abort_res)
			x->abort_res = res;	/* finishes after the copy */
		return;
	}
	if (x->state == XS_ACTIVE)
		chunk_kill(rd, x);
	xfer_finish(rd, x, res);
}

/*
 * Abort every transfer queued on the endpoint.  The queue is detached
 * first, so transfers the client submits from its ack handler are not
 * swept up.  A transfer whose IN copy is in flight stays (it ends after
 * the copy); TRUE if there is one.
 */
static udi_boolean_t
ep_abort_all(ehci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list = EHCI_NONE, *lp = &list, xi, nxt;
	ehci_xfer_t *x;

	if (ep->type == UDI_USB_EP_ISOC)
		return iso_abort_all(rd, ei, res);
	xi = ep->qhead;
	ep->qhead = ep->qtail = EHCI_NONE;
	for (; xi != EHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = EHCI_NONE;
		if (x->state == XS_COPY) {
			if (!x->abort_res)
				x->abort_res = res;
			if (ep->qtail != EHCI_NONE)
				rd->xf[ep->qtail].next = xi;
			else
				ep->qhead = xi;
			ep->qtail = xi;
		} else {
			*lp = xi;
			lp = &x->next;
		}
	}
	while ((xi = list) != EHCI_NONE) {
		x = &rd->xf[xi];
		list = x->next;
		if (x->state == XS_ACTIVE)
			chunk_kill(rd, x);
		/* put it at the queue head so xfer_finish finds it */
		x->next = ep->qhead;
		ep->qhead = xi;
		if (ep->qtail == EHCI_NONE)
			ep->qtail = xi;
		xfer_finish(rd, x, res);
	}
	return ep_copying(rd, ep);
}

/* start the head transfer's next chunk if the endpoint can take one */
static void
ep_kick(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	ehci_xfer_t *x;

	if (ep->state != EP_OPEN || ep->ul != UL_NONE || ep->qh == 0 ||
	    ep->qhead == EHCI_NONE || rd->dead || !rd->hc_running)
		return;
	x = &rd->xf[ep->qhead];
	if (x->state != XS_QUEUED || x->abort_res)
		return;
	if (!chunk_start(rd, x))
		rd->starved = TRUE;
}

static void
kick_all(ehci_rdata_t *rd)
{
	udi_ubit8_t i;

	rd->starved = FALSE;
	for (i = 0; i < EHCI_NEP; i++)
		ep_kick(rd, i);
}

/* look at every endpoint's active chunk (after a sweep) */
static void
scan_qh(ehci_rdata_t *rd)
{
	udi_ubit8_t i;
	ehci_ep_t *ep;
	ehci_xfer_t *x;

	for (i = 0; i < EHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->state != EP_OPEN || ep->qhead == EHCI_NONE)
			continue;
		x = &rd->xf[ep->qhead];
		if (x->state == XS_ACTIVE && chunk_stopped(rd, x))
			chunk_done(rd, x);
	}
}

/* ---- isochronous (high speed: iTDs) ----------------
 *
 * Every open isochronous endpoint owns a ring of up to EHCI_ISO_RING
 * entries (fewer for big frames: EHCI_ISO_PAGES bounce pages at most),
 * allocated at EP_OPEN: one iTD (§3.3, one 64-byte descriptor slot) and
 * ppf bounce pages each.  Packets go one per service interval (bInterval
 * b: 2^(b-1) microframes), each in the iTD transaction of its
 * microframe; an entry holds the packets of one transfer that fall into
 * one frame, laid out in its pages as in the transfer's data buffer.  A
 * linked entry's iTD sits at the head of frame-list element (frame %
 * 1024), in front of the periodic skeleton QH (§4.7: iTDs first).
 *
 * Time: the CTRL engine reads FRINDEX (C_FRAME); fr_uf extends it to 32
 * bits.  Entries are linked only right after a read, from
 * EHCI_ISO_MARGIN frames ahead (the iTD must be complete before the HC
 * fetches the frame-list element) to EHCI_ISO_RING frames ahead.  The
 * tick asks for a read every 10 ms while isochronous work is
 * outstanding, a completion whenever packets wait for a free entry.
 *
 * An entry is done when the HC retired all its transactions (Active 0)
 * or FRINDEX is past its frame (transactions still active were MISSED:
 * linked too late, or the frame was skipped).  Done entries are
 * unlinked, then copied out strictly in order: the packet records, then
 * (IN) the data, one udi_buf_write at a time per endpoint.  An entry is
 * reused only once FRINDEX has been seen past its frame: the HC may
 * still walk an unlinked iTD during that frame.
 */

static void iso_copy(ehci_rdata_t *rd, udi_ubit8_t ei);

/* the entry to copy out next: entries [head, head + ncp) are held */
#define ISO_CP(iso) (&(iso)->fr[((iso)->head + (iso)->ncp) % (iso)->nring])
static void iso_close_maybe(ehci_rdata_t *rd, udi_ubit8_t ei);

static udi_boolean_t
uf_before(udi_ubit32_t a, udi_ubit32_t b)
{
	return (a - b) >= 0x80000000UL;		/* a < b, modulo 2^32 */
}

/* a FRINDEX value read: extend it */
static void
iso_frindex(ehci_rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit8_t i;

	udi_ubit32_t est, d;

	v &= UDI_USBHC_FRAME_MASK;
	if (!rd->fr_seen) {
		rd->fr_uf = v;
		rd->fr_seen = TRUE;
	} else {
		/*
		 * Never backwards: FRINDEX wraps every 2 s, so after a long
		 * gap the tick count (80 microframes a tick) says how many
		 * wraps passed; take the value with these low bits nearest
		 * that estimate, and not below the last one.
		 */
		est = rd->fr_uf + (rd->now - rd->fr_tick) * 80;
		d = (v - est) & UDI_USBHC_FRAME_MASK;
		est = d < 8192 ? est + d : est - (UDI_USBHC_FRAME_MASK + 1 - d);
		while (uf_before(est, rd->fr_uf))
			est += UDI_USBHC_FRAME_MASK + 1;
		if (rd->now - rd->fr_tick > 100)	/* stale ASAP slots */
			for (i = 0; i < EHCI_NEP; i++)
				if (rd->ep[i].iso != NULL)
					rd->ep[i].iso->next_valid = FALSE;
		rd->fr_uf = est;
	}
	rd->fr_tick = rd->now;
}

/* descriptor slot of a bus address in the descriptor pages, or 0xFFFF */
static udi_ubit16_t
slot_of_bus(ehci_rdata_t *rd, udi_ubit32_t bus)
{
	udi_ubit32_t d;
	unsigned i;

	for (i = 0; i < EHCI_NDESC_PAGES; i++) {
		d = bus - rd->pg[EHCI_PG_DESC + i].bus;
		if (d < EHCI_PAGE)
			return (udi_ubit16_t)(i * EHCI_SLOTS_PER_PAGE +
					      d / EHCI_SLOT);
	}
	return 0xFFFF;
}

/* put the iTD at the head of its frame-list element */
static void
itd_link(ehci_rdata_t *rd, udi_ubit16_t slot, udi_ubit32_t frame)
{
	udi_ubit8_t *e = (udi_ubit8_t *)rd->pg[EHCI_PG_FL].va +
		4 * (frame % EHCI_FRAMES);

	wr32(slot_va(rd, slot) + ITD_NEXT, lread(rd, e));
	slot_bar(rd, slot);
	lwrite(rd, e, slot_bus(rd, slot));	/* Typ 00: iTD */
}

/* take the iTD out of its frame-list element's chain of iTDs */
static void
itd_unlink(ehci_rdata_t *rd, udi_ubit16_t slot, udi_ubit32_t frame)
{
	udi_ubit8_t *p = (udi_ubit8_t *)rd->pg[EHCI_PG_FL].va +
		4 * (frame % EHCI_FRAMES);
	udi_ubit32_t me = slot_bus(rd, slot), l;
	udi_ubit16_t ps = 0xFFFF;		/* predecessor: the list */
	unsigned guard;

	for (guard = 0; guard < EHCI_NSLOT; guard++) {
		l = lread(rd, p);
		if ((l & EHCI_LINK_T) || EHCI_LINK_TYP(l) != 0)
			break;			/* reached the QHs: not there */
		if ((l & ~(udi_ubit32_t)0x1F) == me) {
			lwrite(rd, p, lread(rd, slot_va(rd, slot) + ITD_NEXT));
			return;
		}
		ps = slot_of_bus(rd, l & ~(udi_ubit32_t)0x1F);
		if (ps == 0xFFFF)
			break;
		p = slot_va(rd, ps) + ITD_NEXT;
	}
	udi_debug_printf("ehci: iTD %d not in frame %d\n", (int)slot,
			 (int)(frame % EHCI_FRAMES));
}

/* the packet record's length (validated at submission) */
static udi_ubit16_t
iso_plen(udi_usbhc_xfer_cb_t *cb, udi_ubit32_t i)
{
	udi_ubit8_t b[2];

	udi_buf_read(cb->pkt_buf, i * UDI_USB_ISOC_REC, 2, b);
	return (udi_ubit16_t)(b[0] | (b[1] << 8));
}

/* write entry f's iTD (and OUT data into its pages) */
static void
iso_fill(ehci_rdata_t *rd, ehci_ep_t *ep, ehci_iso_fr_t *f,
	 udi_usbhc_xfer_cb_t *cb)
{
	ehci_iso_t *iso = ep->iso;
	ehci_page_t *pg = &iso->pg[(f - iso->fr) * iso->ppf];
	udi_ubit8_t *t = slot_va(rd, f->slot);
	udi_ubit32_t pos = 0, w, n;
	unsigned k;

	for (k = 0; k < 8; k++)
		wr32(t + ITD_TR(k), 0);
	for (k = 0; k < f->npk; k++) {
		w = ITR_ACTIVE | ITR_LEN(f->plen[k]) |
			ITR_PG(pos / EHCI_PAGE) | (pos % EHCI_PAGE);
		if (k + 1 == f->npk)
			w |= ITR_IOC;
		wr32(t + ITD_TR(f->uf[k]), w);
		pos += f->plen[k];
	}
	for (k = 0; k < 7; k++) {
		w = k < iso->ppf ? pg[k].bus : 0;
		if (k == 0)
			w |= ep->addr | ((udi_ubit32_t)ep->epn << 8);
		else if (k == 1)
			w |= (ep->in ? ITD_DIR_IN : 0) | ep->mps;
		else if (k == 2)
			w |= iso->mult;
		wr32(t + ITD_BP(k), w);
	}
	if (!ep->in)
		for (k = 0; k * EHCI_PAGE < f->len; k++) {
			n = f->len - k * EHCI_PAGE;
			if (n > EHCI_PAGE)
				n = EHCI_PAGE;
			udi_buf_read(cb->data_buf, f->off + k * EHCI_PAGE, n,
				     pg[k].va);
			udi_dma_mem_barrier(pg[k].dmah);
		}
	slot_bar(rd, f->slot);
}

/* finish an isochronous transfer (its entries are all copied or gone) */
static void
iso_xfer_done(ehci_rdata_t *rd, ehci_xfer_t *x, udi_ubit8_t res)
{
	x->cb->frame = x->i_start & UDI_USBHC_FRAME_MASK;
	x->state = XS_QUEUED;
	xfer_finish(rd, x, res);
}

/*
 * Link new entries for the endpoint's queued transfers: right after a
 * FRINDEX read only.
 */
static void
iso_sched(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	ehci_iso_t *iso = ep->iso;
	udi_ubit32_t thr = ((rd->fr_uf >> 3) + EHCI_ISO_MARGIN) << 3;
	udi_ubit32_t lim = thr + (iso->nring << 3), d, fr;
	udi_ubit8_t xi, nxt;
	ehci_iso_fr_t *f;
	ehci_xfer_t *x;
	udi_usbhc_xfer_cb_t *cb;

	for (xi = ep->qhead; xi != EHCI_NONE && iso->n < iso->nring;
	     xi = nxt) {
		x = &rd->xf[xi];
		cb = x->cb;
		nxt = x->next;
		if (x->abort_res || x->i_sched == cb->n_pkts)
			continue;
		if (!x->i_started) {
			if (cb->flags & UDI_USBHC_XFER_ASAP) {
				x->i_start = iso->next_valid &&
					!uf_before(iso->next_uf, thr) ?
					iso->next_uf : thr;
			} else {
				d = (cb->frame - rd->fr_uf) &
					UDI_USBHC_FRAME_MASK;
				x->i_start = rd->fr_uf + d;
				/* d >= AHEAD: behind us (FRINDEX wraps) */
				if (d >= EHCI_ISO_AHEAD ||
				    uf_before(x->i_start, thr) ||
				    (iso->next_valid &&
				     uf_before(x->i_start, iso->next_uf))) {
					/* past, too soon, or overlapping */
					x->i_start = cb->frame;
					iso_xfer_done(rd, x, UDI_USB_MISSED);
					continue;
				}
			}
			x->i_started = TRUE;
			x->i_uf = x->i_start;
			x->i_off = 0;
		}
		if (!uf_before(x->i_uf, lim))
			break;			/* later */
		f = &iso->fr[(iso->head + iso->n) % iso->nring];
		udi_assert(f->state == IR_FREE);
		fr = x->i_uf >> 3;
		f->xi = xi;
		f->frame = fr;
		f->pkt0 = x->i_sched;
		f->off = x->i_off;
		f->len = 0;
		f->npk = 0;
		while (x->i_sched < cb->n_pkts && (x->i_uf >> 3) == fr &&
		       f->npk < 8) {
			f->uf[f->npk] = (udi_ubit8_t)(x->i_uf & 7);
			f->plen[f->npk] = iso_plen(cb, x->i_sched);
			f->len += f->plen[f->npk];
			f->npk++;
			x->i_sched++;
			x->i_uf += iso->ival;
		}
		x->i_off += f->len;
		f->last = x->i_sched == cb->n_pkts;
		iso->next_uf = x->i_uf;
		iso->next_valid = TRUE;
		iso_fill(rd, ep, f, cb);
		if (uf_before(fr << 3, thr))
			f->state = IR_DONE;	/* fell behind: MISSED */
		else {
			itd_link(rd, f->slot, fr);
			f->state = IR_LINKED;
		}
		iso->n++;
		if (!f->last)
			nxt = xi;		/* more of the same transfer */
	}
}

/*
 * Look at the linked entries (done: unlink), free the held ones whose
 * frame is over, and start copying.
 */
static void
iso_reap(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_iso_t *iso = rd->ep[ei].iso;
	udi_ubit32_t cur = rd->fr_uf >> 3;
	udi_boolean_t over, gone = !rd->hc_running;
	ehci_iso_fr_t *f;
	udi_ubit8_t i, k;

	for (i = 0; i < iso->n; i++) {
		f = &iso->fr[(iso->head + i) % iso->nring];
		if (f->state != IR_LINKED)
			continue;
		over = gone || (rd->fr_seen &&
				uf_before(f->frame << 3, cur << 3));
		slot_bar(rd, f->slot);
		for (k = 0; k < f->npk && !over; k++)
			if (rd32(slot_va(rd, f->slot) + ITD_TR(f->uf[k])) &
			    ITR_ACTIVE)
				break;
		if (over || k == f->npk) {
			if (!gone)
				itd_unlink(rd, f->slot, f->frame);
			f->state = IR_DONE;
		}
	}
	/* entries dropped by an abort, right after the copied ones */
	while (!iso->copying && iso->ncp < iso->n &&
	       ISO_CP(iso)->state == IR_HOLD)
		iso->ncp++;
	while (iso->ncp > 0) {
		f = &iso->fr[iso->head];
		udi_assert(f->state == IR_HOLD);
		/* reusable once its frame is over and its unlink is out */
		if (!gone && (!links_published(rd) || !(rd->fr_seen &&
			       uf_before(f->frame << 3, cur << 3))))
			break;
		f->state = IR_FREE;
		iso->head = (udi_ubit8_t)((iso->head + 1) % iso->nring);
		iso->n--;
		iso->ncp--;
	}
	iso_copy(rd, ei);
}

static void iso_copy_done(udi_cb_t *gcb, udi_buf_t *new_buf);
static void iso_copy_synced(udi_cb_t *gcb);

/* the entry at cp is out (or abandoned): on to the next */
static void
iso_entry_out(ehci_rdata_t *rd, udi_ubit8_t ei, ehci_iso_fr_t *f)
{
	ehci_iso_t *iso = rd->ep[ei].iso;
	ehci_xfer_t *x = &rd->xf[f->xi];

	f->state = IR_HOLD;
	iso->ncp++;
	iso->copying = FALSE;
	x->i_done = (udi_ubit16_t)(x->i_done + f->npk);
	x->state = XS_QUEUED;
	if (x->abort_res)
		iso_xfer_done(rd, x, x->abort_res);
	else if (f->last)
		iso_xfer_done(rd, x, UDI_USB_OK);
}

/*
 * The next piece to copy: received bytes only, within one packet and one
 * page.  A stream mostly sends far less than it reserves, and reading the
 * unused space costs more bus time than some CPUs have (uncached pages).
 */
static udi_ubit32_t
iso_copy_piece(ehci_iso_t *iso, ehci_iso_fr_t *f, udi_ubit32_t *at)
{
	udi_ubit32_t base = 0, act, n;
	const udi_ubit8_t *r;
	unsigned k;

	for (k = 0; k + 1 < iso->copy_k; k++)
		base += f->plen[k];
	for (; k < f->npk; k++) {
		r = iso->rec + k * UDI_USB_ISOC_REC;
		act = r[2] | (udi_ubit32_t)r[3] << 8;
		if (iso->copy_off < act) {
			*at = base + iso->copy_off;
			n = EHCI_PAGE - *at % EHCI_PAGE;
			return n < act - iso->copy_off ? n :
				act - iso->copy_off;
		}
		base += f->plen[k];
		iso->copy_k++;
		iso->copy_off = 0;
	}
	return 0;
}

/* copy step of the entry at cp: the records, then the data in pieces */
static void
iso_copy_step(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	ehci_iso_t *iso = ep->iso;
	ehci_iso_fr_t *f = ISO_CP(iso);
	ehci_xfer_t *x = &rd->xf[f->xi];
	udi_usbhc_xfer_cb_t *cb = x->cb;
	ehci_page_t *pg = &iso->pg[(f - iso->fr) * iso->ppf];
	udi_ubit32_t at, n;

	if (iso->copy_k == 0) {
		udi_buf_write(iso_copy_done, UDI_GCB(cb), iso->rec,
			      (udi_size_t)f->npk * UDI_USB_ISOC_REC,
			      cb->pkt_buf, (udi_size_t)f->pkt0 *
			      UDI_USB_ISOC_REC, (udi_size_t)f->npk *
			      UDI_USB_ISOC_REC, rd->buf_path);
		return;
	}
	if (!ep->in || x->abort_res ||
	    (n = iso_copy_piece(iso, f, &at)) == 0) {
		iso_entry_out(rd, ei, f);
		iso_copy(rd, ei);
		iso_close_maybe(rd, ei);
		unbind_continue(rd);	/* it waits for copies */
		return;
	}
	/* what the controller wrote, in; iso_copy_synced copies it out */
	udi_dma_sync(iso_copy_synced, UDI_GCB(cb), pg[at / EHCI_PAGE].dmah,
		     at % EHCI_PAGE, n, UDI_DMA_IN);
}

static void
iso_copy_synced(udi_cb_t *gcb)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_xfer_t *x = xfer_of(rd, gcb);
	ehci_iso_t *iso;
	ehci_iso_fr_t *f;
	ehci_page_t *pg;
	udi_ubit32_t at, n;

	udi_assert(x != NULL && x->state == XS_COPY);
	iso = rd->ep[x->ep].iso;
	f = ISO_CP(iso);
	pg = &iso->pg[(f - iso->fr) * iso->ppf];
	n = iso_copy_piece(iso, f, &at);
	udi_assert(n != 0);
	iso->copy_off = (udi_ubit16_t)(iso->copy_off + n);
	udi_buf_write(iso_copy_done, gcb,
		      (udi_ubit8_t *)pg[at / EHCI_PAGE].va + at % EHCI_PAGE,
		      n, x->cb->data_buf, f->off + at, n, rd->buf_path);
}

static void
iso_copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_xfer_t *x = xfer_of(rd, gcb);
	ehci_iso_t *iso;

	udi_assert(x != NULL && x->state == XS_COPY);
	iso = rd->ep[x->ep].iso;
	if (iso->copy_k == 0) {
		x->cb->pkt_buf = new_buf;
		iso->copy_k = 1;
		iso->copy_off = 0;
	} else
		x->cb->data_buf = new_buf;
	iso_copy_step(rd, x->ep);
}

/* start copying the entry at cp out, if it is done and nothing copies */
static void
iso_copy(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	ehci_iso_t *iso = ep->iso;
	ehci_iso_fr_t *f;
	ehci_xfer_t *x;
	udi_ubit32_t t, act;
	udi_ubit8_t k, res, *r;

	if (iso->copying)
		return;
	/* aborted entries are skipped */
	while (iso->ncp < iso->n && ISO_CP(iso)->state == IR_HOLD)
		iso->ncp++;
	if (iso->ncp == iso->n)
		return;
	f = ISO_CP(iso);
	if (f->state != IR_DONE)
		return;
	x = &rd->xf[f->xi];
	slot_bar(rd, f->slot);
	for (k = 0; k < f->npk; k++) {
		t = rd32(slot_va(rd, f->slot) + ITD_TR(f->uf[k]));
		act = 0;
		if (t & ITR_ACTIVE)
			res = UDI_USB_MISSED;
		else {
			res = (t & ITR_BABBLE) ? UDI_USB_BABBLE :
				(t & ITR_DBE) ? UDI_USB_DATABUF :
				(t & ITR_XACT) ? UDI_USB_TIMEOUT : UDI_USB_OK;
			act = ep->in ? ITR_GET_LEN(t) :
				res == UDI_USB_OK ? f->plen[k] : 0;
			if (act > f->plen[k])
				act = f->plen[k];
		}
		x->off += act;
		r = iso->rec + (udi_size_t)k * UDI_USB_ISOC_REC;
		r[0] = (udi_ubit8_t)(f->plen[k] & 0xFF);
		r[1] = (udi_ubit8_t)(f->plen[k] >> 8);
		r[2] = (udi_ubit8_t)(act & 0xFF);
		r[3] = (udi_ubit8_t)(act >> 8);
		r[4] = res;
		r[5] = r[6] = r[7] = 0;
	}
	iso->copying = TRUE;
	iso->copy_k = 0;
	x->state = XS_COPY;
	iso_copy_step(rd, ei);
}

/* free the ring's memory (nothing of it is linked or copying) */
static void
iso_free(ehci_rdata_t *rd, ehci_ep_t *ep)
{
	ehci_iso_t *iso = ep->iso;
	unsigned i;

	if (iso == NULL)
		return;
	for (i = 0; i < iso->npg; i++)
		udi_dma_free(iso->pg[i].dmah);
	for (i = 0; i < iso->nslot; i++)
		map_clear(rd->dmap, iso->fr[i].slot, 1);
	rd->iso_bw -= iso->bw;
	udi_mem_free(iso);
	ep->iso = NULL;
}

/* a CLOSE waits for the ring to drain: ack it once it has */
static void
iso_close_maybe(ehci_rdata_t *rd, udi_ubit8_t ei)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	if (ep->state != EP_CLOSING || ep->iso == NULL ||
	    ep->iso->n > 0 || ep->iso->copying || ep->qhead != EHCI_NONE)
		return;
	iso_free(rd, ep);
	ep->state = EP_FREE;
	ep->ep_cb = NULL;
	if (cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_OK);
	}
}

/*
 * Abandon the entries of transfer xi (every transfer if xi is NONE) that
 * are not being copied: unlink them, hold them until their frame is
 * over.
 */
static void
iso_drop(ehci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t xi)
{
	ehci_iso_t *iso = rd->ep[ei].iso;
	ehci_iso_fr_t *f;
	udi_ubit8_t i;

	for (i = 0; i < iso->n; i++) {
		f = &iso->fr[(iso->head + i) % iso->nring];
		if ((xi != EHCI_NONE && f->xi != xi) || f->state == IR_HOLD ||
		    f->state == IR_FREE ||
		    (iso->copying && f == ISO_CP(iso)))
			continue;
		if (f->state == IR_LINKED && rd->hc_running)
			itd_unlink(rd, f->slot, f->frame);
		f->state = IR_HOLD;
	}
	if (xi == EHCI_NONE)
		iso->next_valid = FALSE;
}

/* abort one isochronous transfer */
static void
iso_xfer_abort(ehci_rdata_t *rd, ehci_xfer_t *x, udi_ubit8_t res)
{
	udi_ubit8_t ei = x->ep;

	iso_drop(rd, ei, (udi_ubit8_t)(x - rd->xf));
	if (x->state == XS_COPY) {
		if (!x->abort_res)
			x->abort_res = res;	/* finishes after the copy */
		return;
	}
	iso_xfer_done(rd, x, res);
	rd->want_frame = TRUE;		/* the held entries */
}

/* ep_abort_all for an isochronous endpoint */
static udi_boolean_t
iso_abort_all(ehci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list, xi, nxt;
	ehci_xfer_t *x;

	iso_drop(rd, ei, EHCI_NONE);
	list = ep->qhead;
	ep->qhead = ep->qtail = EHCI_NONE;
	for (xi = list; xi != EHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = EHCI_NONE;
		/* back on the queue, alone, so xfer_finish finds it */
		if (ep->qtail != EHCI_NONE)
			rd->xf[ep->qtail].next = xi;
		else
			ep->qhead = xi;
		ep->qtail = xi;
		if (x->state == XS_COPY) {
			if (!x->abort_res)
				x->abort_res = res;
			continue;
		}
		iso_xfer_done(rd, x, res);
	}
	rd->want_frame = TRUE;
	return ep_copying(rd, ep);
}

/* every isochronous endpoint: reap, schedule (fresh FRINDEX), copy */
static void
iso_run(ehci_rdata_t *rd, udi_boolean_t fresh)
{
	udi_ubit8_t i;
	ehci_ep_t *ep;

	for (i = 0; i < EHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->iso == NULL || ep->state == EP_OPENING)
			continue;
		iso_reap(rd, i);
		if (ep->iso == NULL)
			continue;
		if (fresh && ep->state == EP_OPEN && rd->hc_running &&
		    !rd->dead)
			iso_sched(rd, i);
		else if (ep->qhead != EHCI_NONE &&
			 ep->iso->n < ep->iso->nring)
			rd->want_frame = TRUE;	/* room: read FRINDEX */
		iso_close_maybe(rd, i);
	}
	if (rd->want_frame)
		ctrl_sched(rd);
}

/* C_FRAME: read FRINDEX, then reap and schedule */
static void
frame_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;

	if (rd->cstep++ == 0) {
		s_begin(e);
		rd->e_tmp[0] = R32(e, rd->caplen + EHCI_FRINDEX);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	if (st == UDI_OK && rd->hc_running && !rd->dead) {
		iso_frindex(rd, s_val(e, rd->e_tmp[0]));
		sweep_req(rd, SW_ISO_FRESH);	/* reap, schedule */
	}
	ctrl_sched(rd);
}

/* ---- isochronous: open, transfers ---------------------------------------- */

static ehci_ep_t *
ep_opening(ehci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING &&
		    UDI_GCB(rd->ep[i].ep_cb) == gcb)
			return &rd->ep[i];
	return NULL;
}

static void
iso_open_end(ehci_rdata_t *rd, ehci_ep_t *ep, udi_status_t st)
{
	udi_usbhc_ep_cb_t *cb = ep->ep_cb;

	ep->ep_cb = NULL;
	if (st == UDI_OK && (rd->dead || !rd->hc_running || !rd->bound))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK) {
		if (ep->iso == NULL)
			rd->iso_bw -= cb->ep_handle;	/* reserved, see open */
		iso_free(rd, ep);
		ep->state = EP_FREE;
		cb->ep_handle = ep->cid;
		udi_debug_printf("ehci: isochronous ep %d.%d not opened "
				 "(%d)\n", (int)ep->addr, (int)ep->epn,
				 (int)st);
	} else {
		ep->state = EP_OPEN;
		cb->ep_handle = ep->cid;
		DPRINTF(("ehci: open isoc ep %d.%d mps %d x%d ival %d "
			 "ppf %d -> 0x%x\n", (int)ep->addr, (int)ep->epn,
			 (int)ep->mps, (int)ep->iso->mult,
			 (int)ep->iso->ival, (int)ep->iso->ppf,
			 (unsigned)cb->ep_handle));
	}
	udi_usbhc_ep_ack(cb, st);
	unbind_continue(rd);
}

static void
iso_open_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_ep_t *ep = ep_opening(rd, gcb);
	ehci_iso_t *iso;
	ehci_page_t *g;

	(void)gap; (void)must_swap;
	udi_assert(ep != NULL);
	iso = ep->iso;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < EHCI_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr &
	     (EHCI_PAGE - 1)) != 0) {
		if (mem != NULL)
			udi_dma_free(h);
		iso_open_end(rd, ep, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g = &iso->pg[iso->npg++];
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (iso->npg < (udi_ubit16_t)(iso->nring * iso->ppf) &&
	    rd->unbind_cb == NULL) {
		udi_dma_mem_alloc(iso_open_dma, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, EHCI_PAGE, 0);
		return;
	}
	iso_open_end(rd, ep, rd->unbind_cb == NULL ? UDI_OK
		     : UDI_STAT_ABORTED);
}

static void
iso_open_mem(udi_cb_t *gcb, void *mem)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_ep_t *ep = ep_opening(rd, gcb);
	udi_usbhc_ep_cb_t *cb = UDI_MCB(gcb, udi_usbhc_ep_cb_t);
	ehci_iso_t *iso = mem;
	udi_ubit32_t ppfr;
	int s;

	udi_assert(ep != NULL);
	ep->iso = iso;		/* reservation now in iso->bw */
	iso->bw = cb->ep_handle;
	iso->mult = (udi_ubit8_t)(1 + ((cb->max_packet >> 11) & 3));
	iso->ival = (udi_ubit32_t)1 << (cb->interval - 1);
	ppfr = iso->ival >= 8 ? 1 : 8 / iso->ival;
	iso->ppf = (udi_ubit8_t)((ppfr * iso->mult * ep->mps + EHCI_PAGE - 1)
				 / EHCI_PAGE);
	iso->nring = (udi_ubit8_t)(EHCI_ISO_PAGES / iso->ppf);
	if (iso->nring > EHCI_ISO_RING)
		iso->nring = EHCI_ISO_RING;
	for (iso->nslot = 0; iso->nslot < iso->nring; iso->nslot++) {
		s = map_alloc(rd->dmap, 1);
		if (s < 0) {
			iso_open_end(rd, ep, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		iso->fr[iso->nslot].slot = (udi_ubit16_t)s;
		iso->fr[iso->nslot].state = IR_FREE;
	}
	udi_dma_mem_alloc(iso_open_dma, gcb, rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, EHCI_PAGE, 0);
}

/* EP_OPEN of an isochronous endpoint: acked once the ring is allocated */
static void
iso_open(ehci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	ehci_ep_t *ep;
	udi_ubit32_t mps = cb->max_packet & 0x7FF, bw, load = 0;
	udi_ubit32_t cid = cb->ep_handle;
	udi_ubit8_t i, mult = (udi_ubit8_t)(1 + ((cb->max_packet >> 11) & 3));

	if (cb->speed != UDI_USB_SPEED_HIGH || mps == 0 || mps > 1024 ||
	    mult > 3 || cb->interval < 1 || cb->interval > 16 ||
	    cb->dev_addr > 127) {
		udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);	/* no siTDs */
		return;
	}
	if (rd->dead || !rd->hc_running || rd->unbind_cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* bandwidth: every isochronous endpoint counted in every
	   microframe, interrupt QHs in microframe 0 */
	bw = mult * mps;
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE &&
		    rd->ep[i].type == UDI_USB_EP_INTR)
			load += rd->ep[i].mps;
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == EHCI_NEP || rd->iso_bw + bw + load > EHCI_ISO_BUDGET) {
		udi_debug_printf("ehci: isochronous ep %d.%d: %d bytes a "
				 "microframe refused (%d reserved)\n",
				 (int)cb->dev_addr, (int)(cb->ep_addr & 0xF),
				 (int)bw, (int)(rd->iso_bw + load));
		udi_usbhc_ep_ack(cb, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->iso_bw += bw;
	ep = &rd->ep[i];
	udi_memset(ep, 0, sizeof *ep);
	ep->cid = cid;
	ep->state = EP_OPENING;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = UDI_USB_EP_ISOC;
	ep->mps = (udi_ubit16_t)mps;
	ep->qhead = ep->qtail = EHCI_NONE;
	ep->next = EHCI_NONE;
	ep->ul = UL_NONE;
	ep->ep_cb = cb;
	cb->ep_handle = bw;	/* carried to iso_open_mem */
	udi_mem_alloc(iso_open_mem, UDI_GCB(cb), sizeof (ehci_iso_t), 0);
}

/* CLOSE / ABORT / CLEAR_TOGGLE of an isochronous endpoint */
static void
iso_ep_req(ehci_rdata_t *rd, udi_ubit8_t ei, udi_usbhc_ep_cb_t *cb)
{
	ehci_ep_t *ep = &rd->ep[ei];
	udi_boolean_t copying;

	if (cb->op == UDI_USBHC_EP_RESET) {
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
	if (ep->ep_cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
		return;
	}
	if (cb->op == UDI_USBHC_EP_CLOSE)
		ep->state = EP_CLOSING;
	copying = iso_abort_all(rd, ei, UDI_USB_ABORTED);
	if (cb->op == UDI_USBHC_EP_CLOSE) {
		ep->ep_cb = cb;
		sweep_req(rd, SW_ISO);		/* reaps; acks if drained */
		iso_close_maybe(rd, ei);
		ctrl_sched(rd);
		return;
	}
	if (copying) {
		ep->ep_cb = cb;			/* acked after the copy */
		return;
	}
	udi_usbhc_ep_ack(cb, UDI_OK);
	ctrl_sched(rd);
}

/* an isochronous xfer_req: check the records, queue it */
static void
iso_xfer_req(ehci_rdata_t *rd, ehci_ep_t *ep, udi_usbhc_xfer_cb_t *cb)
{
	udi_ubit8_t b[64], xi, res = UDI_USB_OK;
	udi_ubit32_t i, k, n, sum = 0, l;
	ehci_xfer_t *x;

	cb->actual = 0;
	if (cb->n_pkts > EHCI_MAX_ISOC_PKTS || cb->length > EHCI_MAX_XFER)
		res = UDI_USB_ERROR;
	if (cb->n_pkts > 0 && (cb->pkt_buf == NULL ||
	    cb->pkt_buf->buf_size < (udi_size_t)cb->n_pkts *
	    UDI_USB_ISOC_REC))
		res = UDI_USB_ERROR;
	for (i = 0; i < cb->n_pkts && res == UDI_USB_OK; i += n) {
		n = cb->n_pkts - i;
		if (n > 8)
			n = 8;
		udi_buf_read(cb->pkt_buf, i * UDI_USB_ISOC_REC,
			     n * UDI_USB_ISOC_REC, b);
		for (k = 0; k < n; k++) {
			l = b[k * UDI_USB_ISOC_REC] |
				((udi_ubit32_t)b[k * UDI_USB_ISOC_REC + 1]
				 << 8);
			if (l > (udi_ubit32_t)ep->iso->mult * ep->mps)
				res = UDI_USB_ERROR;
			sum += l;
		}
	}
	if (res == UDI_USB_OK && (sum != cb->length || (sum > 0 &&
	    (cb->data_buf == NULL || cb->data_buf->buf_size < sum))))
		res = UDI_USB_ERROR;	/* IN too: room for every packet */
	for (xi = 0; res == UDI_USB_OK && xi < EHCI_NXFER; xi++)
		if (rd->xf[xi].cb == NULL)
			break;
	if (res == UDI_USB_OK && xi == EHCI_NXFER)
		res = UDI_USB_NO_RESOURCES;
	if (res != UDI_USB_OK || cb->n_pkts == 0) {
		cb->result = res;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	x = &rd->xf[xi];
	udi_memset(x, 0, sizeof *x);
	x->cb = cb;
	x->ep = (udi_ubit8_t)(ep - rd->ep);
	x->next = EHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->in;
	if (ep->qtail != EHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	rd->want_frame = TRUE;
	ctrl_sched(rd);
}

/* ---- CTRL engine: bring-up after the hand-off --------------------------- */

static void
init_done(ehci_rdata_t *rd, udi_status_t st)
{
	rd->cop = C_NONE;
	if (st != UDI_OK)
		udi_debug_printf("ehci: controller bring-up failed\n");
	if (rd->init_for_bind)
		bind_finish(rd, st);
	else
		attach_continue(rd, st);
	ctrl_sched(rd);
}

static void
init_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen, v;
	udi_ubit8_t i;

	if (st != UDI_OK) {
		init_done(rd, st);
		return;
	}
	if (rd->cstep == 0) {
		/* halted (the hand-off, or a stop): a new schedule, synced
		   out before the controller can fetch it */
		rd->cstep = 1;
		rd->hc_running = FALSE;
		sched_init(rd);
		eng_sync(rd);			/* then ctrl_step: step 1 */
		return;
	}
	if (rd->cstep++ == 1) {
		/* reset, then run */
		s_begin(e);
		W32(e, op + EHCI_USBINTR, 0);
		RMW(e, op + EHCI_USBCMD, ~(udi_ubit32_t)EHCI_CMD_RS, 0);
		POLL(e, op + EHCI_USBSTS, EHCI_STS_HCH, EHCI_STS_HCH);
		W32(e, op + EHCI_USBCMD, EHCI_CMD_HCRESET);
		POLL(e, op + EHCI_USBCMD, EHCI_CMD_HCRESET, 0);
		if (CHIPIDEA(rd))
			ci_after_reset(rd);
		W32(e, op + EHCI_USBSTS, EHCI_STS_W1C);
		if (!CHIPIDEA(rd))
			W32(e, op + EHCI_CTRLDSSEGMENT, 0);
		W32(e, op + EHCI_PERIODICLISTBASE, rd->pg[EHCI_PG_FL].bus);
		W32(e, op + EHCI_ASYNCLISTADDR, slot_bus(rd, SK_ASYNC));
		W32(e, op + EHCI_FRINDEX, 0);
		W32(e, op + EHCI_USBCMD, EHCI_CMD_ITC_1MS | EHCI_CMD_PSE |
		    EHCI_CMD_ASE | EHCI_CMD_RS);
		POLL(e, op + EHCI_USBSTS, EHCI_STS_HCH, 0);
		W32(e, op + EHCI_USBINTR, EHCI_STS_INTRS);
		/* §4.2: route every port to the EHCI, then power them */
		if (!CHIPIDEA(rd))
			W32(e, op + EHCI_CONFIGFLAG, 1);
		if (rd->ppc && CHIPIDEA(rd))
			RMW(e, op + EHCI_PORTSC(0), ~(udi_ubit32_t)EHCI_PS_W1C, EHCI_PS_PP);
		else if (rd->ppc)
			for (i = 0; i < rd->nports; i++)
				W32(e, op + EHCI_PORTSC(i), EHCI_PS_PP);
		WAIT(e, 20);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, op + EHCI_USBSTS);
		for (i = 0; i < rd->nports; i++)
			rd->e_tmp[1 + i] = (udi_ubit16_t)R32(e,
						op + EHCI_PORTSC(i));
		eng_run(e, rd->mmio, EHCI_RESET_MS, ctrl_step);
		return;
	}
	v = s_val(e, rd->e_tmp[0]);
	for (i = 0; i < rd->nports; i++)
		rd->portsc[i] = s_val(e, rd->e_tmp[1 + i]);
	if (v & (EHCI_STS_HCH | EHCI_STS_HSE)) {
		udi_debug_printf("ehci: cannot start (USBSTS 0x%08x)\n",
				 (udi_ubit32_t)v);
		init_done(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->hc_running = TRUE;
	rd->dead = FALSE;
	if (CHIPIDEA(rd))
		udi_debug_printf("ehci: ChipIdea host running\n");
	else
		udi_debug_printf("ehci: running, CONFIGFLAG 1: %d ports on the EHCI "
			 "for high speed\n", (int)rd->nports);
	init_done(rd, UDI_OK);
}

/* ---- CTRL engine: stop --------------------------------------------------- */

/* halt; CONFIGFLAG 0 gives every port back to the companions */
static void
stop_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen;
	udi_ubit8_t i;

	if (rd->cstep++ == 0) {
		s_begin(e);
		W32(e, op + EHCI_USBINTR, 0);
		W32(e, op + EHCI_USBCMD, 0);
		POLL(e, op + EHCI_USBSTS, EHCI_STS_HCH, EHCI_STS_HCH);
		if (!CHIPIDEA(rd))
			W32(e, op + EHCI_CONFIGFLAG, 0);
		eng_run(e, rd->mmio, EHCI_HALT_MS, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("ehci: cannot stop the controller\n");
	else if (CHIPIDEA(rd))
		udi_debug_printf("ehci: ChipIdea host halted\n");
	else
		udi_debug_printf("ehci: halted, CONFIGFLAG 0: ports to the "
				 "companions\n");
	rd->cop = C_NONE;
	rd->hc_running = FALSE;
	rd->stopping = FALSE;
	q_flush(rd);
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].ul != UL_NONE)
			ul_finish(rd, i);
	sweep_req(rd, SW_ISO);		/* halted: rings drain at once */
	unbind_continue(rd);
	ctrl_sched(rd);
}

/* ---- CTRL engine: the doorbell (§4.8.2) ------------------------------- */

static void
doorbell_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen;
	udi_ubit8_t i;

	if (rd->cstep++ == 0) {
		for (i = 0; i < EHCI_NEP; i++)
			if (rd->ep[i].ul == UL_PENDING)
				rd->ep[i].ul = UL_RINGING;
		s_begin(e);
		W32(e, op + EHCI_USBSTS, EHCI_STS_IAA);	/* stale */
		RMW(e, op + EHCI_USBCMD, 0xFFFFFFFFUL, EHCI_CMD_IAAD);
		POLL(e, op + EHCI_USBSTS, EHCI_STS_IAA, EHCI_STS_IAA);
		W32(e, op + EHCI_USBSTS, EHCI_STS_IAA);
		eng_run(e, rd->mmio, EHCI_DOORBELL_MS, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	if (st != UDI_OK) {
		/* no proof the HC let go: stop it, reuse nothing before */
		udi_debug_printf("ehci: async advance doorbell not "
				 "answered\n");
		hc_error(rd, EHCI_STS_HSE);
		return;
	}
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].ul == UL_RINGING)
			ul_finish(rd, i);
	ctrl_sched(rd);
	unbind_continue(rd);
}

/* ---- CTRL engine: root ports -------------------------------------------- */

static void
ps_map(ehci_rdata_t *rd, udi_ubit32_t x, udi_usbhc_port_cb_t *cb)
{
	udi_ubit32_t s = 0, c = 0;

	if ((x & EHCI_PS_PP) || !rd->ppc)
		s |= UDI_USBHC_PS_POWER;
	if (x & EHCI_PS_PO)
		s |= UDI_USBHC_PS_OWNER;	/* a companion's: no device */
	else {
		if (x & EHCI_PS_CCS)
			s |= UDI_USBHC_PS_CONNECT;
		if (x & EHCI_PS_CSC)
			c |= UDI_USBHC_PS_CONNECT;
		/* A ChipIdea port is enabled at any speed. Never describe
		 * a direct full/low-speed function as high speed.  (QEMU's
		 * model has no PSPD and enables high speed only.) */
		if ((x & EHCI_PS_PE) && (!CHIPIDEA(rd) || !CI_KNOWN(rd) ||
		    CI_PS_SPEED(x) == CI_PSPD_HIGH))
			s |= UDI_USBHC_PS_ENABLE | UDI_USBHC_PS_HIGH_SPEED;
		if (x & EHCI_PS_PEC)
			c |= UDI_USBHC_PS_ENABLE;
		if (x & EHCI_PS_OCA)
			s |= UDI_USBHC_PS_OVERCURRENT;
		if (x & EHCI_PS_OCC)
			c |= UDI_USBHC_PS_OVERCURRENT;
		if (x & EHCI_PS_SUSP)
			s |= UDI_USBHC_PS_SUSPEND;
		if (x & EHCI_PS_PR)
			s |= UDI_USBHC_PS_RESET;
	}
	cb->status = s;
	cb->change = c;
	cb->speed = UDI_USB_SPEED_HIGH;	/* LS/FS go to a companion */
	cb->link_state = !(s & UDI_USBHC_PS_ENABLE) ?
		UDI_USBHC_LINK_DISABLED : (s & UDI_USBHC_PS_SUSPEND) ?
		UDI_USBHC_LINK_U3 : UDI_USBHC_LINK_U0;
	cb->proto = 2;
}

/* a low-speed device on an EHCI port, not yet reset */
static udi_boolean_t
ps_low_speed(udi_ubit32_t x)
{
	return (x & (EHCI_PS_CCS | EHCI_PS_PE | EHCI_PS_PO | EHCI_PS_PR)) ==
		EHCI_PS_CCS && EHCI_PS_LS(x) == EHCI_PS_LS_K;
}

/* PORTSC value that changes nothing: change bits 0 */
static udi_ubit32_t
ps_keep(udi_ubit32_t x)
{
	return x & ~(udi_ubit32_t)EHCI_PS_W1C;
}

static void
port_release_log(ehci_rdata_t *rd, int port, const char *what)
{
	if (rd->n_released < 16 || (rd->n_released & 63) == 0)
		udi_debug_printf("ehci: port %d: %s device: to its "
				 "companion\n", port, what);
	rd->n_released++;
}

/* steps of a port request (rd->cstep) */
#define P_START		0
#define P_READ		1	/* PORTSC read */
#define P_DONE		2
#define P_RESET		3	/* a reset ran: check for full speed */
#define P_RELEASED	4

static void
port_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_usbhc_port_cb_t *cb = rd->port_cb;
	udi_ubit32_t reg = rd->caplen + EHCI_PORTSC(cb->port - 1U), x, c;

	if (st == UDI_OK && rd->cstep == P_START) {
		rd->cstep = P_READ;
		s_begin(e);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, reg);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (st == UDI_OK && rd->cstep == P_READ) {
		x = s_val(e, rd->e_tmp[0]);
		rd->cstep = P_DONE;
		s_begin(e);
		switch (cb->op) {
		case UDI_USBHC_PORT_RESET:
			if (x & EHCI_PS_PO)
				break;		/* a companion's: nothing */
			if (!CHIPIDEA(rd) && ps_low_speed(x)) {
				port_release_log(rd, cb->port, "low-speed");
				W32(e, reg, ps_keep(x) | EHCI_PS_PO);
				break;
			}
			if (!(x & EHCI_PS_CCS))
				break;
			/* §4.2.2: PE 0 and PR 1 together; 50 ms */
			W32(e, reg, (ps_keep(x) & ~(udi_ubit32_t)EHCI_PS_PE) |
			    EHCI_PS_PR);
			WAIT(e, EHCI_PORT_RESET_MS);
			W32(e, reg, ps_keep(x) & ~(udi_ubit32_t)
			    (EHCI_PS_PE | EHCI_PS_PR));
			POLL(e, reg, EHCI_PS_PR, 0);
			WAIT(e, 2);
			rd->cstep = P_RESET;
			break;
		case UDI_USBHC_PORT_DISABLE:
			if (!(x & EHCI_PS_PO))
				W32(e, reg, ps_keep(x) &
				    ~(udi_ubit32_t)EHCI_PS_PE);
			break;
		case UDI_USBHC_PORT_POWER_ON:
			if (rd->ppc)
				W32(e, reg, ps_keep(x) | EHCI_PS_PP);
			break;
		case UDI_USBHC_PORT_POWER_OFF:
			if (rd->ppc && !(x & EHCI_PS_PO))
				W32(e, reg, ps_keep(x) &
				    ~(udi_ubit32_t)(EHCI_PS_PP | EHCI_PS_PE));
			break;
		case UDI_USBHC_PORT_CLEAR_CHANGE:
			if (x & EHCI_PS_PO)
				break;
			c = 0;
			if (cb->change & UDI_USBHC_PS_CONNECT)
				c |= EHCI_PS_CSC;
			if (cb->change & UDI_USBHC_PS_ENABLE)
				c |= EHCI_PS_PEC;
			if (cb->change & UDI_USBHC_PS_OVERCURRENT)
				c |= EHCI_PS_OCC;
			if (c)
				W32(e, reg, ps_keep(x) | c);
			break;
		case UDI_USBHC_PORT_RELEASE:
			if (CHIPIDEA(rd))
				break;
			if (!(x & EHCI_PS_PO) && (x & EHCI_PS_CCS))
				port_release_log(rd, cb->port, "released");
			if (!(x & EHCI_PS_PO))
				W32(e, reg, ps_keep(x) | EHCI_PS_PO);
			break;
		default:	/* STATUS: just read */
			break;
		}
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, reg);
		eng_run(e, rd->mmio, EHCI_PORT_PR_MS, ctrl_step);
		return;
	}
	x = st == UDI_OK ? s_val(e, rd->e_tmp[0]) : 0;
	if (!CHIPIDEA(rd) && st == UDI_OK && rd->cstep == P_RESET && !(x & EHCI_PS_PE) &&
	    (x & EHCI_PS_CCS) && !(x & EHCI_PS_PO)) {
		/* §4.2.2: still disabled after the reset: full speed */
		port_release_log(rd, cb->port, "full-speed");
		rd->cstep = P_RELEASED;
		s_begin(e);
		W32(e, reg, ps_keep(x) | EHCI_PS_PO);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, reg);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("ehci: port %d request %d failed (%s)\n",
				 (int)cb->port, (int)cb->op, e->timed_out ?
				 "timed out" : "register access");
	if (st == UDI_OK && cb->op == UDI_USBHC_PORT_POWER_OFF && !rd->ppc)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (st == UDI_OK && cb->op > UDI_USBHC_PORT_RELEASE)
		st = UDI_STAT_NOT_SUPPORTED;	/* incl. 0.91's new ops */
	rd->portsc[cb->port - 1] = x;
	ps_map(rd, x, cb);
	rd->port_cb = NULL;
	rd->cop = C_NONE;
	udi_usbhc_port_ack(cb, st);
	ctrl_sched(rd);
}

/* ---- CTRL engine: the root port poll ------------------------------------ */

static void
port_events(ehci_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev;
	udi_usbhc_port_cb_t pc;		/* only for ps_map's change bits */
	int p;

	for (p = 0; p < rd->nports; p++) {
		ps_map(rd, rd->portsc[p], &pc);
		if (!rd->bound || pc.change == 0 || (ev = rd->ev_cb[p]) == NULL ||
		    rd->ev_busy[p])
			continue;
		rd->ev_busy[p] = TRUE;
		ev->event = UDI_USBHC_EV_PORT_CHANGE;
		ev->port = (udi_ubit8_t)(p + 1);
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

static void
poll_step(ehci_rdata_t *rd, udi_status_t st)
{
	ehci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen, sts, x;
	udi_ubit8_t i;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		s_begin(e);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, op + EHCI_USBSTS);
		for (i = 0; i < rd->nports; i++)
			rd->e_tmp[1 + i] = (udi_ubit16_t)R32(e,
						op + EHCI_PORTSC(i));
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (rd->cstep == 1 && st == UDI_OK) {
		sts = s_val(e, rd->e_tmp[0]);
		for (i = 0; i < rd->nports; i++)
			rd->portsc[i] = s_val(e, rd->e_tmp[1 + i]);
		if (rd->hc_running && !rd->dead && !rd->stopping &&
		    (sts == 0xFFFFFFFFUL ||
		     (sts & (EHCI_STS_HSE | EHCI_STS_HCH)))) {
			rd->cop = C_NONE;
			hc_error(rd, sts);
			ctrl_sched(rd);
			return;
		}
		/* §4.2.2: a low-speed device goes before any reset */
		rd->cstep = 2;
		s_begin(e);
		for (i = 0; i < rd->nports; i++) {
			x = rd->portsc[i];
			if (!CHIPIDEA(rd) && ps_low_speed(x)) {
				port_release_log(rd, i + 1, "low-speed");
				W32(e, op + EHCI_PORTSC(i),
				    ps_keep(x) | EHCI_PS_PO);
				rd->portsc[i] = ps_keep(x) | EHCI_PS_PO;
			}
		}
		if (e->n > 0) {
			eng_run(e, rd->mmio, 0, ctrl_step);
			return;
		}
	}
	rd->cop = C_NONE;
	if (st == UDI_OK)
		port_events(rd);
	ctrl_sched(rd);
}

/* ---- CTRL engine: scheduling --------------------------------------------- */

static void
ctrl_step(ehci_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_INIT:		init_step(rd, st); break;
	case C_STOP:		stop_step(rd, st); break;
	case C_POLL:		poll_step(rd, st); break;
	case C_PORT:		port_step(rd, st); break;
	case C_DOORBELL:	doorbell_step(rd, st); break;
	case C_FRAME:		frame_step(rd, st); break;
	default:		udi_assert(0);
	}
}

static void
ctrl_start(ehci_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

static udi_boolean_t
doorbell_wanted(ehci_rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].ul == UL_PENDING)
			return TRUE;
	return FALSE;
}

/* Start the next pending CTRL operation, if the engine is free. */
static void
ctrl_sched(ehci_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng.busy || rd->step != S_DONE)
		return;
	if (rd->want_stop) {
		rd->want_stop = FALSE;
		rd->stopping = TRUE;
		ctrl_start(rd, C_STOP);
	} else if (rd->want_init) {
		rd->want_init = FALSE;
		ctrl_start(rd, C_INIT);
	} else if (rd->hc_running && !rd->dead && doorbell_wanted(rd) &&
		   links_published(rd)) {
		/* (the unlinks reached memory: see "cache coherence") */
		ctrl_start(rd, C_DOORBELL);
	} else if (rd->want_frame && rd->hc_running && !rd->dead &&
		   rd->attached) {
		rd->want_frame = FALSE;
		ctrl_start(rd, C_FRAME);
	} else if (rd->pq_n > 0) {
		rd->port_cb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % EHCI_NPORTQ);
		rd->pq_n--;
		ctrl_start(rd, C_PORT);
	} else if (rd->want_poll && rd->attached) {
		rd->want_poll = FALSE;
		ctrl_start(rd, C_POLL);
	} else if (rd->dmgmt_cb != NULL && !rd->hc_running &&
		   links_published(rd) && !rd->w_sweep.busy) {
		unbind_finish(rd);
	}
}

/* ---- errors -------------------------------------------------------------- */

/* host system error / halted / doorbell lost: stop, fail, tell usbd */
static void
hc_error(ehci_rdata_t *rd, udi_ubit32_t sts)
{
	udi_usbhc_event_cb_t *ev;
	udi_ubit8_t i, ei = rd->nports;

	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("ehci: host controller %s (USBSTS 0x%08x), "
			 "stopped\n", (sts & EHCI_STS_HSE) ? "system error" :
			 "halted", (udi_ubit32_t)sts);
	rd->want_stop = TRUE;
	for (i = 0; i < EHCI_NEP; i++) {
		if (rd->ep[i].ul == UL_PENDING || rd->ep[i].ul == UL_RINGING ||
		    rd->ep[i].ul == UL_FRAME)
			rd->ep[i].ul = UL_STOP;		/* after the stop */
		if (rd->ep[i].state == EP_OPEN)
			(void)ep_abort_all(rd, i, UDI_USB_ERROR);
	}
	ctrl_sched(rd);
	if (rd->bound && (ev = rd->ev_cb[ei]) != NULL && !rd->ev_busy[ei]) {
		rd->ev_busy[ei] = TRUE;
		ev->event = UDI_USBHC_EV_HC_ERROR;
		ev->port = 0;
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

/* ---- timer and interrupts ----------------------------------------------- */

static void
ehci_tick(void *context, udi_ubit32_t nmissed)
{
	ehci_rdata_t *rd = context;
	ehci_xfer_t *x;
	ehci_ep_t *ep;
	unsigned i;

	rd->now += 1 + nmissed;
	if (rd->hc_running && !rd->dead) {
		sweep_req(rd, SW_SCAN);		/* the interrupt safety net */
		for (i = 0; i < EHCI_NXFER; i++) {	/* timeouts */
			x = &rd->xf[i];
			if (x->cb != NULL && x->timed &&
			    tick_reached(rd, x->deadline)) {
				x->timed = FALSE;
				if (TEGRA_HOST && x->state == XS_ACTIVE &&
				    x->c_data != 0)
					udi_debug_printf("ehci: ep %d.%d timed "
						"out, qTD 0x%08x of %d bytes\n",
						(int)rd->ep[x->ep].addr,
						(int)rd->ep[x->ep].epn,
						rd32(slot_va(rd, x->c_data) +
						     QTD_TOKEN), (int)x->c_len);
				DPRINTF(("ehci: transfer timed out\n"));
				xfer_abort(rd, x, UDI_USB_TIMEOUT);
			}
		}
	}
	q_age(rd);
	for (i = 0; i < EHCI_NEP; i++) {
		ep = &rd->ep[i];
		if (ep->ul == UL_FRAME && tick_reached(rd, ep->ul_until)) {
			if (!links_published(rd))
				ep->ul_until = rd->now + 2;	/* from then */
			else
				ul_finish(rd, (udi_ubit8_t)i);
		}
	}
	if (rd->starved)
		kick_all(rd);
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].iso != NULL &&
		    (rd->ep[i].iso->n > 0 || rd->ep[i].qhead != EHCI_NONE))
			rd->want_frame = TRUE;	/* isochronous: read FRINDEX */
	if (++rd->poll_ticks >= EHCI_POLL_TICKS) {
		rd->poll_ticks = 0;
		rd->want_poll = TRUE;
	}
	ctrl_sched(rd);
}

static void
ehci_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	if (rd->hc_running && !rd->dead && !rd->stopping) {
		if (r & EHCI_STS_HSE)
			hc_error(rd, r);
		else {
			if (r & (EHCI_STS_USBINT | EHCI_STS_ERRINT))
				sweep_req(rd, SW_SCAN);
			if (r & EHCI_STS_PCD) {
				rd->want_poll = TRUE;
				ctrl_sched(rd);
			}
		}
	}
	udi_intr_event_rdy(cb);
}

static void
ehci_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_usbhc provider ---------------------------------------------------- */

static void
bind_finish(ehci_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_bind_cb_t *cb = rd->bind_cb;

	rd->bind_cb = NULL;
	rd->init_for_bind = FALSE;
	if (cb == NULL)
		return;
	cb->meta_version = UDI_USBHC_VERSION_CURRENT;
	cb->max_req = EHCI_NXFER;
	cb->n_ind = (udi_ubit8_t)(rd->nports + 1);
	cb->instance_flags = 0;
	cb->hc_type = UDI_USBHC_EHCI;
	cb->n_ports = rd->nports;
	cb->speeds = 1U << UDI_USB_SPEED_HIGH;
	cb->hc_flags = 0;
	cb->max_xfer = EHCI_MAX_XFER;
	cb->max_ctrl = EHCI_MAX_CTRL;
	cb->max_isoc_pkts = EHCI_MAX_ISOC_PKTS;
	cb->hci_version = 0;		/* not read (for logs only) */
	cb->max_devices = 127;
	cb->reserved = 0;
	if (st == UDI_OK)
		rd->bound = TRUE;
	udi_usbhc_bind_ack(cb, st);
	if (st == UDI_OK) {
		rd->want_poll = TRUE;	/* report what is already plugged in */
		ctrl_sched(rd);
	}
}

static void bind_ev_next(ehci_rdata_t *rd, udi_cb_t *gcb);

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ehci_rdata_t *rd = gcb->context;
	unsigned i;

	new_cb->context = rd;
	for (i = 0; i <= rd->nports; i++)
		if (rd->ev_cb[i] == NULL) {
			rd->ev_cb[i] = UDI_MCB(new_cb, udi_usbhc_event_cb_t);
			rd->ev_busy[i] = FALSE;
			break;
		}
	bind_ev_next(rd, gcb);
}

/* allocate the event cbs still missing, then (re)start and bind_ack */
static void
bind_ev_next(ehci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i <= rd->nports; i++)	/* ports + the HC error */
		if (rd->ev_cb[i] == NULL) {
			udi_cb_alloc(bind_ev_got, gcb, EHCI_CB_EVENT,
				     rd->hc_ch);
			return;
		}
	if (!rd->hc_running || rd->dead) {
		/* rebind after an unbind or an error: bring it up again */
		rd->init_for_bind = TRUE;
		rd->want_init = TRUE;
		ctrl_sched(rd);
		return;
	}
	bind_finish(rd, UDI_OK);
}

static void
ehci_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	ehci_rdata_t *rd = gcb->context;

	if (cb->meta_version != UDI_USBHC_VERSION_CURRENT) {
		udi_debug_printf("ehci: udi_usbhc 0x%x client refused (0x%x)\n",
				 (unsigned)cb->meta_version,
				 (unsigned)UDI_USBHC_VERSION_CURRENT);
		cb->meta_version = UDI_USBHC_VERSION_CURRENT;
		udi_usbhc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->bound || rd->bind_cb != NULL || rd->unbind_cb != NULL) {
		udi_usbhc_bind_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->hc_ch = gcb->channel;
	rd->bind_cb = cb;
	bind_ev_next(rd, gcb);
}

static void
unbind_continue(ehci_rdata_t *rd)
{
	udi_usbhc_bind_cb_t *cb = rd->unbind_cb;
	udi_usbhc_ep_cb_t *ecb;
	unsigned i;

	if (cb == NULL || rd->hc_running || rd->stopping ||
	    rd->want_stop || rd->cop == C_STOP)
		return;
	for (i = 0; i < EHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL)
			return;			/* a copy is still in flight */
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPENING)
			return;			/* ring being allocated */
	q_flush(rd);
	for (i = 0; i < EHCI_NEP; i++) {
		if (rd->ep[i].ul != UL_NONE)
			ul_finish(rd, (udi_ubit8_t)i);
		ecb = rd->ep[i].ep_cb;
		rd->ep[i].ep_cb = NULL;
		if (rd->ep[i].qh != 0)
			map_clear(rd->dmap, rd->ep[i].qh, 2);
		rd->ep[i].qh = 0;
		iso_free(rd, &rd->ep[i]);
		rd->ep[i].state = EP_FREE;
		if (ecb != NULL) {
			udi_usbhc_ep_ack(ecb, UDI_OK);
		}
	}
	for (i = 0; i < EHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	rd->unbind_cb = NULL;
	udi_usbhc_unbind_ack(cb);
}

static void
ehci_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_usbhc_port_cb_t *pcb;
	udi_ubit8_t i;

	rd->bound = FALSE;
	rd->unbind_cb = cb;
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN) {
			rd->ep[i].state = EP_CLOSING;
			tt_release(rd, &rd->ep[i]);
			(void)ep_abort_all(rd, i, UDI_USB_ABORTED);
		}
	while (rd->pq_n > 0) {
		pcb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % EHCI_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, UDI_STAT_ABORTED);
	}
	/* halting the controller lets go of every QH at once */
	if (rd->hc_running)
		rd->want_stop = TRUE;
	ctrl_sched(rd);
	unbind_continue(rd);
}

static void
ehci_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->port < 1 || cb->port > rd->nports) {
		cb->status = cb->change = 0;
		udi_usbhc_port_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->pq_n == EHCI_NPORTQ || rd->unbind_cb != NULL) {
		ps_map(rd, rd->portsc[cb->port - 1], cb);
		udi_usbhc_port_ack(cb, rd->unbind_cb != NULL
				   ? UDI_STAT_TERMINATED
				   : UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->portq[(rd->pq_head + rd->pq_n) % EHCI_NPORTQ] = cb;
	rd->pq_n++;
	ctrl_sched(rd);
}

/*
 * Periodic split bandwidth (USB 2.0 11.18).  Every interrupt QH runs
 * once a frame, so each periodic split costs its transaction's full- or
 * low-speed bus time every frame, at most EHCI_TT_FRAME through one TT.
 * The time is USB 2.0 5.11.3's for an interrupt transaction of
 * wMaxPacketSize bytes, in FS byte times (666.7 ns), host delay left
 * out:
 *   FS  9107 ns + 83.54 ns * floor(3.167 + BitStuffTime(n))
 *   LS 64060 ns + 2 * Hub_LS_Setup (333 ns taken) + 676.67 ns * (same)
 * with BitStuffTime(n) = 7 * 8 * n / 6 bit times.
 */
static udi_ubit16_t
tt_cost(udi_ubit8_t speed, udi_ubit16_t mps)
{
	udi_ubit32_t bits = (3167UL + 56000UL * mps / 6) / 1000, ns;

	if (speed == UDI_USB_SPEED_LOW)
		ns = 64060UL + 2 * 333 + 67667UL * bits / 100;
	else
		ns = 9107UL + 8354UL * bits / 100;
	return (udi_ubit16_t)((ns * 3 + 1999) / 2000);
}

/*
 * Reserve the TT's bandwidth for a periodic split endpoint and pick its
 * start-split microframe (the least loaded of 0..3).  A multi-TT hub has
 * one TT per port; a single-TT hub's TT is shared by every port.
 */
static udi_boolean_t
tt_reserve(ehci_rdata_t *rd, ehci_ep_t *ep, udi_usbhc_ep_cb_t *cb)
{
	udi_ubit8_t port = (cb->tt_flags & UDI_USBHC_TT_MULTI) ?
		cb->tt_port : 0;
	udi_ubit16_t cost = tt_cost(cb->speed, cb->max_packet);
	unsigned i, t = EHCI_NONE, u, best = 0;
	udi_ubit32_t sum = 0;
	ehci_tt_t *tt;

	for (i = 0; i < EHCI_NTT; i++) {
		if (rd->tt[i].users > 0 && rd->tt[i].hub == cb->tt_hub &&
		    rd->tt[i].port == port) {
			t = i;
			break;
		}
		if (rd->tt[i].users == 0 && t == EHCI_NONE)
			t = i;
	}
	if (t == EHCI_NONE)
		return FALSE;
	tt = &rd->tt[t];
	if (tt->users == 0) {
		udi_memset(tt, 0, sizeof *tt);
		tt->hub = cb->tt_hub;
		tt->port = port;
	}
	for (u = 0; u < EHCI_TT_UFRAMES; u++) {
		sum += tt->load[u];
		if (tt->load[u] < tt->load[best])
			best = u;
	}
	if (sum + cost > EHCI_TT_FRAME)
		return FALSE;
	tt->load[best] = (udi_ubit16_t)(tt->load[best] + cost);
	tt->users++;
	ep->tt = (udi_ubit8_t)t;
	ep->tt_uf = (udi_ubit8_t)best;
	ep->tt_cost = cost;
	return TRUE;
}

/* give the bandwidth back (the endpoint is closing; idempotent) */
static void
tt_release(ehci_rdata_t *rd, ehci_ep_t *ep)
{
	ehci_tt_t *tt;

	if (ep->tt == EHCI_NONE)
		return;
	tt = &rd->tt[ep->tt];
	tt->load[ep->tt_uf] = (udi_ubit16_t)(tt->load[ep->tt_uf] -
					     ep->tt_cost);
	tt->users--;
	ep->tt = EHCI_NONE;
}

static udi_status_t
ep_open(ehci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	ehci_ep_t *ep;
	udi_ubit8_t *qh, list, i;
	udi_ubit32_t chars, caps;
	udi_boolean_t split;
	int s;

	switch (cb->ep_type) {
	case UDI_USB_EP_CONTROL:
	case UDI_USB_EP_BULK:
		list = L_ASYNC;
		break;
	case UDI_USB_EP_INTR:
		list = L_PERIODIC;
		break;
	default:			/* isochronous: not yet */
		return UDI_STAT_NOT_SUPPORTED;
	}
	/*
	 * High speed directly.  Full/low speed only behind a high-speed hub
	 * (split transactions through its TT, §4.12): on a root port such a
	 * device belongs to the companion controller.
	 */
	split = cb->speed != UDI_USB_SPEED_HIGH;
	if (cb->max_packet == 0 || cb->dev_addr > 127 ||
	    cb->max_packet > (cb->speed == UDI_USB_SPEED_HIGH ? 1024 :
			      cb->speed == UDI_USB_SPEED_FULL ? 64 : 8) ||
	    (split && (cb->tt_hub == 0 || cb->tt_hub > 127 ||
		       cb->tt_port == 0 || cb->tt_port > 127 ||
		       cb->speed > UDI_USB_SPEED_HIGH))) {
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->dead || !rd->hc_running) {
		return UDI_STAT_HW_PROBLEM;
	}
	for (i = 0; i < EHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE)
			break;
	if (i == EHCI_NEP) {
		return UDI_STAT_RESOURCE_UNAVAIL;
	}
	ep = &rd->ep[i];
	ep->tt = EHCI_NONE;
	if (split && list == L_PERIODIC && !tt_reserve(rd, ep, cb)) {
		udi_debug_printf("ehci: no periodic bandwidth left in the TT "
				 "of hub %d port %d for device %d ep 0x%x\n",
				 (int)cb->tt_hub, (int)cb->tt_port,
				 (int)cb->dev_addr, (int)cb->ep_addr);
		return UDI_STAT_RESOURCE_UNAVAIL;
	}
	if ((s = map_alloc(rd->dmap, 2)) < 0) {
		tt_release(rd, ep);
		return UDI_STAT_RESOURCE_UNAVAIL;
	}
	ep->state = EP_OPEN;
	ep->cid = cb->ep_handle;
	ep->addr = cb->dev_addr;
	ep->epn = cb->ep_addr & 0x0F;
	ep->in = (cb->ep_addr & 0x80) != 0;
	ep->type = cb->ep_type;
	ep->list = list;
	ep->mps = cb->max_packet & 0x7FF;
	ep->toggle = 0;
	ep->kill_qtd = 0;
	ep->qhead = ep->qtail = EHCI_NONE;
	ep->ul = UL_NONE;
	ep->ep_cb = NULL;
	ep->next = EHCI_NONE;
	ep->qh = (udi_ubit16_t)s;
	qh = slot_va(rd, ep->qh);
	chars = (udi_ubit32_t)ep->addr | ((udi_ubit32_t)ep->epn << 8) |
		QHC_DTC | QHC_MPS(ep->mps);
	caps = QHK_MULT1;
	if (!split) {
		chars |= QHC_EPS_HIGH;
		/* interrupt: microframe 0 of every frame */
		if (list == L_PERIODIC)
			caps |= QHK_SMASK(0x01);
	} else {
		/*
		 * §3.6.2, §4.12: the TT's hub and port; the C flag on a
		 * control endpoint.  Async splits need no masks.  A periodic
		 * split starts in microframe Y and completes in Y+2..Y+4
		 * (USB 2.0 11.18.4: the FS/LS transaction runs in Y+1 and
		 * its result can be collected from Y+2); Y <= 3 keeps the
		 * complete-splits inside the frame, so no FSTN is needed.
		 */
		chars |= cb->speed == UDI_USB_SPEED_LOW ? QHC_EPS_LOW
							: QHC_EPS_FULL;
		if (ep->type == UDI_USB_EP_CONTROL)
			chars |= QHC_C;
		caps |= QHK_HUB(cb->tt_hub) | QHK_PORT(cb->tt_port);
		if (list == L_PERIODIC)
			caps |= QHK_SMASK(1U << ep->tt_uf) |
				QHK_CMASK(0x1CU << ep->tt_uf);
	}
	wr32(qh + QH_CHARS, chars);
	wr32(qh + QH_CAPS, caps);
	qh_idle(qh);
	qh_link(rd, i);
	DPRINTF(("ehci: open ep %d.%d type %d mps %d speed %d tt %d.%d "
		 "-> 0x%x\n", (int)ep->addr, (int)ep->epn, (int)ep->type,
		 (int)ep->mps, (int)cb->speed, (int)cb->tt_hub,
		 (int)cb->tt_port, (unsigned)cb->ep_handle));
	return UDI_OK;
}

static void
ehci_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	ehci_ep_t *ep;
	udi_ubit8_t ei;

	if (cb->op == UDI_USBHC_EP_OPEN) {
		if (!cid_free(rd, cb->ep_handle)) {
			udi_usbhc_ep_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		if (cb->ep_type == UDI_USB_EP_ISOC) {
			iso_open(rd, cb);	/* acks when allocated */
			return;
		}
		udi_usbhc_ep_ack(cb, ep_open(rd, cb));
		return;
	}
	if (cb->op > UDI_USBHC_EP_RESET) {	/* incl. the F_SLOTS ops */
		udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	ep = ep_of_handle(rd, cb->ep_handle);
	if (ep == NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	ei = (udi_ubit8_t)(ep - rd->ep);
	if (ep->type == UDI_USB_EP_ISOC) {
		iso_ep_req(rd, ei, cb);
		return;
	}
	if (cb->op == UDI_USBHC_EP_RESET) {
		ep->toggle = 0;
		ep->kill_qtd = 0;
		udi_usbhc_ep_ack(cb, UDI_OK);
		return;
	}
	/* CLOSE or ABORT */
	if (cb->op == UDI_USBHC_EP_CLOSE && ep->ep_cb != NULL &&
	    ep->ep_cb->op == UDI_USBHC_EP_ABORT) {
		/* The device was unplugged while an ABORT waits. Refused, the
		 * CLOSE would not come again and the endpoint stay open. */
		udi_usbhc_ep_cb_t *a = ep->ep_cb;

		ep->ep_cb = NULL;
		udi_usbhc_ep_ack(a, UDI_OK);
	}
	if (ep->ep_cb != NULL) {
		udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
		return;
	}
	if (cb->op == UDI_USBHC_EP_CLOSE) {
		ep->state = EP_CLOSING;		/* no new transfers */
		tt_release(rd, ep);
		if (ep->ul == UL_NONE && ep->qh != 0)
			qh_unlink(rd, ei);
	}
	/* every transfer is acked before the ep_cb */
	if (ep_abort_all(rd, ei, UDI_USB_ABORTED)) {
		ep->ep_cb = cb;			/* acked after the copy */
		return;
	}
	if (cb->op == UDI_USBHC_EP_ABORT && ep->ul != UL_NONE) {
		/* The controller may still send tokens to the device. The
		 * client may tell the device next that it dropped the
		 * transfer, so this has to be over. */
		ep->ep_cb = cb;
		return;
	}
	if (ep->state == EP_CLOSING && ep->ul == UL_NONE && ep->qh == 0)
		ep->state = EP_FREE;
	udi_usbhc_ep_ack(cb, UDI_OK);
}

static void
ehci_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	ehci_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	ehci_xfer_t *x = NULL;
	udi_ubit8_t ei, xi = 0, res = UDI_USB_OK;
	udi_boolean_t ctl, in;

	cb->actual = 0;
	if (ep == NULL || !rd->bound || rd->dead || !rd->hc_running)
		res = UDI_USB_ERROR;
	else if (ep->type == UDI_USB_EP_ISOC) {
		iso_xfer_req(rd, ep, cb);
		return;
	} else {
		ctl = ep->type == UDI_USB_EP_CONTROL;
		in = ctl ? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
		if (ctl && !(cb->flags & UDI_USBHC_XFER_SETUP))
			res = UDI_USB_ERROR;
		else if (cb->length > (ctl ? EHCI_MAX_CTRL : EHCI_MAX_XFER))
			res = UDI_USB_ERROR;	/* above the bind ack's limit */
		else if (!in && cb->length > 0 && (cb->data_buf == NULL ||
			 cb->data_buf->buf_size < cb->length))
			res = UDI_USB_ERROR;	/* OUT without the data */
	}
	if (res == UDI_USB_OK) {
		for (xi = 0; xi < EHCI_NXFER; xi++)
			if (rd->xf[xi].cb == NULL)
				break;
		if (xi == EHCI_NXFER)
			res = UDI_USB_NO_RESOURCES;
		else
			x = &rd->xf[xi];
	}
	if (res != UDI_USB_OK) {
		cb->result = res;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	ei = (udi_ubit8_t)(ep - rd->ep);
	udi_memset(x, 0, sizeof *x);
	x->cb = cb;
	x->ep = ei;
	x->next = EHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->type == UDI_USB_EP_CONTROL
		? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
	x->phase = ep->type == UDI_USB_EP_CONTROL ? X_SETUP : X_DATA;
	if (cb->timeout_ms) {
		x->timed = TRUE;
		x->deadline = rd->now + 1 +
			(cb->timeout_ms + EHCI_TICK_MS - 1) / EHCI_TICK_MS;
	}
	if (ep->qtail != EHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	ep_kick(rd, ei);
}

static void
ehci_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	unsigned i;

	for (i = 0; i < EHCI_NEV; i++)
		if (rd->ev_cb[i] == cb)
			break;
	if (i == EHCI_NEV) {
		udi_cb_free(UDI_GCB(cb));	/* not ours (any more) */
		return;
	}
	rd->ev_busy[i] = FALSE;
	if (!rd->bound && rd->bind_cb == NULL) {
		rd->ev_cb[i] = NULL;
		udi_cb_free(UDI_GCB(cb));
	}
	/* a change still pending is reported again by the next poll */
}

static void
ehci_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	ehci_xfer_t *x;

	if (cb->event == UDI_CHANNEL_OP_ABORTED &&
	    (x = xfer_of(rd, cb->params.orig_cb)) != NULL)
		xfer_abort(rd, x, UDI_USB_ABORTED);
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
ehci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "usbhc_type");
		UDI_ATTR32_SET(a->attr_value, UDI_USBHC_EHCI);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "identifier", "ehci");
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, EHCI_OPS_HC);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

static void
ehci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op,
		 udi_ubit8_t parent_id)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_UNBIND) {
		if (rd->dmgmt_cb != NULL || rd->detach_mgmt != NULL) {
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		if (rd->bind_gcb == NULL) {	/* the bridge refused us */
			free_all(rd);
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		if (rd->attached) {
			udi_timer_cancel(rd->tick_gcb);
			rd->attached = FALSE;
		}
		/* no DMA into our pages once they are gone; CONFIGFLAG 0
		   gives the ports to the companions.  ctrl_sched goes on
		   once the engine and the syncs are idle. */
		rd->dmgmt_cb = cb;
		rd->want_init = FALSE;
		if (rd->hc_running)
			rd->want_stop = TRUE;
		ctrl_sched(rd);
		return;
	}
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_usbhc 0.91 "Power": no suspend yet, keep us running */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/* The MA answers with UDI_DMGMT_UNBIND, which frees what there is.  Past the
 * hand-off the controller may run by half: stop it first. */
static void
bind_fail(ehci_rdata_t *rd, udi_status_t st)
{
	rd->want_init = FALSE;
	rd->want_stop = rd->step == S_DONE;
	rd->step = S_DONE;		/* for ctrl_sched */
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

/* the hand-off is over (halted, reset, ports with the companions): run */
static void
handoff_done(ehci_rdata_t *rd)
{
	rd->init_for_bind = FALSE;
	rd->want_init = TRUE;
	ctrl_sched(rd);
}

/* allocate the endpoint and transfer tables, then bind to the bridge */
static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	ehci_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);

	if (mem != NULL) {
		if (rd->ep == NULL)
			rd->ep = mem;
		else
			rd->xf = mem;
	}
	if (rd->ep == NULL)
		udi_mem_alloc(tables_alloc, gcb, EHCI_NEP * sizeof (ehci_ep_t),
			      0);
	else if (rd->xf == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      EHCI_NXFER * sizeof (ehci_xfer_t), 0);
	else
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
}

static void
ehci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->step = S_CMD;	/* not S_DONE: no CTRL ops yet */
		tables_alloc(UDI_GCB(cb), NULL);
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
ehci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, EHCI_CB_GCB,
		     UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ehci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->eng.gcb = new_cb;
		break;
	case 1:
		rd->tick_gcb = new_cb;
		break;
	case 2:
		rd->w_sweep.gcb = new_cb;
		break;
	default:
		/* the walks (see "cache coherence") */
		rd->w_flush.gcb = new_cb;
		rd->w_flush.flags = UDI_DMA_OUT;
		rd->w_flush.page = pages_all;
		rd->w_flush.end = flush_end;
		rd->w_sweep.flags = UDI_DMA_IN | UDI_DMA_OUT;
		rd->w_sweep.page = pages_desc;
		rd->w_sweep.end = sweep_end;
		rd->w_eng.flags = UDI_DMA_OUT;
		rd->w_eng.page = pages_sched;
		rd->w_eng.end = eng_sync_end;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, EHCI_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ehci_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ehci_rdata_t *rd = gcb->context;

	rd->eng.mem = mem;
	rd->init_i = 0;
	rd->platform = rd->chipidea = rd->ci_known = rd->ci_sdis = FALSE;
	rd->cap_off = 0;
	rd->map_len = EHCI_MAP_LEN;
	udi_instance_attr_get(bind_attr_got, gcb, "bus_type", 0, rd->attr,
			      sizeof (rd->attr));
}

/*
 * PCI, or a platform node (meta/platform/udi_x_platform.h, 0.9 draft:
 * "generic-ehci", "allwinner,sun8i-h3-ehci"): register set 0 is the
 * node's reg[0], which starts with the capability registers and may be
 * smaller than an ICH's BAR (H3: 256 bytes); interrupt 0 is its first
 * interrupt; there is no configuration space, so no EECP / BIOS
 * hand-off and no PCI command register.
 *
 * H3 (sun8i-h3.dtsi, e.g. ehci0 usb@1c1a000): the node needs clocks
 * 0..1 = CLK_BUS_EHCIn, CLK_BUS_OHCIn and resets 0..1 = RST_BUS_EHCIn,
 * RST_BUS_OHCIn, and phys 0 = the usbphy port n (CLK_USB_PHYn,
 * RST_USB_PHYn, the PMU's SIDDQ and HCI pass-by bits at the HCI base +
 * 0x800).  In the "resources already on" mode (plat_resources_ready)
 * the OS has done all of it; the driver touches none of it.  Its
 * companion is the node's OHCI sibling, a separate controller on a
 * separate bus: a full- or low-speed device on this EHCI's port is
 * released (Port Owner) and served there; where the port owner bit
 * does not stick (QEMU's aw-h3-ehci: companion-enable=false) such a
 * device stays connected but disabled and udi_usbd gives up on it.
 *
 * The other SoCs' nodes ask the same of the platform: clocks, resets, PHY
 * and port power are on.  For i.MX6 the PHY is a node with a driver of its
 * own, drivers/udi_mxs_usbphy, and must be up first: it clocks this core.
 */
static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ehci_rdata_t *rd = gcb->context;
	udi_ubit32_t v;
#ifndef EHCI_TEGRA20
	static const char *const names[] = {
		"plat_reg0_size", "compatible", "compatible1", "compatible2",
		"compatible3", "compatible4", "compatible5", "compatible6",
		"compatible7"
	};
	/* the ChipIdea nodes of udiprops.txt, first those that must not
	   stream */
	static const char *const ci_names[] = {
		"fsl,imx25-usb", "fsl,imx6q-usb", "fsl,imx6ul-usb",
		"fsl,imx7d-usb", "xlnx,zynq-usb-2.20a"
	};
#define CI_NAMES_SDIS	2
	udi_boolean_t more;
	unsigned i;
#endif

#ifdef EHCI_TEGRA20
	{
		static const char *const names[] = {"compatible", "plat_reg0_base",
			"plat_reg0_size", "plat_nirq"};
		int valid;
		switch (rd->init_i) {
		case 0:
			valid = type == UDI_ATTR_STRING &&
				!udi_strcmp((char *)rd->attr, "platform");
			break;
		case 1:
			valid = type == UDI_ATTR_STRING &&
				!udi_strcmp((char *)rd->attr, "nvidia,tegra20-ehci");
			break;
		case 2:
			v = UDI_ATTR32_GET(rd->attr);
			valid = type == UDI_ATTR_ARRAY8 && len == 8 &&
				!UDI_ATTR32_GET(rd->attr + 4) &&
				(v == 0xc5004000UL || v == 0xc5008000UL);
			break;
		default:
			valid = type == UDI_ATTR_UBIT32 && len == 4 &&
				UDI_ATTR32_GET(rd->attr) == (rd->init_i == 3 ? 0x4000u : 1u);
			break;
		}
		if (!valid) {
			udi_debug_printf("ehci: rejected Tegra host grant %d\n", rd->init_i);
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->init_i < NELEM(names)) {
			udi_instance_attr_get(bind_attr_got, gcb, names[rd->init_i++],
			                      0, rd->attr, sizeof rd->attr);
			return;
		}
		rd->platform = TRUE;
		rd->cap_off = CI_CAP_OFFSET;
		rd->map_len = 0x100;
	}
#else
	switch (rd->init_i) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "platform") == 0;
		more = rd->platform;
		break;
	case 1:
		if (type == UDI_ATTR_UBIT32 && len == 4) {
			v = UDI_ATTR32_GET(rd->attr);
			if (v < rd->map_len)
				rd->map_len = v & ~(udi_ubit32_t)3;
		}
		more = TRUE;
		break;
	default:
		more = type == UDI_ATTR_STRING;
		for (i = 0; more && i < NELEM(ci_names); i++)
			if (udi_strcmp((char *)rd->attr, ci_names[i]) == 0) {
				rd->chipidea = TRUE;
				rd->ci_sdis = i < CI_NAMES_SDIS;
				more = FALSE;
			}
		break;
	}
	if (more && rd->init_i < NELEM(names)) {
		udi_instance_attr_get(bind_attr_got, gcb, names[rd->init_i++],
				      0, rd->attr, sizeof (rd->attr));
		return;
	}
	if (rd->map_len < (rd->chipidea ? CI_CAP_OFFSET + CI_MIN_LEN :
	    EHCI_MIN_LEN)) {
		udi_debug_printf("ehci: %d bytes of registers are too few\n",
				 (int)rd->map_len);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->chipidea) {
		rd->cap_off = CI_CAP_OFFSET;
		rd->map_len -= CI_CAP_OFFSET;
	}
#endif
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, rd->cap_off, rd->map_len,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ehci_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* pages */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->mmio = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, rd->cap_off, rd->map_len,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	case 1:
		rd->isr = h;
		if (rd->chipidea) {
			udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, CI_ID, 4,
				    vm_list, NELEM(vm_list),
				    UDI_PIO_LITTLE_ENDIAN, 0, 0);
			return;
		}
		if (rd->platform) {
			/* no configuration space on a platform node */
			rd->init_i++;
			udi_dma_constraints_attr_set(bind_constraints, gcb,
				rd->constraints, attrs, NELEM(attrs), 0);
			return;
		}
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->cfg = h;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	ehci_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, EHCI_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	ehci_rdata_t *rd = gcb->context;
	ehci_page_t *g = &rd->pg[rd->init_i];
	ehci_eng_t *e = &rd->eng;

	(void)gap; (void)must_swap;
	g->va = mem;			/* free_all's, whatever it is */
	g->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < EHCI_PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr &
	     (EHCI_PAGE - 1)) != 0) {
		udi_debug_printf("ehci: DMA page %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < EHCI_NPAGE) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, EHCI_PAGE, 0);
		return;
	}
	/* the hand-off; then C_INIT, then attach_continue */
	if (rd->chipidea) {
		rd->step = S_CI_ID;
		s_begin(e);
		rd->e_tmp[0] = (udi_ubit16_t)R32(e, 0);
		eng_run(e, rd->cfg, 0, step);
		return;
	}
	if (rd->platform) {
		rd->step = S_MEM;	/* no PCI command register */
		step(rd, UDI_OK);
		return;
	}
	rd->step = S_CMD;
	s_begin(e);
	rd->e_tmp[0] = R16(e, EHCI_PCI_COMMAND);
	eng_run(e, rd->cfg, 0, step);
}

static void
attach_continue(ehci_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, EHCI_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	ehci_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, EHCI_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ehci_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
ehci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still finds every completion: run polled */
		udi_debug_printf("ehci: no interrupt (%d), polling\n",
				 (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_on = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, EHCI_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ehci_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < EHCI_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, EHCI_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	t.seconds = EHCI_TICK_MS / 1000;
	t.nanoseconds = (EHCI_TICK_MS % 1000) * 1000000UL;
	rd->attached = TRUE;
	udi_timer_start_repeating(ehci_tick, rd->tick_gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

/*
 * UNBIND, the controller halted and nothing running: detach the
 * interrupt, unbind from the bridge, free everything, ack.  Without the
 * detach the bridge mapper's ISR keeps delivering intr_event_inds to
 * a region the MA is destroying (a double free of the region data, seen
 * in about one usbnet-on-ehci run in five).  As drivers/udi_ohci.
 */
static void
unbind_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
unbind_finish(ehci_rdata_t *rd)
{
	rd->detach_mgmt = rd->dmgmt_cb;
	rd->dmgmt_cb = NULL;
	if (rd->intr_on)
		udi_cb_alloc(unbind_detach, rd->bind_gcb, EHCI_CB_INTR_DETACH,
			     rd->bind_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

static void
ehci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_on = FALSE;	/* the event cbs came back with the detach */
	udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

/* What the bind got as far as allocating. */
static void
free_all(ehci_rdata_t *rd)
{
	udi_cb_t **gcb[4];
	unsigned i;

	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	/* left over if the child's bind failed */
	for (i = 0; i < EHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	for (i = 0; i < EHCI_NPAGE; i++)
		if (rd->pg[i].va != NULL) {
			udi_dma_free(rd->pg[i].dmah);
			rd->pg[i].va = NULL;
		}
	if (!UDI_HANDLE_IS_NULL(rd->constraints, udi_dma_constraints_t))
		udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	/* (isr is null once the bridge has it) */
	if (!UDI_HANDLE_IS_NULL(rd->mmio, udi_pio_handle_t))
		udi_pio_unmap(rd->mmio);
	if (!UDI_HANDLE_IS_NULL(rd->isr, udi_pio_handle_t))
		udi_pio_unmap(rd->isr);
	if (!UDI_HANDLE_IS_NULL(rd->cfg, udi_pio_handle_t))
		udi_pio_unmap(rd->cfg);
	rd->mmio = rd->isr = rd->cfg = UDI_NULL_PIO_HANDLE;
	if (rd->eng.mem != NULL)
		udi_mem_free(rd->eng.mem);
	rd->eng.mem = NULL;
	gcb[0] = &rd->eng.gcb;
	gcb[1] = &rd->tick_gcb;
	gcb[2] = &rd->w_sweep.gcb;
	gcb[3] = &rd->w_flush.gcb;
	for (i = 0; i < 4; i++) {
		if (*gcb[i] != NULL)
			udi_cb_free(*gcb[i]);
		*gcb[i] = NULL;
	}
	rd->step = S_CMD;		/* ctrl_sched: nothing runs now */
	if (rd->ep != NULL)
		udi_mem_free(rd->ep);
	if (rd->xf != NULL)
		udi_mem_free(rd->xf);
	rd->ep = NULL;
	rd->xf = NULL;
}

static void
ehci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ehci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->detach_mgmt;

	rd->detach_mgmt = NULL;
	rd->bind_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	free_all(rd);
	udi_devmgmt_ack(m, 0, UDI_OK);
}

#endif /* !EHCI_HANDOFF_ONLY */

/* ---- shared management ------------------------------------------------- */

static void
ehci_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
ehci_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

#ifdef EHCI_HANDOFF_ONLY
static void
ehci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	(void)cb;
}
#endif

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t ehci_mgmt_ops = {
	ehci_usage_ind,
	ehci_enumerate_req,
	ehci_devmgmt_req,
	ehci_final_cleanup_req
};
static udi_bus_device_ops_t ehci_bus_dev_ops = {
	ehci_bus_channel_event_ind,
	ehci_bus_bind_ack,
	ehci_bus_unbind_ack,
	ehci_intr_attach_ack,
	ehci_intr_detach_ack
};
#ifndef EHCI_HANDOFF_ONLY
static udi_intr_handler_ops_t ehci_intr_ops = {
	ehci_intr_channel_event_ind,
	ehci_intr_event_ind
};
#endif
static udi_usbhc_provider_ops_t ehci_hc_ops = {
	ehci_hc_channel_event_ind,
	ehci_hc_bind_req,
	ehci_hc_unbind_req,
	ehci_hc_port_req,
	ehci_hc_ep_req,
	ehci_hc_xfer_req,
	ehci_hc_event_res
};

static udi_ubit8_t ehci_flags_8[8] = { 0 };

static udi_primary_init_t ehci_primary_init = {
	&ehci_mgmt_ops,
	ehci_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
#ifdef EHCI_HANDOFF_ONLY
	0,			/* enumeration attr list length */
#else
	3,
#endif
	sizeof (ehci_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t ehci_ops_init_list[] = {
	{ EHCI_OPS_DEV, EHCI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ehci_bus_dev_ops, ehci_flags_8 },
	{ EHCI_OPS_HC, EHCI_META_HC, UDI_USBHC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ehci_hc_ops, ehci_flags_8 },
#ifndef EHCI_HANDOFF_ONLY
	{ EHCI_OPS_IRQ, EHCI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ehci_intr_ops, ehci_flags_8 },
#endif
	{ 0 }
};

static udi_cb_init_t ehci_cb_init_list[] = {
	{ EHCI_CB_BUS_BIND, EHCI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
#ifndef EHCI_HANDOFF_ONLY
	{ EHCI_CB_INTR, EHCI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ EHCI_CB_INTR_EVENT, EHCI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ EHCI_CB_EVENT, EHCI_META_HC, UDI_USBHC_EVENT_CB_NUM, 0, 0, NULL },
	{ EHCI_CB_INTR_DETACH, EHCI_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0,
	  0, NULL },
#endif
	{ 0 }
};

static udi_gcb_init_t ehci_gcb_init_list[] = {
	{ EHCI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ehci_primary_init,
	NULL,			/* secondary regions */
	ehci_ops_init_list,
	ehci_cb_init_list,
	ehci_gcb_init_list,
	NULL			/* cb_select_list */
};
