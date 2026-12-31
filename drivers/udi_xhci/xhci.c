/*
 * drivers/udi_xhci/xhci.c -- UDI 1.01 driver for xHCI (USB 3.x) host
 * controllers, on PCI or as a platform node.  Provider of the udi_usbhc metalanguage (with its xHCI
 * extension, draft 0.91) for every speed: low, full
 * and high speed on USB 2 protocol ports, SuperSpeed on USB 3 ones.
 *
 * Written from the eXtensible Host Controller Interface for Universal
 * Serial Bus (xHCI) specification, revision 1.2 (Intel, 2019), and USB
 * 2.0 / USB 3.2; no code from any other xHCI driver.  The register-script
 * engine is udi_atl1e's (as in udi_ehci); the transfer bookkeeping
 * (endpoint queues, page-sized bounce memory, chunks, copy-out) follows
 * this tree's udi_ehci.  Strict ISO C90, one region.
 *
 * Bind (once, from the bridge; the binding owns the PCI command
 * register, so this driver never touches PCI configuration space).  BAR0
 * is register set 0 of a platform node (udi_x_platform 0.91 draft).  Its
 * clocks, resets and PHYs are on.
 *   0. A Synopsys DWC_usb3 ("snps,dwc3") is an xHCI with global registers
 *      from 0xC100 on.  It is made a host (see "DWC_usb3" below).
 *   1. Capability registers (§5.3) through a 32-byte window: CAPLENGTH,
 *      HCIVERSION, HCSPARAMS1-3, HCCPARAMS1, DBOFF, RTSOFF.  BAR0 is then
 *      mapped as far as the doorbell array, the runtime registers and the
 *      port registers reach (a BAR may be 16 KiB, as QEMU's, or 64 KiB).
 *   2. Extended capabilities (§7) walked through 16-byte windows:
 *      USB Legacy Support (§7.1): HC OS Owned, up to 1 s for HC BIOS
 *      Owned to clear, every SMI enable off and the SMI status cleared
 *      (a BIOS that never lets go is logged and overruled, like
 *      udi_ehci; -DXHCI_HANDOFF_STRICT fails the bind instead);
 *      Supported Protocol (§7.2): which ports are USB 2 and which USB 3.
 *   3. DMA pages (4 KiB each, the original host's limit): the DCBAA, the ERST and the
 *      scratchpad array share one; the command ring, the event ring and
 *      the input context have one each; device contexts and transfer
 *      rings come from 1 KiB blocks of a few descriptor pages; transfer
 *      data goes through page-sized bounce buffers; each scratchpad
 *      buffer (HCSPARAMS2) is a page of its own.
 *   4. Stop (R/S 0, HCHalted), HCRST (§4.22.1), wait for CNR 0; MaxSlotsEn,
 *      DCBAAP, CRCR, interrupter 0 (ERSTSZ 1, ERDP, ERSTBA, IMOD 1 ms,
 *      IMAN.IE), R/S | INTE | HSEE; port power where PPC says so.
 *
 * Rings (§4.9): every ring has its Link TRB (Toggle Cycle) at the end and
 * a producer cycle state.  The command ring holds one command at a time
 * (commands are serialised by a job queue); the event ring is one 256-TRB
 * segment, consumed in the region (from interrupts, and from a 10 ms tick
 * as the safety net) with ERDP written back through a second register
 * engine that also rings the doorbells.
 *
 * Devices (§4.3, §4.5): the EP_OPEN of a default pipe at address 0 (the
 * udi_usbd enumeration step after a port reset) does Enable Slot and
 * Address Device with BSR 1 (the slot reaches Default; the device stays
 * at address 0, so GET_DESCRIPTOR(8) works as on any HC).  EP_SET_ADDRESS
 * does Address Device with BSR 0 and the real bMaxPacketSize0: the HC
 * picks the USB address; udi_usbd's address only names the device from
 * then on.  Closing the address-0 handle after that keeps the slot
 * ("parked") for the EP_OPEN at the new address; closing any other
 * default-pipe handle disables the slot (Disable Slot, every endpoint
 * of the device gone).  EP_HUB sets Hub, Number of Ports, TTT and MTT in
 * the slot context (Configure Endpoint, slot context only).  A LS/FS
 * device behind a high-speed hub names that hub's slot and port as its
 * TT (§4.3.3; udi_usbhc tt_hub/tt_port).
 *
 * Endpoints (§4.6.6, §6.2.3): Configure Endpoint adds or drops one
 * endpoint; the Interval is converted from bInterval (§6.2.3.6), HS
 * periodic endpoints carry bits 12:11 of wMaxPacketSize as Max Burst,
 * SuperSpeed ones take the companion descriptor's bMaxBurst and (isoc)
 * Mult.  Bandwidth is the HC's: a Bandwidth Error refuses the EP_OPEN.
 *
 * Transfers: one TD per endpoint on the ring at a time (control, bulk,
 * interrupt), in chunks of up to 16 KiB: [Setup] [Data + Normal TRBs, one
 * per bounce page, chained] [Status] for control (one chunk: the data
 * stage is at most 16 KiB), Normal TRBs for bulk and interrupt; IOC on
 * the last TRB, ISP on every data TRB, so a short packet ends the data
 * stage with an event that says how much moved.  OUT data is copied in
 * before the doorbell, IN data copied out after the completion.
 * Isochronous endpoints keep up to a ring's worth of packets queued, one
 * TD per packet (Isoch TRB, SIA), from bounce pages of their own.
 *
 * Errors: STALL, Babble, USB Transaction Error and the like halt the
 * endpoint (§4.10.2): the transfer completes with the mapped result and a
 * job runs Reset Endpoint (TSP 0, which also resets the data toggle /
 * sequence number) and Set TR Dequeue Pointer past the failed TD, so the
 * endpoint is usable again, as on udi_ehci.  EP_RESET (after
 * CLEAR_FEATURE(ENDPOINT_HALT)) drops and re-adds the endpoint in one
 * Configure Endpoint, which resets the sequence state on the host side;
 * a chunk on the ring then is stopped and built again (an OUT chunk that
 * had partly gone out is sent again: class drivers must not have
 * transfers running across a CLEAR_HALT, as on udi_ehci).  Aborts,
 * timeouts and closes stop the endpoint (Stop Endpoint) before its chunk
 * memory is reused, then move the dequeue pointer past it.
 *
 * Ports (§4.19, §5.4.8): PORTSC bits are written with the RW1C/RW1S bits
 * masked off (§4.19.2); a reset is PR (warm reset is not used), the HC
 * times it, PRC ends it.  Port Status Change events and a 100 ms poll
 * report changes to udi_usbd; link-state and config-error changes
 * udi_usbd does not know are cleared here.
 *
 * Interrupts: INTx only (no MSI).  The preprocessing list reads USBSTS at
 * BAR0 + CAPLENGTH + 4 and claims EINT/PCD/HSE (written back), then
 * clears IMAN.IP (keeping IE) at BAR0 + RTSOFF + 0x20, both offsets read
 * at run time.
 *
 * Not done: streams (§4.12), MSI/MSI-X, more than one interrupter or
 * event ring segment, USB 3 link power management (U1/U2), warm reset,
 * SuperSpeed hubs (udi_usbd does not speak the USB 3 hub class), Force
 * Event, the debug capability, isochronous packets larger than 4 KiB a
 * service interval.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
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

#ifdef XHCI_DEBUG
#define DPRINTF(x)	udi_debug_printf x
#else
#define DPRINTF(x)
#endif

/* ---- registers (xHCI 1.2 ch. 5) ---------------------------------------- */

/* capability registers (§5.3) */
#define XHCI_CAPLENGTH		0x00	/* byte; HCIVERSION at 0x02 */
#define XHCI_HCSPARAMS1		0x04
#define XHCI_HCSPARAMS2		0x08
#define XHCI_HCSPARAMS3		0x0C
#define XHCI_HCCPARAMS1		0x10
#define XHCI_DBOFF		0x14
#define XHCI_RTSOFF		0x18
#define XHCI_CAP_WINDOW		0x20
#define HCS1_MAXSLOTS(x)	((x) & 0xFF)
#define HCS1_MAXINTRS(x)	(((x) >> 8) & 0x7FF)
#define HCS1_MAXPORTS(x)	(((x) >> 24) & 0xFF)
#define HCS2_ERSTMAX(x)		(((x) >> 4) & 0xF)
#define HCS2_SPR		0x04000000UL
#define HCS2_MAXSP(x)		((((x) >> 21) & 0x1F) << 5 | (((x) >> 27) & 0x1F))
#define HCC1_AC64		0x00000001UL
#define HCC1_CSZ		0x00000004UL
#define HCC1_PPC		0x00000008UL
#define HCC1_XECP(x)		(((x) >> 16) & 0xFFFF)

/* operational registers, BAR0 + CAPLENGTH (§5.4) */
#define XHCI_USBCMD		0x00
#define CMD_RS			0x00000001UL
#define CMD_HCRST		0x00000002UL
#define CMD_INTE		0x00000004UL
#define CMD_HSEE		0x00000008UL
#define XHCI_USBSTS		0x04
#define STS_HCH			0x00000001UL
#define STS_HSE			0x00000004UL
#define STS_EINT		0x00000008UL
#define STS_PCD			0x00000010UL
#define STS_CNR			0x00000800UL
#define STS_HCE			0x00001000UL
#define STS_W1C			0x0000041CUL	/* HSE EINT PCD SRE */
#define STS_INTRS		(STS_EINT | STS_PCD | STS_HSE)
#define XHCI_PAGESIZE		0x08
#define XHCI_DNCTRL		0x14
#define XHCI_CRCR		0x18	/* 64 bits */
#define CRCR_RCS		0x00000001UL
#define CRCR_CS			0x00000002UL
#define CRCR_CA			0x00000004UL
#define CRCR_CRR		0x00000008UL
#define XHCI_DCBAAP		0x30	/* 64 bits */
#define XHCI_CONFIG		0x38
#define XHCI_PORTSC(n)		(0x400 + 0x10 * ((n) - 1))	/* n 1-based */
#define PS_CCS			0x00000001UL
#define PS_PED			0x00000002UL
#define PS_OCA			0x00000008UL
#define PS_PR			0x00000010UL
#define PS_PLS(x)		(((x) >> 5) & 0xF)
#define PS_PLS_U0		0
#define PS_PLS_U3		3
#define PS_PP			0x00000200UL
#define PS_SPEED(x)		(((x) >> 10) & 0xF)
#define PS_LWS			0x00010000UL
#define PS_CSC			0x00020000UL
#define PS_PEC			0x00040000UL
#define PS_WRC			0x00080000UL
#define PS_OCC			0x00100000UL
#define PS_PRC			0x00200000UL
#define PS_PLC			0x00400000UL
#define PS_CEC			0x00800000UL
#define PS_WPR			0x80000000UL
#define PS_CHANGES		(PS_CSC | PS_PEC | PS_WRC | PS_OCC | PS_PRC | \
				 PS_PLC | PS_CEC)
/* bits a PORTSC write must not set by accident (§4.19.2): RW1C changes,
   PED (a 1 disables), PR, the link state, LWS, WPR */
#define PS_WRITE_MASK		0x80FF01FFUL

/* port speed IDs (default PSI, §7.2.2.1.1) = slot context speeds */
#define XS_FULL			1
#define XS_LOW			2
#define XS_HIGH			3
#define XS_SUPER		4
#define XS_SUPER_PLUS		5

/* runtime registers, BAR0 + RTSOFF (§5.5) */
#define XHCI_MFINDEX		0x00
#define XHCI_IR0		0x20	/* interrupter 0 */
#define IR_IMAN			0x00
#define IMAN_IP			0x00000001UL
#define IMAN_IE			0x00000002UL
#define IR_IMOD			0x04
#define IR_ERSTSZ		0x08
#define IR_ERSTBA		0x10	/* 64 bits */
#define IR_ERDP			0x18	/* 64 bits */
#define ERDP_EHB		0x00000008UL
#define XHCI_IMOD_1MS		4000	/* 250 ns units */

/* extended capabilities (§7) */
#define XEC_LEGACY		1
#define XEC_PROTOCOL		2
#define LEG_BIOS_OWNED		0x00010000UL
#define LEG_OS_OWNED		0x01000000UL
/* USBLEGCTLSTS: SMI enables 0, 4, 13-15 off; SMI status 29-31 W1C */
#define LEGCTL_CLEAR		0xE0000000UL

/* ---- DWC_usb3 global registers (Synopsys) -------------------------------- */

#define DWC_GLOBALS		0xC100	/* in register set 0 */
#define DWC_GSBUSCFG0		0x000
#define DWC_GSBUSCFG1		0x004
#define DWC_GCTL		0x010
#define GCTL_SCALEDOWN		0x00000030UL	/* simulation only */
#define GCTL_CORESOFTRESET	0x00000800UL
#define GCTL_PRTCAP		0x00003000UL	/* 1 host, 2 device, 3 OTG */
#define GCTL_PRTCAP_HOST	0x00001000UL
#define DWC_GSNPSID		0x020
#define GSNPSID_USB3		0x5533	/* "U3", then the release */
#define DWC_GHWPARAMS0		0x040
#define GHW0_MODE(x)		((x) & 7)
#define GHW0_HOST		1
#define GHW0_DRD		2
#define DWC_GHWPARAMS3		0x04C
#define GHW3_SSPHY(x)		((x) & 3)	/* 0: no USB 3 PHY */
#define DWC_GUSB2PHYCFG		0x100
#define GUSB2_SUSPHY		0x00000040UL
#define DWC_GUSB3PIPECTL	0x1C0
#define GUSB3_SUSPHY		0x00020000UL
#define DWC_GFLADJ		0x530
#define DWC_LEN			0x534
#define DWC_RESET_MS		100	/* for the clocks to settle */

/* ---- TRBs (§6.4) --------------------------------------------------------- */

#define TRB_SIZE		16
#define TRB_C			0x00000001UL	/* cycle */
#define TRB_TYPE(t)		((udi_ubit32_t)(t) << 10)
#define TRB_GET_TYPE(c)		(((c) >> 10) & 0x3F)
/* transfer TRB control flags */
#define TRB_ENT			0x00000002UL
#define TRB_ISP			0x00000004UL
#define TRB_CH			0x00000010UL
#define TRB_IOC			0x00000020UL
#define TRB_IDT			0x00000040UL
#define TRB_TC			0x00000002UL	/* Link: toggle cycle */
#define TRB_DIR_IN		0x00010000UL	/* Data / Status */
#define TRB_TRT(t)		((udi_ubit32_t)(t) << 16)	/* Setup */
#define TRT_NONE		0
#define TRT_OUT			2
#define TRT_IN			3
#define TRB_SIA			0x80000000UL	/* Isoch: start ASAP */
#define TRB_FRAME(f)		((udi_ubit32_t)((f) & 0x7FF) << 20)
#define TRB_TBC(n)		((udi_ubit32_t)(n) << 7)
#define TRB_TLBPC(n)		((udi_ubit32_t)(n) << 16)
/* status dword */
#define TRB_LEN(n)		((udi_ubit32_t)(n) & 0x1FFFF)
#define TRB_TDSIZE(n)		((udi_ubit32_t)((n) > 31 ? 31 : (n)) << 17)
/* command fields */
#define TRB_SLOT(s)		((udi_ubit32_t)(s) << 24)
#define TRB_GET_SLOT(c)		(((c) >> 24) & 0xFF)
#define TRB_EP(e)		((udi_ubit32_t)(e) << 16)
#define TRB_GET_EP(c)		(((c) >> 16) & 0x1F)
#define TRB_BSR			0x00000200UL
#define TRB_DC			0x00000200UL
#define TRB_TSP			0x00000200UL
/* event status */
#define EV_CC(s)		(((s) >> 24) & 0xFF)
#define EV_LEN(s)		((s) & 0xFFFFFF)
#define EV_ED			0x00000004UL

/* TRB types */
#define T_NORMAL		1
#define T_SETUP			2
#define T_DATA			3
#define T_STATUS		4
#define T_ISOCH			5
#define T_LINK			6
#define T_NOOP			8
#define T_ENABLE_SLOT		9
#define T_DISABLE_SLOT		10
#define T_ADDRESS_DEVICE	11
#define T_CONFIGURE_EP		12
#define T_EVALUATE_CTX		13
#define T_RESET_EP		14
#define T_STOP_EP		15
#define T_SET_TR_DEQ		16
#define T_NOOP_CMD		23
#define T_EV_TRANSFER		32
#define T_EV_COMMAND		33
#define T_EV_PORT		34
#define T_EV_HC			37

/* completion codes (§6.4.5) */
#define CC_SUCCESS		1
#define CC_DATA_BUFFER		2
#define CC_BABBLE		3
#define CC_TRANSACTION		4
#define CC_TRB			5
#define CC_STALL		6
#define CC_RESOURCE		7
#define CC_BANDWIDTH		8
#define CC_NO_SLOTS		9
#define CC_SLOT_NOT_ENABLED	11
#define CC_EP_NOT_ENABLED	12
#define CC_SHORT_PACKET		13
#define CC_RING_UNDERRUN	14
#define CC_RING_OVERRUN		15
#define CC_PARAMETER		17
#define CC_CONTEXT_STATE	19
#define CC_EVENT_RING_FULL	21
#define CC_MISSED_SERVICE	23
#define CC_STOPPED		26
#define CC_STOPPED_LEN		27
#define CC_STOPPED_SHORT	28
#define CC_SPLIT		36

/* ---- contexts (§6.2) ----------------------------------------------------- */

/* slot context dwords */
#define SC0_ROUTE(r)		((udi_ubit32_t)(r) & 0xFFFFF)
#define SC0_SPEED(s)		((udi_ubit32_t)(s) << 20)
#define SC0_MTT			0x02000000UL
#define SC0_HUB			0x04000000UL
#define SC0_ENTRIES(n)		((udi_ubit32_t)(n) << 27)
#define SC0_GET_ENTRIES(x)	(((x) >> 27) & 0x1F)
#define SC1_ROOT_PORT(p)	((udi_ubit32_t)(p) << 16)
#define SC1_NPORTS(n)		((udi_ubit32_t)(n) << 24)
#define SC2_TT_SLOT(s)		((udi_ubit32_t)(s))
#define SC2_TT_PORT(p)		((udi_ubit32_t)(p) << 8)
#define SC2_TTT(t)		((udi_ubit32_t)(t) << 16)
#define SC3_ADDR(x)		((x) & 0xFF)
/* endpoint context dwords */
#define EC0_STATE(x)		((x) & 7)
#define ES_DISABLED		0
#define ES_RUNNING		1
#define ES_HALTED		2
#define ES_STOPPED		3
#define ES_ERROR		4
#define EC0_MULT(m)		((udi_ubit32_t)(m) << 8)
#define EC0_INTERVAL(i)		((udi_ubit32_t)(i) << 16)
#define EC0_ESIT_HI(p)		((udi_ubit32_t)((p) >> 16) << 24)
#define EC1_CERR(n)		((udi_ubit32_t)(n) << 1)
#define EC1_TYPE(t)		((udi_ubit32_t)(t) << 3)
#define EC1_BURST(b)		((udi_ubit32_t)(b) << 8)
#define EC1_MPS(m)		((udi_ubit32_t)(m) << 16)
#define EC4_AVG(n)		((udi_ubit32_t)(n))
#define EC4_ESIT_LO(p)		((udi_ubit32_t)((p) & 0xFFFF) << 16)
/* endpoint types */
#define ET_ISOCH_OUT		1
#define ET_BULK_OUT		2
#define ET_INTR_OUT		3
#define ET_CONTROL		4
#define ET_ISOCH_IN		5
#define ET_BULK_IN		6
#define ET_INTR_IN		7

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define XHCI_META_BUS		1
#define XHCI_META_HC		2

#define XHCI_OPS_DEV		1
#define XHCI_OPS_HC		2
#define XHCI_OPS_IRQ		3

#define XHCI_CB_BUS_BIND	1
#define XHCI_CB_GCB		2
#define XHCI_CB_INTR		3
#define XHCI_CB_INTR_EVENT	4
#define XHCI_CB_EVENT		5

/* ---- tunables ---------------------------------------------------------- */

#ifndef XHCI_TICK_MS
#define XHCI_TICK_MS		10	/* event safety net, timeouts */
#endif
#define XHCI_POLL_TICKS		((100 + XHCI_TICK_MS - 1) / XHCI_TICK_MS)
#define XHCI_CMD_TICKS		((5000 + XHCI_TICK_MS - 1) / XHCI_TICK_MS)

#define XHCI_PAGE		4096
#define XHCI_BLK		1024	/* descriptor block: 64 TRBs */
#define XHCI_BLKS_PER_PAGE	(XHCI_PAGE / XHCI_BLK)
#define XHCI_NDESC_PAGES	12
#define XHCI_NBLK		(XHCI_NDESC_PAGES * XHCI_BLKS_PER_PAGE)
#define XHCI_NBB		24	/* shared bounce pages */
#define XHCI_PG_MISC		0	/* DCBAA, ERST, scratchpad array */
#define XHCI_PG_CMD		1
#define XHCI_PG_EVT		2
#define XHCI_PG_IN		3	/* the input context */
#define XHCI_PG_DESC		4
#define XHCI_PG_BB		(XHCI_PG_DESC + XHCI_NDESC_PAGES)
#define XHCI_NPAGE		(XHCI_PG_BB + XHCI_NBB)
#define XHCI_ERST_OFF		2048
#define XHCI_SPA_OFF		2112
#define XHCI_MAX_SP		64	/* scratchpad pages (array: 248 max) */
#define XHCI_CMD_TRBS		(XHCI_PAGE / TRB_SIZE)
#define XHCI_EVT_TRBS		(XHCI_PAGE / TRB_SIZE)

#define XHCI_MAX_SLOTS		32
#define XHCI_MAX_PORTS		31	/* what udi_usbd can address */
#define XHCI_NEP		48
#define XHCI_NXFER		48
/* udi_usbhc limits stated in the bind ack */
#define XHCI_MAX_XFER		0x100000UL	/* 1 MiB per call */
#define XHCI_NJOB		16
#define XHCI_NPORTQ		8
#define XHCI_NDB		(XHCI_NEP + 1)	/* doorbells waiting: one per
					   endpoint and the command ring
					   (deduplicated), so none is lost */
#define XHCI_NONE		0xFF
#define XHCI_NEV		(XHCI_MAX_PORTS + 1)	/* ports + HC error */
#define XHCI_NUM_INTR_EVENT_CBS	4

#define XHCI_CHUNK_PAGES	4
#define XHCI_CHUNK_MAX		(XHCI_CHUNK_PAGES * XHCI_PAGE)
#define XHCI_RING_BLKS		1	/* 63 TRBs + Link */
#define XHCI_ISO_RING_BLKS	4	/* 255 TRBs + Link */
#define XHCI_ISO_MAXPKT		32	/* packets a transfer */
#define XHCI_ISO_NX		8	/* transfers queued an endpoint */
#define XHCI_ISO_SLOTS		64	/* packets in flight, at most */
#define XHCI_ISO_PAGES		32	/* bounce pages an endpoint, most */

#define XHCI_HANDOFF_MS		1000
#define XHCI_HANDOFF_POLL_MS	10
#define XHCI_HALT_MS		50	/* §5.4.1: 16 ms, and slack */
#define XHCI_RESET_MS		1000
#define XHCI_PORT_RESET_MS	500	/* PR to PRC */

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
#define VM_MAXENT	88	/* bring-up: 20, and 2 a port */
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

/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing, raises no
 * event); labels 1-3 read USBSTS at BAR0 + CAPLENGTH + 4.  All ones
 * (device gone) and none of STS_INTRS set are UNCLAIMED (the line may be
 * shared); else those bits are written back, IMAN at BAR0 + RTSOFF +
 * 0x20 gets IP cleared (IE kept), and the bits are the intr_result.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R1, 0), IMM(R2, 0),
	{ UDI_PIO_IN_IND + R2, B1, R1 },		/* CAPLENGTH */
	{ UDI_PIO_ADD_IMM + R2, B4, XHCI_USBSTS },
	IMM(R0, 0),
	{ UDI_PIO_IN_IND + R0, B4, R2 },		/* USBSTS */
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B4, 1 },
	SKIPNZ(R1), BR(9),				/* ~0: gone */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, STS_INTRS },
	SKIPNZ(R1), BR(9),				/* not ours */
	{ UDI_PIO_OUT_IND + R1, B4, R2 },		/* W1C */
	IMM(R3, XHCI_RTSOFF), IMM(R4, 0),
	{ UDI_PIO_IN_IND + R4, B4, R3 },		/* RTSOFF */
	{ UDI_PIO_AND_IMM + R4, B4, 0xFFE0 },
	{ UDI_PIO_ADD_IMM + R4, B4, XHCI_IR0 + IR_IMAN },
	IMM(R5, IMAN_IP | IMAN_IE),
	{ UDI_PIO_OUT_IND + R5, B4, R4 },		/* IP W1C, IE on */
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

struct xhci_rdata;
typedef void xhci_done_t(struct xhci_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_boolean_t	timed_out;	/* the last run ended in a poll */
	udi_pio_handle_t pio;
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	xhci_done_t	*done;
} xhci_eng_t;

typedef struct {
	void		*va;
	udi_ubit32_t	bus, bus_hi;	/* a page: offsets never carry */
	udi_dma_handle_t dmah;
} xhci_page_t;

/* CTRL engine operations */
#define C_NONE		0
#define C_INIT		1
#define C_STOP		2
#define C_POLL		3
#define C_PORT		4

/* device slot states */
#define SL_FREE		0
#define SL_DEFAULT	1	/* Address Device BSR 1: at USB address 0 */
#define SL_ADDRESSED	2	/* addressed: rd->slot[].addr names it */

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	addr;		/* udi_usbd's name (0 in Default) */
	udi_ubit8_t	speed;		/* UDI_USB_SPEED_* */
	udi_ubit8_t	xspeed;		/* XS_* */
	udi_ubit8_t	root_port;
	udi_ubit8_t	tt_slot, tt_port;
	udi_ubit8_t	mtt, is_hub, hub_nports, hub_ttt;
	udi_ubit8_t	entries;	/* slot context Context Entries */
	udi_ubit16_t	ctx;		/* output device context block */
	udi_ubit16_t	mp0;
	udi_ubit32_t	route;
	udi_ubit8_t	ep[32];		/* rd->ep index by DCI, XHCI_NONE */
} xhci_slot_t;

/* endpoint states */
#define EP_FREE		0
#define EP_OPEN		1
#define EP_PARKED	2	/* default pipe between handles */
#define EP_CLOSING	3	/* no new transfers */
#define EP_OPENING	4	/* EP_OPEN job running */

struct xhci_iso;

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	gen;		/* generation (jobs queued on it) */
	udi_ubit32_t	cid;		/* the client's ep_handle (X4) */
	udi_ubit8_t	slot, dci, type, in;
	udi_ubit8_t	opened_addr;	/* dev_addr of the open (default
					   pipe: 0 or the real one) */
	udi_ubit8_t	qhead, qtail;	/* transfer queue (xfer indices) */
	udi_boolean_t	halted;		/* an error halted it: recovery */
	udi_boolean_t	running;	/* a doorbell since the last stop */
	udi_ubit8_t	cycle;		/* producer cycle state */
	udi_ubit8_t	nblk;		/* ring blocks */
	udi_ubit16_t	ring;		/* first ring block */
	udi_ubit16_t	ntrb;		/* TRBs in the ring, Link included */
	udi_ubit16_t	enq;		/* enqueue index */
	udi_ubit16_t	mps;
	udi_ubit8_t	ival, burst, mult;	/* endpoint context fields */
	udi_ubit8_t	xtype;		/* ET_* */
	udi_ubit32_t	esit;		/* Max ESIT Payload */
	udi_ubit32_t	q_bb;		/* bounce pages of killed chunks,
					   free once the endpoint stopped */
	udi_usbhc_ep_cb_t *ep_cb;	/* ABORT/CLOSE waiting for a copy */
	struct xhci_iso	*iso;		/* isochronous state, else NULL */
} xhci_ep_t;

/* transfer states */
#define XS_FREE		0
#define XS_QUEUED	1	/* waiting for its (next) chunk */
#define XS_ACTIVE	2	/* a chunk is on the ring */
#define XS_COPY		3	/* IN data being copied out */

typedef struct xhci_xfer_s {
	udi_usbhc_xfer_cb_t *cb;
	udi_ubit8_t	state, ep, next;
	udi_ubit8_t	abort_res;	/* != 0: abort when the copy ends */
	udi_boolean_t	in, short_seen, timed;
	udi_ubit32_t	off;		/* data stage bytes done */
	udi_ubit32_t	deadline;	/* tick (timed) */
	/* the current chunk */
	udi_ubit8_t	c_bb[XHCI_CHUNK_PAGES];	/* bounce pages */
	udi_ubit16_t	c_didx[XHCI_CHUNK_PAGES];	/* data TRBs */
	udi_ubit16_t	c_dlen[XHCI_CHUNK_PAGES];
	udi_ubit16_t	c_last;		/* ring index of the IOC TRB */
	udi_ubit8_t	c_nbb, c_ndata, copy_k, c_cc;
	udi_boolean_t	c_short, c_ctl, c_dataseen;
	udi_ubit32_t	c_len;		/* data bytes */
	udi_ubit32_t	c_actual;
	/* isochronous */
	udi_ubit8_t	i_slot;		/* rd->ep[].iso->x[] index */
	udi_ubit8_t	i_sched, i_done;	/* packets on the ring, ended */
	udi_ubit32_t	i_off;		/* data offset of the next to go */
} xhci_xfer_t;

/*
 * Isochronous endpoint state (see "isochronous" below): a ring of packet
 * slots in pages of the endpoint's own, and the per-transfer records.
 */
#define PK_FREE		0
#define PK_RING		1	/* its TD is on the ring */
#define PK_DONE		2	/* ended, waiting to be copied out */
#define PK_COPY		3	/* copy-out in flight */

typedef struct {
	udi_ubit8_t	state, xi, pkt, cc;
	udi_ubit16_t	first, last;	/* ring indices of its TD */
	udi_ubit16_t	len, actual;
	udi_ubit32_t	off;		/* data_buf offset */
} xhci_pk_t;

typedef struct xhci_iso {
	xhci_pk_t	pk[XHCI_ISO_SLOTS];
	xhci_page_t	pg[XHCI_ISO_PAGES];
	udi_ubit8_t	rec[XHCI_ISO_NX][XHCI_ISO_MAXPKT * UDI_USB_ISOC_REC];
	udi_ubit8_t	rec_used[XHCI_ISO_NX];
	udi_ubit8_t	npg, nslot, spp;	/* pages, slots, slots/page */
	udi_ubit8_t	head, n;	/* oldest slot, slots in use */
	udi_boolean_t	copying;
	udi_ubit16_t	slot_size;
	udi_ubit32_t	deadline;	/* tick: the ring must have moved */
} xhci_iso_t;

/* jobs: endpoint and device work that needs commands */
#define J_EPREQ		1	/* an udi_usbhc ep request (cb) */
#define J_RECOVER	2	/* halted endpoint: reset, move dequeue */
#define J_STOP		3	/* stop an endpoint, move dequeue */

typedef struct {
	udi_ubit8_t	kind;
	udi_ubit8_t	ei;		/* the endpoint, XHCI_NONE */
	udi_ubit8_t	gen;		/* its generation when queued */
	udi_usbhc_ep_cb_t *cb;
} xhci_job_t;

/* allocated at bind beside the endpoint table */
typedef struct {
	xhci_slot_t	slot[XHCI_MAX_SLOTS + 1];	/* by slot ID */
	xhci_page_t	sp[XHCI_MAX_SP];		/* scratchpads */
} xhci_tables_t;

typedef struct xhci_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* parent channel event (bind) */
	udi_cb_t	*bind_gcb;	/* parent bind flow */
	udi_pio_handle_t mmio;		/* BAR0 */
	udi_pio_handle_t win;		/* a capability window, or NULL */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_index_t	init_i;
	xhci_eng_t	eng;		/* CTRL: bring-up, ports, stop */
	xhci_eng_t	deng;		/* doorbells and ERDP */

	/* bind */
	udi_ubit8_t	step;
	udi_ubit8_t	walk;		/* capabilities followed */
	udi_ubit8_t	caplen, maxslots, nports, maxports;
	udi_ubit8_t	nslots;		/* MaxSlotsEn */
	udi_boolean_t	csz64, ppc;
	udi_ubit16_t	hciver, nsp;
	udi_ubit32_t	hcs1, hcs2, hcc1;
	udi_ubit32_t	dboff, rtsoff, maplen;
	udi_ubit32_t	xecp;		/* capability chain cursor (bytes) */
	udi_ubit32_t	legsup;		/* USB legacy support cap, 0 none */
	udi_boolean_t	bios_kept;
	udi_boolean_t	platform, dwc3;
	udi_ubit32_t	reglen;		/* size of register set 0, or most */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_timestamp_t	t_os;
	udi_ubit16_t	e_tmp[4 + XHCI_MAX_PORTS];
	udi_ubit8_t	proto[XHCI_MAX_PORTS + 1];	/* USB major by port */
	udi_boolean_t	stopping;	/* unbind / stop in progress */
	udi_boolean_t	have_path;	/* buf_path is allocated */
	udi_boolean_t	intr_on;	/* attached to the interrupt */
	udi_ubit8_t	td;		/* teardown step, 0 none */
#define TD_STOP		1
#define TD_DETACH	2
#define TD_UNBIND	3
	udi_mgmt_cb_t	*dmgmt_cb;	/* UNBIND waiting */

	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;	/* for IN buffers we allocate */
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_cb_t	*tick_gcb;
	udi_cb_t	*job_gcb;	/* allocations a job waits for */
	xhci_page_t	pg[XHCI_NPAGE];

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_boolean_t	want_init, want_stop, want_poll;
	udi_boolean_t	init_for_bind;	/* INIT finishes a usbhc bind */
	udi_boolean_t	attached;	/* parent bind finished */
	udi_usbhc_port_cb_t *port_cb;	/* in progress */
	udi_usbhc_port_cb_t *portq[XHCI_NPORTQ];
	udi_ubit8_t	pq_head, pq_n;
	udi_ubit32_t	portsc[XHCI_MAX_PORTS + 1];

	/* doorbell engine */
	udi_ubit8_t	db_slot[XHCI_NDB], db_target[XHCI_NDB];
	udi_ubit8_t	db_n;
	udi_boolean_t	erdp_dirty;

	/* controller */
	udi_boolean_t	hc_running, dead;
	udi_ubit32_t	now;		/* ticks */
	udi_ubit8_t	poll_ticks;
	udi_boolean_t	starved;	/* a chunk waits for memory */
	udi_boolean_t	in_events;	/* the event ring is being read */

	/* command ring and event ring */
	udi_ubit16_t	cmd_enq, evt_deq;
	udi_ubit8_t	cmd_cycle, evt_cycle;
	udi_boolean_t	cmd_busy;
	udi_ubit32_t	cmd_bus;	/* the TRB of the command running */
	udi_ubit32_t	cmd_deadline;
	udi_ubit8_t	cmd_cc, cmd_slot;
	udi_ubit32_t	mfindex;	/* last MFINDEX read */

	/* jobs */
	xhci_job_t	job[XHCI_NJOB];
	udi_ubit8_t	job_head, job_n, jstep;
	udi_boolean_t	job_running, job_wait;	/* wait: an allocation */
	udi_boolean_t	in_job;		/* job_run is on the stack */
	udi_ubit8_t	j_slot, j_ei;	/* scratch of the running job */
	udi_status_t	j_st;

	/* usbhc child */
	udi_boolean_t	bound;
	udi_channel_t	hc_ch;
	udi_usbhc_bind_cb_t *bind_cb;	/* bind in progress */
	udi_usbhc_bind_cb_t *unbind_cb;
	udi_usbhc_event_cb_t *ev_cb[XHCI_NEV];
	udi_boolean_t	ev_busy[XHCI_NEV];

	/* descriptor blocks and bounce pages */
	udi_ubit32_t	bmap_blk[(XHCI_NBLK + 31) / 32];
	udi_ubit32_t	bmap;		/* bounce pages in use */

	/* allocated at bind: rdata must stay under UDI_MIN_ALLOC_LIMIT */
	xhci_ep_t	*ep;		/* [XHCI_NEP] */
	xhci_xfer_t	*xf;		/* [XHCI_NXFER] */
	xhci_tables_t	*tb;
} xhci_rdata_t;

/* UDI_MIN_ALLOC_LIMIT (4000 bytes) for every allocation */
typedef char xhci_rdata_fits[sizeof (xhci_rdata_t) <= 4000 ? 1 : -1];
typedef char xhci_ep_fits[XHCI_NEP * sizeof (xhci_ep_t) <= 4000 ? 1 : -1];
typedef char xhci_xf_fits[XHCI_NXFER * sizeof (xhci_xfer_t) <= 4000 ? 1 : -1];
typedef char xhci_tb_fits[sizeof (xhci_tables_t) <= 4000 ? 1 : -1];
typedef char xhci_iso_fits[sizeof (xhci_iso_t) <= 4000 ? 1 : -1];

static void ctrl_sched(xhci_rdata_t *rd);
static void ctrl_step(xhci_rdata_t *rd, udi_status_t st);
static void hc_error(xhci_rdata_t *rd, const char *why);
static void ep_kick(xhci_rdata_t *rd, udi_ubit8_t ei);
static void kick_all(xhci_rdata_t *rd);
static void chunk_after(xhci_rdata_t *rd, xhci_xfer_t *x);
static void unbind_continue(xhci_rdata_t *rd);
static void attach_continue(xhci_rdata_t *rd, udi_status_t st);
static void bind_finish(xhci_rdata_t *rd, udi_status_t st);
static void bind_fail(xhci_rdata_t *rd, udi_status_t st);
static void bstep(xhci_rdata_t *rd, udi_status_t st);
static void db_kick(xhci_rdata_t *rd);
static void td_step(xhci_rdata_t *rd);
static void job_run(xhci_rdata_t *rd);
static udi_boolean_t job_add(xhci_rdata_t *rd, udi_ubit8_t kind,
			     udi_ubit8_t ei, udi_usbhc_ep_cb_t *cb);
static void events(xhci_rdata_t *rd);
static void iso_run(xhci_rdata_t *rd, udi_ubit8_t ei);
static void iso_xfer_abort(xhci_rdata_t *rd, xhci_xfer_t *x,
			   udi_ubit8_t res);
static udi_boolean_t iso_abort_all(xhci_rdata_t *rd, udi_ubit8_t ei,
				   udi_ubit8_t res);
static void iso_event(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit16_t idx,
		      udi_ubit8_t cc, udi_ubit32_t res);
static void iso_forget(xhci_rdata_t *rd, udi_ubit8_t ei);
static void iso_free(xhci_rdata_t *rd, xhci_ep_t *ep);
static void iso_xfer_req(xhci_rdata_t *rd, xhci_ep_t *ep,
			 udi_usbhc_xfer_cb_t *cb);

/* ---- script building and running ---------------------------------------- */

static void
s_begin(xhci_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(xhci_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define W8(e, o, v)	s_op((e), OP_W8, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* a 64-bit register: low dword first, then high (§5.1) */
static void
W64(xhci_eng_t *e, udi_ubit32_t off, udi_ubit32_t lo, udi_ubit32_t hi)
{
	W32(e, off, lo);
	W32(e, off + 4, hi);
}

/* value a read entry stored */
static udi_ubit32_t
s_val(xhci_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static xhci_eng_t *
eng_of(udi_cb_t *gcb)
{
	xhci_rdata_t *rd = gcb->context;

	return gcb == rd->deng.gcb ? &rd->deng : &rd->eng;
}

static void
eng_resume(udi_cb_t *gcb)
{
	xhci_eng_t *e = eng_of(gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(xhci_eng_t *e, udi_ubit32_t ms)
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
	xhci_rdata_t *rd = gcb->context;
	xhci_eng_t *e = eng_of(gcb);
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
		udi_debug_printf("xhci: register script failed (%d) at "
				 "entry %d\n", (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(xhci_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	xhci_done_t *done)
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

/* ---- little-endian DMA access ------------------------------------------ */

/*
 * Structures shared with the controller are read and written as aligned
 * 32-bit words, the byte order fixed through a byte array.
 */
typedef union {
	udi_ubit32_t	w;
	udi_ubit8_t	b[4];
} xhci_le32_t;

static udi_ubit32_t
rd32(const void *p)
{
	xhci_le32_t u;

	u.w = *(const volatile udi_ubit32_t *)p;
	return (udi_ubit32_t)u.b[0] | ((udi_ubit32_t)u.b[1] << 8) |
	       ((udi_ubit32_t)u.b[2] << 16) | ((udi_ubit32_t)u.b[3] << 24);
}

static void
wr32(void *p, udi_ubit32_t v)
{
	xhci_le32_t u;

	u.b[0] = (udi_ubit8_t)(v & 0xFF);
	u.b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	u.b[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	u.b[3] = (udi_ubit8_t)((v >> 24) & 0xFF);
	*(volatile udi_ubit32_t *)p = u.w;
}

static udi_boolean_t
tick_reached(xhci_rdata_t *rd, udi_ubit32_t t)
{
	return (rd->now - t) < 0x80000000UL;
}

static void
pg_bar(xhci_rdata_t *rd, unsigned p)
{
	udi_dma_mem_barrier(rd->pg[p].dmah);
}

/* A page from udi_dma_mem_alloc, or FALSE: not what the rings need. */
static udi_boolean_t
page_got(xhci_page_t *g, udi_dma_handle_t h, void *mem, udi_boolean_t single,
	 udi_scgth_t *sg)
{
	udi_ubit32_t lo, hi, len;

	if (mem == NULL || !single || sg->scgth_num_elements != 1)
		return FALSE;
	if (sg->scgth_format & UDI_SCGTH_64) {
		lo = sg->scgth_elements.el64p[0].block_busaddr.first_32;
		hi = sg->scgth_elements.el64p[0].block_busaddr.second_32;
		len = sg->scgth_elements.el64p[0].block_length;
	} else {
		lo = sg->scgth_elements.el32p[0].block_busaddr;
		hi = 0;
		len = sg->scgth_elements.el32p[0].block_length;
	}
	if (len < XHCI_PAGE || (lo & (XHCI_PAGE - 1)) != 0)
		return FALSE;
	g->va = mem;
	g->dmah = h;
	g->bus = lo;
	g->bus_hi = hi;
	return TRUE;
}

/* ---- descriptor blocks and bounce pages ---------------------------------- */

#define MAP_BIT(i)	((udi_ubit32_t)1 << ((i) % 32))

static udi_ubit8_t *
blk_va(xhci_rdata_t *rd, udi_ubit16_t b)
{
	return (udi_ubit8_t *)rd->pg[XHCI_PG_DESC + b / XHCI_BLKS_PER_PAGE].va
	       + (b % XHCI_BLKS_PER_PAGE) * XHCI_BLK;
}

static udi_ubit32_t
blk_bus(xhci_rdata_t *rd, udi_ubit16_t b)
{
	return rd->pg[XHCI_PG_DESC + b / XHCI_BLKS_PER_PAGE].bus +
	       (udi_ubit32_t)(b % XHCI_BLKS_PER_PAGE) * XHCI_BLK;
}

static udi_ubit32_t
blk_hi(xhci_rdata_t *rd, udi_ubit16_t b)
{
	return rd->pg[XHCI_PG_DESC + b / XHCI_BLKS_PER_PAGE].bus_hi;
}

static void
blk_bar(xhci_rdata_t *rd, udi_ubit16_t b)
{
	pg_bar(rd, XHCI_PG_DESC + b / XHCI_BLKS_PER_PAGE);
}

/* n contiguous free blocks inside one page (zeroed); -1 none */
static int
blk_alloc(xhci_rdata_t *rd, unsigned n)
{
	unsigned p, i, run, bit, k;

	for (p = 0; p < XHCI_NDESC_PAGES; p++) {
		run = 0;
		for (i = 0; i < XHCI_BLKS_PER_PAGE; i++) {
			bit = p * XHCI_BLKS_PER_PAGE + i;
			if (rd->bmap_blk[bit / 32] & MAP_BIT(bit)) {
				run = 0;
				continue;
			}
			if (++run == n) {
				for (k = bit + 1 - n; k <= bit; k++)
					rd->bmap_blk[k / 32] |= MAP_BIT(k);
				udi_memset(blk_va(rd, (udi_ubit16_t)(bit + 1 -
						  n)), 0, n * XHCI_BLK);
				return (int)(bit + 1 - n);
			}
		}
	}
	return -1;
}

static void
blk_free(xhci_rdata_t *rd, unsigned first, unsigned n)
{
	for (; n > 0; n--, first++)
		rd->bmap_blk[first / 32] &= ~MAP_BIT(first);
}

static udi_ubit8_t *
bb_va(xhci_rdata_t *rd, udi_ubit8_t b)
{
	return rd->pg[XHCI_PG_BB + b].va;
}

static udi_ubit32_t
bb_bus(xhci_rdata_t *rd, udi_ubit8_t b)
{
	return rd->pg[XHCI_PG_BB + b].bus;
}

static udi_ubit32_t
bb_hi(xhci_rdata_t *rd, udi_ubit8_t b)
{
	return rd->pg[XHCI_PG_BB + b].bus_hi;
}

/* n bounce pages anywhere */
static udi_boolean_t
bb_alloc(xhci_rdata_t *rd, udi_ubit8_t *out, unsigned n)
{
	unsigned i, k = 0;
	udi_ubit32_t m = rd->bmap;

	for (i = 0; i < XHCI_NBB && k < n; i++)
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
chunk_free(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	unsigned k;

	for (k = 0; k < x->c_nbb; k++)
		rd->bmap &= ~MAP_BIT(x->c_bb[k]);
	x->c_nbb = 0;
}

/* the chunk's pages stay with the endpoint until it has stopped */
static void
chunk_quarantine(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	unsigned k;

	for (k = 0; k < x->c_nbb; k++)
		rd->ep[x->ep].q_bb |= MAP_BIT(x->c_bb[k]);
	x->c_nbb = 0;
}

static void
ep_unquarantine(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	if (ep->q_bb != 0) {
		rd->bmap &= ~ep->q_bb;
		ep->q_bb = 0;
		rd->starved = TRUE;
	}
}

/* ---- contexts ------------------------------------------------------------ */

/* context i (0 slot, DCI 1-31) of a device context, or of the input
   context with i + 1 (0 is the input control context) */
static udi_ubit8_t *
ctx_at(xhci_rdata_t *rd, udi_ubit8_t *base, unsigned i)
{
	return base + i * (rd->csz64 ? 64 : 32);
}

static udi_ubit8_t *
in_ctx(xhci_rdata_t *rd, unsigned i)	/* 0 control, 1 slot, 2.. eps */
{
	return ctx_at(rd, rd->pg[XHCI_PG_IN].va, i);
}

static udi_ubit8_t *
dev_ctx(xhci_rdata_t *rd, udi_ubit8_t s, unsigned i)
{
	return ctx_at(rd, blk_va(rd, rd->tb->slot[s].ctx), i);
}

/* blocks a device context takes */
static unsigned
ctx_blks(xhci_rdata_t *rd)
{
	return rd->csz64 ? 2 : 1;
}

/* the input context, cleared */
static void
in_clear(xhci_rdata_t *rd)
{
	udi_memset(rd->pg[XHCI_PG_IN].va, 0, XHCI_PAGE);
}

/* the endpoint state the HC last wrote */
static udi_ubit8_t
ep_hw_state(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	if (ep->slot == 0 || rd->tb->slot[ep->slot].state == SL_FREE)
		return ES_DISABLED;
	blk_bar(rd, rd->tb->slot[ep->slot].ctx);
	return (udi_ubit8_t)EC0_STATE(rd32(dev_ctx(rd, ep->slot, ep->dci)));
}

/* ---- rings ---------------------------------------------------------------- */

static udi_ubit8_t *
trb_va(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit16_t i)
{
	return blk_va(rd, ep->ring) + (udi_ubit32_t)i * TRB_SIZE;
}

static udi_ubit32_t
trb_bus(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit16_t i)
{
	return blk_bus(rd, ep->ring) + (udi_ubit32_t)i * TRB_SIZE;
}

/* a new ring: zeroed, the Link TRB at the end back to the start */
static void
ring_init(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	udi_ubit8_t *l;

	udi_memset(blk_va(rd, ep->ring), 0, (udi_size_t)ep->nblk * XHCI_BLK);
	ep->ntrb = (udi_ubit16_t)(ep->nblk * XHCI_BLK / TRB_SIZE);
	ep->enq = 0;
	ep->cycle = 1;
	l = trb_va(rd, ep, (udi_ubit16_t)(ep->ntrb - 1));
	wr32(l + 0, blk_bus(rd, ep->ring));
	wr32(l + 4, blk_hi(rd, ep->ring));
	wr32(l + 8, 0);
	wr32(l + 12, TRB_TYPE(T_LINK) | TRB_TC);	/* cycle 0: not ours */
	blk_bar(rd, ep->ring);
}

/*
 * Put one TRB at the enqueue index.  The cycle bit of the first TRB of a
 * TD is written inverted (*first_ctl remembers it) and flipped by
 * ring_commit once the whole TD is in place.  Returns its ring index.
 */
static udi_ubit16_t
ring_put(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit32_t p0, udi_ubit32_t p1,
	 udi_ubit32_t st, udi_ubit32_t ctl, udi_boolean_t first)
{
	udi_ubit8_t *t = trb_va(rd, ep, ep->enq);
	udi_ubit16_t i = ep->enq;
	udi_ubit8_t *l;

	wr32(t + 0, p0);
	wr32(t + 4, p1);
	wr32(t + 8, st);
	ctl &= ~TRB_C;
	if (ep->cycle != (first ? 1 : 0))
		ctl |= TRB_C;
	wr32(t + 12, ctl);
	if (++ep->enq == ep->ntrb - 1) {
		/* the Link: chained when the TD goes on past it */
		l = trb_va(rd, ep, ep->enq);
		wr32(l + 12, TRB_TYPE(T_LINK) | TRB_TC |
		     (ctl & TRB_CH) | (ep->cycle ? TRB_C : 0));
		ep->enq = 0;
		ep->cycle ^= 1;
	}
	return i;
}

/* the TD that starts at ring index first is complete: hand it over */
static void
ring_commit(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit16_t first)
{
	udi_ubit8_t *t = trb_va(rd, ep, first);

	blk_bar(rd, ep->ring);
	wr32(t + 12, rd32(t + 12) ^ TRB_C);
	blk_bar(rd, ep->ring);
}

/* ring index of a TRB bus address, or 0xFFFF */
static udi_ubit16_t
ring_idx(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit32_t bus,
	 udi_ubit32_t hi)
{
	udi_ubit32_t b = blk_bus(rd, ep->ring);

	if (hi != blk_hi(rd, ep->ring) || bus < b ||
	    bus - b >= (udi_ubit32_t)ep->ntrb * TRB_SIZE ||
	    (bus & (TRB_SIZE - 1)) != 0)
		return 0xFFFF;
	return (udi_ubit16_t)((bus - b) / TRB_SIZE);
}

/* the dequeue pointer for Set TR Dequeue / a context: enqueue | DCS */
static udi_ubit32_t
ring_deq(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	return trb_bus(rd, ep, ep->enq) | (ep->cycle ? 1UL : 0UL);
}

/* ---- doorbells and ERDP (the second engine) ----------------------------- */

static void
db_step(xhci_rdata_t *rd, udi_status_t st)
{
	/* (an unbind may wait for this engine, whatever the outcome) */
	if (st != UDI_OK)
		hc_error(rd, "doorbell write failed");
	db_kick(rd);
	unbind_continue(rd);
	if (rd->td == TD_STOP)
		td_step(rd);
}

/* ring what waits: doorbells, the event ring dequeue pointer */
static void
db_kick(xhci_rdata_t *rd)
{
	xhci_eng_t *e = &rd->deng;
	udi_ubit32_t rt = rd->rtsoff + XHCI_IR0;
	udi_ubit8_t i;

	if (e->busy || e->mem == NULL || rd->mmio == UDI_NULL_PIO_HANDLE ||
	    (rd->db_n == 0 && !rd->erdp_dirty))
		return;
	s_begin(e);
	if (rd->erdp_dirty) {
		rd->erdp_dirty = FALSE;
		W64(e, rt + IR_ERDP, (rd->pg[XHCI_PG_EVT].bus +
			(udi_ubit32_t)rd->evt_deq * TRB_SIZE) | ERDP_EHB,
		    rd->pg[XHCI_PG_EVT].bus_hi);
	}
	if (rd->hc_running && !rd->dead)
		for (i = 0; i < rd->db_n; i++)
			W32(e, rd->dboff + 4UL * rd->db_slot[i],
			    rd->db_target[i]);
	rd->db_n = 0;
	if (e->n == 0)
		return;
	eng_run(e, rd->mmio, 0, db_step);
}

/* ring doorbell slot (0: the command ring) with target */
static void
doorbell(xhci_rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t target)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->db_n; i++)
		if (rd->db_slot[i] == slot && rd->db_target[i] == target)
			break;
	if (i == rd->db_n) {
		if (rd->db_n == XHCI_NDB) {
			db_kick(rd);		/* busy: queue full */
			if (rd->db_n == XHCI_NDB)
				return;		/* the tick retries */
		}
		rd->db_slot[rd->db_n] = slot;
		rd->db_target[rd->db_n] = target;
		rd->db_n++;
	}
	db_kick(rd);
}

static void
ep_doorbell(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	ep->running = TRUE;
	doorbell(rd, ep->slot, ep->dci);
}

/* ---- the command ring ------------------------------------------------------ */

/* issue one command; the completion event continues the running job */
static void
cmd_issue(xhci_rdata_t *rd, udi_ubit32_t p0, udi_ubit32_t p1,
	  udi_ubit32_t ctl)
{
	udi_ubit8_t *ring = rd->pg[XHCI_PG_CMD].va, *t, *l;

	udi_assert(!rd->cmd_busy);
	t = ring + (udi_ubit32_t)rd->cmd_enq * TRB_SIZE;
	wr32(t + 0, p0);
	wr32(t + 4, p1);
	wr32(t + 8, 0);
	pg_bar(rd, XHCI_PG_CMD);	/* the cycle bit goes last (§4.9.2) */
	wr32(t + 12, (ctl & ~TRB_C) | (rd->cmd_cycle ? TRB_C : 0));
	rd->cmd_bus = rd->pg[XHCI_PG_CMD].bus +
		(udi_ubit32_t)rd->cmd_enq * TRB_SIZE;
	if (++rd->cmd_enq == XHCI_CMD_TRBS - 1) {
		l = ring + (udi_ubit32_t)rd->cmd_enq * TRB_SIZE;
		wr32(l + 0, rd->pg[XHCI_PG_CMD].bus);
		wr32(l + 4, rd->pg[XHCI_PG_CMD].bus_hi);
		wr32(l + 8, 0);
		wr32(l + 12, TRB_TYPE(T_LINK) | TRB_TC |
		     (rd->cmd_cycle ? TRB_C : 0));
		rd->cmd_enq = 0;
		rd->cmd_cycle ^= 1;
	}
	pg_bar(rd, XHCI_PG_CMD);
	pg_bar(rd, XHCI_PG_IN);
	rd->cmd_busy = TRUE;
	rd->cmd_deadline = rd->now + XHCI_CMD_TICKS;
	DPRINTF(("xhci: command %d (0x%08x)\n", (int)TRB_GET_TYPE(ctl),
		 (unsigned)ctl));
	doorbell(rd, 0, 0);
}

static void
cmd_ring_init(xhci_rdata_t *rd)
{
	udi_memset(rd->pg[XHCI_PG_CMD].va, 0, XHCI_PAGE);
	rd->cmd_enq = 0;
	rd->cmd_cycle = 1;
	rd->cmd_busy = FALSE;
	pg_bar(rd, XHCI_PG_CMD);
}

static void
evt_ring_init(xhci_rdata_t *rd)
{
	udi_ubit8_t *erst = (udi_ubit8_t *)rd->pg[XHCI_PG_MISC].va +
		XHCI_ERST_OFF;

	udi_memset(rd->pg[XHCI_PG_EVT].va, 0, XHCI_PAGE);
	wr32(erst + 0, rd->pg[XHCI_PG_EVT].bus);
	wr32(erst + 4, rd->pg[XHCI_PG_EVT].bus_hi);
	wr32(erst + 8, XHCI_EVT_TRBS);
	wr32(erst + 12, 0);
	rd->evt_deq = 0;
	rd->evt_cycle = 1;
	pg_bar(rd, XHCI_PG_EVT);
	pg_bar(rd, XHCI_PG_MISC);
}

/* ---- transfers ------------------------------------------------------------ */

static xhci_ep_t *
ep_of_handle(xhci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	for (i = 0; h != 0 && i < XHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN && rd->ep[i].cid == h)
			return &rd->ep[i];
	return NULL;
}

/* an EP_OPEN's client-chosen handle is usable: non-zero, not in use */
static udi_boolean_t
cid_free(xhci_rdata_t *rd, udi_ubit32_t h)
{
	unsigned i;

	if (h == 0)
		return FALSE;
	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].cid == h)
			return FALSE;
	return TRUE;
}

static xhci_xfer_t *
xfer_of(xhci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i < XHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL && UDI_GCB(rd->xf[i].cb) == gcb)
			return &rd->xf[i];
	return NULL;
}

/* a completion code as a udi_usbhc result */
static udi_ubit8_t
cc_result(udi_ubit8_t cc)
{
	switch (cc) {
	case CC_SUCCESS:
	case CC_SHORT_PACKET:	return UDI_USB_OK;
	case CC_STALL:		return UDI_USB_STALL;
	case CC_BABBLE:		return UDI_USB_BABBLE;
	case CC_DATA_BUFFER:	return UDI_USB_DATABUF;
	case CC_TRANSACTION:
	case CC_SPLIT:		return UDI_USB_TIMEOUT;
	case CC_MISSED_SERVICE:	return UDI_USB_MISSED;
	case CC_SLOT_NOT_ENABLED:
	case CC_EP_NOT_ENABLED:	return UDI_USB_NO_DEVICE;
	default:		return UDI_USB_ERROR;
	}
}

/* TD Size (§4.11.2.4): packets left in the TD after this TRB */
static udi_ubit32_t
td_size(udi_ubit32_t left, udi_ubit16_t mps)
{
	return mps == 0 ? 0 : (left + mps - 1) / mps;
}

/*
 * Build the next chunk of x on its endpoint's ring and ring the doorbell.
 * Control: [Setup] [Data + Normal...] [Status], the whole data stage in
 * one chunk.  Bulk/interrupt: Normal TRBs.  FALSE: no bounce memory now.
 */
static udi_boolean_t
chunk_start(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	xhci_ep_t *ep = &rd->ep[x->ep];
	udi_ubit32_t data, l, left, ctl, maxc;
	udi_boolean_t ctlx = ep->type == UDI_USB_EP_CONTROL;
	udi_ubit16_t first = 0xFFFF, i;
	unsigned nbb, k;

	if (ctlx) {
		data = cb->length;
	} else {
		maxc = (XHCI_CHUNK_MAX / ep->mps) * ep->mps;
		data = cb->length - x->off;
		if (data > maxc)
			data = maxc;
	}
	nbb = (data + XHCI_PAGE - 1) / XHCI_PAGE;
	if (nbb > 0 && !bb_alloc(rd, x->c_bb, nbb))
		return FALSE;
	x->c_nbb = (udi_ubit8_t)nbb;
	x->c_len = data;
	x->c_actual = 0;
	x->c_cc = 0;
	x->c_ndata = 0;
	x->c_short = x->c_dataseen = FALSE;
	x->c_ctl = ctlx;
	for (k = 0; k < nbb; k++) {
		l = data - k * XHCI_PAGE;
		if (l > XHCI_PAGE)
			l = XHCI_PAGE;
		x->c_dlen[k] = (udi_ubit16_t)l;
		if (!x->in) {
			udi_buf_read(cb->data_buf, x->off + k * XHCI_PAGE, l,
				     bb_va(rd, x->c_bb[k]));
			pg_bar(rd, XHCI_PG_BB + x->c_bb[k]);
		}
	}
	if (ctlx) {
		udi_ubit32_t s0, s1;

		s0 = (udi_ubit32_t)cb->setup[0] |
		     ((udi_ubit32_t)cb->setup[1] << 8) |
		     ((udi_ubit32_t)cb->setup[2] << 16) |
		     ((udi_ubit32_t)cb->setup[3] << 24);
		s1 = (udi_ubit32_t)cb->setup[4] |
		     ((udi_ubit32_t)cb->setup[5] << 8) |
		     ((udi_ubit32_t)cb->setup[6] << 16) |
		     ((udi_ubit32_t)cb->setup[7] << 24);
		first = ring_put(rd, ep, s0, s1, TRB_LEN(8),
				 TRB_TYPE(T_SETUP) | TRB_IDT |
				 TRB_TRT(data == 0 ? TRT_NONE :
					 x->in ? TRT_IN : TRT_OUT), TRUE);
	}
	left = data;
	for (k = 0; k < nbb || (k == 0 && !ctlx); k++) {
		/* bulk/interrupt with no data: one zero-length TRB */
		l = nbb > 0 ? x->c_dlen[k] : 0;
		left -= l;
		ctl = TRB_TYPE(ctlx && k == 0 ? T_DATA : T_NORMAL) |
		      (x->in ? TRB_ISP : 0);
		if (ctlx && k == 0 && x->in)
			ctl |= TRB_DIR_IN;
		if (k + 1 < nbb)
			ctl |= TRB_CH;
		else if (!ctlx)
			ctl |= TRB_IOC;
		i = ring_put(rd, ep, nbb > 0 ? bb_bus(rd, x->c_bb[k]) : 0,
			     nbb > 0 ? bb_hi(rd, x->c_bb[k]) : 0,
			     TRB_LEN(l) | TRB_TDSIZE(k + 1 < nbb ?
					 td_size(left, ep->mps) : 0),
			     ctl, first == 0xFFFF);
		if (first == 0xFFFF)
			first = i;
		x->c_didx[k] = i;
		x->c_ndata++;
		x->c_last = i;
	}
	if (ctlx)
		/* opposite direction to the data stage (IN with no data) */
		x->c_last = ring_put(rd, ep, 0, 0, 0, TRB_TYPE(T_STATUS) |
				     TRB_IOC | (data > 0 && x->in ? 0 :
						TRB_DIR_IN), FALSE);
	for (k = 0; k < nbb; k++)
		pg_bar(rd, XHCI_PG_BB + x->c_bb[k]);
	ring_commit(rd, ep, first);
	DPRINTF(("xhci: slot %d dci %d chunk off %d len %d\n",
		 (int)ep->slot, (int)ep->dci, (int)x->off, (int)data));
	x->state = XS_ACTIVE;
	ep_doorbell(rd, ep);
	return TRUE;
}

static void copy_next(xhci_rdata_t *rd, xhci_xfer_t *x);

static void
copy_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_xfer_t *x = xfer_of(rd, gcb);

	udi_assert(x != NULL && x->state == XS_COPY);
	x->cb->data_buf = new_buf;
	x->copy_k++;
	copy_next(rd, x);
}

/* copy the chunk's IN data out, one bounce page per udi_buf_write */
static void
copy_next(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_buf_t *dst = cb->data_buf;
	udi_ubit32_t at = (udi_ubit32_t)x->copy_k * XHCI_PAGE, n, doff;
	udi_size_t dlen = 0;

	if (at >= x->c_actual) {
		x->state = XS_QUEUED;
		chunk_after(rd, x);
		unbind_continue(rd);
		return;
	}
	n = x->c_actual - at;
	if (n > XHCI_PAGE)
		n = XHCI_PAGE;
	doff = x->off + at;
	pg_bar(rd, XHCI_PG_BB + x->c_bb[x->copy_k]);
	if (dst != NULL && dst->buf_size > doff) {
		dlen = dst->buf_size - doff;
		if (dlen > n)
			dlen = n;
	}
	udi_buf_write(copy_done, UDI_GCB(cb), bb_va(rd, x->c_bb[x->copy_k]),
		      n, dst, dst != NULL ? doff : 0, dlen, rd->buf_path);
}

/* the chunk of x ended: copy IN data out, go on */
static void
chunk_done(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	DPRINTF(("xhci: chunk done cc %d actual %d%s\n", (int)x->c_cc,
		 (int)x->c_actual, x->c_short ? " short" : ""));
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
xq_remove(xhci_rdata_t *rd, xhci_ep_t *ep, udi_ubit8_t xi)
{
	udi_ubit8_t *pp = &ep->qhead, prev = XHCI_NONE;

	while (*pp != xi) {
		udi_assert(*pp != XHCI_NONE);
		prev = *pp;
		pp = &rd->xf[*pp].next;
	}
	*pp = rd->xf[xi].next;
	if (ep->qtail == xi)
		ep->qtail = prev;
}

static udi_boolean_t
ep_copying(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	udi_ubit8_t xi;

	if (ep->iso != NULL && ep->iso->copying)
		return TRUE;
	for (xi = ep->qhead; xi != XHCI_NONE; xi = rd->xf[xi].next)
		if (rd->xf[xi].state == XS_COPY)
			return TRUE;
	return FALSE;
}

/* complete x with result and ack it to the client */
static void
xfer_finish(xhci_rdata_t *rd, xhci_xfer_t *x, udi_ubit8_t result)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit8_t ei = x->ep;

	udi_assert(x->state == XS_QUEUED && x->c_nbb == 0);
	xq_remove(rd, &rd->ep[ei], (udi_ubit8_t)(x - rd->xf));
	cb->result = result;
	cb->actual = x->off;
	x->cb = NULL;
	x->state = XS_FREE;
	DPRINTF(("xhci: xfer done result %d actual %d\n", (int)result,
		 (int)cb->actual));
	ep_kick(rd, ei);
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
	job_run(rd);		/* a job may wait for the copy */
}

/* the ended chunk is evaluated (and copied): free it and go on */
static void
chunk_after(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_boolean_t sok;
	udi_ubit8_t fin = XHCI_NONE;	/* NONE: go on with x */

	chunk_free(rd, x);
	x->off += x->c_actual;
	if (x->c_short)
		x->short_seen = TRUE;
	sok = (cb->flags & UDI_USBHC_XFER_SHORT_OK) != 0;
	if (x->abort_res)
		fin = x->abort_res;
	else if (x->c_cc != CC_SUCCESS && x->c_cc != CC_SHORT_PACKET)
		fin = cc_result(x->c_cc);
	else if (x->c_ctl || x->c_short || x->off >= cb->length)
		fin = x->short_seen && !sok ? UDI_USB_SHORT : UDI_USB_OK;
	if (fin != XHCI_NONE)
		xfer_finish(rd, x, fin);	/* kicks the next transfer */
	else {
		ep_kick(rd, x->ep);
		job_run(rd);		/* a job may wait for this copy */
	}
	if (rd->starved)
		kick_all(rd);
}

/*
 * Take the active chunk off the hardware's hands: its pages wait in the
 * endpoint's quarantine until a Stop Endpoint (queued here unless one is
 * already) proves the HC has let go; the dequeue pointer then moves past
 * it.
 */
static void
chunk_kill(xhci_rdata_t *rd, xhci_xfer_t *x)
{
	xhci_ep_t *ep = &rd->ep[x->ep];

	chunk_quarantine(rd, x);
	x->state = XS_QUEUED;
	x->c_actual = 0;
	if (!ep->halted)
		(void)job_add(rd, J_STOP, x->ep, NULL);
}

/* abort one transfer with result res (ABORTED, TIMEOUT, ERROR...) */
static void
xfer_abort(xhci_rdata_t *rd, xhci_xfer_t *x, udi_ubit8_t res)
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
ep_abort_all(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	xhci_ep_t *ep = &rd->ep[ei];
	udi_ubit8_t list = XHCI_NONE, *lp = &list, xi, nxt;
	xhci_xfer_t *x;

	if (ep->type == UDI_USB_EP_ISOC)
		return iso_abort_all(rd, ei, res);
	xi = ep->qhead;
	ep->qhead = ep->qtail = XHCI_NONE;
	for (; xi != XHCI_NONE; xi = nxt) {
		x = &rd->xf[xi];
		nxt = x->next;
		x->next = XHCI_NONE;
		if (x->state == XS_COPY) {
			if (!x->abort_res)
				x->abort_res = res;
			if (ep->qtail != XHCI_NONE)
				rd->xf[ep->qtail].next = xi;
			else
				ep->qhead = xi;
			ep->qtail = xi;
		} else {
			*lp = xi;
			lp = &x->next;
		}
	}
	while ((xi = list) != XHCI_NONE) {
		x = &rd->xf[xi];
		list = x->next;
		if (x->state == XS_ACTIVE)
			chunk_kill(rd, x);
		x->next = ep->qhead;
		ep->qhead = xi;
		if (ep->qtail == XHCI_NONE)
			ep->qtail = xi;
		xfer_finish(rd, x, res);
	}
	return ep_copying(rd, ep);
}

/* jobs queued for endpoint ei: no new TD goes on its ring meanwhile */
static udi_boolean_t
ep_held(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->job_n; i++)
		if (rd->job[(rd->job_head + i) % XHCI_NJOB].ei == ei)
			return TRUE;
	return FALSE;
}

/* start the head transfer's next chunk if the endpoint can take one */
static void
ep_kick(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_xfer_t *x;

	if (ep->state != EP_OPEN || ep_held(rd, ei) || ep->halted ||
	    ep->qhead == XHCI_NONE || rd->dead || !rd->hc_running)
		return;
	if (ep->type == UDI_USB_EP_ISOC) {
		iso_run(rd, ei);
		return;
	}
	x = &rd->xf[ep->qhead];
	if (x->state != XS_QUEUED || x->abort_res)
		return;
	if (!chunk_start(rd, x))
		rd->starved = TRUE;
}

static void
kick_all(xhci_rdata_t *rd)
{
	udi_ubit8_t i;

	rd->starved = FALSE;
	for (i = 0; i < XHCI_NEP; i++)
		ep_kick(rd, i);
}

/* the endpoint halted on an error: recovery before anything else */
static void
ep_halted(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];

	if (ep->halted)
		return;
	ep->halted = TRUE;
	if (!job_add(rd, J_RECOVER, ei, NULL))
		hc_error(rd, "job queue full");
}

/*
 * A Transfer Event for a bulk/control/interrupt endpoint.  Only events
 * naming a TRB of the chunk on the ring count; anything else (a Stopped
 * event for a killed chunk, a late event) is dropped.
 */
static void
xfer_event(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit32_t ptr,
	   udi_ubit32_t hi, udi_ubit8_t cc, udi_ubit32_t res)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_xfer_t *x;
	udi_ubit16_t idx;
	udi_ubit32_t moved = 0;
	unsigned k;
	int d = -1;

	if (ep->type == UDI_USB_EP_ISOC) {
		iso_event(rd, ei, ring_idx(rd, ep, ptr, hi), cc, res);
		return;
	}
	if (cc == CC_STOPPED || cc == CC_STOPPED_LEN ||
	    cc == CC_STOPPED_SHORT)
		return;			/* a Stop Endpoint's: chunk killed */
	if (ep->qhead == XHCI_NONE)
		return;
	x = &rd->xf[ep->qhead];
	if (x->state != XS_ACTIVE)
		return;
	idx = ring_idx(rd, ep, ptr, hi);
	if (idx == 0xFFFF)
		return;
	for (k = 0; k < x->c_ndata; k++) {
		if (x->c_didx[k] == idx)
			d = (int)k;
	}
	/* in the chunk?  the data TRBs, the IOC TRB, or (control) its
	   Setup TRB just before the data */
	if (d < 0 && idx != x->c_last) {
		udi_ubit16_t s = (udi_ubit16_t)(x->c_ndata > 0 ?
						x->c_didx[0] : x->c_last);

		/* the Setup TRB precedes the first data/status TRB (a Link
		   may sit between them) */
		if (!x->c_ctl || !(idx + 1 == s ||
				   (s == 0 && idx == ep->ntrb - 2)))
			return;
		if (cc == CC_SUCCESS)
			return;
		x->c_cc = cc;		/* the Setup failed */
		goto ended;
	}
	if (d >= 0 && x->c_nbb > 0) {
		for (k = 0; k < (unsigned)d; k++)
			moved += x->c_dlen[k];
		moved += res <= x->c_dlen[d] ? x->c_dlen[d] - res : 0;
		x->c_actual = moved;
		x->c_dataseen = TRUE;
		if (cc == CC_SHORT_PACKET || (cc == CC_SUCCESS && res > 0))
			x->c_short = TRUE;
	}
	if (cc != CC_SUCCESS && cc != CC_SHORT_PACKET) {
		x->c_cc = cc;
		goto ended;
	}
	if (idx != x->c_last && x->c_ctl)
		return;			/* short data stage: status follows */
	if (!x->c_dataseen)
		x->c_actual = x->c_len;	/* the whole data stage moved */
	x->c_cc = CC_SUCCESS;
ended:
	if (x->c_cc != CC_SUCCESS && x->c_cc != CC_SHORT_PACKET) {
		x->c_short = FALSE;
		/* the HC halts the endpoint on these (§4.10.2) */
		if (x->c_cc == CC_STALL || x->c_cc == CC_BABBLE ||
		    x->c_cc == CC_TRANSACTION || x->c_cc == CC_SPLIT ||
		    x->c_cc == CC_TRB || ep_hw_state(rd, ep) == ES_HALTED)
			ep_halted(rd, ei);
		else if (x->c_cc != CC_DATA_BUFFER)
			(void)job_add(rd, J_STOP, ei, NULL);
		DPRINTF(("xhci: slot %d dci %d: completion code %d\n",
			 (int)ep->slot, (int)ep->dci, (int)x->c_cc));
	}
	chunk_done(rd, x);
}

/* ---- device slots and endpoint contexts ---------------------------------- */

static udi_ubit8_t
xspeed_of(udi_ubit8_t speed)
{
	switch (speed) {
	case UDI_USB_SPEED_LOW:		return XS_LOW;
	case UDI_USB_SPEED_FULL:	return XS_FULL;
	case UDI_USB_SPEED_HIGH:	return XS_HIGH;
	case UDI_USB_SPEED_SUPER:	return XS_SUPER;
	default:			return XS_SUPER_PLUS;
	}
}

/* the slot udi_usbd calls addr (ADDRESSED), or 0 */
static udi_ubit8_t
slot_by_addr(xhci_rdata_t *rd, udi_ubit8_t addr)
{
	udi_ubit8_t s;

	if (addr == 0)
		return 0;
	for (s = 1; s <= rd->nslots; s++)
		if (rd->tb->slot[s].state == SL_ADDRESSED &&
		    rd->tb->slot[s].addr == addr)
			return s;
	return 0;
}

/* a free endpoint entry, or XHCI_NONE */
static udi_ubit8_t
ep_alloc(xhci_rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].state == EP_FREE) {
			udi_ubit8_t gen = (udi_ubit8_t)(rd->ep[i].gen + 1);

			udi_memset(&rd->ep[i], 0, sizeof rd->ep[i]);
			rd->ep[i].gen = gen;
			rd->ep[i].qhead = rd->ep[i].qtail = XHCI_NONE;
			return i;
		}
	return XHCI_NONE;
}

/* release an endpoint entry and its ring (the HC no longer uses it) */
static void
ep_release(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];

	if (ep->nblk > 0)
		blk_free(rd, ep->ring, ep->nblk);
	ep->nblk = 0;
	ep_unquarantine(rd, ep);
	iso_free(rd, ep);
	if (ep->slot != 0 && rd->tb->slot[ep->slot].ep[ep->dci] == ei)
		rd->tb->slot[ep->slot].ep[ep->dci] = XHCI_NONE;
	ep->state = EP_FREE;
	ep->gen++;
	ep->halted = FALSE;
}

/* Interval (§6.2.3.6): 2^Interval x 125 us */
static udi_ubit8_t
ep_ival(udi_ubit8_t type, udi_ubit8_t speed, udi_ubit8_t b)
{
	udi_ubit8_t e = 3;
	udi_ubit32_t uf;

	if (type == UDI_USB_EP_CONTROL || type == UDI_USB_EP_BULK)
		return 0;
	if (b == 0)
		b = 1;
	if (speed >= UDI_USB_SPEED_HIGH || type == UDI_USB_EP_ISOC) {
		if (b > 16)
			b = 16;
		e = (udi_ubit8_t)(b - 1);
		if (speed < UDI_USB_SPEED_HIGH)
			e = (udi_ubit8_t)(e + 3);	/* FS isoc: frames */
		return e > 15 ? 15 : e;
	}
	/* FS/LS interrupt: bInterval in frames, rounded down to 2^n */
	uf = (udi_ubit32_t)b * 8;
	for (e = 0; ((udi_ubit32_t)2 << e) <= uf; e++)
		;
	return e < 3 ? 3 : e > 10 ? 10 : e;
}

/* an endpoint context for ep at c (input context) */
static void
ep_ctx_fill(xhci_rdata_t *rd, udi_ubit8_t *c, xhci_ep_t *ep)
{
	udi_ubit32_t avg;

	udi_memset(c, 0, rd->csz64 ? 64 : 32);
	avg = ep->type == UDI_USB_EP_CONTROL ? 8 :
	      ep->type == UDI_USB_EP_BULK ? 3072 :
	      ep->esit > 0 ? ep->esit : ep->mps;
	wr32(c + 0, EC0_MULT(ep->mult) | EC0_INTERVAL(ep->ival) |
	     EC0_ESIT_HI(ep->esit));
	wr32(c + 4, EC1_CERR(ep->type == UDI_USB_EP_ISOC ? 0 : 3) |
	     EC1_TYPE(ep->xtype) | EC1_BURST(ep->burst) | EC1_MPS(ep->mps));
	wr32(c + 8, ring_deq(rd, ep));
	wr32(c + 12, blk_hi(rd, ep->ring));
	wr32(c + 16, EC4_AVG(avg) | EC4_ESIT_LO(ep->esit));
}

/* the input slot context from the slot's output one, Context Entries n */
static void
in_slot_copy(xhci_rdata_t *rd, udi_ubit8_t s, udi_ubit8_t n)
{
	udi_ubit8_t *o = dev_ctx(rd, s, 0), *i = in_ctx(rd, 1);

	blk_bar(rd, rd->tb->slot[s].ctx);
	wr32(i + 0, (rd32(o + 0) & ~SC0_ENTRIES(0x1F)) | SC0_ENTRIES(n));
	wr32(i + 4, rd32(o + 4));
	wr32(i + 8, rd32(o + 8));
	wr32(i + 12, 0);
}

/* the highest DCI still in use by the slot (Context Entries) */
static udi_ubit8_t
slot_entries(xhci_rdata_t *rd, udi_ubit8_t s, udi_ubit8_t without)
{
	udi_ubit8_t d, n = 1;

	for (d = 2; d < 32; d++)
		if (d != without && rd->tb->slot[s].ep[d] != XHCI_NONE)
			n = d;
	return n;
}

/* forget a slot: every endpoint and the device context (the HC has let
   go of them: Disable Slot completed, or the controller stopped) */
static void
slot_release(xhci_rdata_t *rd, udi_ubit8_t s)
{
	xhci_slot_t *sl = &rd->tb->slot[s];
	udi_ubit8_t d;

	for (d = 1; d < 32; d++)
		if (sl->ep[d] != XHCI_NONE)
			ep_release(rd, sl->ep[d]);
	if (sl->state != SL_FREE)
		blk_free(rd, sl->ctx, ctx_blks(rd));
	wr32((udi_ubit8_t *)rd->pg[XHCI_PG_MISC].va + 8 * s, 0);
	wr32((udi_ubit8_t *)rd->pg[XHCI_PG_MISC].va + 8 * s + 4, 0);
	pg_bar(rd, XHCI_PG_MISC);
	udi_memset(sl, 0, sizeof *sl);
	for (d = 0; d < 32; d++)
		sl->ep[d] = XHCI_NONE;
	sl->state = SL_FREE;
}

/* commands may go out: running, not failed, no stop under way */
static udi_boolean_t
hw_ok(xhci_rdata_t *rd)
{
	return rd->hc_running && !rd->dead && !rd->stopping && !rd->want_stop;
}

/* ---- jobs -------------------------------------------------------------------
 *
 * Everything that needs commands runs as a job, one at a time, in order:
 * udi_usbhc ep requests, recovery of a halted endpoint, stopping one to
 * take a chunk back.  A job issues at most one command at a time; the
 * Command Completion Event (cmd_cc, cmd_slot) continues it.  While jobs
 * for an endpoint are queued (ep_held) no new TD goes on its ring.
 */

static udi_boolean_t
job_add(xhci_rdata_t *rd, udi_ubit8_t kind, udi_ubit8_t ei,
	udi_usbhc_ep_cb_t *cb)
{
	xhci_job_t *j;

	if (rd->job_n == XHCI_NJOB)
		return FALSE;
	j = &rd->job[(rd->job_head + rd->job_n) % XHCI_NJOB];
	j->kind = kind;
	j->ei = ei;
	j->gen = ei != XHCI_NONE ? rd->ep[ei].gen : 0;
	j->cb = cb;
	rd->job_n++;
	job_run(rd);
	return TRUE;
}

/* the endpoint's handle changed (park, reopen): its queued jobs follow */
static void
job_regen(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t gen)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->job_n; i++)
		if (rd->job[(rd->job_head + i) % XHCI_NJOB].ei == ei)
			rd->job[(rd->job_head + i) % XHCI_NJOB].gen = gen;
}

static void
job_end(xhci_rdata_t *rd)
{
	xhci_job_t *j = &rd->job[rd->job_head];
	udi_ubit8_t ei = j->ei;

	rd->job_head = (udi_ubit8_t)((rd->job_head + 1) % XHCI_NJOB);
	rd->job_n--;
	rd->job_running = FALSE;
	if (ei != XHCI_NONE)
		ep_kick(rd, ei);
	if (rd->starved)
		kick_all(rd);
}

/* ack a job's ep request */
static void
job_ack(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_job_t *j = &rd->job[rd->job_head];
	udi_usbhc_ep_cb_t *cb = j->cb;

	job_end(rd);
	if (cb != NULL) {
		udi_usbhc_ep_ack(cb, st);
	}
}

static udi_status_t
cc_status(udi_ubit8_t cc)
{
	switch (cc) {
	case CC_SUCCESS:	return UDI_OK;
	case CC_BANDWIDTH:
	case CC_RESOURCE:
	case CC_NO_SLOTS:	return UDI_STAT_RESOURCE_UNAVAIL;
	case CC_PARAMETER:	return UDI_STAT_NOT_SUPPORTED;
	default:		return UDI_STAT_HW_PROBLEM;
	}
}

static void
cmd_slot_ep(xhci_rdata_t *rd, udi_ubit32_t type, xhci_ep_t *ep,
	    udi_ubit32_t extra)
{
	cmd_issue(rd, 0, 0, TRB_TYPE(type) | TRB_SLOT(ep->slot) |
		  TRB_EP(ep->dci) | extra);
}

static void
cmd_ctx(xhci_rdata_t *rd, udi_ubit32_t type, udi_ubit8_t s,
	udi_ubit32_t extra)
{
	cmd_issue(rd, rd->pg[XHCI_PG_IN].bus, rd->pg[XHCI_PG_IN].bus_hi,
		  TRB_TYPE(type) | TRB_SLOT(s) | extra);
}

/*
 * Bring an endpoint to a stopped, usable ring whose dequeue pointer is
 * our enqueue index: Stop Endpoint if it runs, Reset Endpoint if it is
 * halted, then Set TR Dequeue Pointer.  rd->jstep bits: 1 stop issued,
 * 2 reset issued, 4 dequeue set, 8 retried once.  A Set TR Dequeue the
 * HC refuses with Context State Error (the endpoint ran again after a
 * doorbell the output context did not show yet) goes round once more,
 * from Stop Endpoint.  ep->running (a doorbell since the last stop)
 * forces the Stop Endpoint whatever the context says.  TRUE when a
 * command went out.
 */
static udi_boolean_t
ep_settle(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	udi_ubit8_t hs;

	if (ep->slot == 0 || rd->tb->slot[ep->slot].state == SL_FREE)
		return FALSE;
	if ((rd->jstep & 4) && rd->cmd_cc == CC_CONTEXT_STATE &&
	    !(rd->jstep & 8))
		rd->jstep = (udi_ubit8_t)((rd->jstep & ~7) | 8);
	if (rd->jstep & 4)
		return FALSE;
	hs = ep_hw_state(rd, ep);
	if ((hs == ES_RUNNING || (ep->running && hs != ES_HALTED &&
				  hs != ES_DISABLED)) && !(rd->jstep & 1)) {
		ep->running = FALSE;
		rd->jstep |= 1;
		cmd_slot_ep(rd, T_STOP_EP, ep, 0);
		return TRUE;
	}
	if (hs == ES_HALTED && !(rd->jstep & 2)) {
		rd->jstep |= 2;
		cmd_slot_ep(rd, T_RESET_EP, ep, 0);	/* TSP 0 */
		return TRUE;
	}
	if (hs == ES_STOPPED || hs == ES_ERROR) {
		rd->jstep |= 4;
		cmd_issue(rd, ring_deq(rd, ep), blk_hi(rd, ep->ring),
			  TRB_TYPE(T_SET_TR_DEQ) | TRB_SLOT(ep->slot) |
			  TRB_EP(ep->dci));
		return TRUE;
	}
	return FALSE;
}

/* J_STOP and J_RECOVER */
static void
job_settle(xhci_rdata_t *rd, xhci_job_t *j)
{
	xhci_ep_t *ep = &rd->ep[j->ei];

	if (ep->state == EP_FREE || !hw_ok(rd)) {
		job_end(rd);
		return;
	}
	if (ep_settle(rd, ep))
		return;
	ep->halted = FALSE;
	/* the chunk memory only once the dequeue pointer moved past it
	   (else it stays with the endpoint until it is released) */
	if (!(rd->jstep & 4) || rd->cmd_cc == CC_SUCCESS)
		ep_unquarantine(rd, ep);
	job_end(rd);
}

/* ---- the EP_OPEN of a default pipe at address 0: a new device slot ---- */

static void
open_dev(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_slot_t *sl;
	xhci_ep_t *ep;
	udi_ubit8_t *c, s, ts;
	udi_ubit32_t dw0, dw2 = 0;
	int b;

	switch (rd->jstep) {
	case 0:
		if (cb->root_port < 1 || cb->root_port > rd->nports ||
		    cb->speed > UDI_USB_SPEED_SUPER_PLUS ||
		    cb->max_packet == 0 || cb->max_packet > 512) {
			job_ack(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->j_ei = ep_alloc(rd);
		if (rd->j_ei == XHCI_NONE ||
		    (b = blk_alloc(rd, XHCI_RING_BLKS)) < 0) {
			job_ack(rd, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		ep = &rd->ep[rd->j_ei];
		ep->state = EP_OPENING;
		ep->ring = (udi_ubit16_t)b;
		ep->nblk = XHCI_RING_BLKS;
		ep->type = UDI_USB_EP_CONTROL;
		ep->xtype = ET_CONTROL;
		ep->dci = 1;
		ep->mps = cb->max_packet;
		ring_init(rd, ep);
		rd->j_slot = 0;
		rd->jstep = 1;
		cmd_issue(rd, 0, 0, TRB_TYPE(T_ENABLE_SLOT));
		return;
	case 1:
		ep = &rd->ep[rd->j_ei];
		s = rd->cmd_slot;
		if (rd->cmd_cc != CC_SUCCESS || s == 0 || s > rd->nslots ||
		    rd->tb->slot[s].state != SL_FREE) {
			udi_debug_printf("xhci: Enable Slot failed (code %d, "
					 "slot %d)\n", (int)rd->cmd_cc, (int)s);
			ep_release(rd, rd->j_ei);
			if (rd->cmd_cc == CC_SUCCESS && s != 0 &&
			    s <= XHCI_MAX_SLOTS && s > rd->nslots) {
				rd->j_slot = s;	/* not ours: give it back */
				rd->j_st = UDI_STAT_RESOURCE_UNAVAIL;
				rd->jstep = 9;
				cmd_issue(rd, 0, 0, TRB_TYPE(T_DISABLE_SLOT) |
					  TRB_SLOT(s));
				return;
			}
			job_ack(rd, cc_status(rd->cmd_cc == CC_SUCCESS ?
					      CC_NO_SLOTS : rd->cmd_cc));
			return;
		}
		rd->j_slot = s;
		sl = &rd->tb->slot[s];
		b = blk_alloc(rd, ctx_blks(rd));
		if (b < 0) {
			ep_release(rd, rd->j_ei);
			rd->j_st = UDI_STAT_RESOURCE_UNAVAIL;
			rd->jstep = 9;
			cmd_issue(rd, 0, 0, TRB_TYPE(T_DISABLE_SLOT) |
				  TRB_SLOT(s));
			return;
		}
		sl->ctx = (udi_ubit16_t)b;
		sl->state = SL_DEFAULT;
		sl->addr = 0;
		sl->speed = cb->speed;
		sl->xspeed = xspeed_of(cb->speed);
		sl->root_port = cb->root_port;
		sl->route = cb->route & 0xFFFFF;
		sl->mp0 = cb->max_packet;
		sl->entries = 1;
		sl->ep[1] = rd->j_ei;
		ep->slot = s;
		wr32((udi_ubit8_t *)rd->pg[XHCI_PG_MISC].va + 8 * s,
		     blk_bus(rd, sl->ctx));
		wr32((udi_ubit8_t *)rd->pg[XHCI_PG_MISC].va + 8 * s + 4,
		     blk_hi(rd, sl->ctx));
		pg_bar(rd, XHCI_PG_MISC);
		blk_bar(rd, sl->ctx);
		/* a LS/FS device behind a high-speed hub: that hub's TT */
		dw0 = SC0_ROUTE(sl->route) | SC0_SPEED(sl->xspeed) |
		      SC0_ENTRIES(1);
		if (cb->speed < UDI_USB_SPEED_HIGH && cb->tt_hub != 0) {
			ts = slot_by_addr(rd, cb->tt_hub);
			if (ts != 0) {
				sl->tt_slot = ts;
				sl->tt_port = cb->tt_port;
				dw2 = SC2_TT_SLOT(ts) | SC2_TT_PORT(cb->tt_port);
				if (cb->tt_flags & UDI_USBHC_TT_MULTI)
					dw0 |= SC0_MTT;
			}
		}
		in_clear(rd);
		wr32(in_ctx(rd, 0) + 4, 0x3);		/* A0 A1 */
		c = in_ctx(rd, 1);
		wr32(c + 0, dw0);
		wr32(c + 4, SC1_ROOT_PORT(sl->root_port));
		wr32(c + 8, dw2);
		ep_ctx_fill(rd, in_ctx(rd, 2), ep);
		DPRINTF(("xhci: slot %d: port %d route 0x%x speed %d\n",
			 (int)s, (int)sl->root_port, (unsigned)sl->route,
			 (int)sl->xspeed));
		rd->jstep = 2;
		cmd_ctx(rd, T_ADDRESS_DEVICE, s, TRB_BSR);
		return;
	case 2:
		s = rd->j_slot;
		ep = &rd->ep[rd->j_ei];
		if (rd->cmd_cc != CC_SUCCESS) {
			udi_debug_printf("xhci: slot %d: Address Device (BSR) "
					 "failed (code %d)\n", (int)s,
					 (int)rd->cmd_cc);
			rd->j_st = cc_status(rd->cmd_cc);
			rd->jstep = 8;
			cmd_issue(rd, 0, 0, TRB_TYPE(T_DISABLE_SLOT) |
				  TRB_SLOT(s));
			return;
		}
		ep->state = EP_OPEN;
		ep->opened_addr = 0;
		ep->cid = cb->ep_handle;
		job_ack(rd, UDI_OK);
		return;
	case 8:		/* Disable Slot after a failed Address Device */
		slot_release(rd, rd->j_slot);
		job_ack(rd, rd->j_st);
		return;
	default:	/* 9: a slot given back */
		job_ack(rd, rd->j_st);
		return;
	}
}

/* EP_OPEN of a default pipe at a real address: the parked slot */
static void
open_ep0(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	udi_ubit8_t s = slot_by_addr(rd, cb->dev_addr), ei;
	xhci_ep_t *ep;

	if (s == 0 || (ei = rd->tb->slot[s].ep[1]) == XHCI_NONE) {
		job_ack(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	ep = &rd->ep[ei];
	if (rd->jstep == 0 && cb->max_packet != 0 &&
	    cb->max_packet != ep->mps) {
		/* a new bMaxPacketSize0: Evaluate Context (§4.6.7) */
		ep->mps = cb->max_packet;
		in_clear(rd);
		wr32(in_ctx(rd, 0) + 4, 0x2);		/* A1 */
		ep_ctx_fill(rd, in_ctx(rd, 2), ep);
		rd->jstep = 1;
		cmd_ctx(rd, T_EVALUATE_CTX, s, 0);
		return;
	}
	if (rd->jstep == 1 && rd->cmd_cc != CC_SUCCESS) {
		job_ack(rd, cc_status(rd->cmd_cc));
		return;
	}
	rd->tb->slot[s].mp0 = ep->mps;
	ep->state = EP_OPEN;
	ep->gen++;
	job_regen(rd, ei, ep->gen);
	ep->opened_addr = cb->dev_addr;
	ep->cid = cb->ep_handle;
	job_ack(rd, UDI_OK);
}

static udi_ubit8_t iso_open_alloc(xhci_rdata_t *rd, xhci_ep_t *ep);

/* EP_OPEN of any other endpoint: Configure Endpoint (add) */
static void
open_ep(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_slot_t *sl;
	xhci_ep_t *ep;
	udi_ubit8_t s, dci, n;
	udi_ubit16_t mps;
	int b;

	switch (rd->jstep) {
	case 0:
		s = slot_by_addr(rd, cb->dev_addr);
		dci = (udi_ubit8_t)((cb->ep_addr & 0x0F) * 2 +
				    ((cb->ep_addr & 0x80) ? 1 : 0));
		if (s == 0 || dci < 2 || dci > 31 ||
		    cb->ep_type == UDI_USB_EP_CONTROL) {
			job_ack(rd, s == 0 ? UDI_STAT_INVALID_STATE :
				UDI_STAT_NOT_SUPPORTED);
			return;
		}
		sl = &rd->tb->slot[s];
		if (sl->ep[dci] != XHCI_NONE) {
			job_ack(rd, UDI_STAT_BUSY);
			return;
		}
		mps = (udi_ubit16_t)(cb->max_packet & 0x7FF);
		if (mps == 0) {
			job_ack(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->j_ei = ep_alloc(rd);
		n = cb->ep_type == UDI_USB_EP_ISOC ? XHCI_ISO_RING_BLKS :
			XHCI_RING_BLKS;
		if (rd->j_ei == XHCI_NONE || (b = blk_alloc(rd, n)) < 0) {
			job_ack(rd, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		ep = &rd->ep[rd->j_ei];
		ep->state = EP_OPENING;
		ep->ring = (udi_ubit16_t)b;
		ep->nblk = n;
		ep->slot = s;
		ep->dci = dci;
		ep->type = cb->ep_type;
		ep->in = (cb->ep_addr & 0x80) != 0;
		ep->mps = mps;
		ep->xtype = (udi_ubit8_t)(ep->type == UDI_USB_EP_ISOC ?
			(ep->in ? ET_ISOCH_IN : ET_ISOCH_OUT) :
			ep->type == UDI_USB_EP_BULK ?
			(ep->in ? ET_BULK_IN : ET_BULK_OUT) :
			(ep->in ? ET_INTR_IN : ET_INTR_OUT));
		ep->ival = ep_ival(ep->type, sl->speed, cb->interval);
		if (sl->speed >= UDI_USB_SPEED_SUPER) {
			ep->burst = cb->ss_max_burst > 15 ? 15 :
				cb->ss_max_burst;
			ep->mult = ep->type == UDI_USB_EP_ISOC ?
				(udi_ubit8_t)(cb->ss_attr & 3) : 0;
		} else if (sl->speed == UDI_USB_SPEED_HIGH &&
			   (ep->type == UDI_USB_EP_ISOC ||
			    ep->type == UDI_USB_EP_INTR)) {
			/* §6.2.3.4: high-bandwidth periodic endpoints */
			ep->burst = (udi_ubit8_t)((cb->max_packet >> 11) & 3);
		}
		if (ep->type == UDI_USB_EP_ISOC || ep->type == UDI_USB_EP_INTR)
			ep->esit = sl->speed >= UDI_USB_SPEED_SUPER &&
				cb->ss_bpi != 0 ? cb->ss_bpi :
				(udi_ubit32_t)ep->mps * (ep->burst + 1U) *
				(ep->mult + 1U);
		ring_init(rd, ep);
		sl->ep[dci] = rd->j_ei;
		if (ep->type == UDI_USB_EP_ISOC) {
			rd->jstep = 1;
			if (iso_open_alloc(rd, ep) != 0)
				return;		/* allocations under way */
		}
		/* FALLTHROUGH */
	case 1:
		ep = &rd->ep[rd->j_ei];
		s = ep->slot;
		if (rd->jstep == 1 && ep->type == UDI_USB_EP_ISOC &&
		    (ep->iso == NULL || ep->iso->npg == 0)) {
			ep_release(rd, rd->j_ei);
			job_ack(rd, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		in_clear(rd);
		n = slot_entries(rd, s, 0);
		in_slot_copy(rd, s, n);
		wr32(in_ctx(rd, 0) + 4, 1UL | (1UL << ep->dci));
		ep_ctx_fill(rd, in_ctx(rd, 1U + ep->dci), ep);
		DPRINTF(("xhci: slot %d: add dci %d type %d mps %d ival %d "
			 "burst %d\n", (int)s, (int)ep->dci, (int)ep->xtype,
			 (int)ep->mps, (int)ep->ival, (int)ep->burst));
		rd->jstep = 2;
		cmd_ctx(rd, T_CONFIGURE_EP, s, 0);
		return;
	default:
		ep = &rd->ep[rd->j_ei];
		if (rd->cmd_cc != CC_SUCCESS) {
			udi_debug_printf("xhci: slot %d: endpoint 0x%02x not "
					 "added (code %d)\n", (int)ep->slot,
					 (int)cb->ep_addr, (int)rd->cmd_cc);
			ep_release(rd, rd->j_ei);
			job_ack(rd, cc_status(rd->cmd_cc));
			return;
		}
		rd->tb->slot[ep->slot].entries =
			slot_entries(rd, ep->slot, 0);
		ep->state = EP_OPEN;
		ep->opened_addr = cb->dev_addr;
		ep->cid = cb->ep_handle;
		job_ack(rd, UDI_OK);
		return;
	}
}

/* EP_SET_ADDRESS: Address Device, BSR 0 */
static void
set_address(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	xhci_slot_t *sl;
	udi_ubit8_t s, old;

	if (ep == NULL || ep->dci != 1 ||
	    rd->tb->slot[ep->slot].state != SL_DEFAULT || cb->dev_addr == 0 ||
	    cb->max_packet == 0 || cb->max_packet > 512) {
		job_ack(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	s = ep->slot;
	sl = &rd->tb->slot[s];
	switch (rd->jstep) {
	case 0:
		/* a stale slot that still answers to that name (a parked
		   default pipe whose reopen never came): disable it */
		old = slot_by_addr(rd, cb->dev_addr);
		if (old != 0) {
			udi_ubit8_t d, open = 0;

			for (d = 1; d < 32; d++)
				if (rd->tb->slot[old].ep[d] != XHCI_NONE &&
				    rd->ep[rd->tb->slot[old].ep[d]].state ==
				    EP_OPEN)
					open++;
			if (open > 0) {
				job_ack(rd, UDI_STAT_BUSY);
				return;
			}
			udi_debug_printf("xhci: slot %d: address %d reused: "
					 "disabled\n", (int)old,
					 (int)cb->dev_addr);
			rd->j_slot = old;
			rd->jstep = 1;
			cmd_issue(rd, 0, 0, TRB_TYPE(T_DISABLE_SLOT) |
				  TRB_SLOT(old));
			return;
		}
		/* FALLTHROUGH */
	case 1:
		if (rd->jstep == 1)
			slot_release(rd, rd->j_slot);
		/* (Address Device reloads the default pipe's context from
		   the input context: a halted ep0 runs again, §4.6.5) */
		ep->mps = cb->max_packet;
		in_clear(rd);
		wr32(in_ctx(rd, 0) + 4, 0x3);		/* A0 A1 */
		in_slot_copy(rd, s, 1);
		ep_ctx_fill(rd, in_ctx(rd, 2), ep);
		rd->jstep = 2;
		cmd_ctx(rd, T_ADDRESS_DEVICE, s, 0);
		return;
	default:
		if (rd->cmd_cc != CC_SUCCESS) {
			udi_debug_printf("xhci: slot %d: Address Device failed "
					 "(code %d)\n", (int)s,
					 (int)rd->cmd_cc);
			job_ack(rd, cc_status(rd->cmd_cc));
			return;
		}
		blk_bar(rd, sl->ctx);
		ep->halted = FALSE;
		sl->state = SL_ADDRESSED;
		sl->addr = cb->dev_addr;
		sl->mp0 = cb->max_packet;
		DPRINTF(("xhci: slot %d is address %d (USB address %d)\n",
			 (int)s, (int)sl->addr,
			 (int)SC3_ADDR(rd32(dev_ctx(rd, s, 0) + 12))));
		job_ack(rd, UDI_OK);
		return;
	}
}

/* EP_HUB: Hub, Number of Ports, TTT, MTT in the slot context */
static void
set_hub(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	udi_ubit8_t s = slot_by_addr(rd, cb->dev_addr);
	xhci_slot_t *sl;
	udi_ubit8_t *c;
	udi_ubit32_t v;

	if (s == 0) {
		job_ack(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	sl = &rd->tb->slot[s];
	if (rd->jstep == 0) {
		sl->is_hub = 1;
		sl->hub_nports = cb->hub_nports;
		sl->hub_ttt = (udi_ubit8_t)(cb->hub_ttt & 3);
		sl->mtt = (cb->tt_flags & UDI_USBHC_TT_MULTI) != 0;
		in_clear(rd);
		in_slot_copy(rd, s, slot_entries(rd, s, 0));
		c = in_ctx(rd, 1);
		v = rd32(c + 0) | SC0_HUB;
		if (sl->mtt && sl->speed == UDI_USB_SPEED_HIGH)
			v |= SC0_MTT;
		wr32(c + 0, v);
		wr32(c + 4, (rd32(c + 4) & 0x00FFFFFFUL) |
		     SC1_NPORTS(sl->hub_nports));
		if (sl->speed == UDI_USB_SPEED_HIGH)
			wr32(c + 8, (rd32(c + 8) & ~SC2_TTT(3)) |
			     SC2_TTT(sl->hub_ttt));
		wr32(in_ctx(rd, 0) + 4, 0x1);		/* A0 */
		rd->jstep = 1;
		cmd_ctx(rd, T_CONFIGURE_EP, s, 0);
		return;
	}
	if (rd->cmd_cc != CC_SUCCESS)
		udi_debug_printf("xhci: slot %d: hub data not taken (code "
				 "%d)\n", (int)s, (int)rd->cmd_cc);
	job_ack(rd, cc_status(rd->cmd_cc));
}

/* wait (TRUE) while a transfer of the slot's endpoints is being copied */
static udi_boolean_t
slot_copying(xhci_rdata_t *rd, udi_ubit8_t s)
{
	udi_ubit8_t d;

	for (d = 1; d < 32; d++)
		if (rd->tb->slot[s].ep[d] != XHCI_NONE &&
		    ep_copying(rd, &rd->ep[rd->tb->slot[s].ep[d]]))
			return TRUE;
	return FALSE;
}

/* EP_CLOSE */
static void
close_ep(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_job_t *j = &rd->job[rd->job_head];
	xhci_ep_t *ep = &rd->ep[j->ei];
	udi_ubit8_t s = ep->slot, d;
	xhci_slot_t *sl = &rd->tb->slot[s];
	udi_boolean_t hw = hw_ok(rd) && sl->state != SL_FREE;

	(void)cb;
	if (rd->jstep == 0 && ep->dci == 1) {
		if (ep->opened_addr == 0 && sl->state == SL_ADDRESSED && hw) {
			/* the handle at address 0 after EP_SET_ADDRESS:
			   the slot waits for the open at its address */
			(void)ep_abort_all(rd, j->ei, UDI_USB_ABORTED);
			if (ep_copying(rd, ep))
				return;
			ep->state = EP_PARKED;
			ep->cid = 0;		/* the client's handle is gone */
			ep->gen++;
			job_regen(rd, j->ei, ep->gen);
			job_ack(rd, UDI_OK);
			return;
		}
		/* the device is gone: every endpoint, then the slot */
		for (d = 1; d < 32; d++)
			if (sl->ep[d] != XHCI_NONE &&
			    rd->ep[sl->ep[d]].state != EP_FREE) {
				rd->ep[sl->ep[d]].state = EP_CLOSING;
				(void)ep_abort_all(rd, sl->ep[d],
						   UDI_USB_NO_DEVICE);
			}
		if (slot_copying(rd, s))
			return;
		rd->jstep = 3;
		if (hw) {
			cmd_issue(rd, 0, 0, TRB_TYPE(T_DISABLE_SLOT) |
				  TRB_SLOT(s));
			return;
		}
		rd->cmd_cc = CC_SUCCESS;
	}
	if (rd->jstep == 3) {
		if (rd->cmd_cc != CC_SUCCESS)
			udi_debug_printf("xhci: slot %d: Disable Slot code "
					 "%d\n", (int)s, (int)rd->cmd_cc);
		DPRINTF(("xhci: slot %d disabled\n", (int)s));
		slot_release(rd, s);
		job_ack(rd, UDI_OK);
		return;
	}
	/* any other endpoint: stop it, then drop it (Configure Endpoint) */
	if (rd->jstep == 0) {
		ep->state = EP_CLOSING;
		(void)ep_abort_all(rd, j->ei, UDI_USB_ABORTED);
		if (ep_copying(rd, ep))
			return;
		rd->jstep = 0x10;
		if (hw && ep_hw_state(rd, ep) == ES_RUNNING) {
			cmd_slot_ep(rd, T_STOP_EP, ep, 0);
			return;
		}
	}
	if (rd->jstep == 0x10) {
		rd->jstep = 0x20;
		if (hw) {
			in_clear(rd);
			in_slot_copy(rd, s, slot_entries(rd, s, ep->dci));
			wr32(in_ctx(rd, 0) + 0, 1UL << ep->dci);	/* D */
			wr32(in_ctx(rd, 0) + 4, 1);			/* A0 */
			cmd_ctx(rd, T_CONFIGURE_EP, s, 0);
			return;
		}
		rd->cmd_cc = CC_SUCCESS;
	}
	if (rd->cmd_cc != CC_SUCCESS)
		udi_debug_printf("xhci: slot %d: drop of dci %d: code %d\n",
				 (int)s, (int)ep->dci, (int)rd->cmd_cc);
	ep_release(rd, j->ei);
	if (sl->state != SL_FREE)
		sl->entries = slot_entries(rd, s, 0);
	job_ack(rd, UDI_OK);
}

/* EP_RESET: drop and add the endpoint (sequence state reset) */
static void
clear_toggle(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_job_t *j = &rd->job[rd->job_head];
	xhci_ep_t *ep = &rd->ep[j->ei];
	xhci_xfer_t *x;
	udi_ubit8_t s = ep->slot;

	(void)cb;
	if (ep->dci == 1 || ep->state != EP_OPEN || !hw_ok(rd)) {
		job_ack(rd, ep->state == EP_OPEN ? UDI_OK :
			UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->jstep == 0) {
		if (ep_copying(rd, ep))
			return;
		if (ep->type != UDI_USB_EP_ISOC && ep->qhead != XHCI_NONE &&
		    (x = &rd->xf[ep->qhead])->state == XS_ACTIVE) {
			/* its chunk goes again once the endpoint is back */
			chunk_quarantine(rd, x);
			x->state = XS_QUEUED;
		}
		rd->jstep = 4;			/* no dequeue: the add sets it */
		if (ep_hw_state(rd, ep) == ES_RUNNING) {
			rd->jstep |= 1;
			cmd_slot_ep(rd, T_STOP_EP, ep, 0);
			return;
		}
	}
	if (!(rd->jstep & 0x20)) {
		rd->jstep |= 0x20;
		in_clear(rd);
		in_slot_copy(rd, s, slot_entries(rd, s, 0));
		wr32(in_ctx(rd, 0) + 0, 1UL << ep->dci);	/* D */
		wr32(in_ctx(rd, 0) + 4, 1UL | (1UL << ep->dci));
		ep_ctx_fill(rd, in_ctx(rd, 1U + ep->dci), ep);
		cmd_ctx(rd, T_CONFIGURE_EP, s, 0);
		return;
	}
	if (rd->cmd_cc != CC_SUCCESS)
		udi_debug_printf("xhci: slot %d: dci %d not re-added (code "
				 "%d)\n", (int)s, (int)ep->dci, (int)rd->cmd_cc);
	ep->running = FALSE;
	ep->halted = FALSE;
	ep_unquarantine(rd, ep);
	if (ep->type == UDI_USB_EP_ISOC)
		iso_forget(rd, j->ei);
	job_ack(rd, cc_status(rd->cmd_cc));
}

/* EP_ABORT */
static void
abort_ep(xhci_rdata_t *rd, udi_usbhc_ep_cb_t *cb)
{
	xhci_job_t *j = &rd->job[rd->job_head];
	xhci_ep_t *ep = &rd->ep[j->ei];

	(void)cb;
	if (rd->jstep == 0) {
		(void)ep_abort_all(rd, j->ei, UDI_USB_ABORTED);
		rd->jstep = 0x10;
	}
	if (ep_copying(rd, ep))
		return;
	rd->jstep &= 0x0F;
	if (ep->state == EP_OPEN && hw_ok(rd) &&
	    ep->dci != 1 && ep_settle(rd, ep)) {
		rd->jstep |= 0x10;
		return;
	}
	ep->halted = FALSE;
	if (!(rd->jstep & 4) || rd->cmd_cc == CC_SUCCESS || !hw_ok(rd))
		ep_unquarantine(rd, ep);
	if (ep->type == UDI_USB_EP_ISOC)
		iso_forget(rd, j->ei);
	job_ack(rd, UDI_OK);
}

static void
job_epreq(xhci_rdata_t *rd, xhci_job_t *j)
{
	udi_usbhc_ep_cb_t *cb = j->cb;

	if (!hw_ok(rd)) {
		if (cb->op == UDI_USBHC_EP_CLOSE && j->ei != XHCI_NONE) {
			close_ep(rd, cb);	/* no commands */
			return;
		}
		job_ack(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case UDI_USBHC_EP_OPEN:
		if (cb->ep_addr != 0)
			open_ep(rd, cb);
		else if (cb->dev_addr == 0)
			open_dev(rd, cb);
		else
			open_ep0(rd, cb);
		break;
	case UDI_USBHC_EP_SET_ADDRESS:
		set_address(rd, cb);
		break;
	case UDI_USBHC_EP_HUB:
		set_hub(rd, cb);
		break;
	case UDI_USBHC_EP_CLOSE:
		close_ep(rd, cb);
		break;
	case UDI_USBHC_EP_RESET:
		clear_toggle(rd, cb);
		break;
	default:
		abort_ep(rd, cb);
		break;
	}
}

/* run the head job one step, unless it waits for something */
static void
job_run(xhci_rdata_t *rd)
{
	xhci_job_t *j;
	xhci_ep_t *ep;
	udi_ubit8_t n, h, st;

	if (rd->in_job)
		return;
	rd->in_job = TRUE;
	while (rd->job_n > 0 && !rd->cmd_busy && !rd->job_wait) {
		j = &rd->job[rd->job_head];
		if (!rd->job_running) {
			rd->job_running = TRUE;
			rd->jstep = 0;
			/* the endpoint may have gone since it was queued */
			ep = j->ei != XHCI_NONE ? &rd->ep[j->ei] : NULL;
			if (ep != NULL && (ep->gen != j->gen ||
					   ep->state == EP_FREE)) {
				if (j->kind == J_EPREQ)
					job_ack(rd, j->cb->op ==
						UDI_USBHC_EP_CLOSE ||
						j->cb->op ==
						UDI_USBHC_EP_ABORT ? UDI_OK :
						UDI_STAT_INVALID_STATE);
				else
					job_end(rd);
				continue;
			}
		}
		n = rd->job_n;
		h = rd->job_head;
		st = rd->jstep;
		if (j->kind == J_EPREQ)
			job_epreq(rd, j);
		else
			job_settle(rd, j);
		/* waiting for a copy: nothing moved */
		if (rd->job_n == n && rd->job_head == h && !rd->cmd_busy &&
		    !rd->job_wait && rd->jstep == st)
			break;
	}
	rd->in_job = FALSE;
}

/* ---- isochronous ---------------------------------------
 *
 * An isochronous endpoint gets, at EP_OPEN, pages of its own cut into
 * packet slots of its Max ESIT Payload (rounded to 64 bytes, at most a
 * page: no packet crosses a page), up to XHCI_ISO_SLOTS of them.  Each
 * packet of a transfer takes the next free slot and one TD (one Isoch
 * TRB: SIA, or the requested frame for a transfer's first packet; ISP,
 * IOC); packets of later transfers follow as slots free up, so the ring
 * stays fed.  A Transfer Event ends its packet and every earlier one
 * still on the ring (the HC went past them: MISSED).  Ended packets are
 * copied out strictly in order (IN data into data_buf at the packet's
 * offset; the 8-byte record kept per transfer); a transfer is acked once
 * its last packet is out, after its records went into pkt_buf.  Nothing
 * moving for 500 ms with packets on the ring: they are MISSED and the
 * endpoint is stopped (J_STOP) before their slots are used again.
 */

/* ticks without an event before the ring counts as stuck: 500 ms, or
   two service intervals and the furthest a Frame ID may lie ahead
   (2048 ms) for long intervals */
static udi_ubit32_t
iso_patience(xhci_ep_t *ep)
{
	udi_ubit32_t ms = 500, ival = ((udi_ubit32_t)1 << ep->ival) / 8;

	if (2 * ival + 200 > ms)
		ms = 2 * ival + 200 + 2048;
	return ms / XHCI_TICK_MS + 1;
}

static udi_ubit8_t *
pk_va(xhci_iso_t *iso, udi_ubit8_t k)
{
	return (udi_ubit8_t *)iso->pg[k / iso->spp].va +
	       (udi_ubit32_t)(k % iso->spp) * iso->slot_size;
}

static udi_ubit32_t
pk_bus(xhci_iso_t *iso, udi_ubit8_t k)
{
	return iso->pg[k / iso->spp].bus +
	       (udi_ubit32_t)(k % iso->spp) * iso->slot_size;
}

static udi_ubit32_t
pk_hi(xhci_iso_t *iso, udi_ubit8_t k)
{
	return iso->pg[k / iso->spp].bus_hi;
}

/* length of packet i of an isochronous transfer (its record) */
static udi_ubit16_t
iso_plen(udi_usbhc_xfer_cb_t *cb, udi_ubit32_t i)
{
	udi_ubit8_t r[2];

	udi_buf_read(cb->pkt_buf, i * UDI_USB_ISOC_REC, 2, r);
	return (udi_ubit16_t)(r[0] | (r[1] << 8));
}

static void iso_copy(xhci_rdata_t *rd, udi_ubit8_t ei);

static void iso_alloc_pg(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);

static void
iso_alloc_next(xhci_rdata_t *rd)
{
	xhci_iso_t *iso = rd->ep[rd->j_ei].iso;
	udi_ubit8_t want = (udi_ubit8_t)((XHCI_ISO_SLOTS + iso->spp - 1) /
					 iso->spp);

	if (want > XHCI_ISO_PAGES)
		want = XHCI_ISO_PAGES;
	if (iso->npg < want) {
		udi_dma_mem_alloc(iso_alloc_pg, rd->job_gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, XHCI_PAGE, 0);
		return;
	}
	iso->nslot = (udi_ubit8_t)(iso->npg * iso->spp > XHCI_ISO_SLOTS ?
				   XHCI_ISO_SLOTS : iso->npg * iso->spp);
	rd->job_wait = FALSE;
	job_run(rd);
}

static void
iso_alloc_pg(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_iso_t *iso = rd->ep[rd->j_ei].iso;

	(void)gap; (void)must_swap;
	if (!page_got(&iso->pg[iso->npg], h, mem, single, sg)) {
		if (mem != NULL)
			udi_dma_free(h);
		/* what we have so far will do, if anything */
		iso->nslot = (udi_ubit8_t)(iso->npg * iso->spp >
			XHCI_ISO_SLOTS ? XHCI_ISO_SLOTS : iso->npg * iso->spp);
		rd->job_wait = FALSE;
		job_run(rd);
		return;
	}
	iso->npg++;
	iso_alloc_next(rd);
}

static void
iso_mem_got(udi_cb_t *gcb, void *mem)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_ep_t *ep = &rd->ep[rd->j_ei];
	xhci_iso_t *iso = mem;
	udi_ubit32_t sz = (ep->esit + 63) & ~63UL;

	ep->iso = iso;
	iso->slot_size = (udi_ubit16_t)sz;
	iso->spp = (udi_ubit8_t)(XHCI_PAGE / sz);
	iso_alloc_next(rd);
}

/* EP_OPEN of an isochronous endpoint: memory first (the job waits) */
static udi_ubit8_t
iso_open_alloc(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	if (ep->esit == 0 || ep->esit > XHCI_PAGE) {
		udi_debug_printf("xhci: isochronous payload %d per interval "
				 "not supported (4096 at most)\n",
				 (int)ep->esit);
		return 0;		/* no iso: the open fails */
	}
	rd->job_wait = TRUE;
	udi_mem_alloc(iso_mem_got, rd->job_gcb, sizeof (xhci_iso_t), 0);
	return 1;
}

static void
iso_free(xhci_rdata_t *rd, xhci_ep_t *ep)
{
	xhci_iso_t *iso = ep->iso;
	udi_ubit8_t i;

	(void)rd;
	if (iso == NULL)
		return;
	for (i = 0; i < iso->npg; i++)
		udi_dma_free(iso->pg[i].dmah);
	udi_mem_free(iso);
	ep->iso = NULL;
}

/* put the queued packets on the ring while slots are free */
static void
iso_run(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_iso_t *iso = ep->iso;
	udi_usbhc_xfer_cb_t *cb;
	xhci_xfer_t *x;
	xhci_pk_t *pk;
	udi_ubit8_t xi, k;
	udi_ubit16_t len, i, tdpc, bpi;
	udi_ubit32_t ctl;
	udi_boolean_t any = FALSE;

	if (iso == NULL || ep->state != EP_OPEN || ep_held(rd, ei) ||
	    rd->dead || !rd->hc_running)
		return;
	bpi = (udi_ubit16_t)(ep->burst + 1);
	for (xi = ep->qhead; xi != XHCI_NONE; xi = x->next) {
		x = &rd->xf[xi];
		cb = x->cb;
		if (x->abort_res)
			continue;
		while (x->i_sched < cb->n_pkts && iso->n < iso->nslot) {
			k = (udi_ubit8_t)((iso->head + iso->n) % iso->nslot);
			pk = &iso->pk[k];
			len = iso_plen(cb, x->i_sched);
			if (!x->in && len > 0) {
				udi_buf_read(cb->data_buf, x->i_off, len,
					     pk_va(iso, k));
				udi_dma_mem_barrier(iso->pg[k / iso->spp].dmah);
			}
			/* §4.11.2.3: TD Packet Count, burst count, last
			   burst packet count */
			tdpc = (udi_ubit16_t)(len == 0 ? 1 :
					      (len + ep->mps - 1) / ep->mps);
			ctl = TRB_TYPE(T_ISOCH) | TRB_IOC | TRB_ISP |
			      TRB_TBC((tdpc + bpi - 1) / bpi - 1) |
			      TRB_TLBPC(tdpc % bpi == 0 ? bpi - 1 :
					tdpc % bpi - 1);
			if (x->i_sched == 0 &&
			    !(cb->flags & UDI_USBHC_XFER_ASAP))
				ctl |= TRB_FRAME(cb->frame >> 3);
			else
				ctl |= TRB_SIA;
			i = ring_put(rd, ep, pk_bus(iso, k), pk_hi(iso, k),
				     TRB_LEN(len), ctl, TRUE);
			ring_commit(rd, ep, i);
			pk->state = PK_RING;
			pk->xi = xi;
			pk->pkt = (udi_ubit8_t)x->i_sched;
			pk->first = pk->last = i;
			pk->len = len;
			pk->actual = 0;
			pk->cc = 0;
			pk->off = x->i_off;
			x->i_off += len;
			x->i_sched++;
			x->state = XS_ACTIVE;
			iso->n++;
			any = TRUE;
		}
		if (iso->n == iso->nslot)
			break;
	}
	if (any) {
		iso->deadline = rd->now + iso_patience(ep);
		ep_doorbell(rd, ep);
	}
}

static void
iso_rec(xhci_iso_t *iso, xhci_xfer_t *x, xhci_pk_t *pk, udi_ubit8_t res)
{
	udi_ubit8_t *r = iso->rec[x->i_slot] + pk->pkt * UDI_USB_ISOC_REC;

	r[0] = (udi_ubit8_t)(pk->len & 0xFF);
	r[1] = (udi_ubit8_t)(pk->len >> 8);
	r[2] = (udi_ubit8_t)(pk->actual & 0xFF);
	r[3] = (udi_ubit8_t)(pk->actual >> 8);
	r[4] = res;
	r[5] = r[6] = r[7] = 0;
}

static void
iso_ack(xhci_rdata_t *rd, xhci_ep_t *ep, xhci_xfer_t *x)
{
	udi_usbhc_xfer_cb_t *cb = x->cb;
	udi_ubit8_t ei = (udi_ubit8_t)(ep - rd->ep);

	xq_remove(rd, ep, (udi_ubit8_t)(x - rd->xf));
	ep->iso->rec_used[x->i_slot] = 0;
	cb->result = x->abort_res ? x->abort_res : UDI_USB_OK;
	cb->actual = x->off;
	if ((cb->flags & UDI_USBHC_XFER_ASAP))
		cb->frame = (rd->mfindex + 16) & UDI_USBHC_FRAME_MASK;
	x->cb = NULL;
	x->state = XS_FREE;
	udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
	iso_run(rd, ei);
	job_run(rd);
}

static void
iso_rec_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_xfer_t *x = xfer_of(rd, gcb);
	xhci_ep_t *ep;

	udi_assert(x != NULL);
	ep = &rd->ep[x->ep];
	x->cb->pkt_buf = new_buf;
	ep->iso->copying = FALSE;
	iso_ack(rd, ep, x);
	iso_copy(rd, (udi_ubit8_t)(ep - rd->ep));
	unbind_continue(rd);
}

static void
iso_data_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_xfer_t *x = xfer_of(rd, gcb);
	xhci_ep_t *ep;

	udi_assert(x != NULL);
	ep = &rd->ep[x->ep];
	x->cb->data_buf = new_buf;
	ep->iso->copying = FALSE;
	ep->iso->pk[ep->iso->head].state = PK_DONE;
	ep->iso->pk[ep->iso->head].cc |= 0x80;	/* data copied */
	iso_copy(rd, (udi_ubit8_t)(ep - rd->ep));
	unbind_continue(rd);
}

/* copy ended packets out, in order; ack finished transfers */
static void
iso_copy(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_iso_t *iso = ep->iso;
	xhci_xfer_t *x;
	xhci_pk_t *pk;
	udi_buf_t *dst;
	udi_size_t dlen;
	udi_ubit8_t cc, res;

	if (iso == NULL)
		return;
	for (;;) {
		if (iso->copying)
			return;
		/* an aborted transfer whose packets on the ring are all out
		   (the oldest: packets go in queue order): its records say
		   ABORTED for the packets never sent, then the ack */
		if (ep->qhead != XHCI_NONE &&
		    (x = &rd->xf[ep->qhead])->abort_res &&
		    x->i_sched > 0 && x->i_done == x->i_sched) {
			udi_ubit8_t *r;
			udi_ubit16_t l;

			for (; x->i_done < x->cb->n_pkts; x->i_done++) {
				r = iso->rec[x->i_slot] +
					x->i_done * UDI_USB_ISOC_REC;
				l = iso_plen(x->cb, x->i_done);
				r[0] = (udi_ubit8_t)(l & 0xFF);
				r[1] = (udi_ubit8_t)(l >> 8);
				r[2] = r[3] = 0;
				r[4] = UDI_USB_ABORTED;
				r[5] = r[6] = r[7] = 0;
			}
			x->i_sched = x->cb->n_pkts;
			iso->copying = TRUE;
			udi_buf_write(iso_rec_done, UDI_GCB(x->cb),
				      iso->rec[x->i_slot],
				      (udi_size_t)x->cb->n_pkts *
				      UDI_USB_ISOC_REC, x->cb->pkt_buf, 0,
				      (udi_size_t)x->cb->n_pkts *
				      UDI_USB_ISOC_REC, rd->buf_path);
			return;
		}
		if (iso->n == 0 || iso->pk[iso->head].state != PK_DONE)
			break;
		pk = &iso->pk[iso->head];
		x = &rd->xf[pk->xi];
		cc = (udi_ubit8_t)(pk->cc & 0x7F);
		if (x->in && pk->actual > 0 && !(pk->cc & 0x80) &&
		    !x->abort_res) {
			dst = x->cb->data_buf;
			dlen = 0;
			if (dst != NULL && dst->buf_size > pk->off) {
				dlen = dst->buf_size - pk->off;
				if (dlen > pk->actual)
					dlen = pk->actual;
			}
			iso->copying = TRUE;
			pk->state = PK_COPY;
			udi_dma_mem_barrier(iso->pg[iso->head / iso->spp].dmah);
			udi_buf_write(iso_data_done, UDI_GCB(x->cb),
				      pk_va(iso, iso->head), pk->actual, dst,
				      dst != NULL ? pk->off : 0, dlen,
				      rd->buf_path);
			return;
		}
		res = x->abort_res && cc == CC_STOPPED ? UDI_USB_ABORTED :
			cc_result(cc);
		if (res != UDI_USB_OK)
			pk->actual = 0;
		iso_rec(iso, x, pk, res);
		x->off += pk->actual;
		pk->state = PK_FREE;
		iso->head = (udi_ubit8_t)((iso->head + 1) % iso->nslot);
		iso->n--;
		if (++x->i_done == x->cb->n_pkts && !x->abort_res) {
			/* the records into pkt_buf, then the ack */
			iso->copying = TRUE;
			udi_buf_write(iso_rec_done, UDI_GCB(x->cb),
				      iso->rec[x->i_slot],
				      (udi_size_t)x->cb->n_pkts *
				      UDI_USB_ISOC_REC, x->cb->pkt_buf, 0,
				      (udi_size_t)x->cb->n_pkts *
				      UDI_USB_ISOC_REC, rd->buf_path);
			return;
		}
	}
	iso_run(rd, ei);
}

/* end packet slot k (and every one before it still on the ring) */
static void
iso_end_upto(xhci_iso_t *iso, udi_ubit8_t k, udi_ubit8_t cc,
	     udi_ubit16_t actual)
{
	udi_ubit8_t i, j;

	for (i = 0; i < iso->n; i++) {
		j = (udi_ubit8_t)((iso->head + i) % iso->nslot);
		if (iso->pk[j].state != PK_RING)
			continue;
		iso->pk[j].state = PK_DONE;
		if (j == k) {
			iso->pk[j].cc = cc;
			iso->pk[j].actual = actual;
			return;
		}
		iso->pk[j].cc = CC_MISSED_SERVICE;
		iso->pk[j].actual = 0;
	}
}

static void
iso_event(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit16_t idx,
	  udi_ubit8_t cc, udi_ubit32_t res)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_iso_t *iso = ep->iso;
	xhci_pk_t *pk;
	udi_ubit8_t i, k;

	/* An empty ring (4.10.3.1) names no packet.  The pointer may still be
	   where the next TRB goes, and one may have been put there since. */
	if (iso == NULL || idx == 0xFFFF || cc == CC_RING_UNDERRUN ||
	    cc == CC_RING_OVERRUN)
		return;
	for (i = 0; i < iso->n; i++) {
		k = (udi_ubit8_t)((iso->head + i) % iso->nslot);
		pk = &iso->pk[k];
		if (pk->state == PK_RING && idx >= pk->first &&
		    idx <= pk->last) {
			iso_end_upto(iso, k, cc,
				     (udi_ubit16_t)(res <= pk->len ?
						    pk->len - res : 0));
			DPRINTF(("xhci: isoc packet %d code %d\n", (int)k,
				 (int)cc));
			iso->deadline = rd->now + iso_patience(ep);
			iso_copy(rd, ei);
			return;
		}
	}
}

/* every packet still on the ring is over (the endpoint stops) */
static void
iso_forget(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_iso_t *iso = rd->ep[ei].iso;
	udi_ubit8_t i, j;

	if (iso == NULL)
		return;
	for (i = 0; i < iso->n; i++) {
		j = (udi_ubit8_t)((iso->head + i) % iso->nslot);
		if (iso->pk[j].state == PK_RING) {
			iso->pk[j].state = PK_DONE;
			iso->pk[j].cc = CC_STOPPED;
			iso->pk[j].actual = 0;
		}
	}
	iso_copy(rd, ei);
}

/* the ring has not moved for a while: stop it; what was on it MISSED */
static void
iso_watch(xhci_rdata_t *rd, udi_ubit8_t ei)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_iso_t *iso = ep->iso;
	udi_ubit8_t i, j;

	if (iso == NULL || iso->n == 0 || ep_held(rd, ei) ||
	    !tick_reached(rd, iso->deadline))
		return;
	for (i = 0; i < iso->n; i++) {
		j = (udi_ubit8_t)((iso->head + i) % iso->nslot);
		if (iso->pk[j].state == PK_RING) {
			iso->pk[j].state = PK_DONE;
			iso->pk[j].cc = CC_MISSED_SERVICE;
			iso->pk[j].actual = 0;
		}
	}
	(void)job_add(rd, J_STOP, ei, NULL);
	iso_copy(rd, ei);
}

/*
 * Abort every transfer of the endpoint: those with no packet out finish
 * at once, the others once their packets are copied out (records say
 * ABORTED for what was still on the ring, which a stop takes back).
 * TRUE while some are left.
 */
static udi_boolean_t
iso_abort_all(xhci_rdata_t *rd, udi_ubit8_t ei, udi_ubit8_t res)
{
	xhci_ep_t *ep = &rd->ep[ei];
	xhci_xfer_t *x;
	udi_ubit8_t xi, nxt, i, j, n = 0;
	udi_boolean_t ring = FALSE;
	xhci_iso_t *iso = ep->iso;

	/* only what is queued now (acks may queue new transfers) */
	for (xi = ep->qhead; xi != XHCI_NONE; xi = rd->xf[xi].next) {
		if (!rd->xf[xi].abort_res)
			rd->xf[xi].abort_res = res;
		n++;
	}
	/* what is on the ring is over; the stop (held: nothing new goes on
	   the ring meanwhile) takes it back */
	if (iso != NULL) {
		for (i = 0; i < iso->n; i++) {
			j = (udi_ubit8_t)((iso->head + i) % iso->nslot);
			if (iso->pk[j].state == PK_RING) {
				iso->pk[j].state = PK_DONE;
				iso->pk[j].cc = CC_STOPPED;
				iso->pk[j].actual = 0;
				ring = TRUE;
			}
		}
		if (ring && ep->state == EP_OPEN)
			(void)job_add(rd, J_STOP, ei, NULL);
	}
	for (xi = ep->qhead; xi != XHCI_NONE && n > 0; xi = nxt, n--) {
		x = &rd->xf[xi];
		nxt = x->next;
		if (x->i_sched == 0) {
			udi_usbhc_xfer_cb_t *cb = x->cb;

			xq_remove(rd, ep, xi);
			if (iso != NULL)
				iso->rec_used[x->i_slot] = 0;
			cb->result = res;
			cb->actual = 0;
			x->cb = NULL;
			x->state = XS_FREE;
			udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		}
	}
	iso_copy(rd, ei);
	for (xi = ep->qhead; xi != XHCI_NONE; xi = rd->xf[xi].next)
		if (rd->xf[xi].abort_res)
			return TRUE;
	return FALSE;
}

static void
iso_xfer_abort(xhci_rdata_t *rd, xhci_xfer_t *x, udi_ubit8_t res)
{
	xhci_ep_t *ep = &rd->ep[x->ep];

	if (x->i_sched == 0) {
		udi_usbhc_xfer_cb_t *cb = x->cb;

		xq_remove(rd, ep, (udi_ubit8_t)(x - rd->xf));
		if (ep->iso != NULL)
			ep->iso->rec_used[x->i_slot] = 0;
		cb->result = res;
		cb->actual = 0;
		x->cb = NULL;
		x->state = XS_FREE;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	/* its packets share the ring with the others: all of them go */
	if (!x->abort_res)
		x->abort_res = res;
	if (ep->state == EP_OPEN)	/* held: nothing new goes on */
		(void)job_add(rd, J_STOP, x->ep, NULL);
	iso_forget(rd, x->ep);
}

static void
iso_xfer_req(xhci_rdata_t *rd, xhci_ep_t *ep, udi_usbhc_xfer_cb_t *cb)
{
	xhci_iso_t *iso = ep->iso;
	xhci_xfer_t *x;
	udi_ubit32_t i, sum = 0, l;
	udi_ubit8_t xi, r;

	cb->actual = 0;
	if (iso == NULL || cb->n_pkts == 0 ||
	    cb->n_pkts > XHCI_ISO_MAXPKT || cb->pkt_buf == NULL ||
	    cb->pkt_buf->buf_size < (udi_size_t)cb->n_pkts *
	    UDI_USB_ISOC_REC) {
		cb->result = UDI_USB_ERROR;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	for (i = 0; i < cb->n_pkts; i++) {
		l = iso_plen(cb, i);
		if (l > ep->esit)
			break;
		sum += l;
	}
	if (i < cb->n_pkts || sum != cb->length ||
	    (sum > 0 && (cb->data_buf == NULL ||
			 cb->data_buf->buf_size < sum))) {
		cb->result = UDI_USB_ERROR;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	for (r = 0; r < XHCI_ISO_NX && iso->rec_used[r]; r++)
		;
	for (xi = 0; xi < XHCI_NXFER && rd->xf[xi].cb != NULL; xi++)
		;
	if (r == XHCI_ISO_NX || xi == XHCI_NXFER) {
		cb->result = UDI_USB_NO_RESOURCES;
		udi_usbhc_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
		return;
	}
	x = &rd->xf[xi];
	udi_memset(x, 0, sizeof *x);
	x->cb = cb;
	x->ep = (udi_ubit8_t)(ep - rd->ep);
	x->next = XHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->in;
	x->i_slot = r;
	iso->rec_used[r] = 1;
	if (ep->qtail != XHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	iso_run(rd, x->ep);
}

/* ---- the event ring (§4.9.4) ------------------------------------------------ */

static void
port_changed(xhci_rdata_t *rd)
{
	rd->want_poll = TRUE;
	ctrl_sched(rd);
}

/* read every new event; ERDP is written back by the doorbell engine */
static void
events(xhci_rdata_t *rd)
{
	udi_ubit8_t *ring = rd->pg[XHCI_PG_EVT].va, *t;
	udi_ubit32_t p0, p1, st, ctl;
	udi_ubit8_t s, d, ei;
	unsigned n = 0;

	if (rd->in_events || !rd->hc_running)
		return;
	rd->in_events = TRUE;
	while (n < 4 * XHCI_EVT_TRBS) {
		pg_bar(rd, XHCI_PG_EVT);
		t = ring + (udi_ubit32_t)rd->evt_deq * TRB_SIZE;
		ctl = rd32(t + 12);
		if ((ctl & TRB_C) != (udi_ubit32_t)rd->evt_cycle)
			break;
		/* the rest, and the data it tells of, only after the cycle bit */
		pg_bar(rd, XHCI_PG_EVT);
		p0 = rd32(t + 0);
		p1 = rd32(t + 4);
		st = rd32(t + 8);
		if (++rd->evt_deq == XHCI_EVT_TRBS) {
			rd->evt_deq = 0;
			rd->evt_cycle ^= 1;
		}
		n++;
		switch (TRB_GET_TYPE(ctl)) {
		case T_EV_TRANSFER:
			s = (udi_ubit8_t)TRB_GET_SLOT(ctl);
			d = (udi_ubit8_t)TRB_GET_EP(ctl);
			if (s == 0 || s > rd->nslots || d == 0 ||
			    (ctl & EV_ED))
				break;
			ei = rd->tb->slot[s].ep[d];
			if (ei == XHCI_NONE || rd->ep[ei].state == EP_FREE)
				break;
			xfer_event(rd, ei, p0, p1, (udi_ubit8_t)EV_CC(st),
				   EV_LEN(st));
			break;
		case T_EV_COMMAND:
			if (rd->cmd_busy && p0 == rd->cmd_bus &&
			    p1 == rd->pg[XHCI_PG_CMD].bus_hi) {
				rd->cmd_busy = FALSE;
				rd->cmd_cc = (udi_ubit8_t)EV_CC(st);
				rd->cmd_slot = (udi_ubit8_t)TRB_GET_SLOT(ctl);
				DPRINTF(("xhci: command done code %d slot %d\n",
					 (int)rd->cmd_cc, (int)rd->cmd_slot));
				job_run(rd);
			}
			break;
		case T_EV_PORT:
			port_changed(rd);
			break;
		case T_EV_HC:
			udi_debug_printf("xhci: host controller event, code "
					 "%d\n", (int)EV_CC(st));
			break;
		default:
			break;
		}
	}
	rd->in_events = FALSE;
	if (n > 0) {
		rd->erdp_dirty = TRUE;
		db_kick(rd);
	}
}

/* ---- CTRL engine: bring-up ------------------------------------------------- */

static void
init_done(xhci_rdata_t *rd, udi_status_t st)
{
	rd->cop = C_NONE;
	if (st != UDI_OK)
		udi_debug_printf("xhci: controller bring-up failed\n");
	if (rd->init_for_bind)
		bind_finish(rd, st);
	else
		attach_continue(rd, st);
	ctrl_sched(rd);
}

/* the controller is stopped: every slot, ring and job is void */
static void
hc_forget(xhci_rdata_t *rd)
{
	udi_ubit8_t s, i;

	for (s = 1; s <= XHCI_MAX_SLOTS; s++)
		if (rd->tb->slot[s].state != SL_FREE)
			slot_release(rd, s);
	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].state != EP_FREE && rd->ep[i].slot == 0)
			ep_release(rd, i);
	rd->cmd_busy = FALSE;
	rd->db_n = 0;
}

static void
init_step(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen, rt = rd->rtsoff + XHCI_IR0, v;
	udi_ubit8_t *misc = rd->pg[XHCI_PG_MISC].va;
	udi_ubit8_t i;

	if (st != UDI_OK) {
		udi_debug_printf("xhci: %s\n", e->timed_out ?
				 "reset timed out" : "register access failed");
		init_done(rd, st);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		/* halt, reset (§4.22.1), wait for Controller Not Ready 0 */
		rd->hc_running = FALSE;
		s_begin(e);
		/* §4.2: nothing operational is written before CNR is 0
		   (after power-on as after a reset) */
		POLL(e, op + XHCI_USBSTS, STS_CNR, 0);
		W32(e, op + XHCI_USBCMD, 0);
		POLL(e, op + XHCI_USBSTS, STS_HCH, STS_HCH);
		W32(e, op + XHCI_USBCMD, CMD_HCRST);
		POLL(e, op + XHCI_USBCMD, CMD_HCRST, 0);
		POLL(e, op + XHCI_USBSTS, STS_CNR, 0);
		rd->e_tmp[0] = R32(e, op + XHCI_PAGESIZE);
		eng_run(e, rd->mmio, XHCI_RESET_MS, ctrl_step);
		return;
	case 1:
		v = s_val(e, rd->e_tmp[0]);
		if (!(v & 1)) {
			udi_debug_printf("xhci: no 4 KiB page size (PAGESIZE "
					 "0x%x)\n", (unsigned)v);
			init_done(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		hc_forget(rd);
		cmd_ring_init(rd);
		evt_ring_init(rd);
		udi_memset(misc, 0, XHCI_ERST_OFF);	/* DCBAA */
		if (rd->nsp > 0) {
			for (i = 0; i < rd->nsp; i++) {
				wr32(misc + XHCI_SPA_OFF + 8 * i,
				     rd->tb->sp[i].bus);
				wr32(misc + XHCI_SPA_OFF + 8 * i + 4,
				     rd->tb->sp[i].bus_hi);
			}
			wr32(misc + 0, rd->pg[XHCI_PG_MISC].bus +
			     XHCI_SPA_OFF);
			wr32(misc + 4, rd->pg[XHCI_PG_MISC].bus_hi);
		}
		pg_bar(rd, XHCI_PG_MISC);
		s_begin(e);
		W32(e, op + XHCI_CONFIG, rd->nslots);
		W32(e, op + XHCI_DNCTRL, 0);
		W64(e, op + XHCI_DCBAAP, rd->pg[XHCI_PG_MISC].bus,
		    rd->pg[XHCI_PG_MISC].bus_hi);
		W64(e, op + XHCI_CRCR, rd->pg[XHCI_PG_CMD].bus | CRCR_RCS,
		    rd->pg[XHCI_PG_CMD].bus_hi);
		W32(e, rt + IR_IMOD, XHCI_IMOD_1MS);
		W32(e, rt + IR_ERSTSZ, 1);
		W64(e, rt + IR_ERDP, rd->pg[XHCI_PG_EVT].bus,
		    rd->pg[XHCI_PG_EVT].bus_hi);
		W64(e, rt + IR_ERSTBA, rd->pg[XHCI_PG_MISC].bus +
		    XHCI_ERST_OFF, rd->pg[XHCI_PG_MISC].bus_hi);
		W32(e, rt + IR_IMAN, IMAN_IP | IMAN_IE);
		W32(e, op + XHCI_USBSTS, STS_W1C);
		W32(e, op + XHCI_USBCMD, CMD_RS | CMD_INTE | CMD_HSEE);
		POLL(e, op + XHCI_USBSTS, STS_HCH, 0);
		if (rd->ppc)
			for (i = 1; i <= rd->nports; i++)
				W32(e, op + XHCI_PORTSC(i), PS_PP);
		WAIT(e, 20);
		rd->e_tmp[0] = R32(e, op + XHCI_USBSTS);
		for (i = 1; i <= rd->nports; i++)
			rd->e_tmp[i] = R32(e, op + XHCI_PORTSC(i));
		eng_run(e, rd->mmio, XHCI_HALT_MS, ctrl_step);
		return;
	default:
		v = s_val(e, rd->e_tmp[0]);
		for (i = 1; i <= rd->nports; i++)
			rd->portsc[i] = s_val(e, rd->e_tmp[i]);
		if (v & (STS_HCH | STS_HSE | STS_HCE)) {
			udi_debug_printf("xhci: cannot start (USBSTS 0x%08x)\n",
					 (unsigned)v);
			init_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->hc_running = TRUE;
		rd->dead = FALSE;
		udi_debug_printf("xhci: running: %d slots, %d ports, %d-byte "
				 "contexts, %d scratchpad pages\n",
				 (int)rd->nslots, (int)rd->nports,
				 rd->csz64 ? 64 : 32, (int)rd->nsp);
		init_done(rd, UDI_OK);
		return;
	}
}

/* ---- CTRL engine: stop ---------------------------------------------------- */

static void
stop_step(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen;

	if (rd->cstep++ == 0) {
		s_begin(e);
		W32(e, op + XHCI_USBCMD, 0);
		POLL(e, op + XHCI_USBSTS, STS_HCH, STS_HCH);
		W32(e, rd->rtsoff + XHCI_IR0 + IR_IMAN, IMAN_IP);
		eng_run(e, rd->mmio, XHCI_HALT_MS, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("xhci: cannot stop the controller\n");
	else
		udi_debug_printf("xhci: halted\n");
	rd->cop = C_NONE;
	rd->hc_running = FALSE;
	rd->stopping = FALSE;
	rd->cmd_busy = FALSE;		/* halted: no completion will come */
	job_run(rd);			/* jobs end without commands */
	unbind_continue(rd);
	ctrl_sched(rd);
	if (rd->td == TD_STOP)
		td_step(rd);
}

/* ---- CTRL engine: root ports ------------------------------------------------ */

static void
ps_map(xhci_rdata_t *rd, udi_ubit8_t port, udi_usbhc_port_cb_t *cb)
{
	udi_ubit32_t x = rd->portsc[port];
	udi_ubit32_t s = 0, c = 0;
	udi_ubit32_t sp = PS_SPEED(x);

	if (x & PS_CCS)
		s |= UDI_USBHC_PS_CONNECT;
	if (x & PS_PED)
		s |= UDI_USBHC_PS_ENABLE;
	if (x & PS_OCA)
		s |= UDI_USBHC_PS_OVERCURRENT;
	if (x & PS_PR)
		s |= UDI_USBHC_PS_RESET;
	if (x & PS_PP)
		s |= UDI_USBHC_PS_POWER;
	if (PS_PLS(x) == PS_PLS_U3)
		s |= UDI_USBHC_PS_SUSPEND;
	if (x & PS_CCS) {
		if (sp == XS_LOW)
			s |= UDI_USBHC_PS_LOW_SPEED;
		else if (sp == XS_HIGH)
			s |= UDI_USBHC_PS_HIGH_SPEED;
		else if (sp >= XS_SUPER)
			s |= UDI_USBHC_PS_SUPER_SPEED |
			     (sp >= XS_SUPER_PLUS ? UDI_USBHC_PS_SUPER_PLUS : 0);
	}
	if (x & PS_CSC)
		c |= UDI_USBHC_PS_CONNECT;
	if (x & PS_PEC)
		c |= UDI_USBHC_PS_ENABLE;
	if (x & PS_OCC)
		c |= UDI_USBHC_PS_OVERCURRENT;
	if (x & (PS_PRC | PS_WRC))
		c |= UDI_USBHC_PS_RESET;
	cb->status = s;
	cb->change = c;
	cb->speed = sp == XS_LOW ? UDI_USB_SPEED_LOW :
		sp == XS_HIGH ? UDI_USB_SPEED_HIGH :
		sp >= XS_SUPER_PLUS ? UDI_USB_SPEED_SUPER_PLUS :
		sp == XS_SUPER ? UDI_USB_SPEED_SUPER : UDI_USB_SPEED_FULL;
	cb->link_state = (udi_ubit8_t)PS_PLS(x);	/* UDI_USBHC_LINK_* */
	cb->proto = rd->proto[port];
}

/* a PORTSC value to write back without side effects, plus bits */
static udi_ubit32_t
ps_keep(udi_ubit32_t x)
{
	return x & ~PS_WRITE_MASK;
}

static void
port_ack(xhci_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_port_cb_t *cb = rd->port_cb;

	rd->port_cb = NULL;
	rd->cop = C_NONE;
	ps_map(rd, cb->port, cb);
	udi_usbhc_port_ack(cb, st);
	ctrl_sched(rd);
}

static void
port_step(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_eng_t *e = &rd->eng;
	udi_usbhc_port_cb_t *cb = rd->port_cb;
	udi_ubit32_t r = rd->caplen + XHCI_PORTSC(cb->port), v, w = 0;

	switch (rd->cstep++) {
	case 0:
		s_begin(e);
		rd->e_tmp[0] = R32(e, r);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	case 1:
		if (st != UDI_OK) {
			port_ack(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		v = rd->portsc[cb->port] = s_val(e, rd->e_tmp[0]);
		s_begin(e);
		switch (cb->op) {
		case UDI_USBHC_PORT_STATUS:
			port_ack(rd, UDI_OK);
			return;
		case UDI_USBHC_PORT_RESET:
			if (!(v & PS_CCS)) {
				port_ack(rd, UDI_OK);	/* nothing there */
				return;
			}
			/* §4.19.5: PR; the HC times the reset, PRC ends
			   it.  The changes the reset causes (PRC, WRC,
			   PEC) are cleared afterwards. */
			W32(e, r, ps_keep(v) | PS_PR);
			POLL(e, r, PS_PRC, PS_PRC);
			rd->e_tmp[0] = R32(e, r);
			eng_run(e, rd->mmio, XHCI_PORT_RESET_MS, ctrl_step);
			return;
		case UDI_USBHC_PORT_DISABLE:
			w = ps_keep(v) | (rd->proto[cb->port] < 3 ? PS_PED : 0);
			break;
		case UDI_USBHC_PORT_POWER_ON:
			w = ps_keep(v) | PS_PP;
			break;
		case UDI_USBHC_PORT_POWER_OFF:
			w = rd->ppc ? ps_keep(v) & ~PS_PP : ps_keep(v);
			break;
		case UDI_USBHC_PORT_CLEAR_CHANGE:
			w = ps_keep(v);
			if (cb->change & UDI_USBHC_PS_CONNECT)
				w |= PS_CSC;
			if (cb->change & UDI_USBHC_PS_ENABLE)
				w |= PS_PEC;
			if (cb->change & UDI_USBHC_PS_OVERCURRENT)
				w |= PS_OCC;
			if (cb->change & UDI_USBHC_PS_RESET)
				w |= PS_PRC | PS_WRC;
			w |= v & (PS_PLC | PS_CEC);	/* unreported */
			break;
		default:
			port_ack(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->cstep = 3;
		W32(e, r, w);
		rd->e_tmp[0] = R32(e, r);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	case 2:
		/* the reset ended (or timed out) */
		v = s_val(e, rd->e_tmp[0]);
		if (st != UDI_OK)
			udi_debug_printf("xhci: port %d: reset did not end "
					 "(PORTSC 0x%08x)\n", (int)cb->port,
					 (unsigned)v);
		s_begin(e);
		W32(e, r, ps_keep(v) | (v & (PS_PRC | PS_WRC | PS_PEC |
					      PS_PLC)));
		rd->e_tmp[0] = R32(e, r);
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	default:
		rd->portsc[cb->port] = s_val(e, rd->e_tmp[0]);
		port_ack(rd, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	}
}

/* tell udi_usbd about ports with changes it knows */
static void
port_events(xhci_rdata_t *rd)
{
	udi_usbhc_event_cb_t *ev;
	udi_usbhc_port_cb_t pc;		/* only for ps_map's change bits */
	udi_ubit8_t p;

	if (!rd->bound)
		return;
	for (p = 1; p <= rd->nports; p++) {
		ps_map(rd, p, &pc);
		if (pc.change == 0 || (ev = rd->ev_cb[p]) == NULL || rd->ev_busy[p])
			continue;
		rd->ev_busy[p] = TRUE;
		ev->event = UDI_USBHC_EV_PORT_CHANGE;
		ev->port = p;
		ev->reserved = 0;
		udi_usbhc_event_ind(ev);
	}
}

/* every PORTSC, USBSTS, MFINDEX; clear changes udi_usbd does not know */
static void
poll_step(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_eng_t *e = &rd->eng;
	udi_ubit32_t op = rd->caplen, v;
	udi_ubit8_t p;

	if (rd->cstep++ == 0) {
		s_begin(e);
		rd->e_tmp[0] = R32(e, op + XHCI_USBSTS);
		rd->e_tmp[1] = R32(e, rd->rtsoff + XHCI_MFINDEX);
		for (p = 1; p <= rd->nports; p++)
			rd->e_tmp[1 + p] = R32(e, op + XHCI_PORTSC(p));
		eng_run(e, rd->mmio, 0, ctrl_step);
		return;
	}
	if (rd->cstep == 2) {
		if (st != UDI_OK) {
			rd->cop = C_NONE;
			hc_error(rd, "register access failed");
			return;
		}
		v = s_val(e, rd->e_tmp[0]);
		if (rd->hc_running && (v == 0xFFFFFFFFUL ||
		    (v & (STS_HCH | STS_HSE | STS_HCE)))) {
			rd->cop = C_NONE;
			hc_error(rd, v == 0xFFFFFFFFUL ? "gone" :
				 (v & STS_HCE) ? "host controller error" :
				 (v & STS_HSE) ? "host system error" :
				 "halted");
			return;
		}
		rd->mfindex = s_val(e, rd->e_tmp[1]) & 0x3FFF;
		s_begin(e);
		for (p = 1; p <= rd->nports; p++) {
			v = rd->portsc[p] = s_val(e, rd->e_tmp[1 + p]);
			if (v & (PS_PLC | PS_CEC))
				W32(e, op + XHCI_PORTSC(p),
				    ps_keep(v) | (v & (PS_PLC | PS_CEC)));
		}
		port_events(rd);
		if (e->n > 0) {
			eng_run(e, rd->mmio, 0, ctrl_step);
			return;
		}
	}
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

static void
ctrl_step(xhci_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_INIT:		init_step(rd, st); break;
	case C_STOP:		stop_step(rd, st); break;
	case C_POLL:		poll_step(rd, st); break;
	case C_PORT:		port_step(rd, st); break;
	default:		udi_assert(0);
	}
}

static void
ctrl_start(xhci_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL operation, if the engine is free. */
static void
ctrl_sched(xhci_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng.busy || rd->step != 0xFF)
		return;
	if (rd->want_stop) {
		rd->want_stop = FALSE;
		rd->stopping = TRUE;
		ctrl_start(rd, C_STOP);
	} else if (rd->want_init) {
		rd->want_init = FALSE;
		ctrl_start(rd, C_INIT);
	} else if (rd->pq_n > 0 && rd->hc_running) {
		rd->port_cb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % XHCI_NPORTQ);
		rd->pq_n--;
		ctrl_start(rd, C_PORT);
	} else if (rd->want_poll && rd->attached && rd->hc_running) {
		rd->want_poll = FALSE;
		ctrl_start(rd, C_POLL);
	}
}

/* ---- errors -------------------------------------------------------------- */

/* the controller failed: stop it, fail everything, tell udi_usbd */
static void
hc_error(xhci_rdata_t *rd, const char *why)
{
	udi_usbhc_event_cb_t *ev;
	udi_ubit8_t i, ei = rd->nports;

	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("xhci: host controller failed (%s), stopped\n", why);
	rd->want_stop = TRUE;
	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN)
			(void)ep_abort_all(rd, i, UDI_USB_ERROR);
	rd->cmd_busy = FALSE;		/* no completion will come */
	ctrl_sched(rd);
	job_run(rd);
	ei = 0;				/* ev_cb[0]: the HC error */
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
xhci_tick(void *context, udi_ubit32_t nmissed)
{
	xhci_rdata_t *rd = context;
	xhci_xfer_t *x;
	unsigned i;

	rd->now += 1 + nmissed;
	if (rd->hc_running && !rd->dead) {
		events(rd);			/* the interrupt safety net */
		for (i = 0; i < XHCI_NXFER; i++) {	/* timeouts */
			x = &rd->xf[i];
			if (x->cb != NULL && x->timed &&
			    tick_reached(rd, x->deadline)) {
				x->timed = FALSE;
				DPRINTF(("xhci: transfer timed out\n"));
				xfer_abort(rd, x, UDI_USB_TIMEOUT);
			}
		}
		for (i = 0; i < XHCI_NEP; i++)
			if (rd->ep[i].iso != NULL &&
			    rd->ep[i].state == EP_OPEN)
				iso_watch(rd, (udi_ubit8_t)i);
		if (rd->cmd_busy && tick_reached(rd, rd->cmd_deadline)) {
			hc_error(rd, "command timed out");
			return;
		}
	}
	if (rd->starved)
		kick_all(rd);
	db_kick(rd);
	if (++rd->poll_ticks >= XHCI_POLL_TICKS) {
		rd->poll_ticks = 0;
		rd->want_poll = TRUE;
	}
	ctrl_sched(rd);
}

static void
xhci_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	if (rd->hc_running && !rd->dead && !rd->stopping) {
		if (r & STS_HSE)
			hc_error(rd, "host system error");
		else {
			if (r & STS_EINT)
				events(rd);
			if (r & STS_PCD)
				port_changed(rd);
		}
	}
	udi_intr_event_rdy(cb);
}

static void
xhci_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_usbhc provider ---------------------------------------------------- */

static void
bind_finish(xhci_rdata_t *rd, udi_status_t st)
{
	udi_usbhc_bind_cb_t *cb = rd->bind_cb;

	rd->bind_cb = NULL;
	rd->init_for_bind = FALSE;
	if (cb == NULL)
		return;
	cb->meta_version = UDI_USBHC_VERSION_CURRENT;
	cb->max_req = XHCI_NXFER;
	cb->n_ind = (udi_ubit8_t)(rd->nports + 1);
	cb->instance_flags = 0;
	cb->max_xfer = XHCI_MAX_XFER;
	cb->max_ctrl = XHCI_CHUNK_MAX;	/* one TD */
	cb->max_isoc_pkts = XHCI_ISO_MAXPKT;
	cb->hci_version = rd->hciver;
	cb->max_devices = rd->nslots;
	cb->reserved = 0;
	cb->hc_type = UDI_USBHC_XHCI;
	cb->n_ports = rd->nports;
	cb->speeds = (1U << UDI_USB_SPEED_LOW) | (1U << UDI_USB_SPEED_FULL) |
		     (1U << UDI_USB_SPEED_HIGH) | (1U << UDI_USB_SPEED_SUPER) |
		     (1U << UDI_USB_SPEED_SUPER_PLUS);
	cb->hc_flags = UDI_USBHC_F_SLOTS;
	if (st == UDI_OK)
		rd->bound = TRUE;
	udi_usbhc_bind_ack(cb, st);
	if (st == UDI_OK)
		port_changed(rd);	/* report what is already plugged in */
}

static void bind_ev_next(xhci_rdata_t *rd, udi_cb_t *gcb);

static void
bind_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	xhci_rdata_t *rd = gcb->context;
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
bind_ev_next(xhci_rdata_t *rd, udi_cb_t *gcb)
{
	unsigned i;

	for (i = 0; i <= rd->nports; i++)	/* HC error + ports */
		if (rd->ev_cb[i] == NULL) {
			udi_cb_alloc(bind_ev_got, gcb, XHCI_CB_EVENT,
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
xhci_hc_bind_req(udi_usbhc_bind_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	xhci_rdata_t *rd = gcb->context;

	if (cb->meta_version != UDI_USBHC_VERSION_CURRENT) {
		udi_debug_printf("xhci: udi_usbhc 0x%x client refused (0x%x)\n",
				 (unsigned)cb->meta_version,
				 (unsigned)UDI_USBHC_VERSION_CURRENT);
		cb->meta_version = UDI_USBHC_VERSION_CURRENT;
		udi_usbhc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->bound || rd->bind_cb != NULL || rd->unbind_cb != NULL ||
	    rd->dmgmt_cb != NULL) {
		udi_usbhc_bind_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->hc_ch = gcb->channel;
	rd->bind_cb = cb;
	bind_ev_next(rd, gcb);
}

static void
unbind_continue(xhci_rdata_t *rd)
{
	udi_usbhc_bind_cb_t *cb = rd->unbind_cb;
	unsigned i;

	if (cb == NULL || rd->hc_running || rd->stopping ||
	    rd->want_stop || rd->cop == C_STOP || rd->job_n > 0 ||
	    rd->deng.busy)
		return;
	for (i = 0; i < XHCI_NXFER; i++)
		if (rd->xf[i].cb != NULL)
			return;			/* a copy is still in flight */
	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].iso != NULL && rd->ep[i].iso->copying)
			return;
	hc_forget(rd);
	for (i = 0; i < XHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL && !rd->ev_busy[i]) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	rd->unbind_cb = NULL;
	udi_usbhc_unbind_ack(cb);
}

static void
xhci_hc_unbind_req(udi_usbhc_bind_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_usbhc_port_cb_t *pcb;
	udi_ubit8_t i;

	rd->bound = FALSE;
	rd->unbind_cb = cb;
	for (i = 0; i < XHCI_NEP; i++)
		if (rd->ep[i].state == EP_OPEN)
			(void)ep_abort_all(rd, i, UDI_USB_ABORTED);
	while (rd->pq_n > 0) {
		pcb = rd->portq[rd->pq_head];
		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % XHCI_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, UDI_STAT_ABORTED);
	}
	/* halting the controller lets go of every ring at once */
	if (rd->hc_running)
		rd->want_stop = TRUE;
	ctrl_sched(rd);
	unbind_continue(rd);
}

static void
xhci_hc_port_req(udi_usbhc_port_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->port < 1 || cb->port > rd->nports) {
		cb->status = cb->change = 0;
		udi_usbhc_port_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->pq_n == XHCI_NPORTQ || rd->unbind_cb != NULL ||
	    !rd->hc_running) {
		ps_map(rd, cb->port, cb);
		udi_usbhc_port_ack(cb, rd->pq_n == XHCI_NPORTQ ?
				   UDI_STAT_RESOURCE_UNAVAIL :
				   rd->unbind_cb != NULL ?
				   UDI_STAT_TERMINATED : UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->portq[(rd->pq_head + rd->pq_n) % XHCI_NPORTQ] = cb;
	rd->pq_n++;
	ctrl_sched(rd);
}

static void
xhci_hc_ep_req(udi_usbhc_ep_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	xhci_ep_t *ep = NULL;
	udi_ubit8_t ei = XHCI_NONE;

	switch (cb->op) {
	case UDI_USBHC_EP_OPEN:
		if (!cid_free(rd, cb->ep_handle)) {
			udi_usbhc_ep_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		break;
	case UDI_USBHC_EP_SET_ADDRESS:
	case UDI_USBHC_EP_HUB:
		break;
	case UDI_USBHC_EP_CLOSE:
	case UDI_USBHC_EP_ABORT:
	case UDI_USBHC_EP_RESET:
		ep = ep_of_handle(rd, cb->ep_handle);
		if (ep == NULL) {
			udi_usbhc_ep_ack(cb, UDI_STAT_INVALID_STATE);
			return;
		}
		ei = (udi_ubit8_t)(ep - rd->ep);
		if (cb->op == UDI_USBHC_EP_RESET &&
		    (ep->dci == 1 || ep->type == UDI_USB_EP_ISOC)) {
			/* control: every SETUP starts afresh; isochronous
			   has no sequence to reset */
			udi_usbhc_ep_ack(cb, UDI_OK);
			return;
		}
		if (cb->op == UDI_USBHC_EP_CLOSE && ep->dci != 1)
			ep->state = EP_CLOSING;	/* no new transfers */
		break;
	default:
		udi_usbhc_ep_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->bound) {
		udi_usbhc_ep_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (!job_add(rd, J_EPREQ, ei, cb)) {
		if (ep != NULL && cb->op == UDI_USBHC_EP_CLOSE)
			ep->state = EP_OPEN;
		udi_usbhc_ep_ack(cb, UDI_STAT_BUSY);
	}
}

static void
xhci_hc_xfer_req(udi_usbhc_xfer_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	xhci_ep_t *ep = ep_of_handle(rd, cb->ep_handle);
	xhci_xfer_t *x = NULL;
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
		if (ctl && (!(cb->flags & UDI_USBHC_XFER_SETUP) ||
			    cb->length > XHCI_CHUNK_MAX))
			res = UDI_USB_ERROR;
		else if (cb->length > XHCI_MAX_XFER)
			res = UDI_USB_ERROR;	/* above the bind ack's limit */
		else if (!in && cb->length > 0 && (cb->data_buf == NULL ||
			 cb->data_buf->buf_size < cb->length))
			res = UDI_USB_ERROR;	/* OUT without the data */
	}
	if (res == UDI_USB_OK) {
		for (xi = 0; xi < XHCI_NXFER; xi++)
			if (rd->xf[xi].cb == NULL)
				break;
		if (xi == XHCI_NXFER)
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
	x->next = XHCI_NONE;
	x->state = XS_QUEUED;
	x->in = ep->type == UDI_USB_EP_CONTROL
		? (cb->flags & UDI_USBHC_XFER_IN) != 0 : ep->in;
	if (cb->timeout_ms) {
		x->timed = TRUE;
		x->deadline = rd->now + 1 +
			(cb->timeout_ms + XHCI_TICK_MS - 1) / XHCI_TICK_MS;
	}
	if (ep->qtail != XHCI_NONE)
		rd->xf[ep->qtail].next = xi;
	else
		ep->qhead = xi;
	ep->qtail = xi;
	ep_kick(rd, ei);
}

static void
xhci_hc_event_res(udi_usbhc_event_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	unsigned i;

	for (i = 0; i < XHCI_NEV; i++)
		if (rd->ev_cb[i] == cb)
			break;
	if (i == XHCI_NEV) {
		udi_cb_free(UDI_GCB(cb));	/* not ours (any more) */
		return;
	}
	rd->ev_busy[i] = FALSE;
	if (!rd->bound && rd->bind_cb == NULL) {
		rd->ev_cb[i] = NULL;
		udi_cb_free(UDI_GCB(cb));
		unbind_continue(rd);
		return;
	}
	/* a change still pending is reported again by the next poll */
	if (i > 0)
		port_changed(rd);
}

static void
xhci_hc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	xhci_xfer_t *x;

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
xhci_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "usbhc_type");
		UDI_ATTR32_SET(a->attr_value, UDI_USBHC_XHCI);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "identifier", "xhci");
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, XHCI_OPS_HC);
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

/*
 * UNBIND from the bridge: the timer off, the controller halted (no DMA
 * into our pages any more), the interrupt detached, the bus unbound,
 * then everything we allocated freed.
 */
static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
xhci_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_on = FALSE;	/* the event cbs came back with the detach */
	rd->td = TD_UNBIND;
	td_step(rd);
}

static void
win_close(xhci_rdata_t *rd)
{
	if (rd->win != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->win);
	rd->win = UDI_NULL_PIO_HANDLE;
}

/* What the bind got as far as allocating. */
static void
free_all(xhci_rdata_t *rd)
{
	udi_cb_t **gcb[4];
	unsigned i;

	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	for (i = 0; i < XHCI_NPAGE; i++)
		if (rd->pg[i].va != NULL) {
			udi_dma_free(rd->pg[i].dmah);
			rd->pg[i].va = NULL;
		}
	for (i = 0; rd->tb != NULL && i < XHCI_MAX_SP; i++)
		if (rd->tb->sp[i].va != NULL) {
			udi_dma_free(rd->tb->sp[i].dmah);
			rd->tb->sp[i].va = NULL;
		}
	rd->nsp = 0;
	for (i = 0; i < XHCI_NEV; i++)
		if (rd->ev_cb[i] != NULL) {
			udi_cb_free(UDI_GCB(rd->ev_cb[i]));
			rd->ev_cb[i] = NULL;
		}
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	win_close(rd);
	/* (isr is null once the bridge has it) */
	if (!UDI_HANDLE_IS_NULL(rd->mmio, udi_pio_handle_t))
		udi_pio_unmap(rd->mmio);
	if (!UDI_HANDLE_IS_NULL(rd->isr, udi_pio_handle_t))
		udi_pio_unmap(rd->isr);
	rd->mmio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (!UDI_HANDLE_IS_NULL(rd->constraints, udi_dma_constraints_t))
		udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	if (rd->eng.mem != NULL)
		udi_mem_free(rd->eng.mem);
	if (rd->deng.mem != NULL)
		udi_mem_free(rd->deng.mem);
	rd->eng.mem = rd->deng.mem = NULL;
	gcb[0] = &rd->eng.gcb;
	gcb[1] = &rd->deng.gcb;
	gcb[2] = &rd->tick_gcb;
	gcb[3] = &rd->job_gcb;
	for (i = 0; i < 4; i++) {
		if (*gcb[i] != NULL)
			udi_cb_free(*gcb[i]);
		*gcb[i] = NULL;
	}
	if (rd->ep != NULL)
		udi_mem_free(rd->ep);
	if (rd->xf != NULL)
		udi_mem_free(rd->xf);
	if (rd->tb != NULL)
		udi_mem_free(rd->tb);
	rd->ep = NULL;
	rd->xf = NULL;
	rd->tb = NULL;
}

static void
td_step(xhci_rdata_t *rd)
{
	unsigned i;

	switch (rd->td) {
	case TD_STOP:
		/* wait for the stop and for every copy in flight */
		if (rd->hc_running || rd->want_stop || rd->cop != C_NONE ||
		    rd->eng.busy ||
		    rd->deng.busy || rd->job_n > 0 || rd->pq_n > 0 ||
		    rd->port_cb != NULL)
			return;
		for (i = 0; i < XHCI_NXFER; i++)
			if (rd->xf[i].cb != NULL)
				return;
		for (i = 0; i < XHCI_NEP; i++)
			if (rd->ep[i].iso != NULL && rd->ep[i].iso->copying)
				return;
		hc_forget(rd);
		if (rd->intr_on) {
			rd->td = TD_DETACH;	/* xhci_intr_detach_ack goes on */
			udi_cb_alloc(td_detach_cb, rd->job_gcb,
				     XHCI_CB_INTR, rd->bind_gcb->channel);
			return;
		}
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td = 0;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	default:
		return;
	}
}

static void
xhci_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op,
		 udi_ubit8_t parent_id)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op == UDI_DMGMT_PREPARE_TO_SUSPEND ||
	    mgmt_op == UDI_DMGMT_SUSPEND) {
		/* udi_usbhc 0.91 "Power": no suspend yet, keep us running */
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->dmgmt_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->bind_gcb == NULL) {	/* the bridge refused us */
		free_all(rd);
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->attached)
		udi_timer_cancel(rd->tick_gcb);
	rd->attached = FALSE;
	rd->dmgmt_cb = cb;
	while (rd->pq_n > 0) {		/* never run now: back with ABORTED */
		udi_usbhc_port_cb_t *pcb = rd->portq[rd->pq_head];

		rd->pq_head = (udi_ubit8_t)((rd->pq_head + 1) % XHCI_NPORTQ);
		rd->pq_n--;
		pcb->status = pcb->change = 0;
		udi_usbhc_port_ack(pcb, UDI_STAT_ABORTED);
	}
	rd->bound = FALSE;
	if (rd->hc_running)
		rd->want_stop = TRUE;
	rd->want_poll = FALSE;
	rd->td = TD_STOP;
	ctrl_sched(rd);
	td_step(rd);
}

/* ---- parent (bus) bind ------------------------------------------------- */

/* bind steps (rd->step); 0xFF: bound, the CTRL engine may run */
#define S_CAPS		10	/* capability registers read */
#define S_WALK		11	/* next extended capability */
#define S_CAPREAD	12	/* one read through its window */
#define S_OWNED		13	/* legacy: OS semaphore set, BIOS polled */
#define S_SMI		14	/* legacy: SMIs off, read back */
#define S_DWC		15	/* DWC_usb3 global registers read */
#define S_DWC_HOST	16	/* the core is a host */
#define S_DONE		0xFF

#define XHCI_MAX_REGS	0x80000UL	/* plausible register offsets */

static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/* The MA answers with UDI_DMGMT_UNBIND, which frees what there is.  Once
 * the bring-up has begun the controller may run by half: stop it first. */
static void
bind_fail(xhci_rdata_t *rd, udi_status_t st)
{
	rd->want_init = FALSE;
	rd->want_stop = rd->step == S_DONE;
	rd->step = S_DONE;		/* for ctrl_sched */
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

/* the next extended capability, or on to the DMA memory */
static void
walk_next(xhci_rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs32[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },	/* pages */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};
	static const udi_dma_constraints_attr_spec_t attrs64[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 64 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_64 |
		  UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	win_close(rd);
	if (rd->xecp != 0 && rd->xecp + 16 <= rd->reglen && rd->walk++ < 32) {
		rd->step = S_WALK;
		udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_0,
			    rd->xecp, 16, vm_list, NELEM(vm_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	}
	if (rd->legsup == 0)
		udi_debug_printf("xhci: no USB legacy support capability: no "
				 "BIOS hand-off\n");
	rd->init_i = 0;
	/* A board may have no memory below 4 GiB (sbsa-ref).  PCI cards keep
	   to 32 bits: some claim AC64 and get it wrong. */
	udi_dma_constraints_attr_set(bind_constraints, rd->bind_gcb,
		rd->constraints, rd->platform && (rd->hcc1 & HCC1_AC64) ?
		attrs64 : attrs32, NELEM(attrs32), 0);
}

/* the capability registers, through a small window first */
static void
caps_map(xhci_rdata_t *rd)
{
	rd->step = 0;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_0, 0,
		    XHCI_CAP_WINDOW, vm_list, NELEM(vm_list),
		    UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

/*
 * DWC_usb3.  The core is a host, a device or dual-role by synthesis
 * (GHWPARAMS0); firmware may have used a dual-role one as a device.  A
 * change of role takes a core soft reset, with the PHYs awake.  The reset
 * clears the bus and frame length settings, which are the board's: they
 * are put back.  Suspending the PHYs is an optimisation this driver does
 * without.  A PHY that is not there has no register.
 */
static void
dwc_host(xhci_rdata_t *rd)
{
	xhci_eng_t *e = &rd->eng;
	udi_ubit32_t id = s_val(e, rd->e_tmp[0]), hw0 = s_val(e, rd->e_tmp[1]);
	udi_ubit32_t hw3 = s_val(e, rd->e_tmp[2]), gctl = s_val(e, rd->e_tmp[3]);
	udi_ubit32_t bus0 = s_val(e, rd->e_tmp[4]), bus1 = s_val(e, rd->e_tmp[5]);
	udi_ubit32_t fladj = s_val(e, rd->e_tmp[6]);

	if ((id >> 16) != GSNPSID_USB3 || (GHW0_MODE(hw0) != GHW0_HOST &&
					   GHW0_MODE(hw0) != GHW0_DRD)) {
		udi_debug_printf("xhci: no DWC_usb3 that can be a host (ID "
				 "0x%08x, mode %d)\n", (unsigned)id,
				 (int)GHW0_MODE(hw0));
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("xhci: DWC_usb3 release %x.%03x\n",
			 (unsigned)(id >> 12) & 0xF, (unsigned)id & 0xFFF);
	gctl &= ~(GCTL_CORESOFTRESET | GCTL_SCALEDOWN);
	rd->step = S_DWC_HOST;
	s_begin(e);
	RMW(e, DWC_GUSB2PHYCFG, (udi_ubit32_t)~GUSB2_SUSPHY, 0);
	if (GHW3_SSPHY(hw3) != 0)
		RMW(e, DWC_GUSB3PIPECTL, (udi_ubit32_t)~GUSB3_SUSPHY, 0);
	if ((gctl & GCTL_PRTCAP) != GCTL_PRTCAP_HOST) {
		W32(e, DWC_GCTL, gctl | GCTL_CORESOFTRESET);
		WAIT(e, DWC_RESET_MS);
		W32(e, DWC_GCTL, gctl);
		W32(e, DWC_GSBUSCFG0, bus0);
		W32(e, DWC_GSBUSCFG1, bus1);
		W32(e, DWC_GFLADJ, fladj);
	}
	W32(e, DWC_GCTL, (gctl & ~GCTL_PRTCAP) | GCTL_PRTCAP_HOST);
	rd->e_tmp[0] = R32(e, DWC_GCTL);
	eng_run(e, rd->win, 0, bstep);
}

static void
bstep(xhci_rdata_t *rd, udi_status_t st)
{
	xhci_eng_t *e = &rd->eng;
	udi_ubit32_t v, w, need, off, cnt, i;
	udi_ubit8_t id, maj;

	if (st != UDI_OK && rd->step != S_OWNED) {
		udi_debug_printf("xhci: bind failed at step %d (%s)\n",
				 (int)rd->step, e->timed_out ? "timed out" :
				 "register access failed");
		win_close(rd);
		bind_fail(rd, st);
		return;
	}
	switch (rd->step) {
	case S_DWC:
		dwc_host(rd);
		return;
	case S_DWC_HOST:
		v = s_val(e, rd->e_tmp[0]);
		if ((v & (GCTL_PRTCAP | GCTL_CORESOFTRESET)) !=
		    GCTL_PRTCAP_HOST) {
			udi_debug_printf("xhci: the DWC_usb3 is no host (GCTL "
					 "0x%08x)\n", (unsigned)v);
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		win_close(rd);
		caps_map(rd);
		return;
	case S_CAPS:
		v = s_val(e, rd->e_tmp[0]);
		rd->caplen = (udi_ubit8_t)(v & 0xFF);
		rd->hciver = (udi_ubit16_t)(v >> 16);
		rd->hcs1 = s_val(e, rd->e_tmp[1]);
		rd->hcs2 = s_val(e, rd->e_tmp[2]);
		rd->hcc1 = s_val(e, rd->e_tmp[3]);
		rd->dboff = s_val(e, rd->e_tmp[4]) & ~3UL;
		rd->rtsoff = s_val(e, rd->e_tmp[5]) & ~0x1FUL;
		rd->maxslots = (udi_ubit8_t)HCS1_MAXSLOTS(rd->hcs1);
		rd->maxports = (udi_ubit8_t)HCS1_MAXPORTS(rd->hcs1);
		rd->nports = rd->maxports > XHCI_MAX_PORTS ? XHCI_MAX_PORTS :
			rd->maxports;
		rd->nslots = rd->maxslots > XHCI_MAX_SLOTS ? XHCI_MAX_SLOTS :
			rd->maxslots;
		rd->csz64 = (rd->hcc1 & HCC1_CSZ) != 0;
		rd->ppc = (rd->hcc1 & HCC1_PPC) != 0;
		rd->nsp = (udi_ubit16_t)HCS2_MAXSP(rd->hcs2);
		rd->xecp = HCC1_XECP(rd->hcc1) * 4UL;
		udi_debug_printf("xhci: xHCI %x.%02x, %d slots, %d ports, "
				 "%d interrupters, %d scratchpads\n",
				 (unsigned)(rd->hciver >> 8),
				 (unsigned)(rd->hciver & 0xFF),
				 (int)rd->maxslots, (int)rd->maxports,
				 (int)HCS1_MAXINTRS(rd->hcs1), (int)rd->nsp);
		udi_debug_printf("xhci: %s%s contexts, %s port power\n",
				 rd->hcc1 & HCC1_AC64 ? "64-bit, " : "",
				 rd->csz64 ? "64-byte" : "32-byte",
				 rd->ppc ? "switched" : "fixed");
		/* the registers we use: ports, interrupter 0, doorbells */
		need = rd->caplen + XHCI_PORTSC(rd->maxports + 1);
		if (rd->rtsoff + XHCI_IR0 + 0x20 > need)
			need = rd->rtsoff + XHCI_IR0 + 0x20;
		if (rd->dboff + 4UL * (rd->nslots + 1) > need)
			need = rd->dboff + 4UL * (rd->nslots + 1);
		rd->maplen = (need + 0xFFF) & ~0xFFFUL;
		if (rd->maplen > rd->reglen)
			rd->maplen = rd->reglen;
		/* (all ones: nothing there) */
		if (v == 0xFFFFFFFFUL || rd->caplen < 0x20 ||
		    rd->maxports == 0 || rd->maxslots == 0 ||
		    rd->dboff < rd->caplen || rd->dboff > XHCI_MAX_REGS ||
		    rd->rtsoff < rd->caplen || rd->rtsoff > XHCI_MAX_REGS ||
		    need > rd->reglen) {
			udi_debug_printf("xhci: implausible capability "
					 "registers\n");
			win_close(rd);
			bind_fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (rd->maxports > XHCI_MAX_PORTS)
			udi_debug_printf("xhci: only ports 1-%d are used\n",
					 XHCI_MAX_PORTS);
		if (rd->nsp > XHCI_MAX_SP) {
			udi_debug_printf("xhci: %d scratchpad pages wanted, "
					 "%d supported\n", (int)rd->nsp,
					 XHCI_MAX_SP);
			win_close(rd);
			bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		for (i = 1; i <= rd->nports; i++)
			rd->proto[i] = 2;	/* until a protocol cap says */
		win_close(rd);
		rd->init_i = 1;
		udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_0, 0,
			    rd->maplen, vm_list, NELEM(vm_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case S_CAPREAD:
		v = s_val(e, rd->e_tmp[0]);
		w = s_val(e, rd->e_tmp[2]);
		id = (udi_ubit8_t)(v & 0xFF);
		if (id == XEC_LEGACY && rd->legsup == 0) {
			rd->legsup = rd->xecp;
			udi_debug_printf("xhci: legacy support at 0x%x: "
					 "USBLEGSUP 0x%08x USBLEGCTLSTS 0x%08x\n",
					 (unsigned)rd->legsup, (unsigned)v,
					 (unsigned)s_val(e, rd->e_tmp[1]));
			rd->step = S_OWNED;
			rd->t_os = udi_time_current();
			s_begin(e);
			W8(e, 3, 1);		/* HC OS Owned (byte 3) */
			rd->e_tmp[0] = R32(e, 0);
			eng_run(e, rd->win, 0, bstep);
			return;
		}
		if (id == XEC_PROTOCOL) {
			maj = (udi_ubit8_t)(v >> 24);
			off = w & 0xFF;
			cnt = (w >> 8) & 0xFF;
			udi_debug_printf("xhci: USB %d.%d ports %d-%d\n",
					 (int)maj, (int)((v >> 16) & 0xFF),
					 (int)off, (int)(off + cnt - 1));
			for (i = off; i < off + cnt && i <= rd->nports; i++)
				if (i >= 1)
					rd->proto[i] = maj;
		}
		rd->xecp = ((v >> 8) & 0xFF) != 0 ?
			rd->xecp + ((v >> 8) & 0xFF) * 4 : 0;
		walk_next(rd);
		return;
	case S_OWNED:
		/* poll HC BIOS Owned every 10 ms, by the clock (§4.22.1) */
		if (st == UDI_OK && (s_val(e, rd->e_tmp[0]) & LEG_BIOS_OWNED)) {
			udi_time_t t = udi_time_since(rd->t_os);

			if (t.seconds * 1000UL + t.nanoseconds / 1000000UL <
			    XHCI_HANDOFF_MS) {
				s_begin(e);
				WAIT(e, XHCI_HANDOFF_POLL_MS);
				rd->e_tmp[0] = R32(e, 0);
				eng_run(e, rd->win, 0, bstep);
				return;
			}
			e->timed_out = TRUE;
		}
		if (e->timed_out || st != UDI_OK) {
#ifdef XHCI_HANDOFF_STRICT
			udi_debug_printf("xhci: the BIOS did not release the "
					 "controller in %d ms\n",
					 XHCI_HANDOFF_MS);
			win_close(rd);
			bind_fail(rd, UDI_STAT_TIMEOUT);
			return;
#else
			udi_debug_printf("xhci: the BIOS did not release the "
					 "controller in %d ms; taking it, "
					 "SMIs off\n", XHCI_HANDOFF_MS);
			rd->bios_kept = TRUE;
#endif
		}
		rd->step = S_SMI;
		s_begin(e);
		W32(e, 4, LEGCTL_CLEAR);	/* enables 0, status W1C */
		rd->e_tmp[0] = R32(e, 0);
		rd->e_tmp[1] = R32(e, 4);
		eng_run(e, rd->win, 0, bstep);
		return;
	case S_SMI:
		v = s_val(e, rd->e_tmp[0]);
		udi_debug_printf("xhci: %s: USBLEGSUP 0x%08x, USBLEGCTLSTS "
				 "0x%08x\n", (v & LEG_BIOS_OWNED) ?
				 "taken, BIOS still claims it" : "OS owned",
				 (unsigned)v, (unsigned)s_val(e, rd->e_tmp[1]));
		v = s_val(e, rd->e_tmp[0]);
		rd->xecp = ((v >> 8) & 0xFF) != 0 ?
			rd->xecp + ((v >> 8) & 0xFF) * 4 : 0;
		walk_next(rd);
		return;
	default:
		return;
	}
}

/* allocate the endpoint, transfer and slot tables, then bind to the bus */
static void
tables_alloc(udi_cb_t *gcb, void *mem)
{
	xhci_rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);
	unsigned i, d;

	if (mem != NULL) {
		if (rd->ep == NULL)
			rd->ep = mem;
		else if (rd->xf == NULL)
			rd->xf = mem;
		else
			rd->tb = mem;
	}
	if (rd->ep == NULL)
		udi_mem_alloc(tables_alloc, gcb, XHCI_NEP * sizeof (xhci_ep_t),
			      0);
	else if (rd->xf == NULL)
		udi_mem_alloc(tables_alloc, gcb,
			      XHCI_NXFER * sizeof (xhci_xfer_t), 0);
	else if (rd->tb == NULL)
		udi_mem_alloc(tables_alloc, gcb, sizeof (xhci_tables_t), 0);
	else {
		for (i = 0; i <= XHCI_MAX_SLOTS; i++)
			for (d = 0; d < 32; d++)
				rd->tb->slot[i].ep[d] = XHCI_NONE;
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
	}
}

static void
xhci_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->step = 0;		/* not S_DONE: no CTRL ops yet */
		tables_alloc(UDI_GCB(cb), NULL);
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);

static void
xhci_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		  udi_ubit8_t endianness, udi_status_t st)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, XHCI_CB_GCB,
		     UDI_NULL_CHANNEL);
}

/* four gcbs: the two engines, the tick, the job allocations */
static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	xhci_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:	rd->eng.gcb = new_cb; break;
	case 1:	rd->deng.gcb = new_cb; break;
	case 2:	rd->tick_gcb = new_cb; break;
	default:
		rd->job_gcb = new_cb;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, XHCI_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	xhci_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	xhci_rdata_t *rd = gcb->context;

	if (rd->eng.mem == NULL) {
		rd->eng.mem = mem;
		udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->deng.mem = mem;
	rd->init_i = 0;
	rd->reglen = XHCI_MAX_REGS;
	udi_instance_attr_get(bind_attr_got, gcb, "bus_type", 0, rd->attr,
			      sizeof (rd->attr));
}

/* PCI, or a platform node: how many registers, and is it a DWC_usb3? */
static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const char *const names[] = {
		"plat_reg0_size", "compatible", "compatible1", "compatible2",
		"compatible3", "compatible4", "compatible5", "compatible6",
		"compatible7"
	};
	xhci_rdata_t *rd = gcb->context;
	udi_boolean_t more = TRUE;

	switch (rd->init_i) {
	case 0:
		rd->platform = more = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "platform") == 0;
		break;
	case 1:
		if (type == UDI_ATTR_UBIT32 && len == 4 &&
		    UDI_ATTR32_GET(rd->attr) < rd->reglen)
			rd->reglen = UDI_ATTR32_GET(rd->attr) & ~3UL;
		break;
	default:
		more = type == UDI_ATTR_STRING;
		if (more && udi_strcmp((char *)rd->attr, "snps,dwc3") == 0) {
			rd->dwc3 = TRUE;
			more = FALSE;
		}
		break;
	}
	if (more && rd->init_i < NELEM(names)) {
		udi_instance_attr_get(bind_attr_got, gcb, names[rd->init_i++],
				      0, rd->attr, sizeof (rd->attr));
		return;
	}
	if (rd->reglen < (rd->dwc3 ? DWC_GLOBALS + DWC_LEN :
			  XHCI_CAP_WINDOW)) {
		udi_debug_printf("xhci: %d bytes of registers are too few\n",
				 (int)rd->reglen);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!rd->dwc3) {
		caps_map(rd);
		return;
	}
	rd->step = S_DWC;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, DWC_GLOBALS, DWC_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_eng_t *e = &rd->eng;

	if (rd->step == S_DWC) {
		rd->win = h;
		s_begin(e);
		rd->e_tmp[0] = R32(e, DWC_GSNPSID);
		rd->e_tmp[1] = R32(e, DWC_GHWPARAMS0);
		rd->e_tmp[2] = R32(e, DWC_GHWPARAMS3);
		rd->e_tmp[3] = R32(e, DWC_GCTL);
		rd->e_tmp[4] = R32(e, DWC_GSBUSCFG0);
		rd->e_tmp[5] = R32(e, DWC_GSBUSCFG1);
		rd->e_tmp[6] = R32(e, DWC_GFLADJ);
		eng_run(e, rd->win, 0, bstep);
		return;
	}
	if (rd->step == S_WALK) {
		/* one extended capability's first 16 bytes */
		rd->win = h;
		rd->step = S_CAPREAD;
		s_begin(e);
		rd->e_tmp[0] = R32(e, 0);
		rd->e_tmp[1] = R32(e, 4);
		rd->e_tmp[2] = R32(e, 8);
		rd->e_tmp[3] = R32(e, 12);
		eng_run(e, rd->win, 0, bstep);
		return;
	}
	switch (rd->init_i) {
	case 0:
		rd->win = h;
		rd->step = S_CAPS;
		s_begin(e);
		rd->e_tmp[0] = R32(e, XHCI_CAPLENGTH);
		rd->e_tmp[1] = R32(e, XHCI_HCSPARAMS1);
		rd->e_tmp[2] = R32(e, XHCI_HCSPARAMS2);
		rd->e_tmp[3] = R32(e, XHCI_HCCPARAMS1);
		rd->e_tmp[4] = R32(e, XHCI_DBOFF);
		rd->e_tmp[5] = R32(e, XHCI_RTSOFF);
		eng_run(e, rd->win, 0, bstep);
		return;
	case 1:
		rd->mmio = h;
		rd->init_i = 2;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, rd->maplen,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->isr = h;
		rd->walk = 0;
		walk_next(rd);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	xhci_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, XHCI_PAGE, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	xhci_rdata_t *rd = gcb->context;
	xhci_page_t *g = rd->init_i < XHCI_NPAGE ? &rd->pg[rd->init_i] :
		&rd->tb->sp[rd->init_i - XHCI_NPAGE];

	(void)gap; (void)must_swap;
	if (!page_got(g, h, mem, single, sg)) {
		udi_debug_printf("xhci: DMA page %d unusable\n",
				 (int)rd->init_i);
		if (mem != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_memset(mem, 0, XHCI_PAGE);
	if (++rd->init_i < XHCI_NPAGE + rd->nsp) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, XHCI_PAGE, 0);
		return;
	}
	/* reset and run (C_INIT), then attach_continue */
	rd->step = S_DONE;
	rd->init_for_bind = FALSE;
	rd->want_init = TRUE;
	ctrl_sched(rd);
}

static void
attach_continue(xhci_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, XHCI_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	xhci_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, XHCI_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	xhci_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
xhci_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the tick still finds every event: run polled */
		udi_debug_printf("xhci: no interrupt (%d), polling\n",
				 (int)st);
		bind_event_cb(rd->bind_gcb, NULL);
		return;
	}
	rd->intr_on = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, XHCI_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	xhci_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_intr_event_cb < XHCI_NUM_INTR_EVENT_CBS) {
			udi_cb_alloc(bind_event_cb, gcb, XHCI_CB_INTR_EVENT,
				     rd->intr_channel);
			return;
		}
	}
	t.seconds = XHCI_TICK_MS / 1000;
	t.nanoseconds = (XHCI_TICK_MS % 1000) * 1000000UL;
	rd->attached = TRUE;
	udi_timer_start_repeating(xhci_tick, rd->tick_gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

/* ---- shared management ------------------------------------------------- */

static void
xhci_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
xhci_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static void
xhci_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	xhci_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->dmgmt_cb;

	rd->dmgmt_cb = NULL;
	rd->bind_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	free_all(rd);
	udi_debug_printf("xhci: unbound\n");
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t xhci_mgmt_ops = {
	xhci_usage_ind,
	xhci_enumerate_req,
	xhci_devmgmt_req,
	xhci_final_cleanup_req
};
static udi_bus_device_ops_t xhci_bus_dev_ops = {
	xhci_bus_channel_event_ind,
	xhci_bus_bind_ack,
	xhci_bus_unbind_ack,
	xhci_intr_attach_ack,
	xhci_intr_detach_ack
};
static udi_intr_handler_ops_t xhci_intr_ops = {
	xhci_intr_channel_event_ind,
	xhci_intr_event_ind
};
static udi_usbhc_provider_ops_t xhci_hc_ops = {
	xhci_hc_channel_event_ind,
	xhci_hc_bind_req,
	xhci_hc_unbind_req,
	xhci_hc_port_req,
	xhci_hc_ep_req,
	xhci_hc_xfer_req,
	xhci_hc_event_res
};

static udi_ubit8_t xhci_flags_8[8] = { 0 };

static udi_primary_init_t xhci_primary_init = {
	&xhci_mgmt_ops,
	xhci_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (xhci_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t xhci_ops_init_list[] = {
	{ XHCI_OPS_DEV, XHCI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&xhci_bus_dev_ops, xhci_flags_8 },
	{ XHCI_OPS_HC, XHCI_META_HC, UDI_USBHC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&xhci_hc_ops, xhci_flags_8 },
	{ XHCI_OPS_IRQ, XHCI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&xhci_intr_ops, xhci_flags_8 },
	{ 0 }
};

static udi_cb_init_t xhci_cb_init_list[] = {
	{ XHCI_CB_BUS_BIND, XHCI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ XHCI_CB_INTR, XHCI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ XHCI_CB_INTR_EVENT, XHCI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ XHCI_CB_EVENT, XHCI_META_HC, UDI_USBHC_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t xhci_gcb_init_list[] = {
	{ XHCI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&xhci_primary_init,
	NULL,			/* secondary regions */
	xhci_ops_init_list,
	xhci_cb_init_list,
	xhci_gcb_init_list,
	NULL			/* cb_select_list */
};
