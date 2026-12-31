/*
 * tests/models/usb/xhci.c -- a register-level model of an xHCI 1.2
 * host controller with four root ports and emulated USB devices, for the
 * Linux host harness.  It is an independent test oracle for an xHCI
 * driver: the driver side talks to it only through BAR0 MMIO, DMA memory
 * it registers as arenas, and the INTx level.
 *
 * Written from public specifications only -- Intel "eXtensible Host
 * Controller Interface for Universal Serial Bus (xHCI)" rev 1.2 (ch. 4
 * operational model, ch. 5 registers, ch. 6 data structures, ch. 7
 * extended capabilities); USB 2.0 ch. 8, 9, 11; USB 3.2 ch. 9, 10; USB
 * Mass Storage Class Bulk-Only Transport 1.0; SCSI SPC/SBC basics; HID
 * 1.11 (boot keyboard).  No driver or emulator source was read.  Where
 * the specs leave freedom the model picks one behaviour and marks it
 * ASSUMED below.
 *
 * What is modelled:
 *   Cap.   CAPLENGTH 0x80, HCIVERSION 0x0110; HCSPARAMS1 MaxSlots 16,
 *          MaxIntrs 1, MaxPorts 4; HCSPARAMS2 IST 1, ERST Max 4 (16
 *          segments), Max Scratchpad Buffers (config), SPR 0; HCSPARAMS3
 *          U1 10 us / U2 2047 us; HCCPARAMS1 AC64 1, BNC 0, CSZ (config),
 *          PPC 1, NSS 1, MaxPSASize 0 (no streams), xECP 0x500 (legacy
 *          support) or 0x510 (no legacy); DBOFF 0x2000; RTSOFF 0x1000;
 *          HCCPARAMS2 0.
 *   Ext.   0x500 USB Legacy Support (if configured): USBLEGSUP (BIOS / OS
 *          Owned semaphores, byte-writable), USBLEGCTLSTS (SMI enables
 *          0/4/13/14/15, RO status 16/20, RW1C status 29/30/31; OS Owned
 *          0->1 sets bit 29).  0x510 Supported Protocol USB 3.0, ports
 *          1-2; 0x520 Supported Protocol USB 2.0, ports 3-4; both "USB ",
 *          PSIC 0 (default speed IDs), Protocol Slot Type 0.
 *   Oper.  USBCMD R/S, HCRST, INTE, HSEE, EWE (CSS/CRS accepted, no
 *          effect); USBSTS HCH, HSE, EINT, PCD, SRE (W1C), CNR; PAGESIZE 1
 *          (4 KiB); DNCTRL; CRCR (RCS, CS, CA, CRR; reads 0 but CRR);
 *          DCBAAP; CONFIG MaxSlotsEn; PORTSC / PORTPMSC / PORTLI /
 *          PORTHLPMC for 4 ports.
 *   Ports  PORTSC: CCS, PED (write 1 disables, USB 2 ports only), OCA 0,
 *          PR (RW1S), PLS with LWS (U0 / U3 only), PP (RWS), Port Speed,
 *          PIC, CSC PEC WRC OCC PRC PLC CEC (RW1C), wake enables, WPR
 *          (USB 3 ports).  A Port Status Change Event on the rising edge of
 *          the OR of the change bits (PSCEG, 4.19.2), PCD with it.  USB 2:
 *          a connect sets CCS / CSC with PLS Polling and PED 0; PR is held
 *          10 ticks, then PED 1, PLS U0, PRC.  USB 3: a connect trains the
 *          link (PLS Polling, 2 ticks), then CCS 1, PED 1, PLS U0, CSC by
 *          itself; PR (hot reset, 2 ticks) / WPR (warm reset, 3 ticks)
 *          end with PRC (and WRC for warm).
 *   Run.   MFINDEX (14 bits, +8 per tick while running; MFINDEX Wrap Event
 *          when EWE), interrupter 0: IMAN IP (W1C) / IE, IMOD (IMODI,
 *          IMODC counting down 4000 per tick), ERSTSZ, ERSTBA (each write
 *          (re)starts the event ring: segment 0, PCS 1), ERDP with EHB
 *          (W1C) and DESI (not used).
 *   Door.  DB0 (target 0: command ring), DB1..16 (target = DCI 1..31,
 *          stream ID 0).
 *   Cmd.   Command ring with cycle bit and Link TRBs (TC toggles the
 *          cycle); CS / CA stop it (Command Ring Stopped event, CRR 0).
 *          No Op, Enable Slot, Disable Slot, Address Device (BSR 0 and 1;
 *          BSR 1 then BSR 0), Configure Endpoint (add / drop, DC, A0),
 *          Evaluate Context (A0: Max Exit Latency, Interrupter Target;
 *          A1: ep0 MPS), Reset Endpoint (TSP), Stop Endpoint, Set TR
 *          Dequeue Pointer, Reset Device, Negotiate Bandwidth and Set LT
 *          (no-ops); Force Event, Get Port Bandwidth, Force Header, Get /
 *          Set Extended Property: TRB Error.  Completion codes Success,
 *          TRB Error, Parameter Error, Slot Not Enabled, Endpoint Not
 *          Enabled, Context State Error, No Slots Available, USB
 *          Transaction Error.  The output device context is written:
 *          slot state, USB device address, Context Entries, endpoint
 *          state, TR Dequeue Pointer and DCS; 32- or 64-byte contexts.
 *   Event  One or more ERST segments, cycle bit, Event Ring Full (a Host
 *          Controller Event with Event Ring Full Error in the last free
 *          TRB, later events dropped until ERDP moves), interrupt
 *          moderation, EHB.
 *   Xfer.  Per-endpoint transfer rings: Normal, Setup Stage (IDT, TRT),
 *          Data Stage (DIR), Status Stage (DIR), Link (TC, CH across a
 *          Link), Event Data (ED events with EDTLA), No Op; IOC, ISP, BEI,
 *          CH, IDT; TD Size is accepted and not checked.  Packets of the
 *          endpoint's MPS across TRB boundaries; a short packet ends the
 *          TD; a short control Data stage continues with the Status stage.
 *          Data toggles / sequence numbers per endpoint on both sides,
 *          compared on each data packet.  CErr per 4.10.2.7, STALL -> Stall
 *          Error and Halted, babble (device packet larger than the host's
 *          MPS or the TD's remaining space) -> Babble Detected and Halted.
 *          Isochronous transfers, streams, hubs (route string != 0), LPM,
 *          and secondary interrupters are not modelled.
 *   DMA    Bus addresses (64-bit, AC64) through registered arenas;
 *          anything outside is a Host System Error: HSE, R/S cleared, the
 *          HC halts.
 *   USB    Bulk-Only disk (SS on ports 1-2, HS / FS on 3-4) and HID boot
 *          keyboard (LS / FS / HS on 3-4), see the device section.
 *
 * Violations (itemised, xhci.h MODEL_XHCI_V_*; counted, never
 * fatal): register writes while CNR, while the BIOS owns the controller,
 * to the BIOS semaphore, not dword-wide or to read-only registers;
 * DCBAAP / CONFIG / ERSTSZ / ERSTBA while running; CRCR pointer while
 * CRR; HCRST while running; R/S without DCBAAP / MaxSlotsEn / event
 * ring; an invalid scratchpad array; a zero DCBAA entry; a bad ERST;
 * ERDP outside the event ring; event ring overflow; misaligned pointers
 * and contexts; TRB types invalid for their ring, invalid TRB fields,
 * buffers crossing 64 KiB; command slot / endpoint IDs out of range;
 * invalid input contexts, endpoint contexts not matching the device,
 * Context Entries too small; doorbells for disabled or halted endpoints,
 * invalid targets or while halted; PR during a reset; Address Device to
 * a device on a port that is not enabled; control stages out of order;
 * SET_ADDRESS on a transfer ring; toggle / sequence mismatches; non-zero
 * endpoints before SET_CONFIGURATION; BOT protocol errors; DMA outside
 * the arenas.
 *
 * ASSUMED (the spec leaves freedom or the model has to pick):
 *   - Power-on and HCRST: CNR (and HCRST) read 1 for 2 / 3 ticks.  HCRST
 *     resets the operational and runtime registers, the slots and the
 *     ports (PP 1, change bits 0); attached devices are seen again (USB 3
 *     links retrain, USB 2 devices show CCS / CSC and need a port reset).
 *     The legacy capability is not reset.  Arenas survive init.
 *   - PP is 1 after power-on / HCRST although PPC is 1; software may
 *     switch it off and on (a device then connects again).
 *   - R/S 1 clears HCH at once; R/S 0 sets HCH at the next tick (CRR then
 *     0).  At R/S 0->1 a Port Status Change Event is posted for each port
 *     with a change bit set (events are posted only while running).
 *   - Commands and transfers run in model_xhci_tick() only (up to 32
 *     commands per tick).  An endpoint (and the command ring) runs after
 *     its doorbell and idles when it finds its ring empty, until the next
 *     doorbell.  A TD is executed only when all its TRBs are owned by the
 *     xHC (up to 64 TRBs); per tick an endpoint moves up to 96 (SS), 104
 *     (HS), 19 (FS) or 2 (LS) packets; an interrupt endpoint one packet
 *     per service interval (2^Interval microframes, at least one tick).
 *   - A USB 2 device shows Port Speed FS (LS for a LS device) until its
 *     port reset completed; HS after that for a HS device.
 *   - IP is set only while IE is 1 (events posted with IE 0 interrupt when
 *     IE is set); IP sets EHB and EINT and reloads IMODC from IMODI.
 *     ERDP written with EHB 1 clears EHB; if it then differs from the
 *     enqueue pointer another interrupt is pending.  BEI suppresses the
 *     interrupt of a transfer event.  HSEE does not raise INTx.
 *   - Event ring full: when the TRB after the enqueue pointer is the one
 *     ERDP names, the Event Ring Full Error event goes into the enqueue
 *     TRB and further events are lost until the low dword of ERDP is
 *     written again.  ERDP is checked against all segments (DESI
 *     ignored); after a write of the low dword of ERDP (EHB lives there)
 *     an interrupt is pending again iff ERDP differs from the enqueue
 *     pointer.
 *   - Short packet (4.10.1.1): an event for the TRB that took the short
 *     packet if it has ISP or IOC (Short Packet, residue of that TRB);
 *     then the rest of the TD is skipped, except Event Data TRBs with IOC
 *     (Short Packet, ED 1, EDTLA) and, if no event was posted yet, the
 *     first later TRB with IOC (Short Packet, its full length as residue).
 *   - Stop Endpoint on a Running endpoint with a TD started: Stopped (with
 *     the residue of the current TRB) if bytes of the TD moved, else
 *     Stopped - Length Invalid (length 0); no Transfer Event when no TD was
 *     started.  A stopped TD resumes where it stopped unless Set TR Dequeue
 *     Pointer moved the dequeue pointer.
 *   - Halted endpoint: TR Dequeue Pointer = the TRB that failed; the
 *     TD's progress is dropped (a doorbell after Reset Endpoint restarts at
 *     that TRB).  A TRB type invalid for the ring is a TRB Error event and
 *     Halts the endpoint.
 *   - Toggle / sequence mismatch (counted): the device resynchronises to
 *     the host's value and takes / gives the data (no data loss modelled).
 *   - CErr: each transaction with no handshake uses one tick; with CErr 0
 *     retries are unlimited.  A device that is gone (no device, port not
 *     connected / enabled / in reset / not in U0) fails the TD at once with
 *     USB Transaction Error and Halts the endpoint, whatever CErr says.  A
 *     device at another address does not answer (CErr counts).
 *   - Address Device: the model picks USB address 0x20 + slot ID.  It is
 *     USB Transaction Error (nothing written) if BSR 0 and the device is
 *     not there, its port not enabled, or the device not in the Default
 *     state.  A missing DCBAA entry, A0/A1 missing, a bad root port, a
 *     route string != 0, ep0 not a control endpoint or MPS 0: Parameter
 *     Error.  Slot / endpoint IDs out of range: TRB Error.
 *   - Configure Endpoint: MPS 0 or EP Type 0 in an added context is
 *     Parameter Error (nothing changed); an EP Type / MPS / Max Burst that
 *     does not match the device's descriptor is accepted (Success) but
 *     counted; endpoints above Context Entries still work (counted).
 *     Evaluate Context ignores add flags other than A0 / A1.
 *   - Reset / Stop / Set TR Dequeue on a Disabled endpoint: Endpoint Not
 *     Enabled Error.  Reset Endpoint TSP 0 resets the host's toggle /
 *     sequence number; TSP 1 keeps it.  Reset Device: Default state,
 *     address 0, endpoints 2..31 disabled, Context Entries 1.
 *   - Scratchpad: checked without DMA faults (a bad entry is a violation,
 *     not HSE).  Marker: "UXSCRPAD" + page index + tick in the first and
 *     last 16 bytes of each page, every tick while running.
 *   - Legacy: SMI enables 0 and 13 set by the BIOS at power-on (legacy
 *     1/2); on release the BIOS clears HC BIOS Owned and its SMI enables.
 *     Writes by the OS to HC BIOS Owned are ignored (counted).
 *   - The OS may give up on the BIOS 1 s (model time) after setting HC OS
 *     Owned; operational writes after that are not counted as bios-owns.
 *   - 64-bit registers are written as two dwords; ERSTBA restarts the
 *     event ring on either half; CRCR takes the pointer half by half.
 *   - SET_ADDRESS on a transfer ring is counted and acknowledged, but the
 *     device keeps its address.
 *
 * Devices (USB 2.0 ch. 9, USB 3.2 ch. 9):
 *   - Standard requests: GET_DESCRIPTOR (device, configuration, string 0-3,
 *     device qualifier for the USB 2 disk, BOS for SS), SET_CONFIGURATION
 *     (0/1; resets endpoint halts and toggles), GET_CONFIGURATION,
 *     GET_STATUS, CLEAR_FEATURE / SET_FEATURE (ENDPOINT_HALT; device and
 *     interface features accepted), GET_INTERFACE / SET_INTERFACE (alt 0),
 *     SET_SEL, SET_ISOCH_DELAY (SS); anything else STALLs (protocol stall,
 *     cleared by the next SETUP).  bMaxPacketSize0 9 (SS), 64 (HS / FS), 8
 *     (LS).  SET_ADDRESS only through Address Device (BSR 0).
 *   - BOT disk (class 08/06/50): GET_MAX_LUN (0), Bulk-Only Mass Storage
 *     Reset; CBW checks (31 bytes, signature, LUN 0, CB length 1..16:
 *     else both bulk endpoints STALL); the 13 cases simplified: device
 *     sends less -> short packet (or STALL if the data ended on a packet
 *     boundary), residue; host expects less -> phase error 2; direction
 *     mismatch -> STALL of the host's data pipe and phase error.  SCSI
 *     INQUIRY, TEST UNIT READY (the first one after attach reports UNIT
 *     ATTENTION 06/29/00), REQUEST SENSE, READ CAPACITY(10), READ(10),
 *     WRITE(10), MODE SENSE(6), PREVENT ALLOW MEDIUM REMOVAL, SYNCHRONIZE
 *     CACHE(10); anything else CHECK CONDITION ILLEGAL REQUEST 05/20/00;
 *     LBA out of range 05/21/00.  A command that fails with data expected
 *     STALLs the data pipe.
 *   - Keyboard (03/01/01): HID descriptor, report descriptor (GET_DESCRIPTOR
 *     0x22 to the interface), SET/GET_PROTOCOL, SET/GET_IDLE (stored, the
 *     idle rate is not used: reports only when queued), SET_REPORT (LED
 *     byte), GET_REPORT (the last report).  Interrupt IN 0x81, 8 bytes,
 *     bInterval 10 (LS / FS) or 7 (HS).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "xhci.h"

/* ---- layout and register bits ------------------------------------------ */

#define CAPLENGTH	0x80u
#define HCIVERSION	0x0110u
#define MAXSLOTS	16
#define NPORT		MODEL_XHCI_NPORTS
#define ERST_MAX_LOG	4
#define ERST_MAX	(1 << ERST_MAX_LOG)

#define OP		CAPLENGTH
#define O_USBCMD	0x00u
#define O_USBSTS	0x04u
#define O_PAGESIZE	0x08u
#define O_DNCTRL	0x14u
#define O_CRCR		0x18u
#define O_DCBAAP	0x30u
#define O_CONFIG	0x38u
#define O_PORTS		0x400u
#define XECP_LEG	0x500u
#define XECP_P3		0x510u
#define XECP_P2		0x520u
#define XECP_END	0x530u
#define RT		0x1000u
#define DB		0x2000u

#define CMD_RS		0x0001u
#define CMD_HCRST	0x0002u
#define CMD_INTE	0x0004u
#define CMD_HSEE	0x0008u
#define CMD_LHCRST	0x0080u
#define CMD_CSS		0x0100u
#define CMD_CRS		0x0200u
#define CMD_EWE		0x0400u
#define CMD_EU3S	0x0800u
#define CMD_RW		(CMD_RS | CMD_INTE | CMD_HSEE | CMD_EWE | CMD_EU3S)

#define STS_HCH		0x0001u
#define STS_HSE		0x0004u
#define STS_EINT	0x0008u
#define STS_PCD		0x0010u
#define STS_SRE		0x0400u
#define STS_CNR		0x0800u
#define STS_W1C		(STS_HSE | STS_EINT | STS_PCD | STS_SRE)

#define CRCR_RCS	0x1u
#define CRCR_CS		0x2u
#define CRCR_CA		0x4u
#define CRCR_CRR	0x8u

#define PS_CCS		(1u << 0)
#define PS_PED		(1u << 1)
#define PS_OCA		(1u << 3)
#define PS_PR		(1u << 4)
#define PS_PLS_SH	5
#define PS_PLS		(0xFu << PS_PLS_SH)
#define PS_PP		(1u << 9)
#define PS_SPD_SH	10
#define PS_SPD		(0xFu << PS_SPD_SH)
#define PS_PIC		(3u << 14)
#define PS_LWS		(1u << 16)
#define PS_CSC		(1u << 17)
#define PS_PEC		(1u << 18)
#define PS_WRC		(1u << 19)
#define PS_OCC		(1u << 20)
#define PS_PRC		(1u << 21)
#define PS_PLC		(1u << 22)
#define PS_CEC		(1u << 23)
#define PS_CAS		(1u << 24)
#define PS_WCE		(1u << 25)
#define PS_WDE		(1u << 26)
#define PS_WOE		(1u << 27)
#define PS_DR		(1u << 30)
#define PS_WPR		(1u << 31)
#define PS_CHG		(PS_CSC | PS_PEC | PS_WRC | PS_OCC | PS_PRC | PS_PLC | \
			 PS_CEC)
#define PS_WAKE		(PS_WCE | PS_WDE | PS_WOE)

#define PLS_U0		0
#define PLS_U3		3
#define PLS_DISABLED	4
#define PLS_RXDETECT	5
#define PLS_POLLING	7
#define PLS_HOTRESET	9
#define PLS_RESUME	15

#define IMAN_IP		0x1u
#define IMAN_IE		0x2u
#define ERDP_EHB	0x8u

#define LEG_BIOS	(1u << 16)
#define LEG_OS		(1u << 24)
#define LCS_SMI_EN	0x0000E011u	/* enables 0, 4, 13, 14, 15 */
#define LCS_W1C		0xE0000000u	/* status 29, 30, 31 */

/* TRB */
#define TRB_C		(1u << 0)
#define TRB_TC		(1u << 1)	/* Link */
#define TRB_ENT		(1u << 1)
#define TRB_ISP		(1u << 2)
#define TRB_NS		(1u << 3)
#define TRB_CH		(1u << 4)
#define TRB_IOC		(1u << 5)
#define TRB_IDT		(1u << 6)
#define TRB_BEI		(1u << 9)
#define TRB_DIR		(1u << 16)
#define TRB_TYPE(d3)	(((d3) >> 10) & 0x3F)

enum {
	T_NORMAL = 1, T_SETUP, T_DATA, T_STATUS, T_ISOCH, T_LINK, T_EVDATA,
	T_NOOP,
	T_ENABLE_SLOT, T_DISABLE_SLOT, T_ADDRESS_DEV, T_CONFIG_EP, T_EVAL_CTX,
	T_RESET_EP, T_STOP_EP, T_SET_DEQ, T_RESET_DEV, T_FORCE_EVENT,
	T_NEG_BW, T_SET_LT, T_GET_PORT_BW, T_FORCE_HDR, T_NOOP_CMD,
	T_GET_EXT, T_SET_EXT,
	E_TRANSFER = 32, E_CMD_COMPL, E_PORT_STATUS, E_BW_REQ, E_DOORBELL,
	E_HC, E_DEV_NOTIF, E_MFINDEX_WRAP
};

enum {
	CC_SUCCESS = 1, CC_DATA_BUF, CC_BABBLE, CC_TRANSACTION, CC_TRB,
	CC_STALL, CC_RESOURCE, CC_BANDWIDTH, CC_NO_SLOTS, CC_STREAM_TYPE,
	CC_SLOT_NOT_EN, CC_EP_NOT_EN, CC_SHORT, CC_UNDERRUN, CC_OVERRUN,
	CC_VF_FULL, CC_PARAMETER, CC_BW_OVERRUN, CC_CTX_STATE, CC_NO_PING,
	CC_EVENT_FULL, CC_INCOMPAT, CC_MISSED, CC_CMD_STOPPED, CC_CMD_ABORTED,
	CC_STOPPED, CC_STOPPED_LEN, CC_STOPPED_SHORT, CC_MEL_LARGE
};

/* endpoint context states / types */
enum { EPS_DISABLED, EPS_RUNNING, EPS_HALTED, EPS_STOPPED, EPS_ERROR };
enum { EPT_NONE, EPT_ISO_OUT, EPT_BULK_OUT, EPT_INT_OUT, EPT_CTRL,
       EPT_ISO_IN, EPT_BULK_IN, EPT_INT_IN };
/* slot states (slot context) */
enum { SS_ENABLED, SS_DEFAULT, SS_ADDRESSED, SS_CONFIGURED };

#define TD_MAX		64

/* transaction results (xHC <-> device) */
enum { X_ACK = 0, X_NAK = -1, X_STALL = -2, X_NORESP = -3, X_GONE = -4 };

/* ---- state ------------------------------------------------------------ */

struct ttrb {
	uint64_t	a;	/* bus address */
	int		c;	/* cycle state at that TRB */
	uint32_t	d[4];
};

struct ep {
	int		state, type, mps, cerr_cfg, cerr, interval, ival_left;
	int		maxburst;
	uint64_t	deq;
	int		dcs, kick;
	unsigned	seq;		/* host toggle / sequence number */
	/* the TD in progress */
	int		in_td, ntd, idx, zlp_done;
	struct ttrb	td[TD_MAX];
	uint64_t	next_deq;
	int		next_dcs;
	uint32_t	off, td_done, edtla;
	int		resume_valid;
	uint32_t	resume_off;
	/* control endpoint: 0 expect SETUP, 1 Data or Status, 2 Status */
	int		ctl, ctl_in;
	uint32_t	ctl_len;
};

struct slot {
	int		enabled, state, port, addr, ce;
	uint64_t	outctx;
	struct ep	ep[32];
};

struct port {
	uint32_t	sc;		/* PORTSC, all fields */
	uint32_t	pmsc, hlpmc;
	int		train;		/* USB 3 link training ticks left */
	int		rst;		/* reset ticks left */
	int		warm;
};

enum { K_NONE, K_MSC, K_KBD };
enum { D_POWERED, D_DEFAULT, D_ADDRESS, D_CONFIGURED };
enum { B_CBW, B_DIN, B_DOUT, B_CSW };

struct dep {
	int		halted;
	unsigned	seq;
	int		stall_armed, stall_after, xerr;
	unsigned long	halts_cleared;
};

struct dev {
	int		kind, speed, state, addr, config, mps0, mps;
	struct dep	dep[32];	/* by DCI; ep0 is 1 */
	/* control pipe */
	uint8_t		setup[8];
	int		ctl_stall, ctl_out_ok;
	uint8_t		cbuf[256];
	uint32_t	clen, cpos, olen;
	/* BOT disk */
	uint8_t		*image;
	uint32_t	blocks;
	int		phase, din, status, need_stall, ua;
	uint32_t	tag, hlen, dlen, moved;
	uint8_t		*src;
	uint8_t		resp[64];
	uint64_t	lba;		/* WRITE(10) target, bytes */
	uint8_t		sk, asc, ascq;
	unsigned long	ua_reported;
	/* keyboard */
	uint8_t		q[32][8];
	int		qh, qn;
	uint8_t		last[8];
	int		protocol, idle, leds;
};

static int	cfg_csz64, cfg_nscratch, cfg_legacy;

static uint32_t	usbcmd, usbsts = STS_HCH, dnctrl, config_reg;
static uint64_t	dcbaap;
static int	cnr_ticks, halt_pending;
static unsigned long model_ms;
static uint32_t	mfindex;

static uint64_t	cmd_deq;
static int	cmd_ccs, crr, cmd_kick;

static uint32_t	iman, imod, erstsz;
static uint64_t	erstba, erdp;
static uint32_t	imodc;
static int	ev_pending, ehb;
static struct { uint64_t base; uint32_t size; } seg[ERST_MAX];
static int	nseg, ev_ok, enq_seg, pcs, ev_full;
static uint32_t	enq_idx;

static uint32_t	legsup, legctl;
static long	os_req_ms = -1;

static int	scratch_ok = 1, nscratch_pg;
static uint64_t	scratch_pg[64];

static struct port ports[NPORT];
static struct dev devs[NPORT];
static struct slot slots[MAXSLOTS + 1];

#define MAX_ARENA	64
static struct { uintptr_t va; uint32_t bus; size_t size; } arenas[MAX_ARENA];
static int	narenas;

static unsigned long viol[MODEL_XHCI_V_N], n_viol, n_logs, n_host_err;
static unsigned long n_cmds, n_events, n_ev_lost, n_xfer_ev, n_packets;

static const char *const vname[MODEL_XHCI_V_N] = {
	"cnr-access", "bios-owns", "bios-semaphore", "mmio",
	"write-running", "crcr-running", "hcrst-running", "run-unready",
	"scratchpad", "dcbaa", "erst", "erdp-range", "event-ring-full",
	"align", "trb-type", "trb-field", "boundary-64k", "cmd-range",
	"input-ctx", "ep-config", "ctx-entries", "db-disabled", "db-halted",
	"db-target", "port-reset", "port-state", "ctrl-seq", "set-address",
	"toggle", "dev-state", "bot", "dma"
};

/* ---- helpers ------------------------------------------------------------ */

static uint32_t
get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	       (uint32_t)p[3] << 24;
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

static uint32_t
get32be(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 |
	       (uint32_t)p[2] << 8 | p[3];
}

static void
put32be(uint8_t *p, uint32_t v)
{
	p[0] = (v >> 24) & 0xff;
	p[1] = (v >> 16) & 0xff;
	p[2] = (v >> 8) & 0xff;
	p[3] = v & 0xff;
}

static uint32_t
umin(uint32_t a, uint32_t b)
{
	return a < b ? a : b;
}

static void
violation(int k)
{
	viol[k]++;
	n_viol++;
	if (n_logs++ < 64)
		fprintf(stderr, "[xhci-model] VIOLATION: %s\n", vname[k]);
}

static int
running(void)
{
	return !(usbsts & STS_HCH);
}

static uint32_t
csz(void)
{
	return cfg_csz64 ? 64 : 32;
}

static int
port_usb3(int i)		/* i = 0-based */
{
	return i < 2;
}

/* ---- DMA ------------------------------------------------------------------ */

void
model_xhci_add_arena(uintptr_t va, uint32_t bus, size_t size)
{
	int i;

	if (narenas == MAX_ARENA)
		return;
	for (i = narenas; i > 0 && arenas[i - 1].bus > bus; i--)
		arenas[i] = arenas[i - 1];
	arenas[i].va = va;
	arenas[i].bus = bus;
	arenas[i].size = size;
	narenas++;
}

void
model_xhci_del_arena(uintptr_t va)
{
	int i;

	for (i = 0; i < narenas; i++)
		if (arenas[i].va == va) {
			narenas--;
			memmove(&arenas[i], &arenas[i + 1],
				sizeof arenas[0] * (size_t)(narenas - i));
			return;
		}
}

/* bus -> host pointer without side effects; NULL if outside every arena */
static uint8_t *
xlate(uint64_t a, uint32_t len)
{
	int lo = 0, hi = narenas - 1, mid, i = -1;

	if (a >> 32)
		return NULL;
	while (lo <= hi) {
		mid = (lo + hi) / 2;
		if (arenas[mid].bus <= a) {
			i = mid;
			lo = mid + 1;
		} else
			hi = mid - 1;
	}
	if (i < 0 || a + len > (uint64_t)arenas[i].bus + arenas[i].size)
		return NULL;
	return (uint8_t *)(arenas[i].va + (uintptr_t)(a - arenas[i].bus));
}

/* Host System Error (5.4.2): HSE, R/S cleared, the HC halts */
static void
host_error(uint64_t a)
{
	n_host_err++;
	violation(MODEL_XHCI_V_DMA);
	if (n_logs++ < 64)
		fprintf(stderr, "[xhci-model] host system error: DMA to "
			"0x%llx outside every arena\n", (unsigned long long)a);
	usbsts |= STS_HSE | STS_HCH;
	usbcmd &= ~CMD_RS;
	halt_pending = 0;
	crr = 0;
}

/* a controller DMA; NULL = master abort (the HC is halted now) */
static uint8_t *
dma(uint64_t a, uint32_t len)
{
	uint8_t *p;

	if (!running())
		return NULL;
	p = xlate(a, len);
	if (!p)
		host_error(a);
	return p;
}

static int
rd_trb(uint64_t a, uint32_t t[4])
{
	uint8_t *p = dma(a, 16);
	int i;

	if (!p)
		return -1;
	for (i = 0; i < 4; i++)
		t[i] = get32(p + 4 * i);
	return 0;
}

static int
rd64(uint64_t a, uint64_t *v)
{
	uint8_t *p = dma(a, 8);

	if (!p)
		return -1;
	*v = get32(p) | (uint64_t)get32(p + 4) << 32;
	return 0;
}

/* ---- the event ring and interrupter 0 ------------------------------------- */

static void
irq_update(void)
{
	if (!(iman & IMAN_IE))
		return;
	if (ev_pending && !ehb && imodc == 0) {
		iman |= IMAN_IP;
		ehb = 1;
		usbsts |= STS_EINT;
		ev_pending = 0;
		imodc = imod & 0xFFFF;
	}
}

static uint64_t
enq_addr(void)
{
	return seg[enq_seg].base + (uint64_t)enq_idx * 16;
}

static void
enq_advance(void)
{
	if (++enq_idx >= seg[enq_seg].size) {
		enq_idx = 0;
		if (++enq_seg >= nseg) {
			enq_seg = 0;
			pcs ^= 1;
		}
	}
}

static uint64_t
enq_next_addr(void)
{
	int s = enq_seg;
	uint32_t i = enq_idx + 1;

	if (i >= seg[s].size) {
		i = 0;
		if (++s >= nseg)
			s = 0;
	}
	return seg[s].base + (uint64_t)i * 16;
}

static void
ev_write(const uint32_t ev[4])
{
	uint8_t *p = dma(enq_addr(), 16);

	if (!p)
		return;
	put32(p, ev[0]);
	put32(p + 4, ev[1]);
	put32(p + 8, ev[2]);
	put32(p + 12, (ev[3] & ~TRB_C) | (uint32_t)pcs);
	enq_advance();
}

/* post an event on interrupter 0; intr 0 = BEI */
static void
ev_post(uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3, int intr)
{
	uint32_t ev[4];

	if (!ev_ok || !running() || ev_full) {
		n_ev_lost++;
		return;
	}
	if (enq_next_addr() == (erdp & ~0xFull)) {
		/* 4.9.4: the last free TRB gets Event Ring Full Error */
		ev[0] = 0;
		ev[1] = 0;
		ev[2] = (uint32_t)CC_EVENT_FULL << 24;
		ev[3] = (uint32_t)E_HC << 10;
		ev_write(ev);
		ev_full = 1;
		n_ev_lost++;
		n_events++;
		violation(MODEL_XHCI_V_EVENT_FULL);
		ev_pending = 1;
		irq_update();
		return;
	}
	ev[0] = d0;
	ev[1] = d1;
	ev[2] = d2;
	ev[3] = d3;
	ev_write(ev);
	n_events++;
	if (intr)
		ev_pending = 1;
	irq_update();
}

static void
ev_cmd(uint64_t trb, int cc, int slot, uint32_t param)
{
	ev_post((uint32_t)trb, (uint32_t)(trb >> 32),
		(param & 0xFFFFFF) | (uint32_t)cc << 24,
		(uint32_t)E_CMD_COMPL << 10 | (uint32_t)slot << 24, 1);
}

static void
ev_xfer(int slot, int dci, uint64_t ptr, uint32_t len, int cc, int ed,
	int intr)
{
	n_xfer_ev++;
	ev_post((uint32_t)ptr, (uint32_t)(ptr >> 32),
		(len & 0xFFFFFF) | (uint32_t)cc << 24,
		(ed ? 4u : 0u) | (uint32_t)E_TRANSFER << 10 |
		(uint32_t)dci << 16 | (uint32_t)slot << 24, intr);
}

static void
ev_port(int i)
{
	ev_post((uint32_t)(i + 1) << 24, 0, (uint32_t)CC_SUCCESS << 24,
		(uint32_t)E_PORT_STATUS << 10, 1);
}

/* (re)start the event ring from ERSTBA / ERSTSZ (5.5.2.3.2) */
static void
erst_load(void)
{
	uint32_t n = erstsz & 0xFFFF, i;
	uint8_t *p;

	ev_ok = 0;
	ev_full = 0;
	nseg = 0;
	if (n == 0 || n > ERST_MAX) {
		violation(MODEL_XHCI_V_ERST);
		if (n == 0)
			return;
		n = ERST_MAX;
	}
	if (erstba & 0x3F)
		violation(MODEL_XHCI_V_ERST);
	p = xlate(erstba & ~0x3Full, 16 * n);
	if (!p) {
		/* the HC reads the table now: a master abort if running */
		if (running())
			host_error(erstba);
		else {
			n_host_err++;
			violation(MODEL_XHCI_V_DMA);
			usbsts |= STS_HSE;
		}
		return;
	}
	for (i = 0; i < n; i++) {
		uint64_t b = get32(p + 16 * i) |
			     (uint64_t)get32(p + 16 * i + 4) << 32;
		uint32_t sz = get32(p + 16 * i + 8) & 0xFFFF;

		if (b & 0x3F)
			violation(MODEL_XHCI_V_ERST);
		if (sz < 16 || sz > 4096) {
			violation(MODEL_XHCI_V_ERST);
			if (sz == 0)
				return;
		}
		seg[i].base = b & ~0x3Full;
		seg[i].size = sz;
	}
	nseg = (int)n;
	enq_seg = 0;
	enq_idx = 0;
	pcs = 1;
	ev_ok = 1;
}

static int
erdp_in_ring(uint64_t a)
{
	int i;

	for (i = 0; i < nseg; i++)
		if (a >= seg[i].base && a < seg[i].base + 16ull * seg[i].size)
			return 1;
	return 0;
}

/* ---- devices: descriptors --------------------------------------------- */

static const uint8_t kbd_report_desc[63] = {
	0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29,
	0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
	0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05,
	0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03,
	0x91, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05,
	0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0
};

static int
dev_ss(const struct dev *d)
{
	return d->speed == MODEL_XHCI_SPEED_SS;
}

/* the endpoint type the device has at a DCI (EPT_NONE if none) */
static int
dev_ep_type(const struct dev *d, int dci)
{
	if (d->kind == K_MSC && dci == 3)
		return EPT_BULK_IN;
	if (d->kind == K_MSC && dci == 4)
		return EPT_BULK_OUT;
	if (d->kind == K_KBD && dci == 3)
		return EPT_INT_IN;
	return EPT_NONE;
}

static int
dev_ep_mps(const struct dev *d, int dci)
{
	if (dci == 1)
		return d->mps0;
	return d->kind == K_KBD ? 8 : d->mps;
}

static uint32_t
str_desc(uint8_t *b, const char *s)
{
	uint32_t n = 2;

	while (*s && n < 254) {
		b[n++] = (uint8_t)*s++;
		b[n++] = 0;
	}
	b[0] = (uint8_t)n;
	b[1] = 3;
	return n;
}

/* GET_DESCRIPTOR to the device: length, or -1 (STALL) */
static int
dev_descriptor(struct dev *d, int type, int idx, uint8_t *b)
{
	uint32_t n = 0;
	uint16_t bcd = dev_ss(d) ? 0x0320 : 0x0200;

	switch (type) {
	case 1:
		b[0] = 18; b[1] = 1; b[2] = bcd & 0xff; b[3] = bcd >> 8;
		b[4] = 0; b[5] = 0; b[6] = 0;
		b[7] = dev_ss(d) ? 9 : (uint8_t)d->mps0;
		b[8] = 0x09; b[9] = 0x12;
		b[10] = d->kind == K_MSC ? 0x01 : 0x02; b[11] = 0x7A;
		b[12] = 0x00; b[13] = 0x01;
		b[14] = 1; b[15] = 2; b[16] = d->kind == K_MSC ? 3 : 0;
		b[17] = 1;
		return 18;
	case 2:
		if (idx != 0)
			return -1;
		b[0] = 9; b[1] = 2; b[4] = 1; b[5] = 1; b[6] = 0;
		b[7] = d->kind == K_KBD ? 0xA0 : 0x80; b[8] = 50;
		n = 9;
		if (d->kind == K_MSC) {
			static const uint8_t ifd[9] = {
				9, 4, 0, 0, 2, 8, 6, 0x50, 0 };
			int e;

			memcpy(b + n, ifd, 9);
			n += 9;
			for (e = 0; e < 2; e++) {
				b[n++] = 7; b[n++] = 5;
				b[n++] = e == 0 ? 0x81 : 0x02;
				b[n++] = 2;
				b[n++] = d->mps & 0xff;
				b[n++] = (uint8_t)(d->mps >> 8);
				b[n++] = 0;
				if (dev_ss(d)) {
					b[n++] = 6; b[n++] = 0x30;
					b[n++] = 0; b[n++] = 0;
					b[n++] = 0; b[n++] = 0;
				}
			}
		} else {
			static const uint8_t ifd[18] = {
				9, 4, 0, 0, 1, 3, 1, 1, 0,
				9, 0x21, 0x11, 0x01, 0, 1, 0x22,
				sizeof kbd_report_desc, 0 };

			memcpy(b + n, ifd, 18);
			n += 18;
			b[n++] = 7; b[n++] = 5; b[n++] = 0x81; b[n++] = 3;
			b[n++] = 8; b[n++] = 0;
			b[n++] = d->speed == MODEL_XHCI_SPEED_HS ? 7 : 10;
		}
		b[2] = n & 0xff;
		b[3] = (uint8_t)(n >> 8);
		return (int)n;
	case 3:
		if (idx == 0) {
			b[0] = 4; b[1] = 3; b[2] = 0x09; b[3] = 0x04;
			return 4;
		}
		if (idx == 1)
			return (int)str_desc(b, "UDI-X");
		if (idx == 2)
			return (int)str_desc(b, d->kind == K_MSC ?
					     "xHCI model disk" :
					     "xHCI model keyboard");
		if (idx == 3 && d->kind == K_MSC)
			return (int)str_desc(b, "000000000001");
		return -1;
	case 6:		/* device qualifier: the USB 2 disk only */
		if (d->kind != K_MSC || dev_ss(d))
			return -1;
		b[0] = 10; b[1] = 6; b[2] = 0x00; b[3] = 0x02;
		b[4] = 0; b[5] = 0; b[6] = 0; b[7] = 64; b[8] = 1; b[9] = 0;
		return 10;
	case 15:	/* BOS: SS devices */
		if (!dev_ss(d))
			return -1;
		{
			static const uint8_t bos[22] = {
				5, 15, 22, 0, 2,
				7, 16, 2, 0x02, 0, 0, 0,
				10, 16, 3, 0, 0x0E, 0x00, 1, 0x0A, 0xFF, 0x07
			};
			memcpy(b, bos, sizeof bos);
			return sizeof bos;
		}
	default:
		return -1;
	}
}

/* ---- devices: reset, state ---------------------------------------------- */

static void
bot_reset(struct dev *d)
{
	d->phase = B_CBW;
	d->need_stall = 0;
}

/* bus reset (USB 2 port reset, USB 3 hot / warm reset, link training) */
static void
dev_bus_reset(struct dev *d)
{
	int i;

	if (d->kind == K_NONE)
		return;
	d->state = D_DEFAULT;
	d->addr = 0;
	d->config = 0;
	d->ctl_stall = 0;
	d->clen = d->cpos = d->olen = 0;
	for (i = 0; i < 32; i++) {
		d->dep[i].halted = 0;
		d->dep[i].seq = 0;
	}
	if (d->kind == K_MSC)
		bot_reset(d);
	d->protocol = 1;		/* report protocol after reset */
}

static void
dev_reset_eps(struct dev *d)
{
	int i;

	for (i = 2; i < 32; i++) {
		d->dep[i].halted = 0;
		d->dep[i].seq = 0;
	}
}

/* ---- devices: BOT / SCSI ------------------------------------------------ */

static void
sense(struct dev *d, int sk, int asc, int ascq)
{
	d->sk = (uint8_t)sk;
	d->asc = (uint8_t)asc;
	d->ascq = (uint8_t)ascq;
}

/* a CBW arrived (31 bytes already checked) */
static void
bot_cbw(struct dev *d, const uint8_t *c)
{
	const uint8_t *cdb = c + 15;
	uint32_t want = 0, lba, nb;
	int dir_in = 1, ok = 1;

	d->tag = get32(c + 4);
	d->hlen = get32(c + 8);
	d->din = (c[12] & 0x80) != 0;
	d->moved = 0;
	d->status = 0;
	d->need_stall = 0;
	d->src = d->resp;
	memset(d->resp, 0, sizeof d->resp);

	switch (cdb[0]) {
	case 0x00:		/* TEST UNIT READY */
		dir_in = -1;
		if (d->ua) {
			d->ua = 0;
			d->ua_reported++;
			sense(d, 6, 0x29, 0);
			ok = 0;
		}
		break;
	case 0x12:		/* INQUIRY */
		d->resp[0] = 0;
		d->resp[1] = 0;
		d->resp[2] = 5;
		d->resp[3] = 2;
		d->resp[4] = 31;
		memcpy(d->resp + 8, "UDI-X   ", 8);
		memcpy(d->resp + 16, "XHCI MODEL DISK ", 16);
		memcpy(d->resp + 32, "1.00", 4);
		want = umin(36, (uint32_t)cdb[3] << 8 | cdb[4]);
		break;
	case 0x03:		/* REQUEST SENSE */
		d->resp[0] = 0x70;
		d->resp[2] = d->sk;
		d->resp[7] = 10;
		d->resp[12] = d->asc;
		d->resp[13] = d->ascq;
		want = umin(18, cdb[4]);
		sense(d, 0, 0, 0);
		break;
	case 0x25:		/* READ CAPACITY(10) */
		put32be(d->resp, d->blocks - 1);
		put32be(d->resp + 4, 512);
		want = 8;
		break;
	case 0x1A:		/* MODE SENSE(6) */
		d->resp[0] = 3;
		want = umin(4, cdb[4]);
		break;
	case 0x1E:		/* PREVENT ALLOW MEDIUM REMOVAL */
	case 0x35:		/* SYNCHRONIZE CACHE(10) */
		dir_in = -1;
		break;
	case 0x28:		/* READ(10) */
	case 0x2A:		/* WRITE(10) */
		lba = get32be(cdb + 2);
		nb = (uint32_t)cdb[7] << 8 | cdb[8];
		dir_in = cdb[0] == 0x28 ? 1 : 0;
		if ((uint64_t)lba + nb > d->blocks) {
			sense(d, 5, 0x21, 0);
			ok = 0;
			break;
		}
		want = nb * 512;
		d->src = d->image + (size_t)lba * 512;
		break;
	default:
		sense(d, 5, 0x20, 0);
		ok = 0;
		break;
	}
	if (cdb[0] != 0x00 && cdb[0] != 0x12 && cdb[0] != 0x03)
		d->ua = 0;	/* ASSUMED: only TEST UNIT READY reports it */
	if (!ok) {
		d->status = 1;
		want = 0;
	} else if (cdb[0] != 0x03)
		sense(d, 0, 0, 0);
	if (want == 0)
		dir_in = -1;
	/* the 13 cases, simplified */
	if (d->hlen == 0) {
		d->dlen = 0;
		if (want)
			d->status = 2;
		d->phase = B_CSW;
		return;
	}
	if (dir_in >= 0 && dir_in != d->din) {
		want = 0;
		d->status = 2;
	}
	if (want > d->hlen) {
		want = d->hlen;
		d->status = 2;
	}
	d->dlen = want;
	d->phase = d->din ? B_DIN : B_DOUT;
}

static void
bot_csw(struct dev *d, uint8_t *b)
{
	put32(b, 0x53425355);
	put32(b + 4, d->tag);
	put32(b + 8, d->hlen - d->moved);
	b[12] = (uint8_t)d->status;
}

/* bulk IN: bytes, X_NAK or X_STALL */
static int
bot_in(struct dev *d, uint8_t *buf, uint32_t max)
{
	struct dep *de = &d->dep[3];
	uint32_t n;

	switch (d->phase) {
	case B_DIN:
		if (d->moved >= d->dlen) {
			/* the device has no more: STALL, then the CSW */
			de->halted = 1;
			d->phase = B_CSW;
			return X_STALL;
		}
		n = umin(max, d->dlen - d->moved);
		memcpy(buf, d->src + d->moved, n);
		d->moved += n;
		if (d->moved == d->dlen &&
		    (d->dlen == d->hlen || n < max))
			d->phase = B_CSW;
		return (int)n;
	case B_CSW:
		bot_csw(d, buf);
		d->phase = B_CBW;
		return 13;
	case B_DOUT:
		violation(MODEL_XHCI_V_BOT);
		return X_NAK;
	default:
		return X_NAK;
	}
}

/* bulk OUT: X_ACK, X_STALL */
static int
bot_out(struct dev *d, const uint8_t *buf, uint32_t n)
{
	struct dep *de = &d->dep[4];
	uint32_t k;

	switch (d->phase) {
	case B_CBW:
		if (n != 31 || get32(buf) != 0x43425355 || (buf[13] & 0x0F) ||
		    buf[14] == 0 || buf[14] > 16) {
			/* BOT 6.6.1: STALL both bulk pipes */
			violation(MODEL_XHCI_V_BOT);
			de->halted = 1;
			d->dep[3].halted = 1;
			return X_STALL;
		}
		bot_cbw(d, buf);
		return X_ACK;
	case B_DOUT:
		if (d->moved >= d->dlen) {
			de->halted = 1;
			d->phase = B_CSW;
			return X_STALL;
		}
		k = umin(n, d->dlen - d->moved);
		memcpy(d->src + d->moved, buf, k);
		d->moved += k;
		if (d->moved == d->dlen && d->dlen == d->hlen)
			d->phase = B_CSW;
		return X_ACK;
	default:
		violation(MODEL_XHCI_V_BOT);
		de->halted = 1;
		return X_STALL;
	}
}

/* a forced STALL hit the BOT data stage */
static void
bot_forced_stall(struct dev *d, int dci)
{
	if ((d->phase == B_DIN && dci == 3) ||
	    (d->phase == B_DOUT && dci == 4)) {
		d->status = 1;
		sense(d, 0x0B, 0, 0);
		d->phase = B_CSW;
	}
}

/* ---- devices: the control pipe ------------------------------------------- */

/* IN request: response length into d->cbuf, or -1 to STALL */
static int
dev_req_in(struct dev *d, const uint8_t *s)
{
	int bm = s[0], req = s[1];
	int wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	uint8_t *b = d->cbuf;
	int dci;

	memset(b, 0, sizeof d->cbuf);
	switch (bm << 8 | req) {
	case 0x8006:
		return dev_descriptor(d, wv >> 8, wv & 0xff, b);
	case 0x8106:		/* interface: HID class descriptors */
		if (d->kind != K_KBD || wi != 0)
			return -1;
		if ((wv >> 8) == 0x22) {
			memcpy(b, kbd_report_desc, sizeof kbd_report_desc);
			return sizeof kbd_report_desc;
		}
		if ((wv >> 8) == 0x21) {
			static const uint8_t hd[9] = { 9, 0x21, 0x11, 0x01, 0,
				1, 0x22, sizeof kbd_report_desc, 0 };
			memcpy(b, hd, 9);
			return 9;
		}
		return -1;
	case 0x8000:		/* GET_STATUS device */
		return 2;
	case 0x8100:		/* GET_STATUS interface */
		return d->state == D_CONFIGURED && wi == 0 ? 2 : -1;
	case 0x8200:		/* GET_STATUS endpoint */
		dci = (wi & 0xF) * 2 + ((wi & 0x80) ? 1 : 0);
		if ((wi & 0xF) == 0)
			return 2;
		if (d->state != D_CONFIGURED || dev_ep_type(d, dci) == EPT_NONE)
			return -1;
		b[0] = (uint8_t)d->dep[dci].halted;
		return 2;
	case 0x8008:		/* GET_CONFIGURATION */
		b[0] = (uint8_t)d->config;
		return 1;
	case 0x810A:		/* GET_INTERFACE */
		return d->state == D_CONFIGURED && wi == 0 ? 1 : -1;
	case 0xA1FE:		/* GET_MAX_LUN */
		if (d->kind != K_MSC || d->state != D_CONFIGURED)
			return -1;
		b[0] = 0;
		return 1;
	case 0xA101:		/* GET_REPORT */
		if (d->kind != K_KBD || d->state != D_CONFIGURED)
			return -1;
		memcpy(b, d->last, 8);
		return 8;
	case 0xA102:		/* GET_IDLE */
		if (d->kind != K_KBD || d->state != D_CONFIGURED)
			return -1;
		b[0] = (uint8_t)d->idle;
		return 1;
	case 0xA103:		/* GET_PROTOCOL */
		if (d->kind != K_KBD || d->state != D_CONFIGURED)
			return -1;
		b[0] = (uint8_t)d->protocol;
		return 1;
	default:
		return -1;
	}
}

/* OUT request at its status stage: 0, or -1 to STALL */
static int
dev_req_out(struct dev *d, const uint8_t *s, int check_only)
{
	int bm = s[0], req = s[1];
	int wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	int dci = (wi & 0xF) * 2 + ((wi & 0x80) ? 1 : 0);

	switch (bm << 8 | req) {
	case 0x0005:		/* SET_ADDRESS (counted by the xHC side) */
		return 0;
	case 0x0009:		/* SET_CONFIGURATION */
		if (d->state < D_ADDRESS || wv > 1)
			return -1;
		if (!check_only) {
			d->config = wv;
			d->state = wv ? D_CONFIGURED : D_ADDRESS;
			dev_reset_eps(d);
		}
		return 0;
	case 0x0001:		/* CLEAR_FEATURE device */
	case 0x0003:		/* SET_FEATURE device */
	case 0x0101:		/* CLEAR_FEATURE interface */
	case 0x0103:		/* SET_FEATURE interface */
		return 0;
	case 0x0201:		/* CLEAR_FEATURE endpoint */
	case 0x0203:		/* SET_FEATURE endpoint */
		if (wv != 0)
			return -1;
		if ((wi & 0xF) == 0)
			return 0;
		if (d->state != D_CONFIGURED || dev_ep_type(d, dci) == EPT_NONE)
			return -1;
		if (check_only)
			return 0;
		if (req == 1) {
			d->dep[dci].halted = 0;
			d->dep[dci].seq = 0;
			d->dep[dci].halts_cleared++;
		} else
			d->dep[dci].halted = 1;
		return 0;
	case 0x010B:		/* SET_INTERFACE */
		if (d->state != D_CONFIGURED || wi != 0 || wv != 0)
			return -1;
		if (!check_only)
			dev_reset_eps(d);
		return 0;
	case 0x0030:		/* SET_SEL */
	case 0x0031:		/* SET_ISOCH_DELAY */
		return dev_ss(d) ? 0 : -1;
	case 0x2109:		/* SET_REPORT */
		if (d->kind != K_KBD || d->state != D_CONFIGURED)
			return -1;
		if (!check_only && d->olen >= 1)
			d->leds = d->cbuf[0];
		return 0;
	case 0x210A:		/* SET_IDLE */
		if (d->kind != K_KBD || d->state != D_CONFIGURED)
			return -1;
		if (!check_only)
			d->idle = wv >> 8;
		return 0;
	case 0x210B:		/* SET_PROTOCOL */
		if (d->kind != K_KBD || d->state != D_CONFIGURED || wv > 1)
			return -1;
		if (!check_only)
			d->protocol = wv;
		return 0;
	case 0x21FF:		/* Bulk-Only Mass Storage Reset */
		if (d->kind != K_MSC || d->state != D_CONFIGURED)
			return -1;
		if (!check_only)
			bot_reset(d);
		return 0;
	default:
		return -1;
	}
}

static void
dev_setup(struct dev *d, const uint8_t *s)
{
	int r;
	uint32_t wl = (uint32_t)s[6] | (uint32_t)s[7] << 8;

	memcpy(d->setup, s, 8);
	d->ctl_stall = 0;
	d->clen = d->cpos = d->olen = 0;
	if (s[0] & 0x80) {
		r = dev_req_in(d, s);
		if (r < 0)
			d->ctl_stall = 1;
		else
			d->clen = umin((uint32_t)r, wl);
	} else if (dev_req_out(d, s, 1) < 0)
		d->ctl_stall = 1;
}

static int
dev_ctl_in(struct dev *d, uint8_t *buf, uint32_t max)
{
	uint32_t n;

	if (d->ctl_stall || !(d->setup[0] & 0x80))
		return X_STALL;
	(void)max;	/* the device sends its own packet size */
	n = umin((uint32_t)d->mps0, d->clen - d->cpos);
	memcpy(buf, d->cbuf + d->cpos, n);
	d->cpos += n;
	return (int)n;
}

static int
dev_ctl_out(struct dev *d, const uint8_t *buf, uint32_t n)
{
	uint32_t k;

	if (d->ctl_stall || (d->setup[0] & 0x80))
		return X_STALL;
	k = umin(n, (uint32_t)sizeof d->cbuf - d->olen);
	memcpy(d->cbuf + d->olen, buf, k);
	d->olen += k;
	return X_ACK;
}

static int
dev_ctl_status(struct dev *d)
{
	if (d->ctl_stall)
		return X_STALL;
	if (!(d->setup[0] & 0x80) && dev_req_out(d, d->setup, 0) < 0) {
		d->ctl_stall = 1;
		return X_STALL;
	}
	return X_ACK;
}

/* ---- devices: data endpoints ------------------------------------------- */

static int
dev_in(struct dev *d, int dci, uint8_t *buf, uint32_t max)
{
	(void)max;	/* the device sends its own packet size */
	if (d->kind == K_MSC)
		return bot_in(d, buf, (uint32_t)d->mps);
	if (d->kind == K_KBD) {
		if (!d->qn)
			return X_NAK;
		memcpy(buf, d->q[d->qh], 8);
		memcpy(d->last, d->q[d->qh], 8);
		d->qh = (d->qh + 1) % 32;
		d->qn--;
		return 8;
	}
	(void)dci;
	return X_NORESP;
}

static int
dev_out(struct dev *d, int dci, const uint8_t *buf, uint32_t n)
{
	if (d->kind == K_MSC && dci == 4)
		return bot_out(d, buf, n);
	return X_NORESP;
}

/* ---- the xHC side of a transaction --------------------------------------- */

/* can the slot's device be talked to at all? */
static int
xreach(struct slot *s, struct dev **dp)
{
	struct port *p;
	struct dev *d;

	if (s->port < 1 || s->port > NPORT)
		return X_GONE;
	p = &ports[s->port - 1];
	d = &devs[s->port - 1];
	*dp = d;
	if (d->kind == K_NONE || !(p->sc & PS_CCS) || !(p->sc & PS_PED) ||
	    (p->sc & PS_PR) || ((p->sc & PS_PLS) >> PS_PLS_SH) != PLS_U0)
		return X_GONE;
	if (d->state < D_DEFAULT || d->addr != s->addr)
		return X_NORESP;
	return X_ACK;
}

/* toggle / sequence number of a data packet the device took or gave */
static void
seq_check(struct slot *s, int dci, struct dev *d)
{
	struct ep *e = &s->ep[dci];
	struct dep *de = &d->dep[dci];
	unsigned mod = dev_ss(d) ? 32 : 2;

	if (e->seq % mod != de->seq % mod) {
		violation(MODEL_XHCI_V_TOGGLE);
		de->seq = e->seq;
	}
	e->seq++;
	de->seq++;
}

/* common front of a data endpoint transaction */
static int
xfront(struct slot *s, int dci, struct dev **dp)
{
	struct dev *d;
	struct dep *de;
	int r = xreach(s, &d);

	if (r)
		return r;
	*dp = d;
	de = &d->dep[dci];
	if (de->xerr > 0) {
		de->xerr--;
		return X_NORESP;
	}
	if (dci == 1)
		return X_ACK;
	if (d->state != D_CONFIGURED) {
		violation(MODEL_XHCI_V_DEV_STATE);
		return X_NORESP;
	}
	if (dev_ep_type(d, dci) == EPT_NONE)
		return X_NORESP;
	if (de->halted)
		return X_STALL;
	if (de->stall_armed && de->stall_after <= 0) {
		de->stall_armed = 0;
		de->halted = 1;
		if (d->kind == K_MSC)
			bot_forced_stall(d, dci);
		return X_STALL;
	}
	return X_ACK;
}

static int
xin(struct slot *s, int dci, uint8_t *buf, uint32_t max)
{
	struct dev *d = NULL;
	int r = xfront(s, dci, &d);

	if (r)
		return r;
	n_packets++;
	if (dci == 1)
		return dev_ctl_in(d, buf, max);
	r = dev_in(d, dci, buf, max);
	if (r >= 0) {
		seq_check(s, dci, d);
		if (d->dep[dci].stall_armed)
			d->dep[dci].stall_after--;
	}
	return r;
}

static int
xout(struct slot *s, int dci, const uint8_t *buf, uint32_t n)
{
	struct dev *d = NULL;
	int r = xfront(s, dci, &d);

	if (r)
		return r;
	n_packets++;
	if (dci == 1)
		return dev_ctl_out(d, buf, n);
	r = dev_out(d, dci, buf, n);
	if (r == X_ACK) {
		seq_check(s, dci, d);
		if (d->dep[dci].stall_armed)
			d->dep[dci].stall_after--;
	}
	return r;
}

static int
xsetup(struct slot *s, const uint8_t *setup)
{
	struct dev *d = NULL;
	int r = xreach(s, &d);

	if (r)
		return r;
	if (d->dep[1].xerr > 0) {
		d->dep[1].xerr--;
		return X_NORESP;
	}
	n_packets++;
	dev_setup(d, setup);
	return X_ACK;
}

static int
xstatus(struct slot *s)
{
	struct dev *d = NULL;
	int r = xreach(s, &d);

	if (r)
		return r;
	if (d->dep[1].xerr > 0) {
		d->dep[1].xerr--;
		return X_NORESP;
	}
	n_packets++;
	return dev_ctl_status(d);
}

/* ---- output device context ------------------------------------------------ */

static uint8_t *
octx(struct slot *s, int i)
{
	if (!s->outctx)
		return NULL;
	return dma(s->outctx + (uint64_t)i * csz(), csz());
}

static void
ctx_ep_sync(struct slot *s, int dci)
{
	struct ep *e = &s->ep[dci];
	uint8_t *p = octx(s, dci);

	if (!p)
		return;
	put32(p, (get32(p) & ~7u) | (uint32_t)e->state);
	if (e->state != EPS_DISABLED) {
		put32(p + 8, ((uint32_t)e->deq & ~0xFu) | (uint32_t)e->dcs |
		      (get32(p + 8) & 0xEu));
		put32(p + 12, (uint32_t)(e->deq >> 32));
	}
}

static void
ctx_slot_sync(struct slot *s)
{
	uint8_t *p = octx(s, 0);

	if (!p)
		return;
	put32(p, (get32(p) & 0x07FFFFFFu) | (uint32_t)s->ce << 27);
	put32(p + 12, (uint32_t)s->addr | (uint32_t)s->state << 27);
}

/* ---- transfer rings -------------------------------------------------------- */

static uint32_t
dlen(const struct ttrb *t)
{
	int ty = TRB_TYPE(t->d[3]);

	return ty == T_NORMAL || ty == T_DATA ? t->d[2] & 0x1FFFF : 0;
}

static void
ep_halt(struct slot *s, int dci, int j)
{
	struct ep *e = &s->ep[dci];

	if (j >= e->ntd)
		j = e->ntd - 1;
	if (j >= 0) {
		e->deq = e->td[j].a;
		e->dcs = e->td[j].c;
	}
	e->state = EPS_HALTED;
	e->in_td = 0;
	e->kick = 0;
	e->ctl = 0;
	e->resume_valid = 0;
	ctx_ep_sync(s, dci);
}

static void
td_end(struct ep *e)
{
	e->in_td = 0;
	e->deq = e->next_deq;
	e->dcs = e->next_dcs;
}

static int
sid_of(struct slot *s)
{
	return (int)(s - slots);
}

/* TRB j of the TD is complete: its IOC / Event Data event */
static void
trb_done(struct slot *s, int dci, int j, int cc, uint32_t residue)
{
	struct ep *e = &s->ep[dci];
	struct ttrb *t = &e->td[j];

	if (TRB_TYPE(t->d[3]) == T_EVDATA) {
		if (t->d[3] & TRB_IOC)
			ev_xfer(sid_of(s), dci,
				t->d[0] | (uint64_t)t->d[1] << 32, e->edtla,
				cc, 1, !(t->d[3] & TRB_BEI));
		e->edtla = 0;
	} else if (t->d[3] & TRB_IOC)
		ev_xfer(sid_of(s), dci, t->a, residue, cc, 0,
			!(t->d[3] & TRB_BEI));
}

/* pass the TRBs that are complete */
static void
td_pass(struct slot *s, int dci)
{
	struct ep *e = &s->ep[dci];

	while (e->idx < e->ntd && e->off >= dlen(&e->td[e->idx])) {
		trb_done(s, dci, e->idx, CC_SUCCESS, 0);
		e->idx++;
		e->off = 0;
	}
}

/* move n bytes through the TD from the cursor (data != NULL: store) */
static void
td_put(struct slot *s, int dci, const uint8_t *data, uint32_t n)
{
	struct ep *e = &s->ep[dci];

	while (n > 0 && running()) {
		struct ttrb *t;
		uint32_t k;

		td_pass(s, dci);
		if (e->idx >= e->ntd)
			break;
		t = &e->td[e->idx];
		k = umin(dlen(t) - e->off, n);
		if (data && !(t->d[3] & TRB_IDT)) {
			uint8_t *p = dma((t->d[0] | (uint64_t)t->d[1] << 32) +
					 e->off, k);
			if (!p)
				return;
			memcpy(p, data, k);
		}
		if (data)
			data += k;
		e->off += k;
		e->td_done += k;
		e->edtla += k;
		n -= k;
	}
	td_pass(s, dci);
}

/* gather n bytes from the cursor without moving it; -1 on a DMA fault */
static int
td_get(struct slot *s, int dci, uint8_t *buf, uint32_t n)
{
	struct ep *e = &s->ep[dci];
	int j = e->idx;
	uint32_t off = e->off;

	while (n > 0 && j < e->ntd) {
		struct ttrb *t = &e->td[j];
		uint32_t k = umin(dlen(t) - off, n);

		if (k) {
			if (t->d[3] & TRB_IDT) {
				uint8_t imm[8];
				put32(imm, t->d[0]);
				put32(imm + 4, t->d[1]);
				memcpy(buf, imm + umin(off, 8),
				       umin(k, 8 - umin(off, 8)));
			} else {
				uint8_t *p = dma((t->d[0] |
					(uint64_t)t->d[1] << 32) + off, k);
				if (!p)
					return -1;
				memcpy(buf, p, k);
			}
			buf += k;
			n -= k;
		}
		off = 0;
		j++;
	}
	return 0;
}

/* the TD ended with a short packet at the cursor (4.10.1.1) */
static void
td_short(struct slot *s, int dci)
{
	struct ep *e = &s->ep[dci];
	int j, fired = 0;
	struct ttrb *t;

	if (e->idx >= e->ntd) {
		td_end(e);
		return;
	}
	t = &e->td[e->idx];
	if (t->d[3] & (TRB_ISP | TRB_IOC)) {
		ev_xfer(sid_of(s), dci, t->a, dlen(t) - e->off, CC_SHORT, 0,
			!(t->d[3] & TRB_BEI));
		fired = 1;
	}
	for (j = e->idx + 1; j < e->ntd; j++) {
		t = &e->td[j];
		if (TRB_TYPE(t->d[3]) == T_EVDATA) {
			if (t->d[3] & TRB_IOC) {
				trb_done(s, dci, j, CC_SHORT, 0);
				fired = 1;
			}
			e->edtla = 0;
		} else if ((t->d[3] & TRB_IOC) && !fired) {
			ev_xfer(sid_of(s), dci, t->a, dlen(t), CC_SHORT, 0,
				!(t->d[3] & TRB_BEI));
			fired = 1;
		}
	}
	td_end(e);
}

/* a failed transaction; 1 = wait (next tick), 2 = halted */
static int
td_err(struct slot *s, int dci, int r)
{
	struct ep *e = &s->ep[dci];
	struct ttrb *t;
	int j = e->idx < e->ntd ? e->idx : e->ntd - 1;
	int cc;

	if (r == X_NAK)
		return 1;
	if (r == X_NORESP) {
		if (e->cerr_cfg == 0)
			return 1;
		if (--e->cerr > 0)
			return 1;
	}
	cc = r == X_STALL ? CC_STALL : r == -100 ? CC_BABBLE :
	     CC_TRANSACTION;
	t = &e->td[j];
	ev_xfer(sid_of(s), dci, t->a,
		j == e->idx ? dlen(t) - e->off : 0, cc, 0, 1);
	ep_halt(s, dci, j);
	e->cerr = e->cerr_cfg;
	return 2;
}

/* data stage / Normal TD; 0 done, 1 wait, 2 halted */
static int
td_data(struct slot *s, int dci, int in, int *budget)
{
	struct ep *e = &s->ep[dci];
	uint32_t mps = e->mps > 0 && e->mps <= 1024 ? (uint32_t)e->mps : 1024;
	uint32_t total = 0, rem;
	uint8_t pkt[1024];
	int j, r;

	for (j = 0; j < e->ntd; j++)
		total += dlen(&e->td[j]);
	for (;;) {
		if (!running())
			return 1;
		rem = total - e->td_done;
		if (rem == 0 && (total > 0 || e->zlp_done)) {
			td_pass(s, dci);
			td_end(e);
			return 0;
		}
		if (*budget <= 0)
			return 1;
		if (in) {
			r = xin(s, dci, pkt, mps);
			if (r < 0)
				return td_err(s, dci, r);
			(*budget)--;
			if ((uint32_t)r > mps || (uint32_t)r > rem)
				return td_err(s, dci, -100);
			e->cerr = e->cerr_cfg;
			if (total == 0)
				e->zlp_done = 1;
			td_put(s, dci, pkt, (uint32_t)r);
			if (!running())
				return 1;
			if ((uint32_t)r < mps && e->td_done < total) {
				td_short(s, dci);
				return 0;
			}
		} else {
			uint32_t n = umin(mps, rem);

			if (td_get(s, dci, pkt, n))
				return 1;
			r = xout(s, dci, pkt, n);
			if (r < 0)
				return td_err(s, dci, r);
			(*budget)--;
			e->cerr = e->cerr_cfg;
			if (total == 0)
				e->zlp_done = 1;
			td_put(s, dci, NULL, n);
		}
	}
}

static int
trb_valid(const struct ep *e, int ty, int first, int first_ty)
{
	if (e->type == EPT_CTRL) {
		if (first)
			return ty == T_SETUP || ty == T_DATA ||
			       ty == T_STATUS || ty == T_NOOP ||
			       ty == T_EVDATA;
		if (ty == T_EVDATA)
			return 1;
		return ty == T_NORMAL && first_ty == T_DATA;
	}
	return ty == T_NORMAL || ty == T_EVDATA || ty == T_NOOP;
}

/* collect the TD at the dequeue pointer: 1 ready, 0 ring empty, 2 not all
   TRBs there yet, -1 error (event posted / HC halted) */
static int
td_gather(struct slot *s, int dci)
{
	struct ep *e = &s->ep[dci];
	uint64_t a = e->deq;
	int c = e->dcs, links = 0, j;
	uint32_t t[4];

	e->ntd = 0;
	for (;;) {
		int ty;

		if (rd_trb(a, t))
			return -1;
		if ((int)(t[3] & TRB_C) != c)
			return e->ntd ? 2 : 0;
		ty = TRB_TYPE(t[3]);
		if (ty == T_LINK) {
			uint64_t to = t[0] | (uint64_t)t[1] << 32;

			if (++links > 4)
				return 0;	/* a ring of Links: idle */
			if (to & 0xF) {
				violation(MODEL_XHCI_V_ALIGN);
				to &= ~0xFull;
			}
			if (e->ntd && !(t[3] & TRB_CH))
				violation(MODEL_XHCI_V_TRB_FIELD);
			if (t[3] & TRB_TC)
				c ^= 1;
			if (!e->ntd) {		/* nothing of a TD yet */
				e->deq = to;
				e->dcs = c;
				e->resume_valid = 0;
			}
			a = to;
			continue;
		}
		if (!trb_valid(e, ty, e->ntd == 0,
			       e->ntd ? (int)TRB_TYPE(e->td[0].d[3]) : 0) ||
		    e->ntd == TD_MAX) {
			if (e->ntd < TD_MAX)
				violation(MODEL_XHCI_V_TRB_TYPE);
			ev_xfer(sid_of(s), dci, a, 0, CC_TRB, 0, 1);
			e->td[0].a = a;
			e->td[0].c = c;
			e->ntd = 1;
			ep_halt(s, dci, 0);
			return -1;
		}
		e->td[e->ntd].a = a;
		e->td[e->ntd].c = c;
		memcpy(e->td[e->ntd].d, t, sizeof t);
		e->ntd++;
		a += 16;
		if (!(t[3] & TRB_CH))
			break;
	}
	e->next_deq = a;
	e->next_dcs = c;
	e->in_td = 1;
	e->idx = 0;
	e->off = 0;
	e->td_done = 0;
	e->edtla = 0;
	e->zlp_done = 0;
	if (e->resume_valid && e->td[0].a == e->deq) {
		e->off = umin(e->resume_off, dlen(&e->td[0]));
		e->td_done = e->off;
	}
	e->resume_valid = 0;

	/* field checks */
	for (j = 0; j < e->ntd; j++) {
		uint32_t *d = e->td[j].d;
		int ty = TRB_TYPE(d[3]);
		uint64_t buf = d[0] | (uint64_t)d[1] << 32;
		uint32_t len = d[2] & 0x1FFFF;
		int in = e->type == EPT_CTRL ? (d[3] & TRB_DIR) != 0 :
			 e->type >= EPT_ISO_IN;

		if (d[2] >> 22)
			violation(MODEL_XHCI_V_TRB_FIELD);	/* interrupter */
		if (ty == T_NORMAL || ty == T_DATA) {
			if (e->type == EPT_CTRL && ty == T_NORMAL)
				in = (e->td[0].d[3] & TRB_DIR) != 0;
			if (d[3] & TRB_IDT) {
				if (in || len > 8)
					violation(MODEL_XHCI_V_TRB_FIELD);
			} else if (len && (buf & 0xFFFF) + len > 0x10000)
				violation(MODEL_XHCI_V_BOUNDARY);
		}
		if (ty == T_SETUP && (!(d[3] & TRB_IDT) || len != 8))
			violation(MODEL_XHCI_V_TRB_FIELD);
		if (ty == T_STATUS && len != 0)
			violation(MODEL_XHCI_V_TRB_FIELD);
	}
	return 1;
}

static int
td_setup(struct slot *s, int dci, int *budget)
{
	struct ep *e = &s->ep[dci];
	uint32_t *d = e->td[0].d;
	uint8_t st[8];
	uint32_t wl;
	int trt = (d[3] >> 16) & 3, r;

	if (*budget <= 0)
		return 1;
	put32(st, d[0]);
	put32(st + 4, d[1]);
	wl = (uint32_t)st[6] | (uint32_t)st[7] << 8;
	r = xsetup(s, st);
	if (r < 0)
		return td_err(s, dci, r);
	(*budget)--;
	e->cerr = e->cerr_cfg;
	if (e->ctl != 0)
		violation(MODEL_XHCI_V_CTRL_SEQ);	/* previous one unfinished */
	if (trt != (wl == 0 ? 0 : (st[0] & 0x80) ? 3 : 2))
		violation(MODEL_XHCI_V_CTRL_SEQ);
	if (st[0] == 0x00 && st[1] == 5)
		violation(MODEL_XHCI_V_SET_ADDRESS);
	e->ctl = wl ? 1 : 2;
	e->ctl_in = (st[0] & 0x80) != 0;
	e->ctl_len = wl;
	td_pass(s, dci);
	td_end(e);
	return 0;
}

static int
td_status(struct slot *s, int dci, int *budget)
{
	struct ep *e = &s->ep[dci];
	int r;

	if (*budget <= 0)
		return 1;
	r = xstatus(s);
	if (r < 0)
		return td_err(s, dci, r);
	(*budget)--;
	e->cerr = e->cerr_cfg;
	e->ctl = 0;
	td_pass(s, dci);
	td_end(e);
	return 0;
}

/* run the TD gathered; 0 done, 1 wait, 2 halted */
static int
td_exec(struct slot *s, int dci, int *budget)
{
	struct ep *e = &s->ep[dci];
	int ty = TRB_TYPE(e->td[0].d[3]), r;

	switch (ty) {
	case T_SETUP:
		return td_setup(s, dci, budget);
	case T_STATUS:
		return td_status(s, dci, budget);
	case T_DATA:
		r = td_data(s, dci, (e->td[0].d[3] & TRB_DIR) != 0, budget);
		if (r == 0)
			e->ctl = 2;
		return r;
	case T_NORMAL:
		return td_data(s, dci, e->type >= EPT_ISO_IN, budget);
	default:	/* No Op, Event Data */
		td_pass(s, dci);
		td_end(e);
		return 0;
	}
}

/* control stage checks when a stage TD starts */
static void
ctl_check(struct ep *e)
{
	int ty = TRB_TYPE(e->td[0].d[3]);
	int dir = (e->td[0].d[3] & TRB_DIR) != 0;

	if (ty == T_DATA) {
		if (e->ctl != 1 || dir != e->ctl_in)
			violation(MODEL_XHCI_V_CTRL_SEQ);
	} else if (ty == T_STATUS) {
		if (e->ctl == 0 || (e->ctl == 1 && e->ctl_len) ||
		    dir != !(e->ctl_len && e->ctl_in))
			violation(MODEL_XHCI_V_CTRL_SEQ);
	}
}

static int
pkt_budget(int speed)
{
	switch (speed) {
	case MODEL_XHCI_SPEED_SS: return 96;
	case MODEL_XHCI_SPEED_HS: return 104;
	case MODEL_XHCI_SPEED_FS: return 19;
	default: return 2;
	}
}

static void
ep_service(struct slot *s, int dci)
{
	struct ep *e = &s->ep[dci];
	int budget, r, spd = MODEL_XHCI_SPEED_FS, tds = 0;

	if (e->state != EPS_RUNNING || !e->kick)
		return;
	if (s->port >= 1 && s->port <= NPORT && devs[s->port - 1].kind)
		spd = devs[s->port - 1].speed;
	budget = pkt_budget(spd);
	if (e->type == EPT_INT_IN || e->type == EPT_INT_OUT) {
		if (e->ival_left > 0) {
			e->ival_left--;
			return;
		}
		e->ival_left = (1 << (e->interval > 15 ? 15 : e->interval)) /
			       8 - 1;
		if (e->ival_left < 0)
			e->ival_left = 0;
		budget = 1;
	}
	while (running() && e->state == EPS_RUNNING && tds++ < 256) {
		if (!e->in_td) {
			r = td_gather(s, dci);
			if (r == 0)
				e->kick = 0;
			if (r != 1)
				return;
			if (e->type == EPT_CTRL)
				ctl_check(e);
		}
		r = td_exec(s, dci, &budget);
		if (r)
			return;
	}
}

/* ---- commands (4.6) -------------------------------------------------------- */

static void
ep_init(struct ep *e, const uint8_t *c)
{
	uint32_t d0 = get32(c), d1 = get32(c + 4), d2 = get32(c + 8);

	memset(e, 0, sizeof *e);
	e->state = EPS_RUNNING;
	e->type = (d1 >> 3) & 7;
	e->mps = (int)(d1 >> 16);
	e->cerr_cfg = (d1 >> 1) & 3;
	e->cerr = e->cerr_cfg;
	e->maxburst = (d1 >> 8) & 0xFF;
	e->interval = (d0 >> 16) & 0xFF;
	e->deq = (d2 & ~0xFull) | (uint64_t)get32(c + 12) << 32;
	e->dcs = d2 & 1;
}

static void
slot_disable_eps(struct slot *s, int from)
{
	int i;

	for (i = from; i < 32; i++)
		if (s->ep[i].state != EPS_DISABLED) {
			memset(&s->ep[i], 0, sizeof s->ep[i]);
			ctx_ep_sync(s, i);
		}
}

/* slot ID check for a command; 0 ok, else the completion code */
static int
cmd_slot(int sid)
{
	if (sid < 1 || sid > (int)(config_reg & 0xFF) || sid > MAXSLOTS) {
		violation(MODEL_XHCI_V_CMD_RANGE);
		return CC_TRB;
	}
	if (!slots[sid].enabled)
		return CC_SLOT_NOT_EN;
	return 0;
}

static int
cmd_ep(int sid, int dci)
{
	int cc = cmd_slot(sid);

	if (cc)
		return cc;
	if (dci < 1 || dci > 31) {
		violation(MODEL_XHCI_V_CMD_RANGE);
		return CC_TRB;
	}
	if (slots[sid].ep[dci].state == EPS_DISABLED)
		return CC_EP_NOT_EN;
	return 0;
}

static uint8_t *
in_ctx(uint64_t icp, int i)
{
	return dma(icp + (uint64_t)i * csz(), csz());
}

static int
ep0_default_mps(int speed)
{
	switch (speed) {
	case MODEL_XHCI_SPEED_SS: return 512;
	case MODEL_XHCI_SPEED_LS: return 8;
	default: return 64;
	}
}

static int
cmd_address(const uint32_t *t, int sid)
{
	struct slot *s = &slots[sid];
	int bsr = (t[3] >> 9) & 1, port, type, mps, cc;
	uint64_t icp = (t[0] & ~0xFu) | (uint64_t)t[1] << 32, oc;
	uint8_t *icc, *isl, *iep, *o;
	uint32_t add, drop, sd0, sd1;
	struct dev *d;
	struct port *p;

	if ((cc = cmd_slot(sid)))
		return cc;
	if (s->state >= SS_ADDRESSED || (bsr && s->state == SS_DEFAULT))
		return CC_CTX_STATE;
	if (icp & 0x3F)
		violation(MODEL_XHCI_V_ALIGN);
	if (!(icc = in_ctx(icp, 0)))
		return -1;
	drop = get32(icc);
	add = get32(icc + 4);
	if ((add & 3) != 3) {
		violation(MODEL_XHCI_V_INPUT_CTX);
		return CC_PARAMETER;
	}
	if (drop & 3)
		violation(MODEL_XHCI_V_INPUT_CTX);
	if (!(isl = in_ctx(icp, 1)) || !(iep = in_ctx(icp, 2)))
		return -1;
	sd0 = get32(isl);
	sd1 = get32(isl + 4);
	port = (sd1 >> 16) & 0xFF;
	if (port < 1 || port > NPORT || (sd0 & 0xFFFFF)) {
		violation(MODEL_XHCI_V_INPUT_CTX);
		return CC_PARAMETER;
	}
	if ((sd0 >> 27) < 1)
		violation(MODEL_XHCI_V_CTX_ENTRIES);
	d = &devs[port - 1];
	p = &ports[port - 1];
	if (((sd0 >> 20) & 0xF) && d->kind &&
	    ((sd0 >> 20) & 0xF) != ((p->sc & PS_SPD) >> PS_SPD_SH))
		violation(MODEL_XHCI_V_INPUT_CTX);
	type = (get32(iep + 4) >> 3) & 7;
	mps = (int)(get32(iep + 4) >> 16);
	if (type != EPT_CTRL || mps == 0) {
		violation(MODEL_XHCI_V_EP_CONFIG);
		return CC_PARAMETER;
	}
	if (d->kind && mps != ep0_default_mps(d->speed) &&
	    !(d->speed == MODEL_XHCI_SPEED_FS && (mps == 8 || mps == 16 ||
					       mps == 32)))
		violation(MODEL_XHCI_V_EP_CONFIG);
	if (rd64(dcbaap + 8ull * (unsigned)sid, &oc))
		return -1;
	if (oc == 0) {
		violation(MODEL_XHCI_V_DCBAA);
		return CC_PARAMETER;
	}
	if (oc & 0x3F)
		violation(MODEL_XHCI_V_ALIGN);
	if (!bsr) {
		/* the SET_ADDRESS request (no data stage) */
		if (d->kind && (p->sc & PS_CCS) && !(p->sc & PS_PED))
			violation(MODEL_XHCI_V_PORT_STATE);
		if (!d->kind || !(p->sc & PS_PED) || (p->sc & PS_PR) ||
		    d->state != D_DEFAULT || d->addr != 0)
			return CC_TRANSACTION;
		if (d->dep[1].xerr > 0) {
			d->dep[1].xerr--;
			return CC_TRANSACTION;
		}
		d->addr = 0x20 + sid;
		d->state = D_ADDRESS;
		n_packets += 2;
	}
	s->outctx = oc & ~0x3Full;
	s->port = port;
	s->ce = (int)(sd0 >> 27);
	s->state = bsr ? SS_DEFAULT : SS_ADDRESSED;
	s->addr = bsr ? 0 : 0x20 + sid;
	if (!(o = octx(s, 0)))
		return -1;
	memcpy(o, isl, csz());
	if (!(o = octx(s, 1)))
		return -1;
	memcpy(o, iep, csz());
	ep_init(&s->ep[1], iep);
	ctx_ep_sync(s, 1);
	ctx_slot_sync(s);
	return CC_SUCCESS;
}

static int
cmd_configure(const uint32_t *t, int sid)
{
	struct slot *s = &slots[sid];
	int dc = (t[3] >> 9) & 1, cc, i, hi = 0, ce, bad = 0;
	uint64_t icp = (t[0] & ~0xFu) | (uint64_t)t[1] << 32;
	uint8_t *icc, *isl, *c, *o;
	uint32_t add, drop;
	struct dev *d;

	if ((cc = cmd_slot(sid)))
		return cc;
	if (s->state < SS_ADDRESSED)
		return CC_CTX_STATE;
	if (dc) {
		slot_disable_eps(s, 2);
		s->state = SS_ADDRESSED;
		ctx_slot_sync(s);
		return CC_SUCCESS;
	}
	if (icp & 0x3F)
		violation(MODEL_XHCI_V_ALIGN);
	if (!(icc = in_ctx(icp, 0)) || !(isl = in_ctx(icp, 1)))
		return -1;
	drop = get32(icc);
	add = get32(icc + 4);
	if (drop & 3)
		violation(MODEL_XHCI_V_INPUT_CTX);
	d = &devs[(s->port >= 1 && s->port <= NPORT ? s->port : 1) - 1];
	ce = (add & 1) ? (int)(get32(isl) >> 27) : s->ce;
	for (i = 2; i < 32; i++) {
		int type, mps, mb;

		if (!(add & (1u << i)))
			continue;
		hi = i;
		if (!(c = in_ctx(icp, i + 1)))
			return -1;
		type = (get32(c + 4) >> 3) & 7;
		mps = (int)(get32(c + 4) >> 16);
		mb = (get32(c + 4) >> 8) & 0xFF;
		if (mps == 0 || type == EPT_NONE) {
			violation(MODEL_XHCI_V_EP_CONFIG);
			bad = 1;
			continue;
		}
		if (type != dev_ep_type(d, i) || mps != dev_ep_mps(d, i) ||
		    mb != 0)
			violation(MODEL_XHCI_V_EP_CONFIG);
	}
	if (bad)
		return CC_PARAMETER;
	if (hi > ce)
		violation(MODEL_XHCI_V_CTX_ENTRIES);
	for (i = 2; i < 32; i++)
		if ((drop & (1u << i)) && s->ep[i].state != EPS_DISABLED) {
			memset(&s->ep[i], 0, sizeof s->ep[i]);
			ctx_ep_sync(s, i);
		}
	for (i = 2; i < 32; i++) {
		if (!(add & (1u << i)))
			continue;
		if (!(c = in_ctx(icp, i + 1)) || !(o = octx(s, i)))
			return -1;
		memcpy(o, c, csz());
		ep_init(&s->ep[i], c);
		ctx_ep_sync(s, i);
	}
	if (add & 1) {
		if (!(o = octx(s, 0)))
			return -1;
		put32(o, get32(isl));
		s->ce = ce;
	}
	s->state = SS_ADDRESSED;
	for (i = 2; i < 32; i++)
		if (s->ep[i].state != EPS_DISABLED)
			s->state = SS_CONFIGURED;
	ctx_slot_sync(s);
	return CC_SUCCESS;
}

static int
cmd_evaluate(const uint32_t *t, int sid)
{
	struct slot *s = &slots[sid];
	uint64_t icp = (t[0] & ~0xFu) | (uint64_t)t[1] << 32;
	uint8_t *icc, *c, *o;
	uint32_t add;
	int cc, mps;

	if ((cc = cmd_slot(sid)))
		return cc;
	if (s->state < SS_DEFAULT)
		return CC_CTX_STATE;
	if (icp & 0x3F)
		violation(MODEL_XHCI_V_ALIGN);
	if (!(icc = in_ctx(icp, 0)))
		return -1;
	add = get32(icc + 4);
	if (add & 2) {
		if (!(c = in_ctx(icp, 2)))
			return -1;
		mps = (int)(get32(c + 4) >> 16);
		if (mps == 0) {
			violation(MODEL_XHCI_V_EP_CONFIG);
			return CC_PARAMETER;
		}
	}
	if (add & 1) {
		if (!(c = in_ctx(icp, 1)) || !(o = octx(s, 0)))
			return -1;
		put32(o + 4, (get32(o + 4) & 0xFFFF0000u) |
		      (get32(c + 4) & 0xFFFF));
		put32(o + 8, (get32(o + 8) & 0x003FFFFFu) |
		      (get32(c + 8) & 0xFFC00000u));
	}
	if (add & 2) {
		if (!(c = in_ctx(icp, 2)) || !(o = octx(s, 1)))
			return -1;
		mps = (int)(get32(c + 4) >> 16);
		put32(o + 4, (get32(o + 4) & 0xFFFF) | (uint32_t)mps << 16);
		s->ep[1].mps = mps;
	}
	return CC_SUCCESS;
}

static int
cmd_reset_ep(const uint32_t *t, int sid)
{
	int dci = (t[3] >> 16) & 0x1F, cc = cmd_ep(sid, dci);
	struct ep *e;

	if (cc)
		return cc;
	e = &slots[sid].ep[dci];
	if (e->state != EPS_HALTED)
		return CC_CTX_STATE;
	e->state = EPS_STOPPED;
	if (!(t[3] & (1u << 9)))
		e->seq = 0;
	e->cerr = e->cerr_cfg;
	e->ctl = 0;
	ctx_ep_sync(&slots[sid], dci);
	return CC_SUCCESS;
}

static int
cmd_stop_ep(const uint32_t *t, int sid)
{
	int dci = (t[3] >> 16) & 0x1F, cc = cmd_ep(sid, dci);
	struct slot *s;
	struct ep *e;

	if (cc)
		return cc;
	s = &slots[sid];
	e = &s->ep[dci];
	if (e->state != EPS_RUNNING)
		return CC_CTX_STATE;
	if (e->in_td) {
		int j = e->idx < e->ntd ? e->idx : e->ntd - 1;
		struct ttrb *tr = &e->td[j];

		if (e->td_done > 0)
			ev_xfer(sid, dci, tr->a,
				j == e->idx ? dlen(tr) - e->off : 0,
				CC_STOPPED, 0, 1);
		else
			ev_xfer(sid, dci, tr->a, 0, CC_STOPPED_LEN, 0, 1);
		e->deq = tr->a;
		e->dcs = tr->c;
		e->resume_off = j == e->idx ? e->off : 0;
		e->resume_valid = 1;
		e->in_td = 0;
	}
	e->state = EPS_STOPPED;
	e->kick = 0;
	ctx_ep_sync(s, dci);
	return CC_SUCCESS;
}

static int
cmd_set_deq(const uint32_t *t, int sid)
{
	int dci = (t[3] >> 16) & 0x1F, cc = cmd_ep(sid, dci);
	struct ep *e;

	if (cc)
		return cc;
	e = &slots[sid].ep[dci];
	if (e->state != EPS_STOPPED && e->state != EPS_ERROR)
		return CC_CTX_STATE;
	if (t[2] >> 16)
		violation(MODEL_XHCI_V_DB_TARGET);		/* stream ID */
	e->deq = (t[0] & ~0xFu) | (uint64_t)t[1] << 32;
	e->dcs = t[0] & 1;
	e->in_td = 0;
	e->resume_valid = 0;
	e->ctl = 0;
	ctx_ep_sync(&slots[sid], dci);
	return CC_SUCCESS;
}

static int
cmd_reset_dev(int sid)
{
	struct slot *s = &slots[sid];
	int cc = cmd_slot(sid);

	if (cc)
		return cc;
	if (s->state < SS_ADDRESSED)
		return CC_CTX_STATE;
	slot_disable_eps(s, 2);
	s->ep[1].in_td = 0;
	s->ep[1].ctl = 0;
	s->state = SS_DEFAULT;
	s->addr = 0;
	s->ce = 1;
	ctx_slot_sync(s);
	return CC_SUCCESS;
}

static void
cmd_exec(uint64_t a, const uint32_t *t)
{
	int ty = TRB_TYPE(t[3]), sid = (int)(t[3] >> 24), cc, i;

	n_cmds++;
	switch (ty) {
	case T_NOOP_CMD:
	case T_NEG_BW:
	case T_SET_LT:
		cc = CC_SUCCESS;
		sid = ty == T_NOOP_CMD ? 0 : sid;
		break;
	case T_ENABLE_SLOT:
		cc = CC_NO_SLOTS;
		sid = 0;
		for (i = 1; i <= (int)(config_reg & 0xFF) && i <= MAXSLOTS;
		     i++)
			if (!slots[i].enabled) {
				memset(&slots[i], 0, sizeof slots[i]);
				slots[i].enabled = 1;
				slots[i].state = SS_ENABLED;
				sid = i;
				cc = CC_SUCCESS;
				break;
			}
		break;
	case T_DISABLE_SLOT:
		cc = cmd_slot(sid);
		if (cc)
			break;
		for (i = 1; i < 32; i++)
			if (slots[sid].ep[i].state != EPS_DISABLED) {
				slots[sid].ep[i].state = EPS_DISABLED;
				ctx_ep_sync(&slots[sid], i);
			}
		slots[sid].state = SS_ENABLED;
		slots[sid].addr = 0;
		ctx_slot_sync(&slots[sid]);
		memset(&slots[sid], 0, sizeof slots[sid]);
		cc = CC_SUCCESS;
		break;
	case T_ADDRESS_DEV:
		cc = cmd_address(t, sid);
		break;
	case T_CONFIG_EP:
		cc = cmd_configure(t, sid);
		break;
	case T_EVAL_CTX:
		cc = cmd_evaluate(t, sid);
		break;
	case T_RESET_EP:
		cc = cmd_reset_ep(t, sid);
		break;
	case T_STOP_EP:
		cc = cmd_stop_ep(t, sid);
		break;
	case T_SET_DEQ:
		cc = cmd_set_deq(t, sid);
		break;
	case T_RESET_DEV:
		cc = cmd_reset_dev(sid);
		break;
	case T_FORCE_EVENT:
	case T_GET_PORT_BW:
	case T_FORCE_HDR:
	case T_GET_EXT:
	case T_SET_EXT:
		cc = CC_TRB;		/* optional, not supported */
		break;
	default:
		violation(MODEL_XHCI_V_TRB_TYPE);
		cc = CC_TRB;
		break;
	}
	if (cc < 0 || !running())
		return;		/* host error: no completion */
	ev_cmd(a, cc, sid, 0);
}

static void
cmd_run(void)
{
	int n = 0, links = 0;
	uint32_t t[4];

	while (crr && cmd_kick && running() && n < 32) {
		if (rd_trb(cmd_deq, t))
			return;
		if ((int)(t[3] & TRB_C) != cmd_ccs) {
			cmd_kick = 0;
			return;
		}
		if (TRB_TYPE(t[3]) == T_LINK) {
			uint64_t to = t[0] | (uint64_t)t[1] << 32;

			if (++links > 4) {
				cmd_kick = 0;
				return;
			}
			if (to & 0xF) {
				violation(MODEL_XHCI_V_ALIGN);
				to &= ~0xFull;
			}
			if (t[3] & TRB_TC)
				cmd_ccs ^= 1;
			cmd_deq = to;
			continue;
		}
		links = 0;
		cmd_exec(cmd_deq, t);
		cmd_deq += 16;
		n++;
	}
}

/* CS / CA (5.4.5): the ring stops after the current command */
static void
cmd_stop(void)
{
	if (!crr)
		return;
	crr = 0;
	cmd_kick = 0;
	ev_cmd(cmd_deq, CC_CMD_STOPPED, 0, 0);
}

/* ---- root ports (4.19) ------------------------------------------------------- */

static void
port_set_pls(struct port *p, int pls)
{
	p->sc = (p->sc & ~PS_PLS) | (uint32_t)pls << PS_PLS_SH;
}

static void
port_set_speed(struct port *p, int spd)
{
	p->sc = (p->sc & ~PS_SPD) | (uint32_t)spd << PS_SPD_SH;
}

/* set change bits; a Port Status Change Event on the PSCEG rising edge */
static void
port_change(int i, uint32_t bits)
{
	struct port *p = &ports[i];
	uint32_t old = p->sc & PS_CHG;

	p->sc |= bits;
	if (!old && (p->sc & PS_CHG)) {
		usbsts |= STS_PCD;
		if (running())
			ev_port(i);
	}
}

/* a device appears on a powered port */
static void
port_connect(int i)
{
	struct port *p = &ports[i];
	struct dev *d = &devs[i];

	if (!(p->sc & PS_PP) || d->kind == K_NONE)
		return;
	if (port_usb3(i)) {
		port_set_pls(p, PLS_POLLING);
		p->train = 2;
	} else {
		d->state = D_POWERED;
		p->sc |= PS_CCS;
		port_set_pls(p, PLS_POLLING);
		port_set_speed(p, d->speed == MODEL_XHCI_SPEED_LS ?
			       MODEL_XHCI_SPEED_LS : MODEL_XHCI_SPEED_FS);
		port_change(i, PS_CSC);
	}
}

static void
port_disconnect(int i)
{
	struct port *p = &ports[i];
	int had = (p->sc & PS_CCS) != 0;

	p->sc &= ~(PS_CCS | PS_PED | PS_PR | PS_WPR | PS_SPD);
	p->train = 0;
	p->rst = 0;
	if (p->sc & PS_PP)
		port_set_pls(p, PLS_RXDETECT);
	if (had)
		port_change(i, PS_CSC);
}

static void
port_power(int i, int on)
{
	struct port *p = &ports[i];

	if (!on) {
		p->sc &= ~(PS_PP | PS_CCS | PS_PED | PS_PR | PS_WPR | PS_SPD |
			   PS_CHG);
		port_set_pls(p, PLS_DISABLED);
		p->train = p->rst = 0;
		if (devs[i].kind)
			devs[i].state = D_POWERED;
		return;
	}
	p->sc |= PS_PP;
	port_set_pls(p, PLS_RXDETECT);
	port_connect(i);
}

static void
port_reset_start(int i, int warm)
{
	struct port *p = &ports[i];

	if (p->sc & PS_PR) {
		violation(MODEL_XHCI_V_PORT_RESET);
		return;
	}
	if (!(p->sc & PS_CCS) && !(warm && devs[i].kind))
		return;		/* ASSUMED: nothing to reset */
	p->sc |= PS_PR;
	p->sc &= ~PS_PED;
	p->warm = warm;
	if (port_usb3(i)) {
		port_set_pls(p, warm ? PLS_POLLING : PLS_HOTRESET);
		p->rst = warm ? 3 : 2;
	} else
		p->rst = 10;
	dev_bus_reset(&devs[i]);
}

static void
port_tick(int i)
{
	struct port *p = &ports[i];
	struct dev *d = &devs[i];

	if (p->train > 0 && --p->train == 0 && d->kind) {
		dev_bus_reset(d);
		p->sc |= PS_CCS | PS_PED;
		port_set_pls(p, PLS_U0);
		port_set_speed(p, MODEL_XHCI_SPEED_SS);
		port_change(i, PS_CSC);
	}
	if (p->rst > 0 && --p->rst == 0) {
		p->sc &= ~(PS_PR | PS_WPR);
		if (d->kind && (p->sc & PS_CCS || p->warm)) {
			p->sc |= PS_CCS | PS_PED;
			port_set_pls(p, PLS_U0);
			port_set_speed(p, d->speed);
		}
		port_change(i, PS_PRC | (p->warm ? PS_WRC : 0));
	}
}

static uint32_t
portsc_read(int i)
{
	return ports[i].sc;
}

static void
portsc_write(int i, uint32_t v, uint32_t m)
{
	struct port *p = &ports[i];
	uint32_t w = v & m;
	int pls;

	p->sc &= ~(w & PS_CHG);
	p->sc = (p->sc & ~(m & (PS_WAKE | PS_PIC))) | (v & m & (PS_WAKE |
								  PS_PIC));
	if (m & PS_PP) {
		if (!(v & PS_PP) && (p->sc & PS_PP))
			port_power(i, 0);
		else if ((v & PS_PP) && !(p->sc & PS_PP))
			port_power(i, 1);
	}
	if (!(p->sc & PS_PP))
		return;
	if ((w & PS_PED) && !port_usb3(i) && (p->sc & PS_PED)) {
		p->sc &= ~PS_PED;
		port_set_pls(p, PLS_POLLING);
	}
	if ((w & PS_WPR) && port_usb3(i))
		port_reset_start(i, 1);
	else if (w & PS_PR)
		port_reset_start(i, 0);
	if ((w & PS_LWS) && (p->sc & PS_PED)) {
		pls = (int)((v & PS_PLS) >> PS_PLS_SH);
		if (pls == PLS_U3)
			port_set_pls(p, PLS_U3);
		else if ((pls == PLS_U0 || pls == PLS_RESUME) &&
			 ((p->sc & PS_PLS) >> PS_PLS_SH) == PLS_U3) {
			port_set_pls(p, PLS_U0);
			port_change(i, PS_PLC);
		}
	}
}

/* ---- the BIOS, the scratchpad ------------------------------------------------ */

static void
bios_tick(void)
{
	if (cfg_legacy == 1 && (legsup & LEG_BIOS) && (legsup & LEG_OS) &&
	    os_req_ms >= 0 && model_ms - (unsigned long)os_req_ms >= 50) {
		legsup &= ~LEG_BIOS;
		legctl &= ~LCS_SMI_EN;
	}
}

static int
bios_owns(void)
{
	if (!cfg_legacy || !(legsup & LEG_BIOS))
		return 0;
	return !(os_req_ms >= 0 && model_ms - (unsigned long)os_req_ms >= 1000);
}

static void
scratch_check(void)
{
	uint8_t *p, *a;
	uint64_t d0, e;
	int i, j, ok = 1;

	nscratch_pg = 0;
	if (cfg_nscratch == 0) {
		scratch_ok = 1;
		return;
	}
	p = dcbaap ? xlate(dcbaap, 8) : NULL;
	d0 = p ? get32(p) | (uint64_t)get32(p + 4) << 32 : 0;
	a = d0 && !(d0 & 0x3F) ? xlate(d0, 8u * (unsigned)cfg_nscratch) : NULL;
	if (!a)
		ok = 0;
	for (i = 0; ok && i < cfg_nscratch; i++) {
		e = get32(a + 8 * i) | (uint64_t)get32(a + 8 * i + 4) << 32;
		if ((e & 0xFFF) || !xlate(e, 4096))
			ok = 0;
		for (j = 0; ok && j < i; j++)
			if (scratch_pg[j] == e)
				ok = 0;
		scratch_pg[i] = e;
	}
	scratch_ok = ok;
	if (!ok) {
		violation(MODEL_XHCI_V_SCRATCHPAD);
		return;
	}
	nscratch_pg = cfg_nscratch;
}

static void
scratch_mark(void)
{
	int i;

	for (i = 0; i < nscratch_pg; i++) {
		uint8_t *p = xlate(scratch_pg[i], 4096);

		if (!p)
			continue;
		memcpy(p, "UXSCRPAD", 8);
		put32(p + 8, (uint32_t)i);
		put32(p + 12, (uint32_t)model_ms);
		memcpy(p + 4080, "UXSCRPAD", 8);
		put32(p + 4088, (uint32_t)i);
		put32(p + 4092, (uint32_t)model_ms);
	}
}

/* ---- reset, run / stop ------------------------------------------------------- */

static void
regs_reset(void)
{
	int i;

	usbcmd = 0;
	usbsts = STS_HCH | STS_CNR;
	dnctrl = 0;
	config_reg = 0;
	dcbaap = 0;
	halt_pending = 0;
	mfindex = 0;
	cmd_deq = 0;
	cmd_ccs = 0;
	crr = 0;
	cmd_kick = 0;
	iman = 0;
	imod = 4000;
	imodc = 0;
	erstsz = 0;
	erstba = 0;
	erdp = 0;
	ev_pending = 0;
	ehb = 0;
	ev_ok = 0;
	ev_full = 0;
	nseg = 0;
	nscratch_pg = 0;
	memset(slots, 0, sizeof slots);
	for (i = 0; i < NPORT; i++) {
		memset(&ports[i], 0, sizeof ports[i]);
		ports[i].sc = PS_PP;
		port_set_pls(&ports[i], PLS_RXDETECT);
		if (devs[i].kind)
			devs[i].state = D_POWERED;
		port_connect(i);
	}
}

static void
run_start(void)
{
	int i;

	if (dcbaap == 0 || (config_reg & 0xFF) == 0 || !ev_ok)
		violation(MODEL_XHCI_V_RUN_UNREADY);
	scratch_check();
	usbsts &= ~STS_HCH;
	halt_pending = 0;
	for (i = 0; i < NPORT; i++)
		if (ports[i].sc & PS_CHG)
			ev_port(i);
	scratch_mark();
}

/* ---- registers --------------------------------------------------------------- */

static uint32_t
xcap_read(uint32_t off)
{
	switch (off) {
	case XECP_LEG:
		return cfg_legacy ? legsup : 0;
	case XECP_LEG + 4:
		return cfg_legacy ? legctl : 0;
	case XECP_P3:
		return 0x03000002u | 4u << 8;
	case XECP_P2:
		return 0x02000002u;
	case XECP_P3 + 4:
	case XECP_P2 + 4:
		return 0x20425355u;		/* "USB " */
	case XECP_P3 + 8:
		return 1u | 2u << 8;
	case XECP_P2 + 8:
		return 3u | 2u << 8;
	default:
		return 0;
	}
}

static uint32_t
reg_read(uint32_t off)
{
	uint32_t ns = (uint32_t)cfg_nscratch;

	if (off < 0x20) {
		switch (off) {
		case 0x00: return CAPLENGTH | HCIVERSION << 16;
		case 0x04: return MAXSLOTS | 1u << 8 | (uint32_t)NPORT << 24;
		case 0x08: return 1u | (uint32_t)ERST_MAX_LOG << 4 |
				  (ns >> 5) << 21 | (ns & 31) << 27;
		case 0x0C: return 0x0Au | 0x07FFu << 16;
		case 0x10: return 1u | (cfg_csz64 ? 4u : 0u) | 8u | 0x80u |
				  ((cfg_legacy ? XECP_LEG : XECP_P3) >> 2) << 16;
		case 0x14: return DB;
		case 0x18: return RT;
		default: return 0;
		}
	}
	if (off >= OP && off < OP + 0x40) {
		switch (off - OP) {
		case O_USBCMD:
			return usbcmd;
		case O_USBSTS: return usbsts;
		case O_PAGESIZE: return 1;
		case O_DNCTRL: return dnctrl;
		case O_CRCR: return crr ? CRCR_CRR : 0;
		case O_CRCR + 4: return 0;
		case O_DCBAAP: return (uint32_t)dcbaap;
		case O_DCBAAP + 4: return (uint32_t)(dcbaap >> 32);
		case O_CONFIG: return config_reg;
		default: return 0;
		}
	}
	if (off >= OP + O_PORTS && off < OP + O_PORTS + 16 * NPORT) {
		int i = (int)(off - OP - O_PORTS) / 16;

		switch ((off - OP - O_PORTS) % 16) {
		case 0: return portsc_read(i);
		case 4: return ports[i].pmsc;
		case 12: return ports[i].hlpmc;
		default: return 0;
		}
	}
	if (off >= XECP_LEG && off < XECP_END)
		return xcap_read(off);
	if (off >= RT && off < RT + 0x40) {
		switch (off - RT) {
		case 0x00: return mfindex & 0x3FFF;
		case 0x20: return iman;
		case 0x24: return imod | imodc << 16;
		case 0x28: return erstsz;
		case 0x30: return (uint32_t)erstba;
		case 0x34: return (uint32_t)(erstba >> 32);
		case 0x38: return ((uint32_t)erdp & ~0xFu) |
				  (ehb ? ERDP_EHB : 0) | ((uint32_t)erdp & 7);
		case 0x3C: return (uint32_t)(erdp >> 32);
		default: return 0;
		}
	}
	return 0;
}

static void
hc_reset(void)
{
	regs_reset();
	usbcmd = CMD_HCRST;
	cnr_ticks = 3;
}

static void
usbcmd_write(uint32_t v, uint32_t m)
{
	uint32_t old = usbcmd;

	if ((v & m & CMD_HCRST)) {
		if (running())
			violation(MODEL_XHCI_V_HCRST_RUNNING);
		hc_reset();
		return;
	}
	usbcmd = (usbcmd & ~(m & CMD_RW)) | (v & m & CMD_RW);
	if (!(old & CMD_RS) && (usbcmd & CMD_RS))
		run_start();
	else if ((old & CMD_RS) && !(usbcmd & CMD_RS))
		halt_pending = 1;
}

static void
crcr_write(int hi, uint32_t v, uint32_t m)
{
	if (crr) {
		if (!hi && (v & m & (CRCR_CS | CRCR_CA)))
			cmd_stop();
		else if (hi ? (v & m) != 0 : 1)
			violation(MODEL_XHCI_V_CRCR_RUNNING);
		return;
	}
	if (hi) {
		cmd_deq = (cmd_deq & 0xFFFFFFFFull) | (uint64_t)(v & m) << 32;
		return;
	}
	cmd_deq = (cmd_deq & ~0xFFFFFFFFull) | ((v & m) & ~0x3Fu);
	if (m & 1)
		cmd_ccs = v & CRCR_RCS;
}

static void
op_write(uint32_t o, uint32_t v, uint32_t m)
{
	switch (o) {
	case O_USBCMD:
		usbcmd_write(v, m);
		break;
	case O_USBSTS:
		usbsts &= ~(v & m & STS_W1C);
		break;
	case O_DNCTRL:
		dnctrl = (dnctrl & ~m) | (v & m & 0xFFFF);
		break;
	case O_CRCR:
	case O_CRCR + 4:
		crcr_write(o == O_CRCR + 4, v, m);
		break;
	case O_DCBAAP:
	case O_DCBAAP + 4:
		if (usbcmd & CMD_RS)
			violation(MODEL_XHCI_V_RUN_WRITE);
		if (o == O_DCBAAP) {
			if (v & m & 0x3F)
				violation(MODEL_XHCI_V_ALIGN);
			dcbaap = (dcbaap & ~0xFFFFFFFFull) |
				 ((v & m) & ~0x3Fu);
		} else
			dcbaap = (dcbaap & 0xFFFFFFFFull) |
				 (uint64_t)(v & m) << 32;
		break;
	case O_CONFIG:
		if (usbcmd & CMD_RS)
			violation(MODEL_XHCI_V_RUN_WRITE);
		config_reg = (config_reg & ~m) | (v & m & 0x3FF);
		if ((config_reg & 0xFF) > MAXSLOTS) {
			violation(MODEL_XHCI_V_MMIO);
			config_reg = (config_reg & ~0xFFu) | MAXSLOTS;
		}
		break;
	default:
		violation(MODEL_XHCI_V_MMIO);
		break;
	}
}

static void
rt_write(uint32_t o, uint32_t v, uint32_t m)
{
	uint64_t ptr;

	switch (o) {
	case 0x20:		/* IMAN */
		iman &= ~(v & m & IMAN_IP);
		if (m & IMAN_IE)
			iman = (iman & ~IMAN_IE) | (v & IMAN_IE);
		irq_update();
		break;
	case 0x24:		/* IMOD */
		imod = (imod & ~(m & 0xFFFF)) | (v & m & 0xFFFF);
		if (m & 0xFFFF0000u)
			imodc = v >> 16;
		break;
	case 0x28:		/* ERSTSZ */
		if (usbcmd & CMD_RS)
			violation(MODEL_XHCI_V_RUN_WRITE);
		erstsz = (erstsz & ~m) | (v & m & 0xFFFF);
		break;
	case 0x30:
	case 0x34:		/* ERSTBA */
		if (usbcmd & CMD_RS)
			violation(MODEL_XHCI_V_RUN_WRITE);
		if (o == 0x30)
			erstba = (erstba & ~0xFFFFFFFFull) | (v & m);
		else
			erstba = (erstba & 0xFFFFFFFFull) |
				 (uint64_t)(v & m) << 32;
		erst_load();
		break;
	case 0x38:
	case 0x3C:		/* ERDP */
		ptr = erdp;
		if (o == 0x38) {
			if (v & m & ERDP_EHB)
				ehb = 0;
			erdp = (erdp & ~0xFFFFFFFFull) | (v & m & ~ERDP_EHB);
		} else
			erdp = (erdp & 0xFFFFFFFFull) |
			       (uint64_t)(v & m) << 32;
		if (o == 0x38 && ev_ok && !erdp_in_ring(erdp & ~0xFull))
			violation(MODEL_XHCI_V_ERDP_RANGE);
		if (o == 0x38)
			ev_full = 0;	/* software moved on (it may have
					   wrapped back to the same TRB) */
		(void)ptr;
		/* events left behind ERDP interrupt again (4.17.2) */
		if (o == 0x38 && ev_ok)
			ev_pending = (erdp & ~0xFull) != enq_addr();
		irq_update();
		break;
	default:
		violation(MODEL_XHCI_V_MMIO);
		break;
	}
}

static void
doorbell(int n, uint32_t v)
{
	int target = v & 0xFF, stream = (int)(v >> 16);
	struct slot *s;
	struct ep *e;

	if (!running() || halt_pending) {
		violation(MODEL_XHCI_V_DB_TARGET);
		return;
	}
	if (n == 0) {
		if (target != 0 || stream != 0) {
			violation(MODEL_XHCI_V_DB_TARGET);
			return;
		}
		crr = 1;
		cmd_kick = 1;
		return;
	}
	if (target < 1 || target > 31 || stream != 0) {
		violation(MODEL_XHCI_V_DB_TARGET);
		return;
	}
	s = &slots[n];
	if (n > (int)(config_reg & 0xFF) || !s->enabled ||
	    s->ep[target].state == EPS_DISABLED) {
		violation(MODEL_XHCI_V_DB_DISABLED);
		return;
	}
	e = &s->ep[target];
	if (e->state == EPS_HALTED) {
		violation(MODEL_XHCI_V_DB_HALTED);
		return;
	}
	if (e->state == EPS_ERROR)
		return;
	if (e->state == EPS_STOPPED) {
		e->state = EPS_RUNNING;
		ctx_ep_sync(s, target);
	}
	e->kick = 1;
}

static void
legacy_write(uint32_t off, uint32_t v, uint32_t m)
{
	if (!cfg_legacy) {
		violation(MODEL_XHCI_V_MMIO);
		return;
	}
	if (off == XECP_LEG) {
		if ((m & LEG_BIOS) && ((v ^ legsup) & LEG_BIOS))
			violation(MODEL_XHCI_V_BIOS_SEM);
		if (m & LEG_OS) {
			if ((v & LEG_OS) && !(legsup & LEG_OS)) {
				os_req_ms = (long)model_ms;
				legctl |= 1u << 29;
			} else if (!(v & LEG_OS) && (legsup & LEG_OS)) {
				legctl |= 1u << 29;
				os_req_ms = -1;
			}
			legsup = (legsup & ~LEG_OS) | (v & LEG_OS);
		}
		return;
	}
	legctl &= ~(v & m & LCS_W1C);
	legctl = (legctl & ~(m & LCS_SMI_EN)) | (v & m & LCS_SMI_EN);
}

static void
reg_write(uint32_t off, uint32_t v, uint32_t m, int width)
{
	int opreg = off >= OP && off < OP + 0x40;
	int portreg = off >= OP + O_PORTS && off < OP + O_PORTS + 16 * NPORT;
	int rtreg = off >= RT && off < RT + 0x40;
	int dbreg = off >= DB && off < DB + 4 * (MAXSLOTS + 1);

	if (opreg || portreg || rtreg || dbreg) {
		if (usbsts & STS_CNR)
			violation(MODEL_XHCI_V_CNR_ACCESS);
		if (bios_owns())
			violation(MODEL_XHCI_V_BIOS_OWNS);
		if (width != 4)
			violation(MODEL_XHCI_V_MMIO);
	}
	if (opreg)
		op_write(off - OP, v, m);
	else if (portreg) {
		int i = (int)(off - OP - O_PORTS) / 16;

		switch ((off - OP - O_PORTS) % 16) {
		case 0:
			portsc_write(i, v, m);
			break;
		case 4:
			ports[i].pmsc = (ports[i].pmsc & ~m) | (v & m);
			break;
		case 12:
			ports[i].hlpmc = (ports[i].hlpmc & ~m) | (v & m);
			break;
		default:
			violation(MODEL_XHCI_V_MMIO);
		}
	} else if (rtreg)
		rt_write(off - RT, v, m);
	else if (dbreg)
		doorbell((int)(off - DB) / 4, v);
	else if (off == XECP_LEG || off == XECP_LEG + 4)
		legacy_write(off, v, m);
	else
		violation(MODEL_XHCI_V_MMIO);	/* RO or unmodelled */
}

/* ---- API ----------------------------------------------------------------- */

void
model_xhci_config(int csz64, int n_scratch, int legacy)
{
	cfg_csz64 = csz64 != 0;
	cfg_nscratch = n_scratch < 0 ? 0 : n_scratch > 64 ? 64 : n_scratch;
	cfg_legacy = legacy < 0 || legacy > 2 ? 0 : legacy;
}

void
model_xhci_init(void)
{
	memset(devs, 0, sizeof devs);
	memset(viol, 0, sizeof viol);
	n_viol = n_logs = n_host_err = 0;
	n_cmds = n_events = n_ev_lost = n_xfer_ev = n_packets = 0;
	model_ms = 0;
	regs_reset();
	cnr_ticks = 2;
	scratch_ok = 1;
	os_req_ms = -1;
	legsup = 1u | 4u << 8 | (cfg_legacy ? LEG_BIOS : 0);
	legctl = cfg_legacy ? 0x2001u : 0;
}

uint32_t
model_xhci_mmio_read(uint32_t off, uint32_t width)
{
	uint32_t v;

	if ((width != 1 && width != 2 && width != 4) ||
	    off + width > MODEL_XHCI_MMIO_SIZE || (off & (width - 1)))
		return 0;
	v = reg_read(off & ~3u) >> 8 * (off & 3);
	return width == 4 ? v : v & ((1u << 8 * width) - 1);
}

void
model_xhci_mmio_write(uint32_t off, uint32_t width, uint32_t val)
{
	uint32_t sh = 8 * (off & 3), m;

	if ((width != 1 && width != 2 && width != 4) ||
	    off + width > MODEL_XHCI_MMIO_SIZE || (off & (width - 1))) {
		violation(MODEL_XHCI_V_MMIO);
		return;
	}
	m = width == 4 ? 0xFFFFFFFFu : ((1u << 8 * width) - 1) << sh;
	reg_write(off & ~3u, (val << sh) & m, m, (int)width);
}

void
model_xhci_tick(void)
{
	int i, j;

	model_ms++;
	bios_tick();
	if (cnr_ticks > 0 && --cnr_ticks == 0) {
		usbsts &= ~STS_CNR;
		usbcmd &= ~CMD_HCRST;
	}
	if (halt_pending) {
		usbsts |= STS_HCH;
		halt_pending = 0;
		crr = 0;
		cmd_kick = 0;
	}
	for (i = 0; i < NPORT; i++)
		port_tick(i);
	if (running()) {
		mfindex += 8;
		if (mfindex > 0x3FFF) {
			mfindex &= 0x3FFF;
			if (usbcmd & CMD_EWE)
				ev_post(0, 0, (uint32_t)CC_SUCCESS << 24,
					(uint32_t)E_MFINDEX_WRAP << 10, 1);
		}
		cmd_run();
		for (i = 1; i <= MAXSLOTS; i++)
			if (slots[i].enabled)
				for (j = 1; j < 32; j++)
					ep_service(&slots[i], j);
		scratch_mark();
	}
	imodc = imodc > 4000 ? imodc - 4000 : 0;
	irq_update();
}

int
model_xhci_irq_level(void)
{
	return (iman & IMAN_IP) && (iman & IMAN_IE) && (usbcmd & CMD_INTE);
}

unsigned long model_xhci_host_errors(void) { return n_host_err; }
unsigned long model_xhci_zero(void) { return 0; }
unsigned long model_xhci_commands(void) { return n_cmds; }
unsigned long model_xhci_events(void) { return n_events; }
unsigned long model_xhci_violations(void) { return n_viol; }

unsigned long
model_xhci_violation(int kind)
{
	return kind >= 0 && kind < MODEL_XHCI_V_N ? viol[kind] : 0;
}

const char *
model_xhci_violation_name(int kind)
{
	return kind >= 0 && kind < MODEL_XHCI_V_N ? vname[kind] : "?";
}

static int
attach(int port, int kind, int speed)
{
	struct dev *d;

	if (port < 1 || port > NPORT || devs[port - 1].kind)
		return -1;
	if (port_usb3(port - 1) ? speed != MODEL_XHCI_SPEED_SS :
	    (speed != MODEL_XHCI_SPEED_HS && speed != MODEL_XHCI_SPEED_FS &&
	     !(speed == MODEL_XHCI_SPEED_LS && kind == K_KBD)))
		return -1;
	d = &devs[port - 1];
	memset(d, 0, sizeof *d);
	d->kind = kind;
	d->speed = speed;
	d->mps0 = ep0_default_mps(speed);
	d->mps = speed == MODEL_XHCI_SPEED_SS ? 1024 :
		 speed == MODEL_XHCI_SPEED_HS ? 512 : 64;
	d->protocol = 1;
	d->state = D_POWERED;
	port_connect(port - 1);
	return 0;
}

int
model_xhci_attach_msc(int port, int speed, uint8_t *image, uint32_t blocks)
{
	if (!image || blocks == 0 || attach(port, K_MSC, speed))
		return -1;
	devs[port - 1].image = image;
	devs[port - 1].blocks = blocks;
	devs[port - 1].ua = 1;
	return 0;
}

int
model_xhci_attach_kbd(int port, int speed)
{
	return attach(port, K_KBD, speed);
}

int
model_xhci_kbd_push(int port, const uint8_t report[8])
{
	struct dev *d;

	if (port < 1 || port > NPORT || devs[port - 1].kind != K_KBD)
		return -1;
	d = &devs[port - 1];
	if (d->qn == 32)
		return -1;
	memcpy(d->q[(d->qh + d->qn) % 32], report, 8);
	d->qn++;
	return 0;
}

int
model_xhci_kbd_leds(int port)
{
	if (port < 1 || port > NPORT || devs[port - 1].kind != K_KBD)
		return -1;
	return devs[port - 1].leds;
}

unsigned long
model_xhci_msc_ua_reported(int port)
{
	if (port < 1 || port > NPORT || devs[port - 1].kind != K_MSC)
		return 0;
	return devs[port - 1].ua_reported;
}

void
model_xhci_detach(int port)
{
	if (port < 1 || port > NPORT || !devs[port - 1].kind)
		return;
	memset(&devs[port - 1], 0, sizeof devs[0]);
	port_disconnect(port - 1);
}

static int
ep_dci(int ep_addr)
{
	return (ep_addr & 0xF) * 2 + ((ep_addr & 0x80) ? 1 : 0);
}

int
model_xhci_stall_ep(int port, int ep_addr, int after_packets)
{
	struct dev *d;
	int dci = ep_dci(ep_addr);

	if (port < 1 || port > NPORT || !devs[port - 1].kind ||
	    (ep_addr & 0xF) == 0 || dev_ep_type(&devs[port - 1], dci) ==
	    EPT_NONE)
		return -1;
	d = &devs[port - 1];
	d->dep[dci].stall_armed = 1;
	d->dep[dci].stall_after = after_packets;
	return 0;
}

int
model_xhci_xact_errors(int port, int ep_addr, int n)
{
	struct dev *d;
	int dci = (ep_addr & 0xF) ? ep_dci(ep_addr) : 1;

	if (port < 1 || port > NPORT || !devs[port - 1].kind ||
	    (dci != 1 && dev_ep_type(&devs[port - 1], dci) == EPT_NONE))
		return -1;
	d = &devs[port - 1];
	d->dep[dci].xerr = n;
	return 0;
}

unsigned long
model_xhci_halts_cleared(int port, int ep_addr)
{
	if (port < 1 || port > NPORT || !devs[port - 1].kind)
		return 0;
	return devs[port - 1].dep[ep_dci(ep_addr)].halts_cleared;
}

int
model_xhci_dev_state(int port)
{
	struct dev *d;

	if (port < 1 || port > NPORT || !devs[port - 1].kind)
		return 0;
	d = &devs[port - 1];
	return d->state == D_CONFIGURED ? 3 : d->state == D_ADDRESS ? 2 : 1;
}

int
model_xhci_dev_addr(int port)
{
	if (port < 1 || port > NPORT || !devs[port - 1].kind)
		return -1;
	return devs[port - 1].addr;
}

int
model_xhci_slots_enabled(void)
{
	int i, n = 0;

	for (i = 1; i <= MAXSLOTS; i++)
		n += slots[i].enabled;
	return n;
}

uint32_t model_xhci_legsup(void) { return cfg_legacy ? legsup : 0; }
uint32_t model_xhci_legctlsts(void) { return cfg_legacy ? legctl : 0; }
int model_xhci_scratch_ok(void) { return scratch_ok; }

void
model_xhci_dump(FILE *f)
{
	int i, j;

	fprintf(f, "[xhci-model] usbcmd %08x usbsts %08x config %08x "
		"dcbaap %llx crr %d cmd_deq %llx ccs %d mfindex %04x\n",
		usbcmd, usbsts, config_reg, (unsigned long long)dcbaap, crr,
		(unsigned long long)cmd_deq, cmd_ccs, mfindex);
	fprintf(f, "[xhci-model] iman %x imod %08x erstsz %u erstba %llx "
		"erdp %llx ehb %d enq %llx pcs %d full %d\n", iman, imod,
		erstsz, (unsigned long long)erstba, (unsigned long long)erdp,
		ehb, ev_ok ? (unsigned long long)enq_addr() : 0ull, pcs,
		ev_full);
	for (i = 0; i < NPORT; i++)
		fprintf(f, "[xhci-model] port %d portsc %08x dev %d speed %d "
			"state %d addr %d\n", i + 1, ports[i].sc, devs[i].kind,
			devs[i].speed, devs[i].state, devs[i].addr);
	for (i = 1; i <= MAXSLOTS; i++) {
		if (!slots[i].enabled)
			continue;
		fprintf(f, "[xhci-model] slot %d state %d port %d addr %d "
			"ce %d:", i, slots[i].state, slots[i].port,
			slots[i].addr, slots[i].ce);
		for (j = 1; j < 32; j++)
			if (slots[i].ep[j].state)
				fprintf(f, " ep%d=%d@%llx/%d", j,
					slots[i].ep[j].state,
					(unsigned long long)slots[i].ep[j].deq,
					slots[i].ep[j].dcs);
		fprintf(f, "\n");
	}
	fprintf(f, "[xhci-model] commands %lu events %lu (lost %lu, transfer "
		"%lu) packets %lu host errors %lu violations %lu:", n_cmds,
		n_events, n_ev_lost, n_xfer_ev, n_packets, n_host_err, n_viol);
	for (i = 0; i < MODEL_XHCI_V_N; i++)
		if (viol[i])
			fprintf(f, " %s=%lu", vname[i], viol[i]);
	fprintf(f, "\n");
}
