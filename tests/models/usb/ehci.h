/*
 * tests/models/usb/ehci.h -- interface of the host-side EHCI model
 * (ehci.c): an ICH7-like EHCI (8086:27cc) with the BIOS hand-off,
 * the async and periodic schedules, 8 root ports with companion routing,
 * emulated high-speed devices and a high-speed hub whose transaction
 * translator carries split transactions (EHCI §4.12) to full- and low-
 * speed devices.  See ehci.c for what is modelled and the
 * ASSUMED choices.
 *
 * Written from public specifications only (EHCI 1.0, USB 2.0 ch. 5/8/9/11,
 * USB MSC Bulk-Only Transport 1.0, HID 1.11, SCSI SPC/SBC, USB Video
 * Class 1.1).
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#ifndef MODEL_EHCI_H
#define MODEL_EHCI_H

#include <stdint.h>
#include <stdio.h>

#define MODEL_EHCI_MMIO_SIZE	0x400u
#define MODEL_EHCI_NPORT		8

/* device states (model_ehci_dev_state) */
#define MODEL_EHCI_DEV_NONE	(-1)	/* nothing attached */
#define MODEL_EHCI_DEV_POWERED	0	/* attached, never reset */
#define MODEL_EHCI_DEV_RESET	1	/* reset signalling in progress */
#define MODEL_EHCI_DEV_DEFAULT	2	/* address 0 */
#define MODEL_EHCI_DEV_ADDRESS	3
#define MODEL_EHCI_DEV_CONFIGURED	4

/* device speeds (model_ehci_dev_speed) */
#define MODEL_EHCI_SPEED_FS	0
#define MODEL_EHCI_SPEED_LS	1
#define MODEL_EHCI_SPEED_HS	2

/* host-side protocol violations, itemised (model_ehci_violation) */
enum {
	/* hand-off / registers */
	MODEL_EHCI_V_BIOS_OWNS,	/* operational register written while the
				   BIOS still owns the controller */
	MODEL_EHCI_V_BIOS_SEM,	/* OS wrote the BIOS semaphore byte */
	MODEL_EHCI_V_MMIO_WIDTH,	/* operational write not an aligned dword */
	MODEL_EHCI_V_REG,		/* write to an unmodelled register */
	MODEL_EHCI_V_HCRESET_RUN,	/* HCRESET while not halted (§2.3.1) */
	MODEL_EHCI_V_SCHED_ENABLE,	/* ASE/PSE changed while != ASS/PSS */
	MODEL_EHCI_V_LIST_WRITE,	/* list base written while that schedule
				   runs, FRINDEX written while running */
	MODEL_EHCI_V_DOORBELL_IDLE, /* IAAD rung, async schedule disabled */
	/* root ports */
	MODEL_EHCI_V_SHORT_RESET,	/* port reset held < 10 ms (ticks) */
	MODEL_EHCI_V_RESET_HALTED,	/* port reset while HCHalted (§2.3.9) */
	MODEL_EHCI_V_PORT_SEQ,	/* PR written 1 together with PE 1, or PR
				   on a companion-owned port */
	/* schedules */
	MODEL_EHCI_V_QH_WRITE,	/* software wrote a QH (dwords 1-11) whose
				   overlay holds an active qTD */
	MODEL_EHCI_V_QTD_WRITE,	/* software wrote the token of the qTD the
				   HC has active in an overlay */
	MODEL_EHCI_V_UNLINK_REUSE,	/* QH unlinked from the async ring changed
				   or freed before the IAA doorbell */
	MODEL_EHCI_V_NOT_HS,	/* QH with EPS != high speed whose Hub Addr is
				   0 or names a device that is not a hub (no
				   TT there) */
	MODEL_EHCI_V_SMASK0,	/* periodic QH, S-mask 0, active qTD */
	MODEL_EHCI_V_ASYNC_RING,	/* async ring: not exactly one H QH, a T
				   bit, or a non-QH link */
	MODEL_EHCI_V_PERIODIC_TYPE, /* siTD/FSTN in the periodic list */
	MODEL_EHCI_V_QTD_BAD,	/* PID 11, > 20 KiB, buffer past page 4,
				   QH Mult 0 / MPS 0 in use */
	/* USB devices */
	MODEL_EHCI_V_SETUP_BUSY,	/* SETUP while a control transfer was open */
	MODEL_EHCI_V_SETUP_BAD,	/* SETUP not 8 bytes / DATA1 / non-ep0 */
	MODEL_EHCI_V_TOGGLE_OUT,	/* host sent OUT data with the wrong toggle */
	MODEL_EHCI_V_TOGGLE_IN,	/* host expected the wrong toggle on IN */
	MODEL_EHCI_V_UNCONF_EP,	/* non-zero endpoint before SET_CONFIGURATION */
	MODEL_EHCI_V_NO_EP,	/* endpoint/direction the device does not have */
	MODEL_EHCI_V_COLLISION,	/* two enabled devices answer one address */
	MODEL_EHCI_V_CTRL_SEQ,	/* control stage out of sequence */
	MODEL_EHCI_V_STATUS_LEN,	/* non-zero-length control status stage */
	MODEL_EHCI_V_REQ_STATE,	/* request not allowed in the device state */
	MODEL_EHCI_V_OVERSIZE,	/* OUT packet larger than wMaxPacketSize */
	MODEL_EHCI_V_BAD_CBW,	/* BOT: CBW invalid (length/signature) */
	MODEL_EHCI_V_BOT_SEQ,	/* BOT: bulk OUT while the device wants IN */
	/* isochronous (iTD, §3.3 / §4.7.1) */
	MODEL_EHCI_V_ITD_EP,	/* iTD to a device / endpoint / direction that
				   has no isochronous endpoint (in its
				   current alt setting) */
	MODEL_EHCI_V_ITD_MULT,	/* iTD Mult 0 */
	MODEL_EHCI_V_ITD_LEN,	/* Length > Mult * MPS, Length > 3072, MPS 0
				   or > 1024 */
	MODEL_EHCI_V_ITD_PAGE,	/* PG / Offset / Length run past page 6 */
	MODEL_EHCI_V_P_OVERCOMMIT,	/* periodic schedule needs more than 6000
				   byte times in a microframe */
	/* split transactions and the high-speed hub */
	MODEL_EHCI_V_SPLIT_ROUTE,	/* split QH: Hub Addr / Port Number do not
				   name the hub and port the addressed FS/LS
				   device is behind */
	MODEL_EHCI_V_SPLIT_SPEED,	/* EPS does not match the device's speed
				   (FS vs LS, split to a HS device, HS QH to
				   a FS/LS device behind a hub) */
	MODEL_EHCI_V_SPLIT_CFLAG,	/* C flag 0 on a FS/LS control endpoint, or 1
				   on a non-control or high-speed endpoint */
	MODEL_EHCI_V_SPLIT_SMASK,	/* periodic split QH, S-mask not one bit */
	MODEL_EHCI_V_SPLIT_CMASK,	/* periodic split QH, C-mask cannot complete:
				   empty, a bit at or before the S-mask bit
				   (frame wrap: no FSTN here) or none in
				   Y+2..7 */
	MODEL_EHCI_V_SPLIT_STATE,	/* qTD queued on a split QH with SplitXState
				   1 (software must initialise it to 0) */
	MODEL_EHCI_V_ASYNC_SMASK,	/* async QH with a non-zero S-mask */
	MODEL_EHCI_V_TT_BUDGET,	/* periodic FS/LS load through one TT in a
				   frame > MODEL_EHCI_TT_FS_BUDGET */
	MODEL_EHCI_V_HUB_PORT,	/* hub port request with port 0 or > 4 */
	MODEL_EHCI_V_HUB_UNPOWERED, /* SetPortFeature(PORT_RESET) on an
				    unpowered hub port */
	MODEL_EHCI_V_N
};

/* the hand-off view (ehci_main.c) */
typedef struct {
	uint32_t	legsup, legctl;		/* 0 when no legacy capability */
	uint32_t	usbcmd, usbsts, usbintr, configflag;
	int		nports;
	uint32_t	portsc[16];	/* raw: CCS = a device is attached,
					   also on companion-owned ports */
	unsigned long	violations, hcresets, mmio_writes, cfg_writes;
	const char	*last_violation;
	int		mode;	/* 0 bios, 1 stuck, 2 chain, 3 free, 4 none */
} model_ehci_state_t;

/* power-on state per MODEL_EHCI_MODE; returns NULL (singleton) */
void *model_ehci_init(void);

/* PCI configuration 0x60..0x7F (legacy support capability) */
int model_ehci_cfg_claims(uint32_t off);
uint32_t model_ehci_cfg_read(uint32_t off, uint32_t width);
void model_ehci_cfg_write(uint32_t off, uint32_t width, uint32_t val);

/* BAR0 MMIO (MODEL_EHCI_MMIO_SIZE bytes) */
uint32_t model_ehci_mmio_read(uint32_t off, uint32_t width);
void model_ehci_mmio_write(uint32_t off, uint32_t width, uint32_t val);

/* DMA: bus -> VA arenas (anything outside is a host system error) */
void model_ehci_add_arena(uintptr_t va, uint32_t bus, uintptr_t size);
void model_ehci_del_arena(uintptr_t va);

/* one 1 ms frame (8 microframes, FRINDEX += 8 while running) */
void model_ehci_tick(void);
int model_ehci_irq_level(void);	/* USBSTS & USBINTR & 0x3F */

void model_ehci_state(model_ehci_state_t *s);
void model_ehci_dump(FILE *f);

/*
 * Devices; port 0..7.  attach returns 0, or -1 (bad port / occupied /
 * bad arguments).  A device on a companion-owned port (PortOwner 1) is
 * not seen through the EHCI's PORTSC.
 *   msc  high-speed BOT disk (ep0 64, bulk 0x81/0x02 512), image is
 *        blocks * 512 bytes, WRITE(10) writes into it
 *   int  high-speed vendor-class device with interrupt IN 0x81 (8 bytes,
 *        bInterval 4 = every 8 microframes); model_ehci_int_push queues
 *        a report (NAK while none)
 *   fs   a full-speed device: J on the lines, stays disabled after reset
 *   ls   a low-speed device: K on the lines (software must hand it over
 *        without a reset)
 * detach: disconnect (CCS 0, CSC, PE 0; a companion-owned port returns to
 * the EHCI only when CONFIGFLAG is 1, §4.2.2).
 */
int model_ehci_attach_msc(int port, uint8_t *image, uint32_t blocks);
int model_ehci_attach_int(int port);
int model_ehci_attach_fs(int port);
int model_ehci_attach_ls(int port);
void model_ehci_detach(int port);
int model_ehci_int_push(int port, const uint8_t report[8]);
int model_ehci_int_pending(int port);		/* queued reports, -1 */

/*
 * USB Video Class camera (uvc.c, linked separately) at high speed
 * on an EHCI-owned port 0..7: 0, or -1 (bad port / occupied / camera
 * model not linked in).  model_ehci_uvc gives the camera on a port (for
 * the model_uvc_* test hooks), NULL if there is none.  Detach as for
 * any device (model_ehci_detach frees the camera).  The camera's
 * isochronous IN endpoint is served by iTDs (one payload per microframe);
 * a payload the camera drops (model_uvc_fault_drop) is a Transaction
 * Error with Length 0.  Camera time: one microframe per executed EHCI
 * microframe, SOF = FRINDEX[13:3].
 */
struct model_uvc;
int model_ehci_attach_uvc(int port);
struct model_uvc *model_ehci_uvc(int port);

/* card reader: image NULL removes the medium (02/3A/00); else a new
   medium (image, blocks) arrives with UNIT ATTENTION 06/28/00 */
int model_ehci_msc_medium(int port, uint8_t *image, uint32_t blocks);
/* flaky card reader, on the BOT disk at (port, hport): hport -1 the disk
   on the root port itself, 0..3 a hub port (as model_ehci_stall_ep).
   ua != 0: UNIT ATTENTION 06/28/00 pending, reported once on the next
   command but INQUIRY / REQUEST SENSE (after a pending power-on or
   medium-change UA).  Then the next n_fail commands of the classes in
   `ops' (MODEL_MSC_NR_*) get CHECK CONDITION, sense sk/asc/ascq, nothing
   executed and no data: a data-in one is answered as any failed data-in
   command (bulk IN STALL, CSW status 1, residue dCBWDataTransferLength).
   Other commands run normally.  With no medium, 02/3A/00 as before and
   nothing of the arm is used.  A new arm replaces the old one; attach
   (also re-attach after unplug) clears it and zeroes the counters.
   0, or -1 (no BOT disk there).  Counters: commands failed / UAs
   reported by the arms (cumulative), 0 if no disk */
#ifndef MODEL_MSC_NR_READ
#define MODEL_MSC_NR_READ	0x1	/* READ(6), READ(10), READ(12), READ(16) */
#define MODEL_MSC_NR_CAP	0x2	/* READ CAPACITY(10), SERVICE ACTION IN(16)/
				   READ CAPACITY(16) */
#define MODEL_MSC_NR_TUR	0x4	/* TEST UNIT READY */
#endif
int model_ehci_msc_flaky(int port, int hport, int ua, unsigned n_fail,
			unsigned ops, uint8_t sk, uint8_t asc, uint8_t ascq);
unsigned long model_ehci_msc_flaky_failed(int port, int hport);
unsigned long model_ehci_msc_flaky_ua(int port, int hport);
/* power-on UNIT ATTENTION (06/29/00) reports */
unsigned long model_ehci_msc_ua_reported(int port);
int model_ehci_msc_prevent(int port);		/* PREVENT bit, -1 */

/* per-port device state, for tests (-1 if nothing attached) */
int model_ehci_dev_state(int port);
int model_ehci_dev_addr(int port);
int model_ehci_dev_config(int port);
int model_ehci_dev_speed(int port);
/* times software handed the port to its companion (PortOwner 0 -> 1) */
unsigned long model_ehci_released(int port);
/* port resets that completed (PR written 0, then the HC finished) */
unsigned long model_ehci_port_resets(int port);

/* hand-off test helpers (ehci_main.c): a device leaves or comes.
 * unplug with qemu set also clears PortOwner, as QEMU does on every
 * disconnect; plug attaches the kind last seen on the port (HS int
 * device by default).  lost_attach counts plugs onto an EHCI-owned port
 * of a halted EHCI (nobody sees them). */
void model_ehci_unplug(int port, int qemu);
void model_ehci_plug(int port);
unsigned long model_ehci_lost_attach(void);

/*
 * High-speed hub (USB 2.0 ch. 11), self-powered, single TT, with
 * MODEL_EHCI_HUB_NPORT downstream ports, on root port `port' (0..7).
 * Downstream ports are hport 0..3 here; on the bus (wIndex of the hub
 * class requests, the status-change bitmap) they are ports 1..4.  The
 * hub itself is seen through the root-port getters (model_ehci_dev_*).
 * Device descriptor bDeviceProtocol 1 (single TT); status-change endpoint
 * 0x81, interrupt, wMaxPacketSize 1, bInterval 12 (2^11 microframes);
 * hub descriptor wHubCharacteristics 0x0029 (individual power switching,
 * individual over-current, TT think time 16 FS bit times),
 * bPwrOn2PwrGood 50.  FS/LS devices behind it are reached only by split
 * transactions through its TT (QH EPS FS/LS, Hub Addr = the hub's address,
 * Port Number = 1..4); a high-speed device behind it is reached directly.
 * attach returns 0, or -1 (bad port / occupied / no hub / bad args).
 * model_ehci_detach on the hub's root port removes everything below.
 *   hub_attach_msc     full-speed BOT disk (ep0 64, bulk 0x81/0x02 64)
 *   hub_attach_hs_msc  high-speed BOT disk (as model_ehci_attach_msc)
 *   hub_attach_kbd     HID boot keyboard, low or full speed (ep0 8,
 *                      interrupt IN 0x81 8 bytes, bInterval 10); reports
 *                      queued 32 deep, NAK while none
 */
#define MODEL_EHCI_HUB_NPORT	4
#define MODEL_EHCI_TT_FS_BUDGET	1157	/* periodic FS byte times / frame */

int model_ehci_attach_hub(int port);
int model_ehci_hub_attach_msc(int port, int hport, uint8_t *image,
				uint32_t blocks);
int model_ehci_hub_attach_hs_msc(int port, int hport, uint8_t *image,
				   uint32_t blocks);
int model_ehci_hub_attach_kbd(int port, int hport, int low_speed);
void model_ehci_kbd_as_mouse(int on);
void model_ehci_hub_detach(int port, int hport);
/* queue a boot keyboard report; 0 ok, -1 no keyboard / queue full */
int model_ehci_hub_kbd_press(int port, int hport, const uint8_t report[8]);
int model_ehci_hub_kbd_pending(int port, int hport);	/* reports, -1 */
int model_ehci_hub_kbd_leds(int port, int hport);	/* SET_REPORT, -1 */
/* hub Configured: 1/0, or -1 if no hub on that root port */
int model_ehci_hub_configured(int port);
/* wPortStatus | wPortChange << 16 as GET_STATUS would return; -1 no hub */
long model_ehci_hub_port_status(int port, int hport);
/* SetPortFeature(PORT_RESET) requests that started a reset */
unsigned long model_ehci_hub_port_resets(int port, int hport);
/* downstream device state (-1 if no hub / nothing attached) */
int model_ehci_hub_dev_state(int port, int hport);
int model_ehci_hub_dev_addr(int port, int hport);
int model_ehci_hub_dev_config(int port, int hport);
int model_ehci_hub_dev_speed(int port, int hport);
unsigned long model_ehci_hub_msc_ua_reported(int port, int hport);

/*
 * Forced STALL.  port = root port, hport = -1 for the device on the root
 * port itself or 0..3 for a hub port; ep_addr = bEndpointAddress (0x81,
 * 0x02, ...; not endpoint 0).  After `skip' more successfully transferred
 * data packets on that endpoint (a BOT disk's CBW and CSW count too; a
 * NAK does not) the device halts it: that packet and
 * every later one gets STALL until CLEAR_FEATURE(ENDPOINT_HALT), which
 * clears the halt and resets the endpoint's toggle to DATA0.  A BOT disk
 * halted in its data stage goes to its status stage: the CSW (read after
 * the halt is cleared) has bCSWStatus 1 and dCSWDataResidue = dCBW-
 * DataTransferLength - bytes transferred, sense ABORTED COMMAND 0B/00/00.
 * Returns 0, or -1 (no such device / endpoint).
 */
int model_ehci_stall_ep(int port, int hport, int ep_addr, int skip);
unsigned long model_ehci_stalls_given(int port, int hport);
unsigned long model_ehci_halts_cleared(int port, int hport);

/*
 * TT fault injection: each kind applies to the next `count' opportunities
 * (count 0 cancels).
 *   SSPLIT_NAK  a non-periodic start-split is NAKed (TT buffers busy)
 *   NYET        a complete-split whose result is ready answers NYET
 *               (the result stays in the TT)
 *   ERR         a downstream FS/LS transaction fails (the device never
 *               sees it); its complete-split answers ERR
 *   MISSED      the HC misses a periodic complete-split microframe (a
 *               host hold-off); the HC then finds the gap (C-prog-mask /
 *               FrameTag), sets Missed Micro-Frame and restarts the split
 */
enum {
	MODEL_EHCI_TT_F_SSPLIT_NAK,
	MODEL_EHCI_TT_F_NYET,
	MODEL_EHCI_TT_F_ERR,
	MODEL_EHCI_TT_F_MISSED,
	MODEL_EHCI_TT_F_N
};
void model_ehci_tt_fault(int kind, int count);

/* TT / split counters (model_ehci_tt_count), summed over all hubs */
enum {
	MODEL_EHCI_TT_SSPLIT,	/* start-splits issued by the HC */
	MODEL_EHCI_TT_CSPLIT,	/* complete-splits issued */
	MODEL_EHCI_TT_SSPLIT_NAK,	/* start-splits NAKed by a TT */
	MODEL_EHCI_TT_NYET,	/* complete-splits answered NYET */
	MODEL_EHCI_TT_ERR,		/* complete-splits answered ERR */
	MODEL_EHCI_TT_NORESP,	/* split tokens nobody answered */
	MODEL_EHCI_TT_MISSED,	/* Missed Micro-Frame set by the HC */
	MODEL_EHCI_TT_DOWNSTREAM,	/* FS/LS transactions run by a TT */
	MODEL_EHCI_TT_CLEAR,	/* CLEAR_TT_BUFFER requests */
	MODEL_EHCI_TT_RESET,	/* RESET_TT requests */
	MODEL_EHCI_TT_GET_STATE,	/* GET_TT_STATE requests */
	MODEL_EHCI_TT_STOP,	/* STOP_TT requests */
	MODEL_EHCI_TT_N
};
unsigned long model_ehci_tt_count(int what);

/* counters */
unsigned long model_ehci_violations(void);	/* sum of all kinds */
unsigned long model_ehci_violation(int kind);
const char *model_ehci_violation_name(int kind);
unsigned long model_ehci_suspicious(void);	/* odd but legal accesses */
unsigned long model_ehci_host_errors(void);	/* bad DMA (HSE) */
unsigned long model_ehci_microframes(void);	/* executed while running */
unsigned long model_ehci_iaa(void);		/* doorbells answered */
unsigned long model_ehci_zero(void);
unsigned long model_ehci_itd_txns(void);	/* iTD transactions executed */
unsigned long model_ehci_isoc_bytes(void);	/* isochronous bytes moved */

#endif /* MODEL_EHCI_H */
