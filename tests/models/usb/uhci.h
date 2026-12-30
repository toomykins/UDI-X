/*
 * tests/models/usb/uhci.h -- interface of the host-side Intel UHCI
 * (USB 1.1 host controller) model with emulated USB devices on its two
 * root ports, optionally behind an emulated full-speed hub.  See
 * uhci.c for what is modelled and the ASSUMED choices.
 *
 * Written from public specifications only (UHCI Design Guide 1.1, USB 2.0
 * ch. 5/8/9/11, USB MSC Bulk-Only Transport 1.0, SCSI SPC/SBC, HID 1.11,
 * USB Video Class 1.1, Bluetooth Core Specification HCI functional spec
 * and USB transport layer, USB DFU 1.1 for one descriptor).
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#ifndef MODEL_UHCI_H
#define MODEL_UHCI_H

#include <stdint.h>
#include <stdio.h>

#define MODEL_UHCI_IO_SIZE		32	/* BAR4 I/O window */
#define MODEL_UHCI_NPORT		2
#define MODEL_UHCI_HUB_NPORT	4	/* downstream ports of the emulated hub */

/* device states (model_uhci_dev_state) */
#define MODEL_UHCI_DEV_NONE	(-1)	/* nothing attached */
#define MODEL_UHCI_DEV_POWERED	0	/* attached, never reset */
#define MODEL_UHCI_DEV_RESET	1	/* reset signalling in progress */
#define MODEL_UHCI_DEV_DEFAULT	2	/* address 0 */
#define MODEL_UHCI_DEV_ADDRESS	3
#define MODEL_UHCI_DEV_CONFIGURED	4

/* host-side protocol violations, itemised (model_uhci_violation) */
enum {
	MODEL_UHCI_V_SETUP_BUSY,	/* SETUP while a control transfer was open */
	MODEL_UHCI_V_SETUP_BAD,	/* SETUP not 8 bytes / DATA1 / non-ep0 */
	MODEL_UHCI_V_TOGGLE_OUT,	/* host sent OUT data with the wrong toggle */
	MODEL_UHCI_V_TOGGLE_IN,	/* host expected the wrong toggle on IN */
	MODEL_UHCI_V_UNCONF_EP,	/* non-zero endpoint before SET_CONFIGURATION */
	MODEL_UHCI_V_NO_EP,	/* endpoint/direction the device does not have */
	MODEL_UHCI_V_LS_NO_LSBIT,	/* low-speed device addressed without TD LS */
	MODEL_UHCI_V_LSBIT_FS,	/* full-speed device addressed with TD LS */
	MODEL_UHCI_V_COLLISION,	/* two enabled devices answer one address */
	MODEL_UHCI_V_CTRL_SEQ,	/* control stage out of sequence */
	MODEL_UHCI_V_STATUS_LEN,	/* non-zero-length control status stage */
	MODEL_UHCI_V_REQ_STATE,	/* request not allowed in the device state */
	MODEL_UHCI_V_OVERSIZE,	/* OUT packet larger than wMaxPacketSize */
	MODEL_UHCI_V_SHORT_RESET,	/* port reset held < 10 ms (ticks) */
	MODEL_UHCI_V_BAD_CBW,	/* BOT: CBW invalid (length/signature) */
	MODEL_UHCI_V_BOT_SEQ,	/* BOT: bulk OUT while the device wants IN */
	MODEL_UHCI_V_ISO,		/* isochronous TD to a device without an
				   isochronous endpoint (in its current alt
				   setting) of that number and direction */
	MODEL_UHCI_V_HUB_PORT,	/* hub port request with port 0 or > 4 */
	MODEL_UHCI_V_HUB_UNPOWERED, /* SetPortFeature(PORT_RESET) on an
				    unpowered hub port */
	MODEL_UHCI_V_FRAME_BUDGET,	/* a frame's isochronous + interrupt
				   transactions exceed 90 % of the frame */
	MODEL_UHCI_V_BT_CREDIT,	/* BT: HCI command sent with no command
				   credit (previous Complete/Status not yet
				   delivered) */
	MODEL_UHCI_V_BT_CMD_LEN,	/* BT: malformed HCI command (wLength or data
				   stage != 3 + Parameter_Total_Length, < 3 or
				   > 258 bytes, wrong parameter length for a
				   known command) */
	MODEL_UHCI_V_BT_ACL_FLOW,	/* BT: more ACL packets outstanding than
				   HC_Total_Num_ACL_Data_Packets */
	MODEL_UHCI_V_BT_ACL_SIZE,	/* BT: ACL data length > HC_ACL_Data_Packet_
				   Length */
	MODEL_UHCI_V_BT_ACL_FRAME,	/* BT: bulk OUT transfer ended before the ACL
				   header's length, or carried bytes past it */
	MODEL_UHCI_V_N
};

/* power-on state; returns NULL (no handle; the model is a singleton) */
void *model_uhci_init(void);

/* BAR4 I/O, width 1, 2 or 4 bytes */
uint32_t model_uhci_io_read(uint32_t off, uint32_t width);
void model_uhci_io_write(uint32_t off, uint32_t width, uint32_t val);

/* PCI config 0xC0 (LEGSUP), forwarded by the harness */
uint16_t model_uhci_legsup_read(void);
void model_uhci_legsup_write(uint16_t v);

/* DMA: bus -> VA arenas; PCI command bus-master enable */
void model_uhci_add_arena(uintptr_t va, uint32_t bus, uintptr_t size);
void model_uhci_del_arena(uintptr_t va);
void model_uhci_set_bus_master(int on);

/* one 1 ms frame */
void model_uhci_tick(void);
int model_uhci_irq_level(void);

/* devices; port is 0 or 1; attach returns 0, or -1 (bad port / occupied) */
int model_uhci_attach_kbd(int port, int low_speed);
int model_uhci_attach_msc(int port, uint8_t *image, uint32_t blocks);
void model_uhci_detach(int port);
/* queue a boot keyboard report; 0 ok, -1 no keyboard / queue full */
int model_uhci_kbd_press(int port, const uint8_t report[8]);

/* counters */
unsigned long model_uhci_suspicious(void);	/* odd register accesses */
unsigned long model_uhci_violations(void);	/* sum of all kinds */
unsigned long model_uhci_violation(int kind);
const char *model_uhci_violation_name(int kind);
unsigned long model_uhci_host_errors(void);	/* bad DMA + process errors */
unsigned long model_uhci_no_master(void);	/* frames skipped, BM off */
unsigned long model_uhci_schedule_loops(void);
unsigned long model_uhci_frames(void);	/* frames executed */
unsigned long model_uhci_isoc_tds(void);	/* isoc TDs executed */
unsigned long model_uhci_isoc_bytes(void);	/* isoc bytes moved */

/*
 * USB Video Class camera (uvc.c, linked separately) at full speed
 * on root port 0 or 1: 0, or -1 (bad port / occupied / camera model not
 * linked in).  model_uhci_uvc gives the camera on a root port (for the
 * model_uvc_* test hooks), NULL if there is none.  Detach with
 * model_uhci_detach (frees the camera).  Its isochronous IN endpoint is
 * served by isochronous TDs (IOS), one payload per frame; a payload the
 * camera drops (model_uvc_fault_drop) is a CRC/Time Out error with
 * ActLen 0x7FF (nothing received).  Camera time: 8 microframes per tick,
 * SOF = FRNUM[10:0].
 */
struct model_uvc;
int model_uhci_attach_uvc(int port);
struct model_uvc *model_uhci_uvc(int port);

/*
 * Emulated full-speed, self-powered hub (USB 2.0 ch. 11) with
 * MODEL_UHCI_HUB_NPORT downstream ports, on root port `port' (0 or 1).
 * Downstream ports are numbered hport 0..3 here; on the bus (wIndex of the
 * hub class requests, status-change bitmap) they are ports 1..4.  The hub
 * itself is visible through the per-port getters below like any root
 * device.  attach returns 0, or -1 (bad port / occupied / no hub).
 * Detaching the hub (model_uhci_detach) removes everything below it.
 */
int model_uhci_attach_hub(int port);
int model_uhci_hub_attach_kbd(int port, int hport, int low_speed);
int model_uhci_hub_attach_msc(int port, int hport, uint8_t *image,
				uint32_t blocks);
void model_uhci_hub_detach(int port, int hport);
int model_uhci_hub_kbd_press(int port, int hport, const uint8_t report[8]);
/* hub state: 1/0, or -1 if no hub on that root port */
int model_uhci_hub_configured(int port);
int model_uhci_hub_port_power(int port, int hport);
/* wPortStatus | wPortChange << 16 as GET_STATUS would return; -1 no hub */
long model_uhci_hub_port_status(int port, int hport);
/* SetPortFeature(PORT_RESET) requests that started a reset */
unsigned long model_uhci_hub_port_resets(int port, int hport);
/* downstream device state (-1 if no hub / nothing attached) */
int model_uhci_hub_dev_state(int port, int hport);
int model_uhci_hub_dev_addr(int port, int hport);
int model_uhci_hub_dev_config(int port, int hport);
unsigned long model_uhci_hub_msc_ua_reported(int port, int hport);

/* per-port device state, for tests (-1 if nothing attached) */
int model_uhci_dev_state(int port);
int model_uhci_dev_addr(int port);
int model_uhci_dev_config(int port);
int model_uhci_kbd_leds(int port);		/* last SET_REPORT byte */
int model_uhci_kbd_protocol(int port);	/* 0 boot, 1 report */
int model_uhci_kbd_idle(int port);		/* SET_IDLE duration */
int model_uhci_kbd_pending(int port);		/* queued reports */
int model_uhci_msc_prevent(int port);		/* PREVENT bit */
/* power-on UNIT ATTENTION (06/29/00) reports: 1 once the host met it */
unsigned long model_uhci_msc_ua_reported(int port);
/* card reader: image NULL removes the medium (02/3A/00); else a new
   medium (image, blocks) arrives with UNIT ATTENTION 06/28/00 */
int model_uhci_msc_medium(int port, uint8_t *image, uint32_t blocks);
/* flaky card reader, on the BOT disk at (port, hport): hport MODEL_UHCI_ROOT
   the disk on the root port itself, else the hub port 0..3.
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
int model_uhci_msc_flaky(int port, int hport, int ua, unsigned n_fail,
			unsigned ops, uint8_t sk, uint8_t asc, uint8_t ascq);
unsigned long model_uhci_msc_flaky_failed(int port, int hport);
unsigned long model_uhci_msc_flaky_ua(int port, int hport);
/* the HC disables a port under its device (PEDC; device unreachable) */
int model_uhci_port_disable(int port);
int model_uhci_hub_msc_medium(int port, int hport, uint8_t *image,
				uint32_t blocks);
/* a disk behind the hub answers INQUIRY with this product id (<= 16
   characters) instead of "UHCI BOT DISK" */
int model_uhci_hub_msc_product(int port, int hport, const char *product);

/*
 * HID boot devices (HID 1.11), on a root port or behind the hub.  Every
 * hook names the device by (port, hport): hport MODEL_UHCI_ROOT for the
 * device on root port `port' itself, else the hub's downstream port 0..3.
 *
 *   keyboard  interface 3/1/1, interrupt IN 0x81, wMaxPacketSize 8,
 *             bInterval 10; 8-byte boot report (HID 1.11 appendix B.1),
 *             1-byte LED output report; default idle 125 (500 ms)
 *   mouse     interface 3/1/2, interrupt IN 0x81, wMaxPacketSize 4,
 *             bInterval 10; 4-byte report in both protocols: buttons
 *             (bits 0..2: left, right, middle), X, Y, wheel (signed
 *             relative); the first 3 bytes are the boot report of
 *             appendix B.2; no output report; default idle 0
 *
 * Both answer GET_DESCRIPTOR HID (0x21) / report (0x22), GET/SET_PROTOCOL,
 * GET/SET_IDLE, GET_REPORT (input; keyboard also output); SET_REPORT
 * (output) on the keyboard only.  Bus reset returns them to report
 * protocol, the default idle, LEDs 0 and an empty report queue.
 *
 * Interrupt IN: a queued report is sent at once (oldest first, each
 * once); with none queued the endpoint NAKs, unless the idle rate is
 * non-zero and idle * 4 frames (ms) have passed since the last report,
 * when the current report is repeated (a mouse's with X/Y/wheel 0).
 */
#define MODEL_UHCI_ROOT		(-1)
#define MODEL_UHCI_HID_KBD		1
#define MODEL_UHCI_HID_MOUSE	2

/* plug a MODEL_UHCI_HID_KBD/_MOUSE in; 0, or -1 (bad place / occupied /
   no hub / bad kind).  A root-port device shows a connect change */
int model_uhci_hid_attach(int port, int hport, int kind, int low_speed);
/* unplug; -1 if no HID device there */
int model_uhci_hid_detach(int port, int hport);
/* MODEL_UHCI_HID_KBD/_MOUSE, or -1 */
int model_uhci_hid_kind(int port, int hport);
/* queue a raw input report: len 8 (keyboard) or 4 (mouse); it is also the
   current report from now on (GET_REPORT, idle repeats).  Remote wakeup
   as for model_uhci_kbd_press.  0, or -1 (no device / wrong length /
   queue full: 32 reports) */
int model_uhci_hid_report(int port, int hport, const uint8_t *report,
			    unsigned len);
/* last SET_REPORT(output) byte (keyboard LEDs: bit 0 Num, 1 Caps,
   2 Scroll, 3 Compose, 4 Kana); 0 after reset; -1 not a keyboard */
int model_uhci_hid_leds(int port, int hport);
/* current protocol (0 boot, 1 report), idle rate (4 ms units, 0 =
   only on change), reports queued, interrupt IN halted (1/0); -1 none */
int model_uhci_hid_protocol(int port, int hport);
int model_uhci_hid_idle(int port, int hport);
int model_uhci_hid_pending(int port, int hport);
int model_uhci_hid_halted(int port, int hport);
/* halt the interrupt IN endpoint now: every IN gets STALL until the host
   sends CLEAR_FEATURE(ENDPOINT_HALT, 0x81) (data toggle back to DATA0;
   GET_STATUS shows the halt meanwhile; queued reports are kept).  Also
   cleared by bus reset, SET_CONFIGURATION, SET_INTERFACE.  0, or -1 */
int model_uhci_hid_stall(int port, int hport);
/* counters (0 if no device) */
#define MODEL_UHCI_HID_SENT		0	/* queued reports delivered */
#define MODEL_UHCI_HID_REPEATS		1	/* idle repeats delivered */
#define MODEL_UHCI_HID_SET_REPORTS		2	/* SET_REPORT data stages */
#define MODEL_UHCI_HID_FORCED_STALLS	3	/* model_uhci_hid_stall */
#define MODEL_UHCI_HID_CLEAR_HALTS		4	/* CLEAR_FEATURE(HALT), ep != 0 */
unsigned long model_uhci_hid_count(int port, int hport, int what);

/*
 * USB Bluetooth HCI controller (Bluetooth Core Specification: HCI
 * functional spec, USB transport layer), modelled on a 2.0+EDR Broadcom
 * module (USB 0b05:b700), full speed only, on a root port or behind the
 * hub (port, hport as for the HID hooks).
 *
 *   device    class E0/01/01, bMaxPacketSize0 64, one configuration
 *   intf 0    E0/01/01: interrupt IN 0x81 (16, bInterval 1) HCI events,
 *             bulk IN 0x82 / OUT 0x02 (64) ACL data
 *   intf 1    E0/01/01, alt 0..5: isochronous IN 0x83 / OUT 0x03,
 *             wMaxPacketSize 0, 9, 17, 25, 33, 49 (no data is moved)
 *   intf 2    DFU FE/01/01, no endpoints, DFU functional descriptor
 *
 * HCI commands: class request bmRequestType 0x20, data stage = command
 * packet; executed when the control status stage completes.  Answered:
 * HCI_Reset, Read_Local_Version_Information, Read_Buffer_Size,
 * Read_BD_ADDR, Read_Local_Name; anything else gets Command Status with
 * Unknown HCI Command (0x01) (or Command Complete, see set_unknown_cc).
 * Events on 0x81 in 16-byte packets; ACL on 0x02 is looped back on 0x82
 * with a Number_Of_Completed_Packets event per packet.
 */
#define MODEL_UHCI_BT_VID			0x0b05
#define MODEL_UHCI_BT_PID			0xb700
#define MODEL_UHCI_BT_BCD_DEVICE		0x0100
#define MODEL_UHCI_BT_NUM_CMD_PKTS		1	/* Num_HCI_Command_Packets */
#define MODEL_UHCI_BT_HCI_VERSION		3	/* Bluetooth 2.0+EDR */
#define MODEL_UHCI_BT_HCI_REVISION		0x01A5
#define MODEL_UHCI_BT_LMP_VERSION		3
#define MODEL_UHCI_BT_MANUFACTURER		15	/* Broadcom */
#define MODEL_UHCI_BT_LMP_SUBVERSION	0x420E
#define MODEL_UHCI_BT_ACL_LEN		1021	/* HC_ACL_Data_Packet_Length */
#define MODEL_UHCI_BT_SCO_LEN		64	/* HC_Synchronous_Data_Packet_Length */
#define MODEL_UHCI_BT_ACL_NUM		8	/* HC_Total_Num_ACL_Data_Packets */
#define MODEL_UHCI_BT_SCO_NUM		8	/* HC_Total_Num_Synchronous_... */
/* default BD_ADDR 11:22:33:44:55:66, in wire (little-endian) order */
#define MODEL_UHCI_BT_BDADDR		{ 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 }
#define MODEL_UHCI_BT_LOCAL_NAME		"UX UHCI model BT"
#define MODEL_UHCI_BT_EVT_MPS		16	/* interrupt IN wMaxPacketSize */
#define MODEL_UHCI_BT_ACL_MPS		64	/* bulk wMaxPacketSize */
#define MODEL_UHCI_BT_EVQ			32	/* events queued, at most */
#define MODEL_UHCI_BT_ACLQ			16	/* inbound ACL packets queued */
#define MODEL_UHCI_BT_INJECT_ACL_MAX	2052	/* bytes per injected ACL pkt */

/* plug in / unplug; 0, or -1 (bad place / occupied / no hub / none) */
int model_uhci_bt_attach(int port, int hport);
int model_uhci_bt_detach(int port, int hport);
/* BD_ADDR for Read_BD_ADDR, 6 bytes in wire order; kept over resets */
int model_uhci_bt_set_bdaddr(int port, int hport, const uint8_t addr[6]);
/* queue a raw event (2-byte header included, 2..257 bytes) or a raw
   inbound ACL packet (4-byte header included, 1..INJECT_ACL_MAX bytes);
   not validated.  0, or -1 (no device / bad length / queue full) */
int model_uhci_bt_inject_event(int port, int hport, const uint8_t *pkt,
				 unsigned len);
int model_uhci_bt_inject_acl(int port, int hport, const uint8_t *pkt,
			       unsigned len);
/* switches (kept over bus reset and HCI_Reset; defaults after attach):
   evt_zlp   ZLP after an event whose length is a multiple of 16 (off)
   acl_zlp   ZLP after an inbound ACL packet, length multiple of 64 (on)
   loopback  echo host ACL packets on bulk IN (on)
   powerup   Command Complete, opcode 0x0000, after every bus reset (off)
   unknown_cc  unknown opcodes get Command Complete, not Status (off) */
int model_uhci_bt_set_evt_zlp(int port, int hport, int on);
int model_uhci_bt_set_acl_zlp(int port, int hport, int on);
int model_uhci_bt_set_loopback(int port, int hport, int on);
int model_uhci_bt_set_powerup_event(int port, int hport, int on);
int model_uhci_bt_set_unknown_cc(int port, int hport, int on);
/* length of the last HCI command packet (copied, up to max), or -1 */
int model_uhci_bt_last_cmd(int port, int hport, uint8_t *buf,
			     unsigned max);
/* current alternate setting of interface intfc (0..2), or -1 */
int model_uhci_bt_alt(int port, int hport, int intfc);
/* command credits the host holds now; ACL packets outstanding (sent, not
   yet reported by a delivered Number_Of_Completed_Packets); events and
   inbound ACL packets queued; -1 if no device */
int model_uhci_bt_credits(int port, int hport);
int model_uhci_bt_outstanding(int port, int hport);
int model_uhci_bt_pending_events(int port, int hport);
int model_uhci_bt_pending_acl(int port, int hport);
/* counters (0 if no device) */
#define MODEL_UHCI_BT_COMMANDS	0	/* HCI commands executed */
#define MODEL_UHCI_BT_RESETS	1	/* HCI_Reset */
#define MODEL_UHCI_BT_UNKNOWN	2	/* unknown opcodes */
#define MODEL_UHCI_BT_EVENTS	3	/* whole events delivered */
#define MODEL_UHCI_BT_ACL_RX	4	/* ACL packets received from the host */
#define MODEL_UHCI_BT_ACL_TX	5	/* ACL packets delivered to the host */
#define MODEL_UHCI_BT_ACL_RX_BYTES	6	/* incl. the 4-byte headers */
#define MODEL_UHCI_BT_ACL_TX_BYTES	7	/* incl. the 4-byte headers */
#define MODEL_UHCI_BT_ZLP_RX	8	/* ZLPs on bulk OUT between packets */
#define MODEL_UHCI_BT_IN_DROPS	9	/* inbound ACL queue overflow (incl.
					   a failed inject_acl) */
#define MODEL_UHCI_BT_CREDIT_VIOL	10	/* = violation BT_CREDIT */
#define MODEL_UHCI_BT_FLOW_VIOL	11	/* = violation BT_ACL_FLOW */
#define MODEL_UHCI_BT_OVERSIZE	12	/* = violation BT_ACL_SIZE */
#define MODEL_UHCI_BT_MALFORMED	13	/* = violation BT_CMD_LEN */
#define MODEL_UHCI_BT_ODDITIES	14	/* accepted oddities: command to the
					   interface (0x21), or bRequest /
					   wValue / wIndex not 0 */
#define MODEL_UHCI_BT_EVT_DROPS	15	/* event queue overflow (incl. a
					   failed inject_event) */
#define MODEL_UHCI_BT_FRAMING	16	/* = violation BT_ACL_FRAME */
#define MODEL_UHCI_BT_EVT_ZLP_TX	17	/* ZLPs sent on the interrupt IN */
#define MODEL_UHCI_BT_ACL_ZLP_TX	18	/* ZLPs sent on the bulk IN */
#define MODEL_UHCI_BT_NCOUNT	19
unsigned long model_uhci_bt_count(int port, int hport, int what);

void model_uhci_dump(FILE *f);

#endif /* MODEL_UHCI_H */
