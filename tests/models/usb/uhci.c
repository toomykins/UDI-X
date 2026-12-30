/*
 * tests/models/usb/uhci.c -- a register-level model of an Intel UHCI
 * USB host controller (PIIX-style, I/O BAR4) with emulated USB devices on
 * its two root ports, for the Linux host harness.
 *
 * INDEPENDENT CHECK: written only from public specifications -- Intel
 * "Universal Host Controller Interface (UHCI) Design Guide" rev 1.1; USB
 * 2.0 ch. 5, ch. 8 (protocol), ch. 9 (device framework), ch. 11 (hub); USB
 * Video Class 1.1 (the camera itself lives in uvc.c); USB Mass
 * Storage Class
 * Bulk-Only Transport 1.0; SCSI SPC/SBC basics; HID 1.11 (boot keyboard and
 * boot mouse); Bluetooth Core Specification (2.0+EDR .. 5.x): the HCI
 * functional specification (packet formats, Command Complete / Command
 * Status / Number Of Completed Packets, HCI_Reset, Read_BD_ADDR,
 * Read_Local_Version_Information, Read_Buffer_Size, Read_Local_Name, error
 * codes) and the USB transport layer; USB DFU 1.1 (one descriptor only).
 * No driver or emulator source was read.  Where the specs leave freedom
 * the model picks one behaviour and marks it ASSUMED.
 *
 * What is modelled:
 *   I/O    USBCMD/USBSTS/USBINTR/FRNUM (16 bit), FRBASEADD (32), SOFMOD
 *          (8), PORTSC1/2 (16).  Any other width or offset is counted as
 *          "suspicious", reads return all ones of the access width and
 *          writes are dropped.
 *   CMD    RS, HCRESET (self-clearing), GRESET (held while set), EGSM,
 *          FGR, SWDBG (one transaction then RS clears), CF, MAXP (stored).
 *   STS    USBINT, ERROR INT, RESUME DETECT, HSE, HC PROCESS ERROR (W1C),
 *          HCHALTED.
 *   INTR   timeout/CRC, resume, IOC, short packet enables; interrupt line =
 *          enabled causes, HSE and HC process error always, gated by
 *          LEGSUP.USBPIRQDEN (bit 13, the PCI routing enable).
 *   PORTSC CCS/CSC, PED/PEDC, line status, resume detect, bit 7 reads 1,
 *          LSDA, port reset (software-timed), suspend.  CSC/PEDC are W1C.
 *   Sched. frame list (1024 entries at FRBASEADD, FRNUM[9:0] index), QH
 *          horizontal/element links, TD link (T/Q/Vf), TD control/status
 *          (ActLen n-1, status bits, IOC, IOS, LS, C_ERR, SPD), token (PID,
 *          address, endpoint, toggle, MaxLen n-1 with 0x7FF = 0), buffer.
 *          Queue advance on success, depth-first on Vf, stop on NAK/error,
 *          short packet with SPD retires the TD without advancing the QH.
 *          Isochronous TDs (IOS, DG 3.2.2) wherever the frame's list
 *          reaches them: one transaction, no retry, Active cleared,
 *          ActLen and error status written, IOC; the link is followed.
 *   Time   one frame per model_uhci_tick() (1 ms), ~1500 byte-times of
 *          bus budget per frame; low speed costs 8x.
 *   DMA    bus addresses through registered arenas; anything outside is a
 *          master abort -> HOST SYSTEM ERROR, controller halts.
 *   USB    devices answer only when on an enabled, reset, non-suspended
 *          port, at their own address, at their own speed; standard
 *          requests, toggles, halts; HID boot keyboard and boot mouse
 *          (class requests, idle repeats); BOT mass storage; a UVC
 *          camera (uvc.c) with an isochronous IN endpoint.
 *   Hub    full-speed, self-powered hub, 4 downstream ports, on a root
 *          port: device/config/hub descriptors, GetHubStatus,
 *          GetPortStatus, Set/ClearPortFeature (PORT_ENABLE, PORT_SUSPEND,
 *          PORT_RESET, PORT_POWER, C_PORT_*), ClearHubFeature, status
 *          change endpoint 0x81.  A downstream device answers only when the
 *          hub is reachable (its root port enabled, not reset or
 *          suspended), configured, and the downstream port is powered,
 *          enabled, not in reset and not suspended.  Low-speed devices
 *          behind the hub are reached by TDs with LS set (the HC sends
 *          PRE); the LS/FS violations work as on the root ports.
 *   BT     a full-speed USB Bluetooth HCI controller (class E0/01/01,
 *          0b05:b700, a 2.0+EDR Broadcom module): interface 0 with
 *          interrupt IN 0x81 (16) for events and bulk 0x82/0x02 (64) for
 *          ACL; interface 1 with isochronous 0x83/0x03 in alt settings 0..5
 *          (0/9/17/25/33/49 bytes, no data moved); interface 2 DFU
 *          (FE/01/01, functional descriptor only).  HCI commands as class
 *          requests on ep0; HCI_Reset, Read_Local_Version_Information,
 *          Read_Buffer_Size, Read_BD_ADDR, Read_Local_Name answered with
 *          Command Complete, anything else is an unknown command;
 *          command credits; events in 16-byte interrupt packets; ACL
 *          reassembly by header length, loopback echo plus
 *          Number_Of_Completed_Packets; ACL flow control accounting; test
 *          hooks to inject raw events and raw inbound ACL packets.
 *
 * ASSUMED (spec leaves freedom or the model has to pick):
 *   - HCRESET reads back as 1 once (first read of USBCMD, or until the next
 *     tick), then 0.  It resets USBCMD, USBSTS, USBINTR, FRNUM, SOFMOD and
 *     PORTSC bits [8,3:0]: ports are disabled, change bits cleared, and
 *     every attached device is re-detected (CSC = 1).  FRBASEADD is kept.
 *     Devices are NOT reset (no USB reset is signalled), but the port must
 *     be reset again before it can be enabled.
 *   - GRESET: on 0->1 all registers return to power-on values and every
 *     device sees bus reset; while held the controller does nothing and
 *     other register writes are dropped (suspicious); on 1->0 attached
 *     devices are in the Default state and are re-detected (CSC = 1).  Ports
 *     still need a port reset before they can be enabled.
 *   - HCHALTED is computed, not stored: writing 1 to it does nothing.  When
 *     RS is cleared, HCHALTED becomes 1 at the next frame boundary (next
 *     tick), and that frame is not executed.  Setting RS clears it at once.
 *   - FRNUM writes while running are dropped (suspicious).  FRBASEADD low
 *     12 bits read 0 (writing them non-zero is suspicious).  Setting EGSM
 *     together with RS is suspicious.  Reserved-bit writes are suspicious.
 *   - Bus master off: the frame is skipped (no DMA), FRNUM still advances,
 *     counted as no_master.  Bus master is off after init.
 *   - Status written back is that of the last attempt: a retried error
 *     leaves Active plus its error bit; success clears all error bits.
 *     NAK leaves Active | NAK.  ActLen of an attempt that moved no data is
 *     0x7FF.  C_ERR is decremented only on timeout/CRC errors; stall and
 *     babble retire the TD at once (with Stalled set).  Retiring with an
 *     error raises ERROR INT; IOC raises USBINT on any retirement.
 *   - Received data longer than the TD's MaxLen is babble (Stalled|Babble,
 *     no handshake, first MaxLen bytes are not stored).
 *   - IN data with a toggle other than the TD's D bit: the HC ACKs and
 *     discards (USB 8.6), the TD stays Active with no status change; the
 *     data is lost, counted as violation TOGGLE_IN.
 *   - OUT/SETUP data with the wrong toggle: the device ACKs and discards;
 *     the TD completes normally (that is what a host sees), counted as
 *     violation TOGGLE_OUT.
 *   - Isochronous TDs are executed once (in the frame whose list reaches
 *     them while Active) and retired, budget or not.  IN to the camera's
 *     isochronous endpoint (current alt): its payload is stored, ActLen =
 *     bytes - 1 (0x7FF for a zero-length one); no answer (a dropped
 *     payload) -> CRC/Time Out, ActLen 0x7FF; more than MaxLen -> Babble
 *     | Stalled, nothing stored.  IN to anything else: CRC/Time Out
 *     (nobody answers).  OUT completes with ActLen = MaxLen (no
 *     handshake).  An isochronous TD to a device that has no isochronous
 *     endpoint of that number and direction in its current alt setting
 *     is violation ISO.  Isochronous errors raise ERROR INT; IOC raises
 *     USBINT.  The D bit and C_ERR are ignored.  Counted (isoc_tds,
 *     isoc_bytes).
 *   - FS periodic budget: the bytes + 16 of every isochronous TD and of
 *     every transaction to an interrupt endpoint (HID / hub status
 *     change; 8x for low speed) are summed per frame; above 1350 byte
 *     times (90 % of 1500) the frame counts violation FRAME_BUDGET once.
 *   - A QH whose element link has Q set: the HC continues at that QH (no
 *     return to the outer QH's horizontal link).  Counted (nested).
 *   - Cycle handling: revisiting a QH with no transaction since its last
 *     visit in the same frame ends the frame quietly (the bandwidth
 *     reclamation loop going idle).  More than 4096 schedule elements in one
 *     frame stops the frame and counts schedule_loops.  Productive loops end
 *     when the byte budget runs out.  A TD that does not fit in the
 *     remaining budget ends the frame (it is retried next frame).
 *   - Port enable is honoured only after a port reset completed with a
 *     device present (cleared again on disconnect, HCRESET and GRESET).
 *     Port reset held < 10 ticks is counted as a violation (USB 7.1.7.5).
 *   - Remote wakeup (keyboard press with DEVICE_REMOTE_WAKEUP set): in
 *     global suspend (EGSM and halted) USBSTS.RD and USBCMD.FGR are set; on
 *     a suspended port PORTSC.RD is set.  Line status shows J when idle, K
 *     while PORTSC.RD is set, SE0 in reset or with no device.
 *   - Unsupported or out-of-state control requests get a protocol STALL.
 *     IN on ep0 after the data stage ended (or with no request open) and
 *     OUT out of sequence are protocol STALLs and violations CTRL_SEQ.  A
 *     non-zero status-stage OUT is accepted and counted (STATUS_LEN).
 *   - Tokens to an endpoint the device lacks, or to a non-zero endpoint
 *     before SET_CONFIGURATION, get no response (timeout) and a violation.
 *   - HID (keyboard, mouse): reports are queued (32 deep) and sent once
 *     each, whatever their content (the test decides what is a change).
 *     With nothing queued the interrupt IN NAKs; with a non-zero idle rate
 *     the current report is repeated once idle * 4 frames have passed since
 *     the last report was sent (HID 1.11 7.2.4).  The idle timer starts at
 *     bus reset, SET_CONFIGURATION and SET_IDLE (a new SET_IDLE restarts
 *     the period).  The current report is the last one queued; for the
 *     mouse its X, Y and wheel read 0 (relative motion is not repeated),
 *     in GET_REPORT too.  The mouse sends its 4-byte report (buttons, X,
 *     Y, wheel) in boot protocol as well: the first 3 bytes are the boot
 *     report, a boot host ignores the rest.  Neither device uses report
 *     IDs: a non-zero report ID is a protocol STALL, as is SET_REPORT to
 *     the mouse.  Bus reset drops queued reports and returns to report
 *     protocol, idle 500 ms (keyboard) / 0 (mouse), LEDs 0.  The forced
 *     STALL hook sets the endpoint's Halt feature (USB 9.4.5).
 *   - Mass storage: the 13 BOT cases: Hi > Di ends with a short packet, or
 *     a bulk-IN STALL if Di is a multiple of 64 (or 0); Ho > Do: the device
 *     takes Do bytes then STALLs bulk OUT; Hi < Di, Ho < Do, Hn < Dx and
 *     direction mismatches give CSW status 2 (phase error); a mismatch
 *     stalls the host's data pipe.  An invalid CBW stalls both bulk pipes
 *     until Bulk-Only Mass Storage Reset (CLEAR_FEATURE alone clears the
 *     halt but the next bulk token stalls again).  Sense data is cleared at
 *     the start of every command except REQUEST SENSE; no UNIT ATTENTION
 *     after reset.  LUN != 0 -> ILLEGAL REQUEST, ASC 0x25.  WRITE(10) data
 *     is stored into the image as it arrives.
 *   - Hub: bcdUSB 1.10 (a full-speed-only hub is a USB 1.x hub), product
 *     0x1209:0003, bmAttributes 0xC0 (self-powered, no remote wakeup),
 *     bMaxPower 0.  Status-change endpoint 0x81, wMaxPacketSize 1,
 *     bInterval 255.  Hub descriptor: wHubCharacteristics 0x0009
 *     (individual port power switching, not compound, individual
 *     over-current protection), bPwrOn2PwrGood 50 (100 ms),
 *     bHubContrCurrent 100 mA, DeviceRemovable 0x00 (all removable),
 *     PortPwrCtrlMask 0xFF.  Hub class requests outside the Configured
 *     state are violations REQ_STATE (the spec leaves them undefined).
 *     Unsupported hub requests (SetHubFeature, SetHubDescriptor, TT
 *     requests, PORT_TEST, PORT_INDICATOR, clearing PORT_CONNECTION etc.)
 *     are protocol STALLs without a violation.  A port number of 0 or > 4
 *     is a STALL and violation HUB_PORT.
 *   - Hub ports are powered off while the hub is unconfigured and after
 *     every hub reset or SET_CONFIGURATION(0); power-off clears all port
 *     status and change bits and powers the downstream device off (it
 *     returns to the Powered state, a mass storage device re-arms its
 *     power-on UNIT ATTENTION).  After SetPortFeature(PORT_POWER) a device
 *     on the port is connected (CONNECTION, C_CONNECTION) 50 frames later,
 *     inside the advertised power-good time: a host that waits
 *     bPwrOn2PwrGood * 2 ms sees it, one that does not sees it later.
 *   - SetPortFeature(PORT_RESET): ignored on an unpowered port (violation
 *     HUB_UNPOWERED), on a port with nothing connected and on a port
 *     already in reset.  Otherwise RESET is shown for 15 frames, the
 *     device sees bus reset, then RESET clears, ENABLE sets and C_RESET
 *     is raised.  Disconnect aborts a reset in progress.
 *   - Disconnect clears ENABLE/SUSPEND/RESET and sets C_CONNECTION only
 *     (C_PORT_ENABLE is only for port errors, which are not modelled).
 *     ClearPortFeature(PORT_ENABLE) disables without a change bit.
 *   - PORT_SUSPEND is honoured on an enabled port; ClearPortFeature
 *     (PORT_SUSPEND), or a remote wakeup from a keyboard with
 *     DEVICE_REMOTE_WAKEUP set, resumes it: SUSPEND stays set for 20
 *     frames, then clears with C_SUSPEND.  The hub itself never wakes the
 *     bus (no remote wakeup capability).
 *   - The status-change endpoint is level-triggered: every IN while any
 *     hub or port change bit is set returns the 1-byte bitmap (bit 0 hub,
 *     bit n port n), otherwise NAK.  Hub timers run every tick, whether
 *     the controller runs or not (the hub has its own clock), except
 *     during GRESET.  Hub suspend (bus idle) is not modelled.
 *   - Not modelled: hub over-current and local power changes (hub status
 *     and C_HUB_* are always 0), port errors/babble detection, port
 *     indicators, chaining hubs, high speed and TTs.
 *   - Bluetooth: bcdUSB 2.00 (full speed only, no device qualifier),
 *     bcdDevice 1.00, strings 1/2 (manufacturer/product), no serial,
 *     bmAttributes 0xA0 (bus powered, remote wakeup), bMaxPower 100 mA;
 *     remote wakeup is recorded but never signalled.  DFU functional
 *     descriptor: bmAttributes 0x07 (download, upload, manifestation
 *     tolerant), wDetachTimeOut 5000 ms, wTransferSize 64, bcdDFUVersion
 *     1.10.  Class requests to the DFU interface (and any IN class
 *     request) are protocol STALLs without a violation.
 *   - BT commands: bmRequestType 0x20 is the HCI command request.  The
 *     transport spec tells controllers to take any packet on that request
 *     as a command whatever bRequest/wValue/wIndex, so non-zero values are
 *     accepted and counted as oddities, as is bmRequestType 0x21 with
 *     wIndex 0 (interface 0).  Class requests before SET_CONFIGURATION
 *     are violations REQ_STATE, as for every device here.  wLength < 3 or
 *     > 258 is a STALL at SETUP and violation BT_CMD_LEN (malformed).  A
 *     command whose data stage length or wLength differs from 3 +
 *     Parameter_Total_Length, or a known command with the wrong parameter
 *     length, is violation BT_CMD_LEN (malformed) and is answered by
 *     Command Complete for its opcode with the status only, 0x12 (Invalid
 *     HCI Command Parameters).  A command is executed when the control
 *     status stage completes (an abandoned transfer executes nothing), so
 *     its event never precedes the end of the control transfer.
 *   - BT credits: Num_HCI_Command_Packets is MODEL_UHCI_BT_NUM_CMD_PKTS (1)
 *     in every Command Complete/Status.  The host's credit count becomes
 *     the event's value when the event is DELIVERED (its last packet
 *     ACKed; injected events count too) and 0 when a command is executed;
 *     a command executed with no credit is violation BT_CREDIT (it is
 *     still answered).  After attach / bus reset the host holds 1 credit
 *     and no event is sent, unless the power-up switch is on: then a
 *     Command Complete with opcode 0x0000 and no return parameters is
 *     queued at every bus reset.
 *   - BT unknown opcodes: Command Status, status 0x01 (Unknown HCI
 *     Command), opcode echoed; a switch selects Command Complete with
 *     status 0x01 instead.
 *   - HCI_Reset: queued events and inbound ACL packets are discarded,
 *     except one already partly sent (it completes, so the USB stream
 *     stays in step); outbound reassembly and the outstanding-ACL count
 *     are cleared; the host's credit is restored by delivery of the reset's
 *     own Command Complete.  BD_ADDR and the switches are kept.  Bus reset
 *     clears all BT state the same way (nothing kept partly sent), returns
 *     interface 1 to alt 0 and gives the host 1 credit.
 *   - BT events: sent in 16-byte packets, one event after the other with
 *     no ZLP after an event whose length is a multiple of 16 (switch:
 *     evt_zlp); the interrupt IN NAKs with no event queued.  32 events are
 *     queued at most; overflow drops the new event (counted).
 *   - BT ACL OUT: reassembled by the header's Data_Total_Length.  A ZLP
 *     between packets is accepted and counted; a transfer ending (short
 *     packet or ZLP) before the header's length, or a USB packet carrying
 *     bytes past its end, is violation BT_ACL_FRAME and the partial packet
 *     (or the extra bytes) is dropped.  Data_Total_Length > 1021 is
 *     violation BT_ACL_SIZE: the packet is consumed and dropped (no echo,
 *     no NOCP).  A complete packet that makes more than 8 packets
 *     outstanding is violation BT_ACL_FLOW (still processed).  A packet
 *     stops being outstanding when a Number_Of_Completed_Packets event
 *     reporting it is DELIVERED (injected ones count; several handles are
 *     read interleaved, handle/count pairs, as Core 5.x section 5.2 says).
 *   - BT loopback (default on): each complete ACL packet is queued
 *     verbatim on bulk IN (16 deep; overflow drops the echo, counted) and
 *     then a Number_Of_Completed_Packets event (1 handle, that handle with
 *     PB/BC flags cleared, count 1) is queued; both appear at once.  With
 *     loopback off the NOCP event is still sent.  Bulk IN sends 64-byte
 *     packets and ends with a short packet; a packet whose length is a
 *     multiple of 64 is followed by a ZLP (switch: acl_zlp); NAK when
 *     nothing is queued.  ACL byte counters include the 4-byte headers.
 *   - BT endpoints: a non-isochronous TD to 0x83/0x03 gets no response and
 *     violation NO_EP; isochronous TDs to endpoint 3 while interface 1 is
 *     in a non-zero alt setting are no violation but move no data (as all
 *     isochronous TDs here); SET_INTERFACE resets the toggles and halts of
 *     that interface's endpoints only; SET_CONFIGURATION returns interface
 *     1 to alt 0 and does not touch the HCI state.
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "uhci.h"
#include "uvc.h"

/*
 * The camera model is linked only by the profiles that use it: weak
 * references, so this file links without uvc.c too (then
 * model_uhci_attach_uvc fails and no K_UVC device can exist).
 */
#pragma weak model_uvc_new
#pragma weak model_uvc_free
#pragma weak model_uvc_bus_reset
#pragma weak model_uvc_reset_done
#pragma weak model_uvc_clock
#pragma weak model_uvc_setup
#pragma weak model_uvc_out
#pragma weak model_uvc_in
#pragma weak model_uvc_in_ack
#pragma weak model_uvc_isoc_ep
#pragma weak model_uvc_isoc_in
#pragma weak model_uvc_state
#pragma weak model_uvc_address
#pragma weak model_uvc_config
#pragma weak model_uvc_dump

/* ---- registers --------------------------------------------------------- */

#define R_CMD		0x00
#define R_STS		0x02
#define R_INTR		0x04
#define R_FRNUM		0x06
#define R_FLBASE	0x08
#define R_SOFMOD	0x0C
#define R_PORTSC1	0x10
#define R_PORTSC2	0x12

#define CMD_RS		0x0001
#define CMD_HCRESET	0x0002
#define CMD_GRESET	0x0004
#define CMD_EGSM	0x0008
#define CMD_FGR		0x0010
#define CMD_SWDBG	0x0020
#define CMD_CF		0x0040
#define CMD_MAXP	0x0080

#define STS_USBINT	0x0001
#define STS_ERR		0x0002
#define STS_RD		0x0004
#define STS_HSE		0x0008
#define STS_HCPE	0x0010
#define STS_HALTED	0x0020

#define INTR_TOCRC	0x0001
#define INTR_RESUME	0x0002
#define INTR_IOC	0x0004
#define INTR_SP		0x0008

#define PS_CCS		0x0001
#define PS_CSC		0x0002
#define PS_PED		0x0004
#define PS_PEDC		0x0008
#define PS_DP		0x0010	/* line status: D+ */
#define PS_DM		0x0020	/* line status: D- */
#define PS_RD		0x0040
#define PS_ONE		0x0080	/* reserved, reads 1 */
#define PS_LSDA		0x0100
#define PS_PR		0x0200
#define PS_SUSP		0x1000
#define PS_RSVD_W	0xEC00	/* reserved, write as 0 */

/* LEGSUP (PCI config 0xC0) */
#define LEG_W1C		0x8F00
#define LEG_RW		0x20BF
#define LEG_USBIRQS	0x1000
#define LEG_PIRQDEN	0x2000

/* link pointers */
#define LP_T		0x1u
#define LP_Q		0x2u
#define LP_VF		0x4u

/* TD control/status */
#define TD_ACTLEN	0x000007FFu
#define TD_BITSTUFF	(1u << 17)
#define TD_CRCTO	(1u << 18)
#define TD_NAK		(1u << 19)
#define TD_BABBLE	(1u << 20)
#define TD_DBE		(1u << 21)
#define TD_STALLED	(1u << 22)
#define TD_ACTIVE	(1u << 23)
#define TD_STATUS	0x00FF0000u
#define TD_IOC		(1u << 24)
#define TD_IOS		(1u << 25)
#define TD_LS		(1u << 26)
#define TD_CERR_SH	27
#define TD_CERR		(3u << TD_CERR_SH)
#define TD_SPD		(1u << 29)

#define PID_SETUP	0x2D
#define PID_IN		0x69
#define PID_OUT		0xE1

#define FRAME_BUDGET	1500	/* byte times per full-speed frame, approx */
#define TXN_OVERHEAD	16	/* token, handshake, gaps, approx */
#define MAX_ELEMS	4096
#define MAX_PKT		1280	/* largest MaxLen a TD may carry (0x4FF+1) */
#define PERIODIC_MAX	1350	/* 90 % of the frame (ASSUMED) */
#define NPORT		MODEL_UHCI_NPORT
#define KQ		32	/* keyboard report queue */
#define QHT		1024	/* QH revisit table (power of 2) */

/* hub (USB 2.0 ch. 11) */
#define HNPORT		MODEL_UHCI_HUB_NPORT
#define HUB_PWRGOOD	50	/* bPwrOn2PwrGood, 2 ms units */
#define HUB_CONN_TICKS	50	/* PORT_POWER -> connection seen */
#define HUB_RESET_TICKS	15	/* PORT_RESET signalling */
#define HUB_RESUME_TICKS 20	/* resume signalling */

/* wPortStatus / wPortChange */
#define HPS_CONNECTION	0x0001
#define HPS_ENABLE	0x0002
#define HPS_SUSPEND	0x0004
#define HPS_OVER_CURRENT 0x0008
#define HPS_RESET	0x0010
#define HPS_POWER	0x0100
#define HPS_LOW_SPEED	0x0200
#define HPC_CONNECTION	0x0001
#define HPC_ENABLE	0x0002
#define HPC_SUSPEND	0x0004
#define HPC_OVER_CURRENT 0x0008
#define HPC_RESET	0x0010

/* hub feature selectors */
#define F_C_HUB_LOCAL_POWER	0
#define F_C_HUB_OVER_CURRENT	1
#define F_PORT_ENABLE		1
#define F_PORT_SUSPEND		2
#define F_PORT_RESET		4
#define F_PORT_POWER		8
#define F_C_PORT_CONNECTION	16
#define F_C_PORT_ENABLE		17
#define F_C_PORT_SUSPEND	18
#define F_C_PORT_OVER_CURRENT	19
#define F_C_PORT_RESET		20

/* ---- devices ------------------------------------------------------------- */

enum { K_NONE, K_KBD, K_MSC, K_HUB, K_MOUSE, K_UVC, K_BT };
#define IS_HID(d)	((d)->kind == K_KBD || (d)->kind == K_MOUSE)
enum { CT_IDLE, CT_DATA_IN, CT_DATA_OUT, CT_STATUS_IN, CT_STALL };
enum { B_CBW, B_DIN, B_DOUT, B_CSW };
enum { H_NONE, H_ACK, H_NAK, H_STALL, H_DATA };

/* Bluetooth HCI controller state (Core spec HCI, USB transport) */
#define BT_EVQ		MODEL_UHCI_BT_EVQ
#define BT_EV_MAX	257		/* 2-byte header + 255 */
#define BT_ACLQ		MODEL_UHCI_BT_ACLQ
#define BT_AIN_MAX	MODEL_UHCI_BT_INJECT_ACL_MAX
#define BT_CMD_MAX	258		/* 3-byte header + 255 */
#define BT_EVT_MPS	MODEL_UHCI_BT_EVT_MPS
#define BT_ACL_MPS	MODEL_UHCI_BT_ACL_MPS

struct bt {
	/* events, interrupt IN 0x81 */
	uint8_t		ev[BT_EVQ][BT_EV_MAX];
	uint16_t	evlen[BT_EVQ];
	int		evh, evn;
	unsigned	evoff;		/* bytes of the head event sent */
	/* inbound ACL, bulk IN 0x82 */
	uint8_t		aq[BT_ACLQ][BT_AIN_MAX];
	uint16_t	alen[BT_ACLQ];
	int		aqh, aqn;
	unsigned	aoff;
	/* outbound ACL reassembly, bulk OUT 0x02 */
	uint8_t		ob[4 + MODEL_UHCI_BT_ACL_LEN];
	unsigned	ohave, ototal;
	int		obig;		/* oversize: consumed, not stored */
	/* commands */
	uint8_t		cmd[BT_CMD_MAX], last[BT_CMD_MAX];
	unsigned	cmdlen;
	int		cmd_pending;	/* data stage done, awaiting status */
	int		cmd_short;	/* data stage length != wLength */
	int		lastlen;
	int		credits;	/* the host's command credits */
	unsigned	outstanding;	/* ACL packets not yet reported */
	uint8_t		alt1;		/* interface 1 alternate setting */
	uint8_t		bdaddr[6];
	int		evt_zlp, acl_zlp, loopback, powerup, unknown_cc;
	unsigned long	n[MODEL_UHCI_BT_NCOUNT];
};

typedef struct {
	int		kind;
	int		ls;
	int		state;		/* MODEL_UHCI_DEV_* */
	uint8_t		addr, new_addr;
	int		addr_pending;
	uint8_t		config;
	int		rwake;
	uint8_t		mps0;
	uint8_t		tog_in[16], tog_out[16], halt_in[16], halt_out[16];
	/* default control pipe */
	int		ct;
	int		cdone;		/* IN data stage finished */
	uint8_t		setup[8];
	uint16_t	wlen, clen, coff;
	uint8_t		cbuf[512];	/* >= 258: an HCI command */
	/* HID: boot keyboard (8-byte reports) or boot mouse (4-byte) */
	uint8_t		kq[KQ][8];
	int		kqh, kqn;
	uint8_t		klast[8];	/* last report queued */
	uint8_t		proto, idle, leds;
	unsigned	rlen;		/* report length */
	int		in_rep;		/* the IN offered is an idle repeat */
	unsigned long	rpt_clk;	/* clk of the last report (idle timer) */
	unsigned long	n_sent, n_repeats, n_set_reports, n_forced_stalls,
			n_clear_halts;
	/* mass storage */
	uint8_t		*image;
	uint32_t	blocks;
	int		bot;
	uint32_t	tag, h, xfer, off, residue;
	int		hdir;		/* 0 none, 1 in, 2 out */
	int		ddir;
	uint8_t		cstatus;
	int		stall_after;	/* 1 bulk IN, 2 bulk OUT */
	int		use_img;
	uint32_t	lba;
	uint8_t		resp[64];
	uint8_t		sk, asc, ascq;
	int		needs_reset;
	int		prevent;
	int		ua;		/* power-on UNIT ATTENTION pending */
	int		no_medium;	/* 02/3A/00 for media commands */
	int		medium_ua;	/* 06/28/00 pending: new medium */
	unsigned long	ua_reported;	/* times reported */
	/* flaky card reader (model_uhci_msc_flaky) */
	int		fl_ua;		/* 06/28/00 pending */
	unsigned	fl_left, fl_ops;	/* failures left, MODEL_MSC_NR_* */
	uint8_t		fl_sk, fl_asc, fl_ascq;
	unsigned long	fl_failed, fl_ua_n;
	unsigned long	m_cmds, m_rd_blk, m_wr_blk;
	/* camera (uvc.c) */
	model_uvc_t	*cam;
	char		product[16];	/* INQUIRY product id; "" default */
	/* Bluetooth */
	struct bt	bt;
} udev;

/* a downstream port of the hub */
struct hport {
	uint16_t	st, chg;	/* wPortStatus (but LOW_SPEED), wPortChange */
	int		pwr_wait;	/* frames until the connection is seen */
	int		rst_left;	/* frames of reset signalling left */
	int		rsm_left;	/* frames of resume signalling left */
	unsigned long	n_resets;
	udev		dev;
};

struct hub {
	uint16_t	chg;		/* wHubChange (never set: not modelled) */
	struct hport	p[HNPORT];
};

struct port {
	uint16_t	sc;		/* CSC PED PEDC RD PR SUSP */
	int		reset_done;
	unsigned long	pr_ticks;
	udev		dev;
	struct hub	hub;		/* used when dev.kind == K_HUB */
};

/* ---- state ---------------------------------------------------------------- */

static uint16_t	cmd, sts, intr, frnum;
static uint32_t	flbase;
static uint8_t	sofmod;
static int	halted, hcreset_busy, greset;
static int	ioc_cause, sp_cause;
static uint16_t	legsup;
static int	bus_master;
static unsigned long clk;	/* device clock: frames (ms) since init */
static struct port ports[NPORT];

#define MAX_ARENA 1024
static struct { uintptr_t va; uint32_t bus; uintptr_t size; } arenas[MAX_ARENA];
static int	narenas;

/* per-frame state */
static int	budget, fatal, stop_frame, swdbg_stop;
static int	ioc_pend, sp_pend, err_pend;
static int	pbytes, pviol;	/* periodic byte times, counted */
static unsigned long txn;
static struct { uint32_t gen, addr; unsigned long txn; } qht[QHT];
static uint32_t	qgen;

/* counters */
static unsigned long n_bad_width, n_rsvd, n_run_write, n_greset_write,
		     n_bad_dma, n_hcpe, n_no_master, n_loops, n_idle_loops,
		     n_frames, n_tds, n_txn, n_isoc, n_nested, n_naks,
		     n_timeouts, n_stalls, n_babble, n_enable_refused,
		     n_wakeups, n_kq_drops, n_logs, n_hcresets, n_gresets,
		     n_isoc_bytes;
static unsigned long viol[MODEL_UHCI_V_N];

static const char *const vname[MODEL_UHCI_V_N] = {
	"setup-busy", "setup-bad", "toggle-out", "toggle-in", "unconf-ep",
	"no-ep", "ls-no-lsbit", "lsbit-to-fs", "collision", "ctrl-seq",
	"status-len", "req-state", "oversize", "short-reset", "bad-cbw",
	"bot-seq", "iso", "hub-port", "hub-unpowered", "frame-budget",
	"bt-cmd-credit", "bt-cmd-len", "bt-acl-flow", "bt-acl-size",
	"bt-acl-frame"
};

/* ---- helpers -------------------------------------------------------------- */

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

static void
put32be(uint8_t *p, uint32_t v)
{
	p[0] = (v >> 24) & 0xff;
	p[1] = (v >> 16) & 0xff;
	p[2] = (v >> 8) & 0xff;
	p[3] = v & 0xff;
}

static void
logmsg(const char *what, unsigned long long a)
{
	if (n_logs++ < 16)
		fprintf(stderr, "[uhci] %s 0x%llx\n", what, a);
}

static void
violation(int k)
{
	viol[k]++;
	if (n_logs < 16)
		logmsg(vname[k], (unsigned long long)viol[k]);
}

static unsigned
umin(unsigned a, unsigned b)
{
	return a < b ? a : b;
}

/* ---- DMA ------------------------------------------------------------------ */

void
model_uhci_add_arena(uintptr_t va, uint32_t bus, uintptr_t size)
{
	if (narenas < MAX_ARENA) {
		arenas[narenas].va = va;
		arenas[narenas].bus = bus;
		arenas[narenas].size = size;
		narenas++;
	}
}

void
model_uhci_del_arena(uintptr_t va)
{
	int i;

	for (i = 0; i < narenas; i++)
		if (arenas[i].va == va) {
			arenas[i] = arenas[--narenas];
			return;
		}
}

void
model_uhci_set_bus_master(int on)
{
	bus_master = on != 0;
}

static void
hc_fatal(uint16_t bit)
{
	sts |= bit;
	cmd &= ~CMD_RS;
	halted = 1;
	fatal = 1;
}

/* Translate a controller DMA; NULL = master abort (HSE raised). */
static uint8_t *
dma(uint32_t a, uint32_t len)
{
	int i;

	for (i = 0; i < narenas; i++)
		if (a >= arenas[i].bus &&
		    (uint64_t)a + len <= (uint64_t)arenas[i].bus + arenas[i].size)
			return (uint8_t *)(arenas[i].va +
					   (uintptr_t)(a - arenas[i].bus));
	n_bad_dma++;
	logmsg("master abort (HOST SYSTEM ERROR) at bus", a);
	hc_fatal(STS_HSE);
	return NULL;
}

/* ---- descriptors ---------------------------------------------------------- */

static const uint8_t kbd_report_desc[63] = {
	0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
	0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
	0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
	0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
	0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65,
	0x81, 0x00, 0xC0
};

static const uint8_t kbd_dev_desc[18] = {
	18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01,
	1, 2, 0, 1
};

static const uint8_t kbd_cfg_desc[34] = {
	9, 2, 34, 0, 1, 1, 0, 0xA0, 50,
	9, 4, 0, 0, 1, 3, 1, 1, 0,
	9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof kbd_report_desc, 0,
	7, 5, 0x81, 3, 8, 0, 10
};

/* HID 1.11 appendix B.2 extended by a wheel: 3 buttons, X, Y, wheel */
static const uint8_t mouse_report_desc[52] = {
	0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00, 0x05, 0x09,
	0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01,
	0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30,
	0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03,
	0x81, 0x06, 0xC0, 0xC0
};

static const uint8_t mouse_dev_desc[18] = {
	18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x04, 0x00, 0x00, 0x01,
	1, 2, 0, 1
};

static const uint8_t mouse_cfg_desc[34] = {
	9, 2, 34, 0, 1, 1, 0, 0xA0, 50,
	9, 4, 0, 0, 1, 3, 1, 2, 0,
	9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof mouse_report_desc, 0,
	7, 5, 0x81, 3, 4, 0, 10
};

static const uint8_t msc_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x02, 0x00, 0x00, 0x01,
	1, 2, 3, 1
};

static const uint8_t msc_cfg_desc[32] = {
	9, 2, 32, 0, 1, 1, 0, 0x80, 100,
	9, 4, 0, 0, 2, 8, 6, 0x50, 0,
	7, 5, 0x81, 2, 64, 0, 0,
	7, 5, 0x02, 2, 64, 0, 0
};

/* USB 2.0 9.6.1 / 11.23.1: a full-speed-only hub, USB 1.10 */
static const uint8_t hub_dev_desc[18] = {
	18, 1, 0x10, 0x01, 9, 0, 0, 64, 0x09, 0x12, 0x03, 0x00, 0x00, 0x01,
	1, 2, 0, 1
};

static const uint8_t hub_cfg_desc[25] = {
	9, 2, 25, 0, 1, 1, 0, 0xC0, 0,
	9, 4, 0, 0, 1, 9, 0, 0, 0,
	7, 5, 0x81, 3, 1, 0, 255
};

/* USB 2.0 11.23.2.1, 4 ports: DeviceRemovable and PortPwrCtrlMask 1 byte */
static const uint8_t hub_class_desc[9] = {
	9, 0x29, HNPORT, 0x09, 0x00, HUB_PWRGOOD, 100, 0x00, 0xFF
};

/* Bluetooth Core spec, USB transport: class E0/01/01, 0b05:b700 */
static const uint8_t bt_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0xE0, 0x01, 0x01, 64, 0x05, 0x0b, 0x00, 0xb7,
	0x00, 0x01, 1, 2, 0, 1
};

/* interface 1, one alternate setting: isochronous 0x83 IN, 0x03 OUT */
#define BT_ISO_ALT(a, m)						\
	9, 4, 1, a, 2, 0xE0, 0x01, 0x01, 0,				\
	7, 5, 0x83, 1, m, 0, 1,						\
	7, 5, 0x03, 1, m, 0, 1

static const uint8_t bt_cfg_desc[195] = {
	9, 2, 195, 0, 3, 1, 0, 0xA0, 50,
	/* interface 0: HCI events and ACL data */
	9, 4, 0, 0, 3, 0xE0, 0x01, 0x01, 0,
	7, 5, 0x81, 3, BT_EVT_MPS, 0, 1,
	7, 5, 0x82, 2, BT_ACL_MPS, 0, 0,
	7, 5, 0x02, 2, BT_ACL_MPS, 0, 0,
	/* interface 1: SCO, wMaxPacketSize per the transport spec table */
	BT_ISO_ALT(0, 0), BT_ISO_ALT(1, 9), BT_ISO_ALT(2, 17),
	BT_ISO_ALT(3, 25), BT_ISO_ALT(4, 33), BT_ISO_ALT(5, 49),
	/* interface 2: DFU (run-time), DFU 1.1 functional descriptor */
	9, 4, 2, 0, 0, 0xFE, 0x01, 0x01, 0,
	9, 0x21, 0x07, 0x88, 0x13, 64, 0, 0x10, 0x01
};

static const uint8_t bt_iso_mps[6] = { 0, 9, 17, 25, 33, 49 };

static const uint8_t *
dev_desc(udev *d)
{
	return d->kind == K_KBD ? kbd_dev_desc : d->kind == K_HUB ?
		hub_dev_desc : d->kind == K_MOUSE ? mouse_dev_desc :
		d->kind == K_BT ? bt_dev_desc : msc_dev_desc;
}

static const uint8_t *
cfg_desc(udev *d, int *len)
{
	if (d->kind == K_KBD) {
		*len = sizeof kbd_cfg_desc;
		return kbd_cfg_desc;
	}
	if (d->kind == K_HUB) {
		*len = sizeof hub_cfg_desc;
		return hub_cfg_desc;
	}
	if (d->kind == K_MOUSE) {
		*len = sizeof mouse_cfg_desc;
		return mouse_cfg_desc;
	}
	if (d->kind == K_BT) {
		*len = sizeof bt_cfg_desc;
		return bt_cfg_desc;
	}
	*len = sizeof msc_cfg_desc;
	return msc_cfg_desc;
}

static const char *
kind_name(int kind)
{
	return kind == K_KBD ? "kbd" : kind == K_MSC ? "msc" :
		kind == K_HUB ? "hub" : kind == K_MOUSE ? "mouse" :
		kind == K_UVC ? "uvc" : kind == K_BT ? "bt" : "none";
}

static int
string_desc(udev *d, int idx, uint8_t *b)
{
	const char *s;
	int i, n;

	if (idx == 0) {
		b[0] = 4; b[1] = 3; b[2] = 0x09; b[3] = 0x04;
		return 4;
	}
	if (idx == 1)
		s = "UX UHCI model";
	else if (idx == 2)
		s = d->kind == K_KBD ? "Model boot keyboard" :
		    d->kind == K_HUB ? "Model FS hub" :
		    d->kind == K_MOUSE ? "Model boot mouse" :
		    d->kind == K_BT ? "Model BT HCI controller" :
		    "Model BOT disk";
	else if (idx == 3 && d->kind == K_MSC)
		s = "000000000001";
	else
		return -1;
	n = (int)strlen(s);
	b[0] = (uint8_t)(2 + 2 * n);
	b[1] = 3;
	for (i = 0; i < n; i++) {
		b[2 + 2 * i] = (uint8_t)s[i];
		b[3 + 2 * i] = 0;
	}
	return 2 + 2 * n;
}

/* ---- device: endpoints ------------------------------------------------- */

static int
ep_in_exists(udev *d, int ep)
{
	if (d->kind == K_BT)
		return ep >= 0 && ep <= 3;	/* 0x81 int, 0x82 bulk, 0x83 iso */
	return ep == 0 || ep == 1;	/* kbd/hub interrupt 0x81, msc bulk */
}

static int
ep_out_exists(udev *d, int ep)
{
	return ep == 0 || (d->kind == K_MSC && ep == 2) ||
	       (d->kind == K_BT && (ep == 2 || ep == 3));
}

static unsigned
ep_mps(udev *d, int ep)
{
	if (ep == 0)
		return d->mps0;
	if (d->kind == K_BT)
		return ep == 1 ? BT_EVT_MPS : ep == 2 ? BT_ACL_MPS :
			bt_iso_mps[d->bt.alt1];
	return d->kind == K_KBD ? 8 : d->kind == K_MOUSE ? 4 :
		d->kind == K_HUB ? 1 : 64;
}

/* endpoint by wIndex (bEndpointAddress); NULL if absent */
static uint8_t *
ep_halt_ptr(udev *d, unsigned wi, uint8_t **tog)
{
	int ep = wi & 0x0f;

	if (wi & ~0x8fu)
		return NULL;
	if (wi & 0x80) {
		if (!ep_in_exists(d, ep))
			return NULL;
		*tog = &d->tog_in[ep];
		return &d->halt_in[ep];
	}
	if (!ep_out_exists(d, ep))
		return NULL;
	*tog = &d->tog_out[ep];
	return &d->halt_out[ep];
}

static void
dev_clear_eps(udev *d)
{
	memset(d->tog_in, 0, sizeof d->tog_in);
	memset(d->tog_out, 0, sizeof d->tog_out);
	memset(d->halt_in, 0, sizeof d->halt_in);
	memset(d->halt_out, 0, sizeof d->halt_out);
}

static void
msc_sense(udev *d, uint8_t sk, uint8_t asc, uint8_t ascq)
{
	d->sk = sk;
	d->asc = asc;
	d->ascq = ascq;
}

static void hub_ports_off(udev *d);
static void bt_bus_reset(struct bt *b);

/* the camera keeps its own device state: mirror what routing needs */
static void
uvc_sync(udev *d)
{
	d->state = model_uvc_state(d->cam);
	d->addr = (uint8_t)model_uvc_address(d->cam);
	d->config = (uint8_t)model_uvc_config(d->cam);
}

/* Bus reset seen by the device (state DS_RESET until reset ends). */
static void
dev_bus_reset(udev *d)
{
	if (!d->kind)
		return;
	if (d->kind == K_UVC) {
		model_uvc_bus_reset(d->cam);
		uvc_sync(d);
		return;
	}
	if (d->kind == K_HUB)
		hub_ports_off(d);	/* USB 2.0 11.10: ports powered off */
	d->state = MODEL_UHCI_DEV_RESET;
	d->addr = 0;
	d->addr_pending = 0;
	d->config = 0;
	d->rwake = 0;
	d->ct = CT_IDLE;
	dev_clear_eps(d);
	d->kqh = d->kqn = 0;
	d->in_rep = 0;
	d->proto = 1;			/* HID 7.2.6: report protocol */
	d->idle = d->kind == K_KBD ? 125 : 0;	/* HID 7.2.4 defaults */
	d->rpt_clk = clk;
	d->leds = 0;
	d->bot = B_CBW;
	d->needs_reset = 0;
	msc_sense(d, 0, 0, 0);
	if (d->kind == K_BT)
		bt_bus_reset(&d->bt);
}

/* Power removed (hub port power off): back to Powered once re-powered */
static void
dev_power_off(udev *d)
{
	if (!d->kind)
		return;
	dev_bus_reset(d);
	d->state = MODEL_UHCI_DEV_POWERED;
	d->prevent = 0;
	d->ua = d->kind == K_MSC;
}

static void
dev_reset_done(udev *d)
{
	if (d->kind == K_UVC) {
		model_uvc_reset_done(d->cam);
		uvc_sync(d);
		return;
	}
	if (d->kind && d->state == MODEL_UHCI_DEV_RESET)
		d->state = MODEL_UHCI_DEV_DEFAULT;
}

/* ---- device: Bluetooth HCI controller (Core spec HCI + USB transport) -- */

#define HCI_EV_CMD_COMPLETE	0x0E
#define HCI_EV_CMD_STATUS	0x0F
#define HCI_EV_NOCP		0x13	/* Number Of Completed Packets */

#define HCI_OP_RESET		0x0C03	/* OGF 3, OCF 0x003 */
#define HCI_OP_READ_LOCAL_NAME	0x0C14	/* OGF 3, OCF 0x014 */
#define HCI_OP_READ_VERSION	0x1001	/* OGF 4, OCF 0x001 */
#define HCI_OP_READ_BUFFER_SIZE	0x1005	/* OGF 4, OCF 0x005 */
#define HCI_OP_READ_BD_ADDR	0x1009	/* OGF 4, OCF 0x009 */

#define HCI_ERR_UNKNOWN_CMD	0x01
#define HCI_ERR_INVALID_PARAMS	0x12

static const uint8_t bt_default_bdaddr[6] = MODEL_UHCI_BT_BDADDR;

static void
bt_defaults(struct bt *b)
{
	memcpy(b->bdaddr, bt_default_bdaddr, 6);
	b->loopback = 1;
	b->acl_zlp = 1;
	b->lastlen = -1;
	b->credits = MODEL_UHCI_BT_NUM_CMD_PKTS;
}

/* queue a whole event; 0, or -1 (queue full: dropped, counted) */
static int
bt_queue_event(struct bt *b, const uint8_t *e, unsigned len)
{
	int i;

	if (b->evn == BT_EVQ) {
		b->n[MODEL_UHCI_BT_EVT_DROPS]++;
		return -1;
	}
	i = (b->evh + b->evn) % BT_EVQ;
	memcpy(b->ev[i], e, len);
	b->evlen[i] = (uint16_t)len;
	b->evn++;
	return 0;
}

static void
bt_event(struct bt *b, uint8_t code, const uint8_t *p, unsigned plen)
{
	uint8_t e[BT_EV_MAX];

	e[0] = code;
	e[1] = (uint8_t)plen;
	if (plen)
		memcpy(e + 2, p, plen);
	bt_queue_event(b, e, 2 + plen);
}

/* Command Complete: Num_HCI_Command_Packets, opcode, return parameters */
static void
bt_cc(struct bt *b, unsigned op, const uint8_t *ret, unsigned rlen)
{
	uint8_t p[255];

	p[0] = MODEL_UHCI_BT_NUM_CMD_PKTS;
	p[1] = op & 0xff;
	p[2] = (uint8_t)(op >> 8);
	if (rlen)
		memcpy(p + 3, ret, rlen);
	bt_event(b, HCI_EV_CMD_COMPLETE, p, 3 + rlen);
}

static void
bt_cc_status(struct bt *b, unsigned op, uint8_t status)
{
	bt_cc(b, op, &status, 1);
}

/* Command Status: status, Num_HCI_Command_Packets, opcode */
static void
bt_cs(struct bt *b, uint8_t status, unsigned op)
{
	uint8_t p[4];

	p[0] = status;
	p[1] = MODEL_UHCI_BT_NUM_CMD_PKTS;
	p[2] = op & 0xff;
	p[3] = (uint8_t)(op >> 8);
	bt_event(b, HCI_EV_CMD_STATUS, p, 4);
}

/* queue an inbound ACL packet; 0, or -1 (queue full: dropped, counted) */
static int
bt_queue_acl(struct bt *b, const uint8_t *p, unsigned len)
{
	int i;

	if (b->aqn == BT_ACLQ) {
		b->n[MODEL_UHCI_BT_IN_DROPS]++;
		return -1;
	}
	i = (b->aqh + b->aqn) % BT_ACLQ;
	memcpy(b->aq[i], p, len);
	b->alen[i] = (uint16_t)len;
	b->aqn++;
	return 0;
}

/* drop queued events / inbound ACL; keep_partial keeps a head partly sent */
static void
bt_clear_queues(struct bt *b, int keep_partial)
{
	if (keep_partial && b->evn && b->evoff)
		b->evn = 1;
	else {
		b->evn = 0;
		b->evoff = 0;
	}
	if (keep_partial && b->aqn && b->aoff)
		b->aqn = 1;
	else {
		b->aqn = 0;
		b->aoff = 0;
	}
	b->ohave = b->ototal = 0;
	b->obig = 0;
}

static void
bt_bus_reset(struct bt *b)
{
	bt_clear_queues(b, 0);
	b->outstanding = 0;
	b->credits = MODEL_UHCI_BT_NUM_CMD_PKTS;
	b->alt1 = 0;
	b->cmd_pending = 0;
	if (b->powerup)
		bt_cc(b, 0x0000, NULL, 0);	/* ASSUMED: credits, no command */
}

/* an event left the device: credits and flow control as the host sees */
static void
bt_event_delivered(struct bt *b, const uint8_t *e, unsigned len)
{
	unsigned i, nh, cnt;

	b->n[MODEL_UHCI_BT_EVENTS]++;
	if (e[0] == HCI_EV_CMD_COMPLETE && len >= 3)
		b->credits = e[2];
	else if (e[0] == HCI_EV_CMD_STATUS && len >= 4)
		b->credits = e[3];
	else if (e[0] == HCI_EV_NOCP && len >= 3) {
		nh = e[2];
		for (i = 0; i < nh && 3 + 4 * i + 4 <= len; i++) {
			cnt = e[3 + 4 * i + 2] | e[3 + 4 * i + 3] << 8;
			b->outstanding -= umin(cnt, b->outstanding);
		}
	}
}

static void
bt_hci_reset(struct bt *b)
{
	b->n[MODEL_UHCI_BT_RESETS]++;
	bt_clear_queues(b, 1);
	b->outstanding = 0;
	/* the credit comes back with the reset's Command Complete */
}

/* execute the command received (control status stage done) */
static void
bt_command(udev *d)
{
	struct bt *b = &d->bt;
	const uint8_t *c = b->cmd;
	unsigned len = b->cmdlen, op, plen;
	uint8_t r[256];

	b->cmd_pending = 0;
	b->n[MODEL_UHCI_BT_COMMANDS]++;
	memcpy(b->last, c, len);
	b->lastlen = (int)len;
	if (b->credits <= 0) {
		violation(MODEL_UHCI_V_BT_CREDIT);
		b->n[MODEL_UHCI_BT_CREDIT_VIOL]++;
	}
	b->credits = 0;
	op = c[0] | c[1] << 8;
	plen = c[2];
	if (b->cmd_short || len != 3 + plen)
		goto bad;
	switch (op) {
	case HCI_OP_RESET:
		if (plen)
			goto bad;
		bt_hci_reset(b);
		bt_cc_status(b, op, 0);
		return;
	case HCI_OP_READ_LOCAL_NAME:
		if (plen)
			goto bad;
		memset(r, 0, 249);
		memcpy(r + 1, MODEL_UHCI_BT_LOCAL_NAME,
		       sizeof MODEL_UHCI_BT_LOCAL_NAME - 1);
		bt_cc(b, op, r, 249);
		return;
	case HCI_OP_READ_VERSION:
		if (plen)
			goto bad;
		r[0] = 0;
		r[1] = MODEL_UHCI_BT_HCI_VERSION;
		r[2] = MODEL_UHCI_BT_HCI_REVISION & 0xff;
		r[3] = MODEL_UHCI_BT_HCI_REVISION >> 8;
		r[4] = MODEL_UHCI_BT_LMP_VERSION;
		r[5] = MODEL_UHCI_BT_MANUFACTURER & 0xff;
		r[6] = MODEL_UHCI_BT_MANUFACTURER >> 8;
		r[7] = MODEL_UHCI_BT_LMP_SUBVERSION & 0xff;
		r[8] = MODEL_UHCI_BT_LMP_SUBVERSION >> 8;
		bt_cc(b, op, r, 9);
		return;
	case HCI_OP_READ_BUFFER_SIZE:
		if (plen)
			goto bad;
		r[0] = 0;
		r[1] = MODEL_UHCI_BT_ACL_LEN & 0xff;
		r[2] = MODEL_UHCI_BT_ACL_LEN >> 8;
		r[3] = MODEL_UHCI_BT_SCO_LEN;
		r[4] = MODEL_UHCI_BT_ACL_NUM & 0xff;
		r[5] = MODEL_UHCI_BT_ACL_NUM >> 8;
		r[6] = MODEL_UHCI_BT_SCO_NUM & 0xff;
		r[7] = MODEL_UHCI_BT_SCO_NUM >> 8;
		bt_cc(b, op, r, 8);
		return;
	case HCI_OP_READ_BD_ADDR:
		if (plen)
			goto bad;
		r[0] = 0;
		memcpy(r + 1, b->bdaddr, 6);
		bt_cc(b, op, r, 7);
		return;
	}
	b->n[MODEL_UHCI_BT_UNKNOWN]++;
	if (b->unknown_cc)
		bt_cc_status(b, op, HCI_ERR_UNKNOWN_CMD);
	else
		bt_cs(b, HCI_ERR_UNKNOWN_CMD, op);
	return;
bad:
	violation(MODEL_UHCI_V_BT_CMD_LEN);
	b->n[MODEL_UHCI_BT_MALFORMED]++;
	bt_cc_status(b, op, HCI_ERR_INVALID_PARAMS);
}

/* class request (Configured); as ctl_request.  Only HCI commands. */
static int
bt_request(udev *d, unsigned bm, unsigned req, unsigned wv, unsigned wi,
	   unsigned wl)
{
	struct bt *b = &d->bt;

	if (bm != 0x20 && !(bm == 0x21 && (wi & 0xff) == 0))
		return -1;	/* incl. IN and DFU (interface 2) requests */
	if (wl < 3 || wl > BT_CMD_MAX) {
		violation(MODEL_UHCI_V_BT_CMD_LEN);
		b->n[MODEL_UHCI_BT_MALFORMED]++;
		return -1;
	}
	if (bm == 0x21 || req || wv || wi)
		b->n[MODEL_UHCI_BT_ODDITIES]++;
	return 0;
}

/* HCI command data stage complete */
static int
bt_out_done(udev *d)
{
	struct bt *b = &d->bt;

	if (d->coff < 3) {	/* not even an opcode: cannot answer */
		violation(MODEL_UHCI_V_BT_CMD_LEN);
		b->n[MODEL_UHCI_BT_MALFORMED]++;
		return -1;
	}
	b->cmdlen = d->coff;
	memcpy(b->cmd, d->cbuf, d->coff);
	b->cmd_short = d->coff != d->wlen;
	b->cmd_pending = 1;
	return 0;
}

static int
bt_evt_in(struct bt *b, uint8_t *buf, unsigned *n)
{
	if (!b->evn)
		return H_NAK;
	*n = umin(BT_EVT_MPS, b->evlen[b->evh] - b->evoff);
	memcpy(buf, b->ev[b->evh] + b->evoff, *n);
	return H_DATA;
}

static void
bt_evt_ack(struct bt *b, unsigned n)
{
	unsigned len;

	if (!b->evn)
		return;
	len = b->evlen[b->evh];
	b->evoff += n;
	if (b->evoff < len || (n == BT_EVT_MPS && b->evt_zlp))
		return;		/* more to send, or the ZLP */
	if (n == 0)
		b->n[MODEL_UHCI_BT_EVT_ZLP_TX]++;
	bt_event_delivered(b, b->ev[b->evh], len);
	b->evh = (b->evh + 1) % BT_EVQ;
	b->evn--;
	b->evoff = 0;
}

static int
bt_acl_in(struct bt *b, uint8_t *buf, unsigned *n)
{
	if (!b->aqn)
		return H_NAK;
	*n = umin(BT_ACL_MPS, b->alen[b->aqh] - b->aoff);
	memcpy(buf, b->aq[b->aqh] + b->aoff, *n);
	return H_DATA;
}

static void
bt_acl_ack(struct bt *b, unsigned n)
{
	unsigned len;

	if (!b->aqn)
		return;
	len = b->alen[b->aqh];
	b->aoff += n;
	if (b->aoff < len || (n == BT_ACL_MPS && b->acl_zlp))
		return;
	if (n == 0)
		b->n[MODEL_UHCI_BT_ACL_ZLP_TX]++;
	b->n[MODEL_UHCI_BT_ACL_TX]++;
	b->n[MODEL_UHCI_BT_ACL_TX_BYTES] += len;
	b->aqh = (b->aqh + 1) % BT_ACLQ;
	b->aqn--;
	b->aoff = 0;
}

static void
bt_frame_err(struct bt *b)
{
	violation(MODEL_UHCI_V_BT_ACL_FRAME);
	b->n[MODEL_UHCI_BT_FRAMING]++;
	b->ohave = b->ototal = 0;
	b->obig = 0;
}

/* a whole ACL packet from the host */
static void
bt_acl_done(struct bt *b)
{
	unsigned tot = b->ototal;
	uint8_t p[5];

	b->ohave = b->ototal = 0;
	if (b->obig) {
		b->obig = 0;
		return;		/* counted at the header; dropped */
	}
	b->n[MODEL_UHCI_BT_ACL_RX]++;
	b->n[MODEL_UHCI_BT_ACL_RX_BYTES] += tot;
	if (b->outstanding >= MODEL_UHCI_BT_ACL_NUM) {
		violation(MODEL_UHCI_V_BT_ACL_FLOW);
		b->n[MODEL_UHCI_BT_FLOW_VIOL]++;
	}
	b->outstanding++;
	if (b->loopback)
		bt_queue_acl(b, b->ob, tot);
	p[0] = 1;			/* Num_Handles */
	p[1] = b->ob[0];
	p[2] = b->ob[1] & 0x0f;		/* handle without PB/BC flags */
	p[3] = 1;
	p[4] = 0;
	bt_event(b, HCI_EV_NOCP, p, 5);
}

/* bulk OUT 0x02: HCI ACL data, reassembled by the header length */
static int
bt_acl_out(udev *d, const uint8_t *p, unsigned n)
{
	struct bt *b = &d->bt;
	unsigned i = 0, k;

	if (n == 0) {
		if (b->ohave)
			bt_frame_err(b);	/* transfer ended early */
		else
			b->n[MODEL_UHCI_BT_ZLP_RX]++;
		return H_ACK;
	}
	while (i < n) {
		if (b->ohave < 4) {
			k = umin(4 - b->ohave, n - i);
			memcpy(b->ob + b->ohave, p + i, k);
			b->ohave += k;
			i += k;
			if (b->ohave < 4)
				break;
			b->ototal = 4 + (b->ob[2] | (unsigned)b->ob[3] << 8);
			if (b->ototal > sizeof b->ob) {
				b->obig = 1;
				violation(MODEL_UHCI_V_BT_ACL_SIZE);
				b->n[MODEL_UHCI_BT_OVERSIZE]++;
			}
		} else {
			k = umin(b->ototal - b->ohave, n - i);
			if (!b->obig)
				memcpy(b->ob + b->ohave, p + i, k);
			b->ohave += k;
			i += k;
		}
		if (b->ohave == b->ototal) {
			bt_acl_done(b);
			if (i < n) {	/* bytes past the packet's end */
				bt_frame_err(b);
				return H_ACK;
			}
		}
	}
	if (n < BT_ACL_MPS && b->ohave)
		bt_frame_err(b);	/* short packet ended it early */
	return H_ACK;
}

/* ---- device: default control pipe -------------------------------------- */

#define REQ_GET_STATUS		0
#define REQ_CLEAR_FEATURE	1
#define REQ_SET_FEATURE		3
#define REQ_SET_ADDRESS		5
#define REQ_GET_DESCRIPTOR	6
#define REQ_GET_CONFIGURATION	8
#define REQ_SET_CONFIGURATION	9
#define REQ_GET_INTERFACE	10
#define REQ_SET_INTERFACE	11

/* ---- device: hub (USB 2.0 ch. 11) --------------------------------------- */

static struct hub *
hub_of(udev *d)
{
	int i;

	for (i = 0; i < NPORT; i++)
		if (&ports[i].dev == d)
			return d->kind == K_HUB ? &ports[i].hub : NULL;
	return NULL;
}

/* re-evaluate the connection of a downstream port */
static void
hport_sense(struct hport *hp)
{
	int c = (hp->st & HPS_POWER) && !hp->pwr_wait && hp->dev.kind;

	if (c == ((hp->st & HPS_CONNECTION) != 0))
		return;
	hp->chg |= HPC_CONNECTION;
	if (c) {
		hp->st |= HPS_CONNECTION;
		return;
	}
	hp->st &= ~(HPS_CONNECTION | HPS_ENABLE | HPS_SUSPEND | HPS_RESET);
	hp->rst_left = hp->rsm_left = 0;
}

static void
hport_power_off(struct hport *hp)
{
	hp->st = hp->chg = 0;
	hp->pwr_wait = hp->rst_left = hp->rsm_left = 0;
	dev_power_off(&hp->dev);
}

static void
hub_ports_off(udev *d)
{
	struct hub *h = hub_of(d);
	int i;

	if (!h)
		return;
	h->chg = 0;
	for (i = 0; i < HNPORT; i++)
		hport_power_off(&h->p[i]);
}

static uint16_t
hport_status(struct hport *hp)
{
	uint16_t v = hp->st;

	if ((v & HPS_CONNECTION) && hp->dev.ls)
		v |= HPS_LOW_SPEED;
	return v;
}

static void
hport_resume(struct hport *hp)
{
	if ((hp->st & HPS_SUSPEND) && !hp->rsm_left)
		hp->rsm_left = HUB_RESUME_TICKS;
}

/* Set/ClearPortFeature; -1 = request error (STALL) */
static int
hport_feature(struct hport *hp, int set, unsigned f)
{
	if (set) {
		switch (f) {
		case F_PORT_SUSPEND:
			if ((hp->st & HPS_ENABLE) && !(hp->st & HPS_RESET))
				hp->st |= HPS_SUSPEND;
			return 0;
		case F_PORT_RESET:
			if (!(hp->st & HPS_POWER)) {
				violation(MODEL_UHCI_V_HUB_UNPOWERED);
				return 0;
			}
			if (!(hp->st & HPS_CONNECTION) || (hp->st & HPS_RESET))
				return 0;
			hp->st = (uint16_t)((hp->st | HPS_RESET) &
					    ~(HPS_ENABLE | HPS_SUSPEND));
			hp->rst_left = HUB_RESET_TICKS;
			hp->rsm_left = 0;
			hp->n_resets++;
			dev_bus_reset(&hp->dev);
			return 0;
		case F_PORT_POWER:
			if (!(hp->st & HPS_POWER)) {
				hp->st |= HPS_POWER;
				hp->pwr_wait = HUB_CONN_TICKS;
			}
			return 0;
		}
		return -1;
	}
	switch (f) {
	case F_PORT_ENABLE:
		hp->st &= ~(HPS_ENABLE | HPS_SUSPEND);
		hp->rsm_left = 0;
		return 0;
	case F_PORT_SUSPEND:
		hport_resume(hp);
		return 0;
	case F_PORT_POWER:
		hport_power_off(hp);
		return 0;
	case F_C_PORT_CONNECTION:
		hp->chg &= ~HPC_CONNECTION;
		return 0;
	case F_C_PORT_ENABLE:
		hp->chg &= ~HPC_ENABLE;
		return 0;
	case F_C_PORT_SUSPEND:
		hp->chg &= ~HPC_SUSPEND;
		return 0;
	case F_C_PORT_OVER_CURRENT:
		hp->chg &= ~HPC_OVER_CURRENT;
		return 0;
	case F_C_PORT_RESET:
		hp->chg &= ~HPC_RESET;
		return 0;
	}
	return -1;
}

/* hub class request (the hub is Configured); as ctl_request */
static int
hub_request(udev *d)
{
	struct hub *h = hub_of(d);
	const uint8_t *s = d->setup;
	uint8_t bm = s[0], req = s[1], *b = d->cbuf;
	unsigned wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	unsigned wl = s[6] | s[7] << 8, pn;
	struct hport *hp;

	if (!h)
		return -1;
	if (bm == 0xA0) {			/* hub, IN */
		if (req == REQ_GET_STATUS) {
			if (wv != 0 || wi != 0 || wl != 4)
				return -1;
			b[0] = b[1] = 0;	/* local power good, no OC */
			b[2] = (uint8_t)h->chg;
			b[3] = 0;
			return 4;
		}
		if (req == REQ_GET_DESCRIPTOR) {
			if (wv != 0x2900 || wi != 0)
				return -1;
			memcpy(b, hub_class_desc, sizeof hub_class_desc);
			return sizeof hub_class_desc;
		}
		return -1;
	}
	if (bm == 0x20) {			/* hub, OUT */
		if (req != REQ_CLEAR_FEATURE || wi != 0 || wl != 0)
			return -1;	/* incl. SetHubFeature, SetHubDescriptor */
		if (wv == F_C_HUB_LOCAL_POWER)
			h->chg &= ~1u;
		else if (wv == F_C_HUB_OVER_CURRENT)
			h->chg &= ~2u;
		else
			return -1;
		return 0;
	}
	if (bm != 0xA3 && bm != 0x23)
		return -1;
	if (bm == 0xA3 ? req != REQ_GET_STATUS :
	    req != REQ_CLEAR_FEATURE && req != REQ_SET_FEATURE)
		return -1;	/* incl. the TT requests */
	pn = wi & 0xff;
	if (pn < 1 || pn > HNPORT) {
		violation(MODEL_UHCI_V_HUB_PORT);
		return -1;
	}
	hp = &h->p[pn - 1];
	if (bm == 0xA3) {
		uint16_t ps = hport_status(hp);

		if (wv != 0 || (wi >> 8) != 0 || wl != 4)
			return -1;
		b[0] = ps & 0xff;
		b[1] = (uint8_t)(ps >> 8);
		b[2] = hp->chg & 0xff;
		b[3] = (uint8_t)(hp->chg >> 8);
		return 4;
	}
	/* the high byte of wIndex is only used by PORT_TEST/INDICATOR */
	if (wl != 0 || (wi >> 8) != 0)
		return -1;
	return hport_feature(hp, req == REQ_SET_FEATURE, wv);
}

/* the status change bitmap (USB 2.0 11.12.4) */
static uint8_t
hub_bitmap(struct hub *h)
{
	uint8_t m = h->chg ? 1 : 0;
	int i;

	for (i = 0; i < HNPORT; i++)
		if (h->p[i].chg)
			m |= (uint8_t)(1u << (i + 1));
	return m;
}

/* one frame of hub timers */
static void
hub_tick(struct hub *h)
{
	int i;

	for (i = 0; i < HNPORT; i++) {
		struct hport *hp = &h->p[i];

		if (hp->pwr_wait && --hp->pwr_wait == 0)
			hport_sense(hp);
		if (hp->rst_left && --hp->rst_left == 0) {
			hp->st &= ~HPS_RESET;
			if (hp->st & HPS_CONNECTION) {
				hp->st |= HPS_ENABLE;
				dev_reset_done(&hp->dev);
			}
			hp->chg |= HPC_RESET;
		}
		if (hp->rsm_left && --hp->rsm_left == 0) {
			hp->st &= ~HPS_SUSPEND;
			hp->chg |= HPC_SUSPEND;
		}
	}
}

/* ---- device: HID class (HID 1.11 ch. 7.2) -------------------------------- */

#define HID_GET_REPORT		0x01
#define HID_GET_IDLE		0x02
#define HID_GET_PROTOCOL	0x03
#define HID_SET_REPORT		0x09
#define HID_SET_IDLE		0x0A
#define HID_SET_PROTOCOL	0x0B

#define RT_INPUT		1
#define RT_OUTPUT		2

/* the device's current input report: a mouse's motion is not repeated */
static void
hid_current(udev *d, uint8_t *b)
{
	memcpy(b, d->klast, d->rlen);
	if (d->kind == K_MOUSE)
		b[1] = b[2] = b[3] = 0;
}

/*
 * HID class request to interface 0 (the device is Configured); as
 * ctl_request.  Neither device declares report IDs, so a non-zero report
 * ID is a request error.
 */
static int
hid_request(udev *d, int in, unsigned req, unsigned wv, unsigned wi,
	    unsigned wl)
{
	uint8_t *b = d->cbuf;
	unsigned rt = wv >> 8, rid = wv & 0xff;

	if (wi != 0)
		return -1;
	switch (req) {
	case HID_GET_REPORT:
		if (!in || rid != 0 || wl == 0)
			return -1;
		if (rt == RT_INPUT) {
			hid_current(d, b);
			return (int)d->rlen;
		}
		if (rt == RT_OUTPUT && d->kind == K_KBD) {
			b[0] = d->leds;
			return 1;
		}
		return -1;
	case HID_GET_IDLE:
		if (!in || rt != 0 || rid != 0 || wl != 1)
			return -1;
		b[0] = d->idle;
		return 1;
	case HID_GET_PROTOCOL:
		if (!in || wv != 0 || wl != 1)
			return -1;
		b[0] = d->proto;
		return 1;
	case HID_SET_REPORT:	/* keyboard output report: the LEDs */
		if (in || d->kind != K_KBD || rt != RT_OUTPUT || rid != 0 ||
		    wl < 1 || wl > 8)
			return -1;
		return 0;	/* recorded when the data stage ends */
	case HID_SET_IDLE:
		if (in || rid != 0 || wl != 0)
			return -1;
		d->idle = (uint8_t)rt;
		d->rpt_clk = clk;	/* ASSUMED: the period restarts */
		return 0;
	case HID_SET_PROTOCOL:
		if (in || wv > 1 || wl != 0)
			return -1;
		d->proto = (uint8_t)wv;
		return 0;
	}
	return -1;
}

/*
 * Handle a SETUP.  Returns -1 for a protocol STALL, else the number of IN
 * bytes prepared in cbuf (0 for OUT requests).
 */
static int
ctl_request(udev *d)
{
	const uint8_t *s = d->setup;
	uint8_t bm = s[0], req = s[1];
	unsigned wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	unsigned wl = s[6] | s[7] << 8;
	int type = (bm >> 5) & 3, rcp = bm & 0x1f, in = (bm & 0x80) != 0;
	uint8_t *b = d->cbuf, *h, *tog;

	if (type == 0 && d->state == MODEL_UHCI_DEV_DEFAULT &&
	    req != REQ_GET_DESCRIPTOR && req != REQ_SET_ADDRESS &&
	    req != REQ_GET_STATUS) {
		violation(MODEL_UHCI_V_REQ_STATE);
		return -1;
	}
	/* interface / endpoint (other than ep0) requests need Configured */
	if (d->state != MODEL_UHCI_DEV_CONFIGURED &&
	    ((rcp == 1 && !(type == 0 && req == REQ_GET_DESCRIPTOR)) ||
	     (rcp == 2 && (wi & 0x0f) != 0) || type == 1)) {
		violation(MODEL_UHCI_V_REQ_STATE);
		return -1;
	}

	if (type == 0) {
		switch (req) {
		case REQ_GET_STATUS:
			if (!in || wv != 0 || wl != 2)
				return -1;
			b[0] = b[1] = 0;
			if (rcp == 0)
				b[0] = (uint8_t)((d->rwake ? 2 : 0) |
						 (d->kind == K_HUB ? 1 : 0));
			else if (rcp == 1) {
				if (wi > (d->kind == K_BT ? 2u : 0u))
					return -1;
			} else if (rcp == 2) {
				if (!(h = ep_halt_ptr(d, wi, &tog)))
					return -1;
				b[0] = *h ? 1 : 0;
			} else
				return -1;
			return 2;
		case REQ_CLEAR_FEATURE:
		case REQ_SET_FEATURE:
			if (in || wl != 0)
				return -1;
			if (rcp == 0 && wv == 1) {	/* DEVICE_REMOTE_WAKEUP */
				d->rwake = req == REQ_SET_FEATURE;
				return 0;
			}
			if (rcp == 2 && wv == 0) {	/* ENDPOINT_HALT */
				if (!(h = ep_halt_ptr(d, wi, &tog)))
					return -1;
				if ((wi & 0x0f) == 0)
					return 0;
				if (req == REQ_SET_FEATURE)
					*h = 1;
				else {
					*h = 0;
					*tog = 0;
					d->n_clear_halts++;
				}
				return 0;
			}
			return -1;
		case REQ_SET_ADDRESS:
			if (in || rcp != 0 || wl != 0 || wi != 0 || wv > 127)
				return -1;
			if (d->state == MODEL_UHCI_DEV_CONFIGURED)
				violation(MODEL_UHCI_V_REQ_STATE);
			d->new_addr = (uint8_t)wv;
			d->addr_pending = 1;
			return 0;
		case REQ_GET_DESCRIPTOR:
			if (!in)
				return -1;
			if (rcp == 1) {		/* HID class descriptors */
				int kb = d->kind == K_KBD;

				if (!IS_HID(d) || wi != 0 || (wv & 0xff) != 0)
					return -1;
				if ((wv >> 8) == 0x22) {	/* report */
					if (kb) {
						memcpy(b, kbd_report_desc,
						       sizeof kbd_report_desc);
						return sizeof kbd_report_desc;
					}
					memcpy(b, mouse_report_desc,
					       sizeof mouse_report_desc);
					return sizeof mouse_report_desc;
				}
				if ((wv >> 8) == 0x21) {	/* HID */
					memcpy(b, (kb ? kbd_cfg_desc :
						   mouse_cfg_desc) + 18, 9);
					return 9;
				}
				return -1;	/* physical (0x23): none */
			}
			if (rcp != 0)
				return -1;
			switch (wv >> 8) {
			case 1:
				if (wv & 0xff)
					return -1;
				memcpy(b, dev_desc(d), 18);
				return 18;
			case 2: {
				const uint8_t *c;
				int n;

				if (wv & 0xff)
					return -1;
				c = cfg_desc(d, &n);
				memcpy(b, c, (size_t)n);
				return n;
			}
			case 3:
				return string_desc(d, wv & 0xff, b);
			default:	/* incl. device qualifier: FS-only */
				return -1;
			}
		case REQ_GET_CONFIGURATION:
			if (!in || rcp != 0 || wl != 1)
				return -1;
			b[0] = d->config;
			return 1;
		case REQ_SET_CONFIGURATION:
			if (in || rcp != 0 || wl != 0 || wv > 1)
				return -1;
			d->config = (uint8_t)wv;
			d->state = wv ? MODEL_UHCI_DEV_CONFIGURED
				      : MODEL_UHCI_DEV_ADDRESS;
			dev_clear_eps(d);
			d->bt.alt1 = 0;		/* USB 9.1.1.5 */
			d->rpt_clk = clk;	/* idle period starts */
			if (d->kind == K_HUB && !wv)
				hub_ports_off(d);
			return 0;
		case REQ_GET_INTERFACE:
			if (!in || rcp != 1 || wl != 1 ||
			    wi > (d->kind == K_BT ? 2u : 0u))
				return -1;
			b[0] = d->kind == K_BT && wi == 1 ? d->bt.alt1 : 0;
			return 1;
		case REQ_SET_INTERFACE:
			if (in || rcp != 1 || wl != 0)
				return -1;
			if (d->kind == K_BT) {
				if (wi > 2 || wv > (wi == 1 ? 5u : 0u))
					return -1;
				if (wi == 0) {	/* that interface's eps only */
					d->tog_in[1] = d->halt_in[1] = 0;
					d->tog_in[2] = d->halt_in[2] = 0;
					d->tog_out[2] = d->halt_out[2] = 0;
				} else if (wi == 1) {
					d->tog_in[3] = d->halt_in[3] = 0;
					d->tog_out[3] = d->halt_out[3] = 0;
					d->bt.alt1 = (uint8_t)wv;
				}
				return 0;
			}
			if (wi != 0 || wv != 0)
				return -1;
			dev_clear_eps(d);
			return 0;
		default:
			return -1;
		}
	}
	if (d->kind == K_HUB)
		return type == 1 ? hub_request(d) : -1;
	if (d->kind == K_BT)
		return type == 1 ? bt_request(d, bm, req, wv, wi, wl) : -1;
	if (type != 1 || rcp != 1 || (wi & 0xff) != 0)
		return -1;
	/* class requests to interface 0 */
	if (IS_HID(d))
		return hid_request(d, in, req, wv, wi, wl);
	switch (req) {
	case 0xFF:	/* Bulk-Only Mass Storage Reset */
		if (in || wv != 0 || wl != 0)
			return -1;
		d->bot = B_CBW;
		d->needs_reset = 0;
		return 0;
	case 0xFE:	/* GET_MAX_LUN */
		if (!in || wv != 0 || wl != 1)
			return -1;
		b[0] = 0;
		return 1;
	}
	return -1;
}

/* OUT data stage complete; returns -1 to stall the status stage */
static int
ctl_out_done(udev *d)
{
	if (d->kind == K_BT)
		return bt_out_done(d);
	if (d->kind == K_KBD && d->setup[1] == HID_SET_REPORT) {
		d->leds = d->cbuf[0];
		d->n_set_reports++;
		return 0;
	}
	return -1;
}

static int
ctl_setup(udev *d, int tog, const uint8_t *p, unsigned n)
{
	int r;
	unsigned wl;

	if (n != 8) {
		violation(MODEL_UHCI_V_SETUP_BAD);
		return H_NONE;
	}
	if (tog)
		violation(MODEL_UHCI_V_SETUP_BAD);
	if (d->ct != CT_IDLE && d->ct != CT_STALL)
		violation(MODEL_UHCI_V_SETUP_BUSY);
	memcpy(d->setup, p, 8);
	wl = p[6] | p[7] << 8;
	d->wlen = (uint16_t)wl;
	d->coff = 0;
	d->cdone = 0;
	d->addr_pending = 0;
	d->bt.cmd_pending = 0;		/* an unfinished command is dropped */
	d->tog_in[0] = d->tog_out[0] = 1;
	r = ctl_request(d);
	if (r < 0) {
		d->ct = CT_STALL;
	} else if (wl == 0) {
		d->ct = CT_STATUS_IN;
	} else if (p[0] & 0x80) {
		d->clen = (uint16_t)umin((unsigned)r, wl);
		d->ct = CT_DATA_IN;
	} else {
		if (wl > sizeof d->cbuf) {
			d->ct = CT_STALL;
		} else {
			d->clen = (uint16_t)wl;
			d->ct = CT_DATA_OUT;
		}
	}
	return H_ACK;
}

static int
ctl_in(udev *d, uint8_t *buf, unsigned *n, int *tog)
{
	switch (d->ct) {
	case CT_STALL:
		return H_STALL;
	case CT_DATA_IN:
		if (d->cdone)
			break;
		*n = umin(d->mps0, (unsigned)(d->clen - d->coff));
		memcpy(buf, d->cbuf + d->coff, *n);
		*tog = d->tog_in[0];
		return H_DATA;
	case CT_STATUS_IN:
		*n = 0;
		*tog = 1;
		return H_DATA;
	}
	violation(MODEL_UHCI_V_CTRL_SEQ);
	d->ct = CT_STALL;
	return H_STALL;
}

static void
ctl_in_ack(udev *d, unsigned n)
{
	if (d->ct == CT_DATA_IN) {
		d->coff = (uint16_t)(d->coff + n);
		d->tog_in[0] ^= 1;
		if (n < d->mps0 || d->coff >= d->wlen)
			d->cdone = 1;
	} else if (d->ct == CT_STATUS_IN) {
		if (d->addr_pending) {
			d->addr = d->new_addr;
			d->addr_pending = 0;
			if (d->state != MODEL_UHCI_DEV_CONFIGURED)
				d->state = d->addr ? MODEL_UHCI_DEV_ADDRESS
						   : MODEL_UHCI_DEV_DEFAULT;
		}
		d->ct = CT_IDLE;
		if (d->kind == K_BT && d->bt.cmd_pending)
			bt_command(d);
	}
}

static int
ctl_out(udev *d, int tog, const uint8_t *p, unsigned n)
{
	unsigned k;

	switch (d->ct) {
	case CT_STALL:
		return H_STALL;
	case CT_DATA_IN:	/* status stage (early termination allowed) */
		if (tog != 1) {
			violation(MODEL_UHCI_V_TOGGLE_OUT);
			return H_ACK;
		}
		if (n)
			violation(MODEL_UHCI_V_STATUS_LEN);
		d->ct = CT_IDLE;
		return H_ACK;
	case CT_DATA_OUT:
		if (n > d->mps0) {
			violation(MODEL_UHCI_V_OVERSIZE);
			return H_NONE;
		}
		if (tog != d->tog_out[0]) {
			violation(MODEL_UHCI_V_TOGGLE_OUT);
			return H_ACK;
		}
		d->tog_out[0] ^= 1;
		k = umin(n, (unsigned)(d->clen - d->coff));
		memcpy(d->cbuf + d->coff, p, k);
		d->coff = (uint16_t)(d->coff + k);
		if (d->coff >= d->clen || n < d->mps0)
			d->ct = ctl_out_done(d) < 0 ? CT_STALL : CT_STATUS_IN;
		return H_ACK;
	}
	violation(MODEL_UHCI_V_CTRL_SEQ);
	d->ct = CT_STALL;
	return H_STALL;
}

/* ---- device: mass storage (BOT + SCSI) ---------------------------------- */

#define CBW_SIG	0x43425355u
#define CSW_SIG	0x53425355u

/* the MODEL_MSC_NR_* class of a command (flaky card reader), 0 if none */
static unsigned
msc_nr_class(const uint8_t *cb)
{
	switch (cb[0]) {
	case 0x08:	/* READ(6) */
	case 0x28:	/* READ(10) */
	case 0xA8:	/* READ(12) */
	case 0x88:	/* READ(16) */
		return MODEL_MSC_NR_READ;
	case 0x25:	/* READ CAPACITY(10) */
		return MODEL_MSC_NR_CAP;
	case 0x9E:	/* SERVICE ACTION IN(16) / READ CAPACITY(16) */
		return (cb[1] & 0x1f) == 0x10 ? MODEL_MSC_NR_CAP : 0;
	case 0x00:	/* TEST UNIT READY */
		return MODEL_MSC_NR_TUR;
	}
	return 0;
}

/* Run one SCSI command; sets d->ddir/d->xfer-intended (returned), status */
static uint32_t
scsi_exec(udev *d, const uint8_t *cb)
{
	uint32_t lba, cnt, alloc;
	uint8_t *r = d->resp;

	d->use_img = 0;
	d->ddir = 0;
	d->cstatus = 0;
	/*
	 * SPC: after power-on a device reports UNIT ATTENTION (29/00) on the
	 * first command other than INQUIRY and REQUEST SENSE; REQUEST SENSE
	 * returns it and clears it.  Hosts must cope (autosense).
	 */
	if (d->ua && cb[0] != 0x12) {
		d->ua = 0;
		d->ua_reported++;
		msc_sense(d, 6, 0x29, 0);
		if (cb[0] != 0x03) {
			d->cstatus = 1;
			return 0;
		}
	}
	/* a card reader: the medium comes and goes, the device stays */
	if (d->medium_ua && cb[0] != 0x12 && cb[0] != 0x03) {
		d->medium_ua = 0;
		msc_sense(d, 6, 0x28, 0);
		d->cstatus = 1;
		return 0;
	}
	if (d->no_medium && cb[0] != 0x12 && cb[0] != 0x03 &&
	    cb[0] != 0x1E) {
		msc_sense(d, 2, 0x3A, 0);
		d->cstatus = 1;
		return 0;
	}
	/* a flaky card reader (model_uhci_msc_flaky): 06/28/00 once, then
	 * the armed commands fail; neither while the medium is absent */
	if (d->fl_ua && !d->no_medium && cb[0] != 0x12 && cb[0] != 0x03) {
		d->fl_ua = 0;
		d->fl_ua_n++;
		msc_sense(d, 6, 0x28, 0);
		d->cstatus = 1;
		return 0;
	}
	if (d->fl_left && !d->no_medium && (msc_nr_class(cb) & d->fl_ops)) {
		d->fl_left--;
		d->fl_failed++;
		msc_sense(d, d->fl_sk, d->fl_asc, d->fl_ascq);
		d->cstatus = 1;
		return 0;
	}
	if (cb[0] != 0x03)
		msc_sense(d, 0, 0, 0);
	switch (cb[0]) {
	case 0x00:	/* TEST UNIT READY */
	case 0x1B:	/* START STOP UNIT */
	case 0x35:	/* SYNCHRONIZE CACHE(10) */
		return 0;
	case 0x1E:	/* PREVENT ALLOW MEDIUM REMOVAL */
		d->prevent = cb[4] & 1;
		return 0;
	case 0x03:	/* REQUEST SENSE */
		memset(r, 0, 18);
		r[0] = 0x70;
		r[2] = d->sk;
		r[7] = 10;
		r[12] = d->asc;
		r[13] = d->ascq;
		msc_sense(d, 0, 0, 0);
		d->ddir = 1;
		return umin(cb[4], 18);
	case 0x12:	/* INQUIRY */
		if ((cb[1] & 1) || cb[2]) {
			msc_sense(d, 5, 0x24, 0);
			break;
		}
		memset(r, 0, 36);
		r[1] = 0x80;		/* removable */
		r[2] = 0x04;		/* SPC-2 */
		r[3] = 0x02;
		r[4] = 31;
		memcpy(r + 8, "UXMODEL ", 8);
		if (d->product[0]) {
			/* a test-set product id, blank padded */
			memset(r + 16, ' ', 16);
			memcpy(r + 16, d->product,
			       strnlen(d->product, sizeof d->product));
		} else
			memcpy(r + 16, "UHCI BOT DISK   ", 16);
		memcpy(r + 32, "1.00", 4);
		alloc = (uint32_t)cb[3] << 8 | cb[4];
		d->ddir = 1;
		return umin(alloc, 36);
	case 0x1A: {	/* MODE SENSE(6) */
		unsigned pc = cb[2] & 0x3f, n = 4;

		if (pc != 0x3f && pc != 0x08 && pc != 0x00) {
			msc_sense(d, 5, 0x24, 0);
			break;
		}
		memset(r, 0, 24);
		if (pc != 0x00) {
			r[4] = 0x08;
			r[5] = 0x12;
			n = 24;
		}
		r[0] = (uint8_t)(n - 1);
		d->ddir = 1;
		return umin(cb[4], n);
	}
	case 0x25:	/* READ CAPACITY(10) */
		put32be(r, d->blocks - 1);
		put32be(r + 4, 512);
		d->ddir = 1;
		return 8;
	case 0x28:	/* READ(10) */
	case 0x2A:	/* WRITE(10) */
		lba = (uint32_t)cb[2] << 24 | (uint32_t)cb[3] << 16 |
		      (uint32_t)cb[4] << 8 | cb[5];
		cnt = (uint32_t)cb[7] << 8 | cb[8];
		if ((uint64_t)lba + cnt > d->blocks) {
			msc_sense(d, 5, 0x21, 0);
			break;
		}
		d->use_img = 1;
		d->lba = lba;
		d->ddir = cnt ? (cb[0] == 0x28 ? 1 : 2) : 0;
		if (cb[0] == 0x28)
			d->m_rd_blk += cnt;
		else
			d->m_wr_blk += cnt;
		return cnt * 512;
	default:
		msc_sense(d, 5, 0x20, 0);	/* invalid command opcode */
		break;
	}
	d->cstatus = 1;
	d->ddir = 0;
	return 0;
}

static void
msc_to_csw(udev *d)
{
	d->bot = B_CSW;
	if (d->stall_after == 1)
		d->halt_in[1] = 1;
	else if (d->stall_after == 2)
		d->halt_out[2] = 1;
	d->stall_after = 0;
}

static int
msc_cbw(udev *d, const uint8_t *p, unsigned n)
{
	uint32_t dlen;
	int stall_now = 0;

	if (n != 31 || get32(p) != CBW_SIG || (p[14] & 0x1f) < 1 ||
	    (p[14] & 0x1f) > 16) {
		violation(MODEL_UHCI_V_BAD_CBW);
		d->needs_reset = 1;
		d->halt_in[1] = d->halt_out[2] = 1;
		return H_ACK;
	}
	d->m_cmds++;
	d->tag = get32(p + 4);
	d->h = get32(p + 8);
	d->hdir = d->h == 0 ? 0 : (p[12] & 0x80) ? 1 : 2;
	d->off = 0;
	d->stall_after = 0;
	if (p[13] & 0x0f) {
		msc_sense(d, 5, 0x25, 0);
		d->cstatus = 1;
		d->ddir = 0;
		d->use_img = 0;
		dlen = 0;
	} else
		dlen = scsi_exec(d, p + 15);
	if (dlen == 0)
		d->ddir = 0;

	/* the thirteen cases */
	d->xfer = 0;
	if (d->hdir == 0) {
		if (d->ddir)
			d->cstatus = 2;
	} else if (d->hdir == 1) {
		if (d->ddir == 2) {
			d->cstatus = 2;
			stall_now = 1;
		} else if (d->ddir == 0) {
			stall_now = 1;
		} else if (d->h < dlen) {
			d->xfer = d->h;
			d->cstatus = 2;
		} else {
			d->xfer = dlen;
			if (dlen < d->h && dlen % 64 == 0)
				d->stall_after = 1;
		}
	} else {
		if (d->ddir == 1) {
			d->cstatus = 2;
			stall_now = 2;
		} else if (d->ddir == 0) {
			stall_now = 2;
		} else if (d->h < dlen) {
			d->xfer = d->h;
			d->cstatus = 2;
		} else {
			d->xfer = dlen;
			if (dlen < d->h)
				d->stall_after = 2;
		}
	}
	d->residue = d->h - d->xfer;
	if (d->xfer == 0) {
		d->stall_after = stall_now;
		msc_to_csw(d);
	} else
		d->bot = d->hdir == 1 ? B_DIN : B_DOUT;
	return H_ACK;
}

static int
msc_out(udev *d, const uint8_t *p, unsigned n)
{
	unsigned k;

	switch (d->bot) {
	case B_CBW:
		return msc_cbw(d, p, n);
	case B_DOUT:
		k = umin(n, d->xfer - d->off);
		if (d->use_img)
			memcpy(d->image + (size_t)d->lba * 512 + d->off, p, k);
		d->off += k;
		if (d->off >= d->xfer || n < 64) {
			d->residue = d->h - d->off;
			msc_to_csw(d);
		}
		return H_ACK;
	}
	violation(MODEL_UHCI_V_BOT_SEQ);
	return H_NAK;
}

static int
msc_in(udev *d, uint8_t *buf, unsigned *n)
{
	if (d->bot == B_DIN) {
		*n = umin(64, d->xfer - d->off);
		if (d->use_img)
			memcpy(buf, d->image + (size_t)d->lba * 512 + d->off, *n);
		else
			memcpy(buf, d->resp + d->off, *n);
		return H_DATA;
	}
	if (d->bot == B_CSW) {
		put32(buf, CSW_SIG);
		put32(buf + 4, d->tag);
		put32(buf + 8, d->residue);
		buf[12] = d->cstatus;
		*n = 13;
		return H_DATA;
	}
	return H_NAK;
}

static void
msc_in_ack(udev *d, unsigned n)
{
	if (d->bot == B_DIN) {
		d->off += n;
		if (d->off >= d->xfer)
			msc_to_csw(d);
	} else if (d->bot == B_CSW)
		d->bot = B_CBW;
}

/* ---- device: token dispatch ------------------------------------------- */

static int
dev_ep_check(udev *d, int ep, int in)
{
	if (d->state != MODEL_UHCI_DEV_CONFIGURED) {
		violation(MODEL_UHCI_V_UNCONF_EP);
		return 0;
	}
	if ((in ? !ep_in_exists(d, ep) : !ep_out_exists(d, ep)) ||
	    (d->kind == K_BT && ep == 3)) {	/* 3: isochronous only */
		violation(MODEL_UHCI_V_NO_EP);
		return 0;
	}
	if (d->needs_reset) {
		d->halt_in[1] = d->halt_out[2] = 1;
	}
	return 1;
}

static int
dev_setup(udev *d, int ep, int tog, const uint8_t *p, unsigned n)
{
	int r;

	if (d->kind == K_UVC) {
		r = model_uvc_setup(d->cam, ep, tog, p, n);
		uvc_sync(d);
		return r;
	}
	if (ep != 0) {
		violation(MODEL_UHCI_V_SETUP_BAD);
		return H_NONE;
	}
	return ctl_setup(d, tog, p, n);
}

static int
dev_out(udev *d, int ep, int tog, const uint8_t *p, unsigned n)
{
	int r;

	if (d->kind == K_UVC) {
		r = model_uvc_out(d->cam, ep, tog, p, n);
		uvc_sync(d);
		return r;
	}
	if (ep == 0)
		return ctl_out(d, tog, p, n);
	if (!dev_ep_check(d, ep, 0))
		return H_NONE;
	if (d->halt_out[ep])
		return H_STALL;
	if (n > ep_mps(d, ep)) {
		violation(MODEL_UHCI_V_OVERSIZE);
		return H_NONE;
	}
	if (tog != d->tog_out[ep]) {
		violation(MODEL_UHCI_V_TOGGLE_OUT);
		return H_ACK;
	}
	/* only the MSC and the BT controller have OUT endpoints */
	r = d->kind == K_BT ? bt_acl_out(d, p, n) : msc_out(d, p, n);
	if (r == H_ACK)
		d->tog_out[ep] ^= 1;
	return r;
}

static int
dev_in(udev *d, int ep, uint8_t *buf, unsigned *n, int *tog)
{
	int r;

	if (d->kind == K_UVC) {
		r = model_uvc_in(d->cam, ep, buf, n, tog);
		uvc_sync(d);
		return r;
	}
	if (ep == 0)
		return ctl_in(d, buf, n, tog);
	if (!dev_ep_check(d, ep, 1))
		return H_NONE;
	if (d->halt_in[ep])
		return H_STALL;
	if (IS_HID(d)) {
		/*
		 * HID 7.2.4: a change (a queued report) goes out at once; with
		 * no change, NAK until the idle period (4 ms units, 0 = never)
		 * has passed since the last report, then repeat the current one.
		 */
		if (d->kqn) {
			memcpy(buf, d->kq[d->kqh], d->rlen);
			d->in_rep = 0;
		} else if (d->idle &&
			   clk - d->rpt_clk >= (unsigned long)d->idle * 4) {
			hid_current(d, buf);
			d->in_rep = 1;
		} else
			return H_NAK;
		*n = d->rlen;
		r = H_DATA;
	} else if (d->kind == K_HUB) {
		struct hub *h = hub_of(d);

		if (!h || !(buf[0] = hub_bitmap(h)))
			return H_NAK;
		*n = 1;
		r = H_DATA;
	} else if (d->kind == K_BT)
		r = ep == 1 ? bt_evt_in(&d->bt, buf, n)
			    : bt_acl_in(&d->bt, buf, n);
	else
		r = msc_in(d, buf, n);
	*tog = d->tog_in[ep];
	return r;
}

static void
dev_in_ack(udev *d, int ep, unsigned n)
{
	if (d->kind == K_UVC) {
		model_uvc_in_ack(d->cam, ep, n);
		uvc_sync(d);
		return;
	}
	if (ep == 0) {
		ctl_in_ack(d, n);
		return;
	}
	d->tog_in[ep] ^= 1;
	if (IS_HID(d)) {
		d->rpt_clk = clk;
		if (d->in_rep)
			d->n_repeats++;
		else {
			d->kqh = (d->kqh + 1) % KQ;
			d->kqn--;
			d->n_sent++;
		}
		d->in_rep = 0;
	} else if (d->kind == K_MSC)
		msc_in_ack(d, n);
	else if (d->kind == K_BT) {
		if (ep == 1)
			bt_evt_ack(&d->bt, n);
		else
			bt_acl_ack(&d->bt, n);
	}
}

/* ---- the root hub ----------------------------------------------------------- */

static int
port_live(struct port *pt)
{
	return pt->dev.kind && !greset;
}

static uint16_t
portsc_read(struct port *pt)
{
	uint16_t v = PS_ONE;
	udev *d = &pt->dev;

	if (greset)
		return v;
	v |= pt->sc & (PS_CSC | PS_PED | PS_PEDC | PS_RD | PS_PR | PS_SUSP);
	if (port_live(pt)) {
		v |= PS_CCS;
		if (d->ls)
			v |= PS_LSDA;
		if (!(pt->sc & PS_PR)) {
			int k = (pt->sc & PS_RD) != 0;

			/* J: FS D+ high, LS D- high; K the opposite */
			v |= (d->ls ^ k) ? PS_DM : PS_DP;
		}
	}
	return v;
}

static void
portsc_write(struct port *pt, uint16_t v)
{
	udev *d = &pt->dev;

	if (greset) {
		n_greset_write++;
		return;
	}
	if (v & PS_RSVD_W)
		n_rsvd++;
	pt->sc &= ~(v & (PS_CSC | PS_PEDC));
	if ((v & PS_PR) && !(pt->sc & PS_PR)) {
		pt->sc |= PS_PR;
		pt->sc &= ~PS_PED;
		pt->pr_ticks = 0;
		pt->reset_done = 0;
		dev_bus_reset(d);
	} else if (!(v & PS_PR) && (pt->sc & PS_PR)) {
		pt->sc &= ~PS_PR;
		if (d->kind) {
			if (pt->pr_ticks < 10)
				violation(MODEL_UHCI_V_SHORT_RESET);
			dev_reset_done(d);
			pt->reset_done = 1;
		}
	}
	if (v & PS_PED) {
		if (!(pt->sc & PS_PED)) {
			if (pt->reset_done && d->kind && !(pt->sc & PS_PR))
				pt->sc |= PS_PED;
			else
				n_enable_refused++;
		}
	} else
		pt->sc &= ~PS_PED;
	pt->sc = (uint16_t)((pt->sc & ~(PS_RD | PS_SUSP)) |
			    (v & (PS_RD | PS_SUSP)));
}

/* HCRESET effect on the ports: bits [8,3:0] reset, connections re-seen */
static void
ports_hcreset(void)
{
	int i;

	for (i = 0; i < NPORT; i++) {
		ports[i].sc &= ~(PS_CSC | PS_PED | PS_PEDC);
		ports[i].reset_done = 0;
		if (ports[i].dev.kind)
			ports[i].sc |= PS_CSC;
	}
}

/* ---- controller resets ------------------------------------------------------ */

static void
regs_poweron(void)
{
	cmd = 0;
	sts = 0;
	intr = 0;
	frnum = 0;
	sofmod = 64;
	halted = 1;
	ioc_cause = sp_cause = 0;
}

static void
hc_reset(void)
{
	n_hcresets++;
	regs_poweron();
	ports_hcreset();
}

static void
greset_begin(void)
{
	int i;

	n_gresets++;
	regs_poweron();
	flbase = 0;
	greset = 1;
	cmd = CMD_GRESET;
	for (i = 0; i < NPORT; i++) {
		ports[i].sc = 0;
		ports[i].reset_done = 0;
		dev_bus_reset(&ports[i].dev);
	}
}

static void
greset_end(void)
{
	int i;

	greset = 0;
	cmd = 0;
	for (i = 0; i < NPORT; i++)
		if (ports[i].dev.kind) {
			dev_reset_done(&ports[i].dev);
			ports[i].sc |= PS_CSC;
		}
}

/* ---- register access ---------------------------------------------------------- */

static int
width_ok(uint32_t off, uint32_t width)
{
	switch (off) {
	case R_CMD: case R_STS: case R_INTR: case R_FRNUM:
	case R_PORTSC1: case R_PORTSC2:
		return width == 2;
	case R_FLBASE:
		return width == 4;
	case R_SOFMOD:
		return width == 1;
	}
	return 0;
}

uint32_t
model_uhci_io_read(uint32_t off, uint32_t width)
{
	uint16_t v;

	if (!width_ok(off, width)) {
		n_bad_width++;
		return width == 1 ? 0xffu : width == 2 ? 0xffffu : 0xffffffffu;
	}
	switch (off) {
	case R_CMD:
		v = cmd;
		if (hcreset_busy) {
			v |= CMD_HCRESET;
			hcreset_busy = 0;
		}
		return v;
	case R_STS:
		return sts | (halted ? STS_HALTED : 0);
	case R_INTR:
		return intr;
	case R_FRNUM:
		return frnum;
	case R_FLBASE:
		return flbase;
	case R_SOFMOD:
		return sofmod;
	case R_PORTSC1:
		return portsc_read(&ports[0]);
	default:
		return portsc_read(&ports[1]);
	}
}

static void
cmd_write(uint16_t v)
{
	if (greset) {
		if (!(v & CMD_GRESET))
			greset_end();
		return;
	}
	if (v & CMD_GRESET) {
		greset_begin();
		return;
	}
	if (v & CMD_HCRESET) {
		hc_reset();
		hcreset_busy = 1;
		return;
	}
	if (v & 0xff00)
		n_rsvd++;
	if ((v & CMD_EGSM) && (v & CMD_RS))
		n_run_write++;
	if ((v & CMD_RS) && !(cmd & CMD_RS))
		halted = 0;
	cmd = v & 0x00ff;
}

void
model_uhci_io_write(uint32_t off, uint32_t width, uint32_t val)
{
	if (!width_ok(off, width)) {
		n_bad_width++;
		return;
	}
	if (greset && off != R_CMD && off != R_PORTSC1 && off != R_PORTSC2) {
		n_greset_write++;
		return;
	}
	switch (off) {
	case R_CMD:
		cmd_write((uint16_t)val);
		break;
	case R_STS:
		if (val & 0xffc0)
			n_rsvd++;
		sts &= ~(val & 0x1f);
		if (val & STS_USBINT)
			ioc_cause = sp_cause = 0;
		break;
	case R_INTR:
		if (val & 0xfff0)
			n_rsvd++;
		intr = val & 0x0f;
		break;
	case R_FRNUM:
		if (!halted) {
			n_run_write++;
			break;
		}
		if (val & 0xf800)
			n_rsvd++;
		frnum = val & 0x07ff;
		break;
	case R_FLBASE:
		if (val & 0xfff)
			n_rsvd++;
		flbase = val & ~0xfffu;
		break;
	case R_SOFMOD:
		if (val & 0x80)
			n_rsvd++;
		sofmod = val & 0x7f;
		break;
	case R_PORTSC1:
		portsc_write(&ports[0], (uint16_t)val);
		break;
	default:
		portsc_write(&ports[1], (uint16_t)val);
		break;
	}
}

static int irq_cause(void);

/* USBIRQS (bit 12) shows the controller's interrupt before routing */
uint16_t
model_uhci_legsup_read(void)
{
	return (uint16_t)(legsup | (irq_cause() ? LEG_USBIRQS : 0));
}

void
model_uhci_legsup_write(uint16_t v)
{
	legsup &= ~(v & LEG_W1C);
	legsup = (uint16_t)((legsup & ~LEG_RW) | (v & LEG_RW));
}

/* ---- schedule execution ----------------------------------------------------- */

/* route() helper: does device d take a token at address a, speed ls? */
static void
route_one(udev *d, int a, int ls, udev **hit, int *nhit, int *wrong_speed)
{
	if (d->state < MODEL_UHCI_DEV_DEFAULT || d->addr != a)
		return;
	if (d->ls != ls) {	/* the device never sees the packet */
		*wrong_speed = d->ls;
		return;
	}
	*hit = d;
	(*nhit)++;
}

/* which device sees a token at address a, speed ls; NULL = nobody */
static udev *
route(int a, int ls)
{
	udev *hit = NULL;
	int i, j, nhit = 0, wrong_speed = -1;

	for (i = 0; i < NPORT; i++) {
		struct port *pt = &ports[i];
		udev *d = &pt->dev;

		if (!d->kind || !(pt->sc & PS_PED) || (pt->sc & (PS_PR | PS_SUSP)))
			continue;
		route_one(d, a, ls, &hit, &nhit, &wrong_speed);
		if (d->kind != K_HUB || d->state != MODEL_UHCI_DEV_CONFIGURED)
			continue;
		/* the hub repeats to enabled, active downstream ports */
		for (j = 0; j < HNPORT; j++) {
			struct hport *hp = &pt->hub.p[j];

			if (!hp->dev.kind || !(hp->st & HPS_ENABLE) ||
			    (hp->st & (HPS_RESET | HPS_SUSPEND)))
				continue;
			route_one(&hp->dev, a, ls, &hit, &nhit, &wrong_speed);
		}
	}
	if (nhit > 1) {
		violation(MODEL_UHCI_V_COLLISION);
		return NULL;
	}
	if (!hit && wrong_speed >= 0)
		violation(wrong_speed ? MODEL_UHCI_V_LS_NO_LSBIT
				      : MODEL_UHCI_V_LSBIT_FS);
	return hit;
}

enum { X_OK, X_SHORT, X_NOPROG, X_INACTIVE, X_NOBUDGET, X_FATAL };

/* isochronous / interrupt byte times of this frame (ASSUMED 90 % cap) */
static void
periodic_charge(int cost)
{
	pbytes += cost;
	if (pbytes > PERIODIC_MAX && !pviol) {
		violation(MODEL_UHCI_V_FRAME_BUDGET);
		pviol = 1;
	}
}

static int
exec_td(uint32_t a, int queued, uint32_t *nlink)
{
	uint8_t *t, *mem, pkt[MAX_PKT];
	uint32_t ctrl, tok, buf, ml, nc;
	unsigned len, n = 0, pid, addr, ep, cerr;
	int tog, dtog = 0, h, ls, cost, unit, res, retired, err = 0;
	udev *d;

	if (!(t = dma(a, 16)))
		return X_FATAL;
	*nlink = get32(t);
	ctrl = get32(t + 4);
	tok = get32(t + 8);
	buf = get32(t + 12);
	if (!(ctrl & TD_ACTIVE))
		return X_INACTIVE;
	pid = tok & 0xff;
	addr = (tok >> 8) & 0x7f;
	ep = (tok >> 15) & 0x0f;
	tog = (tok >> 19) & 1;
	ml = tok >> 21;
	if ((pid != PID_SETUP && pid != PID_IN && pid != PID_OUT) ||
	    (ml > 0x4ff && ml != 0x7ff)) {
		n_hcpe++;
		logmsg("HC process error: bad TD token at", a);
		hc_fatal(STS_HCPE);
		return X_FATAL;
	}
	len = (ml + 1) & 0x7ff;
	ls = (ctrl & TD_LS) != 0;
	unit = ls ? 8 : 1;
	cost = ((int)len + TXN_OVERHEAD) * unit;
	if (cost > budget && budget < FRAME_BUDGET && !(ctrl & TD_IOS))
		return X_NOBUDGET;
	budget -= cost;
	txn++;
	n_txn++;
	n_tds++;
	if (cmd & CMD_SWDBG) {
		/* one transaction, then stop (FRNUM is not advanced) */
		cmd &= ~CMD_RS;
		halted = 1;
		stop_frame = 1;
		swdbg_stop = 1;
	}

	if (pid != PID_IN && len) {
		if (!(mem = dma(buf, len)))
			return X_FATAL;
		memcpy(pkt, mem, len);
	}

	nc = ctrl & ~(TD_STATUS | TD_ACTLEN);
	if (ctrl & TD_IOS) {
		n_isoc++;
		periodic_charge(cost);
		d = route((int)addr, ls);
		if (d && pid == PID_IN && d->kind == K_UVC &&
		    model_uvc_isoc_ep(d->cam, (int)(ep | 0x80))) {
			h = model_uvc_isoc_in(d->cam, (int)ep, 1, pkt, &n);
			if (h != H_DATA) {
				n_timeouts++;
				nc |= TD_CRCTO | TD_ACTLEN;
				err_pend = 1;
			} else if (n > len) {
				n_babble++;
				nc |= TD_STALLED | TD_BABBLE | TD_ACTLEN;
				err_pend = 1;
			} else {
				if (n) {
					if (!(mem = dma(buf, n)))
						return X_FATAL;
					memcpy(mem, pkt, n);
				}
				n_isoc_bytes += n;
				nc |= (n - 1) & TD_ACTLEN;
			}
		} else if (d && d->kind == K_BT && ep == 3 && d->bt.alt1 &&
			   d->state == MODEL_UHCI_DEV_CONFIGURED) {
			/* the BT controller's SCO endpoint in a non-zero alt
			   setting takes it (no data is modelled) */
			if (pid == PID_IN)
				nc |= TD_CRCTO | TD_ACTLEN;
			else
				nc |= (len - 1) & TD_ACTLEN;
		} else {
			if (d && (d->kind != K_UVC || !model_uvc_isoc_ep(
			    d->cam, (int)(ep | (pid == PID_IN ? 0x80 : 0)))))
				violation(MODEL_UHCI_V_ISO);
			if (pid == PID_IN) {
				n_timeouts++;
				nc |= TD_CRCTO | TD_ACTLEN;
				err_pend = 1;
			} else {
				nc |= (len - 1) & TD_ACTLEN;
				n_isoc_bytes += len;
			}
		}
		put32(t + 4, nc);
		if (ctrl & TD_IOC)
			ioc_pend = 1;
		return X_OK;
	}

	d = route((int)addr, ls);
	if (d && ep != 0 && (IS_HID(d) || d->kind == K_HUB))
		periodic_charge(cost);	/* an interrupt endpoint */
	res = X_NOPROG;
	h = H_NONE;
	if (d) {
		if (pid == PID_SETUP)
			h = dev_setup(d, (int)ep, tog, pkt, len);
		else if (pid == PID_OUT)
			h = dev_out(d, (int)ep, tog, pkt, len);
		else
			h = dev_in(d, (int)ep, pkt, &n, &dtog);
	}
	switch (h) {
	case H_ACK:
		n = pid == PID_IN ? 0 : len;
		nc |= (n - 1) & TD_ACTLEN;
		res = X_OK;
		break;
	case H_DATA:
		if (n > len) {
			n_babble++;
			nc |= TD_STALLED | TD_BABBLE | TD_ACTLEN;
			err = 1;
			break;
		}
		if (dtog != tog) {
			violation(MODEL_UHCI_V_TOGGLE_IN);
			dev_in_ack(d, (int)ep, n);
			nc |= TD_ACTIVE | TD_ACTLEN;
			break;
		}
		if (n) {
			if (!(mem = dma(buf, n)))
				return X_FATAL;
			memcpy(mem, pkt, n);
		}
		dev_in_ack(d, (int)ep, n);
		nc |= (n - 1) & TD_ACTLEN;
		res = X_OK;
		if (n < len && (ctrl & TD_SPD)) {
			sp_pend = 1;
			if (queued)
				res = X_SHORT;
		}
		break;
	case H_NAK:
		n_naks++;
		nc |= TD_ACTIVE | TD_NAK | TD_ACTLEN;
		break;
	case H_STALL:
		n_stalls++;
		nc |= TD_STALLED | TD_ACTLEN;
		err = 1;
		break;
	default:	/* no handshake: timeout */
		n_timeouts++;
		cerr = (ctrl & TD_CERR) >> TD_CERR_SH;
		nc |= TD_CRCTO | TD_ACTLEN;
		if (cerr == 0) {
			nc |= TD_ACTIVE;
		} else if (--cerr == 0) {
			nc |= TD_STALLED;
			err = 1;
		} else
			nc |= TD_ACTIVE;
		nc = (nc & ~TD_CERR) | cerr << TD_CERR_SH;
		break;
	}
	if (n == 0 && h != H_DATA && h != H_ACK)
		budget += (int)len * unit;	/* no data moved */
	put32(t + 4, nc);
	retired = !(nc & TD_ACTIVE);
	if (retired && (ctrl & TD_IOC))
		ioc_pend = 1;
	if (err)
		err_pend = 1;
	return res;
}

/* 1 = this QH was seen in this frame with no transaction since */
static int
qh_idle_revisit(uint32_t a)
{
	unsigned hsh = ((a >> 4) * 2654435761u) >> 22, i;

	for (i = 0; i < QHT; i++) {
		unsigned j = (hsh + i) & (QHT - 1);

		if (qht[j].gen != qgen) {
			qht[j].gen = qgen;
			qht[j].addr = a;
			qht[j].txn = txn;
			return 0;
		}
		if (qht[j].addr == a) {
			if (qht[j].txn == txn)
				return 1;
			qht[j].txn = txn;
			return 0;
		}
	}
	return 0;
}

static void
run_frame(void)
{
	uint8_t *p, *q;
	uint32_t link, head, elem, tl;
	int elems = 0, r;

	budget = FRAME_BUDGET;
	pbytes = pviol = 0;
	fatal = stop_frame = swdbg_stop = 0;
	if (++qgen == 0)
		qgen = 1;
	if (!(p = dma(flbase + (frnum & 0x3ffu) * 4, 4)))
		return;
	link = get32(p);
	while (!(link & LP_T) && !fatal && !stop_frame) {
		uint32_t a = link & ~0xfu;

		if (++elems > MAX_ELEMS)
			goto loop;
		if (!(link & LP_Q)) {
			r = exec_td(a, 0, &tl);
			if (r == X_FATAL || r == X_NOBUDGET)
				return;
			link = tl;
			continue;
		}
		if (qh_idle_revisit(a)) {
			n_idle_loops++;
			return;
		}
		if (!(q = dma(a, 8)))
			return;
		head = get32(q);
		elem = get32(q + 4);
		for (;;) {
			if (elem & LP_T) {
				link = head;
				break;
			}
			if (elem & LP_Q) {
				n_nested++;
				link = elem;
				break;
			}
			if (++elems > MAX_ELEMS)
				goto loop;
			r = exec_td(elem & ~0xfu, 1, &tl);
			if (r == X_FATAL || r == X_NOBUDGET)
				return;
			if (r == X_OK) {
				put32(q + 4, tl);
				elem = tl;
				if ((tl & LP_VF) && !(tl & LP_T) && !stop_frame)
					continue;
			}
			link = head;
			break;
		}
	}
	return;
loop:
	n_loops++;
	logmsg("schedule loop guard: frame stopped, FRNUM", frnum);
}

void
model_uhci_tick(void)
{
	int i;

	hcreset_busy = 0;
	if (greset)
		return;
	clk++;
	for (i = 0; i < NPORT; i++) {
		if (ports[i].dev.kind == K_UVC)
			model_uvc_clock(ports[i].dev.cam,
					  (uint64_t)clk * 8, frnum & 0x7ffu);
		if (ports[i].sc & PS_PR)
			ports[i].pr_ticks++;
		if (ports[i].dev.kind == K_HUB)
			hub_tick(&ports[i].hub);
	}
	if (!(cmd & CMD_RS)) {
		halted = 1;
		return;
	}
	if (halted)
		return;
	if (!bus_master) {
		n_no_master++;
		frnum = (frnum + 1) & 0x7ff;
		return;
	}
	ioc_pend = sp_pend = err_pend = 0;
	run_frame();
	n_frames++;
	if (ioc_pend || sp_pend) {
		sts |= STS_USBINT;
		ioc_cause |= ioc_pend;
		sp_cause |= sp_pend;
	}
	if (err_pend)
		sts |= STS_ERR;
	if (!fatal && !swdbg_stop)
		frnum = (frnum + 1) & 0x7ff;
}

/* interrupt line (before the LEGSUP routing gate) */
static int
irq_cause(void)
{
	if ((sts & STS_USBINT) && ((ioc_cause && (intr & INTR_IOC)) ||
				   (sp_cause && (intr & INTR_SP))))
		return 1;
	if ((sts & STS_ERR) && (intr & INTR_TOCRC))
		return 1;
	if ((sts & STS_RD) && (intr & INTR_RESUME))
		return 1;
	return (sts & (STS_HSE | STS_HCPE)) != 0;
}

int
model_uhci_irq_level(void)
{
	return irq_cause() && (legsup & LEG_PIRQDEN);
}

/* ---- devices: attach / detach / input -------------------------------------- */

static void
dev_init(udev *d, int kind, int ls)
{
	memset(d, 0, sizeof *d);
	d->kind = kind;
	d->ls = ls;
	d->mps0 = kind == K_KBD || kind == K_MOUSE ? 8 : 64;
	d->rlen = kind == K_MOUSE ? 4 : 8;
	d->proto = 1;
	d->idle = kind == K_KBD ? 125 : 0;
	d->rpt_clk = clk;
	d->ua = kind == K_MSC;
	d->state = MODEL_UHCI_DEV_POWERED;
	if (kind == K_BT)
		bt_defaults(&d->bt);
}

static int
attach(int port, int kind, int ls)
{
	struct port *pt;
	udev *d;
	model_uvc_t *cam = NULL;

	if (port < 0 || port >= NPORT || ports[port].dev.kind)
		return -1;
	if (kind == K_UVC && (!model_uvc_new || !(cam = model_uvc_new(0))))
		return -1;
	pt = &ports[port];
	d = &pt->dev;
	dev_init(d, kind, ls);
	d->cam = cam;
	memset(&pt->hub, 0, sizeof pt->hub);
	if (pt->sc & PS_PR)
		dev_bus_reset(d);
	if (pt->sc & PS_PR)
		d->state = MODEL_UHCI_DEV_RESET;
	pt->reset_done = 0;
	if (!greset)
		pt->sc |= PS_CSC;
	return 0;
}

int
model_uhci_attach_kbd(int port, int low_speed)
{
	return attach(port, K_KBD, low_speed != 0);
}

int
model_uhci_attach_uvc(int port)
{
	return attach(port, K_UVC, 0);
}

struct model_uvc *
model_uhci_uvc(int port)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_UVC)
		return NULL;
	return ports[port].dev.cam;
}

int
model_uhci_attach_msc(int port, uint8_t *image, uint32_t blocks)
{
	if (!image || !blocks || attach(port, K_MSC, 0) < 0)
		return -1;
	ports[port].dev.image = image;
	ports[port].dev.blocks = blocks;
	return 0;
}

/* the HC disables the port (as after babble): the device stays, unseen */
int
model_uhci_port_disable(int port)
{
	struct port *pt;

	if (port < 0 || port >= NPORT || !(ports[port].sc & PS_PED))
		return -1;
	pt = &ports[port];
	pt->sc &= ~PS_PED;
	pt->sc |= PS_PEDC;
	return 0;
}

void
model_uhci_detach(int port)
{
	struct port *pt;

	if (port < 0 || port >= NPORT || !ports[port].dev.kind)
		return;
	pt = &ports[port];
	if (pt->dev.kind == K_UVC)
		model_uvc_free(pt->dev.cam);
	memset(&pt->dev, 0, sizeof pt->dev);
	memset(&pt->hub, 0, sizeof pt->hub);	/* all below the hub goes */
	pt->reset_done = 0;
	if (greset)
		return;
	if (pt->sc & PS_PED)
		pt->sc |= PS_PEDC;
	pt->sc &= ~PS_PED;
	pt->sc |= PS_CSC;
}

/* queue an input report (d->rlen bytes); it becomes the current one */
static int
hid_queue(udev *d, const uint8_t *report)
{
	memcpy(d->klast, report, d->rlen);
	if (d->kqn == KQ) {
		n_kq_drops++;
		return -1;
	}
	memcpy(d->kq[(d->kqh + d->kqn) % KQ], report, d->rlen);
	d->kqn++;
	return 0;
}

/* input on a HID device on a root port: remote wakeup, then queue */
static int
root_hid_input(struct port *pt, const uint8_t *report)
{
	udev *d = &pt->dev;

	if (d->rwake) {
		if ((cmd & CMD_EGSM) && halted) {
			sts |= STS_RD;
			cmd |= CMD_FGR;
			n_wakeups++;
		} else if (pt->sc & PS_SUSP) {
			pt->sc |= PS_RD;
			n_wakeups++;
		}
	}
	return hid_queue(d, report);
}

int
model_uhci_kbd_press(int port, const uint8_t report[8])
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_KBD)
		return -1;
	return root_hid_input(&ports[port], report);
}

/* ---- hub: attach / detach / input / state -------------------------------- */

int
model_uhci_attach_hub(int port)
{
	return attach(port, K_HUB, 0);
}

static struct hport *
hport_get(int port, int hport)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_HUB ||
	    hport < 0 || hport >= HNPORT)
		return NULL;
	return &ports[port].hub.p[hport];
}

static struct hport *
hub_attach(int port, int hport, int kind, int ls)
{
	struct hport *hp = hport_get(port, hport);

	if (!hp || hp->dev.kind)
		return NULL;
	dev_init(&hp->dev, kind, ls);
	hport_sense(hp);
	return hp;
}

int
model_uhci_hub_attach_kbd(int port, int hport, int low_speed)
{
	return hub_attach(port, hport, K_KBD, low_speed != 0) ? 0 : -1;
}

int
model_uhci_hub_attach_msc(int port, int hport, uint8_t *image,
			    uint32_t blocks)
{
	struct hport *hp;

	if (!image || !blocks || !(hp = hub_attach(port, hport, K_MSC, 0)))
		return -1;
	hp->dev.image = image;
	hp->dev.blocks = blocks;
	return 0;
}

void
model_uhci_hub_detach(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	if (!hp || !hp->dev.kind)
		return;
	memset(&hp->dev, 0, sizeof hp->dev);
	hport_sense(hp);
}

/* input on a HID device behind the hub: remote wakeup, then queue */
static int
hub_hid_input(struct hport *hp, const uint8_t *report)
{
	udev *d = &hp->dev;

	/* remote wakeup resumes the hub port; the hub cannot wake the bus */
	if (d->rwake && (hp->st & HPS_SUSPEND) && !hp->rsm_left) {
		hport_resume(hp);
		n_wakeups++;
	}
	return hid_queue(d, report);
}

int
model_uhci_hub_kbd_press(int port, int hport, const uint8_t report[8])
{
	struct hport *hp = hport_get(port, hport);

	if (!hp || hp->dev.kind != K_KBD)
		return -1;
	return hub_hid_input(hp, report);
}

int
model_uhci_hub_configured(int port)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_HUB)
		return -1;
	return ports[port].dev.state == MODEL_UHCI_DEV_CONFIGURED;
}

int
model_uhci_hub_port_power(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp ? (hp->st & HPS_POWER) != 0 : -1;
}

long
model_uhci_hub_port_status(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp ? (long)hport_status(hp) | (long)hp->chg << 16 : -1;
}

unsigned long
model_uhci_hub_port_resets(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp ? hp->n_resets : 0;
}

static udev *
hdev(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp && hp->dev.kind ? &hp->dev : NULL;
}

int
model_uhci_hub_dev_state(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->state : -1;
}

int
model_uhci_hub_dev_addr(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->addr : -1;
}

int
model_uhci_hub_dev_config(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->config : -1;
}

static int
msc_medium(udev *d, uint8_t *image, uint32_t blocks)
{
	if (!d || d->kind != K_MSC)
		return -1;
	if (!image || !blocks) {
		d->no_medium = 1;
		d->medium_ua = 0;
		return 0;
	}
	d->image = image;
	d->blocks = blocks;
	d->no_medium = 0;
	d->medium_ua = 1;
	return 0;
}

/* remove the medium (image NULL) or insert / swap one: 06/28/00 next */
int
model_uhci_msc_medium(int port, uint8_t *image, uint32_t blocks)
{
	return port >= 0 && port < NPORT ?
		msc_medium(&ports[port].dev, image, blocks) : -1;
}

int
model_uhci_hub_msc_medium(int port, int hport, uint8_t *image,
			    uint32_t blocks)
{
	return msc_medium(hdev(port, hport), image, blocks);
}

/* INQUIRY product id of a disk behind the hub (up to 16 characters) */
int
model_uhci_hub_msc_product(int port, int hport, const char *product)
{
	udev *d = hdev(port, hport);

	if (!d || d->kind != K_MSC)
		return -1;
	memset(d->product, 0, sizeof d->product);
	memcpy(d->product, product, strnlen(product, sizeof d->product));
	return 0;
}

unsigned long
model_uhci_hub_msc_ua_reported(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d && d->kind == K_MSC ? d->ua_reported : 0;
}

/* ---- init, counters, dump ---------------------------------------------------- */

void *
model_uhci_init(void)
{
	int i;

	for (i = 0; i < NPORT; i++)
		if (ports[i].dev.kind == K_UVC)
			model_uvc_free(ports[i].dev.cam);
	memset(ports, 0, sizeof ports);
	memset(viol, 0, sizeof viol);
	memset(qht, 0, sizeof qht);
	qgen = 0;
	narenas = 0;
	regs_poweron();
	flbase = 0;
	hcreset_busy = greset = 0;
	clk = 0;
	legsup = LEG_PIRQDEN;
	bus_master = 0;
	txn = 0;
	n_bad_width = n_rsvd = n_run_write = n_greset_write = n_bad_dma =
	n_hcpe = n_no_master = n_loops = n_idle_loops = n_frames = n_tds =
	n_txn = n_isoc = n_nested = n_naks = n_timeouts = n_stalls =
	n_babble = n_enable_refused = n_wakeups = n_kq_drops = n_logs =
	n_hcresets = n_gresets = n_isoc_bytes = 0;
	return NULL;
}

unsigned long
model_uhci_suspicious(void)
{
	return n_bad_width + n_rsvd + n_run_write + n_greset_write;
}

unsigned long
model_uhci_violations(void)
{
	unsigned long s = 0;
	int i;

	for (i = 0; i < MODEL_UHCI_V_N; i++)
		s += viol[i];
	return s;
}

unsigned long
model_uhci_violation(int kind)
{
	return kind >= 0 && kind < MODEL_UHCI_V_N ? viol[kind] : 0;
}

const char *
model_uhci_violation_name(int kind)
{
	return kind >= 0 && kind < MODEL_UHCI_V_N ? vname[kind] : "?";
}

unsigned long model_uhci_host_errors(void) { return n_bad_dma + n_hcpe; }
unsigned long model_uhci_no_master(void) { return n_no_master; }
unsigned long model_uhci_schedule_loops(void) { return n_loops; }
unsigned long model_uhci_frames(void) { return n_frames; }
unsigned long model_uhci_isoc_tds(void) { return n_isoc; }
unsigned long model_uhci_isoc_bytes(void) { return n_isoc_bytes; }

static udev *
pdev(int port)
{
	if (port < 0 || port >= NPORT || !ports[port].dev.kind)
		return NULL;
	return &ports[port].dev;
}

int model_uhci_dev_state(int p) { udev *d = pdev(p); return d ? d->state : -1; }
int model_uhci_dev_addr(int p) { udev *d = pdev(p); return d ? d->addr : -1; }
int model_uhci_dev_config(int p) { udev *d = pdev(p); return d ? d->config : -1; }

int
model_uhci_kbd_leds(int p)
{
	udev *d = pdev(p);

	return d && d->kind == K_KBD ? d->leds : -1;
}

int
model_uhci_kbd_protocol(int p)
{
	udev *d = pdev(p);

	return d && d->kind == K_KBD ? d->proto : -1;
}

int
model_uhci_kbd_idle(int p)
{
	udev *d = pdev(p);

	return d && d->kind == K_KBD ? d->idle : -1;
}

int
model_uhci_kbd_pending(int p)
{
	udev *d = pdev(p);

	return d && d->kind == K_KBD ? d->kqn : -1;
}

/* ---- HID test hooks ------------------------------------------------------ */

/* the HID device at (port, hport); hport MODEL_UHCI_ROOT = on the root port */
static udev *
hid_dev(int port, int hport)
{
	udev *d = hport == MODEL_UHCI_ROOT ? pdev(port) : hdev(port, hport);

	return d && IS_HID(d) ? d : NULL;
}

int
model_uhci_hid_attach(int port, int hport, int kind, int low_speed)
{
	int k = kind == MODEL_UHCI_HID_KBD ? K_KBD :
		kind == MODEL_UHCI_HID_MOUSE ? K_MOUSE : K_NONE;

	if (k == K_NONE)
		return -1;
	if (hport == MODEL_UHCI_ROOT)
		return attach(port, k, low_speed != 0);
	return hub_attach(port, hport, k, low_speed != 0) ? 0 : -1;
}

int
model_uhci_hid_detach(int port, int hport)
{
	if (!hid_dev(port, hport))
		return -1;
	if (hport == MODEL_UHCI_ROOT)
		model_uhci_detach(port);
	else
		model_uhci_hub_detach(port, hport);
	return 0;
}

int
model_uhci_hid_kind(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return !d ? -1 : d->kind == K_KBD ? MODEL_UHCI_HID_KBD : MODEL_UHCI_HID_MOUSE;
}

int
model_uhci_hid_report(int port, int hport, const uint8_t *report,
			unsigned len)
{
	udev *d = hid_dev(port, hport);

	if (!d || !report || len != d->rlen)
		return -1;
	if (hport == MODEL_UHCI_ROOT)
		return root_hid_input(&ports[port], report);
	return hub_hid_input(hport_get(port, hport), report);
}

int
model_uhci_hid_leds(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return d && d->kind == K_KBD ? d->leds : -1;
}

int
model_uhci_hid_protocol(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return d ? d->proto : -1;
}

int
model_uhci_hid_idle(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return d ? d->idle : -1;
}

int
model_uhci_hid_pending(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return d ? d->kqn : -1;
}

int
model_uhci_hid_halted(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	return d ? d->halt_in[1] : -1;
}

int
model_uhci_hid_stall(int port, int hport)
{
	udev *d = hid_dev(port, hport);

	if (!d)
		return -1;
	d->halt_in[1] = 1;	/* USB 9.4.5: halted until CLEAR_FEATURE */
	d->n_forced_stalls++;
	return 0;
}

unsigned long
model_uhci_hid_count(int port, int hport, int what)
{
	udev *d = hid_dev(port, hport);

	if (!d)
		return 0;
	switch (what) {
	case MODEL_UHCI_HID_SENT:		return d->n_sent;
	case MODEL_UHCI_HID_REPEATS:	return d->n_repeats;
	case MODEL_UHCI_HID_SET_REPORTS:	return d->n_set_reports;
	case MODEL_UHCI_HID_FORCED_STALLS:	return d->n_forced_stalls;
	case MODEL_UHCI_HID_CLEAR_HALTS:	return d->n_clear_halts;
	}
	return 0;
}

unsigned long
model_uhci_msc_ua_reported(int p)
{
	return p >= 0 && p < NPORT && ports[p].dev.kind == K_MSC ?
		ports[p].dev.ua_reported : 0;
}

int
model_uhci_msc_prevent(int p)
{
	udev *d = pdev(p);

	return d && d->kind == K_MSC ? d->prevent : -1;
}

/* the BOT disk at (port, hport), or NULL */
static udev *
msc_dev(int port, int hport)
{
	udev *d = hport == MODEL_UHCI_ROOT ? pdev(port) : hdev(port, hport);

	return d && d->kind == K_MSC ? d : NULL;
}

int
model_uhci_msc_flaky(int port, int hport, int ua, unsigned n_fail,
		      unsigned ops, uint8_t sk, uint8_t asc, uint8_t ascq)
{
	udev *d = msc_dev(port, hport);

	if (!d)
		return -1;
	d->fl_ua = ua != 0;
	d->fl_left = n_fail;
	d->fl_ops = ops;
	d->fl_sk = sk;
	d->fl_asc = asc;
	d->fl_ascq = ascq;
	return 0;
}

unsigned long
model_uhci_msc_flaky_failed(int port, int hport)
{
	udev *d = msc_dev(port, hport);

	return d ? d->fl_failed : 0;
}

unsigned long
model_uhci_msc_flaky_ua(int port, int hport)
{
	udev *d = msc_dev(port, hport);

	return d ? d->fl_ua_n : 0;
}

/* ---- Bluetooth test hooks ------------------------------------------------ */

/* the BT controller at (port, hport); hport MODEL_UHCI_ROOT = on the root port */
static udev *
bt_dev(int port, int hport)
{
	udev *d = hport == MODEL_UHCI_ROOT ? pdev(port) : hdev(port, hport);

	return d && d->kind == K_BT ? d : NULL;
}

int
model_uhci_bt_attach(int port, int hport)
{
	if (hport == MODEL_UHCI_ROOT)
		return attach(port, K_BT, 0);
	return hub_attach(port, hport, K_BT, 0) ? 0 : -1;
}

int
model_uhci_bt_detach(int port, int hport)
{
	if (!bt_dev(port, hport))
		return -1;
	if (hport == MODEL_UHCI_ROOT)
		model_uhci_detach(port);
	else
		model_uhci_hub_detach(port, hport);
	return 0;
}

int
model_uhci_bt_set_bdaddr(int port, int hport, const uint8_t addr[6])
{
	udev *d = bt_dev(port, hport);

	if (!d || !addr)
		return -1;
	memcpy(d->bt.bdaddr, addr, 6);
	return 0;
}

int
model_uhci_bt_inject_event(int port, int hport, const uint8_t *pkt,
			     unsigned len)
{
	udev *d = bt_dev(port, hport);

	if (!d || !pkt || len < 2 || len > BT_EV_MAX)
		return -1;
	return bt_queue_event(&d->bt, pkt, len);
}

int
model_uhci_bt_inject_acl(int port, int hport, const uint8_t *pkt,
			   unsigned len)
{
	udev *d = bt_dev(port, hport);

	if (!d || !pkt || len < 1 || len > BT_AIN_MAX)
		return -1;
	return bt_queue_acl(&d->bt, pkt, len);
}

static int
bt_switch(int port, int hport, int which, int on)
{
	udev *d = bt_dev(port, hport);
	int *sw;

	if (!d)
		return -1;
	sw = which == 0 ? &d->bt.evt_zlp : which == 1 ? &d->bt.acl_zlp :
	     which == 2 ? &d->bt.loopback : which == 3 ? &d->bt.powerup :
	     &d->bt.unknown_cc;
	*sw = on != 0;
	return 0;
}

int model_uhci_bt_set_evt_zlp(int p, int h, int on)
{ return bt_switch(p, h, 0, on); }
int model_uhci_bt_set_acl_zlp(int p, int h, int on)
{ return bt_switch(p, h, 1, on); }
int model_uhci_bt_set_loopback(int p, int h, int on)
{ return bt_switch(p, h, 2, on); }
int model_uhci_bt_set_powerup_event(int p, int h, int on)
{ return bt_switch(p, h, 3, on); }
int model_uhci_bt_set_unknown_cc(int p, int h, int on)
{ return bt_switch(p, h, 4, on); }

int
model_uhci_bt_last_cmd(int port, int hport, uint8_t *buf, unsigned max)
{
	udev *d = bt_dev(port, hport);

	if (!d || d->bt.lastlen < 0)
		return -1;
	if (buf)
		memcpy(buf, d->bt.last, umin(max, (unsigned)d->bt.lastlen));
	return d->bt.lastlen;
}

int
model_uhci_bt_alt(int port, int hport, int intfc)
{
	udev *d = bt_dev(port, hport);

	if (!d || intfc < 0 || intfc > 2)
		return -1;
	return intfc == 1 ? d->bt.alt1 : 0;
}

int
model_uhci_bt_credits(int port, int hport)
{
	udev *d = bt_dev(port, hport);

	return d ? d->bt.credits : -1;
}

int
model_uhci_bt_outstanding(int port, int hport)
{
	udev *d = bt_dev(port, hport);

	return d ? (int)d->bt.outstanding : -1;
}

int
model_uhci_bt_pending_events(int port, int hport)
{
	udev *d = bt_dev(port, hport);

	return d ? d->bt.evn : -1;
}

int
model_uhci_bt_pending_acl(int port, int hport)
{
	udev *d = bt_dev(port, hport);

	return d ? d->bt.aqn : -1;
}

unsigned long
model_uhci_bt_count(int port, int hport, int what)
{
	udev *d = bt_dev(port, hport);

	if (!d || what < 0 || what >= MODEL_UHCI_BT_NCOUNT)
		return 0;
	return d->bt.n[what];
}

static void
dump_dev(FILE *f, udev *d)
{
	static const char *const st[] = { "powered", "reset", "default",
					  "address", "configured" };

	fprintf(f, " %s %s %s addr %u config %u ctl %d", kind_name(d->kind),
		d->ls ? "LS" : "FS", st[d->state], d->addr, d->config, d->ct);
	if (IS_HID(d))
		fprintf(f, " proto %u idle %u leds 0x%02x queued %d sent %lu "
			"repeats %lu halted %u\n", d->proto, d->idle, d->leds,
			d->kqn, d->n_sent, d->n_repeats, d->halt_in[1]);
	else if (d->kind == K_MSC)
		fprintf(f, " bot %d%s cmds %lu rd %lu wr %lu blk "
			"sense %x/%02x/%02x\n", d->bot,
			d->needs_reset ? " NEEDS-RESET" : "", d->m_cmds,
			d->m_rd_blk, d->m_wr_blk, d->sk, d->asc, d->ascq);
	else if (d->kind == K_BT)
		fprintf(f, " alt1 %u credits %d events queued %d acl queued %d "
			"outstanding %u cmds %lu events %lu acl rx %lu tx %lu\n",
			d->bt.alt1, d->bt.credits, d->bt.evn, d->bt.aqn,
			d->bt.outstanding, d->bt.n[MODEL_UHCI_BT_COMMANDS],
			d->bt.n[MODEL_UHCI_BT_EVENTS], d->bt.n[MODEL_UHCI_BT_ACL_RX],
			d->bt.n[MODEL_UHCI_BT_ACL_TX]);
	else
		fprintf(f, "\n");
	if (d->kind == K_UVC)
		model_uvc_dump(d->cam, f);
}

void
model_uhci_dump(FILE *f)
{
	int i, j;

	fprintf(f, "uhci: CMD 0x%04x STS 0x%04x INTR 0x%04x FRNUM 0x%03x "
		"FLBASE 0x%08x SOFMOD %u LEGSUP 0x%04x irq %d bm %d%s\n",
		(unsigned)(cmd | (hcreset_busy ? CMD_HCRESET : 0)),
		(unsigned)(sts | (halted ? STS_HALTED : 0)), intr, frnum, flbase,
		sofmod, model_uhci_legsup_read(), model_uhci_irq_level(),
		bus_master, greset ? " GRESET" : "");
	for (i = 0; i < NPORT; i++) {
		udev *d = &ports[i].dev;

		fprintf(f, "uhci: port%d PORTSC 0x%04x", i + 1,
			portsc_read(&ports[i]));
		if (!d->kind) {
			fprintf(f, " empty\n");
			continue;
		}
		dump_dev(f, d);
		if (d->kind != K_HUB)
			continue;
		for (j = 0; j < HNPORT; j++) {
			struct hport *hp = &ports[i].hub.p[j];

			fprintf(f, "uhci:   hub port%d status 0x%04x change "
				"0x%04x resets %lu", j + 1, hport_status(hp),
				hp->chg, hp->n_resets);
			if (hp->dev.kind)
				dump_dev(f, &hp->dev);
			else
				fprintf(f, " empty\n");
		}
	}
	fprintf(f, "uhci: frames %lu tds %lu txn %lu nak %lu timeout %lu "
		"stall %lu babble %lu isoc %lu (%lu bytes) nested-qh %lu "
		"idle-loops %lu "
		"schedule-loops %lu no-master %lu host-errors %lu (dma %lu, "
		"process %lu) hcresets %lu gresets %lu enable-refused %lu "
		"wakeups %lu kq-drops %lu\n", n_frames, n_tds, n_txn, n_naks,
		n_timeouts, n_stalls, n_babble, n_isoc, n_isoc_bytes, n_nested,
		n_idle_loops,
		n_loops, n_no_master, n_bad_dma + n_hcpe, n_bad_dma, n_hcpe,
		n_hcresets, n_gresets, n_enable_refused, n_wakeups, n_kq_drops);
	fprintf(f, "uhci: suspicious %lu (width/offset %lu, reserved %lu, "
		"while-running %lu, during-greset %lu) violations %lu",
		model_uhci_suspicious(), n_bad_width, n_rsvd, n_run_write,
		n_greset_write, model_uhci_violations());
	for (i = 0; i < MODEL_UHCI_V_N; i++)
		if (viol[i])
			fprintf(f, " %s=%lu", vname[i], viol[i]);
	fprintf(f, "\n");
}
