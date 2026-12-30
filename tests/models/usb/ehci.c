/*
 * tests/models/usb/ehci.c -- a register-level model of an Intel
 * ICH7 EHCI (8086:27cc, as observed on the Eee PC 901) for
 * the Linux host harness: the BIOS hand-off, the operational registers,
 * the periodic and asynchronous schedules, 8 root ports with companion
 * routing, and emulated high-speed devices behind them, including a
 * high-speed hub whose transaction translator carries split transactions
 * to full- and low-speed devices.
 *
 * INDEPENDENT CHECK: written only from public specifications -- Intel
 * "Enhanced Host Controller Interface Specification for Universal Serial
 * Bus" rev 1.0 (2002); USB 2.0 ch. 5, 7-9 and 11 (hubs, the transaction
 * translator, the periodic microframe pipeline); USB Mass Storage Class
 * Bulk-Only Transport 1.0; HID 1.11 (boot keyboard); SCSI SPC/SBC
 * basics; USB Video Class 1.1 (the camera itself lives in
 * uvc.c).  No driver or emulator source was read.  The device
 * logic (control pipe, BOT/SCSI, hub, keyboard) follows the UHCI model
 * (uhci.c), adapted to high speed.  Where the specs leave freedom
 * the model picks one behaviour and marks it ASSUMED.
 *
 * MODEL_EHCI_MODE selects the firmware's behaviour at power-on:
 *   bios   (default) BIOS owns the controller, running, CONFIGFLAG 1,
 *          a high-speed device on port 3 (EHCI-owned, enabled) and a
 *          full-speed one on port 5 (already on a companion).  The BIOS
 *          lets go 20 ms after the OS semaphore is set.
 *   stuck  as bios, but the BIOS never lets go.
 *   chain  as bios, but another extended capability (ID 0x0A) at 0x68
 *          points to the legacy support capability at 0x70.
 *   free   no BIOS: halted, CONFIGFLAG 0, semaphore clear (QEMU); a
 *          high-speed device on port 3.
 *   none   as bios but EECP 0: no legacy support capability.
 *
 * What is modelled:
 *   Cap.   CAPLENGTH 0x20, HCIVERSION 0x0100, HCSPARAMS 0x00014218 (8
 *          ports, PPC, 2 ports per companion, 4 companions, port
 *          indicators), HCCPARAMS: 32-bit only, frame list fixed at 1024,
 *          no async park, IST 1, EECP 0x68 (0 in mode none).
 *   Regs   USBCMD (RS, HCRESET, PSE, ASE, IAAD, ITC), USBSTS (USBINT,
 *          USBERRINT, PCD, FLR, HSE, IAA W1C; HCHalted, Reclamation, PSS,
 *          ASS), USBINTR, FRINDEX, CTRLDSSEGMENT (0), PERIODICLISTBASE,
 *          ASYNCLISTADDR (the HC's next-QH pointer, §2.3.7: it moves as
 *          the HC walks), CONFIGFLAG, PORTSC1-8.
 *   Time   one 1 ms frame per model_ehci_tick(): 8 microframes, FRINDEX
 *          += 1 each (only while running).  Per microframe the periodic
 *          schedule (frame list entry FRINDEX[12:3]) gets 6000 byte times
 *          and the async schedule the rest of 7500.
 *   Async  §4.8/§4.10: circular QH list from ASYNCLISTADDR, H-bit head,
 *          empty-list detection with the Reclamation bit, overlay, queue
 *          advance through Next / Alternate Next (alternate when the
 *          overlay has bytes left and its T bit is 0, §4.10.2), Total
 *          Bytes, five page pointers with Current Offset and C_Page, IOC,
 *          DTC (toggle from the qTD when 1, kept in the overlay when 0),
 *          Cerr, Halted on STALL / babble / Cerr exhausted, PIDs OUT / IN /
 *          SETUP, the IAA doorbell (§4.8.2).
 *   Period §4.6/§4.7: 1024-entry frame list, QHs executed in the
 *          microframes of their S-mask, Mult transactions each; iTDs
 *          (§3.3, §4.7.1) anywhere in the list (Typ 00, followed through
 *          their Next Link Pointer): transaction i in microframe i of the
 *          frame, Mult IN tokens, Length / IOC / PG / Offset, the 7 page
 *          pointers with Device Address / EndPt (page 0), Direction / MPS
 *          (page 1), Mult (page 2), page crossing, actual length written
 *          back for IN, Active cleared, Transaction Error / Babble / Data
 *          Buffer Error, IOC -> USBINT under the interrupt threshold.
 *          Split QHs also run in the microframes of their C-mask.
 *   Split  §4.12: a QH whose EPS is FS or LS is executed by the model as
 *          the HC with start-split / complete-split tokens to the hub
 *          named by its Hub Addr (Port Number = the hub port).  The HC's
 *          split state is kept in the overlay: SplitXState (token bit 1),
 *          C-prog-mask (dword 8 bits 7:0), FrameTag (dword 9 bits 4:0),
 *          Missed Micro-Frame (token bit 2); S-bytes stay 0.
 *          Async (§4.12.1, control and bulk): SSPLIT -> ACK (taken) or NAK
 *          (TT buffers busy, retried at the next visit), no answer ->
 *          XactErr, Cerr - 1.  CSPLIT -> NYET while the downstream
 *          transaction has not ended (retried, Cerr untouched), then the
 *          result: DATA (toggle checked end to end, as for HS) / ACK /
 *          NAK (back to Do-Start, qTD active) / STALL (Halted, no error
 *          bit) / ERR or no answer (XactErr, Cerr - 1, back to Do-Start;
 *          Halted when Cerr reaches 0).
 *          Periodic interrupt (§4.12.2): SSPLIT in the S-mask microframe
 *          Y (no handshake), FrameTag = the frame; the TT runs the FS/LS
 *          transaction in Y+1; the result is ready for a CSPLIT from Y+2
 *          (later when the TT's periodic transactions started in Y do not
 *          fit in Y+1) and kept until Y+4.  CSPLITs only in C-mask
 *          microframes after Y; NYET before the result; NYET to the last
 *          C-mask CSPLIT, a C-mask CSPLIT microframe the HC skipped
 *          (C-prog-mask gap) or a Do-Complete QH met in a later frame
 *          (FrameTag) -> Missed Micro-Frame, restart at Do-Start.
 *   Hub    high-speed hub on a root port (model_ehci_attach_hub): 4
 *          downstream ports, single TT, self-powered; device / config /
 *          other-speed / qualifier / hub descriptors, GetHubStatus,
 *          GetPortStatus, Set/ClearPortFeature (POWER, RESET, SUSPEND,
 *          ENABLE, C_*), ClearHubFeature(C_HUB_*), CLEAR_TT_BUFFER,
 *          RESET_TT, GET_TT_STATE, STOP_TT; status-change endpoint 0x81
 *          (1-byte bitmap, NAK when nothing changed).  Behind it: FS BOT
 *          disk, LS or FS HID boot keyboard, HS BOT disk (reached
 *          directly, no split).  Downstream devices answer only when the
 *          hub is reachable and Configured, their port powered, enabled,
 *          not in reset or suspended, at their own address; a FS/LS
 *          transaction reaches only a device of that speed.
 *   Ports  §2.3.9/§4.2: CONFIGFLAG routing, PortOwner, port power, port
 *          reset (software-timed), HS devices enabled after reset, FS/LS
 *          left disabled, line status, connect/disconnect change, PCD.
 *   DMA    bus addresses through registered arenas; anything outside is a
 *          host system error: HSE set, RS cleared, the HC halts (§2.3.2).
 *   USB    HS BOT disk, HS interrupt-IN device, HS UVC camera
 *          (uvc.c, isochronous IN 0x81), FS and LS devices that
 *          only show the routing, the hub.  Devices answer only on an EHCI-owned,
 *          powered, enabled, not-in-reset, not-suspended port, at their
 *          own address.
 *   Test   forced STALL on any endpoint (model_ehci_stall_ep), TT fault
 *          injection (model_ehci_tt_fault: SSPLIT NAK, extra NYET, ERR,
 *          missed CSPLIT microframe), TT counters (model_ehci_tt_count).
 *
 * Violations (itemised, ehci.h MODEL_EHCI_V_*; counted, never fatal):
 *   hand-off: operational register written while the BIOS owns the
 *   controller (and has not been given up on, 1 s after the OS asked);
 *   OS writing the BIOS semaphore; non-dword operational writes;
 *   unmodelled registers; HCRESET while running (§2.3.1).  Schedules:
 *   ASE/PSE changed while not equal to ASS/PSS (§4.6, §4.8); list bases
 *   written while their schedule runs, FRINDEX while running; IAAD with
 *   the async schedule disabled; a QH (dwords 1-11) or the token of its
 *   current qTD changed by software while the overlay was active (seen by
 *   comparing with what the HC last left there); a QH unlinked from the
 *   async ring changed (or its memory released) before the next IAA; EPS
 *   != high speed with Hub Addr 0 or naming a device that is not a hub; a
 *   periodic QH with S-mask 0 and work queued; async ring
 *   without exactly one H QH, with a T bit or a non-QH link; siTD / FSTN;
 *   PID 11, > 20 KiB, buffer past page 4, Mult 0, MPS 0.  iTDs: to a
 *   device / endpoint without an isochronous endpoint in that direction
 *   (current alt setting), Mult 0, Length > Mult * MPS (or > 3072, MPS 0
 *   or > 1024), a buffer running past page 6; a microframe whose periodic
 *   work (iTD reservations: Length + 40 byte times per token, and the QH
 *   transactions) exceeds 6000 byte times.  Splits (checked on QHs with
 *   work queued, once per QH while the condition holds): Hub Addr /
 *   Port Number not where the FS/LS device is; EPS not the device's speed
 *   (also a HS QH to a FS/LS device behind a hub); C flag 0 on a FS/LS
 *   control endpoint or 1 on any other; periodic split S-mask not one bit;
 *   C-mask empty, with a bit at or before the S-mask bit (frame wrap
 *   needs an FSTN, not modelled) or no bit in Y+2..7; a qTD queued on a
 *   split QH with SplitXState 1; an async QH with a non-zero S-mask; the
 *   periodic FS/LS load of one TT in a frame above 1157 FS byte times.
 *   Hub: port 0 or > 4 in a port request, PORT_RESET on an unpowered
 *   port.  Ports:
 *   reset held < 10 ticks, reset while halted, PR written with PE 1 or on
 *   a companion-owned port.  Devices: as the UHCI model (toggles, SETUP
 *   while busy, endpoints before SET_CONFIGURATION, oversize OUT, BOT
 *   sequence, address collision...).
 *
 * ASSUMED (spec leaves freedom or the model has to pick):
 *   - QH (dwords 1-11) / qTD token writes are checked only while the HC
 *     left the overlay active; the H bit is not compared.  Periodic QHs
 *     no longer reachable from the frame list at a frame start are
 *     forgotten (the spec lets software reuse them after a frame).
 *   - HCRESET completes at once (USBCMD reads it 0).  It resets USBCMD
 *     (ITC 8), USBSTS (HCHalted), USBINTR, FRINDEX, CONFIGFLAG (so every
 *     PortOwner goes to 1) and the ports (PP 0, change bits, PE, PR
 *     cleared).  PERIODICLISTBASE / ASYNCLISTADDR are kept (undefined).
 *     Devices are not reset.
 *   - RS 0 halts at once; RS 1 runs from the next tick.  While halted
 *     PSS/ASS read as PSE/ASE; while running they follow at the next
 *     microframe boundary.  HSE clears RS and both status bits.
 *   - Interrupt threshold: USBINT / USBERRINT are posted at the end of a
 *     microframe where FRINDEX % ITC == 0 (ITC 8 = once per tick); an
 *     invalid ITC acts as 1 (suspicious).  PCD, FLR, IAA, HSE are posted
 *     at once.  irq = (USBSTS & USBINTR & 0x3F) != 0.
 *   - Async walk: one transaction per QH visit; every microframe starts
 *     with Reclamation 1 and walks until the budget is spent or the H QH
 *     is reached with Reclamation 0.  A NAKed transaction does not count
 *     as a transaction for Reclamation (this stands in for NakCnt / RL,
 *     which are only reloaded, not counted down).  A T bit or a non-QH
 *     link in the async ring ends the walk for the microframe (the spec
 *     says the HC ignores T there; the model counts it instead).
 *   - IAA is set when the walk next reaches the H QH after IAAD was set
 *     (at the end of the next microframe if the ring has no H QH or the
 *     async schedule is off).  A QH is "unlinked" when it is no longer
 *     reachable from ASYNCLISTADDR at a microframe start; its 48 bytes are
 *     snapshot then (changes made in the same inter-tick window as the
 *     unlink itself go unseen).
 *   - The overlay keeps the Ping state of the qTD (ping is not modelled:
 *     OUT goes straight out).  XactErr stays set once seen.  A short IN
 *     (fewer bytes than asked) also posts USBINT (§2.3.2).  The qTD's
 *     whole token dword is written back on retirement; the Current Offset
 *     is not.  A buffer running past page 4 halts the qTD with Data
 *     Buffer Error.  siTD, FSTN (so no split frame wrap), the I bit,
 *     high-speed C-mask use and NakCnt/RL are not modelled: NAK, NYET and
 *     a TT's SSPLIT NAK never count as progress for Reclamation, for split
 *     QHs as for high-speed ones (RL is accepted with any value).  Mult is
 *     ignored for split QHs (one split step per visit).
 *   - iTDs: the HC reads the transaction record of microframe FRINDEX[2:0]
 *     each time it reaches the iTD; an inactive record is skipped.  An
 *     IN that nobody answers (no device at the address, or the camera
 *     dropping a payload) retires with Transaction Error and Length 0; an
 *     IN to a device or endpoint with no isochronous IN endpoint likewise
 *     (plus violation itd-ep).  Babble (the device sends more than
 *     Length) stores nothing and writes Length 0.  A record with bad
 *     fields (Mult 0, Length > Mult * MPS, ...) is retired with
 *     Transaction Error (Data Buffer Error for one past page 6) and
 *     counted, without a transaction.  An isochronous OUT has no
 *     handshake: it completes with its Length whoever listens (an OUT to
 *     a device without such an endpoint counts itd-ep).  iTD errors do
 *     not raise USBERRINT; IOC raises USBINT.  The camera sees the IN
 *     tokens as Mult tokens (USB 2.0 5.9.2); babble is judged on the
 *     microframe's total against Length only (the iTD's MPS is not
 *     compared with the device's packet size); PIDs of high-bandwidth
 *     packets (DATA2/1/0, MDATA) are not modelled.
 *   - Periodic bandwidth: an iTD record costs Length + 40 * Mult byte
 *     times whether or not the device fills it; the transaction runs even
 *     when the 6000 are exceeded (violation p-overcommit once per
 *     microframe); QHs after it then wait for the next microframe.
 *   - Port reset: the device sees the reset from PR 1; the HC finishes at
 *     the tick after software writes PR 0 (PR reads 1 until then) and
 *     then sets PE for a high-speed device only.  PE cannot be set by
 *     software (suspicious).  Suspend is stored only on an enabled port;
 *     writing FPR 0 after FPR 1 resumes it at once.
 *   - A companion-owned port (PortOwner 1) reads PP, PO, indicator, test
 *     and wake bits only: no CCS, no change bits, no line status.  Handing
 *     a port over clears PE, PR and its change bits.  CONFIGFLAG 0->1
 *     gives each powered port with a device CSC (and PCD); a companion
 *     port whose device leaves with CONFIGFLAG 1 comes back to the EHCI
 *     with CSC set (§4.2.2).  PortOwner written 0 while CONFIGFLAG is 0
 *     is ignored (§2.3.9: it is 1 unconditionally then).
 *   - Bus master enable is not modelled (the ICH7 BIOS leaves it on).
 *   - Device side as the UHCI model: status OUT stage tolerant, toggles
 *     with ACK-and-discard, protocol STALL for unsupported requests, no
 *     response (XactErr) for unconfigured or absent endpoints.  HS disk:
 *     bulk 512, the 13 BOT cases with 512 as the packet size, power-on
 *     UNIT ATTENTION.  HS interrupt device: vendor class, 0x81 interrupt
 *     8 bytes, bInterval 4; reports queued 32 deep, NAK when empty.
 *   - Split timing: the downstream FS/LS transaction takes
 *     (13 + data bytes) * 8 FS bit times (x 8 for low speed: 13 bytes of
 *     token, handshake, sync, EOP and gaps); a microframe holds 1500 FS
 *     bit times.  Async: the result is ready 1 + ceil(time / 1500)
 *     microframes after the SSPLIT (so never in the next microframe: one
 *     NYET at least) and kept until collected.  Periodic: the TT's
 *     transactions started in one microframe Y run back to back from the
 *     start of Y+1, each ready at Y+1+ceil(end / 1500); a lone short
 *     FS or LS interrupt IN (8 bytes; FS up to 64) is ready at Y+2.
 *     Results are kept until Y+4; a CSPLIT later, or one the TT has no
 *     transaction for, gets no answer.  The model's HC issues SSPLIT and
 *     CSPLIT in any microframe the HS budget allows (40 + 4 byte times
 *     plus data).
 *   - The TT has 2 non-periodic buffers (the USB 2.0 minimum): a SSPLIT
 *     for a new endpoint while both hold uncollected results is NAKed; a
 *     SSPLIT for an endpoint whose result is still held is ACKed without
 *     running anything new (the next CSPLIT returns the held result; software
 *     clears it with CLEAR_TT_BUFFER after an error).  Periodic: one
 *     transaction per endpoint, a new SSPLIT replaces an old one.
 *   - The model runs the downstream device at SSPLIT time; IN data the TT
 *     took is ACKed to the device only when a CSPLIT collects it (a lost
 *     result -- Missed Micro-Frame, CLEAR_TT_BUFFER, RESET_TT, aged out --
 *     is sent again by the device with the same toggle).  OUT/SETUP data
 *     reach the device at SSPLIT time.  An injected ERR means the device
 *     never saw the transaction.
 *   - Missed Micro-Frame (§4.12.2): set when the HC finds a C-mask CSPLIT
 *     microframe it did not execute (C-prog-mask), meets the QH in
 *     Do-Complete in a later frame (FrameTag) or gets NYET on the last
 *     C-mask CSPLIT.  The split restarts at Do-Start (in the same visit if
 *     this is the S-mask microframe); the TT's result is dropped.  Only
 *     the last-NYET case counts down Cerr (Halted at 0, XactErr not set);
 *     a host hold-off (injected) does not.  The bit stays set in the
 *     token until the qTD retires (it is written back with it).
 *   - A qTD queued with SplitXState 1 starts in Do-Complete: its first
 *     CSPLIT finds nothing in the TT, no answer, XactErr, Cerr - 1.
 *   - Hub: bcdUSB 2.00, class 9, bDeviceProtocol 1 (single TT), ep0 64,
 *     product 0x1209:0x1216, self-powered, no remote wakeup, bMaxPower 0.
 *     Status-change endpoint 0x81 interrupt, 1 byte, bInterval 12 at high
 *     speed (255 in the other-speed configuration).  Hub descriptor:
 *     wHubCharacteristics 0x0029 (individual power switching, individual
 *     over-current, TT think time 16 FS bit times), bPwrOn2PwrGood 50,
 *     bHubContrCurrent 100, DeviceRemovable 0, PortPwrCtrlMask 0xFF.  The
 *     hub descriptor may be read in the Address state; other hub class
 *     requests before SET_CONFIGURATION are REQ_STATE violations.  Ports
 *     are powered off while the hub is unconfigured, after a hub reset or
 *     SET_CONFIGURATION(0) (devices back to Powered, a disk re-arms its
 *     UNIT ATTENTION; the TT is reset).  A device is seen (CONNECTION,
 *     C_CONNECTION) 50 ticks after PORT_POWER.  PORT_RESET: 15 ticks of
 *     RESET, then ENABLE and C_RESET; PORT_HIGH_SPEED from the end of the
 *     reset of a HS device, PORT_LOW_SPEED while a LS device is
 *     connected.  Resume takes 20 ticks, then C_SUSPEND.  Disconnect
 *     clears ENABLE/SUSPEND/RESET and sets C_CONNECTION only.  The
 *     status-change endpoint is level-triggered.  Hub timers run every
 *     tick, with or without the HC running.  TT requests need wIndex 1
 *     (TT_port of a single TT): CLEAR_TT_BUFFER drops the held non-
 *     periodic result of the endpoint in wValue (a control endpoint: both
 *     directions); RESET_TT drops everything and restarts a stopped TT;
 *     STOP_TT stops it (split tokens get no answer until RESET_TT);
 *     GET_TT_STATE returns wLength (<= 64) zero bytes.  Over-current,
 *     indicators, PORT_TEST, chained hubs are not modelled.
 *   - TT budget: the periodic FS/LS load of one TT is summed over the
 *     split QHs with a non-zero S-mask in each frame's list (each costing
 *     the bus time of one wMaxPacketSize transaction, above), checked
 *     against 1157 FS byte times (USB 2.0 11.18.1: 90 % of a 1500-byte
 *     frame, less worst-case bit stuffing: 1350 * 6/7).
 *   - FS disk: bcdUSB 2.00 full-speed only (qualifier and other-speed
 *     requests STALL), ep0 64, bulk 64, the same BOT/SCSI logic with 64 as
 *     the packet size.  Keyboard (LS or FS): as the UHCI model's: bcdUSB
 *     1.10, ep0 8, HID boot interface, 0x81 interrupt 8 bytes bInterval
 *     10; GET/SET_REPORT (LEDs), GET/SET_IDLE, GET/SET_PROTOCOL; reports
 *     queued 32 deep, NAK when none; report protocol after reset.
 *   - Forced STALL: counted packets are the device's successful data
 *     packets on that endpoint (a BOT disk's CBW and CSW included).  A BOT
 *     disk halted in its data stage goes to the CSW (status 1, residue =
 *     dCBWDataTransferLength - bytes moved, sense 0B/00/00) and works
 *     normally after its CSW was read.
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ehci.h"
#include "uvc.h"
#ifdef MODEL_USB_FUNCTION
#include "usbdev.h"
#endif

/*
 * The camera model is linked only by the profiles that use it: weak
 * references, so this file links without uvc.c too (then
 * model_ehci_attach_uvc fails and no K_UVC device can exist).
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

#define NPORT		MODEL_EHCI_NPORT
#define CAPLEN		0x20
#define HCSPARAMS	0x00014218u	/* 8 ports, PPC, 2 per CC, 4 CCs, PI */
#define HCCPARAMS_ECP	0x00006810u	/* EECP 0x68, IST 1, no PFL/park/64 */
#define HCCPARAMS_NONE	0x00000010u

/* USBCMD (§2.3.1) */
#define CMD_RS		0x00000001u
#define CMD_HCRESET	0x00000002u
#define CMD_FLS		0x0000000Cu
#define CMD_PSE		0x00000010u
#define CMD_ASE		0x00000020u
#define CMD_IAAD	0x00000040u
#define CMD_LHCR	0x00000080u
#define CMD_PARK	0x00000B00u
#define CMD_ITC		0x00FF0000u
#define CMD_RW		(CMD_RS | CMD_PSE | CMD_ASE | CMD_ITC)

/* USBSTS (§2.3.2) */
#define STS_INT		0x00000001u
#define STS_ERR		0x00000002u
#define STS_PCD		0x00000004u
#define STS_FLR		0x00000008u
#define STS_HSE		0x00000010u
#define STS_IAA		0x00000020u
#define STS_W1C		0x0000003Fu
#define STS_HALTED	0x00001000u
#define STS_RECL	0x00002000u
#define STS_PSS		0x00004000u
#define STS_ASS		0x00008000u

/* PORTSC (§2.3.9) */
#define PS_CCS		0x00000001u
#define PS_CSC		0x00000002u
#define PS_PE		0x00000004u
#define PS_PEC		0x00000008u
#define PS_OCC		0x00000020u
#define PS_FPR		0x00000040u
#define PS_SUSP		0x00000080u
#define PS_PR		0x00000100u
#define PS_LS_K		0x00000400u	/* line status 01b: K */
#define PS_LS_J		0x00000800u	/* line status 10b: J */
#define PS_PP		0x00001000u
#define PS_PO		0x00002000u
#define PS_PIC		0x0000C000u
#define PS_PTC		0x000F0000u
#define PS_WK		0x00700000u
#define PS_W1C		(PS_CSC | PS_PEC | PS_OCC)
#define PS_PLAIN	(PS_PP | PS_PIC | PS_PTC | PS_WK)

/* link pointers (§3.1) */
#define LP_T		0x1u
#define LP_TYP(l)	(((l) >> 1) & 3u)
#define TYP_ITD		0u
#define TYP_QH		1u
#define TYP_SITD	2u
#define TYP_FSTN	3u

/* QH dword 1 (§3.6.2) */
#define QH_H		0x00008000u
#define QH_DTC		0x00004000u
#define QH_C		0x08000000u	/* Control Endpoint Flag */
#define EPS_FS		0u
#define EPS_LS		1u
#define EPS_HS		2u
/* QH dword 2 (§3.6.2) */
#define QH_HUB(cap)	(((cap) >> 16) & 0x7Fu)
#define QH_PORT(cap)	(((cap) >> 23) & 0x7Fu)

/* qTD token (§3.5.3) */
#define TK_PING		0x00000001u
#define TK_SPLITX	0x00000002u	/* SplitXState: 1 Do-Complete */
#define TK_MMF		0x00000004u	/* Missed Micro-Frame */
#define TK_XACT		0x00000008u
#define TK_BABBLE	0x00000010u
#define TK_DBE		0x00000020u
#define TK_HALTED	0x00000040u
#define TK_ACTIVE	0x00000080u
#define TK_IOC		0x00008000u
#define TK_DT		0x80000000u
#define PID_OUT		0u
#define PID_IN		1u
#define PID_SETUP	2u

#define UF_BUDGET	7500	/* byte times per HS microframe */
#define P_BUDGET	6000	/* 80 % for the periodic schedule */
#define TXN_OVERHEAD	40	/* token, handshake, gaps, approx */
#define MAX_PKT		2048
#define MAX_VISITS	4096
#define RING_MAX	256
#define NLIMBO		64
#define QC		256
#define PSET		2048
#define MAX_ARENA	4096
#define KQ		32
#define BULK_MPS	512
#define FS_BULK_MPS	64
#define INT_MPS		8

/* iTD (§3.3) */
#define ITD_ACTIVE	0x80000000u
#define ITD_DBE		0x40000000u
#define ITD_BABBLE	0x20000000u
#define ITD_XACT	0x10000000u
#define ITD_IOC		0x00008000u
#define ISO_MAX		3072

/* the high-speed hub (USB 2.0 ch. 11) and its transaction translator */
#define HNPORT		MODEL_EHCI_HUB_NPORT
#define HUB_PWRGOOD	50	/* bPwrOn2PwrGood, 2 ms units */
#define HUB_CONN_TICKS	50	/* PORT_POWER -> connection seen */
#define HUB_RESET_TICKS	15	/* PORT_RESET signalling */
#define HUB_RESUME_TICKS 20	/* resume signalling */
#define TT_ABUF		2	/* non-periodic (bulk/control) buffers */
#define TT_PBUF		16	/* periodic transactions in flight */
#define TT_PKT		64	/* largest FS/LS data packet buffered */
#define TT_FS_BUDGET	1157	/* periodic FS byte times per frame */
#define TT_FS_UF_BITS	1500	/* FS bit times per microframe */
#define TT_P_KEEP	4	/* periodic result kept until Y+4 */

/* wPortStatus / wPortChange (USB 2.0 11.24.2.7) */
#define HPS_CONNECTION	0x0001
#define HPS_ENABLE	0x0002
#define HPS_SUSPEND	0x0004
#define HPS_RESET	0x0010
#define HPS_POWER	0x0100
#define HPS_LOW_SPEED	0x0200
#define HPS_HIGH_SPEED	0x0400
#define HPC_CONNECTION	0x0001
#define HPC_ENABLE	0x0002
#define HPC_SUSPEND	0x0004
#define HPC_OVER_CURRENT 0x0008
#define HPC_RESET	0x0010

/* hub feature selectors (USB 2.0 table 11-17) */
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

/* hub class requests for the TT (USB 2.0 table 11-16) */
#define REQ_CLEAR_TT_BUFFER	8
#define REQ_RESET_TT		9
#define REQ_GET_TT_STATE	10
#define REQ_STOP_TT		11

/* ---- devices ----------------------------------------------------------- */

enum { K_NONE, K_MSC, K_INT, K_FS, K_LS, K_UVC, K_HUB, K_KBD, K_FUNCTION };
enum { CT_IDLE, CT_DATA_IN, CT_DATA_OUT, CT_STATUS_IN, CT_STALL };
enum { B_CBW, B_DIN, B_DOUT, B_CSW };
enum { H_NONE, H_ACK, H_NAK, H_STALL, H_DATA, H_NYET, H_ERR };

typedef struct {
	int		kind;
	int		speed;		/* MODEL_EHCI_SPEED_* */
	int		state;		/* MODEL_EHCI_DEV_* */
	uint8_t		addr, new_addr;
	int		addr_pending;
	uint8_t		config;
	int		rwake;
	uint8_t		mps0;
	uint8_t		tog_in[16], tog_out[16], halt_in[16], halt_out[16];
	/* default control pipe */
	int		ct;
	int		cdone;
	uint8_t		setup[8];
	uint16_t	wlen, clen, coff;
#ifdef MODEL_USB_FUNCTION
	uint8_t		cbuf[1024];
#else
	uint8_t		cbuf[256];
#endif
	/* interrupt device, keyboard: report queue */
	uint8_t		iq[KQ][8];
	int		iqh, iqn;
	/* keyboard */
	uint8_t		klast[8];
	uint8_t		proto, idle, leds;
	/* forced STALL (model_ehci_stall_ep) */
	int		sh_armed, sh_ep, sh_skip;
	unsigned long	n_stalls_given, n_halts_cleared;
	/* mass storage */
	unsigned	bmps;		/* bulk wMaxPacketSize */
	uint8_t		*image;
	uint32_t	blocks;
	int		bot;
	uint32_t	tag, h, xfer, off, residue;
	int		hdir, ddir;
	uint8_t		cstatus;
	int		stall_after;
	int		use_img;
	uint32_t	lba;
	uint8_t		resp[64];
	uint8_t		sk, asc, ascq;
	int		needs_reset;
	int		prevent;
	int		ua;
	int		no_medium;
	int		medium_ua;
	unsigned long	ua_reported;
	/* flaky card reader (model_ehci_msc_flaky) */
	int		fl_ua;
	unsigned	fl_left, fl_ops;
	uint8_t		fl_sk, fl_asc, fl_ascq;
	unsigned long	fl_failed, fl_ua_n;
	unsigned long	m_cmds, m_rd_blk, m_wr_blk;
	/* Optional standalone packet model for a hub child. */
#ifdef MODEL_USB_FUNCTION
	model_usbdev_t *function;
#endif
	/* camera (uvc.c) */
	model_uvc_t	*cam;
} udev;

/* a downstream port of the high-speed hub */
struct hport {
	uint16_t	st, chg;	/* wPortStatus (but the speed bits) */
	int		hs;		/* reset found a high-speed device */
	int		pwr_wait;	/* ticks until the connection is seen */
	int		rst_left;	/* ticks of reset signalling left */
	int		rsm_left;	/* ticks of resume signalling left */
	unsigned long	n_resets;
	udev		dev;
};

/* one transaction held by the TT (USB 2.0 11.17 / 11.18) */
struct ttx {
	int		used, periodic, in;
	uint8_t		addr, ep;
	unsigned long	start, ready;	/* microframe counter (n_uframes) */
	int		res;		/* H_ACK / H_NAK / H_STALL / H_DATA /
					   H_ERR */
	udev		*dev;		/* H_DATA: acknowledged on collection */
	uint8_t		data[TT_PKT];
	unsigned	n;
	int		tog;
};

struct hub {
	uint16_t	chg;		/* wHubChange (never set) */
	struct hport	p[HNPORT];
	struct ttx	ta[TT_ABUF], tp[TT_PBUF];
	int		stopped;	/* STOP_TT until RESET_TT */
};

struct port {
	uint32_t	sc;	/* stored PORTSC bits (CCS comes from dev) */
	int		pr_end;	/* PR written 0: the HC finishes next tick */
	unsigned long	pr_ticks, released, resets;
	int		last_kind;
	uint8_t		*last_image;
	uint32_t	last_blocks;
	udev		dev;
	struct hub	hub;	/* used when dev.kind == K_HUB */
};

/* ---- state ------------------------------------------------------------- */

static int	mode;		/* 0 bios, 1 stuck, 2 chain, 3 free, 4 none */
static uint32_t	ls_off;		/* legacy support cap offset, 0 none */
static uint32_t	legsup, legctl, chain_cap;
static double	t_os;		/* when the OS semaphore was set, or 0 */

static uint32_t	usbcmd, usbsts, usbintr, cf, frindex, plbase, async_addr;
static int	pss, ass, recl, iaa_armed;
static int	pend_int, pend_err;
static int	budget, fatal;
static struct port ports[NPORT];

static struct { uintptr_t va; uint32_t bus; uintptr_t size; } arenas[MAX_ARENA];
static int	narenas;

/* what the HC last left in a QH (for the software-write checks) */
static struct qce {
	uint32_t	addr;
	int		used, periodic, f_nths, f_smask0, f_bad;
	unsigned	f_once;		/* split checks reported (F_*) */
	uint8_t		snap[48];
	uint32_t	qtd, qtd_tok;
	unsigned long	lru;
} qc[QC];
static unsigned long qc_clock;

/* async ring membership, QHs unlinked and waiting for the doorbell */
static uint32_t	ring[RING_MAX];
static int	nring, ring_bad;
static struct { uint32_t addr; uint8_t snap[48]; } limbo[NLIMBO];
static int	nlimbo;

static struct { uint32_t gen, addr; } pset[PSET];
static uint32_t	pgen;
static int	ptype_bad;

/* counters */
static unsigned long viol[MODEL_EHCI_V_N], n_viol, n_logs;
static const char *last_viol = "";
static unsigned long n_hcreset, n_mmio_wr, n_cfg_wr, n_lost, n_susp,
		     n_bad_dma, n_uframes, n_txn, n_naks, n_timeouts,
		     n_stalls, n_babble, n_iaa, n_loops, n_qtds,
		     n_itd, n_isoc_bytes;
static int	povc;		/* p-overcommit counted this microframe */
static unsigned long tt_cnt[MODEL_EHCI_TT_N];
static int	tt_fault[MODEL_EHCI_TT_F_N];
static int	tt_budget_bad;

static const char *const vname[MODEL_EHCI_V_N] = {
	"bios-owns", "bios-semaphore", "mmio-width", "unmodelled-register",
	"hcreset-running", "schedule-enable", "list-write", "doorbell-idle",
	"short-reset", "reset-halted", "port-sequence", "qh-write",
	"qtd-write", "unlink-reuse", "not-hs", "smask0", "async-ring",
	"periodic-type", "qtd-bad", "setup-busy", "setup-bad", "toggle-out",
	"toggle-in", "unconf-ep", "no-ep", "collision", "ctrl-seq",
	"status-len", "req-state", "oversize", "bad-cbw", "bot-seq",
	"itd-ep", "itd-mult", "itd-len", "itd-page", "p-overcommit",
	"split-route", "split-speed", "split-cflag", "split-smask",
	"split-cmask", "split-state", "async-smask", "tt-budget",
	"hub-port", "hub-unpowered"
};

/* ---- helpers ------------------------------------------------------------ */

static double
now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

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

static unsigned
umin(unsigned a, unsigned b)
{
	return a < b ? a : b;
}

static void
violation(int k)
{
	viol[k]++;
	n_viol++;
	last_viol = vname[k];
	if (n_logs++ < 64)
		fprintf(stderr, "[ehci-model] VIOLATION: %s\n", vname[k]);
}

static int
halted(void)
{
	return (usbsts & STS_HALTED) != 0;
}

/* ---- the firmware side ---------------------------------------------------- */

/* lets go 20 ms after the OS asked (mode bios/chain/none) */
static void
bios_run(void)
{
	if ((legsup & 0x00010000u) && (legsup & 0x01000000u) &&
	    mode != 1 && t_os > 0 && now() - t_os >= 0.020) {
		legsup &= ~0x00010000u;
		legctl &= ~0x0000E03Fu;		/* the BIOS turns its SMIs off */
	}
}

static int
bios_owns(void)
{
	bios_run();
	if (ls_off == 0 || !(legsup & 0x00010000u))
		return 0;
	/* given up on: the OS waited its second, then took it */
	return !(t_os > 0 && now() - t_os >= 0.9);
}

/* ---- DMA ---------------------------------------------------------------- */

/* arenas are kept sorted by bus address (the stack run has one per page) */
void
model_ehci_add_arena(uintptr_t va, uint32_t bus, uintptr_t size)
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
model_ehci_del_arena(uintptr_t va)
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

/* bus -> VA without side effects; NULL if outside every arena */
static uint8_t *
xlate(uint32_t a, uint32_t len)
{
	int lo = 0, hi = narenas - 1, mid, i = -1;

	while (lo <= hi) {		/* the last arena starting <= a */
		mid = (lo + hi) / 2;
		if (arenas[mid].bus <= a) {
			i = mid;
			lo = mid + 1;
		} else
			hi = mid - 1;
	}
	if (i < 0 || (uint64_t)a + len >
	    (uint64_t)arenas[i].bus + arenas[i].size)
		return NULL;
	return (uint8_t *)(arenas[i].va + (uintptr_t)(a - arenas[i].bus));
}

static void set_pss(int v);
static void set_ass(int v);
static void on_halt(void);

/* §2.3.2 HSE: the HC clears Run/Stop and halts */
static void
host_error(uint32_t a)
{
	n_bad_dma++;
	if (n_logs++ < 64)
		fprintf(stderr, "[ehci-model] host system error: DMA to bus "
			"0x%08x outside every arena\n", a);
	usbsts |= STS_HSE | STS_HALTED;
	usbcmd &= ~CMD_RS;
	fatal = 1;
	set_pss(0);
	set_ass(0);
	on_halt();
}

/* a controller DMA; NULL = master abort (HSE raised, HC halted) */
static uint8_t *
dma(uint32_t a, uint32_t len)
{
	uint8_t *p = xlate(a, len);

	if (!p)
		host_error(a);
	return p;
}

/* ---- descriptors ---------------------------------------------------------- */

static const uint8_t msc_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x12, 0x00, 0x00, 0x01,
	1, 2, 3, 1
};

static const uint8_t msc_cfg_desc[32] = {		/* high speed */
	9, 2, 32, 0, 1, 1, 0, 0x80, 100,
	9, 4, 0, 0, 2, 8, 6, 0x50, 0,
	7, 5, 0x81, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0,
	7, 5, 0x02, 2, BULK_MPS & 0xff, BULK_MPS >> 8, 0
};

static const uint8_t msc_osc_desc[32] = {		/* full speed */
	9, 7, 32, 0, 1, 1, 0, 0x80, 100,
	9, 4, 0, 0, 2, 8, 6, 0x50, 0,
	7, 5, 0x81, 2, 64, 0, 0,
	7, 5, 0x02, 2, 64, 0, 0
};

static const uint8_t int_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x14, 0x00, 0x00, 0x01,
	1, 2, 0, 1
};

static const uint8_t int_cfg_desc[25] = {		/* high speed */
	9, 2, 25, 0, 1, 1, 0, 0x80, 50,
	9, 4, 0, 0, 1, 0xFF, 0, 0, 0,
	7, 5, 0x81, 3, INT_MPS, 0, 4		/* 2^(4-1) microframes */
};

static const uint8_t int_osc_desc[25] = {		/* full speed */
	9, 7, 25, 0, 1, 1, 0, 0x80, 50,
	9, 4, 0, 0, 1, 0xFF, 0, 0, 0,
	7, 5, 0x81, 3, INT_MPS, 0, 1
};

/* USB 2.0 9.6.2: the device qualifier of a high-speed capable device */
static const uint8_t qualifier_desc[10] = {
	10, 6, 0x00, 0x02, 0, 0, 0, 64, 1, 0
};

/* a full-speed-only BOT disk (behind the hub): bulk 64 */
static const uint8_t fs_msc_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x18, 0x00, 0x00, 0x01,
	1, 2, 3, 1
};

static const uint8_t fs_msc_cfg_desc[32] = {
	9, 2, 32, 0, 1, 1, 0, 0x80, 100,
	9, 4, 0, 0, 2, 8, 6, 0x50, 0,
	7, 5, 0x81, 2, FS_BULK_MPS, 0, 0,
	7, 5, 0x02, 2, FS_BULK_MPS, 0, 0
};

/* HID 1.11 boot keyboard (as the UHCI model's) */
/* Logitech M500 (046d:c069), as the mouse sent it */
static const uint8_t m500_report_desc[] = {
	0x05,0x01,0x09,0x02,0xa1,0x01,0x09,0x01,0xa1,0x00,0x05,0x09,0x19,0x01,
	0x29,0x08,0x15,0x00,0x25,0x01,0x95,0x08,0x75,0x01,0x81,0x02,0x95,0x00,
	0x81,0x03,0x05,0x01,0x09,0x30,0x09,0x31,0x16,0x01,0xf8,0x26,0xff,0x07,
	0x75,0x0c,0x95,0x02,0x81,0x06,0x09,0x38,0x15,0x81,0x25,0x7f,0x75,0x08,
	0x95,0x01,0x81,0x06,0x05,0x0c,0x0a,0x38,0x02,0x95,0x01,0x81,0x06,0xc0,
	0xc0
};
static const uint8_t kbd_report_desc[63] = {
	0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
	0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
	0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
	0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
	0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65,
	0x81, 0x00, 0xC0
};

static const uint8_t kbd_dev_desc[18] = {
	18, 1, 0x10, 0x01, 0, 0, 0, 8, 0x09, 0x12, 0x19, 0x00, 0x00, 0x01,
	1, 2, 0, 1
};

static uint8_t kbd_cfg_desc[34] = {
	9, 2, 34, 0, 1, 1, 0, 0xA0, 50,
	9, 4, 0, 0, 1, 3, 1, 1, 0,
	9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof kbd_report_desc, 0,
	7, 5, 0x81, 3, 8, 0, 10
};

/* USB 2.0 9.6.1 / 11.23.1: a high-speed hub with a single TT */
static const uint8_t hub_dev_desc[18] = {
#ifdef MODEL_RT_READY
	18, 1, 0x00, 0x02, 9, 0, 2, 64, 0x24, 0x04, 0x12, 0x25, 0x00, 0x01,
#else
	18, 1, 0x00, 0x02, 9, 0, 1, 64, 0x09, 0x12, 0x16, 0x00, 0x00, 0x01,
#endif
	1, 2, 0, 1
};

static const uint8_t hub_cfg_desc[25] = {		/* high speed */
	9, 2, 25, 0, 1, 1, 0, 0xC0, 0,
	9, 4, 0, 0, 1, 9, 0, 0, 0,
	7, 5, 0x81, 3, 1, 0, 12			/* 2^(12-1) microframes */
};

static const uint8_t hub_osc_desc[25] = {		/* full speed */
	9, 7, 25, 0, 1, 1, 0, 0xC0, 0,
	9, 4, 0, 0, 1, 9, 0, 0, 0,
	7, 5, 0x81, 3, 1, 0, 255
};

static const uint8_t hub_qualifier_desc[10] = {
	10, 6, 0x00, 0x02, 9, 0, 0, 64, 1, 0
};

/* USB 2.0 11.23.2.1, 4 ports: individual power switching and over-
 * current, TT think time 16 FS bit times (bits 6:5 = 01) */
static const uint8_t hub_class_desc[9] = {
#ifdef MODEL_RT_READY
	9, 0x29, 2, 0x29, 0x00, HUB_PWRGOOD, 100, 0x00, 0xFF
#else
	9, 0x29, HNPORT, 0x29, 0x00, HUB_PWRGOOD, 100, 0x00, 0xFF
#endif
};

static const char *
kind_name(int kind)
{
	return kind == K_MSC ? "msc" : kind == K_INT ? "int" :
		kind == K_FS ? "fs" : kind == K_LS ? "ls" :
		kind == K_UVC ? "uvc" :
		kind == K_HUB ? "hub" : kind == K_KBD ? "kbd" : "none";
}

/* the descriptors of a device: device, configuration, other speed
 * configuration and qualifier (NULL: request error) */
static const uint8_t *
desc_of(udev *d, int type, int *len)
{
	int hs_cap = d->speed == MODEL_EHCI_SPEED_HS;

	switch (d->kind) {
	case K_HUB:
		*len = type == 6 ? 10 : type == 1 ? 18 : 25;
		return type == 1 ? hub_dev_desc : type == 2 ? hub_cfg_desc :
		       type == 7 ? hub_osc_desc : hub_qualifier_desc;
	case K_KBD:
		*len = type == 1 ? 18 : 34;
		return type == 1 ? kbd_dev_desc : type == 2 ? kbd_cfg_desc :
		       NULL;
	case K_MSC:
		if (!hs_cap) {
			*len = type == 1 ? 18 : 32;
			return type == 1 ? fs_msc_dev_desc : type == 2 ?
			       fs_msc_cfg_desc : NULL;
		}
		*len = type == 6 ? 10 : type == 1 ? 18 : 32;
		return type == 1 ? msc_dev_desc : type == 2 ? msc_cfg_desc :
		       type == 7 ? msc_osc_desc : qualifier_desc;
	default:
		*len = type == 6 ? 10 : type == 1 ? 18 : 25;
		return type == 1 ? int_dev_desc : type == 2 ? int_cfg_desc :
		       type == 7 ? int_osc_desc : qualifier_desc;
	}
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
		s = "UX EHCI model";
	else if (idx == 2)
		s = d->kind == K_MSC ? (d->speed == MODEL_EHCI_SPEED_HS ?
		    "Model HS BOT disk" : "Model FS BOT disk") :
		    d->kind == K_HUB ? "Model HS hub" :
		    d->kind == K_KBD ? "Model boot keyboard" :
		    "Model HS interrupt device";
	else if (idx == 3 && d->kind == K_MSC)
		s = d->speed == MODEL_EHCI_SPEED_HS ? "000000000002" :
		    "000000000003";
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
	(void)d;
	return ep == 0 || ep == 1;	/* msc bulk 0x81, int 0x81 */
}

static int
ep_out_exists(udev *d, int ep)
{
	return ep == 0 || (d->kind == K_MSC && ep == 2);
}

static unsigned
ep_mps(udev *d, int ep)
{
	if (ep == 0)
		return d->mps0;
	return d->kind == K_INT || d->kind == K_KBD ? INT_MPS :
	       d->kind == K_HUB ? 1 : d->bmps;
}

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

/* the camera keeps its own device state: mirror what routing needs */
static void
uvc_sync(udev *d)
{
	d->state = model_uvc_state(d->cam);
	d->addr = (uint8_t)model_uvc_address(d->cam);
	d->config = (uint8_t)model_uvc_config(d->cam);
}
static void hub_ports_off(udev *d);
static void tt_forget_dev(udev *d);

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
#ifdef MODEL_USB_FUNCTION
	if (d->function)
		d->function->ops->reset(d->function);
#endif
	if (d->kind == K_HUB)
		hub_ports_off(d);	/* USB 2.0 11.10: ports powered off */
	tt_forget_dev(d);
	d->proto = 1;			/* HID: report protocol after reset */
	d->idle = 125;
	d->leds = 0;
	d->state = MODEL_EHCI_DEV_RESET;
	d->addr = 0;
	d->addr_pending = 0;
	d->config = 0;
	d->rwake = 0;
	d->ct = CT_IDLE;
	dev_clear_eps(d);
	d->iqh = d->iqn = 0;
	d->bot = B_CBW;
	d->needs_reset = 0;
	msc_sense(d, 0, 0, 0);
}

/* power removed (hub port power off): back to Powered once re-powered */
static void
dev_power_off(udev *d)
{
	if (!d->kind)
		return;
	dev_bus_reset(d);
	d->state = MODEL_EHCI_DEV_POWERED;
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
	if (d->kind && d->state == MODEL_EHCI_DEV_RESET)
		d->state = MODEL_EHCI_DEV_DEFAULT;
}

#define REQ_GET_STATUS		0
#define REQ_CLEAR_FEATURE	1
#define REQ_SET_FEATURE		3
#define REQ_SET_ADDRESS		5
#define REQ_GET_DESCRIPTOR	6
#define REQ_GET_CONFIGURATION	8
#define REQ_SET_CONFIGURATION	9
#define REQ_GET_INTERFACE	10
#define REQ_SET_INTERFACE	11

/* ---- device: the high-speed hub (USB 2.0 ch. 11) ------------------------ */

static struct hub *
hub_of(udev *d)
{
	int i;

	for (i = 0; i < NPORT; i++)
		if (&ports[i].dev == d)
			return d->kind == K_HUB ? &ports[i].hub : NULL;
	return NULL;
}

/* the TT forgets every transaction it holds (hub reset, RESET_TT) */
static void
tt_reset(struct hub *h)
{
	memset(h->ta, 0, sizeof h->ta);
	memset(h->tp, 0, sizeof h->tp);
	h->stopped = 0;
}

/* a device was reset or removed: results it would be ACKed for go */
static void
tt_forget_dev(udev *d)
{
	int i, k;

	for (i = 0; i < NPORT; i++) {
		struct hub *h = &ports[i].hub;

		if (ports[i].dev.kind != K_HUB)
			continue;
		for (k = 0; k < TT_ABUF; k++)
			if (h->ta[k].used && h->ta[k].dev == d)
				h->ta[k].used = 0;
		for (k = 0; k < TT_PBUF; k++)
			if (h->tp[k].used && h->tp[k].dev == d)
				h->tp[k].used = 0;
	}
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
	hp->hs = 0;
	hp->rst_left = hp->rsm_left = 0;
}

static void
hport_power_off(struct hport *hp)
{
	hp->st = hp->chg = 0;
	hp->hs = 0;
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
	tt_reset(h);
}

static uint16_t
hport_status(struct hport *hp)
{
	uint16_t v = hp->st;

	if ((v & HPS_CONNECTION) && hp->dev.speed == MODEL_EHCI_SPEED_LS)
		v |= HPS_LOW_SPEED;
	if ((v & HPS_CONNECTION) && hp->hs)
		v |= HPS_HIGH_SPEED;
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
				violation(MODEL_EHCI_V_HUB_UNPOWERED);
				return 0;
			}
			if (!(hp->st & HPS_CONNECTION) || (hp->st & HPS_RESET))
				return 0;
			hp->st = (uint16_t)((hp->st | HPS_RESET) &
					    ~(HPS_ENABLE | HPS_SUSPEND));
			hp->hs = 0;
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

/* CLEAR_TT_BUFFER (USB 2.0 11.24.2.3): drop the non-periodic buffer of
 * one endpoint (a control endpoint: both directions) */
static void
tt_clear_buffer(struct hub *h, unsigned wv)
{
	unsigned ep = wv & 0xF, addr = (wv >> 4) & 0x7F;
	unsigned type = (wv >> 11) & 3, in = wv >> 15;
	int k;

	for (k = 0; k < TT_ABUF; k++) {
		struct ttx *x = &h->ta[k];

		if (x->used && x->addr == addr && x->ep == ep &&
		    (type == 0 || (unsigned)x->in == in))
			x->used = 0;
	}
}

/* hub class request (USB 2.0 11.24.2); as ctl_request */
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
	/* the TT requests; a single TT is TT_port 1 (11.24.2.3) */
	if (req == REQ_CLEAR_TT_BUFFER || req == REQ_RESET_TT ||
	    req == REQ_GET_TT_STATE || req == REQ_STOP_TT) {
		if (wi != 1 || (bm == 0xA3) != (req == REQ_GET_TT_STATE))
			return -1;
		if (req == REQ_GET_TT_STATE) {
			/* vendor-specific state: wLength zero bytes */
			tt_cnt[MODEL_EHCI_TT_GET_STATE]++;
			memset(b, 0, umin(wl, 64));
			return (int)umin(wl, 64);
		}
		if (wl != 0)
			return -1;
		if (req == REQ_CLEAR_TT_BUFFER) {
			tt_cnt[MODEL_EHCI_TT_CLEAR]++;
			tt_clear_buffer(h, wv);
		} else if (req == REQ_RESET_TT) {
			if (wv != 0)
				return -1;
			tt_cnt[MODEL_EHCI_TT_RESET]++;
			tt_reset(h);
		} else {
			if (wv != 0)
				return -1;
			tt_cnt[MODEL_EHCI_TT_STOP]++;
			h->stopped = 1;
		}
		return 0;
	}
	if (bm == 0xA3 ? req != REQ_GET_STATUS :
	    req != REQ_CLEAR_FEATURE && req != REQ_SET_FEATURE)
		return -1;
	pn = wi & 0xff;
	if (pn < 1 || pn > HNPORT) {
		violation(MODEL_EHCI_V_HUB_PORT);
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

/* one 1 ms tick of hub timers */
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
				hp->hs = hp->dev.speed == MODEL_EHCI_SPEED_HS;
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

/* ---- device: default control pipe -------------------------------------- */

/* a SETUP: -1 protocol STALL, else the IN bytes prepared in cbuf */
static int
ctl_request(udev *d)
{
	const uint8_t *s = d->setup;
	uint8_t bm = s[0], req = s[1];
	unsigned wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	unsigned wl = s[6] | s[7] << 8;
	int type = (bm >> 5) & 3, rcp = bm & 0x1f, in = (bm & 0x80) != 0;
	uint8_t *b = d->cbuf, *h, *tog;
	const uint8_t *c;
	int n;

	if (type == 0 && d->state == MODEL_EHCI_DEV_DEFAULT &&
	    req != REQ_GET_DESCRIPTOR && req != REQ_SET_ADDRESS &&
	    req != REQ_GET_STATUS) {
		violation(MODEL_EHCI_V_REQ_STATE);
		return -1;
	}
	/* the hub descriptor may be read in the Address state (ASSUMED) */
	if (d->state != MODEL_EHCI_DEV_CONFIGURED &&
	    ((rcp == 1 && !(type == 0 && req == REQ_GET_DESCRIPTOR)) ||
	     (rcp == 2 && (wi & 0x0f) != 0) ||
	     (type == 1 && !(d->kind == K_HUB && bm == 0xA0 &&
			     req == REQ_GET_DESCRIPTOR)))) {
		violation(MODEL_EHCI_V_REQ_STATE);
		return -1;
	}
#ifdef MODEL_USB_FUNCTION
	if (d->function && !(type == 0 && req == REQ_SET_ADDRESS)) {
		if (wl > sizeof d->cbuf)
			return -1;
		if (!in && wl)
			return 0; /* defer until OUT data arrives */
		n = d->function->ops->control(d->function, s, b);
		if (n >= 0 && bm == 0 && req == REQ_SET_CONFIGURATION) {
			d->config = (uint8_t)wv;
			d->state = wv ? MODEL_EHCI_DEV_CONFIGURED : MODEL_EHCI_DEV_ADDRESS;
			dev_clear_eps(d);
		}
		if (n >= 0 && bm == 2 && req == REQ_CLEAR_FEATURE && !wv)
			(wi & 0x80 ? d->tog_in : d->tog_out)[wi & 15] = 0; /* USB 2.0 9.4.5 */
		return n;
	}
#endif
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
				if (wi != 0)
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
					if (*h)
						d->n_halts_cleared++;
					*h = 0;
					*tog = 0;	/* USB 2.0 9.4.5 */
				}
				return 0;
			}
			return -1;
		case REQ_SET_ADDRESS:
			if (in || rcp != 0 || wl != 0 || wi != 0 || wv > 127)
				return -1;
			if (d->state == MODEL_EHCI_DEV_CONFIGURED)
				violation(MODEL_EHCI_V_REQ_STATE);
			d->new_addr = (uint8_t)wv;
			d->addr_pending = 1;
			return 0;
		case REQ_GET_DESCRIPTOR:
			if (!in)
				return -1;
			if (rcp == 1) {		/* HID class descriptors */
				if (d->kind != K_KBD || wi != 0)
					return -1;
				if ((wv >> 8) == 0x22) {
					if (kbd_cfg_desc[25] == sizeof m500_report_desc) {
						memcpy(b, m500_report_desc,
						       sizeof m500_report_desc);
						return sizeof m500_report_desc;
					}
					memcpy(b, kbd_report_desc,
					       sizeof kbd_report_desc);
					return sizeof kbd_report_desc;
				}
				if ((wv >> 8) == 0x21) {
					memcpy(b, kbd_cfg_desc + 18, 9);
					return 9;
				}
				return -1;
			}
			if (rcp != 0)
				return -1;
			switch (wv >> 8) {
			case 1:
			case 2:
			case 6:
			case 7:
				if (wv & 0xff)
					return -1;
				if (!(c = desc_of(d, (int)(wv >> 8), &n)))
					return -1;	/* FS only: 9.6.2 */
				memcpy(b, c, (size_t)n);
#ifdef MODEL_RT_READY
				if (c == hub_dev_desc && getenv("MODEL_RT_WRONG_HUB")) b[10] ^= 1;
#endif
				return n;
			case 3:
				return string_desc(d, wv & 0xff, b);
			case 0x29:	/* hub descriptor, standard type */
				if (d->kind != K_HUB || (wv & 0xff))
					return -1;
				memcpy(b, hub_class_desc, sizeof hub_class_desc);
				return sizeof hub_class_desc;
			default:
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
			d->state = wv ? MODEL_EHCI_DEV_CONFIGURED
				      : MODEL_EHCI_DEV_ADDRESS;
			dev_clear_eps(d);
			if (d->kind == K_HUB && !wv)
				hub_ports_off(d);
			return 0;
		case REQ_GET_INTERFACE:
			if (!in || rcp != 1 || wi != 0 || wl != 1)
				return -1;
			b[0] = 0;
			return 1;
		case REQ_SET_INTERFACE:
			if (in || rcp != 1 || wi != 0 || wv != 0 || wl != 0)
				return -1;
			dev_clear_eps(d);
			return 0;
		default:
			return -1;
		}
	}
	if (d->kind == K_HUB)
		return type == 1 ? hub_request(d) : -1;
	if (type != 1 || rcp != 1 || (wi & 0xff) != 0)
		return -1;
	if (d->kind == K_KBD) {		/* HID 1.11 class requests */
		switch (req) {
		case 0x01:	/* GET_REPORT */
			if (!in || (wv >> 8) != 1)
				return -1;
			memcpy(b, d->klast, 8);
			return 8;
		case 0x02:	/* GET_IDLE */
			if (!in || wl != 1)
				return -1;
			b[0] = d->idle;
			return 1;
		case 0x03:	/* GET_PROTOCOL */
			if (!in || wl != 1)
				return -1;
			b[0] = d->proto;
			return 1;
		case 0x09:	/* SET_REPORT (output: the LEDs) */
			if (in || (wv >> 8) != 2 || wl < 1 || wl > 8)
				return -1;
			return 0;
		case 0x0A:	/* SET_IDLE */
			if (in || wl != 0)
				return -1;
			d->idle = (uint8_t)(wv >> 8);
			return 0;
		case 0x0B:	/* SET_PROTOCOL */
			if (in || wl != 0 || wv > 1)
				return -1;
			d->proto = (uint8_t)wv;
			return 0;
		}
		return -1;
	}
	if (d->kind != K_MSC)
		return -1;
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

static int
ctl_setup(udev *d, int tog, const uint8_t *p, unsigned n)
{
	int r;
	unsigned wl;

	if (n != 8) {
		violation(MODEL_EHCI_V_SETUP_BAD);
		return H_NONE;
	}
	if (tog)
		violation(MODEL_EHCI_V_SETUP_BAD);
	if (d->ct != CT_IDLE && d->ct != CT_STALL)
		violation(MODEL_EHCI_V_SETUP_BUSY);
	memcpy(d->setup, p, 8);
	wl = p[6] | p[7] << 8;
	d->wlen = (uint16_t)wl;
	d->coff = 0;
	d->cdone = 0;
	d->addr_pending = 0;
	d->tog_in[0] = d->tog_out[0] = 1;
	r = ctl_request(d);
	if (r < 0) {
		d->ct = CT_STALL;
	} else if (wl == 0) {
		d->ct = CT_STATUS_IN;
	} else if (p[0] & 0x80) {
		d->clen = (uint16_t)umin((unsigned)r, wl);
		d->ct = CT_DATA_IN;
	} else if (wl > sizeof d->cbuf) {
		d->ct = CT_STALL;
	} else {
		d->clen = (uint16_t)wl;
		d->ct = CT_DATA_OUT;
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
	violation(MODEL_EHCI_V_CTRL_SEQ);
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
			if (d->state != MODEL_EHCI_DEV_CONFIGURED)
				d->state = d->addr ? MODEL_EHCI_DEV_ADDRESS
						   : MODEL_EHCI_DEV_DEFAULT;
		}
		d->ct = CT_IDLE;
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
			violation(MODEL_EHCI_V_TOGGLE_OUT);
			return H_ACK;
		}
		if (n)
			violation(MODEL_EHCI_V_STATUS_LEN);
		d->ct = CT_IDLE;
		return H_ACK;
	case CT_DATA_OUT:
		if (n > d->mps0) {
			violation(MODEL_EHCI_V_OVERSIZE);
			return H_NONE;
		}
		if (tog != d->tog_out[0]) {
			violation(MODEL_EHCI_V_TOGGLE_OUT);
			return H_ACK;
		}
		d->tog_out[0] ^= 1;
		k = umin(n, (unsigned)(d->clen - d->coff));
		memcpy(d->cbuf + d->coff, p, k);
		d->coff = (uint16_t)(d->coff + k);
		if (d->coff >= d->clen || n < d->mps0) {
#ifdef MODEL_USB_FUNCTION
			if (d->function) {
				d->ct = d->coff == d->clen &&
				    d->function->ops->control(d->function, d->setup, d->cbuf) == 0 ?
				    CT_STATUS_IN : CT_STALL;
				return H_ACK;
			}
#endif
			if (d->kind == K_KBD && d->setup[1] == 0x09) {
				d->leds = d->cbuf[0];
				d->ct = CT_STATUS_IN;
			} else
				d->ct = CT_STALL;
		}
		return H_ACK;
	}
	violation(MODEL_EHCI_V_CTRL_SEQ);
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

static uint32_t
scsi_exec(udev *d, const uint8_t *cb)
{
	uint32_t lba, cnt, alloc;
	uint8_t *r = d->resp;

	d->use_img = 0;
	d->ddir = 0;
	d->cstatus = 0;
	/* SPC: power-on UNIT ATTENTION (29/00) on the first command other
	 * than INQUIRY and REQUEST SENSE */
	if (d->ua && cb[0] != 0x12) {
		d->ua = 0;
		d->ua_reported++;
		msc_sense(d, 6, 0x29, 0);
		if (cb[0] != 0x03) {
			d->cstatus = 1;
			return 0;
		}
	}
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
	/* a flaky card reader (model_ehci_msc_flaky): 06/28/00 once, then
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
		memcpy(r + 16, "EHCI BOT DISK   ", 16);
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
		violation(MODEL_EHCI_V_BAD_CBW);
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

	/* the thirteen cases (BOT 6.7) */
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
			if (dlen < d->h && dlen % d->bmps == 0)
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
		if (d->off >= d->xfer || n < d->bmps) {
			d->residue = d->h - d->off;
			msc_to_csw(d);
		}
		return H_ACK;
	}
	violation(MODEL_EHCI_V_BOT_SEQ);
	return H_NAK;
}

static int
msc_in(udev *d, uint8_t *buf, unsigned *n)
{
	if (d->bot == B_DIN) {
		*n = umin(d->bmps, d->xfer - d->off);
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
	if (d->state != MODEL_EHCI_DEV_CONFIGURED) {
		violation(MODEL_EHCI_V_UNCONF_EP);
		return 0;
	}
	if (in ? !ep_in_exists(d, ep) : !ep_out_exists(d, ep)) {
		violation(MODEL_EHCI_V_NO_EP);
		return 0;
	}
	if (d->needs_reset)
		d->halt_in[1] = d->halt_out[2] = 1;
	return 1;
}

/*
 * The forced STALL (model_ehci_stall_ep): 1 when this packet is the one
 * the device halts the endpoint on.  A BOT disk halted in its data stage
 * ends the command (ASSUMED): CSW next, status 1, residue = dCBWData-
 * TransferLength - bytes moved, sense ABORTED COMMAND 0B/00/00.
 */
static int
stall_hook(udev *d, int ep_addr)
{
	if (!d->sh_armed || d->sh_ep != ep_addr || d->sh_skip > 0)
		return 0;
	d->sh_armed = 0;
	if (ep_addr & 0x80)
		d->halt_in[ep_addr & 0xF] = 1;
	else
		d->halt_out[ep_addr & 0xF] = 1;
	if (d->kind == K_MSC && (d->bot == B_DIN || d->bot == B_DOUT)) {
		d->residue = d->h - d->off;
		d->cstatus = 1;
		d->stall_after = 0;
		d->bot = B_CSW;
		msc_sense(d, 0x0B, 0, 0);
	}
	return 1;
}

/* a data packet went through on ep_addr (counts the hook's `skip') */
static void
stall_count(udev *d, int ep_addr)
{
	if (d->sh_armed && d->sh_ep == ep_addr && d->sh_skip > 0)
		d->sh_skip--;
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
		violation(MODEL_EHCI_V_SETUP_BAD);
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
#ifdef MODEL_USB_FUNCTION
	if (d->function && d->state == MODEL_EHCI_DEV_CONFIGURED) {
		if (n > d->bmps || tog != d->tog_out[ep]) {
			violation(MODEL_EHCI_V_TOGGLE_OUT);
			return H_NONE;
		}
		r = d->function->ops->out(d->function, ep, p, (int)n);
		if (r < 0)
			return r == MODEL_USBDEV_NAK ? H_NAK : H_STALL;
		d->tog_out[ep] ^= 1;
		return H_ACK;
	}
#endif
	if (!dev_ep_check(d, ep, 0))
		return H_NONE;
	stall_hook(d, ep);
	if (d->halt_out[ep]) {
		d->n_stalls_given++;
		return H_STALL;
	}
	if (n > ep_mps(d, ep)) {
		violation(MODEL_EHCI_V_OVERSIZE);
		return H_NONE;
	}
	if (tog != d->tog_out[ep]) {
		violation(MODEL_EHCI_V_TOGGLE_OUT);
		return H_ACK;
	}
	r = msc_out(d, p, n);	/* only the disk has an OUT endpoint */
	if (r == H_ACK) {
		d->tog_out[ep] ^= 1;
		stall_count(d, ep);
	}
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
#ifdef MODEL_USB_FUNCTION
	if (d->function && d->state == MODEL_EHCI_DEV_CONFIGURED) {
		r = d->function->ops->in(d->function, ep, buf, ep == 1 && d->function->speed == MODEL_USBDEV_FULL ? 16 : (int)d->bmps);
		if (r < 0)
			return r == MODEL_USBDEV_NAK ? H_NAK : H_STALL;
		*n = (unsigned)r;
		*tog = d->tog_in[ep];
		return H_DATA;
	}
#endif
	if (!dev_ep_check(d, ep, 1))
		return H_NONE;
	stall_hook(d, 0x80 | ep);
	if (d->halt_in[ep]) {
		d->n_stalls_given++;
		return H_STALL;
	}
	if (d->kind == K_INT || d->kind == K_KBD) {
		if (!d->iqn)
			return H_NAK;
		memcpy(buf, d->iq[d->iqh], INT_MPS);
		*n = INT_MPS;
		r = H_DATA;
	} else if (d->kind == K_HUB) {
		struct hub *h = hub_of(d);

		if (!h || !(buf[0] = hub_bitmap(h)))
			return H_NAK;
		*n = 1;
		r = H_DATA;
	} else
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
	stall_count(d, 0x80 | ep);
	if (d->kind == K_INT || d->kind == K_KBD) {
		d->iqh = (d->iqh + 1) % KQ;
		d->iqn--;
	} else if (d->kind == K_MSC)
		msc_in_ack(d, n);
}

static int
root_live(struct port *pt)
{
	return (pt->sc & (PS_PO | PS_PE | PS_PR | PS_SUSP | PS_PP)) ==
	       (PS_PE | PS_PP);
}

/* a device on a hub port that its hub's downstream bus reaches */
static int
hport_live(struct port *pt, struct hport *hp)
{
	return root_live(pt) && pt->dev.kind == K_HUB &&
	       pt->dev.state == MODEL_EHCI_DEV_CONFIGURED &&
	       (hp->st & (HPS_POWER | HPS_ENABLE | HPS_RESET |
			  HPS_SUSPEND)) == (HPS_POWER | HPS_ENABLE) &&
	       hp->dev.kind && hp->dev.state >= MODEL_EHCI_DEV_DEFAULT;
}

/* the high-speed devices answering address a (*n of them) */
static udev *
route_hs(int a, int *n)
{
	udev *hit = NULL;
	int i, j;

	*n = 0;
	for (i = 0; i < NPORT; i++) {
		struct port *pt = &ports[i];
		udev *d = &pt->dev;

		if (!d->kind || d->speed != MODEL_EHCI_SPEED_HS || !root_live(pt))
			continue;
		if (d->state >= MODEL_EHCI_DEV_DEFAULT && d->addr == a) {
			hit = d;
			(*n)++;
		}
		if (d->kind != K_HUB)
			continue;
		for (j = 0; j < HNPORT; j++) {
			struct hport *hp = &pt->hub.p[j];

			if (hport_live(pt, hp) &&
			    hp->dev.speed == MODEL_EHCI_SPEED_HS &&
			    hp->dev.addr == a) {
				hit = &hp->dev;
				(*n)++;
			}
		}
	}
	return hit;
}

/* which device takes a token at address a; NULL = nobody */
static udev *
route(int a)
{
	int n;
	udev *hit = route_hs(a, &n);

	if (n > 1) {
		violation(MODEL_EHCI_V_COLLISION);
		return NULL;
	}
	return hit;
}

/*
 * The hub a split token goes to: 1 a live high-speed hub at address ha
 * (*hub), 0 nobody answers at ha, -1 ha is 0 or a device that is not a
 * hub (no TT there).
 */
static int
hub_lookup(unsigned ha, struct port **hub)
{
	int i, n;

	*hub = NULL;
	if (ha == 0)
		return -1;
	for (i = 0; i < NPORT; i++) {
		struct port *pt = &ports[i];

		if (pt->dev.kind == K_HUB && root_live(pt) &&
		    pt->dev.state >= MODEL_EHCI_DEV_DEFAULT &&
		    pt->dev.addr == ha) {
			*hub = pt;
			return 1;
		}
	}
	return route_hs((int)ha, &n) ? -1 : 0;
}

/* the FS/LS device at address a behind any live hub, preferring the one
 * at (pref, port pnum); NULL none */
static udev *
fsls_find(unsigned a, struct port *pref, unsigned pnum, struct port **hub,
	  int *hport)
{
	int i, j;

	if (pref && pnum >= 1 && pnum <= HNPORT) {
		struct hport *hp = &pref->hub.p[pnum - 1];

		if (hport_live(pref, hp) && hp->dev.addr == a &&
		    hp->dev.speed != MODEL_EHCI_SPEED_HS) {
			*hub = pref;
			*hport = (int)pnum - 1;
			return &hp->dev;
		}
	}
	for (i = 0; i < NPORT; i++) {
		struct port *pt = &ports[i];

		if (pt->dev.kind != K_HUB)
			continue;
		for (j = 0; j < HNPORT; j++) {
			struct hport *hp = &pt->hub.p[j];

			if (hport_live(pt, hp) && hp->dev.addr == a &&
			    hp->dev.speed != MODEL_EHCI_SPEED_HS) {
				*hub = pt;
				*hport = j;
				return &hp->dev;
			}
		}
	}
	return NULL;
}

/* ---- the transaction translator (USB 2.0 11.14-11.18) --------------------- */

static struct ttx *
tt_find(struct hub *h, int periodic, unsigned addr, unsigned ep, int in)
{
	struct ttx *pool = periodic ? h->tp : h->ta;
	int k, np = periodic ? TT_PBUF : TT_ABUF;

	for (k = 0; k < np; k++)
		if (pool[k].used && pool[k].addr == addr && pool[k].ep == ep &&
		    pool[k].in == in)
			return &pool[k];
	return NULL;
}

/* FS bit times of a FS/LS transaction with n data bytes (ASSUMED: 13
 * bytes of token, handshake, sync, EOP and gaps; LS bits are 8 FS bits) */
static unsigned
fs_bits(int ls, unsigned n)
{
	return (ls ? 64u : 8u) * (13u + n);
}

/*
 * The TT runs the FS/LS transaction on its downstream bus, in the
 * microframe after the start-split (ASSUMED: the model runs the device at
 * once and makes the result visible only when the transaction would have
 * ended).  IN data is ACKed to the device by the TT; the model applies
 * that acknowledgement when the complete-split collects the data (an
 * uncollected result is lost to the device too: it sends it again).
 */
static void
tt_downstream(struct port *hpt, struct ttx *x, int ls, int pid, int tog,
	      const uint8_t *data, unsigned len)
{
	static unsigned long busy_uf;
	static unsigned busy_bits;
	struct hub *h = &hpt->hub;
	udev *d = NULL;
	unsigned n = 0, bits;
	int i, r = H_NONE, dtog = 0;

	tt_cnt[MODEL_EHCI_TT_DOWNSTREAM]++;
	if (tt_fault[MODEL_EHCI_TT_F_ERR] > 0) {
		tt_fault[MODEL_EHCI_TT_F_ERR]--;	/* the device never sees it */
	} else {
		for (i = 0; i < HNPORT && !d; i++) {
			struct hport *hp = &h->p[i];

			if (hport_live(hpt, hp) && hp->dev.addr == x->addr &&
			    hp->dev.speed == (ls ? MODEL_EHCI_SPEED_LS :
					      MODEL_EHCI_SPEED_FS))
				d = &hp->dev;
		}
		if (d && pid == PID_SETUP)
			r = dev_setup(d, x->ep, tog, data, len);
		else if (d && pid == PID_OUT)
			r = dev_out(d, x->ep, tog, data, len);
		else if (d)
			r = dev_in(d, x->ep, x->data, &n, &dtog);
	}
	x->dev = NULL;
	x->n = 0;
	if (r == H_DATA) {
		x->dev = d;
		x->n = n;
		x->tog = dtog;
	}
	x->res = r == H_NONE ? H_ERR : r;
	bits = fs_bits(ls, pid == PID_IN ? n : len);
	if (x->periodic) {
		/* periodic transactions of one start microframe run one
		 * after the other in Y+1 (11.18) */
		if (busy_uf != x->start + 1)
			busy_bits = 0;
		busy_uf = x->start + 1;
		busy_bits += bits;
		bits = busy_bits;
	}
	x->ready = x->start + 1 + (bits + TT_FS_UF_BITS - 1) / TT_FS_UF_BITS;
}

/* a start-split reaches the hub: H_ACK, H_NAK (busy) or H_NONE */
static int
tt_start(struct port *hpt, int periodic, int ls, unsigned addr, unsigned ep,
	 int pid, int tog, const uint8_t *data, unsigned len)
{
	struct hub *h;
	struct ttx *x, *pool;
	int k, np, in = pid == PID_IN;

	if (!hpt || hpt->hub.stopped)
		return H_NONE;
	h = &hpt->hub;
	pool = periodic ? h->tp : h->ta;
	np = periodic ? TT_PBUF : TT_ABUF;
	x = tt_find(h, periodic, addr, ep, in);
	if (!periodic) {
		if (tt_fault[MODEL_EHCI_TT_F_SSPLIT_NAK] > 0) {
			tt_fault[MODEL_EHCI_TT_F_SSPLIT_NAK]--;
			return H_NAK;
		}
		if (x)
			return H_ACK;	/* a repeated start-split: no new
					   transaction (ASSUMED) */
		for (k = 0; k < np && pool[k].used; k++)
			;
		if (k == np)
			return H_NAK;	/* both buffers busy */
		x = &pool[k];
	} else if (!x) {
		x = &pool[0];
		for (k = 0; k < np; k++) {
			if (!pool[k].used) {
				x = &pool[k];
				break;
			}
			if (pool[k].start < x->start)
				x = &pool[k];
		}
	}
	memset(x, 0, sizeof *x);
	x->used = 1;
	x->periodic = periodic;
	x->in = in;
	x->addr = (uint8_t)addr;
	x->ep = (uint8_t)ep;
	x->start = n_uframes;
	tt_downstream(hpt, x, ls, pid, tog, data, len);
	return H_ACK;
}

/* a complete-split: the handshake in *h, the transaction (or NULL) */
static struct ttx *
tt_complete(struct port *hpt, int periodic, unsigned addr, unsigned ep,
	    int in, int *h)
{
	struct ttx *x;

	*h = H_NONE;
	if (!hpt || hpt->hub.stopped)
		return NULL;
	if (!(x = tt_find(&hpt->hub, periodic, addr, ep, in)))
		return NULL;
	if (periodic && n_uframes > x->start + TT_P_KEEP) {
		x->used = 0;		/* aged out of the pipeline */
		return NULL;
	}
	if (n_uframes < x->ready) {
		*h = H_NYET;
		return x;
	}
	if (tt_fault[MODEL_EHCI_TT_F_NYET] > 0) {
		tt_fault[MODEL_EHCI_TT_F_NYET]--;
		*h = H_NYET;
		return x;
	}
	*h = x->res;
	return x;
}

/* ---- QH cache: what the HC last wrote ------------------------------------- */

static struct qce *
qc_find(uint32_t a)
{
	int i;

	for (i = 0; i < QC; i++)
		if (qc[i].used && qc[i].addr == a)
			return &qc[i];
	return NULL;
}

static struct qce *
qc_get(uint32_t a)
{
	struct qce *e = qc_find(a), *old = &qc[0];
	int i;

	if (e) {
		e->lru = ++qc_clock;
		return e;
	}
	for (i = 0; i < QC; i++) {
		if (!qc[i].used) {
			old = &qc[i];
			break;
		}
		if (qc[i].lru < old->lru)
			old = &qc[i];
	}
	memset(old, 0, sizeof *old);
	old->addr = a;
	old->lru = ++qc_clock;
	return old;		/* used is set once a snapshot exists */
}

static void
qc_drop(uint32_t a)
{
	struct qce *e = qc_find(a);

	if (e)
		e->used = 0;
}

static void
qc_drop_kind(int periodic)
{
	int i;

	for (i = 0; i < QC; i++)
		if (qc[i].used && qc[i].periodic == periodic)
			qc[i].used = 0;
}

/* ---- limbo: unlinked async QHs waiting for the doorbell ------------------ */

static int
limbo_find(uint32_t a)
{
	int i;

	for (i = 0; i < nlimbo; i++)
		if (limbo[i].addr == a)
			return i;
	return -1;
}

static void
limbo_del(int i)
{
	limbo[i] = limbo[--nlimbo];
}

static void
limbo_add(uint32_t a)
{
	uint8_t *p = xlate(a, 48);

	if (!p) {
		violation(MODEL_EHCI_V_UNLINK_REUSE);	/* already gone */
		qc_drop(a);
		return;
	}
	if (limbo_find(a) >= 0 || nlimbo == NLIMBO)
		return;
	limbo[nlimbo].addr = a;
	memcpy(limbo[nlimbo].snap, p, 48);
	nlimbo++;
}

static void
limbo_check(void)
{
	uint8_t *p;
	int i;

	for (i = 0; i < nlimbo; ) {
		p = xlate(limbo[i].addr, 48);
		if (!p || memcmp(p, limbo[i].snap, 48) != 0) {
			violation(MODEL_EHCI_V_UNLINK_REUSE);
			qc_drop(limbo[i].addr);
			limbo_del(i);
			continue;
		}
		i++;
	}
}

static void
limbo_release(void)
{
	int i;

	for (i = 0; i < nlimbo; i++)
		qc_drop(limbo[i].addr);
	nlimbo = 0;
}

static void ring_refresh(void);

static void
iaa_complete(void)
{
	usbsts |= STS_IAA;
	usbcmd &= ~CMD_IAAD;
	iaa_armed = 0;
	n_iaa++;
	limbo_release();
	ring_refresh();
}

/* ---- schedule status ------------------------------------------------------ */

static void
set_pss(int v)
{
	if (v == pss)
		return;
	pss = v;
	if (!v)
		qc_drop_kind(1);
}

static void
set_ass(int v)
{
	if (v == ass)
		return;
	ass = v;
	nring = 0;
	ring_bad = 0;
	if (!v) {
		recl = 0;
		limbo_release();
		qc_drop_kind(0);
	}
}

/*
 * The HC stops touching memory when it halts: software may then rewrite
 * the schedules freely, so the HC-side views are forgotten (ASSUMED).
 */
static void
on_halt(void)
{
	memset(qc, 0, sizeof qc);
	nlimbo = 0;
	nring = 0;
	ring_bad = ptype_bad = 0;
	recl = 0;
}

/* while halted the status bits read as the enables (ASSUMED) */
static void
sched_mirror(void)
{
	set_pss((usbcmd & CMD_PSE) != 0);
	set_ass((usbcmd & CMD_ASE) != 0);
}

/* ---- qTD execution (§4.10) ------------------------------------------------ */

enum { R_IDLE, R_PROGRESS, R_NOBUDGET, R_FATAL };

/*
 * Move n bytes between data and the qTD buffer in the overlay of q,
 * starting at page cpage, offset off.  0 ok, -1 host error, -2 the
 * buffer runs past page 4.
 */
static int
buf_io(uint8_t *q, unsigned cpage, unsigned off, uint8_t *data, unsigned n,
       int to_mem)
{
	uint32_t pg;
	unsigned c;
	uint8_t *p;

	while (n) {
		if (cpage > 4)
			return -2;
		pg = get32(q + 28 + 4 * cpage) & ~0xFFFu;
		c = umin(n, 4096 - off);
		if (!(p = dma(pg + off, c)))
			return -1;
		if (to_mem)
			memcpy(p, data, c);
		else
			memcpy(data, p, c);
		n -= c;
		data += c;
		off += c;
		if (off == 4096) {
			off = 0;
			cpage++;
		}
	}
	return 0;
}

/* retire the overlay's qTD: write its token back (§4.10.4) */
static int
retire(uint8_t *q, struct qce *e, uint32_t tok, int err)
{
	uint8_t *t;

	put32(q + 24, tok);
	if (!(t = dma(e->qtd, 32)))
		return -1;
	put32(t + 8, tok);
	n_qtds++;
	if (tok & TK_IOC)
		pend_int = 1;
	if (err)
		pend_err = 1;
	return 0;
}

/* advance the queue (§4.10.2): 1 overlaid, 0 nothing to do, -1 fatal */
static int
advance(uint8_t *q, struct qce *e)
{
	uint32_t ch = get32(q + 4), tok = get32(q + 24);
	uint32_t nxt = get32(q + 16), alt = get32(q + 20), ptr, tt, nt;
	unsigned bytes = (tok >> 16) & 0x7FFF;
	uint8_t *t;

	ptr = bytes && !(alt & LP_T) ? alt : nxt;
	if (ptr & LP_T)
		return 0;
	ptr &= ~0x1Fu;
	if (!(t = dma(ptr, 32)))
		return -1;
	tt = get32(t + 8);
	if (!(tt & TK_ACTIVE))
		return 0;
	/* the overlay */
	nt = tt;
	if (!(ch & QH_DTC))
		nt = (nt & ~TK_DT) | (tok & TK_DT);	/* toggle stays in QH */
	put32(q + 12, ptr);
	put32(q + 16, get32(t));
	put32(q + 20, (get32(t + 4) & ~0x1Eu) | (((ch >> 28) & 0xFu) << 1));
	put32(q + 24, nt);
	put32(q + 28, get32(t + 12));
	put32(q + 32, get32(t + 16) & ~0xFFu);	/* C-prog-mask 0 */
	put32(q + 36, get32(t + 20) & ~0xFFFu);	/* S-bytes, FrameTag 0 */
	put32(q + 40, get32(t + 24));
	put32(q + 44, get32(t + 28));
	e->qtd = ptr;
	e->qtd_tok = tt;
	if (((ch >> 12) & 3) != EPS_HS && (tt & TK_SPLITX))
		violation(MODEL_EHCI_V_SPLIT_STATE);	/* §3.5.3: 0 */
	if (((tt >> 8) & 3) == 3 || ((tt >> 16) & 0x7FFF) > 0x5000) {
		violation(MODEL_EHCI_V_QTD_BAD);
		if (retire(q, e, (nt & ~TK_ACTIVE) | TK_HALTED, 1) < 0)
			return -1;
	}
	return 1;
}

/* one transaction for the overlay of q (§4.10.3) */
static int
exec_txn(uint8_t *q, struct qce *e)
{
	static uint8_t pkt[MAX_PKT];
	uint32_t ch = get32(q + 4), tok = get32(q + 24), st;
	unsigned addr = ch & 0x7F, ep = (ch >> 8) & 0xF;
	unsigned mps = (ch >> 16) & 0x7FF, pid = (tok >> 8) & 3;
	unsigned bytes = (tok >> 16) & 0x7FFF, cpage = (tok >> 12) & 7;
	unsigned cerr = (tok >> 10) & 3, dt = tok >> 31;
	unsigned off = get32(q + 28) & 0xFFF, len, n = 0, done = 0, err = 0;
	int h = H_NONE, dtog = 0, r;
	udev *d;

	if (pid == PID_SETUP)
		len = bytes;
	else
		len = umin(bytes, mps);
	if (len > MAX_PKT || (mps == 0 && bytes && pid != PID_SETUP)) {
		if (!e->f_bad)
			violation(MODEL_EHCI_V_QTD_BAD);
		e->f_bad = 1;
		return retire(q, e, (tok & ~TK_ACTIVE) | TK_HALTED, 1) < 0 ?
			R_FATAL : R_PROGRESS;
	}
	if ((int)(len + TXN_OVERHEAD) > budget)
		return R_NOBUDGET;
	budget -= (int)(len + TXN_OVERHEAD);
	n_txn++;
	st = tok & 0xFFu;
	if (pid != PID_IN && len) {
		r = buf_io(q, cpage, off, pkt, len, 0);
		if (r == -1)
			return R_FATAL;
		if (r == -2) {
			violation(MODEL_EHCI_V_QTD_BAD);
			st = (st & ~TK_ACTIVE) | TK_HALTED | TK_DBE;
			err = done = 1;
			goto out;
		}
	}
	d = route((int)addr);
	if (d) {
		if (pid == PID_SETUP)
			h = dev_setup(d, (int)ep, (int)dt, pkt, len);
		else if (pid == PID_OUT)
			h = dev_out(d, (int)ep, (int)dt, pkt, len);
		else
			h = dev_in(d, (int)ep, pkt, &n, &dtog);
	}
	switch (h) {
	case H_ACK:		/* OUT / SETUP */
		bytes -= len;
		off += len;
		dt ^= 1;
		if (bytes == 0)
			done = 1;
		break;
	case H_DATA:
		if (n > len) {
			n_babble++;
			st = (st & ~TK_ACTIVE) | TK_BABBLE | TK_HALTED;
			err = done = 1;
			break;
		}
		if ((unsigned)dtog != dt) {
			/* the HC ACKs and drops it (USB 2.0 8.6.4) */
			violation(MODEL_EHCI_V_TOGGLE_IN);
			dev_in_ack(d, (int)ep, n);
			break;
		}
		if (n) {
			r = buf_io(q, cpage, off, pkt, n, 1);
			if (r == -1)
				return R_FATAL;
			if (r == -2) {
				violation(MODEL_EHCI_V_QTD_BAD);
				st = (st & ~TK_ACTIVE) | TK_HALTED | TK_DBE;
				err = done = 1;
				break;
			}
		}
		dev_in_ack(d, (int)ep, n);
		bytes -= n;
		off += n;
		dt ^= 1;
		if (n < len) {			/* short packet */
			done = 1;
			pend_int = 1;		/* §2.3.2 USBINT */
		} else if (bytes == 0)
			done = 1;
		break;
	case H_NAK:
		n_naks++;
		budget += (int)len;
		return R_IDLE;
	case H_STALL:
		n_stalls++;
		budget += (int)len;
		st = (st & ~TK_ACTIVE) | TK_HALTED;
		err = done = 1;
		break;
	default:		/* no handshake: timeout */
		n_timeouts++;
		st |= TK_XACT;
		if (cerr && --cerr == 0) {
			st = (st & ~TK_ACTIVE) | TK_HALTED;
			err = done = 1;
		}
		break;
	}
	cpage += off / 4096;
	off %= 4096;
	if (done)
		st &= ~TK_ACTIVE;
out:
	tok = (uint32_t)dt << 31 | (uint32_t)bytes << 16 | (tok & TK_IOC) |
	      (cpage & 7u) << 12 | cerr << 10 | pid << 8 | (st & 0xFFu);
	put32(q + 28, (get32(q + 28) & ~0xFFFu) | off);
	if (done) {
		if (retire(q, e, tok, err) < 0)
			return R_FATAL;
	} else
		put32(q + 24, tok);
	return R_PROGRESS;
}

/*
 * One split-transaction step for the overlay of a QH whose EPS is FS/LS
 * (§4.12): a start-split in Do-Start, a complete-split in Do-Complete.
 * The HC-owned split state lives in the overlay: SplitXState (token bit
 * 1), C-prog-mask (dword 8 bits 7:0), FrameTag (dword 9 bits 4:0); the
 * S-bytes stay 0 (the whole result comes in one complete-split).
 */
static int
exec_split(uint8_t *q, struct qce *e, struct port *hpt, int periodic, int uf)
{
	static uint8_t pkt[MAX_PKT];
	uint32_t ch = get32(q + 4), cap = get32(q + 8), tok = get32(q + 24), st;
	unsigned addr = ch & 0x7F, ep = (ch >> 8) & 0xF;
	unsigned mps = (ch >> 16) & 0x7FF, pid = (tok >> 8) & 3;
	unsigned bytes = (tok >> 16) & 0x7FFF, cpage = (tok >> 12) & 7;
	unsigned cerr = (tok >> 10) & 3, dt = tok >> 31;
	unsigned off = get32(q + 28) & 0xFFF, len, n = 0, done = 0, err = 0;
	unsigned smask = cap & 0xFF, cmask = (cap >> 8) & 0xFF;
	unsigned cprog = get32(q + 32) & 0xFF, ftag = get32(q + 36) & 0x1F;
	unsigned frame = (frindex >> 3) & 0x1F, below;
	int ls = ((ch >> 12) & 3) == EPS_LS, in = pid == PID_IN;
	int h, r, y, cost, ret = R_PROGRESS, restarted = 0;
	struct ttx *x;

	if (pid == PID_SETUP)
		len = bytes;
	else
		len = umin(bytes, mps);
	if (len > MAX_PKT || (mps == 0 && bytes && pid != PID_SETUP)) {
		if (!e->f_bad)
			violation(MODEL_EHCI_V_QTD_BAD);
		e->f_bad = 1;
		return retire(q, e, (tok & ~TK_ACTIVE) | TK_HALTED, 1) < 0 ?
			R_FATAL : R_PROGRESS;
	}
	st = tok & 0xFFu;
	if (st & TK_SPLITX) {
		/* ---- Do-Complete ---- */
		if (periodic) {
			/* the start microframe: the last S-mask bit before
			 * this one, in the frame the FrameTag names */
			for (y = (int)uf - 1; y >= 0 && !(smask & (1u << y));
			     y--)
				;
			below = y < 0 ? 0 : ((1u << uf) - 1) & ~((2u << y) - 1);
			if (y < 0 || ftag != frame ||
			    (cmask & below & ~cprog)) {
				/* a required complete-split was missed */
				st = (st & ~TK_SPLITX) | TK_MMF;
				cprog = 0;
				tt_cnt[MODEL_EHCI_TT_MISSED]++;
				if (hpt && (x = tt_find(&hpt->hub, 1, addr, ep,
							in)))
					x->used = 0;
				if (smask & (1u << uf)) {
					restarted = 1;
					goto start;
				}
				goto write;
			}
			if (!(cmask & (1u << uf)))
				return R_IDLE;
			if (tt_fault[MODEL_EHCI_TT_F_MISSED] > 0) {
				/* a host hold-off: this one is not issued */
				tt_fault[MODEL_EHCI_TT_F_MISSED]--;
				return R_IDLE;
			}
			cprog |= 1u << uf;
		}
		cost = TXN_OVERHEAD + 4;
		if (cost > budget)
			return R_NOBUDGET;
		budget -= cost;
		tt_cnt[MODEL_EHCI_TT_CSPLIT]++;
		x = tt_complete(hpt, periodic, addr, ep, in, &h);
		if (h != H_NYET && h != H_DATA && x)
			x->used = 0;
		switch (h) {
		case H_NYET:
			tt_cnt[MODEL_EHCI_TT_NYET]++;
			if (!periodic)
				return R_IDLE;
			if (cmask & ~((2u << uf) - 1)) {
				ret = R_IDLE;	/* more complete-splits due */
				break;
			}
			/* NYET to the last complete-split of the C-mask: the
			 * result cannot be had in this frame (ASSUMED: Missed
			 * Micro-Frame, Cerr - 1, restart) */
			x->used = 0;
			st = (st & ~TK_SPLITX) | TK_MMF;
			cprog = 0;
			tt_cnt[MODEL_EHCI_TT_MISSED]++;
			if (cerr && --cerr == 0) {
				st = (st & ~TK_ACTIVE) | TK_HALTED;
				err = done = 1;
			}
			break;
		case H_ACK:		/* OUT / SETUP */
			st &= ~TK_SPLITX;
			bytes -= len;
			off += len;
			dt ^= 1;
			if (bytes == 0)
				done = 1;
			break;
		case H_DATA:
			st &= ~TK_SPLITX;
			n = x->n;
			x->used = 0;
			budget -= (int)n;
			if (!in || n > len) {
				n_babble++;
				st = (st & ~TK_ACTIVE) | TK_BABBLE | TK_HALTED;
				err = done = 1;
				break;
			}
			if ((unsigned)x->tog != dt) {
				/* the HC drops it; the TT had ACKed it */
				violation(MODEL_EHCI_V_TOGGLE_IN);
				dev_in_ack(x->dev, (int)ep, n);
				break;
			}
			if (n) {
				memcpy(pkt, x->data, n);
				r = buf_io(q, cpage, off, pkt, n, 1);
				if (r == -1)
					return R_FATAL;
				if (r == -2) {
					violation(MODEL_EHCI_V_QTD_BAD);
					st = (st & ~TK_ACTIVE) | TK_HALTED |
					     TK_DBE;
					err = done = 1;
					break;
				}
			}
			dev_in_ack(x->dev, (int)ep, n);
			bytes -= n;
			off += n;
			dt ^= 1;
			if (n < len) {
				done = 1;
				pend_int = 1;
			} else if (bytes == 0)
				done = 1;
			break;
		case H_NAK:
			st &= ~TK_SPLITX;
			n_naks++;
			ret = R_IDLE;
			break;
		case H_STALL:
			st = (st & ~(TK_ACTIVE | TK_SPLITX)) | TK_HALTED;
			n_stalls++;
			err = done = 1;
			break;
		default:		/* ERR, or no answer at all */
			tt_cnt[h == H_ERR ? MODEL_EHCI_TT_ERR :
			       MODEL_EHCI_TT_NORESP]++;
			if (h != H_ERR)
				n_timeouts++;
			st = (st & ~TK_SPLITX) | TK_XACT;
			cprog = 0;
			if (cerr && --cerr == 0) {
				st = (st & ~TK_ACTIVE) | TK_HALTED;
				err = done = 1;
			}
			break;
		}
		goto write;
	}
start:
	/* ---- Do-Start ---- */
	if (periodic && !(smask & (1u << uf)))
		return R_IDLE;
	cost = (pid != PID_IN ? (int)len : 0) + TXN_OVERHEAD + 4;
	if (cost > budget) {
		if (!restarted)
			return R_NOBUDGET;
		ret = R_NOBUDGET;
		goto write;
	}
	budget -= cost;
	tt_cnt[MODEL_EHCI_TT_SSPLIT]++;
	if (pid != PID_IN && len) {
		r = buf_io(q, cpage, off, pkt, len, 0);
		if (r == -1)
			return R_FATAL;
		if (r == -2) {
			violation(MODEL_EHCI_V_QTD_BAD);
			st = (st & ~TK_ACTIVE) | TK_HALTED | TK_DBE;
			err = done = 1;
			goto write;
		}
	}
	h = tt_start(hpt, periodic, ls, addr, ep, (int)pid, (int)dt, pkt, len);
	if (periodic) {
		/* no handshake on a periodic start-split (11.18) */
		st |= TK_SPLITX;
		cprog = 0;
		ftag = frame;
	} else if (h == H_ACK) {
		st |= TK_SPLITX;
	} else if (h == H_NAK) {
		tt_cnt[MODEL_EHCI_TT_SSPLIT_NAK]++;
		budget += (int)len;
		return R_IDLE;
	} else {
		tt_cnt[MODEL_EHCI_TT_NORESP]++;
		n_timeouts++;
		st |= TK_XACT;
		if (cerr && --cerr == 0) {
			st = (st & ~TK_ACTIVE) | TK_HALTED;
			err = done = 1;
		}
	}
write:
	cpage += off / 4096;
	off %= 4096;
	if (done)
		st &= ~TK_ACTIVE;
	tok = (uint32_t)dt << 31 | (uint32_t)bytes << 16 | (tok & TK_IOC) |
	      (cpage & 7u) << 12 | cerr << 10 | pid << 8 | (st & 0xFFu);
	put32(q + 28, (get32(q + 28) & ~0xFFFu) | off);
	put32(q + 32, (get32(q + 32) & ~0xFFu) | cprog);
	put32(q + 36, (get32(q + 36) & ~0x1Fu) | ftag);
	if (done) {
		if (retire(q, e, tok, err) < 0)
			return R_FATAL;
	} else
		put32(q + 24, tok);
	return ret;
}

/* does a QH have work queued (overlay active, or an active next qTD)? */
static int
qh_has_work(uint8_t *q)
{
	uint32_t tok = get32(q + 24), nxt = get32(q + 16);
	uint8_t *t;

	if (tok & TK_ACTIVE)
		return 1;
	if ((tok & TK_HALTED) || (nxt & LP_T))
		return 0;
	t = xlate(nxt & ~0x1Fu, 32);
	return t && (get32(t + 8) & TK_ACTIVE);
}

/* the split / mask checks, each reported once per QH while it holds */
#define F_CFLAG		0x01u
#define F_ROUTE		0x02u
#define F_SPEED		0x04u
#define F_SMASK		0x08u
#define F_CMASK		0x10u
#define F_ASMASK	0x20u

static void
once(struct qce *e, unsigned bit, int cond, int kind)
{
	if (!cond) {
		e->f_once &= ~bit;
		return;
	}
	if (!(e->f_once & bit))
		violation(kind);
	e->f_once |= bit;
}

/* checks of a QH with work queued; hpt is the hub its split tokens go to */
static void
qh_checks(uint8_t *q, struct qce *e, int periodic, struct port *hpt)
{
	uint32_t ch = get32(q + 4), cap = get32(q + 8);
	unsigned eps = (ch >> 12) & 3, addr = ch & 0x7F, ep = (ch >> 8) & 0xF;
	unsigned sm = cap & 0xFF, cm = (cap >> 8) & 0xFF;
	int split = eps != EPS_HS, n, y, hport = 0;
	struct port *dh = NULL;
	udev *d;

	if (!qh_has_work(q))
		return;
	once(e, F_ASMASK, !periodic && sm != 0, MODEL_EHCI_V_ASYNC_SMASK);
	once(e, F_CFLAG, split ? (ep == 0) != ((ch & QH_C) != 0) :
	     (ch & QH_C) != 0, MODEL_EHCI_V_SPLIT_CFLAG);
	if (!split) {
		once(e, F_SPEED, !route_hs((int)addr, &n) &&
		     fsls_find(addr, NULL, 0, &dh, &hport) != NULL,
		     MODEL_EHCI_V_SPLIT_SPEED);
		return;
	}
	d = fsls_find(addr, hpt, QH_PORT(cap), &dh, &hport);
	once(e, F_ROUTE, d && (dh != hpt || hport + 1 != (int)QH_PORT(cap)),
	     MODEL_EHCI_V_SPLIT_ROUTE);
	once(e, F_SPEED, d ? d->speed != (eps == EPS_LS ? MODEL_EHCI_SPEED_LS :
					  MODEL_EHCI_SPEED_FS) :
	     route_hs((int)addr, &n) != NULL, MODEL_EHCI_V_SPLIT_SPEED);
	if (!periodic)
		return;
	for (y = 0; y < 8 && !(sm & (1u << y)); y++)
		;
	once(e, F_SMASK, sm && (sm & (sm - 1)), MODEL_EHCI_V_SPLIT_SMASK);
	/* empty, a bit at or before Y (frame wrap: no FSTN in the model),
	 * or nothing in Y+2..7 (no result is ready before Y+2) */
	once(e, F_CMASK, sm && (cm == 0 || (cm & ((2u << y) - 1)) ||
	     !(cm & ~((4u << y) - 1) & 0xFFu)), MODEL_EHCI_V_SPLIT_CMASK);
}

/* visit one QH (async or periodic, microframe uf) */
static int
exec_qh(uint32_t a, uint8_t *q, int periodic, int uf)
{
	struct qce *e = qc_get(a);
	uint32_t ch = get32(q + 4), cap = get32(q + 8);
	unsigned mult = 1, k;
	int r = R_IDLE, x, li, split;
	struct port *hpt = NULL;
	uint8_t *t;

	/* software writes behind the HC's back (§4.10: the HC owns an
	 * active overlay and its qTD) */
	if (e->used && (get32(e->snap + 24) & TK_ACTIVE)) {
		/* dwords 1-11; the H bit may move (a ring operation) */
		if (((get32(q + 4) ^ get32(e->snap + 4)) & ~QH_H) != 0 ||
		    memcmp(q + 8, e->snap + 8, 40) != 0)
			violation(MODEL_EHCI_V_QH_WRITE);
		t = xlate(e->qtd, 32);
		if (t && get32(t + 8) != e->qtd_tok) {
			violation(MODEL_EHCI_V_QTD_WRITE);
			e->qtd_tok = get32(t + 8);	/* report once */
		}
		ch = get32(q + 4);
	}
	e->periodic = periodic;
	split = ((ch >> 12) & 3) != EPS_HS;
	if (split && hub_lookup(QH_HUB(cap), &hpt) < 0) {
		if (!e->f_nths)
			violation(MODEL_EHCI_V_NOT_HS);
		e->f_nths = 1;
		goto out;
	}
	e->f_nths = 0;
	qh_checks(q, e, periodic, hpt);
	if (periodic && split) {
		if (!(cap & 0xFF)) {
			if (qh_has_work(q)) {
				if (!e->f_smask0)
					violation(MODEL_EHCI_V_SMASK0);
				e->f_smask0 = 1;
			} else
				e->f_smask0 = 0;
			goto out;
		}
		e->f_smask0 = 0;
		if (!((cap | cap >> 8) & (1u << uf)))
			goto out;
	} else if (periodic) {
		if (!(cap & 0xFF)) {
			if (qh_has_work(q)) {
				if (!e->f_smask0)
					violation(MODEL_EHCI_V_SMASK0);
				e->f_smask0 = 1;
			} else
				e->f_smask0 = 0;
			goto out;
		}
		e->f_smask0 = 0;
		if (!(cap & (1u << uf)))
			goto out;
		mult = cap >> 30;
		if (mult == 0) {
			if (!e->f_bad && qh_has_work(q))
				violation(MODEL_EHCI_V_QTD_BAD);
			e->f_bad = 1;
			goto out;
		}
	}
	if (!(get32(q + 24) & TK_ACTIVE)) {
		if (get32(q + 24) & TK_HALTED)
			goto out;
		x = advance(q, e);
		if (x < 0)
			return R_FATAL;
		if (x == 0)
			goto out;
	}
	if (split) {			/* one split step per visit */
		if (get32(q + 24) & TK_ACTIVE) {
			x = exec_split(q, e, hpt, periodic, uf);
			if (x == R_FATAL)
				return x;
			r = x;
		}
		goto out;
	}
	for (k = 0; k < mult && (get32(q + 24) & TK_ACTIVE); k++) {
		x = exec_txn(q, e);
		if (x == R_FATAL)
			return x;
		if (x == R_NOBUDGET) {
			r = x;
			break;
		}
		if (x != R_PROGRESS)
			break;
		r = R_PROGRESS;
	}
out:
	memcpy(e->snap, q, 48);
	e->used = 1;
	if ((li = limbo_find(a)) >= 0)
		memcpy(limbo[li].snap, q, 48);
	return r;
}

/* ---- the async schedule (§4.8) -------------------------------------------- */

/* the QHs reachable from ASYNCLISTADDR; -1 on a host error */
static int
async_scan(uint32_t *set, int *nset, int *heads)
{
	uint32_t a = async_addr & ~0x1Fu, link;
	uint8_t *q;
	int n = 0, i, bad = 0;

	*heads = 0;
	for (;;) {
		for (i = 0; i < n; i++)
			if (set[i] == a)
				goto done;
		if (n == RING_MAX) {
			bad = 1;
			break;
		}
		if (!(q = dma(a, 48)))
			return -1;
		set[n++] = a;
		if (get32(q + 4) & QH_H)
			(*heads)++;
		link = get32(q);
		if ((link & LP_T) || LP_TYP(link) != TYP_QH) {
			bad = 1;
			break;
		}
		a = link & ~0x1Fu;
	}
done:
	if (*heads != 1)
		bad = 1;
	if (bad && !ring_bad)
		violation(MODEL_EHCI_V_ASYNC_RING);
	ring_bad = bad;
	*nset = n;
	return 0;
}

/*
 * After an IAA: the ring is what is reachable now; the HC holds nothing of
 * any other async QH (it may be rewritten or freed from here on).
 */
static void
ring_refresh(void)
{
	uint32_t a = async_addr & ~0x1Fu, link;
	uint8_t *q;
	int i, n = 0;

	if (ass) {
		for (;;) {
			for (i = 0; i < n; i++)
				if (ring[i] == a)
					goto done;
			if (n == RING_MAX || !(q = xlate(a, 48)))
				break;
			ring[n++] = a;
			link = get32(q);
			if ((link & LP_T) || LP_TYP(link) != TYP_QH)
				break;
			a = link & ~0x1Fu;
		}
	}
done:
	nring = n;
	for (i = 0; i < QC; i++) {
		int j;

		if (!qc[i].used || qc[i].periodic)
			continue;
		for (j = 0; j < n; j++)
			if (ring[j] == qc[i].addr)
				break;
		if (j == n)
			qc[i].used = 0;
	}
}

static void
async_uframe(int uf)
{
	uint32_t set[RING_MAX], link, a;
	uint8_t *q;
	int nset, heads, i, j, visits = 0, idle = 0, r;

	if (async_scan(set, &nset, &heads) < 0)
		return;
	/* QHs that left the ring wait for the doorbell (§4.8.2) */
	for (i = 0; i < nring; i++) {
		for (j = 0; j < nset; j++)
			if (set[j] == ring[i])
				break;
		if (j == nset)
			limbo_add(ring[i]);
	}
	for (j = 0; j < nset; j++)
		if ((i = limbo_find(set[j])) >= 0)
			limbo_del(i);
	memcpy(ring, set, sizeof set[0] * (size_t)nset);
	nring = nset;

	recl = 1;
	while (!fatal) {
		a = async_addr & ~0x1Fu;
		if (!(q = dma(a, 48)))
			return;
		if (get32(q + 4) & QH_H) {
			if (iaa_armed)
				iaa_complete();
			if (!recl)
				break;		/* a pass with nothing done */
			recl = 0;
		}
		if (++visits > MAX_VISITS || idle > nring + 1)
			break;
		r = exec_qh(a, q, 0, uf);
		if (r == R_FATAL || r == R_NOBUDGET)
			break;
		if (r == R_PROGRESS) {
			recl = 1;
			idle = 0;
		} else
			idle++;
		link = get32(q);
		if ((link & LP_T) || LP_TYP(link) != TYP_QH)
			break;			/* counted by async_scan */
		async_addr = link & ~0x1Fu;
	}
	if (iaa_armed && heads == 0 && !fatal)
		iaa_complete();
}

/* ---- the periodic schedule (§4.6/§4.7) ------------------------------------ */

static int
pset_add(uint32_t a)
{
	unsigned h = ((a >> 5) * 2654435761u) % PSET, i;

	for (i = 0; i < PSET; i++) {
		unsigned j = (h + i) % PSET;

		if (pset[j].gen != pgen) {
			pset[j].gen = pgen;
			pset[j].addr = a;
			return 1;
		}
		if (pset[j].addr == a)
			return 0;
	}
	return 0;
}

static int
pset_has(uint32_t a)
{
	unsigned h = ((a >> 5) * 2654435761u) % PSET, i;

	for (i = 0; i < PSET; i++) {
		unsigned j = (h + i) % PSET;

		if (pset[j].gen != pgen)
			return 0;
		if (pset[j].addr == a)
			return 1;
	}
	return 0;
}

/*
 * Once a frame: forget what the HC knew of periodic QHs no longer
 * reachable from any frame list entry (they may be reused freely after a
 * frame, the spec's rule for the periodic schedule).
 */
static void
periodic_prune(void)
{
	uint32_t link;
	uint8_t *p;
	int i, k;

	for (i = 0; i < QC && !(qc[i].used && qc[i].periodic); i++)
		;
	if (i == QC)
		return;			/* nothing to forget */
	if (++pgen == 0)
		pgen = 1;
	for (i = 0; i < 1024; i++) {
		if (!(p = xlate(plbase + 4u * (unsigned)i, 4)))
			return;
		link = get32(p);
		for (k = 0; k < 1024 && !(link & LP_T); k++) {
			uint32_t a = link & ~0x1Fu;

			if (!pset_add(a) || !(p = xlate(a, 4)))
				break;
			link = get32(p);
		}
	}
	for (i = 0; i < QC; i++)
		if (qc[i].used && qc[i].periodic && !pset_has(qc[i].addr))
			qc[i].used = 0;
}

/* ---- isochronous: iTDs (§3.3, §4.7.1) ------------------------------------- */

/* charge the periodic budget; a microframe over it is a violation */
static void
p_charge(int cost)
{
	if (cost > budget && !povc) {
		violation(MODEL_EHCI_V_P_OVERCOMMIT);
		povc = 1;
	}
	budget -= cost;
}

/*
 * Move n bytes between data and the buffer of iTD t, starting at page pg
 * (0..6) offset off.  0 ok, -1 host error (the caller checked that the
 * buffer stays within page 6).
 */
static int
itd_io(uint8_t *t, unsigned pg, unsigned off, uint8_t *data, unsigned n,
       int to_mem)
{
	unsigned c;
	uint8_t *p;

	while (n) {
		c = umin(n, 4096 - off);
		if (!(p = dma((get32(t + 36 + 4 * pg) & ~0xFFFu) + off, c)))
			return -1;
		if (to_mem)
			memcpy(p, data, c);
		else
			memcpy(data, p, c);
		n -= c;
		data += c;
		off = 0;
		pg++;
	}
	return 0;
}

/* transaction uf of the iTD at a: 0, or -1 on a host error */
static int
exec_itd(uint32_t a, int uf)
{
	static uint8_t pkt[ISO_MAX];
	uint8_t *t;
	uint32_t tr, bp0, bp1;
	unsigned addr, ep, mps, mult, in, len, pg, off, n = 0, st = 0;
	int h;
	udev *d;

	if (!(t = dma(a, 64)))
		return -1;
	tr = get32(t + 4 + 4 * (unsigned)uf);
	if (!(tr & ITD_ACTIVE))
		return 0;
	bp0 = get32(t + 36);
	bp1 = get32(t + 40);
	addr = bp0 & 0x7F;
	ep = (bp0 >> 8) & 0xF;
	in = (bp1 >> 11) & 1;
	mps = bp1 & 0x7FF;
	mult = get32(t + 44) & 3;
	len = (tr >> 16) & 0xFFF;
	pg = (tr >> 12) & 7;
	off = tr & 0xFFF;
	n_itd++;
	if (mult == 0) {
		violation(MODEL_EHCI_V_ITD_MULT);
		st = ITD_XACT;
		goto done;
	}
	if (mps == 0 || mps > 1024 || len > mult * mps || len > ISO_MAX) {
		violation(MODEL_EHCI_V_ITD_LEN);
		st = ITD_XACT;
		goto done;
	}
	if (pg > 6 || (len && pg + (off + len - 1) / 4096 > 6)) {
		violation(MODEL_EHCI_V_ITD_PAGE);
		st = ITD_DBE;
		goto done;
	}
	p_charge((int)(len + TXN_OVERHEAD * mult));
	n_txn++;
	d = route((int)addr);
	if (!in) {
		/* no handshake: the data goes out whoever listens */
		if (len && itd_io(t, pg, off, pkt, len, 0) < 0)
			return -1;
		if (d && (d->kind != K_UVC ||
			  !model_uvc_isoc_ep(d->cam, (int)ep)))
			violation(MODEL_EHCI_V_ITD_EP);
		n = len;
		n_isoc_bytes += len;
		goto done;
	}
	if (!d) {
		n_timeouts++;
		st = ITD_XACT;
		goto done;
	}
	if (d->kind != K_UVC || !model_uvc_isoc_ep(d->cam, (int)(ep | 0x80))) {
		violation(MODEL_EHCI_V_ITD_EP);
		n_timeouts++;
		st = ITD_XACT;
		goto done;
	}
	h = model_uvc_isoc_in(d->cam, (int)ep, mult, pkt, &n);
	if (h != H_DATA) {
		n_timeouts++;
		st = ITD_XACT;
		n = 0;
	} else if (n > len) {
		n_babble++;
		st = ITD_BABBLE;
		n = 0;
	} else if (n) {
		if (itd_io(t, pg, off, pkt, n, 1) < 0)
			return -1;
		n_isoc_bytes += n;
	}
done:
	/* §4.7.1: status, actual length (IN), Active cleared */
	if (!in && !st)
		n = len;
	tr = st | (uint32_t)n << 16 | (tr & (ITD_IOC | 0x7FFFu));
	put32(t + 4 + 4 * (unsigned)uf, tr);
	if (tr & ITD_IOC)
		pend_int = 1;
	return 0;
}

/* FS byte times one periodic split QH takes from its TT per frame
 * (ASSUMED: fs_bits() of a wMaxPacketSize packet) */
static unsigned
tt_load(uint32_t ch)
{
	return fs_bits(((ch >> 12) & 3) == EPS_LS, (ch >> 16) & 0x7FF) / 8;
}

static void
periodic_uframe(int uf)
{
	static unsigned load[128];
	uint32_t link, a, typ, ch, cap;
	uint8_t *p;
	int elems = 0, odd = 0, i, over = 0;

	if (uf == 0)
		memset(load, 0, sizeof load);

	if (!(p = dma(plbase + ((frindex >> 3) & 1023u) * 4, 4)))
		return;
	link = get32(p);
	while (!(link & LP_T) && !fatal) {
		if (++elems > 1024) {
			n_loops++;
			break;
		}
		a = link & ~0x1Fu;
		typ = LP_TYP(link);
		if (typ == TYP_ITD) {
			if (exec_itd(a, uf) < 0 || !(p = dma(a, 4)))
				return;
			link = get32(p);
			continue;
		}
		if (typ != TYP_QH) {
			/* siTD, FSTN: not modelled; dword 0 links on */
			odd = 1;
			if (!(p = dma(a, 4)))
				return;
			link = get32(p);
			continue;
		}
		if (!(p = dma(a, 48)))
			return;
		ch = get32(p + 4);
		cap = get32(p + 8);
		if (uf == 0 && ((ch >> 12) & 3) != EPS_HS && (cap & 0xFF))
			load[QH_HUB(cap)] += tt_load(ch);
		if (exec_qh(a, p, 1, uf) == R_FATAL)
			return;
		link = get32(p);
	}
	if (odd && !ptype_bad)
		violation(MODEL_EHCI_V_PERIODIC_TYPE);
	ptype_bad = odd;
	if (uf != 0)
		return;
	/* the periodic FS/LS load through each TT in this frame */
	for (i = 1; i < 128; i++)
		if (load[i] > TT_FS_BUDGET)
			over = 1;
	if (over && !tt_budget_bad)
		violation(MODEL_EHCI_V_TT_BUDGET);
	tt_budget_bad = over;
}

/* ---- one microframe ------------------------------------------------------- */

static int
itc_value(void)
{
	unsigned v = (usbcmd >> 16) & 0xFF;

	return v == 1 || v == 2 || v == 4 || v == 8 || v == 16 || v == 32 ||
	       v == 64 ? (int)v : 1;
}

static void
post_interrupts(void)
{
	if (pend_int)
		usbsts |= STS_INT;
	if (pend_err)
		usbsts |= STS_ERR;
	pend_int = pend_err = 0;
}

/* the cameras' time: one microframe per executed microframe */
static void
uvc_clock(void)
{
	int i;

	for (i = 0; i < NPORT; i++)
		if (ports[i].dev.kind == K_UVC)
			model_uvc_clock(ports[i].dev.cam, n_uframes,
					  (frindex >> 3) & 0x7FFu);
#ifdef MODEL_USB_FUNCTION
	for (i = 0; i < NPORT; i++) {
		int j;
		for (j = 0; ports[i].dev.kind == K_HUB && j < HNPORT; j++) {
			udev *d = &ports[i].hub.p[j].dev;
			if (d->kind == K_UVC)
				model_uvc_clock(d->cam, n_uframes, (frindex >> 3) & 0x7FFu);
		}
	}
#endif
}

static void
microframe(void)
{
	uint32_t old;
	int uf = frindex & 7;

	fatal = 0;
	povc = 0;
	uvc_clock();
	set_pss((usbcmd & CMD_PSE) != 0);
	set_ass((usbcmd & CMD_ASE) != 0);
	if (nlimbo)
		limbo_check();
	budget = P_BUDGET;
	if (pss && uf == 0)
		periodic_prune();
	if (pss)
		periodic_uframe(uf);
	budget += UF_BUDGET - P_BUDGET;
	if (!fatal && ass)
		async_uframe(uf);
	if (!fatal && iaa_armed && !ass)
		iaa_complete();
	n_uframes++;
	if (fatal) {
		post_interrupts();
		return;
	}
	old = frindex;
	frindex = (frindex + 1) & 0x3FFFu;
	if ((old ^ frindex) & 0x2000u)
		usbsts |= STS_FLR;	/* 1024-entry list: FRINDEX[13] */
	if (frindex % (unsigned)itc_value() == 0)
		post_interrupts();
}

/* ---- ports ------------------------------------------------------------------ */

static void
port_change(struct port *pt, uint32_t bits)
{
	pt->sc |= bits;
	if (!(pt->sc & PS_PO))
		usbsts |= STS_PCD;
}

static void
port_reset_done(struct port *pt)
{
	pt->sc &= ~PS_PR;
	pt->pr_end = 0;
	pt->resets++;
	if (!pt->dev.kind)
		return;
	dev_reset_done(&pt->dev);
	if (pt->dev.speed == MODEL_EHCI_SPEED_HS && !(pt->sc & PS_PO) &&
	    (pt->sc & PS_PP))
		pt->sc |= PS_PE;	/* §2.3.9: HS: the HC enables it */
}

static uint32_t
portsc_read(struct port *pt)
{
	uint32_t v = pt->sc & (PS_PLAIN | PS_PO);

	if (pt->sc & PS_PO)
		return v;		/* the companion's port (ASSUMED view) */
	v |= pt->sc & (PS_W1C | PS_PE | PS_FPR | PS_SUSP | PS_PR);
	if (pt->dev.kind && (pt->sc & PS_PP)) {
		v |= PS_CCS;
		if (!(pt->sc & (PS_PE | PS_PR)))
			v |= pt->dev.speed == MODEL_EHCI_SPEED_LS ? PS_LS_K
							       : PS_LS_J;
	}
	return v;
}

static void
portsc_write(struct port *pt, uint32_t val)
{
	uint32_t old = pt->sc;

	pt->sc &= ~(val & PS_W1C);
	pt->sc = (pt->sc & ~PS_PLAIN) | (val & PS_PLAIN);
	if (!(val & PS_PP)) {
		pt->sc &= ~(PS_PE | PS_PR | PS_SUSP);
		pt->pr_end = 0;
	} else if (!(old & PS_PP) && pt->dev.kind && !(old & PS_PO))
		port_change(pt, PS_CSC);
	/* PortOwner (§2.3.9, §4.2) */
	if ((val & PS_PO) && !(old & PS_PO)) {
		pt->released++;
		pt->sc |= PS_PO;
		pt->sc &= ~(PS_PE | PS_PR | PS_SUSP | PS_FPR | PS_W1C);
		pt->pr_end = 0;
		return;
	}
	if (!(val & PS_PO) && (old & PS_PO)) {
		if (!cf)
			return;		/* PortOwner is 1 while CF is 0 */
		pt->sc &= ~PS_PO;
		if (pt->dev.kind && (pt->sc & PS_PP))
			port_change(pt, PS_CSC);
		return;
	}
	if (pt->sc & PS_PO) {
		if (val & PS_PR)
			violation(MODEL_EHCI_V_PORT_SEQ);
		return;
	}
	/* Port Enabled: software can only clear it */
	if (!(val & PS_PE))
		pt->sc &= ~PS_PE;
	else if (!(pt->sc & PS_PE) && !(val & PS_PR))
		n_susp++;
	/* Port Reset */
	if ((val & PS_PR) && !(old & PS_PR) && (val & PS_PP)) {
		if (val & PS_PE)
			violation(MODEL_EHCI_V_PORT_SEQ);
		if (halted())
			violation(MODEL_EHCI_V_RESET_HALTED);
		pt->sc |= PS_PR;
		pt->sc &= ~(PS_PE | PS_SUSP);
		pt->pr_ticks = 0;
		pt->pr_end = 0;
		dev_bus_reset(&pt->dev);
	} else if (!(val & PS_PR) && (old & PS_PR) && !pt->pr_end) {
		if (pt->pr_ticks < 10)
			violation(MODEL_EHCI_V_SHORT_RESET);
		pt->pr_end = 1;		/* the HC finishes next tick */
	}
	/* suspend / resume: stored */
	if ((val & PS_SUSP) && (pt->sc & PS_PE))
		pt->sc |= PS_SUSP;
	if (val & PS_FPR)
		pt->sc |= PS_FPR;
	else if (pt->sc & PS_FPR)
		pt->sc &= ~(PS_FPR | PS_SUSP);
}

/* ---- init / reset ----------------------------------------------------------- */

static void
dev_init(udev *d, int kind)
{
	memset(d, 0, sizeof *d);
	d->kind = kind;
	d->speed = kind == K_FS ? MODEL_EHCI_SPEED_FS :
		   kind == K_LS ? MODEL_EHCI_SPEED_LS : MODEL_EHCI_SPEED_HS;
	d->mps0 = kind == K_KBD ? 8 : 64;
	d->bmps = BULK_MPS;
	d->ua = kind == K_MSC;
	d->proto = 1;
	d->idle = 125;
	d->state = MODEL_EHCI_DEV_POWERED;
}

static int
attach(int port, int kind)
{
	struct port *pt;
	model_uvc_t *cam = NULL;

	if (port < 0 || port >= NPORT || ports[port].dev.kind)
		return -1;
	if (kind == K_UVC && (!model_uvc_new || !(cam = model_uvc_new(1))))
		return -1;
	pt = &ports[port];
	dev_init(&pt->dev, kind);
	pt->dev.cam = cam;
	memset(&pt->hub, 0, sizeof pt->hub);
	pt->last_kind = kind;
	if (pt->sc & PS_PR)
		dev_bus_reset(&pt->dev);
	if (pt->sc & PS_PR)
		pt->dev.state = MODEL_EHCI_DEV_RESET;
	if (!(pt->sc & PS_PO) && (pt->sc & PS_PP))
		port_change(pt, PS_CSC);
	return 0;
}

static void
clear_schedule_state(void)
{
	memset(qc, 0, sizeof qc);
	nring = nlimbo = 0;
	ring_bad = ptype_bad = 0;
	pss = ass = recl = iaa_armed = 0;
	pend_int = pend_err = 0;
}

static void
hc_reset(void)
{
	int i;

	n_hcreset++;
	usbcmd = 0x00080000u;
	usbsts = STS_HALTED;
	usbintr = 0;
	cf = 0;
	frindex = 0;
	clear_schedule_state();
	for (i = 0; i < NPORT; i++) {	/* back to the companions, no power */
		ports[i].sc = PS_PO;
		ports[i].pr_end = 0;
	}
}

#ifdef MODEL_USB_FUNCTION
static void free_cameras(struct port *pt)
{
	int j;
	for (j = 0; pt->dev.kind == K_HUB && j < HNPORT; j++)
		if (pt->hub.p[j].dev.kind == K_UVC)
			model_uvc_free(pt->hub.p[j].dev.cam);
}
#endif

void *
model_ehci_init(void)
{
	const char *m = getenv("MODEL_EHCI_MODE");
	int i;

	mode = 0;
	if (m != NULL) {
		if (strcmp(m, "stuck") == 0)
			mode = 1;
		else if (strcmp(m, "chain") == 0)
			mode = 2;
		else if (strcmp(m, "free") == 0)
			mode = 3;
		else if (strcmp(m, "none") == 0)
			mode = 4;
	}
	ls_off = mode == 4 ? 0 : mode == 2 ? 0x70 : 0x68;
	chain_cap = 0x0000700Au;		/* ID 0x0A, next 0x70 */
	t_os = 0;
	memset(viol, 0, sizeof viol);
	for (i = 0; i < NPORT; i++)
		if (ports[i].dev.kind == K_UVC)
			model_uvc_free(ports[i].dev.cam);
#ifdef MODEL_USB_FUNCTION
	for (i = 0; i < NPORT; i++)
		free_cameras(&ports[i]);
#endif
	memset(tt_cnt, 0, sizeof tt_cnt);
	memset(tt_fault, 0, sizeof tt_fault);
	tt_budget_bad = 0;
	memset(ports, 0, sizeof ports);
	n_viol = n_logs = n_hcreset = n_mmio_wr = n_cfg_wr = n_lost = 0;
	n_susp = n_bad_dma = n_uframes = n_txn = n_naks = n_timeouts = 0;
	n_stalls = n_babble = n_iaa = n_loops = n_qtds = 0;
	n_itd = n_isoc_bytes = 0;
	last_viol = "";
	narenas = 0;
	clear_schedule_state();
	frindex = plbase = async_addr = 0;
	for (i = 0; i < NPORT; i++)
		ports[i].last_kind = K_INT;
	if (mode == 3) {
		legsup = 0x00000001u;
		legctl = 0;
		usbcmd = 0x00080000u;
		usbsts = STS_HALTED;
		cf = 0;
		for (i = 0; i < NPORT; i++)
			ports[i].sc = PS_PO;	/* unpowered, companions */
		attach(2, K_INT);
		ports[2].sc |= PS_CSC;
	} else {
		legsup = 0x00010001u;		/* the EeePC's reading */
		legctl = 0x000A2005u;
		usbcmd = 0x00080001u;
		usbsts = 0;
		cf = 1;
		for (i = 0; i < NPORT; i++)
			ports[i].sc = PS_PP;
		attach(2, K_INT);		/* HS device, EHCI, enumerated */
		ports[2].sc = PS_PP | PS_PE;
		ports[2].dev.state = MODEL_EHCI_DEV_ADDRESS;
		ports[2].dev.addr = 1;
		ports[4].sc |= PS_PO;		/* FS, companion */
		attach(4, K_FS);
		usbsts = 0;
	}
	usbintr = mode == 3 ? 0 : 0x37;
	return NULL;
}

/* ---- PCI configuration space 0x60..0x7F ---------------------------- */

static uint32_t
cfg_dword(uint32_t off)
{
	bios_run();
	if (ls_off != 0 && off == ls_off)
		return legsup;
	if (ls_off != 0 && off == ls_off + 4)
		return legctl;
	if (mode == 2 && off == 0x68)
		return chain_cap;
	return 0;
}

int
model_ehci_cfg_claims(uint32_t off)
{
	return off >= 0x60 && off < 0x80;
}

uint32_t
model_ehci_cfg_read(uint32_t off, uint32_t width)
{
	uint32_t v = cfg_dword(off & ~3u) >> (8 * (off & 3));

	return width == 4 ? v : v & ((1u << (8 * width)) - 1);
}

void
model_ehci_cfg_write(uint32_t off, uint32_t width, uint32_t val)
{
	uint32_t base = off & ~3u, sh = 8 * (off & 3);
	uint32_t mask = (width == 4 ? 0xFFFFFFFFu :
			 ((1u << (8 * width)) - 1)) << sh;
	uint32_t v = (val << sh) & mask;

	n_cfg_wr++;
	if (ls_off == 0 || (base != ls_off && base != ls_off + 4))
		return;
	if (base == ls_off) {
		/* only the OS semaphore is the OS's to write */
		if (mask & 0x00FF0000u)
			violation(MODEL_EHCI_V_BIOS_SEM);
		if (mask & 0xFF000000u) {
			legsup = (legsup & ~0x01000000u) | (v & 0x01000000u);
			if ((legsup & 0x01000000u) && t_os == 0)
				t_os = now();
		}
		return;
	}
	/* USBLEGCTLSTS: enables R/W, 31:29 W1C, 21:16 read-only */
	legctl &= ~(v & mask & 0xE0000000u);
	legctl = (legctl & ~(mask & 0x0000E03Fu)) | (v & 0x0000E03Fu);
}

/* ---- MMIO ---------------------------------------------------------- */

static uint32_t
usbsts_read(void)
{
	return (usbsts & (STS_W1C | STS_HALTED)) | (recl ? STS_RECL : 0) |
	       (pss ? STS_PSS : 0) | (ass ? STS_ASS : 0);
}

uint32_t
model_ehci_mmio_read(uint32_t off, uint32_t width)
{
	uint32_t v = 0, base = off & ~3u, o;

	if (base < CAPLEN) {
		switch (base) {
		case 0x00: v = 0x01000000u | CAPLEN; break;
		case 0x04: v = HCSPARAMS; break;
		case 0x08: v = mode == 4 ? HCCPARAMS_NONE : HCCPARAMS_ECP;
			   break;
		}
	} else {
		o = base - CAPLEN;
		switch (o) {
		case 0x00: v = usbcmd; break;
		case 0x04: v = usbsts_read(); break;
		case 0x08: v = usbintr; break;
		case 0x0C: v = frindex; break;
		case 0x10: v = 0; break;		/* CTRLDSSEGMENT */
		case 0x14: v = plbase; break;
		case 0x18: v = async_addr; break;
		case 0x40: v = cf; break;
		default:
			if (o >= 0x44 && o < 0x44 + 4 * NPORT)
				v = portsc_read(&ports[(o - 0x44) / 4]);
		}
	}
	v >>= 8 * (off & 3);
	return width == 4 ? v : v & ((1u << (8 * width)) - 1);
}

static void
usbcmd_write(uint32_t val)
{
	unsigned itc = (val >> 16) & 0xFF;

	if (val & CMD_HCRESET) {
		if (!halted())
			violation(MODEL_EHCI_V_HCRESET_RUN);
		hc_reset();
		return;
	}
	if (val & (CMD_FLS | CMD_LHCR | CMD_PARK | 0xFF00F000u))
		n_susp++;
	if (itc != 1 && itc != 2 && itc != 4 && itc != 8 && itc != 16 &&
	    itc != 32 && itc != 64)
		n_susp++;
	if (!halted()) {
		/* §4.6, §4.8: the enable may only move when it equals the
		 * status */
		if (((val ^ usbcmd) & CMD_PSE) &&
		    ((usbcmd & CMD_PSE) != 0) != pss)
			violation(MODEL_EHCI_V_SCHED_ENABLE);
		if (((val ^ usbcmd) & CMD_ASE) &&
		    ((usbcmd & CMD_ASE) != 0) != ass)
			violation(MODEL_EHCI_V_SCHED_ENABLE);
	}
	if (val & CMD_IAAD) {		/* §4.8.2 the doorbell */
		if (!ass)
			violation(MODEL_EHCI_V_DOORBELL_IDLE);
		iaa_armed = 1;
	}
	usbcmd = (val & CMD_RW) | (iaa_armed ? CMD_IAAD : 0);
	if (val & CMD_RS)
		usbsts &= ~STS_HALTED;
	else if (!halted()) {
		usbsts |= STS_HALTED;	/* halts at once (ASSUMED) */
		on_halt();
	}
	if (halted())
		sched_mirror();
}

void
model_ehci_mmio_write(uint32_t off, uint32_t width, uint32_t val)
{
	uint32_t o = off - CAPLEN;

	n_mmio_wr++;
	if (width != 4 || (off & 3) != 0 || off < CAPLEN) {
		violation(MODEL_EHCI_V_MMIO_WIDTH);
		return;
	}
	if (bios_owns())
		violation(MODEL_EHCI_V_BIOS_OWNS);
	switch (o) {
	case 0x00:
		usbcmd_write(val);
		return;
	case 0x04:
		usbsts &= ~(val & STS_W1C);
		return;
	case 0x08:
		usbintr = val & 0x3Fu;
		return;
	case 0x0C:			/* FRINDEX: §2.3.4, only when halted */
		if (!halted())
			violation(MODEL_EHCI_V_LIST_WRITE);
		frindex = val & 0x3FFFu;
		return;
	case 0x10:			/* CTRLDSSEGMENT: no 64-bit */
		if (val)
			n_susp++;
		return;
	case 0x14:
		if (pss && !halted())
			violation(MODEL_EHCI_V_LIST_WRITE);
		if (val & 0xFFFu)
			n_susp++;
		plbase = val & ~0xFFFu;
		return;
	case 0x18:
		if (ass && !halted())
			violation(MODEL_EHCI_V_LIST_WRITE);
		if (val & 0x1Fu)
			n_susp++;
		async_addr = val & ~0x1Fu;
		return;
	case 0x40: {
		int i;

		if ((cf & 1) && !(val & 1)) {		/* all to companions */
			for (i = 0; i < NPORT; i++) {
				ports[i].sc = (ports[i].sc &
				    ~(PS_PE | PS_PR | PS_SUSP | PS_FPR |
				      PS_W1C)) | PS_PO;
				ports[i].pr_end = 0;
			}
		} else if (!(cf & 1) && (val & 1)) {	/* all to the EHCI */
			for (i = 0; i < NPORT; i++) {
				ports[i].sc &= ~PS_PO;
				if (ports[i].dev.kind &&
				    (ports[i].sc & PS_PP))
					port_change(&ports[i], PS_CSC);
			}
		}
		cf = val & 1;
		return;
	}
	}
	if (o >= 0x44 && o < 0x44 + 4 * NPORT) {
		portsc_write(&ports[(o - 0x44) / 4], val);
		return;
	}
	violation(MODEL_EHCI_V_REG);
}

/* ---- time ----------------------------------------------------------------- */

void
model_ehci_tick(void)
{
	int i;

	bios_run();
	for (i = 0; i < NPORT; i++) {
		struct port *pt = &ports[i];

		if (!(pt->sc & PS_PR))
			continue;
		if (pt->pr_end)
			port_reset_done(pt);
		else
			pt->pr_ticks++;
	}
	/* hub timers: the hubs have their own clocks */
	for (i = 0; i < NPORT; i++)
		if (ports[i].dev.kind == K_HUB)
			hub_tick(&ports[i].hub);
	for (i = 0; i < 8 && !halted(); i++)
		microframe();
}

int
model_ehci_irq_level(void)
{
	return (usbsts & usbintr & 0x3Fu) != 0;
}

/* ---- devices -------------------------------------------------------- */

int
model_ehci_attach_msc(int port, uint8_t *image, uint32_t blocks)
{
	if (!image || !blocks || attach(port, K_MSC) < 0)
		return -1;
	ports[port].dev.image = image;
	ports[port].dev.blocks = blocks;
	ports[port].last_image = image;
	ports[port].last_blocks = blocks;
	return 0;
}

int model_ehci_attach_int(int port) { return attach(port, K_INT); }
int model_ehci_attach_uvc(int port) { return attach(port, K_UVC); }

struct model_uvc *
model_ehci_uvc(int port)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_UVC)
		return NULL;
	return ports[port].dev.cam;
}
int model_ehci_attach_fs(int port) { return attach(port, K_FS); }
int model_ehci_attach_ls(int port) { return attach(port, K_LS); }

void
model_ehci_detach(int port)
{
	struct port *pt;

	if (port < 0 || port >= NPORT || !ports[port].dev.kind)
		return;
	pt = &ports[port];
	if (pt->dev.kind == K_UVC)
		model_uvc_free(pt->dev.cam);
#ifdef MODEL_USB_FUNCTION
	free_cameras(pt);
#endif
	tt_forget_dev(&pt->dev);
	memset(&pt->dev, 0, sizeof pt->dev);
	memset(&pt->hub, 0, sizeof pt->hub);	/* all below the hub goes */
	if (pt->sc & PS_PO) {
		/* §4.2.2: back to the EHCI on disconnect, if configured */
		if (cf) {
			pt->sc &= ~PS_PO;
			if (pt->sc & PS_PP)
				port_change(pt, PS_CSC);
		}
		return;
	}
	pt->sc &= ~(PS_PE | PS_SUSP);
	if (pt->sc & PS_PP)
		port_change(pt, PS_CSC);
}

void
model_ehci_unplug(int port, int qemu)
{
	if (port < 0 || port >= NPORT)
		return;
	model_ehci_detach(port);
	if (qemu && (ports[port].sc & PS_PO)) {
		ports[port].sc &= ~PS_PO;
		port_change(&ports[port], PS_CSC);
	}
}

void
model_ehci_plug(int port)
{
	struct port *pt;

	if (port < 0 || port >= NPORT)
		return;
	pt = &ports[port];
	if (pt->last_kind == K_MSC && pt->last_image)
		model_ehci_attach_msc(port, pt->last_image, pt->last_blocks);
	else if (pt->last_kind == K_HUB)
		attach(port, K_HUB);
	else
		attach(port, pt->last_kind == K_MSC ? K_INT : pt->last_kind);
	if (!(pt->sc & PS_PO) && halted())
		n_lost++;	/* on a halted EHCI: nobody sees it */
}

unsigned long
model_ehci_lost_attach(void)
{
	return n_lost;
}

static udev *
pdev(int port)
{
	if (port < 0 || port >= NPORT || !ports[port].dev.kind)
		return NULL;
	return &ports[port].dev;
}

int
model_ehci_int_push(int port, const uint8_t report[8])
{
	udev *d = pdev(port);

	if (!d || d->kind != K_INT || d->iqn == KQ)
		return -1;
	memcpy(d->iq[(d->iqh + d->iqn) % KQ], report, 8);
	d->iqn++;
	return 0;
}

int
model_ehci_int_pending(int port)
{
	udev *d = pdev(port);

	return d && d->kind == K_INT ? d->iqn : -1;
}

int
model_ehci_msc_medium(int port, uint8_t *image, uint32_t blocks)
{
	udev *d = pdev(port);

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

unsigned long
model_ehci_msc_ua_reported(int port)
{
	udev *d = pdev(port);

	return d && d->kind == K_MSC ? d->ua_reported : 0;
}

int
model_ehci_msc_prevent(int port)
{
	udev *d = pdev(port);

	return d && d->kind == K_MSC ? d->prevent : -1;
}

int model_ehci_dev_state(int p) { udev *d = pdev(p); return d ? d->state : -1; }
int model_ehci_dev_addr(int p) { udev *d = pdev(p); return d ? d->addr : -1; }
int model_ehci_dev_config(int p) { udev *d = pdev(p); return d ? d->config : -1; }
int model_ehci_dev_speed(int p) { udev *d = pdev(p); return d ? d->speed : -1; }

unsigned long
model_ehci_released(int port)
{
	return port >= 0 && port < NPORT ? ports[port].released : 0;
}

unsigned long
model_ehci_port_resets(int port)
{
	return port >= 0 && port < NPORT ? ports[port].resets : 0;
}

/* ---- the high-speed hub and its devices ---------------------------- */

int model_ehci_attach_hub(int port) { return attach(port, K_HUB); }

static struct hport *
hport_get(int port, int hport)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_HUB ||
	    hport < 0 || hport >= HNPORT)
		return NULL;
	return &ports[port].hub.p[hport];
}

static struct hport *
hub_attach(int port, int hport, int kind, int speed)
{
	struct hport *hp = hport_get(port, hport);

	if (!hp || hp->dev.kind)
		return NULL;
	dev_init(&hp->dev, kind);
	hp->dev.speed = speed;
	if (kind == K_MSC && speed != MODEL_EHCI_SPEED_HS)
		hp->dev.bmps = FS_BULK_MPS;
	hport_sense(hp);
	return hp;
}

#ifdef MODEL_USB_FUNCTION
int model_ehci_hub_uvc(int port, int hport)
{
	struct hport *hp;
	model_uvc_t *cam;
	if (!model_uvc_new || !(cam = model_uvc_new(1)))
		return -1;
	hp = hub_attach(port, hport, K_UVC, MODEL_EHCI_SPEED_HS);
	if (!hp) {
		model_uvc_free(cam);
		return -1;
	}
	hp->dev.cam = cam;
	return 0;
}

int model_ehci_hub_function(int port, int hport, model_usbdev_t *function)
{
	struct hport *hp;
	if (!function || (function->speed != MODEL_USBDEV_HIGH && function->speed != MODEL_USBDEV_FULL))
		return -1;
	hp = hub_attach(port, hport, K_FUNCTION, function->speed == MODEL_USBDEV_HIGH ?
	                MODEL_EHCI_SPEED_HS : MODEL_EHCI_SPEED_FS);
	if (!hp)
		return -1;
	hp->dev.function = function;
	if (function->speed == MODEL_USBDEV_FULL)
		hp->dev.bmps = FS_BULK_MPS;
	return 0;
}
#endif

static int
hub_attach_disk(int port, int hport, uint8_t *image, uint32_t blocks,
		int speed)
{
	struct hport *hp;

	if (!image || !blocks || !(hp = hub_attach(port, hport, K_MSC, speed)))
		return -1;
	hp->dev.image = image;
	hp->dev.blocks = blocks;
	return 0;
}

int
model_ehci_hub_attach_msc(int port, int hport, uint8_t *image,
			    uint32_t blocks)
{
	return hub_attach_disk(port, hport, image, blocks, MODEL_EHCI_SPEED_FS);
}

int
model_ehci_hub_attach_hs_msc(int port, int hport, uint8_t *image,
			       uint32_t blocks)
{
	return hub_attach_disk(port, hport, image, blocks, MODEL_EHCI_SPEED_HS);
}

/* devices attached as keyboards enumerate as boot mice (or again not) */
void
model_ehci_kbd_as_mouse(int on)
{
	kbd_cfg_desc[9 + 7] = on ? 2 : 1;
	/* 1: its report descriptor makes no sense for a mouse, 2: an M500 */
	kbd_cfg_desc[25] = on == 2 ? sizeof m500_report_desc : sizeof kbd_report_desc;
}

int
model_ehci_hub_attach_kbd(int port, int hport, int low_speed)
{
	return hub_attach(port, hport, K_KBD, low_speed ? MODEL_EHCI_SPEED_LS :
			  MODEL_EHCI_SPEED_FS) ? 0 : -1;
}

void
model_ehci_hub_detach(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	if (!hp || !hp->dev.kind)
		return;
	if (hp->dev.kind == K_UVC)
		model_uvc_free(hp->dev.cam);
	tt_forget_dev(&hp->dev);
	memset(&hp->dev, 0, sizeof hp->dev);
	hport_sense(hp);
}

static udev *
hdev(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp && hp->dev.kind ? &hp->dev : NULL;
}

int
model_ehci_hub_kbd_press(int port, int hport, const uint8_t report[8])
{
	struct hport *hp = hport_get(port, hport);
	udev *d;

	if (!hp || hp->dev.kind != K_KBD)
		return -1;
	d = &hp->dev;
	memcpy(d->klast, report, 8);
	/* remote wakeup resumes the hub port */
	if (d->rwake && (hp->st & HPS_SUSPEND) && !hp->rsm_left)
		hport_resume(hp);
	if (d->iqn == KQ)
		return -1;
	memcpy(d->iq[(d->iqh + d->iqn) % KQ], report, 8);
	d->iqn++;
	return 0;
}

int
model_ehci_hub_kbd_pending(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d && d->kind == K_KBD ? d->iqn : -1;
}

int
model_ehci_hub_kbd_leds(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d && d->kind == K_KBD ? d->leds : -1;
}

int
model_ehci_hub_configured(int port)
{
	if (port < 0 || port >= NPORT || ports[port].dev.kind != K_HUB)
		return -1;
	return ports[port].dev.state == MODEL_EHCI_DEV_CONFIGURED;
}

long
model_ehci_hub_port_status(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp ? (long)hport_status(hp) | (long)hp->chg << 16 : -1;
}

unsigned long
model_ehci_hub_port_resets(int port, int hport)
{
	struct hport *hp = hport_get(port, hport);

	return hp ? hp->n_resets : 0;
}

int
model_ehci_hub_dev_state(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->state : -1;
}

int
model_ehci_hub_dev_addr(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->addr : -1;
}

int
model_ehci_hub_dev_config(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->config : -1;
}

int
model_ehci_hub_dev_speed(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d ? d->speed : -1;
}

unsigned long
model_ehci_hub_msc_ua_reported(int port, int hport)
{
	udev *d = hdev(port, hport);

	return d && d->kind == K_MSC ? d->ua_reported : 0;
}

/* ---- fault injection ------------------------------------------------ */

static udev *
any_dev(int port, int hport)
{
	if (hport < 0)
		return port >= 0 && port < NPORT && ports[port].dev.kind ?
		       &ports[port].dev : NULL;
	return hdev(port, hport);
}

int
model_ehci_stall_ep(int port, int hport, int ep_addr, int skip)
{
	udev *d = any_dev(port, hport);
	int ep = ep_addr & 0xF;

	if (!d || ep == 0 || (ep_addr & 0x70) || skip < 0 ||
	    ((ep_addr & 0x80) ? !ep_in_exists(d, ep) : !ep_out_exists(d, ep)))
		return -1;
	d->sh_armed = 1;
	d->sh_ep = ep_addr & 0x8F;
	d->sh_skip = skip;
	return 0;
}

unsigned long
model_ehci_stalls_given(int port, int hport)
{
	udev *d = any_dev(port, hport);

	return d ? d->n_stalls_given : 0;
}

unsigned long
model_ehci_halts_cleared(int port, int hport)
{
	udev *d = any_dev(port, hport);

	return d ? d->n_halts_cleared : 0;
}

/* the BOT disk at (port, hport), or NULL */
static udev *
msc_dev(int port, int hport)
{
	udev *d = any_dev(port, hport);

	return d && d->kind == K_MSC ? d : NULL;
}

int
model_ehci_msc_flaky(int port, int hport, int ua, unsigned n_fail,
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
model_ehci_msc_flaky_failed(int port, int hport)
{
	udev *d = msc_dev(port, hport);

	return d ? d->fl_failed : 0;
}

unsigned long
model_ehci_msc_flaky_ua(int port, int hport)
{
	udev *d = msc_dev(port, hport);

	return d ? d->fl_ua_n : 0;
}

void
model_ehci_tt_fault(int kind, int count)
{
	if (kind >= 0 && kind < MODEL_EHCI_TT_F_N)
		tt_fault[kind] = count > 0 ? count : 0;
}

unsigned long
model_ehci_tt_count(int what)
{
	return what >= 0 && what < MODEL_EHCI_TT_N ? tt_cnt[what] : 0;
}

/* ---- inspection ---------------------------------------------------- */

void
model_ehci_state(model_ehci_state_t *s)
{
	int i;

	bios_run();
	s->legsup = ls_off ? legsup : 0;
	s->legctl = ls_off ? legctl : 0;
	s->usbcmd = usbcmd;
	s->usbsts = usbsts_read();
	s->usbintr = usbintr;
	s->configflag = cf;
	s->nports = NPORT;
	for (i = 0; i < NPORT; i++)
		s->portsc[i] = ports[i].sc | (ports[i].dev.kind ? PS_CCS : 0);
	s->violations = n_viol;
	s->last_violation = last_viol;
	s->hcresets = n_hcreset;
	s->mmio_writes = n_mmio_wr;
	s->cfg_writes = n_cfg_wr;
	s->mode = mode;
}

unsigned long
model_ehci_violations(void)
{
	return n_viol;
}

unsigned long
model_ehci_violation(int kind)
{
	return kind >= 0 && kind < MODEL_EHCI_V_N ? viol[kind] : 0;
}

const char *
model_ehci_violation_name(int kind)
{
	return kind >= 0 && kind < MODEL_EHCI_V_N ? vname[kind] : "?";
}

unsigned long model_ehci_suspicious(void) { return n_susp; }
unsigned long model_ehci_host_errors(void) { return n_bad_dma; }
unsigned long model_ehci_microframes(void) { return n_uframes; }
unsigned long model_ehci_iaa(void) { return n_iaa; }
unsigned long model_ehci_zero(void) { return 0; }
unsigned long model_ehci_itd_txns(void) { return n_itd; }
unsigned long model_ehci_isoc_bytes(void) { return n_isoc_bytes; }

void
model_ehci_dump(FILE *f)
{
	static const char *const st[] = { "powered", "reset", "default",
					  "address", "configured" };
	int i, j;

	fprintf(f, "EHCI model: mode %d USBLEGSUP 0x%08x USBLEGCTLSTS 0x%08x "
		"USBCMD 0x%08x USBSTS 0x%08x USBINTR 0x%x CONFIGFLAG %u\n",
		mode, legsup, legctl, usbcmd, usbsts_read(), usbintr, cf);
	fprintf(f, "  FRINDEX 0x%04x PERIODICLISTBASE 0x%08x ASYNCLISTADDR "
		"0x%08x ring %d limbo %d iaa-armed %d\n", frindex, plbase,
		async_addr, nring, nlimbo, iaa_armed);
	for (i = 0; i < NPORT; i++) {
		udev *d = &ports[i].dev;

		fprintf(f, "  PORTSC%d 0x%08x (raw 0x%08x) released %lu "
			"resets %lu", i + 1, portsc_read(&ports[i]),
			ports[i].sc, ports[i].released, ports[i].resets);
		if (d->kind)
			fprintf(f, " %s %s addr %u config %u ctl %d",
				kind_name(d->kind), st[d->state],
				d->addr, d->config, d->ct);
		if (d->kind == K_MSC)
			fprintf(f, " bot %d cmds %lu rd %lu wr %lu sense "
				"%x/%02x/%02x", d->bot, d->m_cmds,
				d->m_rd_blk, d->m_wr_blk, d->sk, d->asc,
				d->ascq);
		fputc('\n', f);
		if (d->kind == K_UVC)
			model_uvc_dump(d->cam, f);
		if (d->kind != K_HUB)
			continue;
		for (j = 0; j < HNPORT; j++) {
			struct hport *hp = &ports[i].hub.p[j];
			udev *e = &hp->dev;

			fprintf(f, "    hub port%d status 0x%04x change 0x%04x "
				"resets %lu", j + 1, hport_status(hp), hp->chg,
				hp->n_resets);
			if (e->kind)
				fprintf(f, " %s speed %d %s addr %u config %u "
					"ctl %d", kind_name(e->kind), e->speed,
					st[e->state], e->addr, e->config,
					e->ct);
			if (e->kind == K_MSC)
				fprintf(f, " bot %d cmds %lu rd %lu sense "
					"%x/%02x/%02x", e->bot, e->m_cmds,
					e->m_rd_blk, e->sk, e->asc, e->ascq);
			fputc('\n', f);
		}
	}
	fprintf(f, "  tt: ssplit %lu csplit %lu ss-nak %lu nyet %lu err %lu "
		"noresp %lu missed %lu downstream %lu clear %lu reset %lu "
		"state %lu stop %lu\n", tt_cnt[MODEL_EHCI_TT_SSPLIT],
		tt_cnt[MODEL_EHCI_TT_CSPLIT], tt_cnt[MODEL_EHCI_TT_SSPLIT_NAK],
		tt_cnt[MODEL_EHCI_TT_NYET], tt_cnt[MODEL_EHCI_TT_ERR],
		tt_cnt[MODEL_EHCI_TT_NORESP], tt_cnt[MODEL_EHCI_TT_MISSED],
		tt_cnt[MODEL_EHCI_TT_DOWNSTREAM], tt_cnt[MODEL_EHCI_TT_CLEAR],
		tt_cnt[MODEL_EHCI_TT_RESET], tt_cnt[MODEL_EHCI_TT_GET_STATE],
		tt_cnt[MODEL_EHCI_TT_STOP]);
	fprintf(f, "  %lu violations, %lu HCRESETs, %lu MMIO writes, %lu "
		"config writes, %lu suspicious, %lu host errors\n", n_viol,
		n_hcreset, n_mmio_wr, n_cfg_wr, n_susp, n_bad_dma);
	fprintf(f, "  uframes %lu txn %lu qtds %lu nak %lu timeout %lu stall "
		"%lu babble %lu iaa %lu loops %lu itd %lu isoc-bytes %lu\n",
		n_uframes, n_txn, n_qtds, n_naks, n_timeouts, n_stalls,
		n_babble, n_iaa, n_loops, n_itd, n_isoc_bytes);
	if (n_viol) {
		fprintf(f, " ");
		for (i = 0; i < MODEL_EHCI_V_N; i++)
			if (viol[i])
				fprintf(f, " %s=%lu", vname[i], viol[i]);
		fputc('\n', f);
	}
}
