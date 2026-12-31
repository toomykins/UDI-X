/*
 * tests/models/usb/xhci.h -- interface of the host-side xHCI model
 * (xhci.c): an xHCI 1.2 controller with 4 root ports (1-2 USB 3,
 * 3-4 USB 2), a command ring, one interrupter with a segmented event
 * ring, per-endpoint transfer rings, and emulated USB devices (a Bulk-Only
 * mass storage disk, a HID boot keyboard) behind the root ports.  It is an
 * independent test oracle for an xHCI driver.  See xhci.c for
 * what is modelled and the ASSUMED choices.
 *
 * Written from public specifications only (xHCI 1.2, USB 2.0 ch. 8/9/11,
 * USB 3.2 ch. 9/10, USB MSC Bulk-Only Transport 1.0, SCSI SPC/SBC,
 * HID 1.11).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef MODEL_XHCI_H
#define MODEL_XHCI_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#define MODEL_XHCI_MMIO_SIZE	0x10000		/* BAR0, 64 KiB */
#define MODEL_XHCI_NPORTS		4	/* ports 1-2 USB 3 (SuperSpeed),
					   3-4 USB 2 */

/* port speed IDs (PORTSC Port Speed, default PSI) */
enum {
	MODEL_XHCI_SPEED_FS = 1,
	MODEL_XHCI_SPEED_LS = 2,
	MODEL_XHCI_SPEED_HS = 3,
	MODEL_XHCI_SPEED_SS = 4
};

/*
 * Call before init.  csz64: HCCPARAMS1.CSZ (64-byte contexts).
 * n_scratch: Max Scratchpad Buffers (0..64); the model checks the
 * scratchpad array (DCBAA[0]) at every R/S 0->1: each entry a distinct,
 * page-aligned page inside an arena; while running it writes a marker
 * into each page every tick.  legacy: 0 no USB Legacy Support capability;
 * 1 present, HC BIOS Owned set at power-on, the BIOS releases 50 ms (model
 * time) after HC OS Owned is set; 2 present and the BIOS never releases.
 * A Supported Protocol capability for USB 3.0 (ports 1-2) and one for
 * USB 2.0 (ports 3-4) are always present.
 */
void model_xhci_config(int csz64, int n_scratch, int legacy);

/* power-on: registers, ports, slots; devices detached (arenas are kept) */
void model_xhci_init(void);

/* BAR0; width 1, 2 or 4 */
uint32_t model_xhci_mmio_read(uint32_t off, uint32_t width);
void model_xhci_mmio_write(uint32_t off, uint32_t width, uint32_t val);

/* 1 ms of model time (8 microframes): commands, transfers, port timers,
   the BIOS, interrupt moderation */
void model_xhci_tick(void);

/* INTx: IMAN.IP && IMAN.IE && USBCMD.INTE */
int model_xhci_irq_level(void);

/* DMA memory: bus address -> host pointer; anything outside is a host
   system error (USBSTS.HSE, the controller halts) */
void model_xhci_add_arena(uintptr_t va, uint32_t bus, size_t size);
void model_xhci_del_arena(uintptr_t va);
unsigned long model_xhci_host_errors(void);

unsigned long model_xhci_zero(void);		/* returns 0 */
void model_xhci_dump(FILE *f);

/*
 * Devices.  port is 1..4.  0 on success, -1 (bad port / speed, occupied).
 *   msc  Bulk-Only disk, 512-byte blocks, reads and writes image in place;
 *        SS on ports 1-2, HS or FS on ports 3-4.  ep0 512 (SS) / 64;
 *        bulk IN 0x81, OUT 0x02, MPS 1024 (SS) / 512 (HS) / 64 (FS).
 *   kbd  HID boot keyboard, LS / FS / HS on ports 3-4: interrupt IN 0x81,
 *        8-byte reports; ep0 8 (LS) / 64.  kbd_push queues a report (32
 *        deep, NAK while none); 0, or -1 (no keyboard / queue full).
 * detach: unplug (CCS 0, PED 0, CSC); transfers still queued for the
 * device end with USB Transaction Error and Halt the endpoint.
 */
int model_xhci_attach_msc(int port, int speed, uint8_t *image,
			    uint32_t blocks);
int model_xhci_attach_kbd(int port, int speed);
int model_xhci_kbd_push(int port, const uint8_t report[8]);
void model_xhci_detach(int port);

/*
 * Faults, each applied once.
 * stall_ep: the device STALLs ep_addr (0x81, 0x02; not endpoint 0) after
 *   that many more successful data packets (a BOT disk's CBW and CSW
 *   count); the endpoint stays halted in the device until
 *   CLEAR_FEATURE(ENDPOINT_HALT), which also resets its toggle / sequence
 *   number.  A BOT disk halted in a data stage moves to its status stage:
 *   CSW status 1, residue = dCBWDataTransferLength - bytes moved.
 * xact_errors: the next n transactions on ep_addr (0x00 / 0x80 = the
 *   default control pipe, SETUP and status included) get no handshake.
 *   The xHC retries them while the endpoint's CErr allows (xHCI 4.10.2.7);
 *   CErr 0 retries forever.
 * Both return 0, or -1 (no device / endpoint).
 */
int model_xhci_stall_ep(int port, int ep_addr, int after_packets);
int model_xhci_xact_errors(int port, int ep_addr, int n);
unsigned long model_xhci_halts_cleared(int port, int ep_addr);

/* state, for the tests */
int model_xhci_dev_state(int port);	/* 0 none, 1 default (or powered,
					   not yet reset), 2 addressed,
					   3 configured */
int model_xhci_dev_addr(int port);	/* USB address, -1 if none */
int model_xhci_slots_enabled(void);
uint32_t model_xhci_legsup(void);	/* USBLEGSUP now (0 if absent) */
uint32_t model_xhci_legctlsts(void);
int model_xhci_scratch_ok(void);	/* 1 if the scratchpad array was
					   valid at the last R/S 0->1, or
					   n_scratch is 0 */
int model_xhci_kbd_leds(int port);	/* last SET_REPORT byte, -1 */
unsigned long model_xhci_msc_ua_reported(int port);	/* UNIT ATTN. */

/* host-side protocol violations, itemised (never fatal) */
enum {
	MODEL_XHCI_V_CNR_ACCESS,	/* register write while USBSTS.CNR */
	MODEL_XHCI_V_BIOS_OWNS,	/* operational write while the BIOS owns
				   the HC (not yet given up on: 1 s after
				   HC OS Owned was set) */
	MODEL_XHCI_V_BIOS_SEM,	/* OS changed HC BIOS Owned */
	MODEL_XHCI_V_MMIO,		/* write not a dword to operational /
				   runtime / doorbell space, write to a
				   read-only or unmodelled register,
				   MaxSlotsEn > MaxSlots */
	MODEL_XHCI_V_RUN_WRITE,	/* DCBAAP / CONFIG / ERSTSZ / ERSTBA
				   written while R/S = 1 */
	MODEL_XHCI_V_CRCR_RUNNING,	/* CRCR pointer written while CRR = 1 */
	MODEL_XHCI_V_HCRST_RUNNING, /* HCRST while HCH = 0 */
	MODEL_XHCI_V_RUN_UNREADY,	/* R/S 0->1 with DCBAAP 0, MaxSlotsEn 0 or
				   no event ring */
	MODEL_XHCI_V_SCRATCHPAD,	/* scratchpad array invalid at R/S 0->1 */
	MODEL_XHCI_V_DCBAA,	/* DCBAA entry of the slot 0 at Address
				   Device */
	MODEL_XHCI_V_ERST,		/* ERSTSZ 0 or > ERST Max, segment size
				   not 16..4096, ERSTBA / segment not
				   64-byte aligned */
	MODEL_XHCI_V_ERDP_RANGE,	/* ERDP outside every event ring segment */
	MODEL_XHCI_V_EVENT_FULL,	/* event ring overflowed (ERDP not
				   advanced) */
	MODEL_XHCI_V_ALIGN,	/* Link / dequeue pointer not 16-byte, a
				   context / DCBAAP not 64-byte aligned */
	MODEL_XHCI_V_TRB_TYPE,	/* TRB type reserved or invalid for its
				   ring (or its place in a TD) */
	MODEL_XHCI_V_TRB_FIELD,	/* Setup TRB without IDT or length 8, IDT
				   on an IN or > 8 bytes, Interrupter
				   Target != 0, Link TRB with CH 0 inside a
				   TD, Status TRB length != 0 */
	MODEL_XHCI_V_BOUNDARY,	/* data buffer crosses a 64 KiB boundary
				   (xHCI 6.4.1) */
	MODEL_XHCI_V_CMD_RANGE,	/* command slot ID 0 / > MaxSlotsEn, or
				   endpoint ID 0 */
	MODEL_XHCI_V_INPUT_CTX,	/* input control / slot context invalid:
				   A0/A1 missing in Address Device, D0/D1
				   set, root port / route string / speed */
	MODEL_XHCI_V_EP_CONFIG,	/* endpoint context added that does not fit:
				   MPS 0, type 0, EP type / MPS / Max Burst
				   not the device's endpoint, ep0 MPS not
				   the default for the speed */
	MODEL_XHCI_V_CTX_ENTRIES,	/* Context Entries < highest added DCI */
	MODEL_XHCI_V_DB_DISABLED,	/* doorbell for a disabled slot / endpoint */
	MODEL_XHCI_V_DB_HALTED,	/* doorbell on a Halted endpoint */
	MODEL_XHCI_V_DB_TARGET,	/* doorbell target / stream ID invalid, or
				   rung while the HC is halted */
	MODEL_XHCI_V_PORT_RESET,	/* PR / WPR written 1 during a reset */
	MODEL_XHCI_V_PORT_STATE,	/* Address Device (BSR 0) to a connected
				   device whose port is not enabled */
	MODEL_XHCI_V_CTRL_SEQ,	/* control stages out of order / wrong
				   direction / TRT mismatch */
	MODEL_XHCI_V_SET_ADDRESS,	/* SET_ADDRESS sent on a transfer ring */
	MODEL_XHCI_V_TOGGLE,	/* data toggle / sequence number mismatch
				   seen by the device */
	MODEL_XHCI_V_DEV_STATE,	/* non-zero endpoint used before
				   SET_CONFIGURATION */
	MODEL_XHCI_V_BOT,		/* BOT: invalid CBW, bulk OUT when the
				   device wants IN, bulk IN while it waits
				   for OUT data */
	MODEL_XHCI_V_DMA,		/* DMA outside every arena (host error) */
	MODEL_XHCI_V_N
};
unsigned long model_xhci_violations(void);		/* total */
unsigned long model_xhci_violation(int kind);
const char *model_xhci_violation_name(int kind);

/* counters */
unsigned long model_xhci_commands(void);	/* command TRBs executed */
unsigned long model_xhci_events(void);	/* events posted */

#endif /* MODEL_XHCI_H */
