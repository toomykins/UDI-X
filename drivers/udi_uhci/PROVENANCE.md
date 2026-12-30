# udi_uhci: provenance

`drivers/udi_uhci` is a UDI 1.01 port of OpenBSD's uhci(4) driver. It is
ported code, not clean-room code. The user allowed a direct port of
OpenBSD `sys/dev/usb` with attribution kept (USB_DESIGN.md §2,
2026-12-13).

## Source

- Upstream: OpenBSD `src`, `sys/dev/usb`, master at the newest
  `sys/dev/usb` commit **a4690fe69398** (2026-12-12).
- Files used, with their RCS ids as fetched:
  - `uhci.c`: `$OpenBSD: uhci.c,v 1.156 2022/04/12 19:41:11 naddy Exp $`
    (NetBSD 1.172, FreeBSD 1.33)
  - `uhcireg.h`: `$OpenBSD: uhcireg.h,v 1.16 2016/12/27 14:41:45 kettenis Exp $`
  - `uhcivar.h`: read for the schedule design (virtual frame list); no
    code was taken from it.
  - `usb.h`: only for the reset delay constants it documents
    (`USB_PORT_ROOT_RESET_DELAY` and friends).
- Hardware reference: the Intel UHCI Design Guide rev 1.1 and USB 2.0
  ch. 7/8/9/11. No Linux or QEMU source was read. The host-side test
  model was not read either; only its
  interface header was.

## What was ported, and where it went

| OpenBSD | udi_uhci | Notes |
|---|---|---|
| `uhcireg.h` (all register, PORTSC, TD and QH definitions) | `uhci_hw.h` | Made C90 and endian-neutral: the `struct uhci_td` / `uhci_qh` layouts became byte offsets that are accessed through LE helpers. `UHCI_TD_GET_ACTLEN` uses the full 11-bit field (`0x7ff`) instead of `0x3ff`. Additions marked "(ours)" in the file. |
| `uhci_init` (skeleton: dummy TD for the PIIX bug, last/bulk/control/interrupt QHs, frame list) | `sched_init` | The 128-entry virtual frame list with one interrupt QH per slot was reduced to **one** interrupt QH that every frame-list entry points at. |
| `uhci_init`, `uhci_globalreset`, `uhci_reset`, `uhci_run` (register sequence) | `init_step` | Same order: interrupts off, GRESET, HCRESET (wait until it clears), FRBASEADD, FRNUM=0, SOF, USBINTR, RS\|CF\|MAXP, then check HCH. The waits are UDI timers. |
| `uhci_intr1` (status read, W1C ack, HSE/HCPE handling) | `isr_list` (PIO preprocessing) and `uhci_intr_event_ind` | The `0xffff` (device gone) check is kept. |
| `uhci_softintr`, `uhci_check_intr` | `scan_all`, `chunk_stopped` | Any error bit ends a chunk. OpenBSD only checks `STALLED` there. |
| `uhci_idone` | `chunk_eval` | Actual length, status, next toggle. See the deviations below. |
| `uhci_alloc_std_chain`, `uhci_device_request`, `uhci_device_{bulk,intr}_start` | `chunk_start` | TD build: errcnt 3, LS, SPD, VF, DATA0 SETUP, DATA1 data/status, IOC on the last TD. |
| `uhci_abort_xfer` (step 1: clear ACTIVE\|IOC; step 2: wait for the HC) | `chunk_kill` | The 2 ms sleep is replaced by endpoint quiescence plus memory quarantine; see "Reuse safety" in uhci.c. |
| `uhci_add_*` / `uhci_remove_*` (QH list insertion and removal) | `qh_link`, `qh_unlink` | `delay(UHCI_QH_REMOVE_DELAY)` is replaced by quarantine. |
| `uhci_portreset` | `port_step` (RESET) | The same dance: PR, wait, clear PR, set PE, then a loop that clears POEDC/CSC and re-sets PE until the port is enabled. Waits: PR 60 ms (OpenBSD 100 ms), first check after 50 ms, then 10 ms. |
| `uhci_root_ctrl_start` (GET_PORT_STATUS mapping, CLEAR_FEATURE C_PORT_*, PORT_ENABLE) | `ps_map`, `port_step` | The bits map onto `UDI_USBHC_PS_*`. |
| `uhci_poll_hub` | `poll_step`, `port_events` | Change bits are read every 100 ms and sent as `UDI_USBHC_EV_PORT_CHANGE`. |
| `uhci_device_clear_toggle` | `UDI_USBHC_EP_CLEAR_TOGGLE` | |

## What is new (not from OpenBSD)

- All the UDI glue:
  - the bind chain to the PCI bridge (patterned on
    `drivers/udi_atl1e/atl1e.c`, this project's own driver);
  - the `udi_usbhc` provider ops;
  - child enumeration;
  - devmgmt.
- The register-script PIO interpreter (`vm_list`) and its engine. Both
  come from `drivers/udi_atl1e`, extended with 16-bit read, poll and
  read-modify-write ops.
- The data path:
  - transfers are moved in chunks of up to 4 KiB / 64 TDs;
  - data goes through bounce buffers (pages of 512-byte blocks), copied
    in with `udi_buf_read` and out with `udi_buf_write`;
  - descriptor slots and bounce blocks come from a bitmap allocator;
  - the three-generation quarantine replaces OpenBSD's delays.
- A control transfer with a short IN data stage runs its status stage.
  (OpenBSD lets a short SPD completion end the transfer without one.)
- Legacy support: LEGSUP 0x8F00 at attach, USBPIRQDEN after start. Bus
  master and I/O enable are set in the PCI command register.

## Deviations from OpenBSD behaviour (deliberate)

1. **SETUP CRC/timeout.** `uhci_idone` clears CRCTO when a SETUP TD
   shows STALLED or NAK, so OpenBSD reports a STALL. Here CRCTO is kept.
   A device must ACK every SETUP, and STALLED is also set when the error
   counter runs out. So a SETUP nobody answers maps to
   `UDI_USB_TIMEOUT`, not `UDI_USB_STALL`.
2. **No bandwidth-reclamation loop.** `uhci_add_loop` is not ported.
   `LAST.hlink` stays T. VF depth-first TDs give one endpoint the rest of
   the frame anyway.
3. **No per-interval interrupt scheduling.** Interrupt QHs are polled
   every frame, whatever bInterval says. Polling more often is allowed.
4. **No isochronous transfers.** `EP_OPEN` of an isoc endpoint answers
   `UDI_STAT_NOT_SUPPORTED`.
5. **Babble guard.** The actual length is capped at the chunk length.

## Licence (from the upstream files, kept in uhci.c and uhci_hw.h)

```
Copyright (c) 1998 The NetBSD Foundation, Inc.
All rights reserved.

This code is derived from software contributed to The NetBSD Foundation
by Lennart Augustsson (lennart@augustsson.net) at
Carlstedt Research & Technology.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
1. Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

The UDI port's own additions are under the same 2-clause terms:
Copyright (c) 2026 the UDI-X port authors.
