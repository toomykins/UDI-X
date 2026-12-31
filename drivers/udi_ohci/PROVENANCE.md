# udi_ohci: provenance

`drivers/udi_ohci` is a UDI 1.01 driver for OpenHCI 1.0a USB host
controllers, written for this project.  Its register and descriptor
definitions are ported from OpenBSD; its controller bring-up and
root-port sequences follow OpenBSD's ohci(4) closely enough that the
whole driver keeps OpenBSD's (NetBSD Foundation) licence; the UDI
structure is this tree's own `drivers/udi_uhci`.

## Source

- Upstream: OpenBSD `src`, `sys/dev/usb`, master as fetched on
  2026-12-15 from github.com/openbsd/src (raw.githubusercontent.com).
- Files used, with their RCS ids as fetched:
  - `ohcireg.h`: `$OpenBSD: ohcireg.h,v 1.14 2013/04/15 09:23:01 mglocker Exp $`
    (NetBSD 1.19, FreeBSD 1.8)
  - `ohci.c`: `$OpenBSD: ohci.c,v 1.166 2026/11/26 18:28:26 chris Exp $`
    (read for `ohci_init`, `ohci_handover`, `ohci_softintr`,
    `ohci_abort_xfer`, `ohci_root_ctrl_start`; see the table)
  - `ohcivar.h`: read only.
- Hardware reference: OpenHCI Open Host Controller Interface
  Specification for USB, release 1.0a (Compaq/Microsoft/National, 1999),
  and USB 2.0 ch. 7/8/9/11.
- No Linux code and no QEMU source were read for the driver.  The test
  oracles are QEMU 8.2.2's `sysbus-ohci` and `pci-ohci` (x86).  The
  board tests were written with QEMU's model at hand.

## What was ported, and where it went

| OpenBSD | udi_ohci | Notes |
|---|---|---|
| `ohcireg.h` (registers, HCCA, ED, TD, condition codes) | `ohci_hw.h` | C90, endian-neutral: struct layouts became byte offsets accessed through LE helpers.  Isochronous TD definitions dropped.  Root-hub port bits (`OHCI_PS_*`, OpenBSD uses usb.h's `UPS_*`), the HCCA field offsets and `OHCI_MAP_LEN` / `OHCI_MAX_PORTS` added from the spec, marked "(ours)". |
| `ohci_init` (dummy control/bulk EDs with sKip, interrupt tree, HCCA table; save FmInterval/RhDescriptorA/B; USB reset; HCR; HCCA and list heads; CONTROL = PLE CLE BLE 1:4 OPERATIONAL; FmInterval with FIT and FSMPS; PeriodicStart 90 %; the NOCP fiddle; SetGlobalPower; POTPGT wait) | `sched_init`, `init_step` | Same order.  The 63-ED interrupt tree is reduced to one interrupt ED that all 32 HCCA entries point at (interrupt endpoints polled every frame).  Isochronous list not enabled.  Delays are UDI timers in the register script.  The enabled interrupts are WDH and UE only (RHSC is not enabled; ports are polled). |
| `ohci_handover` | `init_step` case 2 | OCR + 100 ms; then reset regardless (OpenBSD: "SMM does not respond, will reset"). |
| `ohci_softintr` (condition code to status; halted ED: HeadP to the next TD) | `chunk_eval`, `cc_result` | Completions are found by reading the EDs/TDs of the chunks in flight, not through the done queue.  Data underrun is a short transfer, not an error (as OpenBSD). |
| (ours) clean chunks reused two HCCA frames after they were seen done (NextTD write-back ordering) | `chunk_fq`, `fq_age` | Not in OpenBSD (which frees retired TDs from the done queue). |
| `ohci_abort_xfer` (sKip, wait, unlink the TDs, sKip off) | `chunk_kill`, `scan_all` | The 20 ms sleep became a three-tick quiet period plus memory quarantine; HeadP goes back to the endpoint's dummy TD. |
| `ohci_root_ctrl_start` (port status/change, SET_FEATURE PORT_RESET loop, PORT_POWER, CLEAR_FEATURE C_*) | `ps_map`, `port_step` | The bits map onto `UDI_USBHC_PS_*`.  The reset is three back-to-back SetPortReset (10 ms each by the controller) for the 50 ms a root port wants. |
| `ohci_open` / `ohci_close_pipe` / `ohci_add_ed` / `ohci_rem_ed` | `ep_open`, `ed_link`, `ed_unlink` | One ED and one dummy TD (its TailP) per endpoint, linked after its list's skeleton ED. |

## What is new (not from OpenBSD)

- All the UDI glue: the bind chain to the bridge (PCI or platform bus:
  register set 0, interrupt 0, no configuration space access at all),
  the `udi_usbhc` provider ops, child enumeration, devmgmt/unbind.
- The register-script PIO interpreter (from `drivers/udi_atl1e`, as in
  `udi_uhci` / `udi_ehci`), a separate one-register PIO list for the
  ControlListFilled / BulkListFilled kick.
- The data path: one chunk per endpoint on the hardware, at most
  [SETUP] [one data TD of up to 4 KiB] [status]; bounce buffers in
  512-byte blocks; slot/block bitmaps; three-generation quarantine (as
  `udi_uhci`).  Data toggles kept in the ED's toggleCarry (data TDs take
  the carry) and copied to the endpoint after every chunk.  Buffer
  rounding on every data TD.
- Cache coherence: `udi_dma_sync` around every descriptor and bounce
  access (see "Cache coherence" in ohci.c): per-transfer start syncs on
  the client's cb, a "sweep" cb that syncs every descriptor page before
  a scan.

## Tested on boards

QEMU 8.2.2, `sysbus-ohci` without a guest CPU:

- `make check-qtest GROUP=ohci-platform`: orangepi-pc (H3), spitz (PXA270) and
  r2d (SM501, whose OHCI reaches only its own memory).
- `make check-qtest GROUP=ehci-platform`, as the full-speed companion of an
  EHCI: cubieboard (A10), npcm750-evb and sam460ex (460EX, `ohci-le`, whose
  0x60 bytes of registers leave three ports).

Not tested: big-endian CPUs (sam460ex and r2d run with the driver on a
little-endian host), low speed (QEMU 8.2.2 has no such device), isochronous
transfers.  The PXA27x and SM501 need registers of their own set up first.
The driver does not do that, so the tests offer these two as `generic-ohci`.

## Licence (from the upstream files, kept in ohci.c and ohci_hw.h)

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

The UDI driver's own additions are under the same 2-clause terms:
Copyright (c) 2026 the UDI-X port authors.
