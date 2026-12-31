# udi_bcm2835_fb provenance and status

Original code for this port (BSD 3-clause, "Copyright (c) 2026 the
UDI-X port authors."). No code was copied from Linux, any BSD, the
Raspberry Pi firmware repository, QEMU or any other driver.

## Sources

The driver was written from public documentation only:

- **Broadcom, "BCM2835 ARM Peripherals" (2012).**
  - 1.2: the VideoCore bus address map. The top two bits of a bus
    address select a cache alias of SDRAM (0x0, 0x4, 0x8, 0xC), and the
    ARM sees SDRAM at physical 0. So the driver computes ARM physical =
    bus & 0x3FFFFFFF.
  - 7.5: ARM basic interrupt 1 is "ARM Mailbox".
- **The raspberrypi/firmware GitHub wiki.**
  - "Mailboxes": the register offsets for mailbox 0 (read, status,
    config) and mailbox 1 (write, status), the FULL and EMPTY bits, and
    the config bit for the data-available interrupt. A message holds a
    28-bit value and a 4-bit channel.
  - "Accessing mailboxes": wait while FULL, then write; read until the
    message for your channel arrives.
  - "Mailbox property interface":
    - the buffer layout and the response codes;
    - the tag layout and the response bit of each tag;
    - the tag ids used (firmware revision, board model, revision, MAC,
      serial, ARM memory, VC memory, get EDID block, and the framebuffer
      tags allocate, release, blank, physical, virtual, depth, pixel
      order, pitch, virtual offset);
    - the power state tag, whose device id 3 is the USB HCD (cited only
      for the open decision below).
- **Project code (same authors).**
  - `meta/display` (udi_x_display 0x100), including
    `udi_x_display_edid.h` for the DMT timings and EDID parsing.
  - `drivers/udi_bochs_display`: the shape of
    the provider (request queue, ack rules, flush with data). It was read,
    not checked out.
  - `drivers/udi_uart16550`: how a driver binds a platform node.

**QEMU source.** QEMU 8.2.2's `hw/display/bcm2835_fb.c` and
`hw/misc/bcm2835_property.c` were read only after tests failed, to
diagnose them and to list what QEMU does not emulate. They were not used
to write the driver. Two driver changes came out of that reading:

- **Pixel order differs by depth.**
  - In QEMU, "RGB" (order 1) at 32 bpp means red in byte 0. At 16 bpp it
    means red in bits 15:11.
  - So XRGB8888 needs order 0 and RGB565 needs order 1 (`BF_ORDER_32`,
    `BF_ORDER_16`).
  - The first run showed red and blue swapped at 32 bpp.
- **The virtual width is now always larger than the width.**
  - QEMU applies the virtual offset only when the virtual size is larger
    than the physical size in both directions. Its source comment says
    "experimentally, the hardware seems to do this".
  - So the pitch the driver chooses is at least one pixel wider than the
    mode, rounded to 64 bytes: 640x480x32 gives pitch 2624.
  - Offsets other than 0,0 are refused when `vw <= w`.
  - The first page-flip test showed page 1 although the firmware reported
    offset 0,480.

## What the driver does

`bcmfb.c` holds the display logic. `bcm_mbox.h` is the reusable firmware
channel: a property message builder and a non-blocking request engine.

**Bind.**

1. Read the platform attributes. `plat_nreg` must be at least 1, and
   register set 0 must be at least 0x40 bytes. Register set 1 (the
   VideoCore window) is optional: without it there is no framebuffer.
2. Make one property call with the interrupt still off, so a dead mailbox
   fails the bind cleanly. It asks for: firmware revision, board model and
   revision, MAC, serial, ARM and VC memory, and the display size (tag
   0x00040003).
3. Log three catalog messages (udi_log_write, message numbers 200-213 in
   udiprops.txt).
4. Attach the interrupt and enable it in mailbox 0's CONFIG register.
   - The preprocessing list pops mailbox 0 until it is empty, which drops
     the level-triggered line.
   - If the attach fails, the polling tick does the work and a message
     says so.
5. Get EDID block 0. If the firmware has one, the modes come from it.
6. Allocate the framebuffer **pool**: 2·max_h lines of the driver's own
   pitch for max_w at 32 bpp, or one page if the firmware cannot give two.
   - The pool's bus address is converted to an offset in register set 1:
     bus → ARM physical → minus the window base.
   - The window base is `plat_reg1_base` if the platform gives it, else
     the VC memory base the firmware reported.
   - If the pool is outside the window, it is logged, released (tag
     0x00048001) and the display is refused: `bind_ack` returns
     `UDI_STAT_RESOURCE_UNAVAIL`.
7. Map a PIO handle on register set 1 over the pool, for flush with data.

**bind_ack.**

- Fields: `fb_regset` 1, `fb_offset` and `fb_size` = the pool,
  `CAP_FB_MAPPABLE | CAP_FLUSH_DATA | CAP_FLIP`, formats XRGB8888 and
  RGB565, `FB_WC`.
- Identity: 14e4:2835 (Broadcom's PCI vendor id and the SoC number; it
  is only an identity).
- The pool stays allocated after `unbind_ack` and after driver unbind, so
  a console may still show it.

**Modes.** The list is the EDID's modes, or else the display's own size
(preferred and native) plus 640x480, 800x600, 1024x768, 1280x720 and
1920x1080, all clipped to the reported size. The firmware's scaler owns
the timing, so any w x h up to the maximum is accepted.

**Modeset.**

- The request is validated completely first, so a refusal sends no
  property call.
- One call then sets: physical size, virtual size (pitch/Bpp × the pool's
  lines), depth, pixel order, virtual offset (the client's `fb_offset`
  inside the pool as x, y), allocate, pitch, unblank.
- Every answer is checked.
  - The allocate answer must be the pool's address again. If not, the
    driver logs "the firmware moved the framebuffer" and returns
    `UDI_STAT_HW_PROBLEM`.
  - If the firmware padded the pitch, a second call sets the offset
    again.

**Flip.** The set-virtual-offset tag (0x00048009), checked against its
answer. There is no vblank, so there is no `CAP_VBLANK` and `frame` is 0.

**DPMS and modeset OFF.** The blank tag (0x00040002). The pool and the
mode are kept.

**Flush.**

- A damage hint is acked at once.
- Pixel data goes through one PIO trans per rectangle on the register
  set 1 handle: `REP_OUT_IND` from the buffer, 4- or 2-byte units, one
  row at a time with the pitch added.

**Engine (`bcm_mbox.h`).**

- One call at a time, using DMA memory: one 1 KiB element, 16-byte
  aligned, 32-bit (`udi_dma_mem_alloc`). The buffer is written bytewise in
  little-endian, and `udi_dma_sync` runs OUT before posting and IN before
  reading.
- It posts `bus | 8` after checking FULL. If mailbox 1 is full it never
  blocks: the next tick retries.
- Completion is decided by the buffer's code word (bit 31), not by the
  mailbox message. A completion can be noticed by:
  - an interrupt event, or
  - a 5 ms polling tick that drains mailbox 0 (a lost or overrun
    interrupt therefore only costs one tick).
- A call times out after 2 s. The engine is then dead, because the
  firmware could still write that buffer later.
- At unbind, the driver prints debug statistics: calls, completions by
  interrupt and by tick, mailbox-full retries, and messages popped.

**Region data** is under 4000 bytes (a compile-time check). Big things
live in separately allocated memory: the PIO trans memory and the DMA
buffer.

## Public test

`make check-qtest GROUP=bcm2835-fb` runs this driver against the models of QEMU 8.2.2
on `raspi0` and `raspi2b`, and against a firmware that the test plays itself.
Its [README](../../tests/qtest/bcm2835-fb/README.md) lists the checks and what they
leave out. It and a review found these defects, now corrected:

- The pool had lines of max_w pixels, but the driver's own pitch is longer. So
  the second page of the largest 32-bit mode did not fit and its flip was refused.
- Unbind left the interrupt channel and the bus bind control block allocated.
- A modeset accepted as much memory as the firmware's answer named, which could
  be more than the pool that the client maps.
- The line length and the number of lines in the firmware's answers were not bounded by
  the pool. A long line overflowed the check, and a flip could go behind the pool, where
  a flush would then write.

## Earlier tests (QEMU 8.2.2, raspi1ap)

These ran in a harness outside this tree, before the corrections above.

The external framebuffer tests used both plain and sanitized builds
with the following settings.

- 512 MiB of shared RAM with DT coherence disabled;
- the DTB built from `dts/bcm2835-rpi1.dts`;
- the display set to 1024x768 (`-global bcm2835-fb.xres=1024
  -global bcm2835-fb.yres=768`).

The client is the real display mapper. There
are three oracles:

- QEMU's screendump, for what the display shows. The harness writes each
  KiB of the visible buffer back through qtest first, because QEMU redraws
  only pages its dirty log saw, and writes through the shared RAM file
  bypass that log.
- The test's own property calls, written into guest RAM and posted on the
  mailbox between the driver's requests, for the firmware state.
- The harness's IRQ statistics.

Results (2026-12-15):

```
irq: [bcmfb] PASS: all 23 checks
poll: [bcmfb] PASS: all 22 checks
refuse: [bcmfb] PASS: all 7 checks
san-irq: [bcmfb] PASS: all 23 checks
```

The irq run covers:

- **Bind and firmware facts.**
  - The DT node has 2 register sets.
  - The firmware facts are logged: firmware 346337, board revision
    0x900021, MAC 52:54:00:12:34:56.
  - The memory split is ARM 0+0x1c000000 and VC 0x1c000000+0x4000000,
    which equals the DT window.
  - `bind_ack` gives caps 0x15, max 1024x768, regset 1 +0x100000, size
    0x600000, and the framebuffer is mapped.
  - The connector has 3 modes; 1280x720 and 1920x1080 are clipped.
- **Modeset and display.**
  - 640x480 XRGB8888 gives pitch 2624, and the firmware state matches.
    The client's pattern drawn in the mapped framebuffer is exactly the
    screendump (0 pixels differ).
  - 800x600 RGB565 gives pitch 1664, and it is also pixel-exact.
- **Flush and flip.**
  - Flush with pixel data (2 rects) lands pixel-exact. A damage hint is
    acked. Flushes past the screen or with short data are refused.
  - A page flip to page 2 makes the screendump show page 2 (0 differ);
    flipping back works too.
- **DPMS and controls.** DPMS off and on: the picture is back afterwards.
  QEMU does not blank. Backlight and vblank requests are refused.
- **Refusals.** Eight bad requests are refused: format, buffer past the
  pool, pitch too small, mode too large, unaligned offset, flip past the
  pool, unaligned flip, wrapping flip. After them the firmware state is
  unchanged, the screen is unchanged, and **0 qtest commands** were sent,
  so the mailbox was not touched.
- **Rounds and teardown.**
  - 50 rounds of modeset 640x480-32 / 800x600-16 + flip + DPMS: the heap
    stays at 70944 → 70944, and DMA pages stay at 1 → 1.
  - Interrupts: 214 raised and 214 claimed. The driver's statistics:
    208 of 209 calls completed on the interrupt, and 1 (the bind-time
    call) on the tick.
  - Driver unbind completes and the heap drops (70944 → 50912).
  - The property buffer's DMA memory is free: a whole page fits in the
    env's pool without growing it. The env keeps DMA pages at their
    high-water mark by design, so a page count cannot show this.
- **poll**: the env polls the preprocessing list
  instead of delivering the IRQ. It runs the same checks minus the IRQ
  statistics.
- **refuse:** a DTB whose window (0x1e000000+32 MiB) does not hold QEMU's
  framebuffer at 0x1c100000.
  - The driver binds, logs "framebuffer refused: ... not inside the
    VideoCore window", releases the buffer and refuses the display's
    bind.
  - Host startup then returns -1, because a child failed.
  - Unbind is clean.

Other checks:

- **Builds.** `-std=c90 -pedantic -Wall -Wextra -ffreestanding` gives 0
  diagnostics for x86_64, i686 (`-m32 -march=i686`) and ARM
  (`arm-none-eabi-gcc -march=armv6`). The profile build has 0 warnings.
- **Regression.** `run-dt-tests.sh` (dt-uart on riscv64 virt and
  orangepi-pc, irq and poll, plus the FDT fuzzer) still passes after the
  harness change.

**Harness change.** The qtest harness gained two additive weak hooks:

- A yield hook runs outside any region, so a test
  can deliver IRQs during the display mapper's blocking calls.
- A log hook lets a test read the driver's catalog messages.

## What QEMU does not emulate

The public test covers the points marked (fake) with its own firmware, which
shows that the driver follows the documentation, not that real firmware does.

- **Blank** (0x00040002): QEMU answers with the request's value and
  changes nothing on screen.
- **Allocate.**
  - QEMU ignores the alignment and always answers with its fixed address
    (vcram + 1 MiB), without any cache-alias bits.
  - The firmware never moves the buffer and never lacks memory: the "moved
    framebuffer" path and the one-page pool fallback (fake).
  - Release does nothing.
- **EDID block** (0x00030020): unhandled. The response length is 0: the
  EDID mode path (HDMI) (fake).
- **Board model and serial** return 0. Power state "succeeds" for any
  device.
- **Firmware timing.** QEMU answers within one mailbox write. Mailbox 1
  is never FULL and no call times out. The public test injects FULL into the
  status register, and has its own firmware fall silent (fake).
- **A call that times out after it was posted.** Unbind then frees the property
  buffer although the firmware could still write to it. UDI has no way to keep
  it, and the mailbox none to take a message back.
- **Scanout timing.** There is no vblank. A virtual-offset flip shows on
  QEMU's next redraw.
- **Cache coherency.** QEMU has none: neither for the ARM caches on the
  property buffer nor for the VideoCore L2 alias.

## Check on a real Pi 1

1. **Framebuffer address vs `gpu_mem`.**
   - The firmware's real allocate answer, with its alias bits, must fall
     inside the VC window. With gpu_mem=64 on a 512 MiB board the window
     is 0x1c000000+64 MiB, and its size must match what the host kernel
     puts in reg[1].
   - Is the pool (2 × 1920x1080x4 ≈ 16.6 MB for a 1080p display) too big
     for small gpu_mem values? The one-page fallback is untested.
2. **The address stays put.** Does the firmware keep the pool's address
   across modesets that keep the allocation smaller than the pool (our
   assumption)? If it moves it, modesets fail with the "moved" message.
3. **Pixel order per depth.** Check that order 0 at 32 bpp gives
   0x00RRGGBB words and order 1 at 16 bpp gives R in bits 15:11 (QEMU's
   reading). If not, rebuild with `-DBF_ORDER_32=1` / `-DBF_ORDER_16=0`.
4. **Virtual offsets need a wider virtual screen.** Do offsets (flips)
   apply only when the virtual size is larger in both directions, as
   QEMU's source says of the hardware? Does the extra column cost
   anything visible?
5. **Cache coherency of the framebuffer.**
   - The client's mapping must be uncached or write-combined (`FB_WC`).
   - If the firmware returns an L2-cached alias (0x4xxxxxxx), do the
     VideoCore's reads see ARM writes without a flush? Look for stale
     lines or tearing.
6. **Property buffer coherency.** The buffer is DMA memory, synced OUT
   and IN by the env. The bus address the env reports for it must be in
   the alias the firmware expects on the Pi 1 (0x40000000 + phys, from
   dma-ranges).
7. **HDMI vs composite.**
   - Does the EDID tag return a valid block on HDMI?
   - Does composite (no EDID) report a sensible physical size, for
     example 656x416 or 720x480?
   - Is the connector type right? It is HDMI when an EDID was read,
     else unknown.
8. **What tag 0x00040003 really reports at boot,** before any set: the
   display's native size, or a config.txt framebuffer size?
9. **Blank.** Does it really blank HDMI and composite, and does DPMS on
   restore the picture?
10. **Mailbox interrupt.**
    - ARM basic IRQ 1 and MAIL0 CONFIG bit 0: does the firmware or
      bootloader leave other bits set in CONFIG0?
    - Do stale messages sit in mailbox 0 at bind? The first check drains
      them.
11. **Real latency.** A modeset may take tens of ms (the timeout is
    2 s), and the EDID read on HDMI may be slow.
12. **Board facts.** Model, revision (e.g. 0x0010 or 0x900021 style),
    serial, and MAC (the B+ has one; on the A+ the tag may be refused).

## Open decisions

1. **Mailbox driver and firmware metalanguage.** Should the mailbox become
   its own driver offering a `udi_x_*` firmware metalanguage to fb, power
   and clock users?
   - The Pi's USB power domain is switched on through the same mailbox
     (set power state, device id 3, USB HCD). The DWC2 USB driver needs
     that before it can bind. Clocks (EMMC, UART) and board identity also
     come from the firmware.
   - Today `udi_bcm2835_fb` owns the mailbox node, so no other driver can
     talk to the firmware.
   - Proposal: a `udi_bcm2835_fw` driver binds `brcm,bcm2835-mbox` and
     offers a draft `udi_x_rpifw` 0.9 metalanguage. Its control block
     would carry a fixed-size tag list (a bounded byte array, no
     pointers, so it can be marshalled) and the answer.
   - `bcm_mbox.h` is already that driver's engine. The framebuffer
     driver would become its child and keep only the display logic.
   - The alternative is the tier-2 resource request of `udi_x_platform`.
     The platform parent would front the
     firmware for power domains and clocks, and the framebuffer would
     stay a mailbox owner of its own. That splits the mailbox between two
     owners unless the platform bus is the only one.
   - The decision affects whether the framebuffer keeps register set 0.
2. **Register set 1 (the VideoCore window)** is a local DT addition
   (the test fixture’s `bcm2835-rpi1.dts`). The host kernel has to
   fill it from the firmware's memory split. Alternatives:
   - a separate `simple-framebuffer`-like node;
   - letting the firmware channel tell the OS where VC memory is.
3. **Pool policy.** The pool is allocated once at bind (2 pages at the
   maximum size) and named at `bind_ack`, which keeps the "range valid
   until unbind_ack" obligation even though the firmware chooses the
   address. The cost is memory, and modesets fail if the firmware moves
   the buffer. The alternative would need udi_x_display to let
   `modeset_ack` return the scanout's offset (a metalanguage change,
   which is not made here).
4. **The display size.** It is read from tag 0x00040003 at bind. After a
   modeset the firmware reports the last mode, so a driver re-bind
   without a reboot would see a smaller maximum. Should the size come from
   "test physical size" probing, the EDID, or the OS?
5. **Identity 14e4:2835 in `bind_ack`.** It is not a PCI device. Should
   udi_x_display get a platform-style identity field?
6. **Finding outside this task.** The platform bridge
   (mapper/common/bridge with `BRIDGE_MAPPER_PLATFORM`) accepts
   `udi_intr_attach_req(interrupt_idx 0)` on a node with `plat_nirq` 0,
   and the env then polls the ISR. It should probably refuse an index
   ≥ plat_nirq. Seen with a DTB without the mailbox's `interrupts`.
