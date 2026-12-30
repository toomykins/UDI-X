# Inherited Paz00 LCD scanout

The UDI module consumes a single fixed RGB565 window. The register
indices and selector bits follow the local AC100 Linux tree under
drivers/gpu/drm/tegra/dc.h and dc.c. Layout expectations follow the
Paz00 U-Boot tree under drivers/video/tegra/dc.c, including the source
width in bytes. The high RAM restriction matches the early boot probe.

The Samsung LTN101NT05 nominal timing and physical dimensions follow
Linux drivers/gpu/drm/panel/panel-simple.c. The provider reports this
panel mode without claiming to have measured the active pixel clock.

The platform owner must reserve the entire scanout, supply its CPU mapping
and matching DC bus address, and hold DC0 exclusively with DISP1 and
HOST1X running. Use a strict little-endian PIO mapping of DC0 register
set zero at 0x54200000, length 0x40000. Run paz_capture at entry zero
with PAZ_SCRATCH bytes. Consume the snapshot only on successful completion.
The program temporarily selects active window A and restores both selectors.
The owner must invalidate the snapshot before changes to display state,
clocks or buffer ownership.

paz_flush checks the snapshot and every rectangle before copying packed
little-endian pixels. Out-of-bounds batches fail in full. The private UDI display
provider in display.c accepts only this inherited mode. It frees incoming
buffers and acknowledges a successful flush after the owner's synchronous
cache sync callback returns success. The tegra-dc module instead advertises
a client mapping. Grant register set one of exactly 0x12c000 bytes at
the active scanout base. The host must map it coherently or
uncached. Mapped flush does not clean a noncoherent CPU cache.
Hardware modesetting, page flip, backlight and hotplug are unsupported.

Start with a zeroed paz_display in one serialized region. Set fb, sync
and attached. Pass a dedicated work CB with PAZ_SCRATCH bytes to
paz_attach. Wait for the attached callback before offering one child
using paz_display_ops and the same context. Call paz_invalidate before
revoking ownership. Keep resources live until pending capture completes
and the child has unbound. Reattach to take a fresh snapshot.

Run `sh drivers/udi_tegra_dc/test.sh` from the repository root. The tests
use synthetic register state, UDI buffer reads and guarded RAM. Earlier
model tests covered platform binding, the display channel and refusal of
invalid mappings. A physical AC100 displayed a desktop using inherited
LCD scanout. The test started with a panel already running.
