# Tegra20 USB host profile

Build with EHCI_TEGRA20 and tegra.txt via the tegra-ehci profile.
Supply one nvidia,tegra20-ehci platform device per instance, exactly
0x4000 bytes and one level-high interrupt. The platform must check
routing and ownership before granting access.

| Base | PHY | Clock/reset | SPI | INTID |
|---|---|---|---|---|
| 0xc5004000 | ULPI, PV0 active-low PHY reset | CAR 58 | 21 | 53 |
| 0xc5008000 | UTMI | CAR 59 | 97 | 129 |

USB1 belongs to peripheral mode and is refused. Supply a powered,
quiescent host with PHY, VBUS, board clocks and reset sequencing already
complete. Keep those stable. Supply coherent or uncached 32-bit DMA and
drain active schedules before reclaiming memory.
No live takeover, physical PHY
setup, suspend or resume validation yet.

The core maps the capability block at +0x100, expects CAPLENGTH 0x40
and one port with no companions. Each reset selects host mode at +0x1a8
and sets the TX threshold to 10 at +0x164. No CONFIGFLAG or segment
register access. Use a high-speed root device. Full and low speed
devices need a high-speed hub with a transaction translator.

Register and board references are the local AC100 tree's Linux
tegra20.dtsi, tegra20-paz00.dts and Tegra EHCI implementation, and
U-Boot's drivers/usb/host/ehci-tegra.c. The portable implementation
extends this repository's EHCI engine.

The external host model exercises synthetic camera and single-TT hub tests in the complete
profile. The model routes its second port through the sole Tegra port.
The external QEMU fixture translates
registers over QEMU's H3 EHCI for scratch disk tests. Neither exercises
a physical PHY or the specific Paz00 USB devices. The shipping profile
keeps USB mass storage read-only.

## Enumeration only

For initial host discovery, combine the Tegra host with the USB bus
driver built with `USBD_HUBS_ONLY`. The external enumeration fixture
used a 16 MiB environment heap and reserved DMA separately.
The host fixture peaked at 26 DMA pages including scatter/gather storage.
This is a measurement for the modeled topology only.

The `USBD_HUBS_ONLY` build of udi_usbd resets ports, assigns USB addresses
and reads device and configuration descriptors. It allows configuration
only for device-class hubs with one hub interface, checking all its
alternate settings. It performs hub class requests and watches the hub
interrupt pipe. Non-hub devices remain in the Address state. They receive
no SET_CONFIGURATION, interface opens, vendor requests or data transfers.
No leaf children are published. USB port power and reset are real state
changes. The platform must establish the radio's power and reset state.
This profile cannot guarantee silence from an independently running radio.

Use the ordinary platform start and continuous poll/IRQ dispatch paths.
Read the host log for the path, negotiated speed, VID/PID, bcdDevice, address,
interface number, alternate setting and class tuple. Endpoint lines give
the address and attributes in hex, then raw wMaxPacketSize and bInterval
in decimal, in descriptor order. Save the original order of bulk OUT
endpoints for comparison with the RT3070 station model. A descriptor log
does not prove chipset revision, EEPROM contents or firmware state.

Polling and IRQ fixtures reject unexpected
leaf requests, check the Address state, unplug and replug the WLAN leaf
with a conflicting hub class claim and remove the parent hub.

## USB function tests

The host models use the September AC100 probe's VID/PID and interface
positions and synthetic descriptors. They exercise these combinations
with IRQ delivery and polling.

* 0db0:a871 full-speed Bluetooth on hub port 2. HCI Read Buffer Size
  grants ACL credits, a 129-byte ACL packet crosses three USB packets
  each way, and unplug is visible at btmap. No SCO or over-air link.
* 0bdb:190a on hub port 1 alongside 0bda:58f2 on port 2. The ECM union
  pairs control 6 and data 7 in an eleven-interface configuration.
  ACM and WDM functions use synthetic message echoes. Ethernet frames of 60, 511,
  512, 513, 1024 and 1514 bytes round-trip before camera streaming and
  after camera unplug. The UVC 1.00 model checks modes, controls,
  high-bandwidth isochronous capture, malformed payloads and detach.
* A separate single-TT hub connects LS and FS keyboards with a FS disk.

## Physical AC100 reports

On 2026-12-25, separate board runs exercised the following paths. USB2
and USB3 here are Tegra controller numbers. Both use EHCI.

* On USB2, the Bluetooth adapter answered HCI Reset, Read Local Version
  and Read Local Supported Features. Two consecutive inquiries each
  found one visible device. Pairing and audio were outside these tests.
* On USB3, the [Tegra camera profile](../udi_uvc/tegra.txt) listed seven
  YUYV modes from 160×120 to 1280×1024. The driver captured nine good
  frames at 160×120. One image transferred with a matching checksum.
  The other resolutions and sustained streaming remain unverified.
* A USB mouse connected through the USB3 hub reported wheel movement
  in both directions. The host counted events without moving a desktop
  pointer. The [report parser test](../udi_uhid/test.c) runs independently.
* The USB3 bus driver read the F3307 modem descriptors. The enumeration
  profile left the modem unconfigured. No physical modem command or
  cellular data transfer was recorded.

## Tegra USB memory budget

Reserve the default 16 MiB UDI heap in this profile, in addition to
DMA storage. The budget assumes one camera. Do not bind a second
camera or reduce the host heap without a separate memory budget.
Four 1280 by 1024 YUYV frames can be held by the mapper while a fifth
is being assembled. The Tegra build limits a negotiated frame to
2621440 bytes before COMMIT. Generic UVC profiles keep their defaults.

The high-resolution model tests defer reads through at least six
completed frames. Polling and IRQ tests checked the first four frames
byte for byte and verified refusal at one byte over budget. Peak
observed host heap usage was 13957760 bytes for synthetic YUYV and
6989696 bytes for synthetic MJPG. The test only checks framing and
payload transport. Compression, rates and intervals are assumptions.

## Data toggle after an abort

The controller keeps the toggle in the queue head's overlay. When a transfer
is aborted the driver must take the toggle from there, not from the last
completed transfer, or the next packet is dropped as a repeat. An endpoint
reset and an open clear it. The host model checks the toggle of every packet
and resets it on CLEAR_FEATURE(ENDPOINT_HALT).
