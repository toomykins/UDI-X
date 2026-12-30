# UDI-X driver coverage

The tree has **54 driver packages** and 9 additional property files.

| Standalone coverage | Packages |
|---|---:|
| QEMU on two architectures | 4 |
| Linux NIC model | 1 |
| Component test | 3 |
| Compile only | 46 |

14 packages also have historical board reports. These can overlap any row.

The tables below cover each default `udiprops.txt`. Click a package for its
device IDs, interfaces and sources. Alternate manifests can select different
build options and target hardware.

* **QEMU × 2** runs the same driver on x86-64 and RV64 with `make check`
  and `make check-rv64`. Both exercise disk I/O or packet traffic.
* **Linux mock** uses `make mock` to run a UDI driver against a NIC model.
* **Frame codec, scanout, GPIO and NVEC** are component tests in
  `make components`. The shared [GPIO component](drivers/udi_tegra_gpio/PROVENANCE.md)
  is used by NVEC and has no separate binding.
* **Compile only** means the standalone suite has no runtime test for
  that package. `make drivers` compiles defaults and variants for x86-64 and i686.
* **Board reports** describe earlier observations on the Asus Eee PC 901,
  Toshiba AC100 or the indicated device. A dash means no physical test is
  claimed here. These reports do not certify this revision or a device family.

Draft interfaces can change. Each package remains experimental.

## Storage

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_ahci`](drivers/udi_ahci/udiprops.txt) · [notes](drivers/udi_ahci/PROVENANCE.md) | AHCI SATA host adapter | **QEMU × 2** | — | — |
| [`udi_ata`](drivers/udi_ata/udiprops.txt) · [notes](drivers/udi_ata/PROVENANCE.md) | PCI IDE ATA/ATAPI host adapter | **Compile only** | 901 SSD reads | — |
| [`udi_blkpart`](drivers/udi_blkpart/udiprops.txt) | Partition component (MBR, GPT) | **Compile only** | — | `udi_x_blk` |
| [`udi_nvme`](drivers/udi_nvme/udiprops.txt) · [notes](drivers/udi_nvme/PROVENANCE.md) | NVM Express controller (PCIe) | **Compile only** | — | — |
| [`udi_ramdisk`](drivers/udi_ramdisk/udiprops.txt) | RAM disk (udi_x_blk test provider) | **Compile only** | — | `udi_x_blk` |
| [`udi_sd`](drivers/udi_sd/udiprops.txt) | SCSI disk (udi_x_blk provider) | **Compile only** | — | `udi_x_blk` |
| [`udi_sdhci`](drivers/udi_sdhci/udiprops.txt) · [notes](drivers/udi_sdhci/PROVENANCE.md) | SD Host Controller (SDHCI) | **Compile only** | AC100 1-bit eMMC reads | `udi_x_mmc` |
| [`udi_sdmmc`](drivers/udi_sdmmc/udiprops.txt) · [notes](drivers/udi_sdmmc/PROVENANCE.md) | SD/MMC card (udi_x_blk provider) | **Compile only** | AC100 1-bit eMMC reads | `udi_x_mmc`, `udi_x_blk` |
| [`udi_sunxi_mmc`](drivers/udi_sunxi_mmc/udiprops.txt) · [notes](drivers/udi_sunxi_mmc/PROVENANCE.md) | Allwinner SD/MMC host controller | **Compile only** | — | `udi_x_mmc` |
| [`udi_vioblk`](drivers/udi_vioblk/udiprops.txt) | virtio block device driver | **QEMU × 2** | — | — |

## Networking and radio

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_atl1e`](drivers/udi_atl1e/udiprops.txt) · [notes](drivers/udi_atl1e/PROVENANCE.md) | Atheros L1E/L2E Ethernet driver | **Compile only** | 901 bring-up | — |
| [`udi_cdce`](drivers/udi_cdce/udiprops.txt) · [notes](drivers/udi_cdce/PROVENANCE.md) | USB CDC Ethernet (ECM, NCM, RNDIS) | **Compile only** | — | `udi_usbdi` |
| [`udi_em`](drivers/udi_em/udiprops.txt) · [notes](drivers/udi_em/PROVENANCE.md) | Intel PRO/1000 Ethernet driver | **QEMU × 2** | — | — |
| [`udi_rt2800`](drivers/udi_rt2800/udiprops.txt) · [notes](drivers/udi_rt2800/PROVENANCE.md) | Ralink RT2860 family wireless LAN driver | **Compile only** | — | `udi_x_wlan` |
| [`udi_rtl8168`](drivers/udi_rtl8168/udiprops.txt) · [notes](drivers/udi_rtl8168/PROVENANCE.md) | Realtek RTL8168 Ethernet driver | **Linux mock** | RTL8168H MAC loopback | — |
| [`udi_smsc`](drivers/udi_smsc/udiprops.txt) · [notes](drivers/udi_smsc/PROVENANCE.md) | SMSC LAN95xx USB Ethernet | **Compile only** | — | `udi_usbdi` |
| [`udi_sun8i_emac`](drivers/udi_sun8i_emac/udiprops.txt) · [notes](drivers/udi_sun8i_emac/PROVENANCE.md) | Allwinner sun8i EMAC Ethernet driver | **Compile only** | — | — |
| [`udi_ubt`](drivers/udi_ubt/udiprops.txt) · [notes](drivers/udi_ubt/PROVENANCE.md) | Bluetooth HCI USB transport | **Compile only** | — | `udi_usbdi`, `udi_x_bt` |
| [`udi_ure`](drivers/udi_ure/udiprops.txt) · [notes](drivers/udi_ure/PROVENANCE.md) | Realtek RTL8152/RTL8153 USB Ethernet | **Compile only** | — | `udi_usbdi` |
| [`udi_vionet`](drivers/udi_vionet/udiprops.txt) | virtio network device driver | **QEMU × 2** | — | — |

## USB bus and peripherals

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_dwc2`](drivers/udi_dwc2/udiprops.txt) · [notes](drivers/udi_dwc2/PROVENANCE.md) | Synopsys DWC2 USB host controller driver | **Compile only** | — | `udi_usbhc` |
| [`udi_ehci`](drivers/udi_ehci/udiprops.txt) | Intel EHCI USB 2.0 host controller driver | **Compile only** | 901 BIOS handoff only | `udi_usbhc` |
| [`udi_ohci`](drivers/udi_ohci/udiprops.txt) · [notes](drivers/udi_ohci/PROVENANCE.md) | OpenHCI USB host controller driver | **Compile only** | — | `udi_usbhc` |
| [`udi_uhci`](drivers/udi_uhci/udiprops.txt) · [notes](drivers/udi_uhci/PROVENANCE.md) | Intel UHCI USB host controller driver | **Compile only** | 901 USB storage path | `udi_usbhc` |
| [`udi_uhid`](drivers/udi_uhid/udiprops.txt) · [notes](drivers/udi_uhid/PROVENANCE.md) | USB HID boot keyboard and mouse | **Compile only** | — | `udi_usbdi`, `udi_x_input` |
| [`udi_umass`](drivers/udi_umass/udiprops.txt) · [notes](drivers/udi_umass/PROVENANCE.md) | USB mass storage (Bulk-Only Transport) | **Compile only** | 901 USB stick MBR read | `udi_usbdi` |
| [`udi_usbd`](drivers/udi_usbd/udiprops.txt) · [notes](drivers/udi_usbd/PROVENANCE.md) | USB bus driver | **Compile only** | 901 enumeration and storage read | `udi_usbhc`, `udi_usbdi` |
| [`udi_uvc`](drivers/udi_uvc/udiprops.txt) · [notes](drivers/udi_uvc/PROVENANCE.md) | USB Video Class camera | **Compile only** | — | `udi_usbdi`, `udi_x_video` |
| [`udi_xhci`](drivers/udi_xhci/udiprops.txt) | xHCI USB 3 host controller driver | **Compile only** | — | `udi_usbhc` |

## Display, sound and input

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_bcm2835_fb`](drivers/udi_bcm2835_fb/udiprops.txt) · [notes](drivers/udi_bcm2835_fb/PROVENANCE.md) | Raspberry Pi VideoCore framebuffer (BCM2835 mailbox) | **Compile only** | — | `udi_x_display` |
| [`udi_bochs_display`](drivers/udi_bochs_display/udiprops.txt) · [notes](drivers/udi_bochs_display/PROVENANCE.md) | Bochs DISPI display (QEMU bochs-display, std VGA) | **Compile only** | — | `udi_x_display` |
| [`udi_gma950`](drivers/udi_gma950/udiprops.txt) · [notes](drivers/udi_gma950/PROVENANCE.md) | Intel GMA 950 display (945G/GM/GSE) | **Compile only** | 901 internal display | `udi_x_display` |
| [`udi_hda`](drivers/udi_hda/udiprops.txt) | Intel High Definition Audio driver | **Compile only** | — | `udi_x_audio` |
| [`udi_i8042`](drivers/udi_i8042/udiprops.txt) · [notes](drivers/udi_i8042/PROVENANCE.md) | PC keyboard controller with PS/2 keyboard and mouse | **Compile only** | 901 keyboard | `udi_x_input` |
| [`udi_vioinput`](drivers/udi_vioinput/udiprops.txt) | virtio input device driver | **Compile only** | — | `udi_x_input` |

## Platform, serial and time

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_bcm2835_rng`](drivers/udi_bcm2835_rng/udiprops.txt) · [notes](drivers/udi_bcm2835_rng/PROVENANCE.md) | BCM2835 hardware random number generator driver | **Compile only** | — | — |
| [`udi_bcm2835_wdt`](drivers/udi_bcm2835_wdt/udiprops.txt) · [notes](drivers/udi_bcm2835_wdt/PROVENANCE.md) | BCM2835 watchdog, reset and power-off driver | **Compile only** | — | — |
| [`udi_ec`](drivers/udi_ec/udiprops.txt) | ACPI Embedded Controller transport | **Compile only** | 901 temperature and hotkey queries | `udi_x_ec` |
| [`udi_pl011`](drivers/udi_pl011/udiprops.txt) · [notes](drivers/udi_pl011/PROVENANCE.md) | ARM PrimeCell UART (PL011) | **Compile only** | — | `udi_x_serial` |
| [`udi_resnull`](drivers/udi_resnull/udiprops.txt) | Resources-already-on clock and reset provider | **Compile only** | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_rtc`](drivers/udi_rtc/udiprops.txt) · [notes](drivers/udi_rtc/PROVENANCE.md) | PC real-time clock (MC146818A) | **Compile only** | — | `udi_x_rtc` |
| [`udi_sun8i_ccu`](drivers/udi_sun8i_ccu/udiprops.txt) · [notes](drivers/udi_sun8i_ccu/PROVENANCE.md) | Allwinner H3 clock control unit (clocks and resets) | **Compile only** | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_sunxi_rtc`](drivers/udi_sunxi_rtc/udiprops.txt) · [notes](drivers/udi_sunxi_rtc/PROVENANCE.md) | Allwinner A31/H3 real-time clock | **Compile only** | — | `udi_x_rtc` |
| [`udi_sunxi_wdt`](drivers/udi_sunxi_wdt/udiprops.txt) · [notes](drivers/udi_sunxi_wdt/PROVENANCE.md) | Allwinner A31/H3 watchdog | **Compile only** | — | `udi_x_wdt` |
| [`udi_uart16550`](drivers/udi_uart16550/udiprops.txt) · [notes](drivers/udi_uart16550/PROVENANCE.md) | PC serial port (16550 family) | **Compile only** | — | `udi_x_serial` |
| [`udi_viorng`](drivers/udi_viorng/udiprops.txt) | virtio entropy device driver | **Compile only** | — | — |

## AC100 development packages

| Package | Function | Standalone test | Board report | Draft interfaces |
|---|---|---|---|---|
| [`udi_f3307`](drivers/udi_f3307/udiprops.txt) · [notes](drivers/udi_f3307/PROVENANCE.md) | Ericsson F3307 ACM and device management channels | **Compile only** | — | `udi_usbdi` |
| [`udi_nvec`](drivers/udi_nvec/udiprops.txt) · [notes](drivers/udi_nvec/PROVENANCE.md) | Tegra20 NVEC input and power | **Core and adapter** | AC100 keyboard | `udi_x_input` |
| [`udi_ramoops`](drivers/udi_ramoops/udiprops.txt) · [notes](drivers/udi_ramoops/PROVENANCE.md) | Paz00 persistent log reader | **Compile only** | — | — |
| [`udi_rt3070usb`](drivers/udi_rt3070usb/udiprops.txt) · [notes](drivers/udi_rt3070usb/PROVENANCE.md) | RT3070 USB firmware and calibration | **Frame codec** | **Unstable** on AC100 after 1–2 min | `udi_usbdi`, `udi_x_wlan` |
| [`udi_tegra_dc`](drivers/udi_tegra_dc/udiprops.txt) · [notes](drivers/udi_tegra_dc/PROVENANCE.md) | Tegra20 inherited LCD scanout | **Scanout** | — | `udi_x_display` |
| [`udi_tegra_i2c`](drivers/udi_tegra_i2c/udiprops.txt) · [notes](drivers/udi_tegra_i2c/PROVENANCE.md) | Paz00 DVC RTC and temperature | **Compile only** | — | `udi_x_rtc` |
| [`udi_tegra_pwm`](drivers/udi_tegra_pwm/udiprops.txt) · [notes](drivers/udi_tegra_pwm/PROVENANCE.md) | Paz00 inherited PWM backlight | **Compile only** | — | — |
| [`udi_tegra_rtc`](drivers/udi_tegra_rtc/udiprops.txt) · [notes](drivers/udi_tegra_rtc/PROVENANCE.md) | Tegra20 real-time clock | **Compile only** | — | `udi_x_rtc` |

## Alternative manifests

These profiles are compile-tested. Board reports for a default package
do not establish support for its alternatives.

* [`udi_ehci/tegra.txt`](drivers/udi_ehci/tegra.txt)
* [`udi_nvec/elan.txt`](drivers/udi_nvec/elan.txt)
* [`udi_nvec/touch.txt`](drivers/udi_nvec/touch.txt)
* [`udi_rt3070usb/listen.txt`](drivers/udi_rt3070usb/listen.txt)
* [`udi_rt3070usb/station.txt`](drivers/udi_rt3070usb/station.txt)
* [`udi_sdhci/emmc.txt`](drivers/udi_sdhci/emmc.txt)
* [`udi_sdmmc/emmc.txt`](drivers/udi_sdmmc/emmc.txt)
* [`udi_tegra_i2c/normal.txt`](drivers/udi_tegra_i2c/normal.txt)
* [`udi_uvc/tegra.txt`](drivers/udi_uvc/tegra.txt)

## Additional NIC drivers

The Linux mock also runs the reference [DEC 21143 driver](udiref-2001-09-30/driver/shrkudi/udiprops.txt) and [Acess2 NE2000](third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt). These live outside `drivers/` and are counted separately.

Regenerate this page with `make inventory` after reviewing the test coverage.
