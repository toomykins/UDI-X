# UDI-X driver coverage

This tree has **256 driver packages** and 18 additional property files.
The public suite runs code from **247 packages**. The scope ranges from
a single component to a driver running in a guest kernel. Each package
appears once under its most extensive public check.

**The devices are QEMU's models, or simulated in some other way. A pass is
no test on real hardware.** Runs on boards are in the column "Earlier hardware".

| Public suite | Packages |
|---|---:|
| QEMU on three architectures | 63 |
| QEMU on x86-64 only | 24 |
| QEMU on two architectures, or on RV64 or AArch64 only | 12 |
| QEMU device model without a guest CPU (qtest) | 138 |
| Guest software fixture on three architectures | 1 |
| Linux NIC model | 1 |
| AC100 UDI fixture | 5 |
| Component test | 3 |
| [Compile only](#compile-only-packages) | 9 |

## Compile-only packages

The public suite builds these packages and has no runtime tests for them.
The tables below list earlier QEMU, model and hardware results separately.

* **Networking and radio** `udi_atl1e`, `udi_rt2800`, `udi_smsc`, `udi_ubt`, `udi_ure`
* **USB bus and peripherals** `udi_uvc`
* **Display, sound and input** `udi_gma950`
* **Platform, serial and time** `udi_ec`, `udi_resnull`

## How to read the tables

* **Public suite** lists checks you can run from this checkout. **Compile only**
  means the package has no runtime check here. `make drivers` compiles the
  defaults and variants for x86-64 and i686.
* **Earlier run** gives one example from recorded tests for each of
  133 packages. For a newer package it is what the test in this tree
  does. QEMU means an emulated device. Model means a synthetic device or
  host fixture. Other earlier runs may use different revisions, profiles and
  test hosts that are unavailable here.
* **Earlier hardware** summarizes physical observations for 20 packages.
  The 901 is the Asus Eee PC 901. The AC100 is the Toshiba AC100. A dash
  means no board result is claimed here. These reports do not certify
  this revision or a device family.

Package links point to the default `udiprops.txt`. The description and draft
interfaces refer to that manifest. Tests may exercise a different profile.
For example, the UART test uses the [single-port PCI profile](drivers/udi_uart16550/pci.txt).
Its result covers that emulated card only.

## Running the tests

* **QEMU × 3** runs the same driver on x86-64, RV64 and AArch64 using
  `make check`, `make check-rv64` and `make check-arm64`. **QEMU × 2** means two
  of the three. The [drop-in groups](#drop-in-test-groups) say which.
  Focused targets include `make check-usb`, `make check-usbnet`, `make check-sdcard`,
  `make check-partitions`, `make check-nvme` and `make check-virtio`. Append
  `-rv64` for RISC-V or `-arm64` for AArch64. See the
  [minikernel tests](host/minikernel/README.md) for the scope of each check.
  `make check-display`, `make check-hda` and `make check-serial` run
  display, audio output and serial transfers respectively.
  USB Ethernet covers CDC-ECM and RNDIS. The SD and partition tests issue
  reads only, including recovery from a damaged primary GPT.
* **QEMU x86-64** covers devices on QEMU's PC boards. Use
  `make check-ata` for PIIX IDE and ATAPI, and `make check-pc` for
  the PS/2 controller and CMOS real-time clock. The others have drop-in groups.
* **QEMU RV64** and **QEMU AArch64** cover devices of the `virt` board of that
  architecture.
* **QEMU qtest** runs the driver in a Linux process against a real QEMU device
  model on any of its boards. No guest code runs, and time is virtual. Use
  `make check-qtest`, or `make check-qtest GROUP=NAME` for one test. The
  [qtest host](host/qtest/README.md) explains what such a result means.
* **Guest fixture** runs the RAM disk under the real UDI environment with
  `make check-ramdisk`, `make check-ramdisk-rv64` or `make check-ramdisk-arm64`.
  The storage is software.
* **Linux mock** uses `make mock` to run a UDI driver against a NIC model.
* **UDI fixture** uses a [synchronous test host](tests/ac100/host.c) to call
  driver entry points with modeled registers or USB transfers. Run
  `sh tests/ac100/run.sh` for these five tests. I²C uses the
  [normal controller](drivers/udi_tegra_i2c/normal.txt), not the default DVC.
* **Mouse parser, frame codec, scanout and NVEC** are component tests.
  The [mouse test](drivers/udi_uhid/test.c) checks report descriptors,
  signed motion, wheel and button fields, and malformed input. It exercises
  the parser in isolation. The table counts `udi_uhid` under QEMU.
  `make components` runs them, the UDI fixtures and the shared
  [GPIO tests](drivers/udi_tegra_gpio/PROVENANCE.md) with GCC and Clang.
  GPIO has no separate binding. These checks need no board or firmware.
* `make usb-models` tests the [simulated controllers and peripherals](tests/models/usb/)
  directly. It runs no UDI drivers and adds no packages to the counts.

Draft interfaces can change. They are not part of the UDI specifications, and
neither are the [operations on top of `udi_gio`](META_CATALOGUE.md#part-4-conventions-for-udi_gio)
that other drivers offer. Each package remains experimental.

## Storage

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_ahci`](drivers/udi_ahci/udiprops.txt) · [notes](drivers/udi_ahci/PROVENANCE.md)<br>AHCI SATA host adapter | **QEMU × 3** | QEMU SATA disk I/O | — | — |
| [`udi_at24`](drivers/udi_at24/udiprops.txt) · [notes](drivers/udi_at24/PROVENANCE.md)<br>I2C EEPROM driver | **QEMU qtest** | QEMU EEPROM reads and page writes | — | — |
| [`udi_ata`](drivers/udi_ata/udiprops.txt) · [notes](drivers/udi_ata/PROVENANCE.md)<br>IDE ATA/ATAPI host adapter | **QEMU x86-64** | Model ATA and ATAPI reads | 901 SSD reads | — |
| [`udi_bcm2835_sdhost`](drivers/udi_bcm2835_sdhost/udiprops.txt) · [notes](drivers/udi_bcm2835_sdhost/PROVENANCE.md)<br>Broadcom BCM2835 SDHOST controller | **QEMU qtest** | QEMU Raspberry Pi SD card | — | `udi_x_mmc` |
| [`udi_blkpart`](drivers/udi_blkpart/udiprops.txt)<br>Partition component (MBR, GPT) | **QEMU × 3** | QEMU USB disk partitions | — | `udi_x_blk` |
| [`udi_cfiflash`](drivers/udi_cfiflash/udiprops.txt) · [notes](drivers/udi_cfiflash/PROVENANCE.md)<br>CFI parallel NOR flash | **QEMU × 2** | — | — | `udi_x_blk` |
| [`udi_cxlmem`](drivers/udi_cxlmem/udiprops.txt) · [notes](drivers/udi_cxlmem/PROVENANCE.md)<br>CXL memory device and switch mailbox driver | **QEMU × 2** | QEMU CXL labels, events, poison and decoders | — | — |
| [`udi_esp`](drivers/udi_esp/udiprops.txt) · [notes](drivers/udi_esp/PROVENANCE.md)<br>AMD Am53C974 SCSI host adapter driver | **QEMU × 3** | QEMU SCSI disks and CD | — | — |
| [`udi_fdc`](drivers/udi_fdc/udiprops.txt) · [notes](drivers/udi_fdc/PROVENANCE.md)<br>Floppy disk controller | **QEMU x86-64** | QEMU floppy disks | — | `udi_x_blk` |
| [`udi_lsi53c8xx`](drivers/udi_lsi53c8xx/udiprops.txt) · [notes](drivers/udi_lsi53c8xx/PROVENANCE.md)<br>Symbios/LSI 53C810 and 53C895A SCSI host adapter driver | **QEMU × 3** | QEMU disks and CD on both chips | — | — |
| [`udi_macio_ide`](drivers/udi_macio_ide/udiprops.txt) · [notes](drivers/udi_macio_ide/PROVENANCE.md)<br>Apple mac-io ATA/ATAPI host adapter | **QEMU qtest** | — | — | — |
| [`udi_megasas`](drivers/udi_megasas/udiprops.txt) · [notes](drivers/udi_megasas/PROVENANCE.md)<br>LSI MegaRAID SAS (MFI) host adapter driver | **QEMU × 3** | QEMU reads, writes, aborts and firmware resets | — | — |
| [`udi_mptsas`](drivers/udi_mptsas/udiprops.txt) · [notes](drivers/udi_mptsas/PROVENANCE.md)<br>LSI SAS1068 host adapter driver | **QEMU × 3** | QEMU disks, CD, aborts and resets | — | — |
| [`udi_nvdimm`](drivers/udi_nvdimm/udiprops.txt) · [notes](drivers/udi_nvdimm/PROVENANCE.md)<br>NVDIMM driver | **QEMU × 2** | QEMU persistent memory reads and writes | — | `udi_x_blk` |
| [`udi_nvme`](drivers/udi_nvme/udiprops.txt) · [notes](drivers/udi_nvme/PROVENANCE.md)<br>NVM Express controller (PCIe) | **QEMU × 3** | QEMU two namespaces and read-only I/O | — | — |
| [`udi_pl181`](drivers/udi_pl181/udiprops.txt) · [notes](drivers/udi_pl181/PROVENANCE.md)<br>ARM PrimeCell SD/MMC host controller (PL180, PL181) | **QEMU qtest** | — | — | `udi_x_mmc` |
| [`udi_pvscsi`](drivers/udi_pvscsi/udiprops.txt) · [notes](drivers/udi_pvscsi/PROVENANCE.md)<br>VMware PVSCSI host adapter driver | **QEMU × 3** | QEMU disks, CD, aborts, resets, hot-plug, two adapters | — | — |
| [`udi_ramdisk`](drivers/udi_ramdisk/udiprops.txt)<br>RAM disk (udi_x_blk test provider) | **Guest fixture** | Model block I/O round trips | — | `udi_x_blk` |
| [`udi_sd`](drivers/udi_sd/udiprops.txt)<br>SCSI disk (udi_x_blk provider) | **QEMU × 3** | QEMU USB disk reads and flushes | — | `udi_x_blk` |
| [`udi_sdhci`](drivers/udi_sdhci/udiprops.txt) · [notes](drivers/udi_sdhci/PROVENANCE.md)<br>SD Host Controller (SDHCI) | **QEMU × 3** | QEMU PCI SDSC and SDHC | AC100 1-bit and 8-bit eMMC reads | `udi_x_mmc` |
| [`udi_sdmmc`](drivers/udi_sdmmc/udiprops.txt) · [notes](drivers/udi_sdmmc/PROVENANCE.md)<br>SD/MMC card (udi_x_blk provider) | **QEMU × 3** | QEMU SD I/O and removal | AC100 1-bit and 8-bit eMMC reads | `udi_x_mmc`, `udi_x_blk` |
| [`udi_spinor`](drivers/udi_spinor/udiprops.txt) · [notes](drivers/udi_spinor/PROVENANCE.md)<br>SPI NOR flash (udi_x_blk provider) | **QEMU qtest** | QEMU reads, writes and erases on 134 chips | — | `udi_x_blk` |
| [`udi_spisd`](drivers/udi_spisd/udiprops.txt) · [notes](drivers/udi_spisd/PROVENANCE.md)<br>SD card slot on SPI (udi_x_mmc provider) | **QEMU qtest** | QEMU SD cards on SPI buses | — | `udi_x_mmc` |
| [`udi_sr`](drivers/udi_sr/udiprops.txt) · [notes](drivers/udi_sr/PROVENANCE.md)<br>SCSI CD/DVD drive (udi_x_blk provider) | **QEMU × 3** | QEMU discs, tray and medium changes | — | `udi_x_blk` |
| [`udi_sunxi_mmc`](drivers/udi_sunxi_mmc/udiprops.txt) · [notes](drivers/udi_sunxi_mmc/PROVENANCE.md)<br>Allwinner SD/MMC host controller | **QEMU qtest** | QEMU Orange Pi SDHC | — | `udi_x_mmc` |
| [`udi_uas`](drivers/udi_uas/udiprops.txt) · [notes](drivers/udi_uas/PROVENANCE.md)<br>USB Attached SCSI host adapter driver | **QEMU × 3** | QEMU disks and a CD on xHCI and EHCI | — | `udi_usbdi` |
| [`udi_ufs`](drivers/udi_ufs/udiprops.txt) · [notes](drivers/udi_ufs/PROVENANCE.md)<br>UFS host controller driver | **QEMU × 3** | QEMU logical units, aborts and resets | — | — |
| [`udi_vio9p`](drivers/udi_vio9p/udiprops.txt) · [notes](drivers/udi_vio9p/PROVENANCE.md)<br>virtio 9P transport driver | **QEMU × 3** | 9P file sharing with QEMU | — | — |
| [`udi_vioblk`](drivers/udi_vioblk/udiprops.txt)<br>virtio block device driver | **QEMU × 3** | QEMU disk I/O and flushes | — | — |
| [`udi_viopmem`](drivers/udi_viopmem/udiprops.txt) · [notes](drivers/udi_viopmem/PROVENANCE.md)<br>virtio persistent memory driver | **QEMU x86-64** | QEMU virtio-pmem flushes | — | — |
| [`udi_vioscsi`](drivers/udi_vioscsi/udiprops.txt) · [notes](drivers/udi_vioscsi/PROVENANCE.md)<br>virtio SCSI host adapter driver (read-only) | **QEMU × 3** | — | — | — |

## Networking and radio

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_atl1e`](drivers/udi_atl1e/udiprops.txt) · [notes](drivers/udi_atl1e/PROVENANCE.md)<br>Atheros L1E/L2E Ethernet driver | **Compile only** | Model frame exchange | 901 bring-up | — |
| [`udi_axienet`](drivers/udi_axienet/udiprops.txt) · [notes](drivers/udi_axienet/PROVENANCE.md)<br>Xilinx AXI Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_cadence_gem`](drivers/udi_cadence_gem/udiprops.txt) · [notes](drivers/udi_cadence_gem/PROVENANCE.md)<br>Cadence GEM Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_cdce`](drivers/udi_cdce/udiprops.txt) · [notes](drivers/udi_cdce/PROVENANCE.md)<br>USB CDC Ethernet (ECM, NCM, RNDIS) | **QEMU × 3** | Model NCM and ECM traffic | — | `udi_usbdi` |
| [`udi_ctucan`](drivers/udi_ctucan/udiprops.txt) · [notes](drivers/udi_ctucan/PROVENANCE.md)<br>CTU CAN FD controller driver | **QEMU × 3** | CAN and CAN FD frames between two cards | — | — |
| [`udi_em`](drivers/udi_em/udiprops.txt) · [notes](drivers/udi_em/PROVENANCE.md)<br>Intel PRO/1000 Ethernet driver | **QEMU × 3** | QEMU ARP and ICMP | — | — |
| [`udi_emaclite`](drivers/udi_emaclite/udiprops.txt) · [notes](drivers/udi_emaclite/PROVENANCE.md)<br>Xilinx Ethernet Lite MAC driver | **QEMU qtest** | — | — | — |
| [`udi_ethoc`](drivers/udi_ethoc/udiprops.txt) · [notes](drivers/udi_ethoc/PROVENANCE.md)<br>OpenCores Ethernet MAC driver | **QEMU qtest** | — | — | — |
| [`udi_etsec`](drivers/udi_etsec/udiprops.txt) · [notes](drivers/udi_etsec/PROVENANCE.md)<br>Freescale eTSEC gigabit Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_fec`](drivers/udi_fec/udiprops.txt) · [notes](drivers/udi_fec/PROVENANCE.md)<br>Freescale FEC and ENET Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_ftgmac100`](drivers/udi_ftgmac100/udiprops.txt) · [notes](drivers/udi_ftgmac100/PROVENANCE.md)<br>Aspeed FTGMAC100 Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_gem`](drivers/udi_gem/udiprops.txt) · [notes](drivers/udi_gem/PROVENANCE.md)<br>Apple GMAC (Sun GEM) Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_hme`](drivers/udi_hme/udiprops.txt) · [notes](drivers/udi_hme/PROVENANCE.md)<br>Sun Happy Meal Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_i8255x`](drivers/udi_i8255x/udiprops.txt) · [notes](drivers/udi_i8255x/PROVENANCE.md)<br>Intel 8255x (PRO/100) Ethernet driver | **QEMU × 3** | QEMU frames, filters and faults | — | — |
| [`udi_igb`](drivers/udi_igb/udiprops.txt) · [notes](drivers/udi_igb/PROVENANCE.md)<br>Intel 82576 Gigabit Ethernet driver | **QEMU × 3** | QEMU frame exchange, filters and hang recovery | — | — |
| [`udi_lan9118`](drivers/udi_lan9118/udiprops.txt) · [notes](drivers/udi_lan9118/PROVENANCE.md)<br>SMSC LAN9118 Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_lance`](drivers/udi_lance/udiprops.txt) · [notes](drivers/udi_lance/PROVENANCE.md)<br>Sun LANCE Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_npcm_emc`](drivers/udi_npcm_emc/udiprops.txt) · [notes](drivers/udi_npcm_emc/PROVENANCE.md)<br>Nuvoton NPCM7xx EMC Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_pcnet`](drivers/udi_pcnet/udiprops.txt) · [notes](drivers/udi_pcnet/PROVENANCE.md)<br>AMD PCnet-PCI Ethernet driver | **QEMU × 3** | QEMU raw frames both ways, filters, overrun, restarts | — | — |
| [`udi_rocker`](drivers/udi_rocker/udiprops.txt) · [notes](drivers/udi_rocker/PROVENANCE.md)<br>Rocker switch driver | **QEMU × 3** | QEMU frames on several ports, filters, link, resets | — | — |
| [`udi_rt2800`](drivers/udi_rt2800/udiprops.txt) · [notes](drivers/udi_rt2800/PROVENANCE.md)<br>Ralink RT2860 family wireless LAN driver | **Compile only** | Model TX/RX without radio | — | `udi_x_wlan` |
| [`udi_rtl8139`](drivers/udi_rtl8139/udiprops.txt) · [notes](drivers/udi_rtl8139/PROVENANCE.md)<br>RealTek RTL8139 Fast Ethernet driver | **QEMU × 3** | QEMU ARP, ICMP and ring wrap | — | — |
| [`udi_rtl8168`](drivers/udi_rtl8168/udiprops.txt) · [notes](drivers/udi_rtl8168/PROVENANCE.md)<br>Realtek RTL8168 Ethernet driver | **Linux mock** | Model frames and interrupts | RTL8168H MAC loopback | — |
| [`udi_sja1000`](drivers/udi_sja1000/udiprops.txt) · [notes](drivers/udi_sja1000/PROVENANCE.md)<br>SJA1000 CAN controllers on PCI cards | **QEMU × 3** | QEMU CAN frames between two cards | — | — |
| [`udi_smc91x`](drivers/udi_smc91x/udiprops.txt) · [notes](drivers/udi_smc91x/PROVENANCE.md)<br>SMSC LAN91C111 Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_smsc`](drivers/udi_smsc/udiprops.txt) · [notes](drivers/udi_smsc/PROVENANCE.md)<br>SMSC LAN95xx USB Ethernet | **Compile only** | Model LAN9512 on xHCI. One EHCI unbind failed. | — | `udi_usbdi` |
| [`udi_stellaris_enet`](drivers/udi_stellaris_enet/udiprops.txt) · [notes](drivers/udi_stellaris_enet/PROVENANCE.md)<br>Stellaris Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_sun4i_emac`](drivers/udi_sun4i_emac/udiprops.txt) · [notes](drivers/udi_sun4i_emac/PROVENANCE.md)<br>Allwinner A10 EMAC Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_sun8i_emac`](drivers/udi_sun8i_emac/udiprops.txt) · [notes](drivers/udi_sun8i_emac/PROVENANCE.md)<br>Allwinner sun8i EMAC Ethernet driver | **QEMU qtest** | QEMU Orange Pi interrupts | — | — |
| [`udi_ubt`](drivers/udi_ubt/udiprops.txt) · [notes](drivers/udi_ubt/PROVENANCE.md)<br>Bluetooth HCI USB transport | **Compile only** | Model Bluetooth HCI and ACL echo | AC100 HCI commands and two discovery runs | `udi_usbdi`, `udi_x_bt` |
| [`udi_ure`](drivers/udi_ure/udiprops.txt) · [notes](drivers/udi_ure/PROVENANCE.md)<br>Realtek RTL8152/RTL8153 USB Ethernet | **Compile only** | Model RTL8152 and RTL8153 | — | `udi_usbdi` |
| [`udi_vionet`](drivers/udi_vionet/udiprops.txt)<br>virtio network device driver | **QEMU × 3** | QEMU ARP and ICMP | — | — |
| [`udi_vmxnet3`](drivers/udi_vmxnet3/udiprops.txt) · [notes](drivers/udi_vmxnet3/PROVENANCE.md)<br>VMware vmxnet3 network driver | **QEMU × 3** | QEMU frames both ways, filters, link, resets | — | — |
| [`udi_xgmac`](drivers/udi_xgmac/udiprops.txt) · [notes](drivers/udi_xgmac/PROVENANCE.md)<br>Calxeda XGMAC Ethernet driver | **QEMU qtest** | — | — | — |
| [`udi_xlnx_can`](drivers/udi_xlnx_can/udiprops.txt) · [notes](drivers/udi_xlnx_can/PROVENANCE.md)<br>Xilinx CAN and CAN FD controller driver | **QEMU qtest** | — | — | — |

## USB bus and peripherals

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_dwc2`](drivers/udi_dwc2/udiprops.txt) · [notes](drivers/udi_dwc2/PROVENANCE.md)<br>Synopsys DWC2 USB host controller driver | **QEMU qtest** | QEMU Raspberry Pi USB | — | `udi_usbhc` |
| [`udi_ehci`](drivers/udi_ehci/udiprops.txt) · [notes](drivers/udi_ehci/PROVENANCE.md)<br>Intel EHCI USB 2.0 host controller driver | **QEMU × 3** | QEMU Orange Pi disk and keyboard | 901 BIOS handoff and AC100 hub, camera and mouse transfers | `udi_usbhc` |
| [`udi_mxs_usbphy`](drivers/udi_mxs_usbphy/udiprops.txt) · [notes](drivers/udi_mxs_usbphy/PROVENANCE.md)<br>i.MX6 USB PHY driver | **QEMU qtest** | — | — | — |
| [`udi_ohci`](drivers/udi_ohci/udiprops.txt) · [notes](drivers/udi_ohci/PROVENANCE.md)<br>OpenHCI USB host controller driver | **QEMU × 3** | QEMU Orange Pi interrupts and polling | — | `udi_usbhc` |
| [`udi_uccid`](drivers/udi_uccid/udiprops.txt) · [notes](drivers/udi_uccid/PROVENANCE.md)<br>USB smart card reader driver | **QEMU × 3** | — | — | `udi_usbdi` |
| [`udi_uftdi`](drivers/udi_uftdi/udiprops.txt) · [notes](drivers/udi_uftdi/PROVENANCE.md)<br>FTDI FT232BM USB serial driver | **QEMU × 3** | QEMU serial data, line control and unplug | — | `udi_usbdi`, `udi_x_serial` |
| [`udi_uhci`](drivers/udi_uhci/udiprops.txt) · [notes](drivers/udi_uhci/PROVENANCE.md)<br>UHCI USB host controller driver | **QEMU × 3** | Model hub and replug | 901 USB storage path | `udi_usbhc` |
| [`udi_uhid`](drivers/udi_uhid/udiprops.txt) · [notes](drivers/udi_uhid/PROVENANCE.md)<br>USB HID keyboard, mouse and tablet | **QEMU × 3** | Model keyboard and mouse | AC100 mouse wheel in both directions | `udi_usbdi`, `udi_x_input` |
| [`udi_umass`](drivers/udi_umass/udiprops.txt) · [notes](drivers/udi_umass/PROVENANCE.md)<br>USB mass storage (Bulk-Only Transport) | **QEMU × 3** | QEMU USB disk I/O | 901 USB stick and card reader reads | `udi_usbdi` |
| [`udi_umtp`](drivers/udi_umtp/udiprops.txt) · [notes](drivers/udi_umtp/PROVENANCE.md)<br>USB Media Transfer Protocol driver | **QEMU × 3** | — | — | `udi_usbdi` |
| [`udi_usbd`](drivers/udi_usbd/udiprops.txt) · [notes](drivers/udi_usbd/PROVENANCE.md)<br>USB bus driver | **QEMU × 3** | Model hub enumeration and detach | 901 USB storage and AC100 hub and device enumeration | `udi_usbhc`, `udi_usbdi` |
| [`udi_uvc`](drivers/udi_uvc/udiprops.txt) · [notes](drivers/udi_uvc/PROVENANCE.md)<br>USB Video Class camera | **Compile only** | Model YUYV, MJPG and unplug | AC100 [Tegra profile](drivers/udi_uvc/tegra.txt), seven modes listed and 160×120 capture | `udi_usbdi`, `udi_x_video` |
| [`udi_xhci`](drivers/udi_xhci/udiprops.txt) · [notes](drivers/udi_xhci/PROVENANCE.md)<br>xHCI USB 3 host controller driver | **QEMU × 3** | QEMU xHCI and NEC xHCI | — | `udi_usbhc` |

## Display, sound and input

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_aaci`](drivers/udi_aaci/udiprops.txt) · [notes](drivers/udi_aaci/PROVENANCE.md)<br>Arm PL041 AC'97 audio driver | **QEMU qtest** | — | — | `udi_x_audio` |
| [`udi_ac97`](drivers/udi_ac97/udiprops.txt) · [notes](drivers/udi_ac97/PROVENANCE.md)<br>Intel 82801AA AC'97 audio driver | **QEMU × 3** | QEMU playback and capture | — | `udi_x_audio` |
| [`udi_adb`](drivers/udi_adb/udiprops.txt) · [notes](drivers/udi_adb/PROVENANCE.md)<br>Macintosh ADB, clock and power control (6522 VIA with Cuda, PMU or Quadra 800) | **QEMU qtest** | — | — | `udi_x_input`, `udi_x_rtc` |
| [`udi_ati`](drivers/udi_ati/udiprops.txt) · [notes](drivers/udi_ati/PROVENANCE.md)<br>ATI Rage 128 Pro and RV100 display (QEMU ati-vga) | **QEMU × 3** | QEMU display modes, EDID and vertical blank | — | `udi_x_display` |
| [`udi_bcm2835_fb`](drivers/udi_bcm2835_fb/udiprops.txt) · [notes](drivers/udi_bcm2835_fb/PROVENANCE.md)<br>Raspberry Pi VideoCore framebuffer (BCM2835 mailbox) | **QEMU qtest** | QEMU Raspberry Pi framebuffer | — | `udi_x_display` |
| [`udi_bochs_display`](drivers/udi_bochs_display/udiprops.txt) · [notes](drivers/udi_bochs_display/PROVENANCE.md)<br>Bochs DISPI display (QEMU bochs-display, std VGA) | **QEMU × 3** | QEMU display modes | — | `udi_x_display` |
| [`udi_cirrus`](drivers/udi_cirrus/udiprops.txt) · [notes](drivers/udi_cirrus/PROVENANCE.md)<br>Cirrus Logic GD5446 display (QEMU cirrus-vga) | **QEMU × 3** | QEMU display modes | — | `udi_x_display` |
| [`udi_cs4231`](drivers/udi_cs4231/udiprops.txt) · [notes](drivers/udi_cs4231/PROVENANCE.md)<br>Crystal CS4231 audio driver | **QEMU x86-64** | QEMU playback | — | `udi_x_audio` |
| [`udi_es1370`](drivers/udi_es1370/udiprops.txt) · [notes](drivers/udi_es1370/PROVENANCE.md)<br>Ensoniq AudioPCI ES1370 audio driver | **QEMU × 3** | QEMU playback and capture | — | `udi_x_audio` |
| [`udi_exynos_fimd`](drivers/udi_exynos_fimd/udiprops.txt) · [notes](drivers/udi_exynos_fimd/PROVENANCE.md)<br>Samsung Exynos display controller (FIMD) | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_fwfb`](drivers/udi_fwfb/udiprops.txt) · [notes](drivers/udi_fwfb/PROVENANCE.md)<br>Firmware framebuffer display driver | **QEMU × 3** | Framebuffers made by OVMF, AAVMF and SeaBIOS | — | `udi_x_display` |
| [`udi_gma950`](drivers/udi_gma950/udiprops.txt) · [notes](drivers/udi_gma950/PROVENANCE.md)<br>Intel GMA 950 display (945G/GM/GSE) | **Compile only** | Model display modes | 901 internal display | `udi_x_display` |
| [`udi_gpio_keys`](drivers/udi_gpio_keys/udiprops.txt) · [notes](drivers/udi_gpio_keys/PROVENANCE.md)<br>GPIO keys driver | **QEMU qtest** | — | — | `udi_x_input` |
| [`udi_gus`](drivers/udi_gus/udiprops.txt) · [notes](drivers/udi_gus/PROVENANCE.md)<br>Gravis UltraSound audio driver | **QEMU x86-64** | QEMU playback | — | `udi_x_audio` |
| [`udi_hda`](drivers/udi_hda/udiprops.txt) · [notes](drivers/udi_hda/PROVENANCE.md)<br>Intel High Definition Audio driver | **QEMU × 3** | QEMU ICH6 duplex and ICH9 output | — | `udi_x_audio` |
| [`udi_i8042`](drivers/udi_i8042/udiprops.txt) · [notes](drivers/udi_i8042/PROVENANCE.md)<br>PC keyboard controller with PS/2 keyboard and mouse | **QEMU x86-64** | Model PS/2 input | 901 keyboard | `udi_x_input` |
| [`udi_opl2`](drivers/udi_opl2/udiprops.txt) · [notes](drivers/udi_opl2/PROVENANCE.md)<br>Yamaha YM3812 (OPL2) driver | **QEMU x86-64** | QEMU notes in a WAV file | — | — |
| [`udi_pcspk`](drivers/udi_pcspk/udiprops.txt) · [notes](drivers/udi_pcspk/PROVENANCE.md)<br>PC speaker driver | **QEMU x86-64** | QEMU tones in a WAV file | — | — |
| [`udi_pl050`](drivers/udi_pl050/udiprops.txt) · [notes](drivers/udi_pl050/PROVENANCE.md)<br>ARM PrimeCell PS/2 port (PL050) with keyboard or mouse | **QEMU qtest** | — | — | `udi_x_input` |
| [`udi_pl11x`](drivers/udi_pl11x/udiprops.txt) · [notes](drivers/udi_pl11x/PROVENANCE.md)<br>Arm PrimeCell colour LCD controller (PL110, PL111) | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_qxl`](drivers/udi_qxl/udiprops.txt) · [notes](drivers/udi_qxl/PROVENANCE.md)<br>QXL paravirtual display driver | **QEMU x86-64** | QEMU display modes | — | `udi_x_display` |
| [`udi_ramfb`](drivers/udi_ramfb/udiprops.txt) · [notes](drivers/udi_ramfb/PROVENANCE.md)<br>QEMU ramfb display driver | **QEMU × 3** | QEMU ramfb pictures through fw_cfg | — | `udi_x_display` |
| [`udi_sb16`](drivers/udi_sb16/udiprops.txt) · [notes](drivers/udi_sb16/PROVENANCE.md)<br>Sound Blaster 16 audio driver | **QEMU x86-64** | QEMU playback | — | `udi_x_audio` |
| [`udi_sii9022`](drivers/udi_sii9022/udiprops.txt) · [notes](drivers/udi_sii9022/PROVENANCE.md)<br>SiI9022 HDMI transmitter driver | **QEMU qtest** | — | — | — |
| [`udi_sm501`](drivers/udi_sm501/udiprops.txt) · [notes](drivers/udi_sm501/PROVENANCE.md)<br>Silicon Motion SM501 display | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_ssd0303`](drivers/udi_ssd0303/udiprops.txt) · [notes](drivers/udi_ssd0303/PROVENANCE.md)<br>Solomon Systech SSD0303 OLED panel, 96x16 driver | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_ssd0323`](drivers/udi_ssd0323/udiprops.txt) · [notes](drivers/udi_ssd0323/PROVENANCE.md)<br>Solomon Systech SSD0323 OLED panel, 128x64 driver | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_sunfb`](drivers/udi_sunfb/udiprops.txt) · [notes](drivers/udi_sunfb/PROVENANCE.md)<br>Sun TCX, S24 and cgthree frame buffers | **QEMU qtest** | — | — | `udi_x_display` |
| [`udi_uaudio`](drivers/udi_uaudio/udiprops.txt) · [notes](drivers/udi_uaudio/PROVENANCE.md)<br>USB Audio Class 1.0 playback driver | **QEMU × 3** | QEMU playback on xHCI and UHCI | — | `udi_usbdi`, `udi_x_audio` |
| [`udi_vga`](drivers/udi_vga/udiprops.txt) · [notes](drivers/udi_vga/PROVENANCE.md)<br>Memory-mapped VGA without extensions (320x200, 256 colours) | **QEMU qtest** | QEMU mode 13h | — | `udi_x_display` |
| [`udi_via82xx`](drivers/udi_via82xx/udiprops.txt) · [notes](drivers/udi_via82xx/PROVENANCE.md)<br>VIA VT82C686 AC'97 audio driver | **QEMU qtest** | — | — | `udi_x_audio` |
| [`udi_viogpu`](drivers/udi_viogpu/udiprops.txt) · [notes](drivers/udi_viogpu/PROVENANCE.md)<br>virtio GPU 2D display driver | **QEMU × 3** | — | — | `udi_x_display` |
| [`udi_vioinput`](drivers/udi_vioinput/udiprops.txt) · [notes](drivers/udi_vioinput/PROVENANCE.md)<br>virtio input device driver | **QEMU × 3** | QEMU keyboard, mouse and tablet | — | `udi_x_input` |
| [`udi_viosnd`](drivers/udi_viosnd/udiprops.txt) · [notes](drivers/udi_viosnd/PROVENANCE.md)<br>virtio sound driver | **QEMU × 3** | QEMU playback, capture and faults | — | `udi_x_audio` |
| [`udi_vmmouse`](drivers/udi_vmmouse/udiprops.txt) · [notes](drivers/udi_vmmouse/PROVENANCE.md)<br>VMware backdoor mouse driver | **QEMU x86-64** | QEMU vmmouse on vmport | — | `udi_x_input` |
| [`udi_vmsvga`](drivers/udi_vmsvga/udiprops.txt) · [notes](drivers/udi_vmsvga/PROVENANCE.md)<br>VMware SVGA II display driver | **QEMU x86-64** | QEMU display modes | — | `udi_x_display` |

## Platform, serial and time

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_applesmc`](drivers/udi_applesmc/udiprops.txt) · [notes](drivers/udi_applesmc/PROVENANCE.md)<br>Apple System Management Controller driver | **QEMU x86-64** | QEMU key reads | — | — |
| [`udi_aspeed_gpio`](drivers/udi_aspeed_gpio/udiprops.txt) · [notes](drivers/udi_aspeed_gpio/PROVENANCE.md)<br>ASPEED GPIO driver | **QEMU qtest** | — | — | — |
| [`udi_aspeed_hace`](drivers/udi_aspeed_hace/udiprops.txt) · [notes](drivers/udi_aspeed_hace/PROVENANCE.md)<br>ASPEED hash engine driver | **QEMU qtest** | QEMU digests against Python's hashlib | — | — |
| [`udi_aspeed_i2c`](drivers/udi_aspeed_i2c/udiprops.txt) · [notes](drivers/udi_aspeed_i2c/PROVENANCE.md)<br>ASPEED I2C bus driver | **QEMU qtest** | — | — | — |
| [`udi_aspeed_smc`](drivers/udi_aspeed_smc/udiprops.txt) · [notes](drivers/udi_aspeed_smc/PROVENANCE.md)<br>ASPEED FMC and SPI flash controller driver | **QEMU qtest** | QEMU AST2400, AST2500, AST2600 and AST1030 flash controllers | — | — |
| [`udi_aspeed_wdt`](drivers/udi_aspeed_wdt/udiprops.txt) · [notes](drivers/udi_aspeed_wdt/PROVENANCE.md)<br>ASPEED watchdog timer driver | **QEMU qtest** | — | — | `udi_x_wdt` |
| [`udi_bcm2835_aux`](drivers/udi_bcm2835_aux/udiprops.txt) · [notes](drivers/udi_bcm2835_aux/PROVENANCE.md)<br>BCM2835 mini UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_bcm2835_cprman`](drivers/udi_bcm2835_cprman/udiprops.txt) · [notes](drivers/udi_bcm2835_cprman/PROVENANCE.md)<br>BCM2835 clock manager driver | **QEMU qtest** | — | — | `udi_x_clk` |
| [`udi_bcm2835_dma`](drivers/udi_bcm2835_dma/udiprops.txt) · [notes](drivers/udi_bcm2835_dma/PROVENANCE.md)<br>BCM2835 DMA driver | **QEMU qtest** | — | — | — |
| [`udi_bcm2835_gpio`](drivers/udi_bcm2835_gpio/udiprops.txt) · [notes](drivers/udi_bcm2835_gpio/PROVENANCE.md)<br>BCM2835 GPIO driver | **QEMU qtest** | — | — | — |
| [`udi_bcm2835_mphi`](drivers/udi_bcm2835_mphi/udiprops.txt) · [notes](drivers/udi_bcm2835_mphi/PROVENANCE.md)<br>BCM2835 MPHI software interrupt driver | **QEMU qtest** | — | — | — |
| [`udi_bcm2835_rng`](drivers/udi_bcm2835_rng/udiprops.txt) · [notes](drivers/udi_bcm2835_rng/PROVENANCE.md)<br>BCM2835 hardware random number generator driver | **QEMU qtest** | QEMU Raspberry Pi entropy reads | — | — |
| [`udi_bcm2835_systimer`](drivers/udi_bcm2835_systimer/udiprops.txt) · [notes](drivers/udi_bcm2835_systimer/PROVENANCE.md)<br>BCM2835 system timer driver | **QEMU qtest** | — | — | — |
| [`udi_bcm2835_thermal`](drivers/udi_bcm2835_thermal/udiprops.txt) · [notes](drivers/udi_bcm2835_thermal/PROVENANCE.md)<br>BCM2835 temperature sensor driver | **QEMU qtest** | — | — | — |
| [`udi_bcm2835_wdt`](drivers/udi_bcm2835_wdt/udiprops.txt) · [notes](drivers/udi_bcm2835_wdt/PROVENANCE.md)<br>BCM2835 watchdog, reset and power-off driver | **QEMU qtest** | QEMU Raspberry Pi watchdog | — | — |
| [`udi_cadence_ttc`](drivers/udi_cadence_ttc/udiprops.txt) · [notes](drivers/udi_cadence_ttc/PROVENANCE.md)<br>Cadence TTC timer driver | **QEMU qtest** | — | — | — |
| [`udi_cadence_uart`](drivers/udi_cadence_uart/udiprops.txt) · [notes](drivers/udi_cadence_uart/PROVENANCE.md)<br>Cadence UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_cmsdk_timer`](drivers/udi_cmsdk_timer/udiprops.txt) · [notes](drivers/udi_cmsdk_timer/PROVENANCE.md)<br>Arm CMSDK timer driver | **QEMU qtest** | — | — | — |
| [`udi_cmsdk_uart`](drivers/udi_cmsdk_uart/udiprops.txt) · [notes](drivers/udi_cmsdk_uart/PROVENANCE.md)<br>Arm CMSDK UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_cmsdk_wdt`](drivers/udi_cmsdk_wdt/udiprops.txt) · [notes](drivers/udi_cmsdk_wdt/PROVENANCE.md)<br>Arm CMSDK watchdog driver | **QEMU qtest** | — | — | `udi_x_wdt` |
| [`udi_ds1307`](drivers/udi_ds1307/udiprops.txt) · [notes](drivers/udi_ds1307/PROVENANCE.md)<br>I2C real-time clock driver (DS1307, DS1338, M41T80) | **QEMU qtest** | QEMU DS1338 clock reads and settings, M41T80 clock reads | — | `udi_x_rtc` |
| [`udi_ec`](drivers/udi_ec/udiprops.txt)<br>ACPI Embedded Controller transport | **Compile only** | Model ownership and timeouts | 901 temperature and hotkey queries | `udi_x_ec` |
| [`udi_edu`](drivers/udi_edu/udiprops.txt) · [notes](drivers/udi_edu/PROVENANCE.md)<br>QEMU edu teaching device driver | **QEMU × 3** | QEMU factorials and DMA | — | — |
| [`udi_erst`](drivers/udi_erst/udiprops.txt) · [notes](drivers/udi_erst/PROVENANCE.md)<br>ACPI error record store driver | **QEMU × 3** | QEMU error record files | — | — |
| [`udi_fwcfg`](drivers/udi_fwcfg/udiprops.txt) · [notes](drivers/udi_fwcfg/PROVENANCE.md)<br>QEMU fw_cfg device driver | **QEMU × 3** | QEMU fw_cfg, vmcoreinfo and vmgenid | — | — |
| [`udi_ged`](drivers/udi_ged/udiprops.txt) · [notes](drivers/udi_ged/PROVENANCE.md)<br>ACPI Generic Event Device driver | **QEMU × 2** | QEMU power button, memory slots and power-off | — | — |
| [`udi_goldfish_rtc`](drivers/udi_goldfish_rtc/udiprops.txt) · [notes](drivers/udi_goldfish_rtc/PROVENANCE.md)<br>Goldfish virtual platform real-time clock | **QEMU RV64** | QEMU virt time and alarms | — | `udi_x_rtc` |
| [`udi_goldfish_tty`](drivers/udi_goldfish_tty/udiprops.txt) · [notes](drivers/udi_goldfish_tty/PROVENANCE.md)<br>Goldfish virtual platform console | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_highbank_regs`](drivers/udi_highbank_regs/udiprops.txt) · [notes](drivers/udi_highbank_regs/PROVENANCE.md)<br>Calxeda system register driver | **QEMU qtest** | — | — | `udi_x_clk` |
| [`udi_hpet`](drivers/udi_hpet/udiprops.txt) · [notes](drivers/udi_hpet/PROVENANCE.md)<br>High Precision Event Timer driver | **QEMU x86-64** | QEMU one-shot and periodic timers | — | — |
| [`udi_hwmon_i2c`](drivers/udi_hwmon_i2c/udiprops.txt) · [notes](drivers/udi_hwmon_i2c/PROVENANCE.md)<br>I2C sensor driver | **QEMU qtest** | — | — | — |
| [`udi_i2cbus`](drivers/udi_i2cbus/udiprops.txt) · [notes](drivers/udi_i2cbus/PROVENANCE.md)<br>I2C bus driver | **QEMU x86-64** | QEMU EEPROM, sensor and I/O expander on one bus | — | — |
| [`udi_i6300esb`](drivers/udi_i6300esb/udiprops.txt) · [notes](drivers/udi_i6300esb/PROVENANCE.md)<br>Intel 6300ESB watchdog timer driver | **QEMU × 3** | QEMU watchdog expiry and reset | — | `udi_x_wdt` |
| [`udi_i801`](drivers/udi_i801/udiprops.txt) · [notes](drivers/udi_i801/PROVENANCE.md)<br>Intel PIIX4 and ICH9 SMBus controller driver | **QEMU x86-64** | QEMU SMBus EEPROM, BMC and I2C echo | — | — |
| [`udi_i8237`](drivers/udi_i8237/udiprops.txt) · [notes](drivers/udi_i8237/PROVENANCE.md)<br>ISA DMA controller driver | **QEMU x86-64** | QEMU floppy and sound over ISA DMA | — | — |
| [`udi_ib700`](drivers/udi_ib700/udiprops.txt) · [notes](drivers/udi_ib700/PROVENANCE.md)<br>IB700 watchdog timer driver | **QEMU x86-64** | QEMU watchdog expiry and reset | — | `udi_x_wdt` |
| [`udi_imx2_wdt`](drivers/udi_imx2_wdt/udiprops.txt) · [notes](drivers/udi_imx2_wdt/PROVENANCE.md)<br>NXP i.MX watchdog timer driver | **QEMU qtest** | — | — | `udi_x_wdt` |
| [`udi_imx_gpio`](drivers/udi_imx_gpio/udiprops.txt) · [notes](drivers/udi_imx_gpio/PROVENANCE.md)<br>i.MX GPIO driver | **QEMU qtest** | — | — | — |
| [`udi_imx_i2c`](drivers/udi_imx_i2c/udiprops.txt) · [notes](drivers/udi_imx_i2c/PROVENANCE.md)<br>Freescale I2C controller driver | **QEMU qtest** | — | — | — |
| [`udi_imx_spi`](drivers/udi_imx_spi/udiprops.txt) · [notes](drivers/udi_imx_spi/PROVENANCE.md)<br>Freescale/NXP i.MX ECSPI controller driver | **QEMU qtest** | — | — | — |
| [`udi_imx_timer`](drivers/udi_imx_timer/udiprops.txt) · [notes](drivers/udi_imx_timer/PROVENANCE.md)<br>i.MX timer driver | **QEMU qtest** | — | — | — |
| [`udi_imx_uart`](drivers/udi_imx_uart/udiprops.txt) · [notes](drivers/udi_imx_uart/PROVENANCE.md)<br>Freescale/NXP i.MX UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_integrator_timer`](drivers/udi_integrator_timer/udiprops.txt) · [notes](drivers/udi_integrator_timer/PROVENANCE.md)<br>Arm Integrator/CP timer driver | **QEMU qtest** | — | — | — |
| [`udi_iommu`](drivers/udi_iommu/udiprops.txt) · [notes](drivers/udi_iommu/PROVENANCE.md)<br>Intel VT-d and AMD-Vi IOMMU driver | **QEMU qtest** | QEMU address translation for PCs | — | — |
| [`udi_ipmi`](drivers/udi_ipmi/udiprops.txt) · [notes](drivers/udi_ipmi/PROVENANCE.md)<br>IPMI system interface driver | **QEMU x86-64** | — | — | — |
| [`udi_ipoctal`](drivers/udi_ipoctal/udiprops.txt) · [notes](drivers/udi_ipoctal/PROVENANCE.md)<br>IP-Octal 232 serial ports on a TPCI200 carrier | **QEMU × 3** | QEMU TPCI200 with four modules | — | `udi_x_serial` |
| [`udi_itco`](drivers/udi_itco/udiprops.txt) · [notes](drivers/udi_itco/PROVENANCE.md)<br>Intel ICH9 TCO watchdog | **QEMU x86-64** | QEMU q35 watchdog expiry and reset | — | `udi_x_wdt` |
| [`udi_ivshmem`](drivers/udi_ivshmem/udiprops.txt) · [notes](drivers/udi_ivshmem/PROVENANCE.md)<br>Inter-VM shared memory driver | **QEMU × 3** | Shared memory and doorbells between QEMU and a host peer | — | — |
| [`udi_ls7a_rtc`](drivers/udi_ls7a_rtc/udiprops.txt) · [notes](drivers/udi_ls7a_rtc/PROVENANCE.md)<br>Loongson LS7A real-time clock | **QEMU qtest** | — | — | `udi_x_rtc` |
| [`udi_m48t59`](drivers/udi_m48t59/udiprops.txt) · [notes](drivers/udi_m48t59/PROVENANCE.md)<br>M48T59, M48T08 and DS1225Y driver | **QEMU qtest** | — | — | `udi_x_rtc` |
| [`udi_macio_misc`](drivers/udi_macio_misc/udiprops.txt) · [notes](drivers/udi_macio_misc/PROVENANCE.md)<br>Apple mac-io GPIO and NVRAM driver | **QEMU qtest** | — | — | — |
| [`udi_mcf_sdramc`](drivers/udi_mcf_sdramc/udiprops.txt) · [notes](drivers/udi_mcf_sdramc/PROVENANCE.md)<br>ColdFire SDRAM controller | **QEMU qtest** | — | — | — |
| [`udi_mcf_timer`](drivers/udi_mcf_timer/udiprops.txt) · [notes](drivers/udi_mcf_timer/PROVENANCE.md)<br>ColdFire timer driver | **QEMU qtest** | — | — | — |
| [`udi_mcf_uart`](drivers/udi_mcf_uart/udiprops.txt) · [notes](drivers/udi_mcf_uart/PROVENANCE.md)<br>ColdFire UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_mv64xxx_i2c`](drivers/udi_mv64xxx_i2c/udiprops.txt) · [notes](drivers/udi_mv64xxx_i2c/PROVENANCE.md)<br>Allwinner I2C controller driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_gpio`](drivers/udi_nrf51_gpio/udiprops.txt) · [notes](drivers/udi_nrf51_gpio/PROVENANCE.md)<br>nRF51 GPIO driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_nvmc`](drivers/udi_nrf51_nvmc/udiprops.txt) · [notes](drivers/udi_nrf51_nvmc/PROVENANCE.md)<br>nRF51 flash memory driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_rng`](drivers/udi_nrf51_rng/udiprops.txt) · [notes](drivers/udi_nrf51_rng/PROVENANCE.md)<br>nRF51 random number generator driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_timer`](drivers/udi_nrf51_timer/udiprops.txt) · [notes](drivers/udi_nrf51_timer/PROVENANCE.md)<br>nRF51 timer driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_twi`](drivers/udi_nrf51_twi/udiprops.txt) · [notes](drivers/udi_nrf51_twi/PROVENANCE.md)<br>nRF51 I2C driver | **QEMU qtest** | — | — | — |
| [`udi_nrf51_uart`](drivers/udi_nrf51_uart/udiprops.txt) · [notes](drivers/udi_nrf51_uart/PROVENANCE.md)<br>nRF51 UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_opentitan_spi`](drivers/udi_opentitan_spi/udiprops.txt) · [notes](drivers/udi_opentitan_spi/PROVENANCE.md)<br>OpenTitan SPI host | **QEMU qtest** | — | — | — |
| [`udi_opentitan_timer`](drivers/udi_opentitan_timer/udiprops.txt) · [notes](drivers/udi_opentitan_timer/PROVENANCE.md)<br>OpenTitan timer | **QEMU qtest** | — | — | — |
| [`udi_opentitan_uart`](drivers/udi_opentitan_uart/udiprops.txt) · [notes](drivers/udi_opentitan_uart/PROVENANCE.md)<br>OpenTitan UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_parport`](drivers/udi_parport/udiprops.txt) · [notes](drivers/udi_parport/PROVENANCE.md)<br>PC parallel port driver | **QEMU x86-64** | QEMU printer output on three ports | — | — |
| [`udi_pca954x`](drivers/udi_pca954x/udiprops.txt) · [notes](drivers/udi_pca954x/PROVENANCE.md)<br>PCA954x I2C multiplexer driver | **QEMU qtest** | — | — | — |
| [`udi_pca95xx`](drivers/udi_pca95xx/udiprops.txt) · [notes](drivers/udi_pca95xx/PROVENANCE.md)<br>MAX7310 and PCA9552 I/O expander driver | **QEMU qtest** | — | — | — |
| [`udi_pcmisc`](drivers/udi_pcmisc/udiprops.txt) · [notes](drivers/udi_pcmisc/PROVENANCE.md)<br>PC debug port, exit port and system control port driver | **QEMU x86-64** | QEMU debug, exit and reset ports | — | — |
| [`udi_pl011`](drivers/udi_pl011/udiprops.txt) · [notes](drivers/udi_pl011/PROVENANCE.md)<br>ARM PrimeCell UART (PL011) | **QEMU AArch64** | QEMU Arm virt live unbind | — | `udi_x_serial` |
| [`udi_pl022`](drivers/udi_pl022/udiprops.txt) · [notes](drivers/udi_pl022/PROVENANCE.md)<br>Arm PL022 SPI controller driver | **QEMU qtest** | QEMU SPI SD card, flash and OLED display | — | — |
| [`udi_pl031`](drivers/udi_pl031/udiprops.txt) · [notes](drivers/udi_pl031/PROVENANCE.md)<br>Arm PrimeCell real-time clock (PL031) | **QEMU AArch64** | QEMU virt time and alarms | — | `udi_x_rtc` |
| [`udi_pl061`](drivers/udi_pl061/udiprops.txt) · [notes](drivers/udi_pl061/PROVENANCE.md)<br>PL061 GPIO driver | **QEMU AArch64** | QEMU PL061 pins, edges and power switch | — | — |
| [`udi_pl08x`](drivers/udi_pl08x/udiprops.txt) · [notes](drivers/udi_pl08x/PROVENANCE.md)<br>Arm PL080/PL081 DMA controller driver | **QEMU qtest** | — | — | — |
| [`udi_pmbus`](drivers/udi_pmbus/udiprops.txt) · [notes](drivers/udi_pmbus/PROVENANCE.md)<br>PMBus power monitor driver | **QEMU qtest** | — | — | — |
| [`udi_ppc_soc`](drivers/udi_ppc_soc/udiprops.txt) · [notes](drivers/udi_ppc_soc/PROVENANCE.md)<br>PowerPC on-chip GPIO, I2C and timer driver | **QEMU qtest** | — | — | — |
| [`udi_pvpanic`](drivers/udi_pvpanic/udiprops.txt) · [notes](drivers/udi_pvpanic/PROVENANCE.md)<br>QEMU pvpanic device driver | **QEMU × 3** | QEMU guest panic events | — | — |
| [`udi_qtestdev`](drivers/udi_qtestdev/udiprops.txt) · [notes](drivers/udi_qtestdev/PROVENANCE.md)<br>QEMU test device driver | **QEMU × 3** | QEMU registers, memory, IRQ | — | — |
| [`udi_r2d_fpga`](drivers/udi_r2d_fpga/udiprops.txt) · [notes](drivers/udi_r2d_fpga/PROVENANCE.md)<br>R2D-PLUS board register driver | **QEMU qtest** | — | — | — |
| [`udi_resnull`](drivers/udi_resnull/udiprops.txt)<br>Resources-already-on clock and reset provider | **Compile only** | QEMU Orange Pi with resources already enabled | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_rtc`](drivers/udi_rtc/udiprops.txt) · [notes](drivers/udi_rtc/PROVENANCE.md)<br>PC real-time clock (MC146818A) | **QEMU x86-64** | Model CMOS time and alarm | — | `udi_x_rtc` |
| [`udi_samsung_uart`](drivers/udi_samsung_uart/udiprops.txt) · [notes](drivers/udi_samsung_uart/PROVENANCE.md)<br>Samsung UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_sbsa_gwdt`](drivers/udi_sbsa_gwdt/udiprops.txt) · [notes](drivers/udi_sbsa_gwdt/PROVENANCE.md)<br>Arm SBSA Generic Watchdog driver | **QEMU qtest** | — | — | `udi_x_wdt` |
| [`udi_sh_sci`](drivers/udi_sh_sci/udiprops.txt) · [notes](drivers/udi_sh_sci/PROVENANCE.md)<br>SuperH SCIF | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_sh_tmu`](drivers/udi_sh_tmu/udiprops.txt) · [notes](drivers/udi_sh_tmu/PROVENANCE.md)<br>SuperH TMU driver | **QEMU qtest** | — | — | — |
| [`udi_shakti_uart`](drivers/udi_shakti_uart/udiprops.txt) · [notes](drivers/udi_shakti_uart/PROVENANCE.md)<br>SHAKTI UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_sifive_gpio`](drivers/udi_sifive_gpio/udiprops.txt) · [notes](drivers/udi_sifive_gpio/PROVENANCE.md)<br>SiFive GPIO driver | **QEMU qtest** | — | — | — |
| [`udi_sifive_otp`](drivers/udi_sifive_otp/udiprops.txt) · [notes](drivers/udi_sifive_otp/PROVENANCE.md)<br>SiFive OTP memory driver | **QEMU qtest** | — | — | — |
| [`udi_sifive_pdma`](drivers/udi_sifive_pdma/udiprops.txt) · [notes](drivers/udi_sifive_pdma/PROVENANCE.md)<br>SiFive PDMA driver | **QEMU qtest** | — | — | — |
| [`udi_sifive_prci`](drivers/udi_sifive_prci/udiprops.txt) · [notes](drivers/udi_sifive_prci/PROVENANCE.md)<br>SiFive clock and reset driver | **QEMU qtest** | — | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_sifive_pwm`](drivers/udi_sifive_pwm/udiprops.txt) · [notes](drivers/udi_sifive_pwm/PROVENANCE.md)<br>SiFive PWM driver | **QEMU qtest** | — | — | — |
| [`udi_sifive_spi`](drivers/udi_sifive_spi/udiprops.txt) · [notes](drivers/udi_sifive_spi/PROVENANCE.md)<br>SiFive SPI controller driver | **QEMU qtest** | — | — | — |
| [`udi_sifive_uart`](drivers/udi_sifive_uart/udiprops.txt) · [notes](drivers/udi_sifive_uart/PROVENANCE.md)<br>SiFive UART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_sifive_wdt`](drivers/udi_sifive_wdt/udiprops.txt) · [notes](drivers/udi_sifive_wdt/PROVENANCE.md)<br>SiFive watchdog driver | **QEMU qtest** | — | — | `udi_x_wdt` |
| [`udi_smmuv3`](drivers/udi_smmuv3/udiprops.txt) · [notes](drivers/udi_smmuv3/PROVENANCE.md)<br>Arm SMMUv3 driver | **QEMU qtest** | QEMU address translation | — | — |
| [`udi_sp804`](drivers/udi_sp804/udiprops.txt) · [notes](drivers/udi_sp804/PROVENANCE.md)<br>Arm SP804 timer driver | **QEMU qtest** | — | — | — |
| [`udi_sse_counter`](drivers/udi_sse_counter/udiprops.txt) · [notes](drivers/udi_sse_counter/PROVENANCE.md)<br>Arm SSE system counter driver | **QEMU qtest** | — | — | — |
| [`udi_sse_timer`](drivers/udi_sse_timer/udiprops.txt) · [notes](drivers/udi_sse_timer/PROVENANCE.md)<br>Arm SSE system timer driver | **QEMU qtest** | — | — | — |
| [`udi_ssif`](drivers/udi_ssif/udiprops.txt) · [notes](drivers/udi_ssif/PROVENANCE.md)<br>IPMI SMBus system interface driver | **QEMU x86-64** | — | — | — |
| [`udi_stellaris_adc`](drivers/udi_stellaris_adc/udiprops.txt) · [notes](drivers/udi_stellaris_adc/PROVENANCE.md)<br>Stellaris ADC driver | **QEMU qtest** | — | — | — |
| [`udi_stellaris_gptm`](drivers/udi_stellaris_gptm/udiprops.txt) · [notes](drivers/udi_stellaris_gptm/PROVENANCE.md)<br>Stellaris timer driver | **QEMU qtest** | — | — | — |
| [`udi_stellaris_i2c`](drivers/udi_stellaris_i2c/udiprops.txt) · [notes](drivers/udi_stellaris_i2c/PROVENANCE.md)<br>Stellaris I2C driver | **QEMU qtest** | — | — | — |
| [`udi_stellaris_sysctl`](drivers/udi_stellaris_sysctl/udiprops.txt) · [notes](drivers/udi_stellaris_sysctl/PROVENANCE.md)<br>Stellaris clock and reset driver | **QEMU qtest** | — | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_stm32_periph`](drivers/udi_stm32_periph/udiprops.txt) · [notes](drivers/udi_stm32_periph/PROVENANCE.md)<br>STM32 SPI, ADC, timer and external interrupt driver | **QEMU qtest** | QEMU STM32F2 and F4 SPI flash, ADC, timers and external interrupts | — | — |
| [`udi_stm32_usart`](drivers/udi_stm32_usart/udiprops.txt) · [notes](drivers/udi_stm32_usart/PROVENANCE.md)<br>STM32 USART | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_sun4m`](drivers/udi_sun4m/udiprops.txt) · [notes](drivers/udi_sun4m/PROVENANCE.md)<br>Sun sun4m system device driver | **QEMU qtest** | — | — | — |
| [`udi_sun8i_ccu`](drivers/udi_sun8i_ccu/udiprops.txt) · [notes](drivers/udi_sun8i_ccu/PROVENANCE.md)<br>Allwinner H3/R40/A10 clock control unit (clocks and resets) | **QEMU qtest** | QEMU Orange Pi clocks and resets | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_sunxi_rtc`](drivers/udi_sunxi_rtc/udiprops.txt) · [notes](drivers/udi_sunxi_rtc/PROVENANCE.md)<br>Allwinner A10/A31/H3 real-time clock | **QEMU qtest** | QEMU H3 clock reads | — | `udi_x_rtc` |
| [`udi_sunxi_sysreg`](drivers/udi_sunxi_sysreg/udiprops.txt) · [notes](drivers/udi_sunxi_sysreg/PROVENANCE.md)<br>Allwinner system register driver | **QEMU qtest** | — | — | — |
| [`udi_sunxi_timer`](drivers/udi_sunxi_timer/udiprops.txt) · [notes](drivers/udi_sunxi_timer/PROVENANCE.md)<br>Allwinner timer driver | **QEMU qtest** | — | — | — |
| [`udi_sunxi_wdt`](drivers/udi_sunxi_wdt/udiprops.txt) · [notes](drivers/udi_sunxi_wdt/PROVENANCE.md)<br>Allwinner A10/A31/H3 watchdog | **QEMU qtest** | QEMU H3 watchdog reset | — | `udi_x_wdt` |
| [`udi_syscon_power`](drivers/udi_syscon_power/udiprops.txt) · [notes](drivers/udi_syscon_power/PROVENANCE.md)<br>Power-off and reset register driver | **QEMU RV64** | QEMU power-off and reset registers | — | — |
| [`udi_tpm`](drivers/udi_tpm/udiprops.txt) · [notes](drivers/udi_tpm/PROVENANCE.md)<br>Trusted Platform Module driver | **QEMU × 2** | QEMU TIS and CRB with swtpm | — | — |
| [`udi_tpm_i2c`](drivers/udi_tpm_i2c/udiprops.txt) · [notes](drivers/udi_tpm_i2c/PROVENANCE.md)<br>Trusted Platform Module on I2C driver | **QEMU qtest** | QEMU tpm-tis-i2c with swtpm | — | — |
| [`udi_uart16550`](drivers/udi_uart16550/udiprops.txt) · [notes](drivers/udi_uart16550/PROVENANCE.md)<br>PC serial port (16550 family) | **QEMU × 3** | Model UART I/O | — | `udi_x_serial` |
| [`udi_uartlite`](drivers/udi_uartlite/udiprops.txt) · [notes](drivers/udi_uartlite/PROVENANCE.md)<br>Xilinx UART Lite | **QEMU qtest** | — | — | `udi_x_serial` |
| [`udi_versal_usb2`](drivers/udi_versal_usb2/udiprops.txt) · [notes](drivers/udi_versal_usb2/PROVENANCE.md)<br>Versal USB 2.0 wrapper driver | **QEMU qtest** | — | — | — |
| [`udi_versatile_i2c`](drivers/udi_versatile_i2c/udiprops.txt) · [notes](drivers/udi_versatile_i2c/PROVENANCE.md)<br>Arm Versatile I2C driver | **QEMU qtest** | — | — | — |
| [`udi_versatile_sysreg`](drivers/udi_versatile_sysreg/udiprops.txt) · [notes](drivers/udi_versatile_sysreg/PROVENANCE.md)<br>Arm board system registers driver | **QEMU qtest** | — | — | — |
| [`udi_vioballoon`](drivers/udi_vioballoon/udiprops.txt) · [notes](drivers/udi_vioballoon/PROVENANCE.md)<br>virtio memory balloon driver | **QEMU × 3** | QEMU inflate, deflate and statistics | — | — |
| [`udi_viocrypto`](drivers/udi_viocrypto/udiprops.txt) · [notes](drivers/udi_viocrypto/PROVENANCE.md)<br>virtio crypto device driver | **QEMU × 3** | QEMU AES-CBC against NIST and OpenSSL | — | — |
| [`udi_vioiommu`](drivers/udi_vioiommu/udiprops.txt) · [notes](drivers/udi_vioiommu/PROVENANCE.md)<br>virtio IOMMU driver | **QEMU × 2** | QEMU address translation | — | — |
| [`udi_viomem`](drivers/udi_viomem/udiprops.txt) · [notes](drivers/udi_viomem/PROVENANCE.md)<br>virtio memory device driver | **QEMU × 2** | QEMU virtio-mem plug and unplug | — | — |
| [`udi_viorng`](drivers/udi_viorng/udiprops.txt)<br>virtio entropy device driver | **QEMU × 3** | QEMU entropy reads | — | — |
| [`udi_vioserial`](drivers/udi_vioserial/udiprops.txt) · [notes](drivers/udi_vioserial/PROVENANCE.md)<br>virtio console device driver | **QEMU × 3** | — | — | `udi_x_serial` |
| [`udi_xilinx_spi`](drivers/udi_xilinx_spi/udiprops.txt) · [notes](drivers/udi_xilinx_spi/PROVENANCE.md)<br>Xilinx SPI controller driver | **QEMU qtest** | — | — | — |
| [`udi_xps_timer`](drivers/udi_xps_timer/udiprops.txt) · [notes](drivers/udi_xps_timer/PROVENANCE.md)<br>Xilinx timer driver | **QEMU qtest** | — | — | — |
| [`udi_xtfpga`](drivers/udi_xtfpga/udiprops.txt) · [notes](drivers/udi_xtfpga/PROVENANCE.md)<br>Xtensa FPGA board registers driver | **QEMU qtest** | — | — | `udi_x_clk` |
| [`udi_z8530`](drivers/udi_z8530/udiprops.txt) · [notes](drivers/udi_z8530/PROVENANCE.md)<br>Zilog Z8530 serial controller | **QEMU qtest** | — | — | `udi_x_serial`, `udi_x_input` |
| [`udi_zynq_qspi`](drivers/udi_zynq_qspi/udiprops.txt) · [notes](drivers/udi_zynq_qspi/PROVENANCE.md)<br>Zynq and Versal SPI and flash controller driver | **QEMU qtest** | QEMU Cadence SPI, Zynq QSPI, ZynqMP GQSPI and Versal OSPI with CSU DMA | — | — |
| [`udi_zynq_slcr`](drivers/udi_zynq_slcr/udiprops.txt) · [notes](drivers/udi_zynq_slcr/PROVENANCE.md)<br>Zynq-7000 clock, reset and power driver | **QEMU qtest** | — | — | `udi_x_clk`, `udi_x_reset` |
| [`udi_zynq_xadc`](drivers/udi_zynq_xadc/udiprops.txt) · [notes](drivers/udi_zynq_xadc/PROVENANCE.md)<br>Zynq-7000 temperature and voltage sensor driver | **QEMU qtest** | — | — | — |
| [`udi_zynqmp_dma`](drivers/udi_zynqmp_dma/udiprops.txt) · [notes](drivers/udi_zynqmp_dma/PROVENANCE.md)<br>ZynqMP DMA driver | **QEMU qtest** | — | — | — |
| [`udi_zynqmp_rtc`](drivers/udi_zynqmp_rtc/udiprops.txt) · [notes](drivers/udi_zynqmp_rtc/PROVENANCE.md)<br>Zynq UltraScale+ and Versal real-time clock | **QEMU qtest** | — | — | `udi_x_rtc` |

## AC100 development packages

| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |
|---|---|---|---|---|
| [`udi_f3307`](drivers/udi_f3307/udiprops.txt) · [notes](drivers/udi_f3307/PROVENANCE.md)<br>Ericsson F3307 ACM and device management channels | **UDI fixture** | Model ACM and WDM transfers | — | `udi_usbdi` |
| [`udi_nvec`](drivers/udi_nvec/udiprops.txt) · [notes](drivers/udi_nvec/PROVENANCE.md)<br>Tegra20 NVEC input and power | **Component only (core and adapter)** | Model keyboard, touch and power | AC100 keyboard | `udi_x_input` |
| [`udi_ramoops`](drivers/udi_ramoops/udiprops.txt) · [notes](drivers/udi_ramoops/PROVENANCE.md)<br>Paz00 persistent log reader | **UDI fixture** | Model ring ordering and bounds | — | — |
| [`udi_rt3070usb`](drivers/udi_rt3070usb/udiprops.txt) · [notes](drivers/udi_rt3070usb/PROVENANCE.md)<br>RT3070 USB firmware and calibration | **Component only (frame codec)** | Model association and Ethernet echo | AC100 station profile, WPA2, DHCP and ping. **Link lost after 1–2 min** | `udi_usbdi`, `udi_x_wlan` |
| [`udi_tegra_dc`](drivers/udi_tegra_dc/udiprops.txt) · [notes](drivers/udi_tegra_dc/PROVENANCE.md)<br>Tegra20 inherited LCD scanout | **Component only (scanout)** | Model scanout binding and mapping refusal | AC100 inherited LCD scanout | `udi_x_display` |
| [`udi_tegra_i2c`](drivers/udi_tegra_i2c/udiprops.txt) · [notes](drivers/udi_tegra_i2c/PROVENANCE.md)<br>Paz00 DVC RTC and temperature | **UDI fixture** | Model codec ID and DVC sensor faults | AC100 ALC5632 codec ID via [normal I²C](drivers/udi_tegra_i2c/normal.txt) | `udi_x_rtc` |
| [`udi_tegra_pwm`](drivers/udi_tegra_pwm/udiprops.txt) · [notes](drivers/udi_tegra_pwm/PROVENANCE.md)<br>Paz00 inherited PWM backlight | **UDI fixture** | Model duty readback and restore | — | — |
| [`udi_tegra_rtc`](drivers/udi_tegra_rtc/udiprops.txt) · [notes](drivers/udi_tegra_rtc/PROVENANCE.md)<br>Tegra20 real-time clock | **UDI fixture** | Model latch order and invalid samples | AC100 clock read | `udi_x_rtc` |

## Drop-in test groups

Each directory under `host/minikernel/groups/` is one test. Its README lists
the checks. Run it with `make check-NAME`, or `-rv64` or `-arm64` appended.

| Test | Architectures | Packages |
|---|---|---|
| [`ac97`](host/minikernel/groups/ac97/README.md) | x86-64, RV64, AArch64 | `udi_ac97` |
| [`acpi-erst`](host/minikernel/groups/acpi-erst/README.md) | x86-64, RV64, AArch64 | `udi_erst` |
| [`acpi-erst-busy`](host/minikernel/groups/acpi-erst-busy/README.md) | x86-64, RV64, AArch64 | `udi_erst` |
| [`acpi-ged`](host/minikernel/groups/acpi-ged/README.md) | x86-64, AArch64 | `udi_ged` |
| [`adlib`](host/minikernel/groups/adlib/README.md) | x86-64 | `udi_opl2` |
| [`ahci-cf`](host/minikernel/groups/ahci-cf/README.md) | x86-64, RV64, AArch64 | `udi_ahci` |
| [`applesmc`](host/minikernel/groups/applesmc/README.md) | x86-64 | `udi_applesmc` |
| [`ata-isa`](host/minikernel/groups/ata-isa/README.md) | x86-64 | `udi_ata` |
| [`ata-pci`](host/minikernel/groups/ata-pci/README.md) | x86-64 | `udi_ata` |
| [`ati-vga`](host/minikernel/groups/ati-vga/README.md) | x86-64, RV64, AArch64 | `udi_ati` |
| [`bochs-vga`](host/minikernel/groups/bochs-vga/README.md) | x86-64, RV64, AArch64 | `udi_bochs_display` |
| [`can-sja1000`](host/minikernel/groups/can-sja1000/README.md) | x86-64, RV64, AArch64 | `udi_sja1000` |
| [`cfi-flash`](host/minikernel/groups/cfi-flash/README.md) | RV64, AArch64 | `udi_cfiflash` |
| [`cirrus`](host/minikernel/groups/cirrus/README.md) | x86-64, RV64, AArch64 | `udi_cirrus` |
| [`cs4231`](host/minikernel/groups/cs4231/README.md) | x86-64 | `udi_cs4231` |
| [`ctucan`](host/minikernel/groups/ctucan/README.md) | x86-64, RV64, AArch64 | `udi_ctucan` |
| [`cxlmem`](host/minikernel/groups/cxlmem/README.md) | x86-64, AArch64 | `udi_cxlmem` |
| [`cxlmem-faults`](host/minikernel/groups/cxlmem-faults/README.md) | x86-64, AArch64 | `udi_cxlmem` |
| [`cxlmem-window`](host/minikernel/groups/cxlmem-window/README.md) | x86-64 | `udi_cxlmem` |
| [`edu`](host/minikernel/groups/edu/README.md) | x86-64, RV64, AArch64 | `udi_edu` |
| [`ehci`](host/minikernel/groups/ehci/README.md) | x86-64, RV64, AArch64 | `udi_ehci`, `udi_uhci` |
| [`em-variants`](host/minikernel/groups/em-variants/README.md) | x86-64, RV64, AArch64 | `udi_em` |
| [`es1370`](host/minikernel/groups/es1370/README.md) | x86-64, RV64, AArch64 | `udi_es1370` |
| [`esp`](host/minikernel/groups/esp/README.md) | x86-64, RV64, AArch64 | `udi_esp` |
| [`fdc`](host/minikernel/groups/fdc/README.md) | x86-64 | `udi_fdc` |
| [`fwcfg`](host/minikernel/groups/fwcfg/README.md) | x86-64, RV64, AArch64 | `udi_fwcfg` |
| [`fwcfg-fault`](host/minikernel/groups/fwcfg-fault/README.md) | x86-64, RV64, AArch64 | `udi_fwcfg` |
| [`fwcfg-move`](host/minikernel/groups/fwcfg-move/README.md) | x86-64, AArch64 | `udi_fwcfg` |
| [`fwfb`](host/minikernel/groups/fwfb/README.md) | x86-64, RV64, AArch64 | `udi_fwfb` |
| [`goldfish-rtc`](host/minikernel/groups/goldfish-rtc/README.md) | RV64 | `udi_goldfish_rtc` |
| [`gus`](host/minikernel/groups/gus/README.md) | x86-64 | `udi_gus` |
| [`hda-codecs`](host/minikernel/groups/hda-codecs/README.md) | x86-64, RV64, AArch64 | `udi_hda` |
| [`hpet`](host/minikernel/groups/hpet/README.md) | x86-64 | `udi_hpet` |
| [`i6300esb`](host/minikernel/groups/i6300esb/README.md) | x86-64, RV64, AArch64 | `udi_i6300esb` |
| [`i8237`](host/minikernel/groups/i8237/README.md) | x86-64 | `udi_i8237` |
| [`i8255x`](host/minikernel/groups/i8255x/README.md) | x86-64, RV64, AArch64 | `udi_i8255x` |
| [`ib700`](host/minikernel/groups/ib700/README.md) | x86-64 | `udi_ib700` |
| [`ich9-tco`](host/minikernel/groups/ich9-tco/README.md) | x86-64 | `udi_itco` |
| [`igb`](host/minikernel/groups/igb/README.md) | x86-64, RV64, AArch64 | `udi_igb` |
| [`ipmi-isa`](host/minikernel/groups/ipmi-isa/README.md) | x86-64 | `udi_ipmi` |
| [`ipmi-pci`](host/minikernel/groups/ipmi-pci/README.md) | x86-64 | `udi_ipmi` |
| [`ipmi-ssif`](host/minikernel/groups/ipmi-ssif/README.md) | x86-64 | `udi_i2cbus`, `udi_ssif` |
| [`ipoctal`](host/minikernel/groups/ipoctal/README.md) | x86-64, RV64, AArch64 | `udi_ipoctal` |
| [`isa-dma`](host/minikernel/groups/isa-dma/README.md) | x86-64 | None |
| [`isa-uart`](host/minikernel/groups/isa-uart/README.md) | x86-64 | `udi_uart16550` |
| [`ivshmem`](host/minikernel/groups/ivshmem/README.md) | x86-64, RV64, AArch64 | `udi_ivshmem` |
| [`lsi53c8xx`](host/minikernel/groups/lsi53c8xx/README.md) | x86-64, RV64, AArch64 | `udi_lsi53c8xx` |
| [`megasas`](host/minikernel/groups/megasas/README.md) | x86-64, RV64, AArch64 | `udi_megasas` |
| [`mptsas`](host/minikernel/groups/mptsas/README.md) | x86-64, RV64, AArch64 | `udi_mptsas` |
| [`ne2k`](host/minikernel/groups/ne2k/README.md) | x86-64, RV64, AArch64 | [`ne2000`](third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt) |
| [`ne2k-isa`](host/minikernel/groups/ne2k-isa/README.md) | x86-64 | [`ne2000`](third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt) |
| [`nvdimm`](host/minikernel/groups/nvdimm/README.md) | x86-64, AArch64 | `udi_nvdimm` |
| [`parport`](host/minikernel/groups/parport/README.md) | x86-64 | `udi_parport` |
| [`pc-testdev`](host/minikernel/groups/pc-testdev/README.md) | x86-64 | `udi_qtestdev` |
| [`pcmisc`](host/minikernel/groups/pcmisc/README.md) | x86-64 | `udi_pcmisc` |
| [`pcnet`](host/minikernel/groups/pcnet/README.md) | x86-64, RV64, AArch64 | `udi_pcnet` |
| [`pcspk`](host/minikernel/groups/pcspk/README.md) | x86-64 | `udi_pcspk` |
| [`pl031`](host/minikernel/groups/pl031/README.md) | AArch64 | `udi_pl031` |
| [`pl061`](host/minikernel/groups/pl061/README.md) | AArch64 | `udi_pl061` |
| [`plat-ns16550`](host/minikernel/groups/plat-ns16550/README.md) | RV64 | `udi_uart16550` |
| [`plat-pl011`](host/minikernel/groups/plat-pl011/README.md) | AArch64 | `udi_pl011` |
| [`plat-pl011-secure`](host/minikernel/groups/plat-pl011-secure/README.md) | AArch64 | `udi_pl011` |
| [`plat-tpm`](host/minikernel/groups/plat-tpm/README.md) | RV64, AArch64 | `udi_tpm` |
| [`pvpanic`](host/minikernel/groups/pvpanic/README.md) | x86-64, RV64, AArch64 | `udi_pvpanic` |
| [`pvscsi`](host/minikernel/groups/pvscsi/README.md) | x86-64, RV64, AArch64 | `udi_pvscsi` |
| [`qxl`](host/minikernel/groups/qxl/README.md) | x86-64 | `udi_qxl` |
| [`ramfb`](host/minikernel/groups/ramfb/README.md) | x86-64, RV64, AArch64 | `udi_ramfb` |
| [`ramfb-fault`](host/minikernel/groups/ramfb-fault/README.md) | x86-64, RV64, AArch64 | `udi_ramfb` |
| [`rocker`](host/minikernel/groups/rocker/README.md) | x86-64, RV64, AArch64 | `udi_rocker` |
| [`rtl8139`](host/minikernel/groups/rtl8139/README.md) | x86-64, RV64, AArch64 | `udi_rtl8139` |
| [`sb16`](host/minikernel/groups/sb16/README.md) | x86-64 | `udi_sb16` |
| [`smbus-pc`](host/minikernel/groups/smbus-pc/README.md) | x86-64 | `udi_i801` |
| [`smbus-pc-timeout`](host/minikernel/groups/smbus-pc-timeout/README.md) | x86-64 | `udi_i801` |
| [`sr`](host/minikernel/groups/sr/README.md) | x86-64, RV64, AArch64 | `udi_sr`, `udi_vioscsi` |
| [`syscon-power`](host/minikernel/groups/syscon-power/README.md) | RV64 | `udi_syscon_power` |
| [`testdevs`](host/minikernel/groups/testdevs/README.md) | x86-64, RV64, AArch64 | `udi_qtestdev` |
| [`tpm-crb`](host/minikernel/groups/tpm-crb/README.md) | x86-64 | `udi_tpm` |
| [`tpm-tis`](host/minikernel/groups/tpm-tis/README.md) | x86-64 | `udi_tpm` |
| [`tulip`](host/minikernel/groups/tulip/README.md) | x86-64, RV64, AArch64 | [`shrkudi`](udiref-2001-09-30/driver/shrkudi/udiprops.txt) |
| [`uart16550-multi`](host/minikernel/groups/uart16550-multi/README.md) | x86-64, RV64, AArch64 | `udi_uart16550` |
| [`uccid`](host/minikernel/groups/uccid/README.md) | x86-64, RV64, AArch64 | `udi_uccid` |
| [`ufs`](host/minikernel/groups/ufs/README.md) | x86-64, RV64, AArch64 | `udi_ufs` |
| [`uftdi`](host/minikernel/groups/uftdi/README.md) | x86-64, RV64, AArch64 | `udi_uftdi` |
| [`uhci`](host/minikernel/groups/uhci/README.md) | x86-64, RV64, AArch64 | `udi_uhci` |
| [`umtp`](host/minikernel/groups/umtp/README.md) | x86-64, RV64, AArch64 | `udi_umtp` |
| [`usb-audio`](host/minikernel/groups/usb-audio/README.md) | x86-64, RV64, AArch64 | `udi_uaudio` |
| [`usb-bot`](host/minikernel/groups/usb-bot/README.md) | x86-64, RV64, AArch64 | `udi_umass` |
| [`usb-bot-ro`](host/minikernel/groups/usb-bot-ro/README.md) | x86-64, RV64, AArch64 | `udi_umass` |
| [`usb-hid`](host/minikernel/groups/usb-hid/README.md) | x86-64, RV64, AArch64 | `udi_uhid` |
| [`usb-uas`](host/minikernel/groups/usb-uas/README.md) | x86-64, RV64, AArch64 | `udi_uas` |
| [`usb-uas-faults`](host/minikernel/groups/usb-uas-faults/README.md) | x86-64, RV64, AArch64 | `udi_uas` |
| [`vga-isa`](host/minikernel/groups/vga-isa/README.md) | x86-64 | `udi_bochs_display` |
| [`vio9p`](host/minikernel/groups/vio9p/README.md) | x86-64, RV64, AArch64 | `udi_vio9p` |
| [`viogpu-vga`](host/minikernel/groups/viogpu-vga/README.md) | x86-64, RV64 | `udi_viogpu` |
| [`vioiommu`](host/minikernel/groups/vioiommu/README.md) | x86-64, AArch64 | `udi_vioiommu` |
| [`vioiommu-mmio`](host/minikernel/groups/vioiommu-mmio/README.md) | RV64, AArch64 | `udi_vioiommu` |
| [`viomem`](host/minikernel/groups/viomem/README.md) | x86-64, AArch64 | `udi_viomem` |
| [`viomultitouch`](host/minikernel/groups/viomultitouch/README.md) | x86-64, RV64, AArch64 | `udi_vioinput` |
| [`viopmem`](host/minikernel/groups/viopmem/README.md) | x86-64 | `udi_viopmem` |
| [`viopmem-window`](host/minikernel/groups/viopmem-window/README.md) | x86-64 | `udi_viopmem` |
| [`vioserial-ports`](host/minikernel/groups/vioserial-ports/README.md) | x86-64, RV64, AArch64 | `udi_vioserial` |
| [`virtio-balloon`](host/minikernel/groups/virtio-balloon/README.md) | x86-64, RV64, AArch64 | `udi_vioballoon` |
| [`virtio-crypto`](host/minikernel/groups/virtio-crypto/README.md) | x86-64, RV64, AArch64 | `udi_viocrypto` |
| [`virtio-mmio`](host/minikernel/groups/virtio-mmio/README.md) | RV64, AArch64 | `udi_vioblk`, `udi_vionet`, `udi_viorng` |
| [`virtio-mmio-io`](host/minikernel/groups/virtio-mmio-io/README.md) | RV64, AArch64 | `udi_viogpu`, `udi_vioinput`, `udi_vioscsi`, `udi_vioserial` |
| [`virtio-pcie`](host/minikernel/groups/virtio-pcie/README.md) | x86-64 | `udi_vioblk`, `udi_vionet`, `udi_viorng`, `udi_vioscsi`, `udi_vioserial` |
| [`virtio-sound`](host/minikernel/groups/virtio-sound/README.md) | x86-64, RV64, AArch64 | `udi_viosnd` |
| [`virtio-transitional`](host/minikernel/groups/virtio-transitional/README.md) | x86-64, RV64, AArch64 | `udi_vioblk`, `udi_vionet`, `udi_viorng`, `udi_vioscsi`, `udi_vioserial` |
| [`vmmouse`](host/minikernel/groups/vmmouse/README.md) | x86-64 | `udi_vmmouse` |
| [`vmware-svga`](host/minikernel/groups/vmware-svga/README.md) | x86-64 | `udi_vmsvga` |
| [`vmxnet3`](host/minikernel/groups/vmxnet3/README.md) | x86-64, RV64, AArch64 | `udi_vmxnet3` |

## QEMU qtest tests

Each directory under `tests/qtest/` is one test. Its README lists the checks.
Run it with `make check-qtest GROUP=NAME`.

| Test | QEMU machines | Packages |
|---|---|---|
| [`acpi-ged`](tests/qtest/acpi-ged/README.md) | microvm, virt | `udi_ged` |
| [`adb`](tests/qtest/adb/README.md) | g3beige, mac99, q800 | `udi_adb` |
| [`adb-many`](tests/qtest/adb-many/README.md) | g3beige, mac99, q800 | `udi_adb` |
| [`ahci-platform`](tests/qtest/ahci-platform/README.md) | cubieboard, highbank, midway, sbsa-ref, xlnx-zcu102 | `udi_ahci` |
| [`arm-sysreg`](tests/qtest/arm-sysreg/README.md) | vexpress-a9, versatilepb, realview-eb, realview-pb-a8, realview-pbx-a9, integratorcp | `udi_versatile_sysreg` |
| [`aspeed-gpio`](tests/qtest/aspeed-gpio/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb, ast1030-evb | `udi_aspeed_gpio` |
| [`aspeed-hace`](tests/qtest/aspeed-hace/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb, ast1030-evb | `udi_aspeed_hace` |
| [`aspeed-i2c`](tests/qtest/aspeed-i2c/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb, ast1030-evb | `udi_aspeed_i2c` |
| [`aspeed-smc`](tests/qtest/aspeed-smc/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb, ast1030-evb | `udi_aspeed_smc` |
| [`aspeed-wdt`](tests/qtest/aspeed-wdt/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb, ast1030-evb | `udi_aspeed_wdt` |
| [`bcm2835-aux`](tests/qtest/bcm2835-aux/README.md) | raspi0, raspi2b | `udi_bcm2835_aux` |
| [`bcm2835-fb`](tests/qtest/bcm2835-fb/README.md) | raspi0, raspi2b | `udi_bcm2835_fb` |
| [`bcm2835-gpio`](tests/qtest/bcm2835-gpio/README.md) | raspi0, raspi2b | `udi_bcm2835_gpio` |
| [`bcm2835-rng`](tests/qtest/bcm2835-rng/README.md) | raspi0 | `udi_bcm2835_rng` |
| [`bcm2835-sdhost`](tests/qtest/bcm2835-sdhost/README.md) | raspi0, raspi2b, raspi3b | `udi_bcm2835_sdhost` |
| [`bcm2835-sdhost-commands`](tests/qtest/bcm2835-sdhost-commands/README.md) | raspi2b | `udi_bcm2835_sdhost` |
| [`bcm2835-soc`](tests/qtest/bcm2835-soc/README.md) | raspi0, raspi2b, raspi3b | `udi_bcm2835_cprman`, `udi_bcm2835_dma`, `udi_bcm2835_mphi`, `udi_bcm2835_systimer`, `udi_bcm2835_thermal` |
| [`bcm2835-wdt`](tests/qtest/bcm2835-wdt/README.md) | raspi0 | `udi_bcm2835_wdt` |
| [`cadence-gem`](tests/qtest/cadence-gem/README.md) | xilinx-zynq-a9, xlnx-zcu102, xlnx-versal-virt, sifive_u, microchip-icicle-kit | `udi_cadence_gem` |
| [`cadence-ttc`](tests/qtest/cadence-ttc/README.md) | xilinx-zynq-a9, xlnx-zcu102 | `udi_cadence_ttc` |
| [`cadence-uart`](tests/qtest/cadence-uart/README.md) | xilinx-zynq-a9, xlnx-zcu102 | `udi_cadence_uart` |
| [`cfi-flash`](tests/qtest/cfi-flash/README.md) | versatilepb, vexpress-a9, petalogix-ml605, malta, sam460ex, pc, xilinx-zynq-a9, musicpal, r2d, canon-a1100 | `udi_cfiflash` |
| [`cmsdk`](tests/qtest/cmsdk/README.md) | mps2-an385, mps2-an511, mps2-an505, mps3-an547, lm3s6965evb | `udi_cmsdk_timer`, `udi_cmsdk_uart`, `udi_cmsdk_wdt`, `udi_sse_counter`, `udi_sse_timer`, `udi_versatile_sysreg` |
| [`dwc2`](tests/qtest/dwc2/README.md) | raspi0, raspi1ap, raspi2b, raspi3b, raspi3ap | `udi_dwc2` |
| [`ehci-platform`](tests/qtest/ehci-platform/README.md) | orangepi-pc, cubieboard, smdkc210, npcm750-evb, sam460ex, sabrelite, mcimx6ul-evk, mcimx7d-sabre, imx25-pdk, xilinx-zynq-a9 | `udi_ehci`, `udi_mxs_usbphy`, `udi_ohci` |
| [`escc`](tests/qtest/escc/README.md) | SS-5, LX, mac99, g3beige, q800, next-cube | `udi_z8530` |
| [`esp`](tests/qtest/esp/README.md) | SS-5, SS-20, LX, SS-600MP, magnum, pica61, q800 | `udi_esp` |
| [`etsec`](tests/qtest/etsec/README.md) | ppce500 | `udi_etsec` |
| [`exynos-fimd`](tests/qtest/exynos-fimd/README.md) | smdkc210, nuri | `udi_exynos_fimd` |
| [`exynos-uart`](tests/qtest/exynos-uart/README.md) | smdkc210, nuri | `udi_samsung_uart` |
| [`fdc`](tests/qtest/fdc/README.md) | SS-5, magnum | `udi_fdc` |
| [`fec`](tests/qtest/fec/README.md) | sabrelite, mcimx6ul-evk, mcimx7d-sabre, imx25-pdk, mcf5208evb | `udi_fec` |
| [`ftgmac100`](tests/qtest/ftgmac100/README.md) | palmetto-bmc, ast2500-evb, ast2600-evb | `udi_ftgmac100` |
| [`goldfish-rtc`](tests/qtest/goldfish-rtc/README.md) | virt | `udi_goldfish_rtc` |
| [`goldfish-tty`](tests/qtest/goldfish-tty/README.md) | virt | `udi_goldfish_tty` |
| [`highbank-regs`](tests/qtest/highbank-regs/README.md) | highbank, midway | `udi_highbank_regs` |
| [`i2c-clients`](tests/qtest/i2c-clients/README.md) | ast2600-evb, orangepi-pc | `udi_hwmon_i2c` |
| [`i2c-eeprom`](tests/qtest/i2c-eeprom/README.md) | orangepi-pc, cubieboard, bpim2u | `udi_at24`, `udi_i2cbus` |
| [`i2c-expanders`](tests/qtest/i2c-expanders/README.md) | ast2600-evb, orangepi-pc | `udi_pca954x`, `udi_pca95xx` |
| [`i2c-rtc`](tests/qtest/i2c-rtc/README.md) | orangepi-pc, cubieboard | `udi_ds1307` |
| [`i2cbus`](tests/qtest/i2cbus/README.md) | ast2600-evb, orangepi-pc | `udi_i2cbus` |
| [`i8237`](tests/qtest/i8237/README.md) | 40p, clipper | `udi_i8237` |
| [`i8255x`](tests/qtest/i8255x/README.md) | pc, sun4u, g3beige | `udi_i8255x` |
| [`ibex`](tests/qtest/ibex/README.md) | opentitan, shakti_c | `udi_opentitan_spi`, `udi_opentitan_timer`, `udi_opentitan_uart`, `udi_shakti_uart` |
| [`imx-gpio`](tests/qtest/imx-gpio/README.md) | sabrelite, mcimx6ul-evk, mcimx7d-sabre, imx25-pdk, kzm | `udi_imx_gpio` |
| [`imx-i2c`](tests/qtest/imx-i2c/README.md) | sabrelite, mcimx6ul-evk, mcimx7d-sabre, kzm, imx25-pdk, mpc8544ds, ppce500 | `udi_imx_i2c` |
| [`imx-spi`](tests/qtest/imx-spi/README.md) | sabrelite, mcimx6ul-evk, mcimx7d-sabre | `udi_imx_spi` |
| [`imx-timers`](tests/qtest/imx-timers/README.md) | imx25-pdk, kzm, sabrelite, mcimx6ul-evk, mcimx7d-sabre | `udi_imx_timer` |
| [`imx-uart`](tests/qtest/imx-uart/README.md) | sabrelite, mcimx7d-sabre, mcimx6ul-evk, kzm, imx25-pdk | `udi_imx_uart` |
| [`imx-wdt`](tests/qtest/imx-wdt/README.md) | imx25-pdk, kzm, sabrelite, mcimx6ul-evk, mcimx7d-sabre | `udi_imx2_wdt` |
| [`integrator-timer`](tests/qtest/integrator-timer/README.md) | integratorcp | `udi_integrator_timer` |
| [`iommu-pc`](tests/qtest/iommu-pc/README.md) | q35 | `udi_iommu` |
| [`lan9118`](tests/qtest/lan9118/README.md) | vexpress-a9, vexpress-a15, realview-pb-a8, realview-pbx-a9, kzm, smdkc210, mps2-an385, mps2-an386, mps2-an500, mps2-an511 | `udi_lan9118` |
| [`lance`](tests/qtest/lance/README.md) | SS-5, SS-20 | `udi_lance` |
| [`ls7a-rtc`](tests/qtest/ls7a-rtc/README.md) | virt | `udi_ls7a_rtc` |
| [`m48t59`](tests/qtest/m48t59/README.md) | sun4u, SS-5, 40p, magnum | `udi_m48t59` |
| [`macio-ide`](tests/qtest/macio-ide/README.md) | g3beige, mac99 | `udi_macio_ide` |
| [`macio-misc`](tests/qtest/macio-misc/README.md) | g3beige, mac99 | `udi_macio_misc` |
| [`mcf-sdramc`](tests/qtest/mcf-sdramc/README.md) | mcf5208evb | `udi_mcf_sdramc` |
| [`mcf-timer`](tests/qtest/mcf-timer/README.md) | mcf5208evb, an5206 | `udi_mcf_timer` |
| [`mcf-uart`](tests/qtest/mcf-uart/README.md) | mcf5208evb, an5206 | `udi_mcf_uart` |
| [`mmio-ide`](tests/qtest/mmio-ide/README.md) | r2d | `udi_ata` |
| [`npcm-emc`](tests/qtest/npcm-emc/README.md) | npcm750-evb, quanta-gsj | `udi_npcm_emc` |
| [`nrf51`](tests/qtest/nrf51/README.md) | microbit | `udi_nrf51_gpio`, `udi_nrf51_nvmc`, `udi_nrf51_rng`, `udi_nrf51_timer`, `udi_nrf51_twi`, `udi_nrf51_uart` |
| [`ohci-platform`](tests/qtest/ohci-platform/README.md) | orangepi-pc, spitz, r2d | `udi_ohci` |
| [`open-eth`](tests/qtest/open-eth/README.md) | kc705, kc705-nommu, lx60, lx60-nommu, lx200, lx200-nommu, ml605, or1k-sim | `udi_ethoc` |
| [`parport`](tests/qtest/parport/README.md) | B160L | `udi_parport` |
| [`pci-hosts`](tests/qtest/pci-hosts/README.md) | virt, sun4u, g3beige, pc | `udi_em` |
| [`pl011`](tests/qtest/pl011/README.md) | virt, raspi0, integratorcp, lm3s6965evb, versatilepb, vexpress-a9, xlnx-versal-virt | `udi_pl011` |
| [`pl022`](tests/qtest/pl022/README.md) | lm3s6965evb, highbank | `udi_pl022` |
| [`pl031`](tests/qtest/pl031/README.md) | versatilepb, vexpress-a9, integratorcp | `udi_pl031` |
| [`pl041`](tests/qtest/pl041/README.md) | versatilepb, vexpress-a9, vexpress-a15, integratorcp, realview-eb | `udi_aaci` |
| [`pl050`](tests/qtest/pl050/README.md) | versatilepb, vexpress-a9 | `udi_pl050` |
| [`pl061`](tests/qtest/pl061/README.md) | virt, lm3s6965evb | `udi_pl061` |
| [`pl08x`](tests/qtest/pl08x/README.md) | versatilepb, realview-pb-a8, mps2-an505 | `udi_pl08x` |
| [`pl11x`](tests/qtest/pl11x/README.md) | versatilepb, integratorcp, vexpress-a9 | `udi_pl11x` |
| [`pl181`](tests/qtest/pl181/README.md) | versatilepb, vexpress-a9 | `udi_pl181` |
| [`pl181-slot`](tests/qtest/pl181-slot/README.md) | versatilepb | `udi_pl181` |
| [`pmbus`](tests/qtest/pmbus/README.md) | ast2600-evb, orangepi-pc | `udi_pmbus` |
| [`ppc-misc`](tests/qtest/ppc-misc/README.md) | mpc8544ds, ppce500, ref405ep, sam460ex | `udi_ppc_soc`, `udi_syscon_power` |
| [`r2d-fpga`](tests/qtest/r2d-fpga/README.md) | r2d | `udi_r2d_fpga` |
| [`sbsa-ref`](tests/qtest/sbsa-ref/README.md) | sbsa-ref | `udi_sbsa_gwdt` |
| [`sdhci-platform`](tests/qtest/sdhci-platform/README.md) | raspi2b, sabrelite, mcimx6ul-evk, mcimx7d-sabre, smdkc210, npcm750-evb, palmetto-bmc, ast2500-evb, ast2600-evb, microchip-icicle-kit | `udi_sdhci` |
| [`sh-scif`](tests/qtest/sh-scif/README.md) | r2d, shix | `udi_sh_sci` |
| [`sh-tmu`](tests/qtest/sh-tmu/README.md) | r2d | `udi_sh_tmu` |
| [`sifive`](tests/qtest/sifive/README.md) | sifive_u, sifive_e, microchip-icicle-kit | `udi_sifive_gpio`, `udi_sifive_otp`, `udi_sifive_pdma`, `udi_sifive_prci`, `udi_sifive_pwm`, `udi_sifive_spi`, `udi_sifive_uart`, `udi_sifive_wdt` |
| [`sii9022`](tests/qtest/sii9022/README.md) | vexpress-a9, versatilepb | `udi_sii9022` |
| [`sm501`](tests/qtest/sm501/README.md) | r2d, sam460ex, g3beige | `udi_sm501`, `udi_uart16550` |
| [`smc91c111`](tests/qtest/smc91c111/README.md) | versatilepb, versatileab, integratorcp, mainstone, realview-eb, realview-eb-mpcore, verdex | `udi_smc91x` |
| [`smmuv3`](tests/qtest/smmuv3/README.md) | virt, sbsa-ref | `udi_smmuv3` |
| [`sp804`](tests/qtest/sp804/README.md) | versatilepb, vexpress-a9, highbank | `udi_sp804` |
| [`spi-nor`](tests/qtest/spi-nor/README.md) | ast2600-evb, sabrelite | `udi_spinor` |
| [`spi-sd`](tests/qtest/spi-sd/README.md) | lm3s6965evb, sifive_u | `udi_spisd` |
| [`spi-sd-slot`](tests/qtest/spi-sd-slot/README.md) | lm3s6965evb, sifive_u | `udi_spisd` |
| [`stellaris-adc`](tests/qtest/stellaris-adc/README.md) | lm3s6965evb, lm3s811evb | `udi_stellaris_adc` |
| [`stellaris-enet`](tests/qtest/stellaris-enet/README.md) | lm3s6965evb | `udi_stellaris_enet` |
| [`stellaris-gamepad`](tests/qtest/stellaris-gamepad/README.md) | lm3s6965evb | `udi_gpio_keys` |
| [`stellaris-gptm`](tests/qtest/stellaris-gptm/README.md) | lm3s6965evb, lm3s811evb | `udi_stellaris_gptm` |
| [`stellaris-i2c`](tests/qtest/stellaris-i2c/README.md) | lm3s6965evb, lm3s811evb | `udi_stellaris_i2c` |
| [`stellaris-oled`](tests/qtest/stellaris-oled/README.md) | lm3s811evb, lm3s6965evb | `udi_ssd0303`, `udi_ssd0323` |
| [`stellaris-sysctl`](tests/qtest/stellaris-sysctl/README.md) | lm3s6965evb, lm3s811evb | `udi_stellaris_sysctl` |
| [`stm32-misc`](tests/qtest/stm32-misc/README.md) | netduinoplus2, netduino2 | `udi_stm32_periph` |
| [`stm32-usart`](tests/qtest/stm32-usart/README.md) | netduinoplus2, netduino2, stm32vldiscovery | `udi_stm32_usart` |
| [`sun-fb`](tests/qtest/sun-fb/README.md) | SS-5, SS-20 | `udi_sunfb` |
| [`sun4i-emac`](tests/qtest/sun4i-emac/README.md) | cubieboard, bpim2u | `udi_sun4i_emac` |
| [`sun4m`](tests/qtest/sun4m/README.md) | SS-5, SS-10, SS-20, SS-600MP, Voyager, LX, SS-4, SPARCClassic, SPARCbook | `udi_sun4m` |
| [`sun8i-emac`](tests/qtest/sun8i-emac/README.md) | orangepi-pc, bpim2u | `udi_sun8i_emac` |
| [`sungem`](tests/qtest/sungem/README.md) | mac99 | `udi_gem` |
| [`sunhme`](tests/qtest/sunhme/README.md) | sun4u, sun4v | `udi_hme` |
| [`sunxi-ccu`](tests/qtest/sunxi-ccu/README.md) | orangepi-pc, bpim2u, cubieboard | `udi_sun8i_ccu` |
| [`sunxi-i2c`](tests/qtest/sunxi-i2c/README.md) | orangepi-pc, cubieboard, bpim2u | `udi_mv64xxx_i2c` |
| [`sunxi-misc`](tests/qtest/sunxi-misc/README.md) | cubieboard, orangepi-pc, bpim2u | `udi_sunxi_sysreg`, `udi_sunxi_timer` |
| [`sunxi-mmc`](tests/qtest/sunxi-mmc/README.md) | orangepi-pc, cubieboard, bpim2u | `udi_sunxi_mmc` |
| [`sunxi-rtc`](tests/qtest/sunxi-rtc/README.md) | orangepi-pc, cubieboard | `udi_sunxi_rtc` |
| [`sunxi-wdt`](tests/qtest/sunxi-wdt/README.md) | orangepi-pc, cubieboard | `udi_sunxi_wdt` |
| [`syscon-power`](tests/qtest/syscon-power/README.md) | virt | `udi_syscon_power` |
| [`tpm`](tests/qtest/tpm/README.md) | pc, ast2600-evb | `udi_tpm`, `udi_tpm_i2c` |
| [`uart16550-mmio`](tests/qtest/uart16550-mmio/README.md) | ppce500, ast2500-evb, ast2600-evb, microchip-icicle-kit, orangepi-pc, virt, petalogix-ml605, malta | `udi_uart16550` |
| [`versatile-i2c`](tests/qtest/versatile-i2c/README.md) | vexpress-a9, versatilepb, realview-eb | `udi_versatile_i2c` |
| [`vga-mmio`](tests/qtest/vga-mmio/README.md) | pica61 | `udi_vga` |
| [`via-ac97`](tests/qtest/via-ac97/README.md) | amigaone, pegasos2, fuloong2e | `udi_via82xx` |
| [`via-uhci`](tests/qtest/via-uhci/README.md) | amigaone | `udi_uhci` |
| [`vioiommu`](tests/qtest/vioiommu/README.md) | virt | `udi_vioiommu` |
| [`viomultitouch`](tests/qtest/viomultitouch/README.md) | virt | `udi_vioinput` |
| [`virtio-mmio`](tests/qtest/virtio-mmio/README.md) | microvm, virt, vexpress-a9, vexpress-a15, xlnx-versal-virt | `udi_vio9p`, `udi_vioballoon`, `udi_vioblk`, `udi_viocrypto`, `udi_viogpu`, `udi_vioinput`, `udi_vionet`, `udi_viorng`, `udi_vioscsi`, `udi_vioserial` |
| [`xgmac`](tests/qtest/xgmac/README.md) | highbank, midway | `udi_xgmac` |
| [`xhci-platform`](tests/qtest/xhci-platform/README.md) | sbsa-ref, microvm, xlnx-zcu102, xlnx-versal-virt | `udi_versal_usb2`, `udi_xhci` |
| [`xilinx-soft`](tests/qtest/xilinx-soft/README.md) | petalogix-s3adsp1800, petalogix-ml605, virtex-ml507 | `udi_axienet`, `udi_emaclite`, `udi_uartlite`, `udi_xilinx_spi`, `udi_xps_timer` |
| [`xtfpga`](tests/qtest/xtfpga/README.md) | kc705, kc705-nommu, lx60, lx200, ml605 | `udi_xtfpga` |
| [`zynq-slcr`](tests/qtest/zynq-slcr/README.md) | xilinx-zynq-a9 | `udi_zynq_slcr` |
| [`zynq-spi`](tests/qtest/zynq-spi/README.md) | xilinx-zynq-a9, xlnx-zcu102, xlnx-versal-virt | `udi_zynq_qspi` |
| [`zynq-spi-nor`](tests/qtest/zynq-spi-nor/README.md) | xilinx-zynq-a9, xlnx-zcu102, xlnx-versal-virt | `udi_spinor` |
| [`zynq-xadc`](tests/qtest/zynq-xadc/README.md) | xilinx-zynq-a9 | `udi_zynq_xadc` |
| [`zynqmp-can`](tests/qtest/zynqmp-can/README.md) | xlnx-zcu102, xlnx-versal-virt | `udi_xlnx_can` |
| [`zynqmp-dma`](tests/qtest/zynqmp-dma/README.md) | xlnx-zcu102, xlnx-versal-virt | `udi_zynqmp_dma` |
| [`zynqmp-rtc`](tests/qtest/zynqmp-rtc/README.md) | xlnx-zcu102, xlnx-versal-virt | `udi_zynqmp_rtc` |

## Alternative manifests

These profiles are compile-tested. A result for one profile does not
establish support for the others.

* [`udi_ata/writable.txt`](drivers/udi_ata/writable.txt)
* [`udi_ehci/tegra.txt`](drivers/udi_ehci/tegra.txt)
* [`udi_esp/jazz.txt`](drivers/udi_esp/jazz.txt)
* [`udi_esp/mac.txt`](drivers/udi_esp/mac.txt)
* [`udi_esp/sbus.txt`](drivers/udi_esp/sbus.txt)
* [`udi_nvec/elan.txt`](drivers/udi_nvec/elan.txt)
* [`udi_nvec/touch.txt`](drivers/udi_nvec/touch.txt)
* [`udi_rt3070usb/listen.txt`](drivers/udi_rt3070usb/listen.txt)
* [`udi_rt3070usb/station.txt`](drivers/udi_rt3070usb/station.txt)
* [`udi_rt3070usb/watch.txt`](drivers/udi_rt3070usb/watch.txt)
* [`udi_sdhci/emmc.txt`](drivers/udi_sdhci/emmc.txt)
* [`udi_sdmmc/emmc.txt`](drivers/udi_sdmmc/emmc.txt)
* [`udi_tegra_i2c/normal.txt`](drivers/udi_tegra_i2c/normal.txt)
* [`udi_uart16550/pci-multi.txt`](drivers/udi_uart16550/pci-multi.txt)
* [`udi_uart16550/pci.txt`](drivers/udi_uart16550/pci.txt)
* [`udi_umass/writable.txt`](drivers/udi_umass/writable.txt)
* [`udi_uvc/tegra.txt`](drivers/udi_uvc/tegra.txt)
* [`udi_viopmem/window.txt`](drivers/udi_viopmem/window.txt)

## Additional NIC drivers

The Linux mock and drop-in groups also run the reference [DEC 21143 driver](udiref-2001-09-30/driver/shrkudi/udiprops.txt) and [Acess2 NE2000](third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt). These live outside `drivers/` and are counted separately.

Regenerate this page with `make inventory` after reviewing the test coverage.
