#!/bin/sh
# host/minikernel/build.sh -- build the minikernel with UDI hosted in it.
#
#   host/minikernel/build.sh            -> build/minikernel/mk.bin (+ mk.elf)
#
#   MK_ARCH=rv64 host/minikernel/build.sh -> build/minikernel-rv64/mk.elf
#
#   MK_ARCH=arm64 host/minikernel/build.sh -> build/minikernel-arm64/mk.elf
#
# Each image contains the kernel (kernel/), the UDI environment (env/common + the
# minikernel osdep, osdep/), the interface libraries, the common PCI bridge
# mapper, OS-side mappers (NICs, SCSI disks, udi_x_blk, input, entropy,
# display, audio, RTC and serial) and the drivers:
#   drivers/udi_uart16550 (pci.txt)                             PCI serial card
#   drivers/udi_ramdisk                                         software RAM disks
#   drivers/udi_bochs_display                                   QEMU bochs-display
#   drivers/udi_vionet, udi_vioblk, udi_vioinput, udi_viorng   virtio
#   drivers/udi_vioscsi                                         virtio SCSI
#   drivers/udi_vioserial                                       virtio console
#   drivers/udi_viogpu                                          virtio GPU, 2D
#   drivers/udi_em                                              e1000
#   drivers/udi_nvme                                            NVMe
#   drivers/udi_ahci (+ drivers/common/sat)                     AHCI
#   drivers/udi_ata (+ drivers/common/sat)                      PCI IDE
#   drivers/udi_xhci, udi_ehci, udi_uhci, udi_ohci             USB controllers
#   drivers/udi_usbd, udi_umass, udi_uhid                      USB bus and devices
#   drivers/udi_cdce (+ drivers/usbnet)                         USB Ethernet
#   drivers/udi_sdhci, udi_sdmmc                                SD controller and cards
#   drivers/udi_sd, udi_blkpart                                 SCSI disk and partitions
#   drivers/udi_hda                                             HD Audio
#   drivers/udi_i8042, udi_rtc                                  PS/2 input and CMOS clock (x86-64)
# Every module is linked statically; the module table comes from each
# selected property file. Drivers are built freestanding with -std=c90 -pedantic.
#
# Copyright (c) 2026 the UDI-X port authors.
# SPDX-License-Identifier: BSD-2-Clause
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/../.." && pwd)
T=$R/udiref-2001-09-30
D=$R/drivers
case ${MK_ARCH:-x86_64} in
  x86_64)
    OUT=${MK_OUT:-$R/build/minikernel}
    CC=${CC:-gcc}
    CROSS=
    ARCH="-m64 -mno-red-zone -mgeneral-regs-only -mcmodel=small"
    MACHINE=elf_x86_64
    PLATFORM=$HERE/kernel ;;
  rv64)
    OUT=${MK_OUT:-$R/build/minikernel-rv64}
    CROSS=${CROSS_COMPILE:-riscv64-unknown-elf-}
    CC=${CROSS}gcc
    ARCH="-march=rv64imac_zicsr -mabi=lp64 -mcmodel=medany -mstrict-align"
    MACHINE=elf64lriscv
    PLATFORM=$HERE/kernel/rv64 ;;
  arm64)
    OUT=${MK_OUT:-$R/build/minikernel-arm64}
    CROSS=${CROSS_COMPILE:-aarch64-linux-gnu-}
    CC=${CROSS}gcc
    ARCH="-march=armv8-a -mgeneral-regs-only -mstrict-align -mno-outline-atomics"
    MACHINE=aarch64elf
    PLATFORM=$HERE/kernel/arm64 ;;
  *) echo "MK_ARCH must be x86_64, rv64 or arm64" >&2; exit 2 ;;
esac
ARCH="$ARCH -fno-pie -fno-stack-protector"
mkdir -p "$OUT/o" "$OUT/p"
rm -f "$OUT"/o/*.o "$OUT"/p/*.o "$OUT/mk.bin" "$OUT/mk.elf" "$OUT/mk-rndis.bin" "$OUT/mk-rndis.elf"
FREE="-ffreestanding -fno-builtin -nostdinc -isystem $($CC -print-file-name=include) -fno-tree-loop-distribute-patterns"
CFLAGS="$ARCH $FREE -O2 -g -Wall -Wno-unused -DSTATIC=static -DUDI_VERSION=0x101 -fno-common ${MK_CFLAGS:-}"
INC="-I$HERE/osdep -I$HERE/kernel -I$T/env/common -I$T/pub_include"
LOG=$OUT/warnings.log; : > "$LOG"
cc1() { o=$1; s=$2; shift 2
  $CC $CFLAGS $INC "$@" -c -o "$OUT/o/$o.o" "$s" 2>>"$LOG" || { cat "$LOG"; exit 1; }; }
# Only public UDI headers and driver-local headers are on this path.
# drv <name> "<sources>" <flags>: one relocatable module object
drv() { n=$1 srcs=$2; shift 2; objs=
  for s in $srcs; do b=$(basename $s .c)
    $CC $CFLAGS -I"$T/pub_include" "$@" -c -o "$OUT/p/${n}_$b.o" "$s" 2>>"$LOG" || { cat "$LOG"; exit 1; }
    objs="$objs $OUT/p/${n}_$b.o"; done
  "${CROSS}ld" -m "$MACHINE" -r -o "$OUT/o/drv_$n.o" $objs; }

# the kernel
$CC $ARCH -c -o "$OUT/o/k_boot.o" "$PLATFORM/boot.S"
if [ "$MACHINE" = aarch64elf ]; then
  $CC $ARCH -c -o "$OUT/o/k_vectors.o" "$PLATFORM/vectors.S"
fi
cc1 k_intr "$PLATFORM/intr.c" -std=gnu99 -Wextra
if [ "$MACHINE" != elf_x86_64 ]; then
  cc1 k_ecam "$HERE/kernel/virt_pci.c" -std=gnu99 -Wextra
fi
for f in console mm pci main; do cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra; done
for f in test usb input nvme rng sdcard partitions display ramdisk ata hda vioscsi; do
  cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra -I$HERE/mapper -I$T/mapper/common/disk -I$T/meta/blk
done
for f in vioserial uart; do
  cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra -I$HERE/mapper -I$T/meta/serial
done
# The PC's legacy devices: only the x86-64 image has them.
PC_META= PC_MAP= PC_DRV=
if [ "$MACHINE" = elf_x86_64 ]; then
  cc1 k_pc "$HERE/kernel/pc.c" -std=gnu99 -Wextra -I$HERE/mapper
  cc1 meta_rtc $T/meta/rtc/udi_x_rtc.c -I$T/meta/rtc -Dudi_meta_info=udi_x_rtc_meta_info
  cc1 map_rtc "$HERE/mapper/rtcmap_mk.c" -I$T/meta/rtc -std=c90 -Wextra -Dudi_init_info=rtcmap_init_info
  drv i8042 "$D/udi_i8042/i8042.c" -std=c90 -pedantic -I$T/meta/input -Dudi_init_info=i8042_init_info
  drv rtc "$D/udi_rtc/rtc.c" -std=c90 -pedantic -I$T/meta/rtc -Dudi_init_info=rtc_init_info
  PC_META=$T/meta/rtc/udiprops.txt:udi_x_rtc_meta_info
  PC_MAP=$HERE/mapper/rtc.txt:rtcmap_init_info
  PC_DRV="$D/udi_i8042/udiprops.txt:i8042_init_info $D/udi_rtc/udiprops.txt:rtc_init_info"
fi

# the environment: env/common + the osdep
for f in $T/env/common/*.c; do
  b=$(basename $f .c); [ $b = mkpop ] && continue
  cc1 env_$b $f -Dudi_init_info=udi_env_init_info
done
cc1 os_osdep "$HERE/osdep/mk_osdep.c" -std=c90 -pedantic -Wextra
cc1 os_physio "$HERE/osdep/mk_physio.c" -std=c90 -pedantic -Wextra -I$T/mapper/common/bridge \
  -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101

# metas and mappers
cc1 meta_mgmt   $T/meta/mgmt/udi_mgmt.c     -DUDI_MGMT_VERSION=0x101
cc1 meta_gio    $T/meta/gio/udi_gio.c       -I$T/meta/gio -Dudi_meta_info=udi_gio_meta_info -DUDI_GIO_VERSION=0x101
cc1 meta_bridge $T/meta/bridge/udi_bridge.c -Dudi_meta_info=udi_bridge_meta_info -DUDI_PHYSIO_VERSION=0x101
cc1 meta_nic    $T/meta/network/udi_nic.c   -I$T/meta/network -Dudi_meta_info=udi_nic_meta_info -DUDI_NIC_VERSION=0x101
cc1 meta_scsi   $T/meta/scsi/udi_scsi.c     -Dudi_meta_info=udi_scsi_meta_info -DUDI_SCSI_VERSION=0x101
cc1 meta_usbhc  $T/meta/usbhc/udi_usbhc.c -I$T/meta/usbhc -Dudi_meta_info=udi_usbhc_meta_info
cc1 meta_usbdi  $T/meta/usbdi/udi_usbdi.c -I$T/meta/usbdi -Dudi_meta_info=udi_usbdi_meta_info
cc1 meta_input  $T/meta/input/udi_x_input.c -I$T/meta/input -Dudi_meta_info=udi_x_input_meta_info -DUDI_X_INPUT_VERSION=0x091
cc1 meta_blk    $T/meta/blk/udi_x_blk.c -I$T/meta/blk -Dudi_meta_info=udi_x_blk_meta_info
cc1 meta_mmc    $T/meta/mmc/udi_x_mmc.c -I$T/meta/mmc -Dudi_meta_info=udi_x_mmc_meta_info
cc1 meta_display $T/meta/display/udi_x_display.c -I$T/meta/display -Dudi_meta_info=udi_x_display_meta_info
cc1 map_display "$HERE/mapper/displaymap_mk.c" -I$T/meta/display -std=c90 -Wextra -Dudi_init_info=displaymap_init_info
cc1 meta_audio  $T/meta/audio/udi_x_audio.c -I$T/meta/audio -Dudi_meta_info=udi_x_audio_meta_info -DUDI_X_AUDIO_VERSION=0x091
cc1 map_audio "$HERE/mapper/audiomap_mk.c" -I$T/meta/audio -std=c90 -Wextra -Dudi_init_info=audiomap_init_info
cc1 meta_serial $T/meta/serial/udi_x_serial.c -I$T/meta/serial -Dudi_meta_info=udi_x_serial_meta_info
cc1 map_serial "$HERE/mapper/serialmap_mk.c" -I$T/meta/serial -std=c90 -Wextra -Dudi_init_info=serialmap_init_info
cc1 map_blk "$HERE/mapper/blkmap_mk.c" -I$T/meta/blk -std=c90 -Wextra -Dudi_init_info=blkmap_init_info
cc1 map_rng "$HERE/mapper/rngmap_mk.c" -std=c90 -Wextra -Dudi_init_info=rngmap_init_info
cc1 map_input $HERE/mapper/inputmap_mk.c -I$T/meta/input -std=c90 -pedantic -Wextra -Dudi_init_info=inputmap_init_info
cc1 map_bridge  $T/mapper/common/bridge/udi_bridge.c -I$T/mapper/common/bridge -Dudi_init_info=bridge_mapper_init_info \
  -DBRIDGE_MAPPER_BRIDGE_META=1 -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101
cc1 map_netmap  $HERE/mapper/netmap_mk.c -I$HERE/mapper -I$T/mapper/common/net \
  -Dudi_init_info=netmap_init_info -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
# ATA and virtio SCSI tests also submit individual SCSI commands.
cc1 map_scsimap "$HERE/mapper/scsimap_mk.c" -std=c90 -I"$T/mapper/common/disk" \
  -Dudi_init_info=scsimap_init_info -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU

# the drivers, unmodified
VIO=$D/virtio
drv viorng "$VIO/virtio.c $D/udi_viorng/viorng.c" -std=c90 -pedantic -I$VIO -Dudi_init_info=viorng_init_info
drv viogpu "$VIO/virtio.c $D/udi_viogpu/viogpu.c" -std=c90 -pedantic -Wextra -I$VIO -I$T/meta/display \
  -Dudi_init_info=viogpu_init_info
drv vioserial "$VIO/virtio.c $D/udi_vioserial/vioserial.c" -std=c90 -pedantic -Wextra -I$VIO -I$T/meta/serial \
  -Dudi_init_info=vioserial_init_info
drv uart16550 "$D/udi_uart16550/uart.c" -std=c90 -pedantic -Wextra -I$T/meta/serial -Dudi_init_info=uart16550_init_info
drv vioinput "$VIO/virtio.c $D/udi_vioinput/vioinput.c" -std=c90 -pedantic -I$VIO -I$T/meta/input \
  -Dudi_init_info=vioinput_init_info
drv vionet "$VIO/virtio.c $D/udi_vionet/vionet.c" -std=c90 -pedantic -I$VIO -Dudi_init_info=vionet_init_info
drv ramdisk "$D/udi_ramdisk/ramdisk.c" -std=c90 -pedantic -I$T/meta/blk -Dudi_init_info=ramdisk_init_info
drv sd "$D/udi_sd/sd.c" -std=c90 -pedantic -I$T/meta/blk -Dudi_init_info=sd_init_info
drv vioblk "$VIO/virtio.c $D/udi_vioblk/vioblk.c $D/udi_vioblk/vioblk_scsi.c" -std=c90 -pedantic \
  -I$VIO -I$D/udi_vioblk -Dudi_init_info=vioblk_init_info -DUDI_SCSI_VERSION=0x101
drv vioscsi "$VIO/virtio.c $D/udi_vioscsi/vioscsi.c" -std=c90 -pedantic -Wextra -I$VIO \
  -Dudi_init_info=vioscsi_init_info
drv em "$D/udi_em/em.c" -std=c90 -pedantic -I$D/udi_em -Dudi_init_info=em_init_info
drv nvme "$D/udi_nvme/nvme.c $D/udi_nvme/nvme_scsi.c" -std=c90 -pedantic \
  -I$D/udi_nvme -Dudi_init_info=nvme_init_info
drv ahci "$D/udi_ahci/ahci.c $D/common/sat/sat.c" -std=c90 -pedantic -I$D/udi_ahci -I$D/common/sat \
  -Dudi_init_info=ahci_init_info -DUDI_SCSI_VERSION=0x101 -DUDI_PCI_VERSION=0x101 -DUDI_PHYSIO_VERSION=0x101
drv ata "$D/udi_ata/ata.c $D/common/sat/sat.c" -std=c90 -pedantic -I$D/common/sat \
  -Dudi_init_info=ata_init_info

for hc in xhci ehci uhci ohci; do
  drv "$hc" "$D/udi_$hc/$hc.c" -std=c90 -pedantic -I$T/meta/usbhc -Dudi_init_info=${hc}_init_info
done
# QEMU's USB NIC has two configurations. Build the bus driver's existing
# RNDIS-first profile alongside the standard one, sharing all other objects.
build_usbd() {
  drv "$1" "$D/udi_usbd/usbd.c" -std=c90 -pedantic -I$T/meta/usbhc -I$T/meta/usbdi \
    -Dudi_init_info=usbd_init_info "$2"
}
build_usbd usbd -UUSBD_RNDIS_FIRST
build_usbd usbd_rndis -DUSBD_RNDIS_FIRST
drv umass "$D/udi_umass/umass.c" -std=c90 -pedantic -I$T/meta/usbdi -Dudi_init_info=umass_init_info
drv uhid "$D/udi_uhid/uhid.c" -std=c90 -pedantic -I$T/meta/usbdi -I$T/meta/input -Dudi_init_info=uhid_init_info
drv cdce "$D/udi_cdce/cdce.c" -std=c90 -pedantic -I$T/meta/usbdi -I$D/usbnet -Dudi_init_info=cdce_init_info
drv sdhci "$D/udi_sdhci/sdhci.c" -std=c90 -pedantic -I$T/meta/mmc -Dudi_init_info=sdhci_init_info
drv sdmmc "$D/udi_sdmmc/sdmmc.c" -std=c90 -pedantic -I$T/meta/mmc -I$T/meta/blk -Dudi_init_info=sdmmc_init_info
drv blkpart "$D/udi_blkpart/blkpart.c" -std=c90 -pedantic -I$T/meta/blk -Dudi_init_info=blkpart_init_info
drv bochs "$D/udi_bochs_display/bochs.c" -std=c90 -pedantic -I$T/meta/display -Dudi_init_info=bochs_init_info
drv hda "$D/udi_hda/hda.c" -std=c90 -pedantic -I$T/meta/audio -Dudi_init_info=hda_init_info

# the static module table: env first, metas, mappers (parents), drivers
python3 -I "$R/tools/gen_sprops.py" --target mk -o "$OUT/mk_modules.c" \
  $HERE/osdep/udiprops.txt:udi_meta_info \
  $T/meta/bridge/udiprops.txt:udi_bridge_meta_info \
  $T/meta/gio/udiprops.txt:udi_gio_meta_info \
  $T/meta/network/udiprops.txt:udi_nic_meta_info \
  $T/meta/scsi/udiprops.txt:udi_scsi_meta_info \
  $T/meta/usbhc/udiprops.txt:udi_usbhc_meta_info \
  $T/meta/usbdi/udiprops.txt:udi_usbdi_meta_info \
  $T/meta/input/udiprops.txt:udi_x_input_meta_info \
  $T/meta/blk/udiprops.txt:udi_x_blk_meta_info \
  $T/meta/mmc/udiprops.txt:udi_x_mmc_meta_info $PC_META \
  $T/meta/display/udiprops.txt:udi_x_display_meta_info \
  $T/meta/audio/udiprops.txt:udi_x_audio_meta_info \
  $T/meta/serial/udiprops.txt:udi_x_serial_meta_info \
  $T/mapper/common/bridge/udiprops.txt:bridge_mapper_init_info \
  $HERE/mapper/display.txt:displaymap_init_info \
  $HERE/mapper/blk.txt:blkmap_init_info \
  $HERE/mapper/rng.txt:rngmap_init_info \
  $HERE/mapper/serial.txt:serialmap_init_info \
  $HERE/mapper/input.txt:inputmap_init_info \
  $HERE/mapper/audio.txt:audiomap_init_info \
  $HERE/mapper/net.txt:netmap_init_info \
  $HERE/mapper/scsi.txt:scsimap_init_info $PC_MAP \
  $D/udi_bochs_display/udiprops.txt:bochs_init_info \
  $HERE/mapper/scsi_cd.txt:scsimap_init_info \
  $D/udi_viorng/udiprops.txt:viorng_init_info \
  $D/udi_viogpu/udiprops.txt:viogpu_init_info \
  $D/udi_vioserial/udiprops.txt:vioserial_init_info \
  $D/udi_uart16550/pci.txt:uart16550_init_info \
  $D/udi_vioinput/udiprops.txt:vioinput_init_info \
  $D/udi_vionet/udiprops.txt:vionet_init_info \
  $D/udi_ramdisk/udiprops.txt:ramdisk_init_info \
  $D/udi_sd/udiprops.txt:sd_init_info \
  $D/udi_vioblk/udiprops.txt:vioblk_init_info \
  $D/udi_vioscsi/udiprops.txt:vioscsi_init_info \
  $D/udi_em/udiprops.txt:em_init_info \
  $D/udi_nvme/udiprops.txt:nvme_init_info \
  $D/udi_ahci/udiprops.txt:ahci_init_info \
  $D/udi_ata/udiprops.txt:ata_init_info \
  $D/udi_hda/udiprops.txt:hda_init_info \
  $D/udi_blkpart/udiprops.txt:blkpart_init_info \
  $D/udi_sdmmc/udiprops.txt:sdmmc_init_info \
  $D/udi_sdhci/udiprops.txt:sdhci_init_info \
  $D/udi_uhid/udiprops.txt:uhid_init_info \
  $D/udi_umass/udiprops.txt:umass_init_info \
  $D/udi_cdce/udiprops.txt:cdce_init_info \
  $D/udi_usbd/udiprops.txt:usbd_init_info \
  $D/udi_uhci/udiprops.txt:uhci_init_info \
  $D/udi_ohci/udiprops.txt:ohci_init_info \
  $D/udi_ehci/udiprops.txt:ehci_init_info \
  $D/udi_xhci/udiprops.txt:xhci_init_info $PC_DRV
cc1 os_modules "$OUT/mk_modules.c"

# a driver's globals are private to it (each virtio driver links its own transport)
for o in "$OUT"/o/drv_*.o; do
  ii=$("${CROSS}nm" "$o" | awk '$2 ~ /^[DRB]$/ && $3 ~ /_init_info$/ {print $3}')
  [ "$(echo "$ii" | grep -c .)" = 1 ] || { echo "$o: want one *_init_info, got: $ii"; exit 1; }
  "${CROSS}objcopy" -G "$ii" "$o"
done

# Both bus profiles export usbd_init_info. Link exactly one into each image.
mv "$OUT/o/drv_usbd.o" "$OUT/p/bus.o"
mv "$OUT/o/drv_usbd_rndis.o" "$OUT/p/bus-rndis.o"
link_kernel() {
  base="$OUT/mk$1"
  "${CROSS}ld" -m "$MACHINE" -nostdlib -z max-page-size=4096 --no-warn-rwx-segments \
    -T "$PLATFORM/kernel.ld" -o "$base.elf" "$OUT"/o/*.o "$OUT/p/bus$1.o"
  "${CROSS}objcopy" -O binary "$base.elf" "$base.bin"
  "${CROSS}nm" -u "$base.elf" | grep . && { echo "undefined symbols"; exit 1; }
  echo "built $base.bin ($(stat -c %s "$base.bin") bytes); warnings: $(grep -c 'warning:' "$LOG")"
}
link_kernel ""
link_kernel "-rndis"
