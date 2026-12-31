#!/bin/sh
# host/minikernel/build.sh -- build the minikernel with UDI hosted in it.
#
#   host/minikernel/build.sh            -> build/minikernel/mk.bin (+ mk.elf)
#
#   MK_ARCH=rv64 host/minikernel/build.sh -> build/minikernel-rv64/mk.elf
#
#   MK_ARCH=arm64 host/minikernel/build.sh -> build/minikernel-arm64/mk.elf
#
#   MK_ONLY=edu host/minikernel/build.sh -> build/minikernel/mk+edu.bin
#       only the common modules and the drop-in group groups/edu
#
# This script declares objects. make then compiles what changed, MK_JOBS (4)
# at a time. Use a new build directory after changing the compiler.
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
# groups/*/build.sh adds the drop-in groups. See groups/README.md.
#
# Copyright (c) 2026 the UDI-X port authors.
# SPDX-License-Identifier: BSD-3-Clause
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
# Builds in one directory take turns.
if command -v flock >/dev/null 2>&1; then exec 9>"$OUT/lock"; flock 9; fi
SUFFIX=${MK_ONLY:++$MK_ONLY}
[ -z "$MK_ONLY" ] || [ -f "$HERE/groups/$MK_ONLY/coverage" ] ||
  { echo "MK_ONLY: no drop-in group '$MK_ONLY'" >&2; exit 2; }
# run-qemu.sh refuses the image of an earlier build if this one fails.
echo failed > "$OUT/status$SUFFIX"
FREE="-ffreestanding -fno-builtin -nostdinc -isystem $($CC -print-file-name=include) -fno-tree-loop-distribute-patterns"
CFLAGS="$ARCH $FREE -O2 -g -Wall -Wno-unused -DSTATIC=static -DUDI_VERSION=0x101 -fno-common ${MK_CFLAGS:-}"
INC="-I$HERE/osdep -I$HERE/kernel -I$T/env/common -I$T/pub_include"

# Objects are declared one per line, tab separated (see rules.awk). Two groups
# may declare the same object as long as they build it the same way.
DECL=$OUT/objects$SUFFIX.txt; : > "$DECL"
MODS=$OUT/modules$SUFFIX.txt; : > "$MODS"
COMMON=
compile() { printf 'cc\t%s\t%s\t%s\n' "$1" "$2" "$3" >> "$DECL"; }
# cc1 <name> <source> <flags>: one object, its symbols visible to the kernel
cc1() { o=$1 s=$2; shift 2
  compile "o/$o.o" "$s" "$CC $CFLAGS $INC $*"
  COMMON="$COMMON $o "; }
# drv <name> "<sources>" <flags>: one relocatable module object. Only public
# UDI headers and driver-local headers are on its path. A driver's globals are
# private to it (each virtio driver links its own transport).
drv() { n=$1 srcs=$2; shift 2; objs=
  for s in $srcs; do b=$(basename "$s" .c)
    compile "p/${n}_$b.o" "$s" "$CC $CFLAGS -I$T/pub_include $*"
    objs="$objs p/${n}_$b.o"; done
  printf 'driver\to/drv_%s.o\t%s\n' "$n" "$objs" >> "$DECL"; }

# the kernel
compile o/k_boot.o "$PLATFORM/boot.S" "$CC $ARCH"
if [ "$MACHINE" = aarch64elf ]; then
  compile o/k_vectors.o "$PLATFORM/vectors.S" "$CC $ARCH"
fi
cc1 k_intr "$PLATFORM/intr.c" -std=gnu99 -Wextra
if [ "$MACHINE" != elf_x86_64 ]; then
  cc1 k_ecam "$HERE/kernel/virt_pci.c" -std=gnu99 -Wextra
  cc1 k_dt "$HERE/kernel/virt_dt.c" -std=gnu99 -Wextra -I$T/mapper/common/platform
fi
for f in console mm pci plat group main; do
  cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra -I$T/mapper/common/platform
done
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

# The platform bus, for devices in the device tree of the virt machines and for a
# framebuffer that the boot loader has set up
P=$T/mapper/common/platform
cc1 plat_fdt $P/fdt.c -std=c90 -pedantic
cc1 plat_dt $P/plat_dt.c -std=c90 -pedantic -I$P -I$T/meta/platform
cc1 plat_fb $P/plat_fb.c -std=c90 -pedantic -I$P -I$T/meta/platform
cc1 os_platform "$HERE/osdep/mk_platform.c" -std=c90 -pedantic -Wextra -I$P -I$T/meta/platform \
  -DUDI_PHYSIO_VERSION=0x101
# drv, because its globals have the names of the PCI bridge's
drv platmap $T/mapper/common/bridge/udi_bridge.c $INC -I$T/mapper/common/bridge -I$P -I$T/meta/platform \
  -Dudi_init_info=platmap_init_info -DBRIDGE_MAPPER_BRIDGE_META=1 -DBRIDGE_MAPPER_PLATFORM=1 \
  -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101
PLAT=$P/udiprops.txt:platmap_init_info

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
[ -n "$MK_ONLY" ] || build_usbd usbd_rndis -DUSBD_RNDIS_FIRST
drv umass "$D/udi_umass/umass.c" -std=c90 -pedantic -I$T/meta/usbdi -Dudi_init_info=umass_init_info
drv uhid "$D/udi_uhid/uhid.c" -std=c90 -pedantic -I$T/meta/usbdi -I$T/meta/input -Dudi_init_info=uhid_init_info
drv cdce "$D/udi_cdce/cdce.c" -std=c90 -pedantic -I$T/meta/usbdi -I$D/usbnet -Dudi_init_info=cdce_init_info
drv sdhci "$D/udi_sdhci/sdhci.c" -std=c90 -pedantic -I$T/meta/mmc -Dudi_init_info=sdhci_init_info
drv sdmmc "$D/udi_sdmmc/sdmmc.c" -std=c90 -pedantic -I$T/meta/mmc -I$T/meta/blk -Dudi_init_info=sdmmc_init_info
drv blkpart "$D/udi_blkpart/blkpart.c" -std=c90 -pedantic -I$T/meta/blk -Dudi_init_info=blkpart_init_info
drv bochs "$D/udi_bochs_display/bochs.c" -std=c90 -pedantic -I$T/meta/display -Dudi_init_info=bochs_init_info
drv hda "$D/udi_hda/hda.c" -std=c90 -pedantic -I$T/meta/audio -Dudi_init_info=hda_init_info

# ---- drop-in groups: groups/README.md describes these helpers ----
# meta <name> [flags]: a metalanguage from udiref-2001-09-30/meta
meta() { m=$1; shift
  case $COMMON in *" meta_$m "*) return ;; esac
  cc1 "meta_$m" "$T/meta/$m/udi_x_$m.c" "-I$T/meta/$m" "-Dudi_meta_info=udi_x_${m}_meta_info" "$@"
  register 1 "$T/meta/$m/udiprops.txt:udi_x_${m}_meta_info"; }
# mapper <name> [flags]: a shared OS-side mapper from mapper/
mapper() { m=$1; shift
  case $COMMON in *" map_$m "*) return ;; esac
  cc1 "map_$m" "$HERE/mapper/${m}map_mk.c" -std=c90 -Wextra "-Dudi_init_info=${m}map_init_info" "$@"
  register 2 "$HERE/mapper/$m.txt:${m}map_init_info"; }
# module <manifest>:<init_info>: a driver or a private mapper of this group
module() { case $1 in /*) register 3 "$1" ;; *) register 3 "$G/$1" ;; esac; }
# gio_client <gio_type>...: the shared udi_gio client (mapper/mk_gio.h)
gio_client() {
  cc1 map_gio "$HERE/mapper/giomap_mk.c" -std=c90 -Wextra -Dudi_init_info=giomap_init_info
  f=$OUT/gio_$(echo "$*" | tr ' ' +).txt
  { cat "$HERE/mapper/gio.txt"
    for t in "$@"; do echo "device 101 1 gio_type string $t"; done; } > "$f"
  register 2 "$f:giomap_init_info"; }
register() { printf '%s\t%s\t%s\n' "$1" "$2" "$GROUP" >> "$MODS"; }
# guest "<sources>" [flags]: the group's test code, and its private mappers.
# Only *_init_info symbols and the MK_GROUP entry are visible outside.
guest() { srcs=$1; shift
  for s in $srcs; do b=$(basename "$s" .c)
    case $s in /*) ;; *) s=$G/$s ;; esac
    compile "p/$GROUP+$b.o" "$s" "$CC $CFLAGS $INC -std=gnu99 -Wextra -I$HERE/mapper -I$G $*"
    GUEST="$GUEST p/$GROUP+$b.o"; done; }

for G in "$HERE"/groups/${MK_ONLY:-*}; do
  [ -f "$G/coverage" ] || continue
  GROUP=${G##*/}
  case " $(sed -n 's/#.*//; s/^archs[[:space:]]\{1,\}//p' "$G/coverage") " in
    *" ${MK_ARCH:-x86_64} "*) ;;
    *) [ -z "$MK_ONLY" ] || { echo "group $GROUP does not support ${MK_ARCH:-x86_64}" >&2; exit 2; }
       continue ;;
  esac
  # A subshell, so that groups cannot see each other's variables.
  ( GUEST=
    . "$G/build.sh"
    [ -n "$GUEST" ] || { echo "groups/$GROUP/build.sh declares no guest code" >&2; exit 1; }
    printf 'group\to/group_%s.o\t%s\n' "$GROUP" "$GUEST" >> "$DECL" )
done
# Metalanguages, mappers, then the rest in the order given. Each module names
# the groups it is for (path:symbol@group,group).
EXTRA=$(sort -s -k1,1n "$MODS" | awk -F'\t' '
  !($2 in groups) { order[++n] = $2; groups[$2] = $3; next }
  !index("," groups[$2] ",", "," $3 ",") { groups[$2] = groups[$2] "," $3 }
  END { for (i = 1; i <= n; i++) print order[i] "@" groups[order[i]] }')

# The static module table: env first, metas, mappers (parents), drivers. The
# platform bus is last. A driver takes the devices that match when it is
# loaded, and several virtio drivers also match any virtio,mmio slot. With all
# of them loaded, the management agent picks the best.
python3 -I "$R/tools/gen_sprops.py" --target mk -o "$OUT/mk_modules$SUFFIX.new" \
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
  $D/udi_xhci/udiprops.txt:xhci_init_info $PC_DRV $EXTRA $PLAT
cmp -s "$OUT/mk_modules$SUFFIX.new" "$OUT/mk_modules$SUFFIX.c" ||
  cp "$OUT/mk_modules$SUFFIX.new" "$OUT/mk_modules$SUFFIX.c"
cc1 "os_modules$SUFFIX" "$OUT/mk_modules$SUFFIX.c"

# Compile and link. Both bus profiles export usbd_init_info: each image gets one.
IMAGES=mk$SUFFIX
[ -n "$MK_ONLY" ] || IMAGES="mk mk-rndis"
LC_ALL=C sort -u "$DECL" | awk -v out="$OUT" -v images="$IMAGES" -v prefix="$CROSS" \
  -v ldflags="-m $MACHINE" -v script="$PLATFORM/kernel.ld" -f "$HERE/rules.awk" > "$OUT/rules$SUFFIX.mk"
env -u MAKEFLAGS -u MFLAGS -u MAKELEVEL make -r -s -j"${MK_JOBS:-4}" -f "$OUT/rules$SUFFIX.mk"
echo ok > "$OUT/status$SUFFIX"
