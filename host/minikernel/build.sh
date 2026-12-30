#!/bin/sh
# host/minikernel/build.sh -- build the minikernel with UDI hosted in it.
#
#   host/minikernel/build.sh            -> build/minikernel/mk.bin (+ mk.elf)
#
#   MK_ARCH=rv64 host/minikernel/build.sh -> build/minikernel-rv64/mk.elf
#
# One image: the kernel (kernel/), the UDI environment (env/common + the
# minikernel osdep, osdep/), the interface libraries, the common PCI bridge
# mapper, four OS-side mappers (NICs, disks, input and entropy) and the drivers:
#   drivers/udi_vionet, udi_vioblk, udi_vioinput, udi_viorng   virtio
#   drivers/udi_em                                              e1000
#   drivers/udi_nvme                                            NVMe
#   drivers/udi_ahci (+ drivers/common/sat)                     AHCI
#   drivers/udi_xhci, udi_ehci, udi_uhci, udi_ohci             USB controllers
#   drivers/udi_usbd, udi_umass, udi_uhid                      USB bus and devices
# Every module is linked statically; the module table comes from each
# udiprops.txt. Drivers are built freestanding with -std=c90 -pedantic.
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
  *) echo "MK_ARCH must be x86_64 or rv64" >&2; exit 2 ;;
esac
ARCH="$ARCH -fno-pie -fno-stack-protector"
mkdir -p "$OUT/o" "$OUT/p"
rm -f "$OUT"/o/*.o "$OUT"/p/*.o "$OUT/mk.bin" "$OUT/mk.elf"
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
cc1 k_intr "$PLATFORM/intr.c" -std=gnu99 -Wextra
if [ "$MACHINE" = elf64lriscv ]; then
  cc1 k_ecam "$PLATFORM/pci.c" -std=gnu99 -Wextra
fi
for f in console mm pci main; do cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra; done
for f in test usb input nvme rng; do
  cc1 k_$f "$HERE/kernel/$f.c" -std=gnu99 -Wextra -I$HERE/mapper -I$T/mapper/common/disk
done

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
cc1 map_rng "$HERE/mapper/rngmap_mk.c" -std=c90 -Wextra -Dudi_init_info=rngmap_init_info
cc1 map_input $HERE/mapper/inputmap_mk.c -I$T/meta/input -std=c90 -pedantic -Wextra -Dudi_init_info=inputmap_init_info
cc1 map_bridge  $T/mapper/common/bridge/udi_bridge.c -I$T/mapper/common/bridge -Dudi_init_info=bridge_mapper_init_info \
  -DBRIDGE_MAPPER_BRIDGE_META=1 -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101
cc1 map_netmap  $HERE/mapper/netmap_mk.c -I$HERE/mapper -I$T/mapper/common/net \
  -Dudi_init_info=netmap_init_info -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
# Allow writes to QEMU scratch images.
cc1 map_scsimap "$HERE/mapper/scsimap_mk.c" -std=c90 -I"$T/mapper/common/disk" \
  -Dudi_init_info=scsimap_init_info -DSCSIMAP_ARM

# the drivers, unmodified
VIO=$D/virtio
drv viorng "$VIO/virtio.c $D/udi_viorng/viorng.c" -std=c90 -pedantic -I$VIO -Dudi_init_info=viorng_init_info
drv vioinput "$VIO/virtio.c $D/udi_vioinput/vioinput.c" -std=c90 -pedantic -I$VIO -I$T/meta/input \
  -Dudi_init_info=vioinput_init_info
drv vionet "$VIO/virtio.c $D/udi_vionet/vionet.c" -std=c90 -pedantic -I$VIO -Dudi_init_info=vionet_init_info
drv vioblk "$VIO/virtio.c $D/udi_vioblk/vioblk.c $D/udi_vioblk/vioblk_scsi.c" -std=c90 -pedantic \
  -I$VIO -I$D/udi_vioblk -Dudi_init_info=vioblk_init_info -DUDI_SCSI_VERSION=0x101
drv em "$D/udi_em/em.c" -std=c90 -pedantic -I$D/udi_em -Dudi_init_info=em_init_info
drv nvme "$D/udi_nvme/nvme.c $D/udi_nvme/nvme_scsi.c" -std=c90 -pedantic \
  -I$D/udi_nvme -Dudi_init_info=nvme_init_info
drv ahci "$D/udi_ahci/ahci.c $D/common/sat/sat.c" -std=c90 -pedantic -I$D/udi_ahci -I$D/common/sat \
  -Dudi_init_info=ahci_init_info -DUDI_SCSI_VERSION=0x101 -DUDI_PCI_VERSION=0x101 -DUDI_PHYSIO_VERSION=0x101

for hc in xhci ehci uhci ohci; do
  drv "$hc" "$D/udi_$hc/$hc.c" -std=c90 -pedantic -I$T/meta/usbhc -Dudi_init_info=${hc}_init_info
done
drv usbd "$D/udi_usbd/usbd.c" -std=c90 -pedantic -I$T/meta/usbhc -I$T/meta/usbdi -Dudi_init_info=usbd_init_info
drv umass "$D/udi_umass/umass.c" -std=c90 -pedantic -I$T/meta/usbdi -Dudi_init_info=umass_init_info
drv uhid "$D/udi_uhid/uhid.c" -std=c90 -pedantic -I$T/meta/usbdi -I$T/meta/input -Dudi_init_info=uhid_init_info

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
  $T/mapper/common/bridge/udiprops.txt:bridge_mapper_init_info \
  $HERE/mapper/rng.txt:rngmap_init_info \
  $HERE/mapper/input.txt:inputmap_init_info \
  $HERE/mapper/net.txt:netmap_init_info \
  $HERE/mapper/scsi.txt:scsimap_init_info \
  $D/udi_viorng/udiprops.txt:viorng_init_info \
  $D/udi_vioinput/udiprops.txt:vioinput_init_info \
  $D/udi_vionet/udiprops.txt:vionet_init_info \
  $D/udi_vioblk/udiprops.txt:vioblk_init_info \
  $D/udi_em/udiprops.txt:em_init_info \
  $D/udi_nvme/udiprops.txt:nvme_init_info \
  $D/udi_ahci/udiprops.txt:ahci_init_info \
  $D/udi_uhid/udiprops.txt:uhid_init_info \
  $D/udi_umass/udiprops.txt:umass_init_info \
  $D/udi_usbd/udiprops.txt:usbd_init_info \
  $D/udi_uhci/udiprops.txt:uhci_init_info \
  $D/udi_ohci/udiprops.txt:ohci_init_info \
  $D/udi_ehci/udiprops.txt:ehci_init_info \
  $D/udi_xhci/udiprops.txt:xhci_init_info
cc1 os_modules "$OUT/mk_modules.c"

# a driver's globals are private to it (each virtio driver links its own transport)
for o in "$OUT"/o/drv_*.o; do
  ii=$("${CROSS}nm" "$o" | awk '$2 ~ /^[DRB]$/ && $3 ~ /_init_info$/ {print $3}')
  [ "$(echo "$ii" | grep -c .)" = 1 ] || { echo "$o: want one *_init_info, got: $ii"; exit 1; }
  "${CROSS}objcopy" -G "$ii" "$o"
done

"${CROSS}ld" -m "$MACHINE" -nostdlib -z max-page-size=4096 --no-warn-rwx-segments -T "$PLATFORM/kernel.ld" \
  -o "$OUT/mk.elf" "$OUT"/o/*.o
"${CROSS}objcopy" -O binary "$OUT/mk.elf" "$OUT/mk.bin"
"${CROSS}nm" -u "$OUT/mk.elf" | grep . && { echo "undefined symbols"; exit 1; }
echo "built $OUT/mk.bin ($(stat -c %s "$OUT/mk.bin") bytes); warnings: $(grep -c 'warning:' "$LOG")"
