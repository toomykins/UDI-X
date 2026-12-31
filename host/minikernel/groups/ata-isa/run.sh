# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# test.c declares the same ports and lines. q35 has no IDE channels of its
# own, and no PCI interrupt uses line 5 or 7.
DRIVE=../ata-pci/drive.py
. "$HERE/groups/ata-pci/media.sh"
CARD="-device $CFDEV,unit=0,bus=" DISK="-device ide-hd,id=disk0,drive=disk,unit=1,bus="
CDROM="-device ide-cd,drive=cd,unit=0,bus="
FIRST=isa1.0 SECOND=isa2.0 MACHINE=q35 DEV=-nodefaults
case $VARIANT in
  "")	# the two channels of a PC without PCI
    MACHINE=isapc FIRST=ide.0 SECOND=ide.1
    OPTIONS="$OPTIONS -cpu qemu64" ;;
  moved)
    DEV="$DEV -device isa-ide,id=isa1,iobase=0x1e8,iobase2=0x3ee,irq=5"
    DEV="$DEV -device isa-ide,id=isa2,iobase=0x168,iobase2=0x36e,irq=7" ;;
  mixed)
    MACHINE=pc FIRST=ide.0
    DEV="$DEV -device isa-ide,id=isa2,iobase=0x168,iobase2=0x36e,irq=7" ;;
  absent)
    DEV="$DEV -device isa-ide,id=isa1" DRIVE= ;;
  wrongirq)
    # The driver's timer still finds every end of a command. The guest has to
    # notice that no interrupt arrives on the declared line.
    DEV="$DEV -device isa-ide,id=isa1,irq=5 -device isa-ide,id=isa2,iobase=0x170,iobase2=0x376,irq=15"
    DRIVE='' GUEST_FAILS=1 ;;
  badimage)
    DEV="$DEV -device isa-ide,id=isa1 -device isa-ide,id=isa2,iobase=0x170,iobase2=0x376,irq=15"
    GUEST_FAILS=1 ;;
esac
[ "$VARIANT" = absent ] || DEV="$DEV $MEDIA $CARD$FIRST $DISK$FIRST $CDROM$SECOND"

verify() {
  case $VARIANT in
    absent)
      bindings udi_ata 1
      count "^ata: no IDE channel at these registers\$" 1 "refusals of the absent channel"
      want "^ata: 0 devices, interrupts, " "report of the channel without a drive"
      result 2
      return ;;
    moved)
      want "^isa 5043:0600 reg0 io 1e8\+8 reg1 io 3ee\+1 irq 5\$" "declaration of the first channel"
      want "^isa 5043:0600 reg0 io 168\+8 reg1 io 36e\+1 irq 7\$" "declaration of the second channel" ;;
    mixed)
      want "^udi: bound udi_ata +#[01] to pci 00:01\.1\$" "binding to the PCI function" ;;
    "")
      reject "^pci " "PCI function"
      want "^isa 5043:0600 reg0 io 1f0\+8 reg1 io 3f6\+1 irq 14\$" "declaration of the first channel" ;;
  esac
  bindings udi_ata 2
  bindings scsimap 2
  bindings scsimap_cd 1
  want "^udi: bound udi_ata +#[01] to isa 5043:0600\$" "binding to an ISA channel"
  if [ "$VARIANT" = mixed ]; then
    count "^ata: one channel on ISA, registers 1 apart, PIO only\$" 1 "ISA channels"
    want "^ata0\.0: 2003 sectors, LBA28, MWDMA" "CF card with multiword DMA"
  else
    count "^ata: one channel on ISA, registers 1 apart, PIO only\$" 2 "ISA channels"
    want "^ata0\.0: 2003 sectors, LBA28, PIO" "CF card with PIO"
    want "^ata0\.1: 3001 sectors, LBA48, PIO" "disk with PIO"
  fi
  unchanged "$RUN/cd.img"
  case $VARIANT in
    wrongirq)
      result 1
      want "^FAIL: CF card: 0 interrupts on line 14 for [1-9][0-9]* reads\$" \
        "report of the missing interrupts"
      return ;;
    badimage)
      result 1
      want "^FAIL: CF card: block 1234, byte 300 is ff\$" "report of the wrong byte"
      unchanged "$RUN/cf.img"
      unchanged "$RUN/disk.img"
      return ;;
  esac
  result 11
  count "^ata[01]: channel reset " 1 "channel resets"
  count "^ata: unbound\$" 2 "driver unbinds"
}
