# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One adapter with six devices; target 4 is absent. The second adapter, of
# the other model and without devices, shares the interrupt line: four slots
# apart is the same line on all three machines.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
CHIP=lsi53c895a OTHER=lsi53c810
[ "$VARIANT" != c810 ] || { CHIP=lsi53c810 OTHER=lsi53c895a; }
[ "$VARIANT" != badimage ] || GUEST_FAILS=1

drive() {	# <target> <product> <device> <-drive options>
  DEV="$DEV -drive if=none,id=d$1,format=raw,file=$RUN/disk$1.img$4"
  DEV="$DEV -device $3,id=t$1,bus=hba.0,scsi-id=$1,drive=d$1,vendor=UDI-X,product=$2,ver=1.0"
}
DEV="-device $CHIP,id=hba,bus=$BUS,addr=5 -device $OTHER,id=idle,bus=$BUS,addr=9"
drive 0 DISK-A scsi-hd ""
drive 1 DISK-B scsi-hd ""
drive 2 CDROM scsi-cd ",readonly=on"
drive 3 LOCKED scsi-hd ",readonly=on"
# After a transfer of 64 KiB the next one has to wait for about two seconds.
# drive.py makes it slower for two of the tests.
drive 5 RAWDISK scsi-hd ",throttling.bps-total=32768"
drive 6 UNPLUG scsi-hd ""
DEV="$DEV -D $RUN/trace.log -trace lsi_reselect -trace lsi_bad_selection"
DEV="$DEV -trace lsi_do_msgout_abort -trace lsi_do_msgout_busdevicereset"
DEV="$DEV -trace lsi_do_msgout_clearqueue"
DRIVE=drive.py

prepare() {
  : > "$RUN/trace.log"
  for t in 0 1 2 3 5 6; do disk $t; done
  if [ "$VARIANT" = badimage ]; then
    # one byte in block 1234 of DISK-A
    printf X | dd of="$RUN/disk0.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc status=none
  fi
  keep "$RUN/disk2.img"
  keep "$RUN/disk3.img"
  keep "$RUN/disk6.img"
}

verify() {
  bindings lsi53c8xx 2
  bindings lsiraw 1
  unchanged "$RUN/disk2.img"
  unchanged "$RUN/disk3.img"
  unchanged "$RUN/disk6.img"
  if [ "$VARIANT" = badimage ]; then
    result 1
    want "^FAIL: lsi53c8xx DISK-A: block 1234 differs\$" "report of the changed byte"
    return
  fi
  result 17
  # QEMU's own account of what happened on the bus
  # On x86-64 SeaBIOS has looked for disks behind the 53C895A before, so the
  # absent target 4 proves nothing. Target 6 has been removed since: the empty
  # adapter's scan and the read after the removal both miss it, the read last.
  n=$(grep -c "lsi_bad_selection.* 6\$" "$RUN/trace.log" || true)
  [ "$n" -ge 2 ] || fail "$n failed selections of target 6"
  grep "lsi_bad_selection" "$RUN/trace.log" | tail -n 1 | grep -q " 6\$" ||
    fail "the removed target 6 was not the last failed selection"
  n=$(grep -c "lsi_reselect" "$RUN/trace.log" || true)
  [ "$n" -ge 100 ] || fail "only $n reselections"
  # ABORT: write overrun, read timeout, abort task set, unbind
  n=$(grep -c "lsi_do_msgout_abort" "$RUN/trace.log" || true)
  [ "$n" -eq 4 ] || fail "$n ABORT messages instead of 4"
  grep -q "lsi_do_msgout_clearqueue" "$RUN/trace.log" || fail "no CLEAR QUEUE message"
  grep -q "lsi_do_msgout_busdevicereset" "$RUN/trace.log" || fail "no BUS DEVICE RESET message"
  count "^lsi53c8xx: unbound after [0-9]+ commands, [0-9]+ interrupts" 2 "adapters unbound"
}
