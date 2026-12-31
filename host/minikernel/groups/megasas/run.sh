# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A SAS1078 (megasas) and a SAS2108 (megasas-gen2) on one interrupt line, each
# with the same set of devices. The IDs and tags are those of test.c.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
[ "$VARIANT" != badimage ] || GUEST_FAILS=1

OPTS=
[ "$VARIANT" != jbod ] || OPTS=,use_jbod=on
[ "$VARIANT" != small ] || OPTS=,max_cmds=4,max_sge=16

# scsi <controller> <ID> <drive options> <device options>
scsi() {
  t=$((10 * $1 + $2 + 1))
  DEV="$DEV -drive file=$RUN/disk$t.img,format=raw,if=none,id=d$t$3"
  DEV="$DEV -device $4,drive=d$t,bus=hba$1.0,scsi-id=$2"
}

DEV="-trace enable=megasas_handle_* -trace enable=megasas_init_queue"
DEV="$DEV -trace enable=megasas_abort_frame -trace enable=megasas_dcmd_*"
DEV="$DEV -trace enable=megasas_reset -D $RUN/trace"
for c in 1 2; do
  model=megasas; [ $c = 1 ] || model=megasas-gen2
  DEV="$DEV -device $model,id=hba$c,bus=$BUS,addr=$((4 * c)),hba_serial=MKGEN$c$OPTS"
  scsi $c 0 ,readonly=on scsi-hd,vendor=UDI-X,product=MKLSI$c,ver=1.0
  scsi $c 1 "" scsi-hd,vendor=UDIRAW
  # The limit keeps requests in progress for timeouts, aborts and the unbind.
  scsi $c 2 ,readonly=on,throttling.iops-total=50 scsi-hd,vendor=UDIRAW
  scsi $c 3 ,readonly=on scsi-cd,vendor=UDIRAW
  scsi $c 5 "" scsi-hd,vendor=UDIRAW,logical_block_size=4096,physical_block_size=4096
  [ "$VARIANT" != jbod ] || scsi $c 6 ,readonly=on scsi-hd,vendor=UDIRAW,lun=3
done
# A second SAS1078 without disks. The guest breaks both.
[ "$VARIANT" != badbind ] || DEV="$DEV -device megasas,id=hba3,bus=$BUS,addr=12"

prepare() {
  rm -f "$RUN/trace"
  for c in 1 2; do
    for id in 0 1 2 3 5 6; do
      n=2048; case $id in 1|5) n=4096 ;; esac
      disk $((10 * c + id + 1)) $n
      [ "$VARIANT" != badimage ] || [ $c$id != 21 ] ||
        printf '!' | dd of="$RUN/disk22.img" bs=1 seek=$((3000 * 512 + 300)) conv=notrunc 2>/dev/null
      keep "$RUN/disk$((10 * c + id + 1)).img"
    done
  done
}

# traced <regex> <min> <text>: the device model executed at least so many
traced() {
  n=$(grep -Ec "$1" "$RUN/trace" || true)
  [ "$n" -ge "$2" ] || fail "$n of $2 $3 in QEMU's trace"
}

verify() {
  n=2
  [ "$VARIANT" != badbind ] || n=1
  bindings udi_megasas $n
  bindings scsimap $n
  [ $n = 1 ] || want "^megasas: SAS1078 ready, " "SAS1078"
  want "^megasas: SAS2108 ready, " "SAS2108"
  reject "^megasas: (reply with unknown context|command .* firmware status)" "reply"
  for t in 11 13 14 17 21 23 24 27; do
    unchanged "$RUN/disk$t.img"
  done
  if [ "$VARIANT" = "" ] || [ "$VARIANT" = jbod ]; then
    for c in 1 2; do
      python3 -I "$G/check_writes.py" "$RUN/disk${c}2.img" ${c}2 100+3 256+256 1000+1 \
        2001+77 3000+9 3500+256 4095+1 || fail "written disk ${c}2"
      python3 -I "$G/check_writes.py" "$RUN/disk${c}6.img" ${c}6 80+8 800+256 ||
        fail "written disk ${c}6"
    done
    want "^megasas: unbound: [1-9][0-9]* commands, [1-9][0-9]* interrupts, " "driver unbind"
    count "^xscsi: MKGEN[12]-[lp]d2\.0 unbound: [1-9][0-9]* terminated, [0-9]+ answered, 0 lost\$" \
      2 "unbinds with requests outstanding"
    traced "megasas_abort_frame " 10 "aborts"
    traced "opcode 0x1101000\$" 2 "cache flushes"
    traced "opcode 0x1050000\$" 2 "shutdowns"
    traced "megasas_init_queue .* len 100[08] " 2 "reply queues"
  elif [ "$VARIANT" != badimage ]; then
    for t in 12 16 22 26; do unchanged "$RUN/disk$t.img"; done
  fi
  case $VARIANT in
    "")
      result 21
      traced "megasas_handle_io .*LD Read dev" 200 "LD READ frames"
      traced "megasas_handle_io .*LD Write dev" 16 "LD WRITE frames"
      traced "megasas_handle_scsi .*PD SCSI dev 0/3/0 " 8 "PD frames to the CD drive"
      ;;
    jbod)
      result 23
      ! grep -q "megasas_handle_io " "$RUN/trace" || fail "LD I/O in JBOD mode"
      traced "megasas_handle_scsi .*PD SCSI dev 0/6/3 " 10 "PD frames to LUN 3"
      ;;
    faults)
      result 7
      want "^megasas: firmware state 0xb" "restart noticed"
      count "^megasas: chip reset\$" 1 "chip resets"
      want "^megasas: out of service: firmware fault\$" "SAS1078 fault"
      ;;
    small)
      result 13
      count "^megasas: 2 commands, 65536 bytes each, 4 replies\$" 2 "small controllers"
      ;;
    readonly)
      result 13
      count "^megasas: .*, read-only\$" 2 "read-only controllers"
      ! grep -q "megasas_handle_io .*LD Write" "$RUN/trace" || fail "LD WRITE frames"
      ;;
    badbind)
      result 5
      count "^megasas: bind failed: firmware fault\$" 1 "binds failed by a fault"
      count "^megasas: bind failed: registers read all ones\$" 1 "binds failed without a device"
      reject "^megasas: SAS1078 ready" "SAS1078"
      ;;
    badimage)
      # One wrong byte in a sector of the SAS2108: the guest has to notice.
      result 11
      want "^FAIL: megasas READ\([0-9]+\) disk 22 .* bad sector 3000\$" "report of the bad sector"
      ;;
  esac
}
