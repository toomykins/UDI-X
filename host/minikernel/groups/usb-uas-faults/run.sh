# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A UAS device with an ordinary disk (LUN 0) and one limited to ten requests a
# second for the test client in ../usb-uas/pd.c (LUN 1). High speed, as in
# ../usb-uas/run.sh.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
HC=qemu-xhci,id=hc,bus=$BUS,p2=6,p3=1 PORT=3
[ "$VARIANT" != ehci ] || HC=ich9-usb-ehci1,id=hc,bus=$BUS PORT=2
DEV="-device $HC -device usb-uas,id=uas0,bus=hc.0,port=$PORT"
DEV="$DEV -object throttle-group,id=limit,x-iops-total=10"
DEV="$DEV -blockdev driver=file,node-name=read,read-only=on,filename=$RUN/disk1.img"
DEV="$DEV -blockdev driver=file,node-name=file,read-only=on,filename=$RUN/disk3.img"
DEV="$DEV -blockdev driver=throttle,node-name=slow,read-only=on,throttle-group=limit,file=file"
DEV="$DEV -device scsi-hd,bus=uas0.0,lun=0,vendor=UDI-X,product=FLTREAD,ver=1.0,drive=read"
DEV="$DEV -device scsi-hd,bus=uas0.0,lun=1,vendor=UDI-X,product=FLTSLOW,ver=1.0,drive=slow"
DRIVE=drive.py

prepare() {
  for n in 1 3; do disk $n 4096; keep "$RUN/disk$n.img"; done
}

verify() {
  bindings udi_uas 1
  bindings scsimap 1
  bindings uas_faults_pd 1
  for n in 1 3; do unchanged "$RUN/disk$n.img"; done
  count "^udi_uas: IU 03 for unknown tag 65535 ignored\$" 1 "answer with a wrong tag"
  count "^udi_uas: command refused, response 09\$" 1 "refused command"
  count "^udi_uas: status pipe: usb result 2\$" 1 "time-out of the status pipe"
  count "^udi_uas: command pipe: usb result 8\$" 1 "error of the command pipe"
  count "^udi_uas: command pipe: usb result 1\$" 1 "stalled command pipe"
  count "^udi_uas: data pipe: usb result 8\$" 1 "error of a data pipe"
  count "^udi_uas: task management 01: response 04\$" 2 "refused ABORT TASK"
  count "^udi_uas: task management 08: response 04\$" 1 "refused LOGICAL UNIT RESET"
  count "^udi_uas: no answer to task management 01\$" 1 "ABORT TASK without an answer"
  count "^udi_uas: out of service: a logical unit reset failed\$" 1 "device out of service"
  count "^udi_uas: out of service" 1 "device out of service"
  count "^udi_uas: not bound: no four pipes " 1 "refusal of a shared endpoint"
  count "^udi_uas: only the first 16 of 536870910 logical units\$" 1 "impossible list of units"
  # before the first unplug, and of the last device
  count "^udi_uas: 2 logical units\$" 2 "two logical units"
  # a command that went wrong on the way is aborted, too
  want "^udi_uas: unbound: [0-9]+ commands, 8 at a time, 7 aborts, 3 resets\$" \
    "unbind after seven aborts and three resets"
  result 9
}
