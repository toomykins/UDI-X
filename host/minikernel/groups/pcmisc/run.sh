# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# System control port A belongs to the machine. In the plain boot the "exit
# device" is a second debug console that reads as 0: it keeps what is written
# to it, and the machine goes on.
console() { echo "-chardev file,id=$1,path=$1.bin -device isa-debugcon,chardev=$1,iobase=$2"; }
DRIVE=drive.py
case $VARIANT in
  "") DEV="$(console debug 0xe9) $(console exits 0x501),readback=0 -D trace.log" ;;
  exit)
    MACHINE=q35				# SeaBIOS writes its log to 0x402
    DEV="$(console debug 0x403) -device isa-debug-exit"
    SUCCESS=85 ;;			# 2 * 42 + 1, see test.c
  absent) DEV="$(console debug 0xe9),readback=0x55" DRIVE= ;;
esac

verify() {
  case $VARIANT in
    absent)
      bindings udi_pcmisc 0
      want "^udi_pcmisc: device deb0 reads as 55\$" "refusal of a wrong debug console"
      want "^udi_pcmisc: device deb1 reads as ff\$" "refusal of an absent exit device"
      want "^udi_pcmisc: device 0092 reads as ff\$" "refusal of an absent control port"
      [ ! -s "$RUN/debug.bin" ] || fail "the driver wrote to the wrong device"
      result 1 ;;
    exit)
      bindings udi_pcmisc 3
      bindings giomap 4
      count "^PASS: " 2 "passes"
      # The driver itself ends QEMU, so the guest cannot print its result. The
      # launcher has checked the exit status, which only this driver gives.
      reject "^MK GROUP RESULT" "end of the test"
      checked=1 ;;
    *)
      bindings udi_pcmisc 3
      bindings giomap 4
      count "^mk: minikernel " 2 "starts of the kernel"
      result 3 ;;
  esac
}
