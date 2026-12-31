# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# LPT1, LPT2 and a port at 0x268, whose interrupt the guest does not declare.
# Each writes what the printer gets to a file. QEMU's port at 0x3BC does not
# work, as the model takes the three low address bits for the register, and has
# to be refused: its data register would be at 0x3C0, behind the VGA card.
IRQ=7
if [ "$VARIANT" = wrongirq ]; then
  # The driver's timer still moves the data. The guest has to notice that no
  # interrupt arrives on the declared line.
  IRQ=6 GUEST_FAILS=1
fi
DEV="-chardev file,id=printer1,path=lpt1 -device isa-parallel,index=0,irq=$IRQ,chardev=printer1"
DEV="$DEV -chardev file,id=printer2,path=lpt2 -device isa-parallel,index=1,irq=5,chardev=printer2"
DEV="$DEV -chardev file,id=printer3,path=lpt3 -device isa-parallel,index=2,iobase=0x268,irq=3,chardev=printer3"
DEV="$DEV -chardev file,id=printer4,path=lpt4 -device isa-parallel,index=2,irq=3,chardev=printer4"

# printed <port> <text>: the file holds exactly the bytes of $RUN/want<port>.
# Not the end of a pipe: fail() would then only reach a subshell.
printed() {
  [ -s "$RUN/want$1" ] || fail "no expectation for LPT$1"
  if cmp "$RUN/want$1" "$RUN/lpt$1"; then
    echo "PASS: host: LPT$1 printed $(wc -c < "$RUN/lpt$1") bytes, $2"
  else
    fail "LPT$1 printed something else"
  fi
}

verify() {
  bindings udi_parport 3
  bindings giomap 3
  want "^isa 5043:0400 reg0 io 378\+3 irq 7\$" "declaration of LPT1"
  want "^isa 5043:0400 reg0 io 268\+3\$" "declaration of LPT3"
  want "^isa 5043:0400 reg0 io 3bc\+3\$" "declaration of the port at 0x3BC"
  count "^udi_parport: bind failed: no port at this address\$" 1 "refused ports"
  [ -e "$RUN/lpt4" ] && [ ! -s "$RUN/lpt4" ] || fail "the port at 0x3BC printed something"
  count "^udi_parport: parallel port, interrupts\$" 2 "ports with interrupts"
  count "^udi_parport: parallel port, polled\$" 1 "polled ports"
  if [ "$VARIANT" = wrongirq ]; then
    result 1
    want "^FAIL: LPT1: 0 interrupts on line 7 for 201 bursts\$" "report of the missing interrupts"
    want "^udi_parport: no interrupts, using the timer\$" "change to the timer"
    pattern 1 3161 > "$RUN/want1"
    printed 1 "without interrupts"
    return
  fi
  result 9
  reject "^udi_parport: no interrupts" "loss of interrupts"
  # Holding a printer busy makes it print a byte of the guest's choice: 0x11,
  # 0x22, 0x33 and 0x44. What the reset and the unbind stopped is not there.
  { pattern 1 3161; pattern 2 999; printf '\021'; pattern 3 40; printf '\042'
    pattern 4 5; printf '\063'; } > "$RUN/want1"
  printed 1 "none lost, none twice"
  { pattern 12 1500; printf end; } > "$RUN/want2"
  printed 2 "from the port next to it"
  { pattern 13 700; printf '\104'; pattern 14 40; printf end; } > "$RUN/want3"
  printed 3 "from the port without an interrupt"
}
