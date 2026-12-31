# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
MACHINE=q35
. "$HERE/groups/common/tpm.sh"
IRQ=5
if [ "$VARIANT" = wrongirq ]; then
  # Polling still gets the responses. The guest has to notice that no
  # interrupt arrives on the declared line.
  IRQ=7 GUEST_FAILS=1
fi
[ "$VARIANT" != altered ] || GUEST_FAILS=1
DEV="$TPM_DEV -device tpm-tis,tpmdev=tpm0,irq=$IRQ"

verify() {
  bindings udi_tpm 1
  bindings giomap 1
  want "^isa 5043:0c31 reg0 mem fed40000\+5000 irq 5\$" "declaration of the TPM"
  FAMILY=2\.0
  [ "$VARIANT" != tpm12 ] || FAMILY=1\.2
  want "^udi_tpm: TPM $FAMILY, FIFO, vendor 1014 device 0001 rev 01, interrupts\$" "TPM"
  if [ "$VARIANT" = altered ]; then
    result 1
    want "^FAIL: tpm: pcr [0-9a-f]*: the TPM has [0-9a-f]*\$" "report of the altered PCR"
    return
  fi
  want "^udi_tpm: the TPM hangs in a command\$" "report of the hanging TPM"
  reject "^udi_tpm: (protocol|bind|finished without)" "trouble in the driver"
  if [ "$VARIANT" = wrongirq ]; then
    result 11
    want "^FAIL: tpm: only 0 interrupts on line 5\$" "report of the missing interrupts"
    want "^udi_tpm: unbound after [1-9][0-9]* commands and 0 interrupts\$" "driver unbind"
    return
  fi
  result 12
  want "^udi_tpm: unbound after [1-9][0-9]* commands and [1-9][0-9]* interrupts\$" "driver unbind"
}
