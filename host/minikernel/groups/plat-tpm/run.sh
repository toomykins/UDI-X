# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
. "$HERE/groups/common/tpm.sh"
[ "$VARIANT" != altered ] || GUEST_FAILS=1
DEV="$TPM_DEV -device tpm-tis-device,tpmdev=tpm0"

verify() {
  count "^plat " 1 "devices on the platform bus"
  bindings plat_map 1
  bindings udi_tpm 1
  bindings giomap 1
  BASE=c000000
  [ "$ARCH" = arm64 ] || BASE=4000000
  want "^plat tpm_tis@0 tcg,tpm-tis-mmio reg0 $BASE\+5000\$" "TPM from the device tree"
  FAMILY=2\.0
  [ "$VARIANT" != tpm12 ] || FAMILY=1\.2
  want "^udi_tpm: TPM $FAMILY, FIFO, vendor 1014 device 0001 rev 01, polled\$" "TPM"
  if [ "$VARIANT" = altered ]; then
    result 1
    want "^FAIL: tpm: pcr [0-9a-f]*: the TPM has [0-9a-f]*\$" "report of the altered PCR"
    return
  fi
  result 11
  want "^udi_tpm: the TPM hangs in a command\$" "report of the hanging TPM"
  reject "^udi_tpm: (protocol|bind)" "trouble in the driver"
  want "^udi_tpm: unbound after [1-9][0-9]* commands and 0 interrupts\$" "driver unbind"
}
