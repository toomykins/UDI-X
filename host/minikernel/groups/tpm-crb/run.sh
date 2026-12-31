# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
MACHINE=q35
. "$HERE/groups/common/tpm.sh"
[ "$VARIANT" != altered ] || GUEST_FAILS=1
DEV="$TPM_DEV -device tpm-crb,tpmdev=tpm0"

verify() {
  bindings udi_tpm 1
  bindings giomap 1
  want "^isa 5043:0c31 reg0 mem fed40000\+1000\$" "declaration of the TPM"
  want "^udi_tpm: TPM 2\.0, CRB, vendor 1014 device 0000 rev 00, polled\$" "TPM"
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
