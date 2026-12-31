# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# For the run.sh of a TPM's group: a software TPM behind QEMU's device, with
# tpm_backend.py in between. TPM is swtpm's family option.
#	-device tpm-tis,tpmdev=tpm0
# The launcher has no hook after QEMU, but the TPM ends with it.
TPM=
[ "$VARIANT" != tpm12 ] || TPM=--tpm12
TPM_DEV="-chardev socket,id=tpm,path=tpm -tpmdev emulator,id=tpm0,chardev=tpm"
DRIVE=../common/tpm.py

prepare() {
  command -v swtpm >/dev/null || die "this test needs swtpm"
  timeout $((${MK_TIMEOUT:-120} + 30)) python3 -I "$HERE/groups/common/tpm_backend.py" \
    "$RUN" $TPM >"$RUN/swtpm.log" 2>&1 8>&- &
  n=0
  until [ -S "$RUN/tpm" ]; do
    n=$((n + 1))
    [ "$n" -lt 300 ] || die "the software TPM does not start: $(cat "$RUN/swtpm.log")"
    sleep 0.1
  done
}
