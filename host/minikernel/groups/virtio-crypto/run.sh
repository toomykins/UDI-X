# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# drive.py computes the expected results with the openssl program and holds
# requests back in the backend by means of its throttle.
DEV="-object cryptodev-backend-builtin,id=crypto0"
DEV="$DEV -device virtio-crypto-pci,cryptodev=crypto0"
DRIVE=drive.py
# The guest flips one bit of a key and has to notice.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

prepare() { command -v openssl >/dev/null 2>&1 || die "this test needs the openssl program"; }

verify() {
  bindings udi_viocrypto 1
  bindings giomap 1
  want "^udi_viocrypto: 1 data queue\(s\), services 7, ciphers 8\$" "device configuration"
  case $VARIANT in
  corrupt)
    result 1
    want "^FAIL: AES-128-CBC encryption: byte 0 is " "report of the wrong ciphertext"
    ;;
  stuck)
    result 3
    want "^udi_viocrypto: the device never answered, 27 DMA pages lost\$" "lost pages"
    ;;
  broken)
    result 4
    want "^udi_viocrypto: device needs a reset " "device failure"
    ;;
  *)
    result 13
    reject "DMA pages lost" "lost pages"
    reject "^udi_viocrypto: close of session " "refusal to close a session"
    count "^udi_viocrypto: request timed out\$" 4 "requests that timed out"
    want "^udi_viocrypto: released .* 8 late," "answers after the client had left"
    ;;
  esac
  [ "$VARIANT" = corrupt ] || want "^udi_viocrypto: unbound \([1-9][0-9]* interrupts\)\$" "driver unbind"
}
