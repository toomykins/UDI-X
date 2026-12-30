#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# These fixtures drive the device models directly. No UDI host is linked.
set -eu
cd "$(dirname "$0")"
out=../../../build/usb-models
mkdir -p "$out"
check() {
    model=$1
    shift
    "${CC:-gcc}" -std=gnu99 -g -O1 -Wall -Wextra -Werror -no-pie \
        -fsanitize=address,undefined -fno-sanitize-recover=all \
        "$model.c" "${model}_selftest.c" "$@" -o "$out/$model"
    # Negative cases intentionally trigger device diagnostics.
    if ! timeout 60 "$out/$model" >"$out/$model.log" 2>&1; then
        cat "$out/$model.log" >&2
        exit 1
    fi
    printf '%s: ' "$model"
    tail -1 "$out/$model.log"
}
check uhci uvc.c
check ehci uvc.c
check xhci
check usbdev_cdc
check usbdev_ure
check usbdev_smsc
