#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -f "$out"/*.o "$out/check"; rmdir "$out"' EXIT
t=udiref-2001-09-30
cc=${CC:-cc}
set -- -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined \
       -fno-sanitize-recover=all -I"$t/pub_include" -I"$t/env/common" \
       -I"$t/meta/rtc" -I"$t/meta/usbdi"
for src in tegra_pwm/pwm tegra_rtc/rtc ramoops/ramoops tegra_i2c/normal tegra_i2c/packet f3307/modem; do
    name=${src#*/}
    "$cc" "$@" -std=c90 -Dudi_init_info="${name}_init" -c "drivers/udi_$src.c" -o "$out/$name.o"
done
"$cc" "$@" -std=c99 -no-pie tests/ac100/host.c tests/ac100/platform.c \
    tests/ac100/usb.c "$out"/*.o -o "$out/check"
timeout 30 "$out/check"
