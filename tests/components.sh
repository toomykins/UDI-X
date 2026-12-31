#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Exercise the self-contained driver components without a target OS.
set -eu
cd "$(dirname "$0")/.."
mkdir -p build/components
for cc in gcc clang; do
    "$cc" -std=c90 -pedantic -Wall -Wextra -Werror -no-pie \
        -fsanitize=address,undefined drivers/udi_rt3070usb/test.c \
        -o "build/components/rtframe-$cc"
    "build/components/rtframe-$cc"
    "$cc" -std=c90 -pedantic -Wall -Wextra -Werror -no-pie \
        -fsanitize=address,undefined -DRT_STATION -DRT_WATCH \
        drivers/udi_rt3070usb/look_test.c -o "build/components/rtlook-$cc"
    "build/components/rtlook-$cc"
    "$cc" -std=c99 -pedantic -Wall -Wextra -Werror -no-pie \
        -fsanitize=address,undefined -fno-sanitize-recover=all \
        drivers/udi_uhid/test.c -o "build/components/hidmouse-$cc"
    "build/components/hidmouse-$cc"
    CC="$cc" sh tests/ac100/run.sh
    for driver in tegra_dc tegra_gpio nvec uccid; do
        CC="$cc" sh "drivers/udi_$driver/test.sh"
    done
done
