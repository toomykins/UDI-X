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
    for build in "" -DRT_WATCH; do
        # shellcheck disable=SC2046,SC2086
        "$cc" -std=c99 -Wall -Wextra -Wno-unused-parameter -Werror -no-pie -O1 -g \
            -fsanitize=address,undefined -fno-sanitize-recover=all \
            -DUDI_VERSION=0x101 -DRT_STATION $build -Iudiref-2001-09-30/pub_include \
            $(printf -- '-I%s ' udiref-2001-09-30/meta/*/) \
            drivers/udi_rt3070usb/recovery_test.c -o "build/components/rtrecovery-$cc"
        "build/components/rtrecovery-$cc" 2000
    done
    "$cc" -std=c99 -pedantic -Wall -Wextra -Werror -no-pie \
        -fsanitize=address,undefined -fno-sanitize-recover=all \
        drivers/udi_uhid/test.c -o "build/components/hidmouse-$cc"
    "build/components/hidmouse-$cc"
    CC="$cc" sh tests/ac100/run.sh
    for driver in tegra_dc tegra_gpio nvec uccid; do
        CC="$cc" sh "drivers/udi_$driver/test.sh"
    done
done
