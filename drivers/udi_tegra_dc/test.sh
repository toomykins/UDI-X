#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

set -eu
cd "$(dirname "$0")"
t=../../udiref-2001-09-30
out=$(mktemp -d)
trap 'rm -f "$out/test" "$out/scanout.o" "$out/display.o"; rmdir "$out"' EXIT
set -- -std=c90 -pedantic -Wall -Wextra -Werror \
       -I"$t/env/common" -I"$t/pub_include" -I"$t/meta/display"
"${CC:-cc}" "$@" -fsanitize=address,undefined -no-pie scanout.c display.c test.c -o "$out/test"
"$out/test"
clang "$@" --target=armv7a-none-eabi -mcpu=cortex-a9 -ffreestanding \
    -c scanout.c -o "$out/scanout.o"
clang "$@" --target=armv7a-none-eabi -mcpu=cortex-a9 -ffreestanding -c display.c -o "$out/display.o"
