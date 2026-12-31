#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
set -eu
cd "$(dirname "$0")"
t=../../udiref-2001-09-30
out=$(mktemp -d)
trap 'rm -f "$out/core" "$out/adapter" "$out/adapter.o" "$out/nvec.o"; rmdir "$out"' EXIT
set -- -std=c90 -pedantic -Wall -Wextra -Werror \
       -I"$t/env/common" -I"$t/pub_include" -I"$t/meta/input"
for test in core adapter; do
    case "$test" in
      core) src=test.c ;;
      adapter) src="adapter.c test_adapter.c" ;;
    esac
    "${CC:-cc}" "$@" -fsanitize=address,undefined -no-pie nvec.c $src -o "$out/$test"
    "$out/$test"
done
for unit in nvec adapter; do
    clang "$@" --target=armv7a-none-eabi -mcpu=cortex-a9 -ffreestanding \
        -c "$unit.c" -o "$out/$unit.o"
done
echo 'NVEC Cortex-A9 objects compiled'
