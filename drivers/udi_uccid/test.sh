#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The driver against a random reader and client. Arguments: see test.c.

set -eu
cd "$(dirname "$0")"
t=../../udiref-2001-09-30
out=$(mktemp -d)
trap 'rm -f "$out/test"; rmdir "$out"' EXIT
"${CC:-cc}" -std=c99 -pedantic -Wall -Wextra -Werror -O1 -g -no-pie \
    -fsanitize=address,undefined -fno-sanitize-recover=all \
    -I"$t/env/common" -I"$t/pub_include" -I"$t/meta/usbdi" test.c -o "$out/test"
"$out/test" "$@"
