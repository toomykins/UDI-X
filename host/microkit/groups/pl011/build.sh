# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# Read by ../../build.sh, which explains the helpers.
program timer "$HERE/timer.c"
program client "$G/client.c $LOOP" "-I$HERE/mapper"
. "$G/uart.sh"
