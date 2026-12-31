# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# Read by ../../build.sh, which explains the helpers.
. "$G/disk.sh"
program timer "$HERE/timer.c"
program client "$G/client.c $LOOP" $SDDF
twin disk rodisk
