# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# Read by ../../build.sh, which explains the helpers. The PDs `uart' and `disk' are
# those of ../pl011 and ../vioblk, but `disk' has the places at which it can be stopped.
CFLAGS="$CFLAGS -DPD_STOPS"
. "$HERE/groups/pl011/uart.sh"
. "$HERE/groups/vioblk/disk.sh"
program timer "$HERE/timer.c"
program supervisor "$HERE/supervisor.c" "-I$HERE/mapper" "-DSEED=${SEED:-1}U"
program echo "$G/echo.c $LOOP" "-I$HERE/mapper"
program client "$G/client.c $LOOP" $SDDF
