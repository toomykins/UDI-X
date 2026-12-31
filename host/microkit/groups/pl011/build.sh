# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# Read by ../../build.sh, which explains the helpers.
program timer "$HERE/timer.c"
program client "$G/client.c $LOOP" "-I$HERE/mapper"

cc uart meta_serial "$T/meta/serial/udi_x_serial.c" "-I$T/meta/serial" -Dudi_meta_info=udi_x_serial_meta_info
cc uart serialmap "$R/host/minikernel/mapper/serialmap_mk.c" -std=c90 -Wextra "-I$T/meta/serial" \
  "-I$R/host/minikernel/mapper" -Dudi_init_info=serialmap_init_info
cc uart port "$HERE/mapper/port.c" -std=c90 -Wextra "-I$T/meta/serial" "-I$HERE/mapper" \
  "-I$R/host/minikernel/mapper" '-DPORT_DRIVER="pl011"'
driver uart pl011 "$R/drivers/udi_pl011/pl011.c" "-I$T/meta/serial"
environment uart "$T/meta/serial/udiprops.txt:udi_x_serial_meta_info" \
  "$R/host/minikernel/mapper/serial.txt:serialmap_init_info" \
  "$R/drivers/udi_pl011/udiprops.txt:pl011_init_info"
