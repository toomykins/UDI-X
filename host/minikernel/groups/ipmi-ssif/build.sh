# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv i801 "$D/udi_i801/i801.c" -std=c90 -pedantic -Wextra -I$D/common/i2c -Dudi_init_info=i801_init_info
module "$D/udi_i801/udiprops.txt:i801_init_info"
drv i2cbus "$D/udi_i2cbus/i2cbus.c $D/common/i2c/i2c_client.c $D/common/gio/gio_children.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=i2cbus_init_info
module "$D/udi_i2cbus/udiprops.txt:i2cbus_init_info"
drv ssif "$D/udi_ssif/ssif.c $D/common/i2c/i2c_client.c $D/common/gio/gio_children.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=ssif_init_info
module "$D/udi_ssif/udiprops.txt:ssif_init_info"
gio_client ipmi
module strictbmc.txt:strictbmc_init_info
guest strictbmc.c -std=c90 -Dudi_init_info=strictbmc_init_info "-I$D/common/i2c -I$D/common/gio"
guest "$D/common/gio/gio_children.c"
guest strict.c "-I$D/udi_ipmi"
guest "test.c $HERE/groups/common/ipmi_test.c" "-I$D/udi_ipmi -I$HERE/groups/common"
