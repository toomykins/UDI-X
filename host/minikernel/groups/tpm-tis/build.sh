# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv tpm "$D/udi_tpm/tpm.c $D/udi_tpm/tpm_core.c" -std=c90 -pedantic -Wextra -Dudi_init_info=tpm_init_info
module "$D/udi_tpm/udiprops.txt:tpm_init_info"
gio_client tpm
guest "test.c $HERE/groups/common/tpm_test.c" "-I$HERE/groups/common -I$D/udi_tpm"
