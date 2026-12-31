# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv viocrypto "$VIO/virtio.c $D/udi_viocrypto/viocrypto.c" -std=c90 -pedantic -Wextra -I$VIO -Dudi_init_info=viocrypto_init_info
module "$D/udi_viocrypto/udiprops.txt:viocrypto_init_info"
gio_client crypto
guest test.c "-I$D/udi_viocrypto"
