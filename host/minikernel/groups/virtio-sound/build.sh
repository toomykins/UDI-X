# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv viosnd "$VIO/virtio.c $D/udi_viosnd/viosnd.c" -std=c90 -pedantic -Wextra "-I$VIO" \
  "-I$T/meta/audio" -Dudi_init_info=viosnd_init_info
module "$D/udi_viosnd/udiprops.txt:viosnd_init_info"
# The shared audio client has no terminals, no raw status and no say in when it
# binds, so this group brings its own.
guest client.c "-I$T/meta/audio" -DUDI_X_AUDIO_VERSION=0x091 -Dudi_init_info=sndclient_init_info
module client.txt:sndclient_init_info
guest "test.c capture.c faults.c common.c" "-I$VIO" "-I$T/meta/audio" -DUDI_X_AUDIO_VERSION=0x091
