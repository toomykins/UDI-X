# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The devices, files and checks of ../fwcfg, on q35 for x86-64.
MOVE=move
. "$HERE/groups/fwcfg/run.sh"
[ "$ARCH" != x86_64 ] || MACHINE=q35
