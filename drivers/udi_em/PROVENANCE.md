# drivers/udi_em: provenance

| What | Source | Licence |
|---|---|---|
| Register map, bits, legacy descriptors (`em_hw.h`, `em.c`) | Intel's public documentation: *PCI/PCI-X Family of Gigabit Ethernet Controllers Software Developer's Manual* (8254x), *82574 GbE Controller Datasheet*, I217/I219 datasheets; offsets and bit values cross-checked against FreeBSD `sys/dev/e1000/e1000_regs.h`, `e1000_defines.h` | facts; our text is BSD 2-clause |
| Device ID table (`em.c`, `udiprops.txt`) | FreeBSD `sys/dev/e1000/e1000_hw.h` (`E1000_DEV_ID_*`) | facts |
| ICH/PCH bring-up sequences: software flag (`e1000_acquire_swflag_ich8lan`), reset with PHY reset and STRAP/FEXTNVM3 handling (`e1000_reset_hw_ich8lan`), ULP exit through the ME (`e1000_disable_ulp_lpt_lp`, ME path only), PHY accessibility recovery: forced SMBus, LANPHYPC toggle (`e1000_init_phy_workarounds_pchlan`, `e1000_toggle_lanphypc_pch_lpt`); multicast hash (`e1000_hash_mc_addr_generic`) | FreeBSD `sys/dev/e1000/e1000_ich8lan.c`, `e1000_mac.c` | BSD-3-Clause, Copyright (c) 2001-2020 Intel Corporation |
| Per-family TX settings: TIPG, TXDCTL policy, TARC0 bits (82571/82572 speed mode, 82574 errata), TCTL.MULR, RFCTL.ACK_DIS (82574), "do not toggle RCTL.EN on 82574" | FreeBSD `sys/dev/e1000/if_em.c` (`em_initialize_transmit_unit`, `em_legacy_txdctl`, `em_initialize_receive_unit`), `if_em.h` | BSD-3-Clause, Intel / FreeBSD |
| Register-script interpreter (`vm_list`), UDI bind/NIC skeleton | this project's `drivers/udi_atl1e/atl1e.c` | BSD 2-clause (ours) |

FreeBSD tree: `https://github.com/freebsd/freebsd-src`, branch `main` at
commit `6f20030f51e890ae2bf653ec420bb57d91e2bcaa` (fetched 2026-12-15),
directory `sys/dev/e1000`.  No code was copied: the sequences were
re-expressed as this driver's register scripts.  No Linux source was
read or used.  No firmware.

The Intel BSD-3-Clause notice (reproduced in the header of `em.c`):

    Copyright (c) 2001-2020, Intel Corporation
    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

     1. Redistributions of source code must retain the above copyright
        notice, this list of conditions and the following disclaimer.

     2. Redistributions in binary form must reproduce the above copyright
        notice, this list of conditions and the following disclaimer in
        the documentation and/or other materials provided with the
        distribution.

     3. Neither the name of the Intel Corporation nor the names of its
        contributors may be used to endorse or promote products derived
        from this software without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
    A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
    OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
    SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
    LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
    DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
    THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
    (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
    OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
