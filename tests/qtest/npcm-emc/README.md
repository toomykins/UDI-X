# npcm-emc

[`udi_npcm_emc`](../../../drivers/udi_npcm_emc/PROVENANCE.md) on both EMCs, the
10/100 Ethernet controllers of the Nuvoton NPCM7xx (`npcm7xx-emc` in QEMU). The
test is at the other end of each wire.

    make check-qtest GROUP=npcm-emc

| Case | Board | Checks |
|---|---|---|
| `emc1`, `emc2` | `npcm750-evb` | Frames of all sizes byte by byte in both directions, padding, a VLAN tag, interrupts, counters, a flood, unbind with frames waiting |
| `npcm730` | `quanta-gsj` | The same on the first EMC of the NPCM730 |
| `both`, `npcm730-2` | `npcm750-evb`, `quanta-gsj` | Both at once: no frame takes the wrong wire |
| `filter` | `npcm750-evb` | Groups, all groups, promiscuous mode, another station address, requests that make no sense, reset, disable and enable |
| `link` | `npcm750-evb` | A simulated PHY: eight modes, no link, a frame that waits for it |
| `phy` | `npcm750-evb` | From QEMU's trace of the registers written: the PHY at address 5 is found, set up once, left alone if it is set up already, woken from power-down. The station address is written after the last reset |
| `damage` | `npcm750-evb` | Receive descriptors with wrong lengths, marks and errors, a frame that was not sent |
| `too-long` | `npcm750-evb` | Frames of 1515 bytes and more |
| `bus-errors` | `npcm750-evb` | Real DMA errors: buffers and a descriptor where no memory is |
| `recovery` | `npcm750-evb` | Shared interrupt lines, a receiver without descriptors, one that halted although its ring is free, one that hangs, a lost wake-up, a transmitter that stands still, a reset that takes too long |
| `refused` | `npcm750-evb` | No station address or a bad one, no reset, no PHY, an MDIO bus that hangs, a bad attribute, too few registers. The driver does not bind and leaves nothing behind |

After each unbind the EMC must be off and have its address back. QEMU's reset
restores that address too, so only `phy` shows that the driver does.

`make check-qtest-faults GROUP=npcm-emc` changes a frame on the wire in each
direction, drops the interrupts, asks for another address, moves the PHY, leaves
a descriptor and buffers intact, leaves the link up and lets the receiver run.
Each run must fail.

The client is `netctl`, the network client with the control requests in
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

What the model does not do:

* It has no PHY: its registers read as zero. `link` and `phy` inject values.
  `link` has one value for all registers. The other cases use a fixed link.
* Speed, duplex and the FIFO setting have no effect. `set_link` does nothing.
* It has no register RXFSM, which the driver reads after an overrun, and reports
  the read. The state of a receiver that hangs is injected.
* When a receiver goes on after an overrun, QEMU hands over all frames that have
  waited. The model reports each that it loses. The test checks that it
  reports nothing else.
* DMA is always coherent.
