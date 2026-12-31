# ipmi-pci

QEMU's `pci-ipmi-kcs` and `pci-ipmi-bt` through
[`udi_ipmi`](../../../../drivers/udi_ipmi/PROVENANCE.md). QEMU has them only
in its x86 programs, so the group runs on x86-64 alone.

`make check-ipmi-pci` boots five times. The two interfaces are functions of
one slot and share an interrupt line. One has QEMU's simulated BMC. The BMC of
the other is [`ipmi_bmc.py`](../common/ipmi_bmc.py), through `ipmi-bmc-extern`. QEMU 8.2 does
not start with two BMCs of the same kind.

| Boot | Simulator | `ipmi_bmc.py` | Machine |
|---|---|---|---|
| plain | KCS | BT | q35 |
| `swapped` | BT | KCS | q35 |
| `polled` | KCS without an interrupt line | BT, refuses interrupts | pc |
| `badfru` | KCS, with one bit of the FRU image changed | none | q35 |
| `nobmc` | KCS | BT, but `ipmi_bmc.py` does not run | q35 |

With the simulator, twelve checks:

* The GUID, and in the log the maker and product, are those from QEMU's
  command line.
* All 2048 bytes of a FRU image from the launcher arrive, in pieces of 1 to
  240 bytes. The guest then writes 249 bytes and reads everything again.
* A message to the simulated IPMB comes back through the receive queue, after
  an attention event.
* A watchdog pre-timeout raises attention while the interface is idle, with
  exactly one interrupt.
* Bad requests are refused without a transfer. A response that does not fit is
  an error, and the BMC's own error codes pass through.
* Nine queued requests complete and the tenth gets `UDI_STAT_BUSY`.
* With INTx disabled in the PCI command register, requests finish by the
  timer.
* A cold reset of the BMC turns its interrupts off. The driver turns them on
  again, and the number of interrupts for the next request is exact.
* The test writes to the registers behind the driver's back: a started
  transfer and an illegal command for KCS, a foreign request for BT. The next
  request succeeds.
* With I/O decoding off, all registers read as ones. The request times out, the
  next one is refused, no attention is reported, and after decoding is back
  requests succeed.
* Unbind returns three requests. The test then asks the BMC through the bare
  registers whether its enables are as before.

With `ipmi_bmc.py`, six checks:

* Requests of 3 to 254 bytes arrive exactly, and responses of 3 to 254 bytes
  return. Both sides compare them with patterns.
* A response after 300 ms, and one after two seconds. Before the second one KCS
  has to end a foreign transfer first.
* A BMC that never answers: `UDI_STAT_TIMEOUT` after 300 ms, then
  `UDI_STAT_HW_PROBLEM` while the interface is stuck, then success once QEMU
  has given up on the BMC.
* A response to another command, one of 280 bytes (KCS), and one with another
  sequence number (BT).
* Attention with an interrupt and without one.
* Unbind while the BMC is silent.

`ipmi_bmc.py` connects late, so the driver first finds a BMC that is not ready.
It also checks which interrupt enables the driver has set.

In the `nobmc` boot QEMU answers for the BMC that it is not there. The driver
must refuse the BT interface after ten attempts, leave its interrupts off and
keep the KCS interface. The test then unloads and loads the driver twice and
checks that the same heap is in use after both.

`polled` runs five of the simulator's checks and the first two with
`ipmi_bmc.py`, and both unbinds. No interrupt may arrive. The `badfru` boot shows
that the comparison can fail: the guest must report the changed last byte.
