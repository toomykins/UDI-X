# pcnet

QEMU's PCnet-PCI II through [`udi_pcnet`](../../../../drivers/udi_pcnet/PROVENANCE.md),
on x86-64, RV64 and AArch64.

| Adapter | Driver | Other end |
|---|---|---|
| nic0, slot 5 | `udi_pcnet` | QEMU's user network |
| nic1, slot 6 | `udi_pcnet` | `drive.py`, by a socket |
| nic2, slot 7 | `udi_pcnet16`: the same source with the descriptors of a LANCE | `drive.py`, by another socket |

`make check-pcnet` boots twice. The first boot has 29 checks. nic0 exchanges
ARP and an ICMP echo of 1000 bytes with the gateway. nic1 and nic2 then do the
following. `drive.py` compares every byte that they send, and the guest every
byte that they receive.

* Link state and MAC addresses.
* Frames of 60 to 1514 bytes come in, with interrupts.
* 200 frames each way at the same time, and the counters agree.
* Frames of 14 to 1514 bytes go out, with interrupts. The short ones are padded
  with zeros, not with old data.
* Two multicast addresses, all-multicast and promiscuous mode let exactly the
  expected frames pass.
* Another MAC address works. Bad control requests are refused.
* A frame of 3000 bytes fills three descriptors and counts as one error.
* Of 80 frames that nobody reads, between 32 and 48 arrive in order. The chip's
  counter has the others. Restarts of the chip neither lose nor repeat them in
  the statistics.
* The link goes down and up through QEMU's `set_link`. Without it 20 frames fail
  with an error in their descriptors.
* The chip is reset behind the driver's back. 20 frames sent then arrive once
  and in order.
* With INTx disabled in the PCI command register, frames still arrive.
* A disable with three frames waiting drops them. Ten more times, disable and
  enable leave the heap as it was.

After that, nic2's driver is unloaded. It refuses the chip three times with a
multicast address in the address PROM and three times with the memory BAR moved
away. Then it binds again. It is unloaded twice, once idle and once with 30 unread
frames and 20 unsent ones. Both must leave the heap as before. nic0 and nic1 are unbound, nic1 also
with such frames. All chips must be stopped. No frame may reach `drive.py` that
it does not expect.

In the `corrupt` boot, `drive.py` changes the last byte of one frame. The guest
must report this byte, which shows that its comparison can fail.

`nsr.c` is the shared network client, `mapper/netmap_mk.c`, with the control,
statistics, enable and disable requests that `mk_nic.h` lacks. `netmap.c`
diverts one of its functions. Neither changes the shared files.

## Gaps

* When a driver refuses a chip, the environment does not free its region, so
  the test allows 3000 bytes per refusal there.
* QEMU's chip still sends in the STOP state, contrary to the data sheet.
  Therefore the test resets the chip instead.
