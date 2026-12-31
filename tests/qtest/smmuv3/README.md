# smmuv3

[`udi_smmuv3`](../../../drivers/udi_smmuv3/PROVENANCE.md) with QEMU's
`arm-smmuv3` on the boards `virt` and `sbsa-ref`. The endpoints are three `edu`
cards on the PCI bus, one of them behind a port. The test programs them and
compares the guest's memory.

    make check-qtest GROUP=smmuv3

`stage1`, `stage2`, `arm`, `sbsa`, `sbsa-stage2`:

* Cards copy pages through mappings at 42-bit addresses. Neighbouring pages stay
  as they are. All memory of `sbsa-ref` is above 1 TiB.
* Writes to a read-only page, to unmapped pages and to the old addresses are
  stopped and reported, with an interrupt and an event.
* A page that the SMMU has cached is unmapped and mapped to another one.
* Blocks of 2 MiB and 1 GiB, 900 single pages, partial unmapping, and a mapping
  that needs too many tables and is taken back.
* Two domains with the same addresses, cards that move between them, a domain
  that ends, 64 domains, and cards in none with and without bypass.
* 31 wrong or odd requests, 20 faults in a row, and 1024 at once.
* Unbind with the bypass off and on. The test looks at what cards reach then.

`errors`: a lost interrupt, ten requests at once, a command damaged in memory, a
queue out of reach, a command without an answer, unbind with three requests
outstanding, service failure mode, registers of all ones, an SMMU that is already
on, a fault before there is a client, ten unsuitable devices, and
acknowledgements that come late or never.

`small`, `short-addresses`: registers that announce a linear stream table, short
queues, no snooping, and addresses of 40, 36 and 32 bits.

`no-lines`, `one-page`: a node without interrupts, and one that is too small.

`make check-qtest-faults GROUP=smmuv3` maps another page or withholds the
interrupts. Each run must fail.

Except in `one-page`, the test allows messages of the model about guest errors,
as it reports every fault that way. The tests with changed registers show what
the driver makes of them, not that such an SMMU works.
