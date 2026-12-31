# mcf-sdramc

[`udi_mcf_sdramc`](../../../drivers/udi_mcf_sdramc/PROVENANCE.md) on `mcf5208evb`.

    make check-qtest GROUP=mcf-sdramc

* `ram-128m` and `ram-32m`: the driver reports the address and the size of the
  memory that QEMU was started with. The first and the last word of it are there.
  The second chip select is off.
* `odd`: a second bank, a size that does not exist and a device that does not
  answer, all injected. Bad requests are refused. Three wrong devices or
  descriptions are not bound, and the right one is again. Unbind answers all
  requests.

`make check-qtest-faults GROUP=mcf-sdramc` gives the driver the register value for
half the memory. The run must fail.
