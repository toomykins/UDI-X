# fwcfg-fault

[`udi_fwcfg`](../../../../drivers/udi_fwcfg/PROVENANCE.md) with a device that is
late or fails. QEMU's never does that, so [`late.c`](late.c) compiles the
unchanged driver with a step between it and the environment. It can keep a
descriptor from the device for a while, make services of the environment fail
and change what the registers and the directory say. The device, the file and
its contents are QEMU's, as in [`fwcfg`](../fwcfg/README.md).

The seven checks:

* A read during which the device starts 300 ms late has the right contents.
* If the device reports an error, a read and a note fail, the memory for the
  note is free again and the next read works.
* A bind fails with each of eight faults, three times each, and the heap in use
  stays the same: a bus or a mapping that is refused, a failed access, another
  signature, no DMA constraints or memory, an unreadable directory.
* Without the signature in the DMA register the driver works through the data
  register, also after an access that failed. A directory that claims 2^32 - 1
  files is read as far as there can be files. Keys that no file has are ignored.
* The driver is unloaded while the device is late. That waits for the device, and
  four requests are terminated. Twice, with the same heap in use.
* After a second the driver gives up. It refuses all requests until it is loaded
  again. The device then gets the old descriptor just before the driver has left,
  and the driver leaves that memory and the note.
* The access that starts DMA fails, though the device has started. The driver
  leaves its memory, once with a note that the host now has.

[`run.sh`](run.sh) counts the driver's messages for each fault.
