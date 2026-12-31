# cxlmem-window

The memory of QEMU's `cxl-type3`, used by the processor through the decoders that
[`udi_cxlmem`](../../../../drivers/udi_cxlmem/PROVENANCE.md) sets. x86-64 only: QEMU
8.2.2 has a window for CXL memory on `q35` and not on the AArch64 board. The other
operations are in [`cxlmem`](../cxlmem/README.md).

The decoders of the host bridge and of the switch belong to the platform. As this host
has no code for them, `test.c` sets them. The address of the window is fixed for
256 MiB of RAM. `make check-cxlmem-window` boots five times:

| Variant | Below the host bridge | Checks |
|---|---|---|
| | A device with volatile and persistent memory, each in a file | The processor reads what the files have. [`drive.py`](drive.py) finds the stores in both files, up to the last byte. After `UNMAP` stores no longer arrive. The persistent half can be mapped alone. Unbind switches the decoders off |
| `interleave` | Two devices at two root ports, one range | `drive.py` finds every other KiB in each file |
| `switch` | Two devices behind a switch, a range for each, and the switch's mailbox | Both work, the first is compared by `drive.py`. The second is erased and reads as zeros, the first keeps its data |
| `firmware` | As the first. The test sets the device up before it loads the driver | A decoder that was on stays on, works next to the client's and after the driver has left, and cannot be unmapped or erased. Impossible decoders are refused. Memory that is mapped without decoders is left alone. The control registers are restored, and a lock is respected |
| `pc` | None: the device is on a board without extended configuration space | The driver refuses it four times, for the right reason, and leaks nothing |

The files are sparse. Only the memory that is erased is not a file, because erasing
would fill 256 MiB on the disk.
