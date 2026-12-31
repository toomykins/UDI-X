# UDI-X

**Write a device driver once and use it in more than one operating system.**

That was the idea of the Uniform Driver Interface (UDI), a standard from around 2000.
A UDI driver does not call the kernel it runs in. It calls a small, fixed interface, and each
operating system provides that interface once for all drivers. UDI never caught on.

UDI-X picks it up again, with 256 drivers in portable C and the code to run them:
disks, network cards, USB, graphics, sound, input, and many small chips such as
timers and sensors.

**This is experimental.** Nearly all testing was done with the devices that QEMU emulates.
Few drivers have run on real hardware. The [driver list](DRIVERS.md) says how each one was tested.

## Try it

You need Linux on x86-64. On Ubuntu:

```sh
sudo apt-get install git build-essential python3 qemu-system-x86
git clone https://github.com/toomykins/UDI-X.git udi-x
cd udi-x
make check-nvme
```

This builds a small test kernel, boots it in QEMU and reads two emulated NVMe disks with a
UDI driver. It takes less than a minute and should end with `RUN-QEMU nvme: PASS`. It does not need
root and does not touch your own disks. [More tests](CONTRIBUTING.md#run-the-tests)

## Use the drivers in your own kernel

To begin with, your kernel needs no threads, interrupts, memory allocator or C library. You
link one object file and write a few short functions. The guide
[UDI-X in your kernel](host/kit/GUIDE.md) adds a serial port, a disk and a network card,
one step at a time.

## Find your way

| | |
|---|---|
| [Driver list](DRIVERS.md) | All drivers, and how each was tested |
| [Architecture](ARCHITECTURE.md) | How a request gets from the kernel through a driver to the device |
| [Draft interfaces](META_CATALOGUE.md) | What UDI-X adds to UDI 1.01. These are not part of the standard and can change |
| [Contributing](CONTRIBUTING.md) | Run the tests, add or port a driver, report results from real hardware |
| [Changelog](CHANGELOG.md) | What is new |

The drivers are in `drivers/`, and the programs that run them are in `host/`. The
UDI reference implementation of 2001, on which all of this is built, is in `udiref-2001-09-30/`.

## Licence

UDI-X's own code is under the [BSD-3-Clause licence](LICENSE). The UDI reference
implementation and some drivers have [their own terms](THIRD_PARTY.md).
