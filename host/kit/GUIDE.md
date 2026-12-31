# UDI-X in your kernel

This guide brings a serial port, a disk and a network card to a small kernel of your own.
Your kernel needs no threads, no interrupts, no allocator and no C library. You build one
object, `udi.o`, link it, and write three short functions.

**All of this was tried only in QEMU 8.2.2, on 64-bit and 32-bit x86.** Nobody has run the kit
on real hardware. Try it with disk images that you can lose.

You need Python 3.9 or later, GCC or Clang, `ld` and `objcopy`, and QEMU for the example. Run the commands
of this guide in the top directory of UDI-X. `udi.o` with a driver for a serial port, a disk and a
network card makes a kernel about 330 KiB larger, with its cleared memory.

## Try the example first

[`example/`](example) is a complete kernel. These commands build it and boot it:

```sh
mkdir -p build/my
python3 host/kit/build.py -o build/my/udi.o --cflags "-m64" udi_uart16550 udi_vioblk udi_em
for f in boot64.S pc.c main.c; do
  gcc -m64 -O2 -ffreestanding -fno-pie -fno-stack-protector -mno-red-zone -mgeneral-regs-only \
    -DSTAGE=6 -c host/kit/example/$f -o build/my/${f%.*}.o
done
ld -m elf_x86_64 --no-warn-rwx-segments -T host/kit/example/kernel.ld -o build/my/kernel.elf build/my/*.o
objcopy -O elf32-i386 build/my/kernel.elf build/my/kernel
truncate -s 2M build/my/disk.img
timeout 60 qemu-system-x86_64 -nodefaults -display none -no-reboot -m 64 -kernel build/my/kernel \
  -serial stdio -serial null -device isa-debug-exit,iobase=0xf4,iosize=1 \
  -drive if=none,id=d,format=raw,file=build/my/disk.img -device virtio-blk-pci,drive=d \
  -netdev user,id=n,restrict=on -device e1000,netdev=n || true
```

After about ten seconds you should have seen these lines, among others. `...` stands for what can
differ:

```text
example: hello from a kernel without interrupts
udi-x kit: heap 1024 KiB, defaults: host_more_memory host_idle ...
udi-x kit: started, 3 devices with a driver, ...
KIT 1 PASS: a UDI driver wrote and read back 65536 bytes
KIT 2 PASS: the clock moves in steps of ...
KIT 3 PASS: port 0 (udi_uart) sent 26 bytes, returned 0
KIT 4 PASS: 6 PCI devices, 2 with a driver
KIT 5 PASS: disk 0 (VIRTIO VIRTIO BLOCK 0001), 4096 blocks of 512 bytes, checksum 7ee8cdcd
KIT 6 PASS: card 0 (udi_em) 52:54:00:12:34:56, 10.0.2.2 is at 52:55:0a:00:02:02
example: all is well
```

The kernel ends QEMU itself, with status 1 if all is well. If this does not work, the reason is
in your tools and not in your kernel.

## Build udi.o for your kernel

```sh
python3 host/kit/build.py -o build/udi.o --cflags "-m64"
```

* `--cflags` is what your compiler needs for your processor, here 64 bits. Write
  `--cflags "-m32 -march=i686"` for a 32-bit kernel, and `--cflags "-m64 -mcmodel=kernel"` for one
  that is linked to an address at the top, such as `0xffffffff80000000`.
* You need not add flags for the inside of a kernel. The kit always builds without a red zone and
  without SSE or floating point, so interrupts can do it no harm.
* `--cc x86_64-elf-gcc` names another compiler.
* The drivers come last. Stages 1 and 2 need none.
* Link `udi.o` like an object of your own. It shows only names with `kit_` and `host_`.

The command works from any directory, and a second run makes only what has changed. So a Makefile
can call it each time. `UDIX` is where you have UDI-X:

```make
UDIX = ../udi-x
DRIVERS = udi_uart16550

build/udi.o: FORCE
	python3 $(UDIX)/host/kit/build.py -o $@ --cc $(CC) --cflags "-m64" $(DRIVERS)
FORCE:
```

Add `build/udi.o` to what your kernel is linked from, and `-I$(UDIX)/host/kit` to your own flags.
For another build system, `--list` prints all commands instead of running them.

You write the functions `host_*`, and you call the functions `kit_*`. [`udikit.h`](udikit.h) has
the exact rules for each of them. [`template/host.c`](template/host.c) has all `host_*` functions,
ready to be filled in.

Do one stage after the other. Each ends in one line with `PASS`. If something is wrong, the kit
says what and why: see [the table of messages](#when-it-goes-wrong).

## Stage 1: memory and output

```c
#include "udikit.h"

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));

/* There is no 0 at the end of the text. put() prints one character in your kernel. */
void
host_write(const char *text, size_t size)
{
	while (size--)
		put(*text++);
}
```

In your kernel, once it can print:

```c
/* in the kernel */
kit_start(heap, sizeof heap);
kit_check(1);
```

You should see this. The first line names the functions that you have not written yet.

```text
udi-x kit: heap 1024 KiB, defaults: host_stop host_more_memory host_time_us ...
KIT 1 PASS: a UDI driver wrote and read back 65536 bytes
```

The kit runs on the stack of the caller. In the tests it used up to 5 KiB there. Your own functions
and your interrupt handlers may need the same stack, so 16 KiB is a good size.

## Stage 2: time

```c
/* Microseconds since any moment. This reads the counter of the CPU. */
uint64_t
host_time_us(void)
{
	return kit_cpu_clock_us(0);
}
```

```c
/* in the kernel */
kit_check(2);
```

```text
KIT 2 PASS: the clock moves in steps of ... us, 50 ms took ... ms
```

## Stage 3: a serial port

Add the driver `udi_uart16550` to the build command. The first serial port of a PC is often the
output of the kernel, so this takes the second one, COM2. **QEMU has it only if you give a second
option `-serial`**, such as `-serial null`, or `-serial pty` to type something. No bus reports the
port, so you name it:

```c
/* before kit_start() */
static const struct kit_device com2 = {
	.vendor = 0x5043, .device = 0x0501,
	.reg = { { .base = 0x2F8, .size = 8, .ports = 1 } },
	.irq = { 3 },
};
kit_add_device(&com2);
```

```c
/* in the kernel */
kit_check(3);
```

The check sends a line, and then returns for five seconds what it receives. When it has passed, you
can take it out of your kernel again, to save the time.

```text
KIT 3 PASS: port 0 (udi_uart) sent 26 bytes, returned ...
```

## Stage 4: PCI

```c
/* Make device registers usable. This is right for a kernel that sees the first 4 GiB at their
 * physical addresses. Otherwise map the pages here. */
void *
host_map(uint64_t physical, size_t size)
{
	if (physical + size > 0x100000000)
		return NULL;		/* not mapped. The kit stops, and names the device */
	return (void *)(uintptr_t)physical;
}
```

Put the end of your own map in place of 4 GiB. The CPU must not cache these registers. On a PC the
firmware has already set that for the addresses that it gave to devices (in the MTRRs), and by
Intel's manual this also counts where your page tables say "cached". So an ordinary map will do. If
you map the pages yourself, set the bits PCD and PWT too. On other processors you must map them as
device memory. QEMU has no cache here, so no test can show a mistake.

```c
/* in the kernel */
kit_check(4);
```

You should see each PCI device, with its driver if it has one. The drivers follow in stages 5
and 6:

```text
PCI 00:00.0 (8086:1237) class 060000 irq 0: no driver
KIT 4 PASS: 6 PCI devices, 0 with a driver
```

## Stage 5: a disk

Add `udi_vioblk` for QEMU's virtio disk, `udi_ahci` for SATA or `udi_nvme` for NVMe. These devices
read and write memory by themselves (DMA). Give the kit memory for that:

```c
static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));
```

```c
/* before kit_start() */
kit_dma_memory(dma, (uintptr_t)dma, sizeof dma);
```

The second argument is the address **that the device uses**, which is the physical address on a PC.
If your kernel is mapped elsewhere, translate it here. The memory must be in one piece, and
below 4 GiB.

```c
/* in the kernel */
kit_check(5);
```

```text
KIT 5 PASS: disk 0 (...), 4096 blocks of 512 bytes, checksum ...
```

The check only reads. The checksum is the CRC-32 of the first and the last 64 KiB, so you can
compare it with the image:

```sh
python3 -c 'import zlib; d = open("build/my/disk.img", "rb").read(); print(f"{zlib.crc32(d[:65536] + d[-65536:]):08x}")'
```

```text
7ee8cdcd
```

Use the disk like this. **It is read-only until you allow writes.**

```c
/* in the kernel */
static unsigned char block[4096];	/* a block has 512 or 4096 bytes: see kit_disk_info() */

if (kit_disk_read(0, 0, 1, block) != 0)
	kernel_panic("the disk does not read");
if (kit_disk_allow_writes(0) != 0 || kit_disk_write(0, 0, 1, block) != 0 || kit_disk_flush(0) != 0)
	kernel_panic("the disk does not write");
```

`udi_ahci` and `udi_nvme` have a lock of their own: they write only to the disks of QEMU, and
refuse all others with `KIT_READ_ONLY`.

## Stage 6: a network card

Add `udi_em` for QEMU's e1000, `udi_rtl8139` or `udi_vionet`. Nothing else is to be written.

```c
/* in the kernel */
kit_check(6);
```

The check asks for the address of 10.0.2.2. With `-netdev user` that is QEMU itself. In another
network nobody may have that address, and then the check fails although the card works.

```text
KIT 6 PASS: card 0 (udi_em) 52:54:00:12:34:56, 10.0.2.2 is at 52:55:0a:00:02:02
```

You send and receive whole Ethernet frames. Neither call waits. The kit has no TCP/IP.

Drivers run only inside calls of the kit. If you make none for too long, the card runs out of
buffers and drops frames. So this belongs into your idle loop, to be done again and again:

```c
/* in the kernel */
static unsigned char frame[1518];
long size;

kit_idle();
while ((size = kit_net_receive(0, frame, sizeof frame)) > 0)
	packet_came(frame, size);
```

If your kernel is busy with something else, call `kit_poll()` now and then. It never waits.

Frames can get lost, on a real network and in QEMU. Its e1000 has room for 31, and drops the rest if
more come at once. It goes on with the next ones, so ask again if an answer does not come.

## Replace the shortcuts

The kit begins with what is easy: it asks the devices again and again, copies all data, and
does one thing at a time. You can replace each part alone, and the calls above stay the same.

| Shortcut | What you write | What changes |
|---|---|---|
| Devices are asked in every round | `host_irq_on()`, `host_irq_off()`, and `kit_irq()` in your handler | Only a device that has interrupted is asked |
| Waiting keeps the CPU busy | `host_idle()` | The CPU halts, or runs something else |
| The heap has a fixed size | `host_more_memory()` | The kit asks for more |
| PCI through the ports of a PC | `host_pci_read()` and `host_pci_write()`, or a call of `kit_pci_ecam()` | Your functions are used |
| One thread | One lock of yours around every call but `kit_irq()` | Threads can share the kit. Not tried |

### Interrupts

```c
/* for interrupts */
int
host_irq_on(unsigned irq, int level)
{
	(void)level;
	unmask(irq);			/* and see that my_interrupt_handler() gets it */
	return 1;			/* 0: the kit goes on asking this device */
}

void
host_irq_off(unsigned irq)
{
	mask(irq);
}

void
my_interrupt_handler(unsigned irq)
{
	mask(irq);			/* the kit calls host_irq_on() when it may come again */
	acknowledge(irq);
	kit_irq(irq);			/* takes a note. The driver runs in the next call of the kit */
}
```

* All devices can have their interrupts at the same time, and several can share one. You can also
  begin with a single one: return 0 for those that your kernel does not handle yet. The kit prints
  which devices stay polled.
* The handler must do all three things before interrupts are on again. The order does not matter. So
  it is fine if your kernel acknowledges after the handler has returned.
* The numbers are those of the two 8259 of a PC, and [`test/irq.c`](test/irq.c) is a complete version
  for these. If your kernel uses the I/O APIC, a PCI device can have another input there: translate
  the number in your functions, and give `kit_irq()` the one that `host_irq_on()` got. With the I/O APIC
  only the keyboard was tried.

### Halt the CPU

```c
/* for interrupts */
void
host_idle(uint64_t until)
{
	kit_cpu_halt(until, 10000);	/* your timer interrupt comes every 10000 us (100 Hz) */
}
```

`kit_cpu_halt()` is for x86. Any interrupt ends the halt. It returns at once if something has just
come in, or if your next timer interrupt would be too late for `until`. **While one device is polled,
that is at most a millisecond away.** So with 100 Hz the CPU halts only if every device in use has its
interrupt, and with 1000 Hz it always can. Your timer must already run.

The drivers have timers of their own too, and just before each of them the CPU does not halt. In a
trial in QEMU, a quiet kernel with two to four drivers and all interrupts halted for 77 to 91 % of the
time with 100 Hz, and for 99 % with 1000 Hz.

The kit calls `host_idle()` in `kit_idle()`, in `kit_run()`, and while it waits for a disk. It never
does so in `kit_poll()`: a loop of only that keeps the CPU busy.

### What it costs, and what is missing

Not there yet: DMA without copies, several requests at once on a disk, and more than one serial
port.

These are the costs in instructions of the 64-bit kernel, as QEMU counts them. The least of 200 calls,
with a virtio disk, an e1000 and no other device. This is no time on real hardware.

| Call | Asking | With interrupts |
|---|---:|---:|
| `kit_poll()` with nothing to do | 2700 | 700 |
| Read 512 bytes | 14000 to 17000 | 15000 to 18000 |
| Read 64 KiB | 998000 | 997000 |
| Write 64 KiB | 667000 | 666000 |
| Send 60 bytes | 7500 | 7800 |
| Send 1514 bytes | 30000 | 30000 |

Large transfers cost about 15 instructions for each byte, because all data is copied several
times, byte by byte. `python3 -B host/kit/test/run.py cost` measures it again.

## When it goes wrong

The kit prints `STOP:` and the reason, and then calls `host_stop()`. The words here are the first
words of each message. More text follows, with the numbers.

| Message | The usual cause |
|---|---|
| The linker: undefined reference to `host_write` | It is the one function that you must write |
| The linker: relocation truncated to fit | Your kernel is at the top of the addresses. Add `-mcmodel=kernel` to `--cflags` |
| `defaults:` names a function that you wrote | Its name is spelt differently, or its file is not linked |
| `the kit's variables are not 0 at the start` | Your boot code does not clear `.bss` |
| `the kit's variables do not have their values` | Your linker script or loader leaves out `.data` |
| `is not aligned to` | Round the address of your memory up |
| `Your allocator hands out memory that is in use` | The memory for the kit overlaps your kernel, its stack, or memory that the kit has |
| `does not keep what the` kit writes | There is no RAM at that address, or it is not mapped to be written to |
| `the heap is full` | Give `kit_start()` more, or write `host_more_memory()` |
| `the heap is damaged at` | Something in your kernel wrote past the end of its memory |
| `the clock stands still` | You count timer interrupts, but interrupts are off. Use `kit_cpu_clock_us()` |
| `kit_cpu_clock_us() does not work here` | The CPU has no counter, or the PC has no 8254 timer to measure it with. Read another timer in `host_time_us()` |
| `Its unit is wrong` | `host_time_us()` counts milliseconds or ticks, not microseconds |
| `host_time_us() went back from` | The value has 32 bits and began again at 0. Use `uint64_t` |
| `was called while` another call `was still running` | Two threads, or a call from an interrupt handler or a `host_*` function |
| `KIT 3 FAIL: no driver found a serial port` | The second sentence says which: `kit_add_device()` was not called, its numbers are wrong, or no port is there. In QEMU, a second `-serial` is missing |
| `Some of the device may not work` | The driver wants a second interrupt. Add it to `irq[]` for `kit_add_device()` |
| `The last three digits must be the same` | `host_map()` returned the start of the page. Add the offset in the page |
| `If no device is there, it must return` all ones | `host_pci_read()` returns 0 for a device that is not there |
| `no device for it was found` | QEMU lacks the device, or it has another number: compare with the list of stage 4 |
| `needs memory for DMA, and the kit has none` | `kit_dma_memory()` was not called before `kit_start()` |
| `needs more memory for DMA than is left` | Give `kit_dma_memory()` more, or call it again with another block |
| `still waiting for` a driver, `which is starting` | The device does not answer. Most often the bus address for `kit_dma_memory()` is wrong |
| `KIT 5 FAIL: no driver found a disk` | No disk, no driver for it, or the wrong bus address |
| `KIT 6 FAIL: card 0 has no link` | The cable, or in QEMU `set_link` |
| `KIT 6 FAIL: nobody answered for 10.0.2.2` | You do not use `-netdev user`, or the bus address is wrong |
| `has interrupted, but kit_irq(` | `host_irq_on()` returned 1, but your handler did not run or did not call `kit_irq()` |
| `was not called so far, but` a device `was in use` | The same, but the driver looked by itself. All works, only slowly |
| `times, and the drivers had no turn` | Your handler does not mask the interrupt |
| `is polled:` | Your `host_irq_on()` returned 0 for this device, or nobody knows its interrupt. All works, but the CPU cannot halt for long |
| `does not halt while a device is polled` | Look for the line above. Or let your timer interrupt come 1000 times a second |
| `Is that number in microseconds?` | The second argument of `kit_cpu_halt()` is too small |

If a function returns an error: `KIT_NONE` means that there is no such device, `KIT_BAD` that an
argument cannot be right, `KIT_BUSY` that you should call `kit_poll()` and try again, `KIT_FAILED`
that the device reported an error, and `KIT_READ_ONLY` that writes are not allowed.

## Add another driver

1. Find it in the [driver list](../../DRIVERS.md), and ask what it wants:

   ```sh
   python3 host/kit/build.py --about udi_i8042
   ```

   This prints the devices that it knows. Compare the PCI numbers with the list of stage 4. For a
   device that is not on PCI, here the keyboard of a PC, it prints the numbers, ports and interrupts
   for step 4.
2. It also prints how your kernel can use the driver:

   | Interface of the driver | You use | Tried with the kit |
   |---|---|---|
   | `udi_scsi` | `kit_disk_*` | `udi_vioblk`, `udi_ahci`, `udi_nvme` |
   | `udi_nic` | `kit_net_*` | `udi_em`, `udi_rtl8139`, `udi_vionet` |
   | `udi_x_serial` | `kit_serial_*` | `udi_uart16550` |
   | Another one | An adapter: see below | `udi_rtc`, `udi_i8042` (keyboard) |

3. Add its name to the build command. If the driver has several property files, name one after a
   colon, as in `udi_uart16550:pci.txt`. A driver of your own is named by its directory, with a
   slash: `./my_driver`.
4. A device that is not on PCI needs `kit_add_device()`. `reg[]` and `irq[]` are in the order that the
   driver gives them. For the keyboard, port 0x60 to 0x64 is "register set 0", IRQ 1 is "interrupt 0",
   and IRQ 12 (the mouse) is "interrupt 1":

   ```c
   static const struct kit_device ps2 = {
   	.vendor = 0x5043, .device = 0x0303,
   	.reg = { { .base = 0x60, .size = 5, .ports = 1 } },
   	.irq = { 1, 12 },
   };
   ```

   If a number is missing or wrong, the kit names the register set or the interrupt that the driver
   wanted.

Other drivers may work, but nobody tried. Some need real interrupts, as their device does not say
whether it has interrupted. In a trial without interrupts, `udi_ipmi` over KCS and `udi_qtestdev`
did not work. `udi_hpet`, `udi_parport` and `udi_edu` had failures whose reason is not known. Give
these a `host_irq_on()`.

## An adapter for another class

The kit has functions for disks, network cards and serial ports. For any other class, such as
clocks, sound or input, you write an adapter: a small UDI module that talks to the driver, and the
functions that your kernel calls. There are two examples, with 200 lines each. Most of them are the
same in every adapter.

| Example | Driver | Your kernel calls | Copy it if |
|---|---|---|---|
| [`example/rtc/`](example/rtc) | `udi_rtc`, the clock of a PC | `kit_rtc_read()` | your kernel asks and the driver answers |
| [`example/keys/`](example/keys) | `udi_i8042`, its keyboard | `kit_key_read()` | the driver sends by itself |

This is how you build them, both at once here:

```sh
python3 host/kit/build.py -o build/udi-more.o --cflags "-m64" --adapter host/kit/example/rtc \
  --adapter host/kit/example/keys udi_rtc udi_i8042
```

Your kernel includes the header of the adapter, such as `kit_keys.h`. Add the adapter's directory to
your own flags with `-I`.

To write your own, copy a directory and change:

1. **`udiprops.txt`**: the name after `requires` and `meta`, and the `device` lines. These must match
   what the driver says about its child. The easiest is to copy them from a client that has the same
   `requires`, in [`host/minikernel/mapper/`](../minikernel/mapper). Otherwise look for `identifier` in
   the driver. Those clients are good models too.
2. **The header**: every `kit_*` function in it can be called by your kernel. All other names stay
   hidden.
3. **The start**: `channel_event()` sends the bind request, and `bind_ack()` takes the answer.
4. **If your kernel asks**: allocate a control block for requests after `bind_ack()`. Your `kit_*`
   function starts with `kit_enter()`, queues a function that sends the request, waits with
   `kit_wait_begin()` and `kit_wait_turn()` until the answer is there, and ends with `kit_leave()`.
5. **If the driver sends**: its function, `event_ind()` for a keyboard, puts the data into a queue
   of yours. It must then give the control block back, with the call that ends in `_res`. The driver
   has only a few, and without them it falls silent. Your `kit_*` function only takes from the queue.
6. **The tables at the end**: `client` has your functions in the order of the interface's header.
   `cbs[]` has the control blocks that your module makes itself, not those of the driver. `flags[]`
   needs a 0 for each function, and the examples work out how many.

The interface headers are in `udiref-2001-09-30/meta/`, and
[META_CATALOGUE.md](../../META_CATALOGUE.md) describes those whose name begins with `udi_x_`.
**These are drafts and can still change**, `udi_x_rtc` and `udi_x_input` included.

## Licence

The kit, and what UDI-X wrote itself, is under [BSD-3-Clause](../../LICENSE): you may use it in any
kernel, also a closed one, if you keep the copyright notices, and show them with a binary too.
`udi.o` also has code of the UDI reference implementation of 2001 and, depending on the drivers you
choose, of others, such as Intel's in `udi_em`. Their terms are similar, but not the same. The
[notice guide](../../THIRD_PARTY.md) and the `PROVENANCE.md` of each driver name them. This
paragraph is a summary and not legal advice.
