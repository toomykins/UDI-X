#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Disk images from which firmware boots the minikernel (groups/README.md).

    uefi_image.py grub KERNEL IMAGE MODE [WORD...]   x86-64 UEFI, by GRUB
    uefi_image.py bios KERNEL IMAGE MODE [WORD...]   PC BIOS, by GRUB
    uefi_image.py efi KERNEL.elf IMAGE               AArch64 UEFI, by kernel/arm64/efi.c

MODE is WIDTHxHEIGHTxBITS, or auto for what the screen prefers. The WORDs are the
kernel's command line. The first and the last kind have one FAT32 partition with the
program that UEFI starts from a removable drive. That program holds everything, so
nothing is read from the drive after it, and nothing is ever written to it.

GRUB comes from the machine this runs on, as grub-mkimage and its modules. It is not
a part of UDI-X, and an image that contains it is under the GPL.
"""

import os
from pathlib import Path
import struct
import subprocess
import sys
import tarfile
import tempfile

SECTOR = 512
GRUB_LIB = Path("/usr/lib/grub")
FIRST = 2048                    # the partition, or the kernel behind a BIOS GRUB
SECTORS = 48 * 2048             # of the partition: enough clusters for FAT32

MULTIBOOT = 0x1BADB002
VIDEO = 1 << 2                  # the header has a graphics mode


def fail(text):
    raise SystemExit(f"uefi_image.py: {text}")


def with_mode(kernel, mode):
    """The kernel with the request for a graphics mode in its multiboot header, which
    kernel/boot.S leaves out, as QEMU's own loader does not know it."""
    data = bytearray(kernel)
    magic, flags = struct.unpack_from("<II", data)
    if magic != MULTIBOOT:
        fail("the kernel does not start with a multiboot header")
    width, height, bits = (1024, 768, 32) if mode == "auto" else map(int, mode.split("x"))
    flags |= VIDEO
    struct.pack_into("<II", data, 4, flags, -(magic + flags) & 0xFFFFFFFF)
    struct.pack_into("<IIII", data, 32, 0, width, height, bits)
    return bytes(data)


def grub(target, modules, files, work):
    """A GRUB program with these files in its memory"""
    if not (GRUB_LIB / target / "multiboot.mod").is_file():
        fail(f"no {GRUB_LIB / target}: install "
             f"{'grub-efi-amd64-bin' if target == 'x86_64-efi' else 'grub-pc-bin'}")
    archive, out = work / "memdisk.tar", work / "grub"
    with tarfile.open(archive, "w", format=tarfile.USTAR_FORMAT) as tar:
        for name, data in files.items():
            (work / name).write_bytes(data)
            tar.add(work / name, name)
    subprocess.run(["grub-mkimage", "-O", target, "-o", str(out), "-m", str(archive),
                    "-p", "(memdisk)/", "memdisk", "tar", "normal", "multiboot", "video",
                    "echo", "sleep", "test", *modules], check=True)
    return out.read_bytes()


def config(mode, kernel, words):
    command = " ".join(["multiboot", kernel, *words])
    return (f"set gfxpayload={mode}\n"
            f"if {command}; then boot; fi\n"
            "echo The kernel did not start. This program goes back in 60 seconds.\n"
            "sleep 60\nexit\n").encode("ascii")


# ---- FAT32, after Microsoft's specification of 2000 ----

def fat32(path, data):
    """A file system with the one file /EFI/BOOT/<path>"""
    reserved, fats, entries = 32, 2, 0
    size = (SECTORS - reserved) // 129 + 1      # sectors of a FAT with 128 entries each
    clusters = SECTORS - reserved - fats * size
    if clusters < 65525:
        fail("too few clusters for FAT32")
    need = (len(data) + SECTOR - 1) // SECTOR
    if need + 3 > clusters:
        fail("the program is too large")
    boot = bytearray(SECTOR)
    boot[0:11] = b"\xeb\x58\x90UDI-X   "
    struct.pack_into("<HBHBHHBHHHII", boot, 11, SECTOR, 1, reserved, fats, entries, 0, 0xF8, 0,
                     63, 255, FIRST, SECTORS)
    struct.pack_into("<IHHIHH", boot, 36, size, 0, 0, 2, 1, 6)
    boot[64:67] = b"\x80\x00\x29"
    boot[67:71] = b"UDIX"
    boot[71:90] = b"UDI-X      FAT32   "
    boot[90:92] = b"\xeb\xfe"                   # a BIOS that starts this waits forever
    boot[510:] = b"\x55\xaa"
    info = bytearray(SECTOR)
    info[0:4], info[484:488], info[508:512] = b"RRaA", b"rrAa", b"\0\0\x55\xaa"
    struct.pack_into("<II", info, 488, clusters - 3 - need, 5 + need)
    # clusters 2, 3, 4: the root, EFI and BOOT. The file follows.
    end = 0x0FFFFFFF
    table = [0x0FFFFFF8, end, end, end, end]
    table += [5 + i + 1 for i in range(need - 1)] + [end]

    def entry(name, kind, cluster, length=0):
        return struct.pack("<11sBBBHHHHHHHI", name, kind, 0, 0, 0, 0x5C21, 0x5C21,
                           cluster >> 16, 0, 0x5C21, cluster & 0xFFFF, length)

    def folder(this, parent, *more):
        dots = b"" if this == 2 else entry(b".          ", 0x10, this) + \
            entry(b"..         ", 0x10, 0 if parent == 2 else parent)
        return (dots + b"".join(more)).ljust(SECTOR, b"\0")

    stem, _, suffix = path.partition(".")
    name = stem.ljust(8).encode("ascii") + suffix.ljust(3).encode("ascii")
    fat = struct.pack(f"<{len(table)}I", *table).ljust(size * SECTOR, b"\0")
    head = b"".join([boot, info]).ljust(6 * SECTOR, b"\0") + bytes(boot) + bytes(info)
    return b"".join([
        head.ljust(reserved * SECTOR, b"\0"), fat, fat,
        folder(2, 2, entry(b"UDI-X      ", 0x08, 0), entry(b"EFI        ", 0x10, 3)),
        folder(3, 2, entry(b"BOOT       ", 0x10, 4)),
        folder(4, 3, entry(name, 0x20, 5, len(data))),
        data.ljust(need * SECTOR, b"\0")])


def write_drive(image, path, program):
    """An MBR with one EFI system partition"""
    mbr = bytearray(SECTOR)
    mbr[440:444] = b"UDIX"
    struct.pack_into("<B3sB3sII", mbr, 446, 0x80, b"\xfe\xff\xff", 0xEF, b"\xfe\xff\xff",
                     FIRST, SECTORS)
    mbr[510:] = b"\x55\xaa"
    with open(image, "wb") as out:
        out.write(mbr)
        out.seek(FIRST * SECTOR)
        out.write(fat32(path, program))
        out.truncate((FIRST + SECTORS) * SECTOR)


# ---- the three kinds ----

def make_grub(kernel, image, mode, *words):
    files = {"mk.bin": with_mode(Path(kernel).read_bytes(), mode),
             "grub.cfg": config(mode, "(memdisk)/mk.bin", words)}
    with tempfile.TemporaryDirectory(dir=Path(image).parent) as work:
        program = grub("x86_64-efi", ["all_video", "efi_gop"], files, Path(work))
    write_drive(image, "BOOTX64.EFI", program)


def make_bios(kernel, image, mode, *words):
    """GRUB in the first sectors, as its installer would put it there, and the kernel in
    sectors of its own, as it does not fit into the memory that GRUB starts with."""
    data = with_mode(Path(kernel).read_bytes(), mode)
    where = f"(hd0){FIRST}+{(len(data) + SECTOR - 1) // SECTOR}"
    with tempfile.TemporaryDirectory(dir=Path(image).parent) as work:
        core = bytearray(grub("i386-pc", ["vbe", "biosdisk"],
                              {"grub.cfg": config(mode, where, words)}, Path(work)))
    boot = bytearray((GRUB_LIB / "i386-pc/boot.img").read_bytes())
    # boot.img loads sector 1. The list at the end of that one names the others.
    if struct.unpack_from("<Q", boot, 0x5C) != (1,) or \
            struct.unpack_from("<QHH", core, 0x1F4)[::2] != (2, 0x820):
        fail("this GRUB has another layout")
    rest = (len(core) + SECTOR - 1) // SECTOR - 1
    if rest + 2 > FIRST:
        fail("GRUB is too large")
    struct.pack_into("<QHH", core, 0x1F4, 2, rest, 0x820)
    boot[440:510] = bytes(70)
    with open(image, "wb") as out:
        out.write(boot[:SECTOR])
        out.write(core)
        out.seek(FIRST * SECTOR)
        out.write(data)
        out.truncate(8 * 2048 * SECTOR)


def pe(code, entry):
    """A PE32+ file for AArch64 with one section, after Microsoft's PE format"""
    file_size = (len(code) + SECTOR - 1) // SECTOR * SECTOR
    optional = struct.pack("<HBBIIIII", 0x20B, 0, 0, file_size, 0, 0, entry, 4096)
    optional += struct.pack("<QIIHHHHHHIIIIHHQQQQII", 0, 4096, SECTOR, 0, 0, 0, 0, 0, 0, 0,
                            4096 + (len(code) + 4095) // 4096 * 4096, SECTOR, 0,
                            10, 0, 0, 0, 0, 0, 0, 16)     # 10: an EFI application
    optional += bytes(16 * 8)
    section = struct.pack("<8sIIIIIIHHI", b".text", len(code), 4096, file_size, SECTOR, 0, 0, 0, 0,
                          0xE0000060)                   # read, write, execute; code, data
    head = b"MZ".ljust(60, b"\0") + struct.pack("<I", 64) + b"PE\0\0"
    head += struct.pack("<HHIIIHH", 0xAA64, 1, 0, 0, 0, len(optional), 0x0022)
    return (head + optional + section).ljust(SECTOR, b"\0") + code.ljust(file_size, b"\0")


def make_efi(kernel, image):
    cross = os.environ.get("CROSS_COMPILE", "aarch64-linux-gnu-")
    source = Path(__file__).resolve().parent / "kernel/arm64"

    def tool(name, *args):
        return subprocess.run([cross + name, *map(str, args)], check=True, text=True,
                              stdout=subprocess.PIPE).stdout

    def symbols(path):
        return {line.split()[2]: int(line.split()[0], 16) for line in
                tool("nm", "--defined-only", path).splitlines()}

    with tempfile.TemporaryDirectory(dir=Path(image).parent) as work:
        work = Path(work)
        tool("objcopy", "-O", "binary", kernel, work / "kernel")
        size = symbols(kernel)["_kernel_end"] - symbols(kernel)["_start"]
        tool("gcc", "-O2", "-Wall", "-Wextra", "-ffreestanding", "-fpic", "-fvisibility=hidden",
             "-fshort-wchar", "-fno-stack-protector", "-mgeneral-regs-only", "-mstrict-align",
             "-nostdlib", "-static", "-Wl,--build-id=none", "-Wl,--no-warn-rwx-segments",
             "-Wl,-T," + str(source / "efi.ld"), f"-DKERNEL_SIZE={size:#x}UL",
             f'-DKERNEL="{work / "kernel"}"', source / "efi.S", source / "efi.c",
             "-o", work / "stub.elf")
        if tool("readelf", "-r", work / "stub.elf").count("R_AARCH64"):
            fail("the stub has relocations")
        tool("objcopy", "-O", "binary", work / "stub.elf", work / "stub")
        program = pe((work / "stub").read_bytes(), symbols(work / "stub.elf")["efi_main"])
    write_drive(image, "BOOTAA64.EFI", program)


def main():
    kinds = {"grub": make_grub, "bios": make_bios, "efi": make_efi}
    if len(sys.argv) < 4 or sys.argv[1] not in kinds or \
            (sys.argv[1] == "efi") != (len(sys.argv) == 4):
        raise SystemExit(__doc__)
    kinds[sys.argv[1]](*sys.argv[2:])


if __name__ == "__main__":
    main()
