#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Build UDI-X for your kernel: one object, udi.o, that you link like your own.

    python3 host/kit/build.py -o udi.o --cc x86_64-elf-gcc \\
        --cflags "-m64" udi_uart16550

--cc and --cflags are your kernel's compiler and what it needs for your processor: word
size, and for a kernel at the top of the addresses -mcmodel=kernel. The kit adds the rest:
no red zone, no floating point and no SSE among them. A driver is the name of a directory
in drivers/, or a path to your own. NAME:FILE.txt takes another property file of that
directory, such as udi_uart16550:pci.txt.

It works from any directory. A second run makes only what has changed, so a Makefile can
call it each time. --about DRIVER tells which devices a driver knows, and what to give
kit_add_device() for one that is not on PCI.

udi.o defines kit_* and needs host_*, and hides all other names. See udikit.h.

--list prints the commands and runs none: for a Makefile, CMake or Meson, or for sh.
"""
import argparse
import concurrent.futures
import importlib.util
import os
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

KIT = Path(__file__).resolve().parent
ROOT = KIT.parent.parent
REF = ROOT / "udiref-2001-09-30"
MINI = ROOT / "host/minikernel"
MAPPERS = MINI / "mapper"

# What every kernel needs: no C library, no floating point, nothing that the compiler
# expects from an operating system. The kernel's own flags come after these.
FREE = ("-O2 -ffreestanding -fno-builtin -nostdinc -fno-common -fno-stack-protector -fno-pic -fno-pie"
        " -fno-asynchronous-unwind-tables -fno-unwind-tables").split()
# These must hold whatever the kernel's flags say.
ALWAYS = {"": ["-fno-lto"],
          "x86": ["-fno-lto", "-mno-red-zone", "-mgeneral-regs-only"],
          "arm64": ["-fno-lto", "-mgeneral-regs-only", "-mstrict-align"],
          "riscv": ["-fno-lto", "-mstrict-align"]}
UDI = ["-DSTATIC=static", "-DUDI_VERSION=0x101", f"-I{REF / 'pub_include'}"]
PHYSIO = ["-DUDI_PHYSIO_VERSION=0x101", "-DUDI_PCI_VERSION=0x101"]
# mk_modules.h comes from the minikernel. Its udi_osdep.h must not, so the order counts.
ENV = [*UDI, f"-I{KIT / 'compat'}", f"-I{KIT}", f"-I{MINI / 'osdep'}", f"-I{REF / 'env/common'}"]
METAS = [f"-I{d}" for d in sorted((REF / "meta").iterdir()) if d.is_dir()]
OURS = ["-std=gnu99", "-Wall", "-Wextra"]
DRIVER = ["-std=c90", "-pedantic", "-Wall", "-Wextra"]
OLD = ["-w"]					# code of 2001, which other tests look after

# What the metalanguage libraries of 2001 expect from their build
META_FLAGS = {"gio": ["-DUDI_GIO_VERSION=0x101"], "bridge": ["-DUDI_PHYSIO_VERSION=0x101"],
              "network": ["-DUDI_NIC_VERSION=0x101"], "scsi": ["-DUDI_SCSI_VERSION=0x101"]}
# The interfaces that the kit can use, with their client: source, properties, more flags
DISK, NET = REF / "mapper/common/disk", REF / "mapper/common/net"
CLIENTS = {"udi_x_blk": (MAPPERS / "blkmap_mk.c", KIT / "disk_in_memory.txt", OURS),
           "udi_x_serial": (MAPPERS / "serialmap_mk.c", MAPPERS / "serial.txt", OURS),
           # SCSIMAP_ARM: a disk can be written to, but only after kit_disk_allow_writes().
           "udi_scsi": (MAPPERS / "scsimap_mk.c", MAPPERS / "scsi.txt", [*OURS, "-DSCSIMAP_ARM", f"-I{DISK}"]),
           "udi_nic": (MAPPERS / "netmap_mk.c", MAPPERS / "net.txt", [*OLD, f"-I{NET}"])}
KIT_FILES = ("check", "clock", "defaults", "disk", "dma", "heap", "interrupts", "loop", "messages", "modules",
             "net", "pci", "registers", "serial", "start")


class Failure(Exception):
    pass


def fail(text):
    raise Failure(text)


def load_gen_sprops():
    spec = importlib.util.spec_from_file_location("gen_sprops", ROOT / "tools/gen_sprops.py")
    module = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(module)
    return module


GEN = load_gen_sprops()


class Props:
    """The lines of a property file that matter for a build."""

    def __init__(self, path):
        self.path = Path(path)
        try:
            lines = [t for _, t in GEN.logical_lines(self.path.read_text(), str(path)) if t]
        except OSError as error:
            fail(f"cannot read {error.filename}: {error.strerror}")

        def words(key):
            return [w for t in lines if t[0] == key for w in t[1:]]
        self.requires = [t[1] for t in lines if t[0] == "requires"]
        self.provides = [t[1] for t in lines if t[0] == "provides"]
        self.options = words("compile_options")
        self.shortname = " ".join(words("shortname"))
        directory = self.path.parent
        files = words("source_files")
        self.sources = [directory / f for f in files if f.endswith(".c")]
        self.headers = [directory / f for f in files if f.endswith(".h")]
        # Shared code is named by its path, as in ../virtio/virtio.c.
        self.includes = [f"-I{os.path.normpath(d)}" for d in
                         sorted({directory} | {(directory / f).parent for f in files})]


class Step:
    def __init__(self, output, command, inputs, depends=None):
        self.output, self.command, self.inputs, self.depends = output, [str(c) for c in command], inputs, depends


class Plan:
    """The commands, in an order that works."""

    def __init__(self, options, output, directory):
        self.options, self.output, self.directory = options, output, directory
        self.steps, self.objects = [], []
        cross = re.sub(r"(gcc|clang|cc)(-[\d.]+)?$", "", options.cc) if "clang" not in options.cc else ""
        self.ld = options.ld or cross + "ld"
        self.objcopy = options.objcopy or cross + "objcopy"
        for tool in (options.cc, self.ld, self.objcopy):
            if not shutil.which(tool):
                fail(f"there is no program {tool}. See --cc, --ld and --objcopy")
        cflags = shlex.split(options.cflags)
        self.processor = self.find_processor(cflags)
        include = self.ask([options.cc, "-print-file-name=include"]) if "clang" not in options.cc else \
            self.ask([options.cc, "-print-resource-dir"]) + "/include"
        loops = ["-fno-tree-loop-distribute-patterns"] if "clang" not in options.cc else []
        self.compiler = [options.cc, *FREE, *loops, "-isystem", include, *cflags, *ALWAYS[self.processor]]

    def ask(self, command):
        done = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if done.returncode:
            fail(f"{shlex.join(command)}\n{done.stdout}")
        return done.stdout.strip()

    def find_processor(self, cflags):
        macros = subprocess.run([self.options.cc, *FREE, *cflags, "-dM", "-E", "-x", "c", os.devnull],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if macros.returncode:
            fail(f"{self.options.cc} does not accept --cflags:\n{macros.stdout}")
        names = set(re.findall(r"#define (\w+)", macros.stdout))
        # The third one is for ld: one ld can serve kernels of 32 and of 64 bits.
        for name, processor, emulation in (("__x86_64__", "x86", "elf_x86_64"), ("__i386__", "x86", "elf_i386"),
                                           ("__aarch64__", "arm64", None),
                                           ("__riscv", "riscv", "elf64lriscv" if "__LP64__" in names else "elf32lriscv")):
            if name in names:
                self.emulation = ["-m", emulation] if emulation else []
                return processor
        fail(f"{self.options.cc} compiles for a processor that host/kit/cpu.h does not know")

    def compile(self, name, source, flags):
        target = self.directory / f"{name}.o"
        source = os.path.normpath(source)
        self.steps.append(Step(target, [*self.compiler, *flags, "-c", source, "-o", target], [source],
                               target.with_suffix(".d")))
        return target

    def merge(self, target, objects, keep):
        """Several objects into one, in which only the names of `keep' can be seen."""
        whole = self.directory / (target.stem + ".all.o")
        self.steps.append(Step(whole, [self.ld, *self.emulation, "-r", "-T", KIT / "merge.ld", *objects, "-o", whole], objects))
        names = [f"--keep-global-symbol={k}" for k in keep]
        self.steps.append(Step(target, [self.objcopy, *names, whole, target], [whole]))
        return target


def find_driver(name):
    """drivers/NAME or a path, and which property file"""
    where, _, file = name.partition(":")
    directory = Path(where) if "/" in where else ROOT / "drivers" / where
    if not directory.is_dir():
        near = sorted(p.name for p in (ROOT / "drivers").glob(f"*{where.removeprefix('udi_')}*"))
        fail(f"there is no driver {where}" + (f". Did you mean {' or '.join(near[:4])}?" if near else
             ": names are those of the directories in drivers/"))
    return Props(directory / (file or "udiprops.txt"))


# The first number of devices that no bus reports. This project and the reference gave them.
MADE_UP = {"0x5043", "0x434d"}


def about(name):
    """What somebody must know before the driver is added to a kernel, from its property file"""
    props = find_driver(name)
    text = props.path.read_text()
    lines = [t for _, t in GEN.logical_lines(text, str(props.path)) if t]
    messages = {t[1]: " ".join(t[2:]) for t in lines if t[0] == "message"}
    title = next((messages.get(t[1], "") for t in lines if t[0] == "name"), "")
    where = os.path.relpath(props.path, ROOT) if props.path.is_relative_to(ROOT) else props.path
    print(f"{name}: {title} ({where})\n")
    calls = {"udi_scsi": "kit_disk_*", "udi_nic": "kit_net_*", "udi_x_serial": "kit_serial_*"}
    for meta in props.requires:
        if meta in ("udi", "udi_physio", "udi_bridge"):
            continue
        print(f"Your kernel uses it with {calls[meta]}." if meta in calls else
              f"It needs an adapter for {meta}. See --adapter and the guide.")
    added = False
    for line in (t for t in lines if t[0] == "device"):
        values = {line[i]: line[i + 2] for i in range(3, len(line) - 2, 3)}
        vendor, what = values.get("pci_vendor_id"), messages.get(line[1], "")
        if values.get("bus_type") != "pci":
            print(f"  not with the kit: {what}")
        elif vendor in MADE_UP:
            added = True
            print(f"  .vendor = {vendor}, .device = {values.get('pci_device_id')}: {what}")
        else:
            number = f"{vendor[2:]}:{values['pci_device_id'][2:]}" if vendor and "pci_device_id" in values else \
                "class " + "".join(values.get(k, "0x..")[2:] for k in ("pci_base_class", "pci_sub_class", "pci_prog_if"))
            print(f"  PCI {number.lower()}: {what}")	# written as kit_check(4) does
    if added:
        print("\nNo bus reports the ones with .vendor, so name them with kit_add_device(). `Register set 1'\n"
              "or UDI_PCI_BAR_1 below is reg[1], and `interrupt 1' is irq[1]. If the text does not give\n"
              "them, look into PROVENANCE.md in the same directory.")
    notes = []
    for line in text.splitlines():			# the comment at the top
        if line and not line.startswith("#"):
            break
        if not re.match(r"#\s*(SPDX|Copyright)", line):
            notes.append(line[1:].removeprefix(" "))
    print("\n" + "\n".join(notes).strip("\n"))
    others = sorted(p.name for p in props.path.parent.glob("*.txt") if p != props.path and
                    p.read_text().find("properties_version") >= 0)
    if others:
        print(f"\nOther property files, to be named after a colon: {', '.join(others)}")


def sizes(plan):
    """How much udi.o adds to a kernel, if there is a program that says so"""
    tool = plan.objcopy.replace("objcopy", "size")
    if not shutil.which(tool):
        return ""
    done = subprocess.run([tool, str(plan.output)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    numbers = done.stdout.splitlines()[-1].split()[:3] if not done.returncode else []
    if len(numbers) != 3 or not all(n.isdigit() for n in numbers):
        return ""
    code, data, bss = (-(-int(n) // 1024) for n in numbers)
    return f". It has {code} KiB of code, {data} of data and {bss} of .bss"


def make_plan(options):
    output = Path(os.path.abspath(options.output))
    directory = output.with_name(output.name + ".d")
    plan = Plan(options, output, directory)
    metas = {}
    for path in sorted((REF / "meta").glob("*/udiprops.txt")):
        props = Props(path)
        metas[props.provides[0]] = props
    names = [] if options.no_checks else ["udi_ramdisk"]
    names += [n for n in dict.fromkeys(options.drivers) if n not in names]
    drivers = [find_driver(name) for name in names]

    adapters = [Props(Path(a) / "udiprops.txt") for a in options.adapter]

    # Which interfaces, and so which clients. A client can need an interface of its own.
    wanted = ["udi_bridge"]
    for props in drivers + adapters:
        wanted += [m for m in props.requires if m in metas and m not in wanted]
    clients = [m for m in wanted if m in CLIENTS]
    for meta in clients:
        wanted += [m for m in Props(CLIENTS[meta][1]).requires if m in metas and m not in wanted]
    usable = set(CLIENTS).union(*(a.requires for a in adapters))
    for name, props in zip(names, drivers):
        used = [m for m in props.requires if m in metas and m != "udi_bridge"]
        if used and not set(used) & usable:
            print(f"build.py: note: {name} will start, but nothing can use it: the kit has no client for "
                  f"{' or '.join(used)}. See --adapter", file=sys.stderr)

    # The environment, the kit, the interfaces and the bus
    objects = []
    for source in sorted((REF / "env/common").glob("*.c")):
        if source.stem != "mkpop":
            objects.append(plan.compile(f"env_{source.stem}", source,
                                        [*OLD, *ENV, "-Dudi_init_info=udi_env_init_info"]))
    has = [f"-DKIT_HAS_CHECKS={int(not options.no_checks)}",
           *(f"-DKIT_HAS_{what}={int(meta in clients)}" for what, meta in
             (("SERIAL", "udi_x_serial"), ("DISK", "udi_scsi"), ("NET", "udi_nic")))]
    vfio = REF / "env/linux-vfio"
    for name in KIT_FILES:
        objects.append(plan.compile(f"kit_{name}", KIT / f"{name}.c",
                                    [*OURS, *ENV, *PHYSIO, *has, "-DUDI_X_BLK_VERSION=0x091", f"-I{MAPPERS}", f"-I{DISK}",
                                     f"-I{REF / 'mapper/common/bridge'}", f"-I{REF / 'meta/blk'}", f"-I{vfio}"]))
    objects.append(plan.compile("lvx_dma", vfio / "lvx_dma.c",
                                [*OURS, *ENV, "-Dlvx_mem_alloc=osdep_mem_alloc", "-Dlvx_mem_free=osdep_mem_free",
                                 "-Dlvx_printf=kit_dma_message", "-Dlvx_assert_fail=osdep_assert_fail"]))
    objects.append(plan.compile("meta_mgmt", REF / "meta/mgmt/udi_mgmt.c",
                                [*OLD, *ENV, "-DUDI_MGMT_VERSION=0x101"]))
    table = [(MINI / "osdep/udiprops.txt", "udi_meta_info")]
    for name in wanted:
        props = metas[name]
        for source in props.sources:
            folder = props.path.parent
            objects.append(plan.compile(f"meta_{name}_{source.stem}", source,
                                        [*OLD, *ENV, f"-I{folder}", *props.options,
                                         *META_FLAGS.get(folder.name, []), f"-Dudi_meta_info={name}_meta_info"]))
        table.append((props.path, f"{name}_meta_info"))
    bridge = REF / "mapper/common/bridge"
    objects.append(plan.compile("bus", bridge / "udi_bridge.c",
                                [*OLD, *ENV, *PHYSIO, "-DBRIDGE_MAPPER_BRIDGE_META=1", f"-I{bridge}",
                                 "-Dudi_init_info=bus_init_info"]))
    table.append((bridge / "udiprops.txt", "bus_init_info"))
    if not options.no_checks:
        objects.append(plan.compile("kit_timer", KIT / "timer_module.c",
                                    [*OURS, *ENV, f"-I{MAPPERS}", "-Dudi_init_info=kit_timer_init_info"]))
        table.append((KIT / "timer.txt", "kit_timer_init_info"))
    for meta in clients:
        source, properties, flags = CLIENTS[meta]
        label = f"{source.stem}_init_info"
        objects.append(plan.compile(f"client_{source.stem}", source,
                                    [*flags, *ENV, f"-I{MAPPERS}", *METAS, *Props(properties).options,
                                     f"-Dudi_init_info={label}"]))
        table.append((properties, label))
    # Clients from outside the kit. They may use kit.h, and their headers name what they show.
    public = [KIT / "udikit.h"]
    for props in adapters:
        label = "adapter_" + re.sub(r"\W", "_", props.shortname) + "_init_info"
        if not props.sources or not props.headers:
            fail(f"{props.path}: source_files must name the .c files and the .h file of the adapter")
        for source in props.sources:
            objects.append(plan.compile(f"{label}_{source.stem}", source,
                                        [*OURS, *ENV, f"-I{MAPPERS}", *METAS, *props.options, *props.includes,
                                         f"-Dudi_init_info={label}"]))
        table.append((props.path, label))
        public += props.headers

    # The drivers. They see the public headers only, and keep their names to themselves.
    seen = {}
    for name, props in zip(names, drivers):
        label = "driver_" + re.sub(r"\W", "_", props.shortname) + "_init_info"
        code = (tuple(props.sources), tuple(props.options))
        if not props.sources:
            fail(f"{props.path} names no source_files")
        if code not in seen:			# or a second property file of the same code
            if label in seen.values():
                fail(f"two drivers have the shortname {props.shortname}")
            seen[code] = label
            parts = [plan.compile(f"{label}_{s.stem}", s, [*DRIVER, *UDI, *METAS, *props.options, *props.includes,
                                                          f"-Dudi_init_info={label}"]) for s in props.sources]
            objects.append(plan.merge(directory / f"{label}.o", parts, [label]))
        elif any(p.shortname == props.shortname for p in drivers[:drivers.index(props)]):
            fail(f"{name}: another property file with the shortname {props.shortname} is already in use")
        table.append((props.path, seen[code]))

    modules = directory / "modules.c"
    plan.steps.append(Step(modules, [sys.executable, "-I", ROOT / "tools/gen_sprops.py", "--target", "mk",
                                     "-o", modules, *(f"{p}:{s}" for p, s in table)], [p for p, _ in table]))
    objects.append(plan.compile("modules", modules, [*OURS, "-Wno-missing-field-initializers", *ENV]))
    text = "".join(re.sub(r"/\*.*?\*/", "", h.read_text(), flags=re.S) for h in public)
    shown = re.findall(r"\b(kit_\w+)\(", text)
    # The defaults of host_*, too: they are weak, so the kernel's own take their place.
    weak = re.findall(r"^DEFAULT\(.*?(host_\w+),", (KIT / "defaults.c").read_text(), flags=re.M)
    plan.merge(output, objects, [*dict.fromkeys(shown), *weak])
    return plan


def stale(step, commands):
    """Is this output missing, older than what it is made from, or made in another way?"""
    if not step.output.exists() or commands.get(str(step.output)) != shlex.join(step.command):
        return True
    built = step.output.stat().st_mtime_ns
    inputs = list(step.inputs)
    if step.depends is not None:
        if not step.depends.exists():
            return True
        inputs = shlex.split(step.depends.read_text().replace("\\\n", " ").split(":", 1)[1])
    return any(not Path(i).exists() or Path(i).stat().st_mtime_ns > built for i in inputs)


def run_step(step):
    command = step.command + (["-MD", "-MF", str(step.depends)] if step.depends else [])
    done = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if done.returncode:
        step.output.unlink(missing_ok=True)
        fail(f"{done.stdout}failed: {shlex.join(command)}")
    return done.stdout


def run_plan(plan, jobs):
    plan.directory.mkdir(parents=True, exist_ok=True)
    record = plan.directory / "commands.txt"
    commands = dict(line.split("\t", 1) for line in record.read_text().splitlines()) if record.exists() else {}
    made = 0

    def run(steps):
        nonlocal made
        todo = [s for s in steps if stale(s, commands)]
        for step, text in zip(todo, pool.map(run_step, todo)):
            print(text, end="", file=sys.stderr)
            commands[str(step.output)] = shlex.join(step.command)
            made += 1

    # Compile side by side what depends on nothing that is made here. The rest in turn.
    made_here = {str(s.output) for s in plan.steps}
    first = [s for s in plan.steps if not any(str(i) in made_here for i in s.inputs)]
    try:
        with concurrent.futures.ThreadPoolExecutor(max(1, jobs)) as pool:
            run(first)
            for step in plan.steps:
                if step not in first:
                    run([step])
    finally:
        record.write_text("".join(f"{o}\t{c}\n" for o, c in sorted(commands.items())))
    return made


def check_names(plan):
    """udi.o may need only host_*. Anything else would be an error at the kernel's link."""
    nm = plan.objcopy.replace("objcopy", "nm")
    text = subprocess.run([nm, "-u", str(plan.output)], stdout=subprocess.PIPE, text=True).stdout
    wrong = sorted({line.split()[-1] for line in text.splitlines() if line.strip()} - {"host_write"})
    if wrong:
        plan.output.unlink()
        fail(f"udi.o needs names that no kernel has: {' '.join(wrong)}. This is a fault in the kit or in a driver")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("drivers", nargs="*", metavar="DRIVER")
    parser.add_argument("-o", "--output", default="udi.o", help="the object to make (default udi.o)")
    parser.add_argument("--cc", default="gcc", help="your kernel's compiler (default gcc)")
    parser.add_argument("--cflags", default="", help="its flags for your processor, in one argument")
    parser.add_argument("--ld", help="default: the one that belongs to --cc")
    parser.add_argument("--objcopy", help="default: the one that belongs to --cc")
    parser.add_argument("--adapter", action="append", default=[], metavar="DIR",
                        help="add a client of your own for another interface, as example/rtc is one")
    parser.add_argument("--no-checks", action="store_true",
                        help="leave out udi_ramdisk and what else only kit_check() needs")
    parser.add_argument("--list", action="store_true", help="print the commands instead of running them")
    parser.add_argument("--about", action="store_true",
                        help="build nothing: print which devices the drivers know, and what to give kit_add_device()")
    parser.add_argument("-j", type=int, default=4, metavar="N", help="compilers at a time (default 4)")
    # argparse takes "-m64" after --cflags for an option of its own.
    words = sys.argv[1:]
    for i in range(len(words) - 1, 0, -1):
        if words[i - 1] == "--cflags":
            words[i - 1:i + 1] = [f"--cflags={words[i]}"]
    options = parser.parse_args(words)
    if options.about:
        if not options.drivers:
            fail("--about wants the name of a driver, such as udi_i8042")
        for name in options.drivers:
            about(name)
        return 0
    plan = make_plan(options)
    if options.list:
        print(f"mkdir -p {shlex.quote(str(plan.directory))}")
        for step in plan.steps:
            print(shlex.join(step.command))
        return 0
    made = run_plan(plan, options.j)
    if made:
        check_names(plan)
    print(f"{options.output}: {len(plan.steps)} steps, {made} of them now{sizes(plan) if made else ''}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Failure, GEN.PropsError) as error:
        sys.exit(f"build.py: {error}")
