#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Build and run the tests in tests/qtest/. host/qtest/README.md explains them.

    run.py                     all tests
    run.py NAME ...            these tests
    run.py --faults [NAME ...] show that the tests fail on the faults they list
    run.py NAME --case CASE [--fault FAULT] [--keep]
                               one run, with its output
    run.py --qemu TARGET ARGS...
                               QEMU's monitor on a machine as the tests have it
"""
import argparse
import concurrent.futures
import fcntl
import importlib.util
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

HOST = Path(__file__).resolve().parent
ROOT = HOST.parent.parent
REF = ROOT / "udiref-2001-09-30"
MINI = ROOT / "host/minikernel"
TESTS = ROOT / "tests/qtest"
OUT = ROOT / "build/qtest"
CC = os.environ.get("CC", "gcc")

SANITIZE = "-fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer".split()
COMMON = ["-g", "-O1", "-fno-common", *SANITIZE]
STRICT = ["-Wall", "-Wextra", "-Werror"]
METAS = [f"-I{d}" for d in sorted((REF / "meta").iterdir()) if d.is_dir()]
UDI = f"-I{REF / 'pub_include'}"
# The host's mk.h comes before the minikernel's.
ENV = [f"-I{HOST / 'osdep'}", f"-I{HOST / 'include'}", f"-I{MINI / 'osdep'}", f"-I{REF / 'env/common'}", UDI,
       "-DUDI_VERSION=0x101", "-DSTATIC=static"]
PHYSIO = ["-DUDI_PHYSIO_VERSION=0x101", "-DUDI_PCI_VERSION=0x101"]
# What the 2001 metalanguage libraries expect from their build.
META_FLAGS = {
    "mgmt": ["-DUDI_MGMT_VERSION=0x101"],
    "gio": ["-DUDI_GIO_VERSION=0x101"],
    "bridge": ["-DUDI_PHYSIO_VERSION=0x101"],
    "network": ["-DUDI_NIC_VERSION=0x101"],
    "scsi": ["-DUDI_SCSI_VERSION=0x101"],
}
CLIENT_FLAGS = {
    "net": [f"-I{REF / 'mapper/common/net'}"],
    "scsi": [f"-I{REF / 'mapper/common/disk'}", "-DSCSIMAP_ARM", "-DSCSIMAP_PASSTHRU"],
}
CLIENT_FLAGS["scsi_cd"] = CLIENT_FLAGS["scsi"]


class Failure(Exception):
    pass


def fail(text):
    raise Failure(text)


# ---- properties ------------------------------------------------------------

def load_gen_sprops():
    spec = importlib.util.spec_from_file_location("gen_sprops", ROOT / "tools/gen_sprops.py")
    module = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(module)
    return module


GEN = load_gen_sprops()


class Props:
    """The build-time lines of a udiprops.txt."""

    def __init__(self, path, directory=None):
        self.path = Path(path)
        directory = directory or self.path.parent
        if not self.path.is_file():
            fail(f"no {self.path}")
        lines = [tokens for _, tokens in GEN.logical_lines(self.path.read_text(), str(path)) if tokens]

        def words(key):
            return [w for t in lines if t[0] == key for w in t[1:]]
        self.requires = [t[1] for t in lines if t[0] == "requires"]
        self.provides = [t[1] for t in lines if t[0] == "provides"]
        self.options = words("compile_options")
        self.files = words("source_files")
        self.shortname = " ".join(words("shortname"))
        self.sources = [directory / f for f in self.files if f.endswith(".c")]
        # Shared code is named by its path, as in ../virtio/virtio.c.
        self.includes = [f"-I{d}" for d in sorted({directory} | {(directory / f).parent for f in self.files})]


def meta_table():
    table = {}
    for path in sorted((REF / "meta").glob("*/udiprops.txt")):
        props = Props(path)
        table[props.provides[0]] = props
    return table


# ---- compiling --------------------------------------------------------------

def run_tool(command):
    done = subprocess.run([str(c) for c in command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if done.returncode:
        fail(f"{shlex.join(str(c) for c in command)}\n{done.stdout}")
    return done.stdout


def replace(path, command):
    """Run a command that writes to its last argument, then put the result in place at once."""
    temporary = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    try:
        run_tool([*command, temporary])
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def stale(target, command, inputs):
    stamp = target.with_name(target.name + ".cmd")
    if not target.exists() or not stamp.exists() or stamp.read_text() != command:
        return True
    built = target.stat().st_mtime_ns
    return any(not Path(i).exists() or Path(i).stat().st_mtime_ns > built for i in inputs)


def compile_object(target, source, flags):
    target.parent.mkdir(parents=True, exist_ok=True)
    command = [CC, *flags, "-c", str(source)]
    text = shlex.join(command)
    depends = target.with_suffix(".d")
    inputs = [source]
    if depends.exists():
        inputs = shlex.split(depends.read_text().replace("\\\n", " ").split(":", 1)[1])
    if stale(target, text, inputs):
        replace(target, [*command, "-MD", "-MF", depends, "-o"])
        target.with_name(target.name + ".cmd").write_text(text)
    return target


def module_object(directory, symbol, objects):
    """Link one UDI module, which keeps its globals to itself."""
    target = directory / f"{symbol}.module.o"
    if stale(target, symbol, objects):
        replace(target, ["ld", "-r", *objects, "-o"])
        run_tool(["objcopy", "-G", symbol, target])
        target.with_name(target.name + ".cmd").write_text(symbol)
    return target


def freestanding():
    include = run_tool([CC, "-print-file-name=include"]).strip()
    return ["-ffreestanding", "-fno-builtin", "-nostdinc", "-isystem", include]


# ---- a test --------------------------------------------------------------------

class Test:
    def __init__(self, name):
        self.name = name
        self.directory = TESTS / name
        self.out = OUT / "tests" / name
        self.drivers, self.clients, self.faults = [], [], []
        self.timeout = 60
        conf = self.directory / "test.conf"
        if not conf.is_file():
            fail(f"no test {name}: {conf} is missing")
        for number, line in enumerate(conf.read_text().splitlines(), 1):
            words = line.split("#")[0].split()
            if not words:
                continue
            key, values = words[0], words[1:]
            if key == "driver" and 1 <= len(values) <= 2:
                self.drivers.append(ROOT / "drivers" / values[0] / (values[1] if values[1:] else "udiprops.txt"))
            elif key == "client" and values and (len(values) > 1) == (values[0] == "gio"):
                self.clients.append(self.client(*values))
            elif key == "fault" and len(values) == 2:
                self.faults.append(tuple(values))
            elif key == "timeout" and len(values) == 1 and values[0].isdigit():
                self.timeout = int(values[0])
            else:
                fail(f"{conf}:{number}: cannot read: {line}")
        if not self.faults:
            fail(f"{conf} lists no fault")

    def client(self, name, *gio_types):
        own, mini = HOST / "mapper" / f"{name}.txt", MINI / "mapper" / f"{name}.txt"
        if not gio_types:
            return Props(own if own.exists() else mini)
        filled = self.out / "gio.txt"
        filled.parent.mkdir(parents=True, exist_ok=True)
        filled.write_text(mini.read_text() + "".join(f"device 101 1 gio_type string {t}\n" for t in gio_types))
        return Props(filled, mini.parent)

    def build(self):
        free = freestanding()
        metas = meta_table()
        objects, table, wanted = [], [], ["udi_bridge"]

        def add_module(props, flags, directory):
            for meta in props.requires:
                if meta not in wanted and meta in metas:
                    wanted.append(meta)
            label = re.sub(r"\W", "_", props.shortname) + "_init_info"
            flags = [*flags, *props.options, *props.includes, f"-Dudi_init_info={label}"]
            key = (tuple(props.sources), tuple(props.options))
            if key in seen:			# a second property file of the same code
                table.append((props.path, seen[key]))
                return
            if label in seen.values():
                fail(f"two modules have the shortname {props.shortname}")
            seen[key] = label
            parts = [compile_object(directory / label / f"{s.stem}.o", s, flags) for s in props.sources]
            # Tests call the clients. A driver keeps its symbols to itself.
            objects.extend(parts if directory == clients else [module_object(directory, label, parts)])
            table.append((props.path, label))

        seen = {}
        shared, clients = OUT / "common", OUT / "common/clients"
        for props in self.clients:
            # The network and SCSI clients include mappers of 2001.
            old = CLIENT_FLAGS.get(props.path.stem)
            add_module(props, [*COMMON, *(STRICT if old is None else ["-w"]), "-std=gnu99", *ENV,
                               f"-I{MINI / 'mapper'}", *METAS, *(old or [])], clients)
        for path in self.drivers:
            add_module(Props(path), ["-std=c90", "-pedantic", *COMMON, *STRICT, *free, UDI, *METAS], shared)
        objects += common_objects(shared, metas, wanted)
        modules = self.out / "modules.c"
        self.out.mkdir(parents=True, exist_ok=True)
        entries = [(MINI / "osdep/udiprops.txt", "udi_meta_info")]
        entries += [(metas[m].path, f"{m}_meta_info") for m in wanted]
        entries += [(REF / "mapper/common/platform/udiprops.txt", "plat_map_init_info"),
                    (REF / "mapper/common/bridge/udiprops.txt", "brdg_map_init_info")]
        text = run_tool([sys.executable, "-I", ROOT / "tools/gen_sprops.py", "--target", "mk", "-o", "/dev/stdout",
                         *(f"{p}:{s}" for p, s in entries + table)])
        if not modules.exists() or modules.read_text() != text:
            modules.write_text(text)
        objects.append(compile_object(self.out / "modules.o", modules, [*COMMON, "-Wall", *ENV]))
        drivers = [f"-I{p.parent}" for p in self.drivers]
        for source in sorted(self.directory.glob("*.c")):
            objects.append(compile_object(
                self.out / f"{source.stem}.o", source,
                [*COMMON, *STRICT, "-std=gnu11", "-Wno-missing-field-initializers", "-DUDI_VERSION=0x101",
                 f"-I{HOST / 'include'}", f"-I{HOST}", f"-I{HOST / 'mapper'}", f"-I{MINI / 'mapper'}", UDI, *METAS, *drivers]))
        self.binary = self.out / "test"
        if stale(self.binary, " ".join(map(str, objects)), objects):
            replace(self.binary, [CC, *SANITIZE, *objects, "-o"])
            self.binary.with_name("test.cmd").write_text(" ".join(map(str, objects)))
        listing = [line.split() for line in run_tool([self.binary, "--list"]).splitlines()]
        self.cases = [case for case, _, _ in listing]
        if not self.cases or len(set(self.cases)) != len(self.cases):
            fail(f"{self.name}: qt_cases is empty or has a name twice")
        for fault, case in self.faults:
            if case not in self.cases:
                fail(f"{self.name}: fault {fault} names the unknown case {case}")
        self.check_coverage({machine.split(",")[0] for _, _, machine in listing})
        for target in sorted({target for _, target, _ in listing}):
            prepare_qemu(target)

    def check_coverage(self, machines):
        """The driver list must not claim more or less than runs here. tools/driver_matrix.py checks the rest."""
        path = self.directory / "coverage"
        if not path.is_file():
            fail(f"{path} is missing")
        lines = [line.split("#")[0].split() for line in path.read_text().splitlines()]
        boards = {board for words in lines if words[:1] == ["boards"] for board in words[1:]}
        if boards != machines:
            fail(f"{path}: boards are {' '.join(sorted(boards))}, the cases use {' '.join(sorted(machines))}")
        for package in [words[1] for words in lines if len(words) == 2 and words[0] == "package"]:
            if package not in [d.parent.name for d in self.drivers]:
                fail(f"{path}: {package} is not a driver of test.conf")


def common_objects(out, metas, wanted):
    """The environment, this host, the bus mappers and the metalanguages."""
    objects = []
    for source in sorted((REF / "env/common").glob("*.c")):
        if source.stem != "mkpop":
            objects.append(compile_object(out / "env" / f"{source.stem}.o", source,
                                          [*COMMON, "-Wall", "-Wno-unused", *ENV, "-Dudi_init_info=udi_env_init_info"]))
    for source in sorted((HOST / "osdep").glob("*.c")):
        objects.append(compile_object(out / "host" / f"{source.stem}.o", source,
                                      [*COMMON, *STRICT, "-std=gnu11", *ENV, *PHYSIO,
                                       f"-I{REF / 'mapper/common/bridge'}", f"-I{REF / 'mapper/common/platform'}",
                                       *METAS]))
    objects.append(compile_object(out / "meta/mgmt.o", REF / "meta/mgmt/udi_mgmt.c",
                                  [*COMMON, *ENV, *META_FLAGS["mgmt"]]))
    for name in wanted:
        props = metas[name]
        directory = props.path.parent.name
        for source in props.sources:
            objects.append(compile_object(out / "meta" / directory / f"{source.stem}.o", source,
                                          [*COMMON, *ENV, f"-I{props.path.parent}", *props.options,
                                           *META_FLAGS.get(directory, []), f"-Dudi_meta_info={name}_meta_info"]))
    bridge = REF / "mapper/common/bridge/udi_bridge.c"
    for name, flags in (("brdg_map", []), ("plat_map", ["-DBRIDGE_MAPPER_PLATFORM=1"])):
        part = compile_object(out / name / "udi_bridge.o", bridge,
                              [*COMMON, *ENV, *PHYSIO, *flags, "-DBRIDGE_MAPPER_BRIDGE_META=1",
                               f"-I{bridge.parent}", f"-I{REF / 'mapper/common/platform'}",
                               f"-I{REF / 'meta/platform'}", f"-Dudi_init_info={name}_init_info"])
        objects.append(module_object(out, f"{name}_init_info", [part]))
    return objects


# ---- QEMU -------------------------------------------------------------------------

def prepare_qemu(target):
    """Make sure that qemu-system-TARGET has -accel qtest. See README.md, "The accelerator"."""
    qemu = shutil.which(f"qemu-system-{target}")
    if not qemu:
        fail(f"qemu-system-{target} is not installed")
    modules = OUT / "accel"
    module = modules / f"accel-qtest-{target}.so"
    if "qtest" in run_tool([qemu, "-accel", "help"]).split():
        module.unlink(missing_ok=True)
        return
    version = run_tool([qemu, "--version"]).split()[3]
    stamps = set(re.findall(rb"qemu_stamp_[0-9a-f]{40}", Path(qemu).read_bytes()))
    if not version.startswith("8.2.") or len(stamps) != 1:
        fail(f"{qemu} ({version}) has no -accel qtest, and host/qtest/accel is verified for QEMU 8.2 with modules only")
    modules.mkdir(parents=True, exist_ok=True)
    command = [CC, "-shared", "-fPIC", "-O2", "-Wall", "-Wextra", f"-DSTAMP={stamps.pop().decode()}",
               str(HOST / "accel/qtest_accel.c"), "-o"]
    if stale(module, shlex.join(command), [HOST / "accel/qtest_accel.c"]):
        replace(module, command)
        module.with_name(module.name + ".cmd").write_text(shlex.join(command))


def explore(target, arguments):
    """Replace this process with QEMU as the tests start it, and its monitor."""
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / ".lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        prepare_qemu(target)
    qemu = f"qemu-system-{target}"
    os.environ["QEMU_MODULE_DIR"] = str(OUT / "accel")
    os.execvp(qemu, [qemu, "-accel", "qtest", "-nodefaults", "-display", "none", "-monitor", "stdio", *arguments])


def run_case(test, case, fault=None, keep=False):
    """One process. Returns its exit status (None: timeout), its output and its directory."""
    runs = OUT / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix=f"{test.name}.{case}.", dir=runs))
    environment = dict(os.environ, QEMU_MODULE_DIR=str(OUT / "accel"),
                       ASAN_OPTIONS="exitcode=99:detect_leaks=1",
                       UBSAN_OPTIONS="exitcode=99:print_stacktrace=1")
    environment.pop("QT_FAULT", None)
    if fault:
        environment["QT_FAULT"] = fault
    log = directory / "log.txt"
    with open(log, "wb") as output:
        process = subprocess.Popen([test.binary, case, directory], stdin=subprocess.DEVNULL, stdout=output,
                                   stderr=subprocess.STDOUT, env=environment, start_new_session=True)
        try:
            status = process.wait(test.timeout)
        except subprocess.TimeoutExpired:
            status = None
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)		# only this test and its QEMU
                process.wait()
    text = log.read_text(errors="replace")
    if not keep and (status == 0 or (fault and status == 1)):
        shutil.rmtree(directory)
        directory = None
    return status, text, directory


def describe(status):
    return {None: "timeout", 0: "passed", 1: "failed a check", 3: "QEMU was lost", 99: "sanitizer report"}.get(status, f"exit status {status}")


def report(text):
    """The failed checks, which a sanitizer report may push out of sight, and the end of the log."""
    lines = text.splitlines()
    print("\n".join("    " + l for l in [*(l for l in lines[:-25] if l.startswith("FAIL ")), *lines[-25:]]))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", metavar="NAME")
    parser.add_argument("--faults", action="store_true", help="inject each listed fault and expect a failure")
    parser.add_argument("--case", help="run one case and print its output")
    parser.add_argument("--fault", help="with --case: inject this fault")
    parser.add_argument("--keep", action="store_true", help="keep the directories of all runs")
    parser.add_argument("--build", action="store_true", help="only build")
    parser.add_argument("-j", type=int, default=4, metavar="N", help="runs at a time (default 4)")
    parser.add_argument("--qemu", nargs=argparse.REMAINDER, metavar="TARGET ARGS",
                        help="run qemu-system-TARGET as the tests do, with its monitor")
    options = parser.parse_args()
    if options.qemu is not None:
        if not options.qemu:
            parser.error("--qemu needs a target such as arm")
        explore(options.qemu[0], options.qemu[1:])
    names = options.names or sorted(p.name for p in TESTS.iterdir() if p.is_dir())
    if options.case and len(names) != 1:
        parser.error("--case needs one test")
    if not names:
        fail(f"no tests in {TESTS}")

    OUT.mkdir(parents=True, exist_ok=True)
    tests, bad = [], 0
    with open(OUT / ".lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for name in names:
            try:
                test = Test(name)
                test.build()
                tests.append(test)
            except (Failure, GEN.PropsError) as error:
                print(f"FAIL qtest {name}: build\n{error}")
                bad += 1
    if options.build:
        return bad != 0
    if options.case:
        if bad:
            return 1
        status, text, directory = run_case(tests[0], options.case, options.fault, options.keep)
        print(text, end="")
        print(f"{describe(status)}{f', see {directory}' if directory else ''}")
        return status != 0

    if options.faults:
        # A case that fails anyway demonstrates nothing, so it first runs without a fault.
        jobs = [(t, c, f) for t in tests for c in t.cases if c in [case for _, case in t.faults]
                for f in [None, *(fault for fault, case in t.faults if case == c)]]
    else:
        jobs = [(t, c, None) for t in tests for c in t.cases]
    passed, broken = 0, set()
    with concurrent.futures.ThreadPoolExecutor(max(1, options.j)) as pool:
        futures = [(job, pool.submit(run_case, *job, options.keep)) for job in jobs]
        for (test, case, fault), future in futures:
            status, text, directory = future.result()
            label = f"qtest {test.name}/{case}" + (f" with fault {fault}" if fault else "")
            first = next((l for l in text.splitlines() if l.startswith("FAIL ")), "")
            if fault and (test.name, case) in broken:
                bad += 1
                print(f"FAIL {label}: shows nothing, as the case also fails without it")
            elif fault and status == 1 and first:
                print(f"PASS {label}: detected: {first[5:]}")
                passed += 1
            elif not fault and status == 0 and not first:
                print(f"PASS {label} ({len(re.findall('^PASS ', text, re.M))} checks)")
                passed += 1
            else:
                bad += 1
                if not fault:
                    broken.add((test.name, case))
                print(f"FAIL {label}: {describe(status)}{f', see {directory}' if directory else ''}")
                report(text)
            sys.stdout.flush()
    print(f"QEMU qtest: {passed} passed, {bad} failed")
    return bad != 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Failure as error:
        sys.exit(f"FAIL qtest: {error}")
