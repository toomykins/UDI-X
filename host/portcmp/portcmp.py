#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Compare a ported driver with its original. README.md explains it.

    portcmp.py NAME                 all scenarios, constants, coverage
    portcmp.py NAME --mutants       show that it finds mistakes in the port
    portcmp.py NAME --only TEXT     the scenarios whose name has TEXT, with each difference in full
    portcmp.py NAME --fetch         download the originals that are missing
"""
import argparse
import collections
import concurrent.futures
import contextlib
import difflib
import hashlib
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.dont_write_bytecode = True


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


states = load("states", HERE / "states.py")
qtest = load("qtest_run", ROOT / "host/qtest/run.py")
fail, Failure = qtest.fail, qtest.Failure
OUT = ROOT / "build/portcmp"
BASE = Path(os.environ.get("PORTCMP_ORIGINALS", ROOT.parent / "portcmp-originals"))
SKIPPED = 77


# ---- the originals ------------------------------------------------------------

class Originals:
    """Files of another project at one revision, kept outside this tree."""

    def __init__(self, port):
        self.port, self.root = port, BASE / port.ORIGINAL["directory"]

    def check(self):
        """False if there are none. A file that differs from the noted one is an error."""
        if not self.root.is_dir():
            return False
        for name, digest in self.port.ORIGINAL["files"].items():
            path = self.root / name
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                fail(f"{path} is missing or not the file that the port was made from")
        return True

    def fetch(self):
        for name, digest in self.port.ORIGINAL["files"].items():
            path = self.root / name
            if path.is_file():
                continue
            with urllib.request.urlopen(self.port.ORIGINAL["address"] + name, timeout=60) as reply:
                data = reply.read()
            if hashlib.sha256(data).hexdigest() != digest:
                fail(f"{name} has another content than noted")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)


# ---- building ---------------------------------------------------------------------

def props_name(port):
    """The driver may have more than one build, each with its own list of sources."""
    return getattr(port, "BUILD", "udiprops.txt")


def compares_states(port):
    return getattr(port, "COMPARE", "events") == "states"


FLAGS = ["-g", "-O0", "-fno-common", "-fno-omit-frame-pointer", "-fno-optimize-sibling-calls"]
SHARED = ["device.c", "usb.c"]


def write_if_changed(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists() or path.read_text() != text:
        path.write_text(text)


def openbsd_lists(originals, out):
    """The headers that OpenBSD's build makes from its lists of USB and MII devices."""
    def rows(name):
        for line in (originals.root / name).read_text().splitlines():
            words = line.split(None, 4)
            if words and not line.startswith(("#", "$", "/", " ")):
                yield words
    usb, mii = [], []
    if (originals.root / "sys/dev/usb/usbdevs").is_file():
        for w in rows("sys/dev/usb/usbdevs"):
            if w[0] == "vendor":
                usb.append(f"#define USB_VENDOR_{w[1]} {w[2]}")
            elif w[0] == "product":
                usb.append(f"#define USB_PRODUCT_{w[1]}_{w[2]} {w[3]}")
        write_if_changed(out / "dev/usb/usbdevs.h", "\n".join(usb) + "\n")
    if (originals.root / "sys/dev/mii/miidevs").is_file():
        for w in rows("sys/dev/mii/miidevs"):
            if w[0] == "oui":
                mii.append(f"#define MII_OUI_{w[1]} {w[2]}")
            elif w[0] == "model":
                text = " ".join(w[4:])
                mii.append(f"#define MII_MODEL_{w[1]}_{w[2]} {w[3]}\n#define MII_STR_{w[1]}_{w[2]} \"{text}\"")
        write_if_changed(out / "dev/mii/miidevs.h", "\n".join(mii) + "\n")


def compile_counted(target, source, flags):
    """As compile_object, but gcc names its notes after the output, so that has its real name at once."""
    target.parent.mkdir(parents=True, exist_ok=True)
    depends = target.with_suffix(".d")
    command = [qtest.CC, *flags, "-MD", "-MF", depends, "-c", source, "-o", target]
    text = " ".join(map(str, command))
    inputs = depends.read_text().replace("\\\n", " ").split(":", 1)[1].split() if depends.exists() else [source]
    if qtest.stale(target, text, inputs):
        qtest.run_tool(command)
        target.with_name(target.name + ".cmd").write_text(text)
    return target


def build_original(port, originals):
    """The original with openbsd/ in place of its kernel, its lines counted by gcov."""
    out = OUT / port.NAME / "original"
    sys_dir = originals.root / "sys"
    openbsd_lists(originals, out / "include")
    # A header that is no original is the kernel shim.
    for path in sys_dir.rglob("*.[ch]"):
        for name in re.findall(r'^#\s*include\s+[<"]([^>"]+)[>"]', path.read_text(errors="replace"), re.M):
            if not (sys_dir / name).is_file() and name not in ("dev/usb/usbdevs.h", "dev/mii/miidevs.h"):
                write_if_changed(out / "include" / name, '#include "shim_kernel.h"\n')
    own = [*FLAGS, "-Wall", "-Wextra", "-Werror", f"-I{HERE}"]
    kernel = [*qtest.freestanding(), f"-I{HERE / 'openbsd'}", f"-I{sys_dir}", f"-I{out / 'include'}"]
    objects = [qtest.compile_object(out / f"{Path(s).stem}.o", HERE / s, [*own, "-std=gnu11"]) for s in SHARED]
    objects.append(qtest.compile_object(out / "decode.o", port.DIRECTORY / port.DECODE, [*own, "-std=gnu11"]))
    for source in (*(HERE / "openbsd" / f"{s}.c" for s in ("kernel", "net", port.CLASS)), port.DIRECTORY / "original.c"):
        objects.append(qtest.compile_object(out / f"shim_{source.stem}.o", source,
                                            [*own, "-Wno-missing-field-initializers", "-Wno-sign-compare",
                                             "-Wno-unused-parameter", *kernel]))
    for name in port.ORIGINAL["compile"]:
        objects.append(compile_counted(out / f"{Path(name).stem}.o", originals.root / name,
                                       [*FLAGS, "-Wall", "-Wno-unused", "-Wno-pointer-sign",
                                        "-Werror=implicit-function-declaration", "--coverage", *kernel]))
    binary = out / "original"
    if qtest.stale(binary, "", objects):
        qtest.replace(binary, [qtest.CC, "--coverage", *objects, "-o"])
        binary.with_name(binary.name + ".cmd").write_text("")
    return binary


def build_ported(port, name="ported", package=None):
    """The UDI driver in the qtest host. package: a changed copy of it, whose lines are not counted."""
    counted, build = ([], qtest.compile_object) if package else (["--coverage"], compile_counted)
    package = package or ROOT / "drivers" / port.NAME
    out, common = OUT / port.NAME / name, OUT / "common"
    metas = qtest.meta_table()
    strict = [*qtest.COMMON, "-fno-optimize-sibling-calls"]
    driver = qtest.Props(package / props_name(port))
    clients = [qtest.Props(HERE / "udi" / f"{port.BUS}dev.txt")]
    clients += [qtest.Props(ROOT / "host" / c) for c in {"nic": ["qtest/mapper/netctl.txt"],
                                                             "wlan": ["portcmp/udi/wlanctl.txt"]}[port.CLASS]]
    wanted = ["udi_bridge"]
    for props in (driver, *clients):
        wanted += [m for m in props.requires if m in metas and m not in wanted]
    env = [*strict, "-std=gnu99", *qtest.ENV, f"-I{qtest.MINI / 'mapper'}", f"-I{HERE}", *qtest.METAS]
    objects, table = [], []
    for props in clients:
        label = f"{props.shortname}_init_info"
        objects += [qtest.compile_object(common / label / f"{s.stem}.o", s,
                                         [*env, *qtest.STRICT, *props.options,
                                          *props.includes, f"-Dudi_init_info={label}"]) for s in props.sources]
        table.append((props.path, label))
    # The driver keeps its symbols to itself, but for its description and pc_where.
    part = build(out / "driver.o", port.DIRECTORY / "ported.c",
                 [*counted, "-std=c90", "-pedantic", *strict, *qtest.STRICT, *qtest.freestanding(), qtest.UDI,
                  *qtest.METAS, *driver.options, *driver.includes, "-Dudi_init_info=driver_init_info"])
    module = out / "driver.module.o"
    if qtest.stale(module, "", [part]):
        qtest.replace(module, ["ld", "-r", part, "-o"])
        qtest.run_tool(["objcopy", "-G", "driver_init_info", "-G", "pc_where", module])
        module.with_name(module.name + ".cmd").write_text("")
    objects.append(module)
    table.append((driver.path, "driver_init_info"))
    objects += [o for o in qtest.common_objects(common, metas, wanted) if o.name != "qemu.o"]
    entries = [(qtest.MINI / "osdep/udiprops.txt", "udi_meta_info")]
    entries += [(metas[m].path, f"{m}_meta_info") for m in wanted]
    entries += [(qtest.REF / "mapper/common/platform/udiprops.txt", "plat_map_init_info"),
                (qtest.REF / "mapper/common/bridge/udiprops.txt", "brdg_map_init_info"), *table]
    modules = out / "modules.c"
    write_if_changed(modules, qtest.run_tool([sys.executable, "-I", ROOT / "tools/gen_sprops.py", "--target", "mk",
                                              "-o", "/dev/stdout", *(f"{p}:{s}" for p, s in entries)])
                     + f'extern const char pc_driver[];\nconst char pc_driver[] = "{driver.shortname}";\n')
    objects.append(qtest.compile_object(out / "modules.o", modules, [*strict, "-Wall", *qtest.ENV]))
    own = [*strict, *qtest.STRICT, "-std=gnu11", "-Wno-missing-field-initializers", "-DUDI_VERSION=0x101", f"-I{HERE}",
           f"-I{qtest.HOST / 'include'}", f"-I{qtest.HOST / 'mapper'}", f"-I{qtest.MINI / 'mapper'}", qtest.UDI,
           *qtest.METAS]
    for source in (*(HERE / s for s in SHARED), HERE / "udi/host.c", HERE / f"udi/{port.CLASS}.c",
                   port.DIRECTORY / port.DECODE):
        objects.append(qtest.compile_object(common / "own" / f"{source.parent.name}_{source.stem}.o", source, own))
    binary = out / "ported"
    if qtest.stale(binary, "", objects):
        qtest.replace(binary, [qtest.CC, *qtest.SANITIZE, *counted, "-Wl,--wrap=udi_usbdi_xfer_req", *objects, "-o"])
        binary.with_name(binary.name + ".cmd").write_text("")
    return binary


# ---- logs ------------------------------------------------------------------------------

class Event:
    """A line of a log. need: how long the original chose to wait before it, in us. cut: what was
    before it is left out."""
    __slots__ = ("time", "end", "text", "value", "trace", "need", "polls", "first", "cut")

    def __init__(self, time, text, trace):
        self.time = self.end = time
        self.text, _, self.value = text.partition(" = ")
        self.first, self.trace, self.need, self.polls = self.value, trace, 0, 1
        self.cut = False


def read_log(path):
    """The sections of a log: [operation, bus events, what the user was told, compared]."""
    sections, compared, need, quiet = [], True, 0, False
    for line in path.read_text().splitlines():
        time, text, trace = line.split("\t")
        if text.startswith("= "):
            compared = {"= note uncompared": False, "= note compared": True}.get(text, compared)
            words = text.split()
            if not sections or not (words[1] == "run" or words[1] == "set" and quiet) or compared != sections[-1][3]:
                sections.append([text[2:], [], [], compared])	# time only goes on in the one before
                need = 0
            quiet = words[1] == "set"
        elif not sections or text.startswith(("#", "w ", "r ")):
            pass			# the driver's own words, and the window of the next access
        elif text.startswith("D "):
            need += int(text[2:])
        else:
            event = Event(int(time), text, trace)
            events = sections[-1][2 if text.startswith("UP ") else 1]
            last = events[-1] if events else None
            if text.startswith("R ") and last and last.text == event.text and "!" not in text:
                last.end, last.value = event.time, event.value	# a poll is one event
                last.polls, need = last.polls + 1, 0
            else:
                event.need, need = need, 0
                events.append(event)
    return sections


# ---- comparing -----------------------------------------------------------------------------

class Rules:
    """The port's list of intended differences. Each has a reason, and one that never applies is an error."""

    def __init__(self, port):
        self.rules = []
        for rule in port.INTENDED:
            unknown = set(rule) - {"name", "why", "where", "original", "ported", "to", "must"}
            if unknown or not {"name", "why"} <= set(rule) or not ("original" in rule or "ported" in rule):
                fail(f"cannot read the intended difference {rule}")
            self.rules.append((rule, re.compile(rule.get("where", "")),
                               *(re.compile(rule[s], re.M) if s in rule else None for s in ("original", "ported"))))

    def apply(self, where, original, ported, used):
        """Put a token in place of what a rule describes. With both sides described, both must be
        there. With one, it is left out. "to" is what to compare instead, a line for each event.
        Returns the names of the rules that applied."""
        names = set()
        for rule, place, *patterns in self.rules:
            if not place.search(where):
                continue
            for events, pattern in zip((original, ported), patterns):
                if pattern is None:
                    continue
                text = "".join(f"{e.text}\n" for e in events)
                starts = {}
                offset = 0
                for index, event in enumerate(events):
                    starts[offset] = index
                    offset += len(event.text) + 1
                starts[offset] = len(events)
                for match in reversed(list(pattern.finditer(text))):
                    if match.start() == match.end():
                        continue
                    if match.start() not in starts or match.end() not in starts:
                        fail(f"intended difference {rule['name']}: the pattern has to match whole lines")
                    first, last = starts[match.start()], starts[match.end()]
                    names.add(rule["name"])
                    tokens, replaced = [], events[first:last]
                    if patterns[0] and patterns[1] or "to" in rule:
                        to = rule.get("to", f"<{rule['name']}>")
                        for line in (to(match) if callable(to) else match.expand(to)).splitlines():
                            token = next((e for e in reversed(replaced) if e.text == line), None)
                            if token:
                                replaced.remove(token)	# it only moves
                            else:
                                token = Event(events[first].time, line, events[first].trace)
                                token.end, token.need = events[last - 1].end, events[first].need
                            tokens.append(token)
                    if "to" not in rule and last < len(events):
                        events[last].need, events[last].cut = 0, True	# it waited for what is gone
                    events[first:last] = tokens
        used |= names
        return names

    def required(self, where):
        """The rules that have to apply here: without the difference something is wrong."""
        return {rule["name"] for rule, place, *_ in self.rules if rule.get("must") and place.search(where)}


def aligned(original, ported):
    """Pairs of runs that differ, and pairs of events that are the same."""
    matcher = difflib.SequenceMatcher(None, [e.text for e in original], [e.text for e in ported], autojunk=False)
    return matcher.get_opcodes()


class Difference:
    def __init__(self, where, kind, text, original=(), ported=()):
        self.where, self.kind, self.text = where, kind, text
        self.original, self.ported = list(original), list(ported)

    @property
    def key(self):
        """Differences of one cause look the same in many scenarios."""
        return self.kind, self.text, tuple(e.text for e in self.original), tuple(e.text for e in self.ported)


def compare_events(where, original, ported):
    """The order of the events, the waits between them and the outcome of polls."""
    differences, before, before_a = [], None, None
    need = more = 0
    for kind, i, i2, j, j2 in aligned(original, ported):
        if kind != "equal":
            differences.append(Difference(where, "order", "", original[i:i2], ported[j:j2]))
            need += sum(e.need for e in original[i:i2])
            continue
        for a, b in zip(original[i:i2], ported[j:j2]):
            need += a.need
            if need and before is not None and b.time - before + more + 1 < need:
                differences.append(Difference(
                    where, "wait", f"the original waits {need / 1000:g} ms before this, the port less", [a], [b]))
            elif not (before is None or a.cut or b.cut or b.text.startswith("UP ")
                      or b.time - before <= 2 * (a.time - before_a) + 20000):
                differences.append(Difference(
                    where, "wait", f"{(a.time - before_a) / 1000:g} ms pass before this in the original, in the port "
                                   f"{(b.time - before) / 1000:g} ms", [a], [b]))
            need, more, before, before_a = 0, 0, b.end, a.end
            if a.polls > 1 or b.polls > 1:
                gave_up = a.polls > 1 and a.first == a.value
                if gave_up:		# the last wait of the original may be in the port's poll
                    more = max(0, (b.end - b.time) - (a.end - a.time))
                if gave_up and b.end - b.time + 1 < a.end - a.time:
                    differences.append(Difference(
                        where, "wait", f"the original polls for {(a.end - a.time) / 1000:g} ms, the port less", [a], [b]))
                elif a.value != b.value:
                    differences.append(Difference(where, "poll", "the poll ends with another value", [a], [b]))
    return differences


def compare_logs(name, original, ported, rules, used, port=None):
    """port: only for one that compares states and not the order of events."""
    a, b = read_log(original), read_log(ported)
    if [s[0] for s in a] != [s[0] for s in b]:
        fail(f"{name}: the logs have other operations")
    if port:
        return states.compare(name, a, b, rules, used, port)
    differences, compared = [], 0
    for (operation, bus_a, user_a, wanted), (_, bus_b, user_b, _) in zip(a, b):
        if not wanted:
            continue
        where = f"{name}: {operation[:60]}"
        applied = set()
        for x, y in ((bus_a, bus_b), (user_a, user_b)):
            applied |= rules.apply(where, x, y, used)
            compared += len(x)
            differences += compare_events(where, x, y)
        differences += [Difference(where, "rule", f"the intended difference {n!r} is not there")
                        for n in sorted(rules.required(where) - applied)]
    return differences, compared


def refusals(port, side, binary, scenarios, jobs):
    """Devices that only the original drives. The port has to say so, and to leave them alone."""
    wanted = {name: (text, answer) for name, text, answer in scenarios}
    errors = run_all(port, f"{side}-refused", binary, {n: text for n, (text, _) in wanted.items()}, jobs)
    differences = [Difference(n, "crash", e) for n, e in errors.items()]
    for name in wanted.keys() - errors.keys():
        sections = read_log(OUT / port.NAME / "runs" / f"{side}-refused" / name.replace(" ", "_") / "log")
        said = [e.text for s in sections for e in s[2]]
        written = [e for s in sections for e in s[1] if e.text.startswith("W ")]
        if wanted[name][1] not in said:
            differences.append(Difference(name, "refusal", f"the port does not say {wanted[name][1]!r}"))
        elif written:
            differences.append(Difference(name, "refusal", "the port writes to a device that it refuses", [], written))
    return differences


# ---- source lines --------------------------------------------------------------------------------

class Lines:
    """From a trace to the lines of the driver, for one of the two programs."""

    def __init__(self, binary, directories, skip="", tables=None):
        """directories: the driver's own first. skip: its functions that every access goes through."""
        self.binary, self.directories, self.tables, self.known = binary, directories, tables, {}
        self.skip = re.compile(skip or "$^")

    def look_up(self, addresses):
        missing = [a for a in addresses if a not in self.known]
        if missing:
            out = qtest.run_tool(["addr2line", "-f", "-e", self.binary, *missing]).splitlines()
            for address, function, line in zip(missing, out[::2], out[1::2]):
                self.known[address] = function, line.split(" (")[0]

    def of(self, event):
        data, *addresses = event.trace.split()
        self.look_up(addresses)
        found = self.tables.look_up(int(data, 16)) if data != "0" and self.tables else []
        for directory in self.directories:
            for address in addresses if not found else ():
                function, line = self.known[address]
                path, _, number = line.rpartition(":")
                if Path(directory) in Path(os.path.normpath(path)).parents and not self.skip.fullmatch(function):
                    found.append(f"{Path(path).name}:{number} {function}")
        return " < ".join(found[:3])


class Tables:
    """Which source line holds an entry of a table. The compiler's own expansion of the macros says it."""

    def __init__(self, port, binary, package):
        self.symbols = []
        for line in qtest.run_tool(["nm", "-S", binary]).splitlines():
            words = line.split()
            if len(words) == 4 and words[2] in "rRdD":
                self.symbols.append((int(words[0], 16), int(words[1], 16), words[3]))
        driver = qtest.Props(package / props_name(port))
        text = qtest.run_tool([qtest.CC, "-E", *qtest.freestanding(), qtest.UDI, *qtest.METAS, *driver.options,
                               *driver.includes, port.DIRECTORY / "ported.c"])
        self.entries, name, depth, line, file = {}, None, 0, 0, ""
        for row in text.splitlines():
            marker = re.match(r'# (\d+) "([^"]*)"', row)
            if marker:
                line, file = int(marker.group(1)), Path(marker.group(2)).name
                continue
            start = re.search(r"\b(\w+)\[\w*\]\s*=\s*\{", row)
            if name is None and start:
                name, depth, row = start.group(1), 1, row[start.end():]
                self.entries[name] = []
            for c in row if name else "":
                if c == "{":
                    if depth == 1:
                        self.entries[name].append(f"{file}:{line} {name}[{len(self.entries[name])}]")
                    depth += 1
                elif c == "}":
                    depth -= 1
                    if not depth:
                        name = None
                        break
            line += 1

    def look_up(self, address):
        for start, size, name in self.symbols:
            entries = self.entries.get(name)
            if entries and start <= address < start + size:
                return [entries[min((address - start) * len(entries) // size, len(entries) - 1)]]
        return []


# ---- running ----------------------------------------------------------------------------------------

def run_one(binary, script, directory, host):
    """One process. Returns what went wrong, or None."""
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "script").write_text(script)
    command = [binary, "script", directory] if host else [binary, directory / "script", directory / "log"]
    environment = dict(os.environ, ASAN_OPTIONS="exitcode=99:detect_leaks=1", UBSAN_OPTIONS="exitcode=99")
    if "note uncompared" in script:		# what runs here does not count as compared
        environment["GCOV_PREFIX"] = str(directory / "gcov")
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              env=environment, timeout=120)
    except subprocess.TimeoutExpired:
        return "no end after 120 s"
    text = done.stdout.decode(errors="replace")
    (directory / "output").write_text(text)
    if done.returncode or "FAIL " in text:
        lines = text.splitlines()
        first = next((l for l in lines if "FAIL " in l or "ERROR: " in l or "runtime error" in l), lines[-1] if lines else "")
        return f"exit status {done.returncode}: {first}"
    return None


def run_all(port, side, binary, scripts, jobs):
    """Every scenario on one side. Returns the errors by scenario."""
    base = OUT / port.NAME / "runs" / side
    shutil.rmtree(base, ignore_errors=True)
    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        futures = {name: pool.submit(run_one, binary, text, base / name.replace(" ", "_"), side != "original")
                   for name, text in scripts.items()}
        return {name: f.result() for name, f in futures.items() if f.result()}


def compare_all(port, side, scripts, rules, errors):
    differences, used, compared = [], set(), 0
    runs = OUT / port.NAME / "runs"
    for name in scripts:
        if name in errors:
            differences.append(Difference(name, "crash", errors[name]))
            continue
        logs = [runs / s / name.replace(" ", "_") / "log" for s in ("original", side)]
        found, count = compare_logs(name, *logs, rules, used, port if compares_states(port) else None)
        differences += found
        compared += count
    return differences, used, compared


def show(difference, lines, count=1):
    print(f"{difference.where}{f' (and {count - 1} more places)' if count > 1 else ''}")
    if difference.text:
        print(f"    {difference.text}")
    for side, events, where in (("original", difference.original, lines[0]), ("port", difference.ported, lines[1])):
        if not events and difference.kind not in ("crash", "table", "state"):
            print(f"    {side}: nothing")
        for event in events[:12]:
            value = f" = {event.value}" if event.value else ""
            print(f"    {side}: {event.time / 1000:.3f} ms {event.text[:90]}{value}"
                  f"{f' ({event.polls} times)' if event.polls > 1 else ''}   {where.of(event)}")
        if len(events) > 12:
            print(f"    {side}: and {len(events) - 12} more")


# ---- coverage, constants, device IDs ----------------------------------------------------------------------

def coverage(counts, sources):
    """The lines of the sources that no compared scenario ran, by function."""
    report = json.loads(qtest.run_tool(["gcov", "--json-format", "--stdout", counts]))
    functions = collections.defaultdict(lambda: [0, []])
    for file in report["files"]:
        source = next((s for s in sources if s.name == Path(file["file"]).name), None)
        if not source:
            continue
        text = source.read_text().splitlines()
        for line in file["lines"]:
            entry = functions[line.get("function_name", "?")]
            entry[0] += 1
            if not line["count"]:
                entry[1].append((line["line_number"], text[line["line_number"] - 1].strip()))
    return functions


def print_port_coverage(functions):
    """What the scenarios never made the port do, which may be anything."""
    for function, (count, not_run) in functions.items():
        if len(not_run) == count:
            print(f"    not run in the port: {function}, all {count} lines")
        else:
            for number, text in not_run:
                print(f"    not run in the port: {function}:{number}: {text}")
    lines, missed = sum(c for c, _ in functions.values()), sum(len(n) for _, n in functions.values())
    print(f"coverage of the port: {lines - missed} of {lines} lines ran in {len(functions)} functions")


def print_coverage(port, functions):
    lines = missed = 0
    excluded = []
    for function, (count, not_run) in functions.items():
        if function in port.NOT_PORTED:
            excluded.append(function)
            continue
        lines += count
        missed += len(not_run)
        for number, text in not_run:
            print(f"    not run: {function}:{number}: {text}")
    print(f"coverage of the original: {lines - missed} of {lines} lines ran in {len(functions) - len(excluded)} functions. "
          f"What did not run was not compared. {len(excluded)} functions are not ported:")
    for reason in dict.fromkeys(port.NOT_PORTED[f] for f in excluded):
        print(f"    {reason}: {', '.join(f for f in excluded if port.NOT_PORTED[f] == reason)}")
    wrong = [f for f in port.NOT_PORTED if f not in functions or len(functions[f][1]) < functions[f][0]]
    if wrong:
        fail(f"NOT_PORTED names functions that do not exist or did run: {wrong}")


def defines(path):
    text = re.sub(r"/\*.*?\*/", " ", path.read_text(), flags=re.S).replace("\\\n", " ")
    found = {}
    for name, body in re.findall(r"^[ \t]*#[ \t]*define[ \t]+(\w+(?:\([^)]*\))?)[ \t]*(.*)$", text, re.M):
        found[name] = " ".join(body.split())
    return found


def compare_constants(port, originals, package):
    """Every #define that both headers have must be the same, and none may be missing."""
    bad = total = 0
    for theirs, ours in port.CONSTANTS:
        original, ported = defines(originals.root / theirs), defines(package / ours)
        for name, body in original.items():
            if name in port.CONSTANTS_LEFT_OUT:
                continue
            total += 1
            if ported.get(name) != body:
                bad += 1
                print(f"constant {name}: original {body!r}, port {ported.get(name, 'nothing')!r}")
    print(f"constants: {total} compared, {bad} differ")
    return bad


def compare_ids(port, originals, package):
    import bus_usb
    if not port.DEVICE_TABLE:
        print("device IDs: not compared, the port is for one adapter")
        return 0
    theirs = bus_usb.original_ids(originals, port.DEVICE_TABLE)
    ours = bus_usb.ported_ids(package / props_name(port))
    missing = {i: n for i, n in theirs.items() if i not in ours}
    bad = [f"device {i} ({n}) is missing in the port" for i, n in missing.items() if n not in port.IDS_LEFT_OUT]
    bad += [f"device {i} is not in the original" for i in ours - set(theirs)]
    bad += [f"IDS_LEFT_OUT names {n}, which is not left out" for n in port.IDS_LEFT_OUT if n not in missing.values()]
    print("\n".join([*bad, f"device IDs: {len(theirs)} in the original, {len(ours)} in the port, {len(bad)} wrong"]))
    return len(bad)


# ---- mutants ------------------------------------------------------------------------------------------------

def mutants(port, originals, scripts, refused, rules, known, jobs):
    """Put each listed mistake into a copy of the driver and see whether the comparison finds it."""
    found = 0
    # First a copy without a mistake. If that differs, what is found below means nothing.
    for name, file, old, new in [("", "", "", ""), *port.MUTANTS]:
        copy = OUT / port.NAME / "mutant"
        shutil.rmtree(copy, ignore_errors=True)
        for part in (port.NAME, *port.SHARED_CODE):
            # New times: what the mutant before had changed has to be compiled again.
            shutil.copytree(ROOT / "drivers" / part, copy / part, copy_function=shutil.copyfile)
        if name:
            path = copy / file
            text = path.read_text()
            if text.count(old) != 1:
                fail(f"mutant {name}: the text to change is there {text.count(old)} times")
            path.write_text(text.replace(old, new))
        binary = build_ported(port, "mutated", copy / port.NAME)
        errors = run_all(port, "mutated", binary, scripts, jobs)
        differences, _, _ = compare_all(port, "mutated", scripts, rules, errors)
        differences += refusals(port, "mutated", binary, refused, jobs)
        extra = [d for d in differences if d.key not in known]
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            if compare_constants(port, originals, copy / port.NAME) + compare_ids(port, originals, copy / port.NAME):
                extra.append(Difference("the tables", "table",
                                        next(l for l in text.getvalue().splitlines() if not re.match("constants:|device IDs:", l))))
        if not name:
            if extra:
                fail(f"an unchanged copy differs: {extra[0].where} {extra[0].text}")
        elif extra:
            found += 1
            print(f"FOUND  {name}: {len(extra)} differences, the first:")
            lines = driver_lines(port, binary, copy / port.NAME)
            show(extra[0], lines)
        else:
            print(f"MISSED {name}")
    print(f"mutants: {found} of {len(port.MUTANTS)} found")
    return len(port.MUTANTS) - found


def driver_lines(port, binary, package):
    originals = Originals(port)
    return (Lines(OUT / port.NAME / "original/original", [originals.root], port.ACCESSORS),
            Lines(binary, [package, *(package.parent / s for s in port.SHARED_CODE)], "", Tables(port, binary, package)))


# ---- the command ------------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("name", metavar="NAME")
    parser.add_argument("--mutants", action="store_true")
    parser.add_argument("--fetch", action="store_true")
    parser.add_argument("--listed", action="store_true", help="print the listed differences, with their reasons")
    parser.add_argument("--only", default="", metavar="TEXT")
    parser.add_argument("-j", type=int, default=4, metavar="N", help="runs at a time (default 4)")
    options = parser.parse_args()
    sys.path.insert(0, str(HERE))
    port = load("port", ROOT / "tests/portcmp" / options.name / "port.py")
    if options.listed:
        states.print_listed(port)
        return 0
    originals = Originals(port)
    if options.fetch:
        originals.fetch()
    if not originals.check():
        print(f"SKIP portcmp {port.NAME}: no originals in {originals.root} (--fetch gets them)")
        return SKIPPED
    scenarios = load("scenarios", HERE / f"{port.CLASS}.py")
    scripts = {n: s.text() for n, s in scenarios.scenarios(port) if options.only in n}
    refused = [r for r in scenarios.refusals(port) if options.only in r[0]]
    rules = states.Rules(port, fail) if compares_states(port) else Rules(port)
    package = ROOT / "drivers" / port.NAME
    original, ported = build_original(port, originals), build_ported(port)
    for old in (OUT / port.NAME).glob("[op]*/*.gcda"):
        old.unlink()
    errors = run_all(port, "original", original, scripts, options.j)
    if errors:
        fail("the original: " + "\n".join(f"{n}: {e}" for n, e in errors.items()))
    errors = run_all(port, "ported", ported, scripts, options.j)
    differences, used, compared = compare_all(port, "ported", scripts, rules, errors)
    differences += refusals(port, "ported", ported, refused, options.j)
    if options.mutants:
        return mutants(port, originals, scripts, refused, rules, {d.key for d in differences}, options.j) != 0
    groups = collections.OrderedDict()
    for difference in differences:
        groups.setdefault(difference.key, []).append(difference)
    lines = driver_lines(port, ported, package)
    for group in groups.values():
        show(group[0], lines, len(group))
    bad = len(groups)
    if not options.only:
        for rule in port.INTENDED:
            if rule["name"] not in used:
                bad += 1
                print(f"the intended difference {rule['name']!r} applies nowhere any more")
        out = OUT / port.NAME
        first = originals.root / port.ORIGINAL["compile"][0]
        print_port_coverage(coverage(out / "ported/driver.gcda", [p for d in (port.NAME, *port.SHARED_CODE)
                                                                  for p in (ROOT / "drivers" / d).glob("*.[ch]")]))
        print_coverage(port, coverage(out / f"original/{first.stem}.gcda", [first]))
        bad += compare_constants(port, originals, package) + compare_ids(port, originals, package)
    print(f"portcmp {port.NAME}: {len(scripts)} scenarios and {len(refused)} refused devices, {compared} events of the original compared, "
          f"{len(groups)} differences in {len(differences)} places, {len(port.INTENDED)} intended ones listed")
    return bad != 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Failure as error:
        sys.exit(f"FAIL portcmp: {error}")
