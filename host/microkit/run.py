#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Build and boot the tests of host/microkit in QEMU. README.md has the details.

    run.py [GROUP...]                       with the debug and the release kernel
    run.py --config release [GROUP...]      with one of them
    run.py --faults [GROUP...]              each fault must make the test fail
    run.py --seed NUMBER restart            the same random numbers again

The exit status is 0 if every run did what it should, 2 if something is missing.
"""

import argparse
import importlib.util
import json
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import threading
import time

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "host/minikernel"))
from drive_group import Guest  # noqa: E402

QEMU = "qemu-system-aarch64"
# What Microkit's manual says for the board. Its kernels are built for this machine.
MACHINES = {"qemu_virt_aarch64": [
    "-machine", "virt,virtualization=on", "-cpu", "cortex-a53", "-m", "2G"]}
LOAD_ADDRESS = 0x70000000


class Machine(Guest):
    """The running machine. A protection domain's log is in the machine's memory."""

    def __init__(self, args, run, config, fault, seed):
        super().__init__(args, run, fault or "")
        self.config, self.fault, self.seed = config, fault, seed
        self.logs = json.loads((run / "logs.json").read_text())
        self.seen = {}      # how much of each log wait_log() has used
        self.wire = None

    def start(self):
        """Start the machine with a listener on its UART: the kernel prints at once."""
        if "QMP" not in json.loads(self.vm.stdout.readline() or "{}"):
            raise RuntimeError("QEMU did not start")
        self.command("qmp_capabilities")
        self.wire = Wire(self)
        self.command("cont")
        return self.wire

    def log(self, name):
        """All that the protection domain has said so far."""
        place = self.logs[name]
        size = int.from_bytes(self.memory(place["address"], 4), "little")
        self.require(size <= place["size"] - 8, f"the log of {name} is damaged")
        data = self.memory(place["address"], 8 + size)
        self.require(data[4:8] == bytes(4), f"the log of {name} is full")
        return data[8:].decode("ascii", "replace")

    def wait_log(self, name, regex, timeout=30):
        """The match for the next line of that log which matches fully."""
        end = time.monotonic() + timeout
        while True:
            lines = self.log(name).split("\n")[:-1]
            for i in range(self.seen.get(name, 0), len(lines)):
                self.seen[name] = i + 1
                if match := re.fullmatch(regex, lines[i]):
                    return match
            self.check()
            if time.monotonic() >= end:
                raise RuntimeError(f"{name} did not say {regex!r} within {timeout} s")
            time.sleep(0.02)

    def check(self):
        """Fail if a protection domain has reported a failure or has stopped."""
        for name in self.logs:
            if match := re.search("^(FAIL|PANIC): .*", self.log(name), re.M):
                raise RuntimeError(f"{name}: {match[0]}")
        # Only the debug kernel says so. bytes(): the Wire's thread may add to the data.
        if match := re.search(rb"faulting PD: (\w+)", bytes(self.wire.data)):
            raise RuntimeError(f"seL4 stopped {match[1].decode()} after a fault")

    def acknowledged(self, irq):
        """How often the CPU took this interrupt, by QEMU's own account."""
        text = (self.run / "qemu.log").read_text()
        return len(re.findall(rf"acknowledged irq {irq}$", text, re.M))


class Wire:
    """The other end of the UART. A thread reads all the time, as QEMU's PL011 stops
    the whole machine when nobody does."""

    def __init__(self, guest, name="wire"):
        self.guest, self.data, self.taken = guest, bytearray(), 0
        self.socket = guest.connect(name)
        self.socket.settimeout(None)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            while part := self.socket.recv(65536):
                self.data.extend(part)      # only here, so it needs no lock
        except OSError:
            pass

    def send(self, data):
        self.socket.sendall(data)

    def take(self, count, timeout=30):
        """The next bytes."""
        end = time.monotonic() + timeout
        while len(self.data) < self.taken + count:
            self.guest.check()
            if time.monotonic() >= end:
                raise RuntimeError(f"{len(self.data) - self.taken} of {count} bytes on the wire")
            time.sleep(0.005)
        self.taken += count
        return bytes(self.data[self.taken - count:self.taken])

    def take_all(self, silence=0.5):
        """Everything until nothing came for so many seconds."""
        size = -1
        while len(self.data) != size:
            size = len(self.data)
            time.sleep(silence)
        return self.take(size - self.taken)


def load_test(group):
    spec = importlib.util.spec_from_file_location("test", HERE / "groups" / group / "test.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def boot(test, board, run, config, fault, seed):
    """The reason why the test failed, or None."""
    more = test.prepare(run, Guest.pattern, fault) if hasattr(test, "prepare") else []
    args = [QEMU, *MACHINES[board], "-display", "none", "-monitor", "none", "-no-reboot",
            "-net", "none", *test.QEMU_ARGS, *more,
            "-device", f"loader,file=image.bin,addr={LOAD_ADDRESS:#x},cpu-num=0",
            "-d", "trace:gic_acknowledge_irq", "-D", "qemu.log"]
    machine = None
    os.chdir(run)           # short names for the sockets, which connect() opens here
    # Whatever hangs, QEMU does not outlive this.
    guard = threading.Timer(test.TIMEOUT, lambda: machine and machine.vm.kill())
    guard.daemon = True
    guard.start()
    try:
        machine = Machine(args, run, config, fault, seed)
        test.run(machine)
        reason = None
    except Exception as problem:  # any failure in the test's script fails the run
        reason = f"{type(problem).__name__}: {problem}"
    finally:
        guard.cancel()
        if machine:
            if machine.vm.poll() is None:
                save_logs(machine)
            machine.vm.kill()
            machine.vm.wait()
        os.chdir(ROOT)
    return reason


def save_logs(machine):
    for name in machine.logs:
        try:
            text = machine.log(name)
        except Exception as problem:  # the report has the first failure
            text = f"{problem}\n"
        (machine.run / f"{name}.log").write_text(text)
    (machine.run / "wire.bin").write_bytes(machine.wire.data)


def one(group, config, fault, seed):
    name = f"{group}-{config}" + (f"-{fault}" if fault else "")
    run = ROOT / "build/microkit" / name
    shutil.rmtree(run, ignore_errors=True)
    run.mkdir(parents=True)
    test = load_test(group)
    done = subprocess.run(["sh", str(HERE / "build.sh"), group, config, str(run),
                           *([fault] if fault else [])], check=False,
                          env={**os.environ, "SEED": str(seed)})
    if done.returncode:
        sys.exit(done.returncode)
    board = re.search(r'^board = "(\w+)"', (HERE / "groups" / group / "board.toml").read_text(),
                      re.M)[1]
    print(f"---- {name}" + (f", seed {seed}" if hasattr(test, "SEEDED") else ""), flush=True)
    reason = boot(test, board, run, config, fault, seed)
    for path in sorted(run.glob("*.log")):
        if path.name not in ("boot.log", "qemu.log", "microkit.log"):
            lines = path.read_text().splitlines()
            if len(lines) > 60:
                lines[20:-20] = [f"... {len(lines) - 40} more lines in {path.relative_to(ROOT)}"]
            print("".join(f"  {line}\n" for line in lines), end="")
    if not fault:
        print(f"FAIL: {name}: {reason}" if reason else f"PASS: {name}", flush=True)
        return reason is None
    expected = test.FAULTS[fault]
    good = reason is not None and re.search(expected, reason) is not None
    if good:
        print(f"PASS: {name}: the test fails as it should: {reason}", flush=True)
    else:
        print(f"FAIL: {name}: expected {expected!r}, got: {reason or 'a pass'}", flush=True)
    return good


def main():
    groups = sorted(path.parent.name for path in HERE.glob("groups/*/test.py"))
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("groups", nargs="*", metavar="GROUP", help=f"one of: {', '.join(groups)}")
    parser.add_argument("--config", choices=("debug", "release"), action="append")
    parser.add_argument("--faults", action="store_true")
    parser.add_argument("--seed", type=int, help="1 to 4294967295, a new one for each run if not given")
    args = parser.parse_args()
    if args.seed is not None and not 0 < args.seed < 1 << 32:
        parser.error("the seed must be from 1 to 4294967295")
    if unknown := set(args.groups) - set(groups):
        parser.error(f"no such group: {', '.join(sorted(unknown))}")
    if not shutil.which(QEMU):
        print(f"run.py: {QEMU} is not installed", file=sys.stderr)
        return 2
    results = [one(group, config, fault, args.seed or random.randrange(1, 1 << 32))
               for group in args.groups or groups
               for config in args.config or ("debug", "release")
               for fault in (load_test(group).FAULTS if args.faults else [None])]
    print(f"{sum(results)} of {len(results)} runs did what they should")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
