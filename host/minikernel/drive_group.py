#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Boot a drop-in group and act on it from the host (groups/README.md).

    drive_group.py run DRIVE.py RUN VARIANT QEMU ARGS...
    drive_group.py pattern SEED BYTES

DRIVE.py defines drive(guest). It runs while the guest does and raises to fail.
The exit status is QEMU's, or 99 if drive() failed.
"""

import importlib.util
import json
from pathlib import Path
import re
import socket
import subprocess
import sys
import threading
import time

FAILED = 99


def pattern(seed, start, count):
    """The same bytes as mk_pattern() in kernel/group.c."""
    base = seed * 0x9E3779B9

    def byte(i):
        i = (i + base) * 2654435761 & 0xFFFFFFFF
        i ^= i >> 15
        return (i * 2246822507 & 0xFFFFFFFF) >> 24

    return bytes(byte(i) for i in range(start, start + count))


class Guest:
    """The running machine: its console, its QMP monitor and its sockets."""

    pattern = staticmethod(pattern)

    def __init__(self, args, run, variant):
        self.run, self.variant = run, variant
        self.arch = args[0].rpartition("-")[2]  # x86_64, riscv64 or aarch64
        self.text = ""
        self.at = 0                 # where the next wait_for() starts
        self.events = []
        self.console, far = socket.socketpair()
        with far:
            fd = far.fileno()
            self.vm = subprocess.Popen(
                args + ["-S", "-qmp", "stdio", "-chardev", f"socket,id=console,fd={fd}",
                        "-serial", "chardev:console"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, pass_fds=(fd,))
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        with open(self.run / "boot.log", "wb", buffering=0) as log:
            try:
                while data := self.console.recv(65536):
                    log.write(data)
                    self.text += data.decode("ascii", "replace").replace("\r", "")
            except OSError:
                pass

    def start(self):
        if "QMP" not in json.loads(self.vm.stdout.readline() or "{}"):
            raise RuntimeError("no QMP greeting")
        self.command("qmp_capabilities")
        self.command("cont")

    # ---- the guest's console ----

    def wait_for(self, regex, timeout=30):
        """The match for the next complete console line that matches fully.

        The time counts from the guest's last output. On a busy host, booting
        alone can take longer. run-group.sh limits the whole run.
        """
        size, end = len(self.text), time.monotonic() + timeout
        while True:
            if len(self.text) != size:
                size, end = len(self.text), time.monotonic() + timeout
            exited = self.vm.poll() is not None
            if exited:
                self.reader.join(5)
            while (eol := self.text.find("\n", self.at)) >= 0:
                line, self.at = self.text[self.at:eol], eol + 1
                if match := re.fullmatch(regex, line):
                    return match
                if line.startswith(("FAIL:", "PANIC:")):
                    raise RuntimeError(f"guest: {line}")
            if exited or time.monotonic() >= end:
                raise RuntimeError(f"expected guest message {regex!r}")
            time.sleep(0.01)

    def request(self, regex, timeout=30):
        """Wait for mk_host(). Follow it with answer()."""
        return self.wait_for(f"HOST: {regex}", timeout)

    def answer(self, text=""):
        self.console.sendall(text.encode("ascii") + b"\n")

    # ---- QMP ----

    def _message(self):
        line = self.vm.stdout.readline()
        if not line:
            raise RuntimeError("QEMU exited")
        return json.loads(line)

    def command(self, name, **args):
        """A QMP command's return value. Write '_' for '-' in argument names."""
        args = {key.replace("_", "-"): value for key, value in args.items()}
        self.vm.stdin.write(json.dumps({"execute": name, "arguments": args}) + "\n")
        self.vm.stdin.flush()
        while True:
            reply = self._message()
            if "error" in reply:
                raise RuntimeError(f"{name}: {reply['error']}")
            if "return" in reply:
                return reply["return"]
            self.events.append(reply)

    def event(self, name):
        """The next QMP event of this name, also one that has already arrived."""
        while True:
            for i, event in enumerate(self.events):
                if event.get("event") == name:
                    return self.events.pop(i)
            self.events.append(self._message())

    def monitor(self, line):
        return self.command("human-monitor-command", command_line=line)

    def words(self, addr, count=1):
        """32-bit words at a physical address, device registers included."""
        out = []
        for i in range(count):
            reply = self.monitor(f"xp /1wx {addr + 4 * i:#x}")
            out.append(int(reply.split(":")[1], 16))
        return out

    def memory(self, addr, size):
        path = self.run / "memory.bin"
        self.command("pmemsave", val=addr, size=size, filename=str(path))
        return path.read_bytes()

    def screendump(self, device, head=0):
        """(width, height, RGB bytes) of a display, by its -device id."""
        path = self.run / "screen.ppm"
        self.command("screendump", filename=str(path), device=device, head=head)
        data = path.read_bytes()
        header = re.match(rb"P6\s+(\d+)\s+(\d+)\s+255\s", data)
        if not header:
            raise RuntimeError(f"{path} is not an 8-bit PPM")
        width, height = map(int, header.groups())
        pixels = data[header.end():]
        if len(pixels) != width * height * 3:
            raise RuntimeError(f"{path} is truncated")
        return width, height, pixels

    # ---- verdicts and sockets ----

    @staticmethod
    def passed(text):
        print(f"PASS: host: {text}", flush=True)

    @staticmethod
    def require(ok, text):
        if not ok:
            raise RuntimeError(text)

    def connect(self, name, timeout=10):
        """The Unix socket <name> of a -chardev socket,server=on,wait=off."""
        sock = socket.socket(socket.AF_UNIX)
        sock.settimeout(timeout)
        sock.connect(name)  # QEMU and this script run in $RUN
        return sock


def run(script, directory, variant, args):
    spec = importlib.util.spec_from_file_location("drive", script)
    module = importlib.util.module_from_spec(spec)
    guest = Guest(args, Path(directory), variant)
    try:
        spec.loader.exec_module(module)
        guest.start()
        module.drive(guest)
        status = guest.vm.wait(timeout=30)
    except Exception as exc:  # any failure in the script fails the run
        print(f"FAIL: host: {type(exc).__name__}: {exc}", flush=True)
        status = FAILED
    finally:
        if guest.vm.poll() is None:
            guest.vm.kill()
            guest.vm.wait()
    guest.reader.join(5)
    return status if status >= 0 else 128 - status


def main():
    sys.dont_write_bytecode = True
    if sys.argv[1] == "pattern":
        sys.stdout.buffer.write(pattern(int(sys.argv[2], 0), 0, int(sys.argv[3], 0)))
        return 0
    script, directory, variant, *args = sys.argv[2:]
    return run(script, directory, variant, args)


if __name__ == "__main__":
    sys.exit(main())
