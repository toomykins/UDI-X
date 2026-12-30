#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Drive a USB-only minikernel boot over QMP, synchronized by guest reports."""

import json
from pathlib import Path
import subprocess
import sys
import time


def command(vm, name, **args):
    vm.stdin.write(json.dumps({"execute": name, "arguments": args}) + "\n")
    vm.stdin.flush()
    for line in vm.stdout:
        reply = json.loads(line)
        if "error" in reply:
            raise RuntimeError(f"{name}: {reply['error']}")
        if "return" in reply:
            return
    raise RuntimeError(f"QEMU exited during {name}")


def wait_for(vm, log, marker):
    end = time.monotonic() + 30
    while time.monotonic() < end:
        exited = vm.poll() is not None
        if log.exists():
            lines = log.read_text(errors="replace").splitlines()
            if any(line.startswith("FAIL:") for line in lines):
                break
            if marker in lines:
                return
        if exited:
            break
        time.sleep(0.02)
    raise RuntimeError(f"expected guest message {marker!r}")


def send_input(vm, cycle, down):
    # Wait for the guest to see both presses before releasing either one.
    events = [
        {"type": "key", "data": {"down": down, "key": {"type": "qcode", "data": "ab"[cycle]}}},
        {"type": "btn", "data": {"down": down, "button": "left"}},
    ]
    if down:
        for axis, delta in (("x", 17), ("y", -9)):
            events.append({"type": "rel", "data": {"axis": axis, "value": -delta if cycle else delta}})
    command(vm, "input-send-event", events=events)


def exercise(vm, log, port):
    if "QMP" not in json.loads(vm.stdout.readline()):
        raise RuntimeError("no QMP greeting")
    command(vm, "qmp_capabilities")
    command(vm, "cont")
    for cycle in range(2):
        if cycle:
            command(vm, "device_add", driver="usb-storage", bus="hc.0", port=port + "1",
                    drive="stick4", id="disk1")
            command(vm, "device_add", driver="usb-kbd", bus="hc.0", port=port + "2", id="kbd1")
            command(vm, "device_add", driver="usb-mouse", bus="hc.0", port=port + "3", id="mouse1")
        for action in ("PRESS", "RELEASE"):
            wait_for(vm, log, f"USB {action} {cycle}")
            send_input(vm, cycle, action == "PRESS")
        wait_for(vm, log, f"USB REMOVE {cycle}")
        for device in ("kbd", "mouse", "disk"):
            command(vm, "device_del", id=f"{device}{cycle}")
        wait_for(vm, log, f"PASS: USB removed {cycle} keyboard, mouse and disk gone")


def main():
    mode, directory, success, *args = sys.argv[1:]
    run = Path(directory)
    log = run / "boot.log"
    controller = {"usb": "qemu-xhci", "usb-ehci": "ich9-usb-ehci1", "usb-uhci": "piix3-usb-uhci"}[mode]
    args += ["-S", "-qmp", "stdio", "-serial", f"file:{log}", "-device", f"{controller},id=hc"]
    # UHCI has only two root ports. Exercise hub discovery and downstream removal.
    port = ""
    if mode == "usb-uhci":
        args += ["-device", "usb-hub,bus=hc.0,port=1,id=hub"]
        port = "1."
    images = {}
    for tag in (3, 4):
        path = run / f"disk{tag}.img"
        images[path] = path.read_bytes()
        args += ["-drive", f"if=none,id=stick{tag},format=raw,readonly=on,file={path}"]
    args += ["-device", f"usb-storage,bus=hc.0,port={port}1,id=disk0,drive=stick3",
             "-device", f"usb-kbd,bus=hc.0,port={port}2,id=kbd0",
             "-device", f"usb-mouse,bus=hc.0,port={port}3,id=mouse0"]
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as vm:
        try:
            exercise(vm, log, port)
            rc = vm.wait(timeout=10)
        finally:
            if vm.poll() is None:
                vm.kill()
            if log.exists():
                print(log.read_text(errors="replace"), end="")
    if rc != int(success) or "MK USB RESULT: 7 passed, 0 failed" not in log.read_text().splitlines():
        raise RuntimeError(f"USB guest did not finish successfully (QEMU exit {rc})")
    for path, original in images.items():
        if path.read_bytes() != original:
            raise RuntimeError(f"{path} changed")
    print(f"RUN-QEMU {mode}: PASS (both read-only disks unchanged)")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        sys.exit(f"FAIL: {exc}")
