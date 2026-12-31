#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""A software TPM for QEMU's "-tpmdev emulator", with a hand in between.

    tpm_backend.py DIRECTORY [--tpm12]

Runs swtpm with a new state in DIRECTORY/state and passes everything between
it and QEMU. DIRECTORY/tpm is the socket for QEMU's -chardev. On
DIRECTORY/control a test sends lines and gets a line back for each:

    arm hold        keep the response to the next command
    arm cancel      the same, but if QEMU cancels the command answer like a TPM
                    that has done so
    arm flip N      change a bit in byte N of the next response
    held            yes, or no
    release         let the kept response go
    stats           commands and cancellations so far
    last            the last command and its response, in hex
    tpm HEX         send a command past QEMU, and its response
    hangup          break the connection for commands

It ends with QEMU. DIRECTORY/wire.log has all commands and responses.
"""

import array
import os
from pathlib import Path
import selectors
import socket
import subprocess
import sys

HEADER = 10
CMD_CANCEL = 9
CMD_SET_DATAFD = 16


class Backend:
    def __init__(self, directory, tpm12):
        self.tpm12 = tpm12
        self.log = open(directory / "wire.log", "w", buffering=1)
        self.listeners = {}
        os.chdir(directory)  # a socket's path must be short
        for name in ("control", "tpm"):
            sock = socket.socket(socket.AF_UNIX)
            sock.bind(name)
            sock.listen(1)
            self.listeners[name] = sock
        Path("state").mkdir(mode=0o700)
        self.to_tpm, far = socket.socketpair()
        with far:
            self.swtpm = subprocess.Popen(
                ["swtpm", "socket", "--tpmstate", "dir=state", "--ctrl",
                 f"type=unixio,clientfd={far.fileno()}", "--terminate"]
                + ([] if tpm12 else ["--tpm2"]), pass_fds=(far.fileno(),))
        self.qemu = self.data_qemu = self.data_tpm = self.control = None
        self.lines = self.command = self.response = b""
        self.armed = self.held = self.running = None
        self.commands = self.cancels = 0
        self.last = (b"", b"")

    # ---- the control channel, where one message is one request or reply ----

    def from_qemu(self):
        fds = array.array("i")
        data, ancillary, _, _ = self.qemu.recvmsg(65536, socket.CMSG_SPACE(4))
        for level, kind, value in ancillary:
            if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
                fds.frombytes(value[:4])
        if not data:
            return False
        code = int.from_bytes(data[:4], "big")
        if code == CMD_SET_DATAFD and fds:
            self.data_qemu = socket.socket(fileno=fds[0])
            self.data_tpm, far = socket.socketpair()
            with far:
                self.to_tpm.sendmsg([data], [(socket.SOL_SOCKET, socket.SCM_RIGHTS,
                                              array.array("i", [far.fileno()]))])
            self.watch(self.data_qemu, self.from_guest)
            self.watch(self.data_tpm, self.from_tpm)
            return True
        self.to_tpm.sendall(data)
        if code == CMD_CANCEL:
            self.cancels += 1
            self.log.write("cancel\n")
            if self.armed == "cancel" and self.held:
                # TPM_RC_CANCELED. A TPM 1.2 gives up without a response, but
                # QEMU needs one. It drops that.
                self.held = bytes.fromhex("00c40000000a00000009" if self.tpm12 else
                                          "80010000000a00000909")
                self.release()
        return True

    def from_swtpm(self):
        data = self.to_tpm.recv(65536)
        if data:
            self.qemu.sendall(data)
        return bool(data)

    # ---- commands and responses ----

    @staticmethod
    def whole(message):
        return len(message) >= HEADER and len(message) >= int.from_bytes(message[2:6], "big")

    def from_guest(self):
        data = self.data_qemu.recv(65536)
        self.command += data
        if self.whole(self.command):
            self.log.write(f"> {self.command.hex()}\n")
            self.commands += 1
            self.running, self.command = self.command, b""
            self.data_tpm.sendall(self.running)
        return bool(data)

    def from_tpm(self):
        data = self.data_tpm.recv(65536)
        self.response += data
        if self.whole(self.response):
            response, self.response = self.response, b""
            if self.armed and self.armed.startswith("flip"):
                at = int(self.armed.split()[1])
                response = response[:at] + bytes([response[at] ^ 1]) + response[at + 1:]
                self.armed = None
            self.held = response
            if not self.armed:
                self.release()
        return bool(data)

    def release(self):
        self.log.write(f"< {self.held.hex()}\n")
        self.last = (self.running, self.held)
        self.data_qemu.sendall(self.held)
        self.armed = self.held = self.running = None

    def direct(self, command):
        """The TPM must be idle."""
        if self.running:
            return "busy"
        self.data_tpm.sendall(command)
        response = b""
        while not self.whole(response):
            response += self.data_tpm.recv(65536)
        return response.hex()

    # ---- the test ----

    def from_test(self):
        data = self.control.recv(65536)
        self.lines += data
        while b"\n" in self.lines:
            line, self.lines = self.lines.split(b"\n", 1)
            self.control.sendall(self.obey(line.decode()).encode() + b"\n")
        return bool(data)

    def obey(self, line):
        what, _, rest = line.partition(" ")
        if what == "arm":
            self.armed = rest
        elif what == "held":
            return "yes" if self.held else "no"
        elif what == "release":
            if not self.held:
                return "nothing held"
            self.release()
        elif what == "stats":
            return f"{self.commands} {self.cancels}"
        elif what == "last":
            return " ".join(message.hex() for message in self.last)
        elif what == "tpm":
            return self.direct(bytes.fromhex(rest))
        elif what == "hangup":
            self.data_qemu.shutdown(socket.SHUT_RDWR)
        else:
            return "what?"
        return "ok"

    # ---- the loop ----

    def watch(self, sock, handler):
        self.selector.register(sock, selectors.EVENT_READ, handler)

    def accept(self, name):
        sock, _ = self.listeners[name].accept()
        if name == "tpm":
            self.qemu = sock
            self.watch(sock, self.from_qemu)
        else:
            self.control = sock
            self.watch(sock, self.from_test)
        return True

    def run(self):
        self.selector = selectors.DefaultSelector()
        for name in self.listeners:
            self.watch(self.listeners[name], lambda name=name: self.accept(name))
        self.watch(self.to_tpm, self.from_swtpm)
        while True:
            for key, _ in self.selector.select():
                try:
                    open_ = key.data()
                except ConnectionError:
                    open_ = False
                if open_:
                    continue
                if key.fileobj in (self.qemu, self.to_tpm):
                    return
                self.selector.unregister(key.fileobj)


def main():
    backend = Backend(Path(sys.argv[1]), "--tpm12" in sys.argv[2:])
    try:
        backend.run()
    finally:
        backend.swtpm.terminate()
        backend.swtpm.wait()


if __name__ == "__main__":
    main()
