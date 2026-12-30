# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of the serial port that port_test.c drives."""

import socket
import threading


def drive(guest):
    wire = guest.connect("wire")
    received = sent = 0
    listener = None
    # A guest that is meant to fail does not say "end". run.sh judges it.
    last = "HOST: end" if not guest.variant else "HOST: end|FAIL: .*"
    while request := guest.wait_for(rf"{last}|HOST: (\w+)(?: (\d+))?"):
        if request[1] is None:
            break
        verb, count = request[1], int(request[2] or 0)
        if verb == "take":
            data = b""
            while len(data) < count:
                part = wire.recv(count - len(data))
                guest.require(part, "the port's socket closed")
                data += part
            guest.require(data == guest.pattern(1, received, count),
                          f"bytes from {received} on differ")
            received += count
            guest.answer()
        elif verb == "give":
            wire.sendall(guest.pattern(2, sent, count))
            sent += count
            guest.answer()
        elif verb == "listen":
            heard = []
            listener = threading.Thread(target=lambda: heard.append(quiet(wire)))
            listener.start()
            guest.answer()
        elif verb == "drain":
            if listener:
                listener.join()
            data = heard[0] if listener else quiet(wire)
            guest.require(data == guest.pattern(1, received, len(data)),
                          "bytes sent before the unbind differ")
            guest.answer(str(len(data)))
        else:
            raise RuntimeError(f"unknown request {verb}")
    guest.passed(f"{received} bytes received and {sent} sent, all as expected")
    if request[0] == "HOST: end":
        guest.answer()


def quiet(wire):
    """Everything until nothing more arrives for a second."""
    data = b""
    wire.settimeout(1)
    try:
        while part := wire.recv(65536):
            data += part
    except socket.timeout:
        pass
    return data
