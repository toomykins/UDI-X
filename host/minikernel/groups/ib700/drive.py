# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Check the port writes and the expiries in QEMU's trace.

The guest asks "writes NAME" after each step. All writes to the two ports since
the last such request must then be the ones in WRITES. "fired MS" waits for the
expiry that must follow the last start by MS, "quiet" says whether there was
one that nobody has waited for.
"""

import re
import time

DONE = "MK GROUP RESULT: .*"
STOP, START = 0x441, 0x443

# The control table of the IB700: the value for the start port, the seconds.
LEVELS = {0xF: 0, 0xE: 2, 0xD: 4, 0xC: 6, 0xB: 8, 0xA: 10, 0x9: 12, 0x8: 14,
          0x7: 16, 0x6: 18, 0x5: 20, 0x4: 22, 0x3: 24, 0x2: 26, 0x1: 28, 0x0: 30}
S2, S4, S28, S30 = 0xE, 0xD, 0x1, 0x0

# The timeouts that the guest asks for in the step "table", in ms.
TABLE = [1, 1999, *(ms + d for ms in range(2000, 30000, 2000) for d in (0, 1)), 29999, 30000]


def level(ms):
    """The shortest timeout that is not shorter than ms. 0 s is for resets."""
    return min((s, value) for value, s in LEVELS.items() if s and s * 1000 >= ms)[1]


def on(value):
    return (START, value)


OFF = (STOP, 0)
WRITES = {
    "bind": [on(S28)],                   # the test's own, from before the bind
    "unknown": [OFF],                   # suspended, and not started at resume
    "first ping": [on(S30), OFF],
    "table": [w for ms in TABLE for w in (on(level(ms)), OFF)],
    "refusals": [on(S30), OFF],
    "expiry": [on(S2), OFF, on(S4)],
    "pings": [on(S4)] * (1 + 26 + 1),
    "no pings": [on(S4)],
    "new timeout": [on(S2), on(S30), on(S2)],
    "stopped": [on(S2), OFF],
    "reset now": [on(S30), on(0xF), OFF, on(S2)],
    "power": [on(S2), OFF, on(S2)],
    "queue": [OFF, OFF] + [on(level(2000 * (k + 1))) for k in range(8)] + [OFF],
    "unbind": [on(S2), OFF],
    "stop": [OFF],
    "held": [on(S30), OFF],
    "left": [on(S2)],
}


class Trace:
    def __init__(self, guest):
        self.path = guest.run / "trace.log"
        self.at = 0
        self.writes, self.expiries = [], []     # not yet asked for
        self.armed = 0.0                        # time of the last start

    def read(self):
        with open(self.path, "rb") as log:
            log.seek(self.at)
            data = log.read()
        data = data[:data.rfind(b"\n") + 1]     # complete lines
        self.at += len(data)
        for line in data.decode("ascii", "replace").splitlines():
            stamp = re.match(r"\d+@(\d+\.\d+):(\w+) ?(.*)", line)
            if not stamp:
                continue
            when = float(stamp[1])
            if stamp[2] == "watchdog_perform_action":
                self.expiries.append(when)
            elif write := re.search(r"addr (0x\w+) value (0x\w+) size (\d+) name 'ib700'", line):
                port, value, size = (int(word, 0) for word in write.groups())
                if size != 1:
                    raise RuntimeError(line)
                self.writes.append((port, value))
                if port == START:
                    self.armed = when

    def expiry(self, guest, ms):
        """One expiry, ms after the last start."""
        end = time.monotonic() + ms / 1000 + 10
        while not self.expiries and time.monotonic() < end:
            time.sleep(0.02)
            self.read()
        guest.require(len(self.expiries) == 1, f"{len(self.expiries)} expiries after {ms} ms")
        after = (self.expiries.pop() - self.armed) * 1000
        # Less than the next timeout. The timer itself must not be early.
        guest.require(ms - 2 <= after < ms + 1900, f"expiry after {after:.0f} ms, not {ms}")
        return after


def drive(guest):
    trace = Trace(guest)
    if guest.variant == "reset":
        reset(guest, trace)
        return
    fired = 0
    while True:
        line = guest.wait_for(r"HOST: (\w+) ?(.*)|FAIL: ib700 patting: .*|" + DONE)
        if line[1] is None:
            if line[0].startswith("FAIL"):
                guest.require(guest.variant == "unpatted", line[0])
                continue
            break
        reply = ""
        trace.read()
        if line[1] == "fired":
            after = trace.expiry(guest, int(line[2]))
            guest.passed(f"expiry {after:.0f} ms after the last start, for {line[2]} ms")
            fired += 1
        elif line[1] == "quiet":
            reply = str(len(trace.expiries))
            trace.expiries.clear()
        else:
            guest.require(line[1] == "writes", line[0])
            want, got = WRITES[line[2]], trace.writes
            text = [[f"{port:x}:{value:x}" for port, value in writes] for writes in (got, want)]
            guest.require(got == want, f"{line[2]}: writes {text[0]}, not {text[1]}")
            guest.passed(f"{line[2]}: the {len(want)} expected port writes")
            trace.writes = []
        guest.answer(reply)
    trace.read()
    guest.require(not trace.expiries, "an expiry at the end")
    guest.require(not trace.writes, f"writes {trace.writes} at the end")
    expected = {"": 7, "unpatted": 2, "left": 1}.get(guest.variant, 0)
    guest.require(fired == expected, f"{fired} expiries, not {expected}")


def reset(guest, trace):
    """Two resets by the watchdog, then one that it has not caused."""
    for boot, ms in ((1, 2000), (2, 0)):
        guest.request("boot")
        guest.answer(str(boot))
        event = guest.event("WATCHDOG")
        guest.require(event["data"] == {"action": "reset"}, f"{event}")
        after = trace.expiry(guest, ms)
        guest.require(guest.event("RESET")["data"]["guest"], "not the guest's reset")
        guest.passed(f"the watchdog reset the machine after {after:.0f} ms")
    guest.require(trace.writes == [on(S2), on(0xF)], f"writes {trace.writes}")
    guest.request("boot")
    guest.answer("3")
    guest.request("system reset")       # with a timer of 2 s running
    guest.command("system_reset")
    guest.event("RESET")
    guest.request("boot")
    guest.answer("4")
    guest.wait_for(DONE)
    trace.read()
    guest.require(not trace.expiries, "an expiry after the system reset")
    guest.require(trace.writes == [on(S2), on(0xF), on(S2)], f"writes {trace.writes}")
