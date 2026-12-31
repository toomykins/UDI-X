# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Compare two drivers that go different ways to the same state.

The order of register accesses means nothing here. Compared are facts, each a key
with a value for either side:
  - at each "mark" of the script the contents of every register that a driver has
    written so far ("REG 1004", "BBP 66")
  - in every operation each frame sent, taken apart by the port's sent(), what the
    user was told, the commands to the chip's processor, new time limits and what
    was done to the endpoints
  - in operations that send, receive or only wait, which registers were touched
The port lists its differences in INTENDED: name, why, key, where, original and
ported (regular expressions, the last three optional), and if the port looks for the
cause of a fault: rank and check. With must it is a difference if one of them is not
there, for a value that belongs to another listed one.
"""
import hashlib
import re

WATCHED = ("run", "in", "tx")		# operations in which every register access counts
NOTHING = "-"


class Difference:
    """As portcmp.Difference. original, ported: the events that made the values."""

    def __init__(self, where, key, values, events):
        self.where, self.kind, self.what, self.values = where, "state", key, values
        self.original, self.ported = ([e] if e else [] for e in events)

    @property
    def key(self):
        return self.what, self.values

    @property
    def text(self):
        return f"{self.what}: original {shorten(self.values[0])}, port {shorten(self.values[1])}"


def shorten(value):
    return value if len(value) < 100 else f"{value[:80]}... ({len(value)} characters)"


class Rules:
    KNOWN = {"name", "why", "key", "where", "original", "ported", "rank", "check", "must"}

    def __init__(self, port, fail):
        self.rules = []
        for rule in port.INTENDED:
            if set(rule) - self.KNOWN or not {"name", "why", "key"} <= set(rule):
                fail(f"cannot read the intended difference {rule}")
            self.rules.append((rule["name"], *(re.compile(rule.get(k, ".*"), re.S)
                                               for k in ("key", "original", "ported", "where"))))
        self.must = [(rule["name"], re.compile(rule.get("where", ""))) for rule in port.INTENDED if rule.get("must")]

    def name(self, difference):
        for name, key, original, ported, where in self.rules:
            if (key.fullmatch(difference.what) and original.fullmatch(difference.values[0])
                    and ported.fullmatch(difference.values[1]) and where.search(difference.where)):
                return name
        return None

    def required(self, where):
        return {name for name, place in self.must if place.search(where)}


def registers(events, port):
    """The state at a mark: key to value."""
    written = {}
    for event in events:
        words = event.text.split()
        if words[0] == "S":
            address = int(words[2].split(".")[0], 16)
            # A number of up to four bytes, so its last byte is at the address.
            for offset, byte in enumerate(reversed(bytes.fromhex(words[3]))):
                if (words[1], address + offset & ~3) not in port.NO_STATE:
                    written.setdefault(words[1], {})[address + offset] = byte
    facts = {}
    for space, contents in written.items():
        for name, first, end in port.BLOCKS.get(space, ()):
            inside = {a: contents.pop(a) for a in range(first, end) if a in contents}
            if inside:
                body = bytes(inside.values())
                facts[f"{space} {name}"] = (f"{len(inside)} bytes, " +
                                            ("zero" if not any(body) else hashlib.sha256(body).hexdigest()[:12]))
        width = port.WIDTH.get(space, 4)
        for address in sorted({a // width * width for a in contents}):
            digits = [f"{contents[a]:02x}" if a in contents else "--" for a in range(address, address + width)]
            label = f"{address:04x}" if width == 4 else str(address)
            facts[f"{space} {label}"] = "".join(reversed(digits))
    return facts


def side_facts(section, port, writers):
    """The facts of one operation of one side: key to (value, event)."""
    operation, bus, user, _ = section
    facts, sent, commands, pipes, touched = {}, [], [], [], []
    for event in bus:
        words = event.text.split()
        if words[0] == "W":
            address, width = words[2].split(".")
            for byte in range(int(width)):
                writers[words[1], int(address, 16) + byte] = event
        if words[0] in "RW" and operation.split()[0] in WATCHED:
            touched.append(f"{words[0]} {words[1]} {words[2]}" + (" fails" if "!" in words else ""))
        elif words[0] == "OUT" and (len(words) == 2 or words[2] == "!"):
            facts[f"frame {len(sent)} followed by"] = "an empty packet", event
        elif words[0] == "OUT":
            sent.append((event, words))
        elif words[0] == "MCU":
            commands.append(" ".join(words[1:]))
        elif words[0] in ("ABORT", "CLEAR_HALT", "RESET"):
            pipes.append(" ".join(["bulk IN" if w[0] in "89a" else "bulk OUT" if w[0] in "0" else w for w in words]))
        elif words[0] == "TIMEOUT":
            kind = "control" if words[1] == "00" else "bulk IN" if int(words[1], 16) & 0x80 else "bulk OUT"
            facts[f"time limit {kind}"] = f"{words[2]} ms", event
        elif words[0] == "C" and operation.split()[0] in WATCHED:
            touched.append(event.text)
        elif words[0] == "!" and "came to fail" not in event.text:
            facts["complaint"] = event.text, event
    if operation.split()[0] == "mark":
        for key, value in registers(bus, port).items():
            space, _, address = key.partition(" ")
            width, event = port.WIDTH.get(space, 4), None
            if address not in [name for name, _, _ in port.BLOCKS.get(space, ())]:
                start = int(address, 16 if width == 4 else 10)
                event = next((writers[space, start + b] for b in range(width) if (space, start + b) in writers), None)
            facts[key] = value, event
    for number, (event, words) in enumerate(sent, 1):
        facts[f"frame {number} result"] = " ".join(words[3:]) or "ok", event
        for name, value in port.sent(int(words[1], 16), bytes.fromhex(words[2])).items():
            facts[f"frame {number} {name}"] = str(value), event
        # The adapter takes the next transfer for more of the same when this one has whole packets only.
        packet = next(e[2] for e in port.endpoints(port.SPEED) if e[0] == int(words[1], 16))
        if len(words[2]) // 2 % packet == 0 and f"frame {number} followed by" not in facts:
            facts[f"frame {number} end"] = "missing", event
    if commands:
        facts["commands"] = ", ".join(commands), None
    if pipes:
        facts["endpoints"] = ", ".join(sorted(set(pipes))), None
    if touched:
        facts["registers"] = ", ".join(sorted(set(touched))), None
    if user:
        facts["told"] = "; ".join(e.text[3:] for e in user), user[0]
    return facts


def compare(name, original, ported, rules, used, port):
    """The sections of both logs. Returns the differences that are not listed, and the number of facts."""
    differences, compared, writers = [], 0, ({}, {})
    for a, b in zip(original, ported):
        facts = [side_facts(s, port, w) for s, w in zip((a, b), writers)]
        if not a[3]:
            continue
        where, applied = f"{name}: {a[0][:60]}", set()
        for key in sorted(facts[0].keys() | facts[1].keys()):
            compared += 1
            (value_a, event_a), (value_b, event_b) = (f.get(key, (NOTHING, None)) for f in facts)
            if value_a == value_b:
                continue
            difference = Difference(where, key, (value_a, value_b), (event_a, event_b))
            listed = rules.name(difference)
            if listed:
                applied.add(listed)
            else:
                differences.append(difference)
        used |= applied
        for missing in sorted(rules.required(where) - applied):
            differences.append(Difference(where, f"the listed difference {missing!r}", ("there", "not there"), (None, None)))
    return differences, compared


def print_listed(port):
    """The listed differences, those that may explain the fault first."""
    for rule in sorted(port.INTENDED, key=lambda r: r.get("rank", 99)):
        print(f"{rule.get('rank', '-')}. {rule['name']}: {rule['why']}")
        if "check" in rule:
            print(f"    to check: {rule['check']}")
