# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Check the guest's results with openssl and throttle QEMU's crypto backend."""

import subprocess

BACKEND = "/objects/crypto0"
BOOT = 100      # seconds: starting UDI takes a while on a busy host


def aes_cbc(encrypt, key, iv, data):
    return subprocess.run(
        ["openssl", "enc", f"-aes-{8 * len(key)}-cbc", "-e" if encrypt else "-d", "-nopad",
         "-K", key.hex(), "-iv", iv.hex()],
        input=data, stdout=subprocess.PIPE, check=True).stdout


def throttle(guest, rate):
    """Bytes a second. After one request, a rate of 1 holds back all others.
    0 lets everything go."""
    guest.command("qom-set", path=BACKEND, property="throttle-bps", value=rate)


def counters(guest):
    """What the backend says it has done."""
    (backend,) = guest.command("query-stats", target="cryptodev")
    stats = {entry["name"]: entry["value"] for entry in backend["stats"]}
    return [stats[f"sym-{name}"] for name in
            ("encrypt-ops", "encrypt-bytes", "decrypt-ops", "decrypt-bytes")]


def compare(guest, args):
    """The guest's result in RAM against openssl's."""
    what, key_len, seed, size, address = args.split()
    seed, size = int(seed), int(size)
    want = aes_cbc(what == "encrypt", guest.pattern(seed, 0, int(key_len)),
                   guest.pattern(seed + 1, 0, 16), guest.pattern(seed + 2, 0, size))
    guest.require(len(want) == size, "openssl returned another length")
    guest.require(guest.memory(int(address, 16), size) == want,
                  f"{what}, {key_len}-byte key, {size} bytes: not what openssl has")


def drive(guest):
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: AES-128-CBC encryption: .*", BOOT)
    compared = {"encrypt": 0, "decrypt": 0}
    while True:
        request, args = guest.request(r"(\w+) ?(.*)", BOOT).groups()
        if request == "compare":
            compare(guest, args)
            compared[args.split()[0]] += 1
        elif request == "counted":
            want = [int(word) for word in args.split()]
            guest.require(counters(guest) == want,
                          f"the backend counted {counters(guest)}, not {want}")
            guest.passed(f"the backend counted {want[0]} encryptions and {want[2]} decryptions")
        elif request == "hold":
            throttle(guest, 1)
        elif request == "release":
            throttle(guest, 0)
        elif request == "end":
            break
        else:
            raise RuntimeError(f"unknown request {request}")
        guest.answer()
    if not guest.variant:
        guest.require(compared == {"encrypt": 20, "decrypt": 18}, f"compared {compared}")
        guest.passed("openssl agrees with 20 encryptions and 18 decryptions")
    guest.answer()
