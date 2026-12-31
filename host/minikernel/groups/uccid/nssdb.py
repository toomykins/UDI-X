# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Make the certificate database of QEMU's ccid-card-emulated.

    nssdb.py DIRECTORY

DIRECTORY gets a new RSA key and its certificate, made by openssl, in an NSS
database under the nickname "cert1", and the certificate as cert.der. This is
certutil's work, but QEMU does not bring certutil along. It does bring the NSS
library, through libcacard.
"""

import ctypes
from pathlib import Path
import subprocess
import sys

NAME = b"cert1"
KEY_USES = 0xFF  # any


class Item(ctypes.Structure):
    """SECItem"""
    _fields_ = [("type", ctypes.c_int), ("data", ctypes.c_char_p), ("len", ctypes.c_uint)]


def item(data):
    return ctypes.byref(Item(0, data, len(data)))


def openssl(*args):
    return subprocess.run(("openssl", *map(str, args)), check=True, stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL).stdout


def main(directory):
    directory = Path(directory)
    directory.mkdir()
    pem, key_pem, der = (directory / name for name in ("cert.pem", "key.pem", "cert.der"))
    openssl("req", "-x509", "-newkey", "rsa:2048", "-nodes", "-subj", "/CN=UDI-X test card",
            "-days", 30, "-keyout", key_pem, "-out", pem)
    openssl("x509", "-in", pem, "-outform", "DER", "-out", der)
    key = openssl("pkcs8", "-topk8", "-nocrypt", "-in", key_pem, "-outform", "DER")
    modulus = bytes.fromhex(
        openssl("rsa", "-in", key_pem, "-noout", "-modulus").decode().split("=")[1])

    nspr, nss = ctypes.CDLL("libnspr4.so"), ctypes.CDLL("libnss3.so")
    nss.PK11_GetInternalKeySlot.restype = ctypes.c_void_p

    def check(failed, what):
        if failed:
            sys.exit(f"nssdb.py: {what}: NSS error {nspr.PR_GetError()}")

    check(nss.NSS_Initialize(b"sql:" + bytes(directory), b"", b"", b"secmod.db", 0),
          "new database")
    slot = ctypes.c_void_p(nss.PK11_GetInternalKeySlot())
    check(nss.PK11_InitPin(slot, None, b""), "password")
    private = ctypes.c_void_p()
    # permanent, private
    check(nss.PK11_ImportDERPrivateKeyInfoAndReturnKey(
        slot, item(key), item(NAME), item(modulus), 1, 1, KEY_USES, ctypes.byref(private), None),
        "key")
    check(nss.PK11_ImportDERCert(slot, item(der.read_bytes()), ctypes.c_ulong(0), NAME, 0),
          "certificate")
    nss.SECKEY_DestroyPrivateKey(private)
    nss.PK11_FreeSlot(slot)
    check(nss.NSS_Shutdown(), "shutdown")


if __name__ == "__main__":
    main(sys.argv[1])
