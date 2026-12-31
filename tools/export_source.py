#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause
"""Build a standalone source archive from the working files."""
import argparse
import gzip
import io
import posixpath
import re
import subprocess
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REF = "udiref-2001-09-30"
DEMO_DRIVERS = ("common/sat", "usbnet", "virtio", "udi_ahci", "udi_ata", "udi_blkpart",
                "udi_bochs_display", "udi_cdce", "udi_ehci", "udi_em", "udi_hda", "udi_i8042",
                "udi_nvme", "udi_ohci", "udi_ramdisk", "udi_rtc", "udi_sd", "udi_sdhci",
                "udi_sdmmc", "udi_uart16550", "udi_uhci", "udi_uhid", "udi_umass", "udi_usbd",
                "udi_vioblk", "udi_viogpu", "udi_vioinput", "udi_vionet", "udi_viorng",
                "udi_vioscsi", "udi_vioserial", "udi_xhci")
DEMO_METAS = ("audio", "blk", "bridge", "display", "gio", "input", "mgmt", "mmc", "network",
              "platform", "rtc", "scsi", "serial", "usbdi", "usbhc")
GROUPS = "host/minikernel/groups"
QTEST = ("host/qtest", "tests/qtest")


def group_folders():
    """The drivers and interfaces that the drop-in groups build."""
    folders = set()
    for path in (ROOT / GROUPS).glob("*/build.sh"):
        text = path.read_text()
        folders.update(f"drivers/{d}" for d in re.findall(r"\$D/([\w/-]+)[/\s\"]", text))
        folders.update(f"{REF}/{d}" for d in re.findall(r"\$T/([\w/-]+)[/\s\"]", text))
        folders.update(re.findall(r"\$R/(third_party/[\w/-]+)[/\s\"]", text))
        folders.update(f"{REF}/meta/{m}" for m in re.findall(r"^\s*meta\s+(\w+)", text, re.M))
    for path in (ROOT / GROUPS).glob("*/coverage"):
        # Drivers from elsewhere have other names and are found by their path above.
        folders.update(f"drivers/{d}" for d in
                       re.findall(r"^package\s+(udi_\w+)", path.read_text(), re.M))
    for folder in sorted(folders):
        # What a manifest lists from elsewhere, such as ../virtio/virtio.c.
        for path in (ROOT / folder).glob("*.txt"):
            for line in re.findall(r"^source_files\s+(.*)", path.read_text(), re.M):
                folders.update(posixpath.normpath(posixpath.join(folder, posixpath.dirname(s)))
                               for s in line.partition("#")[0].split() if s.startswith("../"))
    return folders


def selection(full):
    """Select source directories explicitly. Leave all downstream trees out."""
    files = {
        "LICENSE", "LICENSES/BSD-2-Clause.txt", "THIRD_PARTY.md",
        "Makefile", "tools/gen_sprops.py", f"{REF}/tools/copyrights/msgs/udi_reference",
        "host/minikernel/build.sh", "host/minikernel/run-qemu.sh",
        "host/minikernel/disk_image.py", "host/minikernel/hda_wave.py",
        "host/minikernel/partition_image.py", "host/minikernel/run_display.py",
        "host/minikernel/run_qmp.py", "host/minikernel/run_serial.py",
        "host/minikernel/sparse_image.py", "host/minikernel/drive_group.py",
        "host/minikernel/groups.awk", "host/minikernel/rules.awk", "host/minikernel/run-group.sh",
    }
    folders = ["host/minikernel", f"{REF}/pub_include", f"{REF}/env/common",
               f"{REF}/mapper/common/bridge", f"{REF}/mapper/common/net",
               f"{REF}/mapper/common/disk", f"{REF}/mapper/common/platform"]
    if full:
        files.update({
            "README.md", "DRIVERS.md", "ARCHITECTURE.md", "META_CATALOGUE.md",
            "CONTRIBUTING.md", "CHANGELOG.md", "host/minikernel/README.md",
            ".github/workflows/portable.yml", "tools/driver_matrix.py",
            "tools/export_source.py", "tests/extra.mk", "tests/meta-check.sh",
            "tests/meta-layout.c", "tests/meta-layout.sh", "tests/freestanding.sh",
            "tests/components.sh", "tests/ac100/run.sh", "tests/linux-vfio/run-mock.sh",
            "tests/models/usb/check.sh",
            f"{REF}/env/linux-vfio/build.sh", f"{REF}/driver/shrkudi/README",
            "third_party/acess2/COPYING", "third_party/acess2/PROVENANCE.md",
        })
        folders.extend(["drivers", "tests/ac100", "tests/models", *QTEST,
                        "third_party/acess2/UDI/drivers/net_ne2000",
                        f"{REF}/meta", f"{REF}/mapper/linux-vfio",
                        f"{REF}/env/linux-vfio", f"{REF}/driver/shrkudi"])
        for driver in ("udi_tegra_dc", "udi_tegra_gpio", "udi_nvec", "udi_uccid"):
            files.add(f"drivers/{driver}/test.sh")
    else:
        folders.extend(f"drivers/{d}" for d in DEMO_DRIVERS)
        folders.extend(f"{REF}/meta/{m}" for m in DEMO_METAS)
        folders.extend(sorted(group_folders() - set(folders)))
        if any(f.startswith("third_party/acess2/") for f in folders):
            files.update({"third_party/acess2/COPYING", "third_party/acess2/PROVENANCE.md"})

    for folder in folders:
        base = ROOT / folder
        if not base.is_dir() or base.is_symlink():
            raise SystemExit(f"Expected a source directory: {folder}")
        for path in base.rglob("*"):
            if path.is_symlink():
                raise SystemExit(f"Unexpected symlink: {path}")
            if not path.is_file():
                continue
            name = path.relative_to(ROOT).as_posix()
            if not full and (path.name == "test.c" and name.startswith("drivers/") or
                             name == "drivers/udi_ehci/TEGRA.md"):
                continue
            if (name.startswith((GROUPS + "/", *(f"{d}/" for d in QTEST))) and
                    "__pycache__" not in path.parts or
                    path.suffix in (".h", ".c", ".S") or
                    path.name in ("PROVENANCE.md", "udiprops.txt", "kernel.ld") or
                    path.suffix == ".txt" and
                    name.startswith(("drivers/", "host/minikernel/mapper/")) or
                    name == "drivers/udi_ehci/TEGRA.md"):
                files.add(name)
    return files


def check_references(dest, data, files):
    """Check local Markdown links and project contacts in each distribution."""
    if dest.endswith(".md"):
        for link in re.findall(r"\]\(([^)\s]+)\)", data.decode()):
            target = link.partition("#")[0]
            if not target or ":" in target:
                continue
            path = posixpath.normpath(posixpath.join(posixpath.dirname(dest), target))
            if path not in files and not any(f.startswith(path + "/") for f in files):
                raise SystemExit(f"{dest}: missing link target {link}")
    elif dest.endswith(".txt"):
        fields = [line.split() for line in data.splitlines()]
        if [b"message", b"1", b"UDI-X"] in fields:
            contact = [b"message", b"2", b"https://github.com/toomykins/UDI-X"]
            if [b"contact", b"2"] not in fields or contact not in fields:
                raise SystemExit(f"{dest}: check the UDI-X contact")


def entries(full):
    files = {path: path for path in selection(full)}
    if (ROOT / ".git").exists():
        tracked = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT)
        extra = sorted(files.keys() - set(tracked.decode().split("\0")))
        if extra:
            raise SystemExit(f"Review untracked source files before packaging: {extra}")
    if not full:
        files["README.md"] = "host/minikernel/README.md"
    files[".gitignore"] = None
    for dest, source in sorted(files.items()):
        if source is None:
            yield dest, b"/build/\n__pycache__/\n"
        else:
            path = ROOT / source
            if not path.is_file() or path.resolve() != path:
                raise SystemExit(f"Expected regular file: {source}")
            data = path.read_bytes()
            check_references(dest, data, files)
            yield dest, data


def write_archive(full):
    name = "udi-x" if full else "udi-x-minikernel"
    archive = ROOT / "build" / f"{name}.tar.gz"
    archive.parent.mkdir(exist_ok=True)
    # A failed check must never leave a partial release in place.
    with tempfile.TemporaryDirectory(dir=archive.parent) as tmp:
        pending = Path(tmp) / archive.name
        with gzip.GzipFile(str(pending), "wb", mtime=0) as stream:
            with tarfile.open(fileobj=stream, mode="w") as tar:
                for dest, data in entries(full):
                    entry = tarfile.TarInfo(f"{name}/{dest}")
                    entry.mode = 0o755 if dest.endswith(".sh") else 0o644
                    entry.size = len(data)
                    tar.addfile(entry, io.BytesIO(data))
        pending.replace(archive)
    print(archive)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scope", choices=("demo", "full"))
    write_archive(parser.parse_args().scope == "full")
