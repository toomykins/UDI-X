# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Does GUIDE.md work? Its commands are run, its code is put into a kernel, stage by stage, and
what it says that you should see is compared with what comes. The messages of its table must
be in the kit, and its links must lead somewhere.
"""
import re
import shlex
import subprocess

from outside import Wrong

# What the guide leaves to the reader's kernel
OWN = """
#include "../example/pc.h"
static void put(char c) { char text[2] = { c, 0 }; print(text); }
static __attribute__((unused)) void kernel_panic(const char *text) { print("guide: PANIC: "); print(text); end(1); }
static __attribute__((unused)) void packet_came(const void *p, long size) { (void)p; (void)size; }
"""
OWN_INTERRUPTS = """
#include "udikit.h"
void mask(unsigned irq), unmask(unsigned irq), acknowledge(unsigned irq), my_interrupt_handler(unsigned irq);
"""
STAGES = range(1, 7)
DRIVERS = {3: "udi_uart16550", 5: "udi_vioblk", 6: "udi_em"}	# the stage that adds each


class Guide:
    def __init__(self, kit):
        self.kit, self.root = kit, kit.parent.parent
        self.text = (kit / "GUIDE.md").read_text()
        self.blocks = []			# (heading, language, text)
        heading = ""
        for match in re.finditer(r"^## ([^\n]*)$|^```(\w+)\n(.*?)^```$", self.text, re.M | re.S):
            if match[1]:
                heading = match[1]
            else:
                self.blocks.append((heading, match[2], match[3]))

    def compare(self, wanted, got):
        """Each line, in this order. `...' stands for anything."""
        lines, at = got.splitlines(), 0
        for line in wanted.splitlines():
            pattern = re.compile(".*".join(re.escape(part) for part in line.split("...")))
            while at < len(lines) and not pattern.fullmatch(lines[at]):
                at += 1
            if at == len(lines):
                raise Wrong(f"the guide promises {line!r}, and it did not come:\n{got}")
            at += 1

    def commands(self):
        """Every command, in the top directory as the guide says"""
        said, ran, compared = None, 0, 0
        for heading, language, text in self.blocks:
            if language == "sh":
                done = subprocess.run(["sh", "-ec", text], cwd=self.root, stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                ran += 1
                said = done.stdout.replace("\r", "")
                if done.returncode or "warning" in said:
                    raise Wrong(f"{heading}: {text}\n{said}")
            elif language == "text" and said is not None:
                self.compare(text, said)
                said, compared = None, compared + 1
            else:
                said = None
        if ran < 4 or compared < 2:
            raise Wrong("the commands of the guide were not found")
        return f"{ran} blocks of commands, the output of {compared} compared"

    def source(self, last):
        """The kernel of a reader who has come to this stage"""
        outside, before, inside = [], [], []
        for heading, language, text in self.blocks:
            stage = re.match(r"Stage (\d)", heading)
            if language != "c" or not stage or int(stage[1]) > last:
                continue
            if text.startswith("/* before kit_start() */"):
                before.append("{\n" + text + "}\n")
            elif text.startswith("/* in the kernel */"):
                inside.append(text if "kit_start(" in text else "{\n" + text + "}\n")
            else:
                outside.append(text)
        if "kit_start(" not in "".join(inside):
            raise Wrong("the guide does not call kit_start()")
        return OWN + "".join(outside) + "void\nkernel_main(void)\n{\n" + "".join(before + inside) + "end(0);\n}\n"

    def promised(self, stage):
        return [text for heading, language, text in self.blocks
                if language == "text" and heading.startswith(f"Stage {stage}") and "KIT" in text]

    def machine(self, kernel, disk):
        """The QEMU of the first commands, with another kernel and disk"""
        command = re.search(r"^timeout .*?(?= \|\| true$)", self.blocks[0][2], re.M | re.S)[0].replace("\\\n", " ")
        return shlex.split(command.replace("build/my/kernel", str(kernel)).replace("build/my/disk.img", str(disk)))

    def stage(self, builder, bits, stage):
        where = builder.output / f"guide{stage}-{bits}"
        where.mkdir(parents=True, exist_ok=True)
        source, disk = where / "guide.c", where / "disk.img"
        source.write_text(self.source(stage).replace('"../example', f'"{self.kit}/example')
                          .replace('"udikit.h"', f'"{self.kit}/udikit.h"'))
        kernel, text = builder.kernel(bits, f"guide{stage}", [source], (), [d for n, d in DRIVERS.items() if n <= stage])
        if kernel is None:
            raise Wrong(text)
        disk.write_bytes(bytes(2 << 20))
        done = subprocess.run(self.machine(kernel, disk), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True)
        said = done.stdout.replace("\r", "")
        if done.returncode != 1:
            raise Wrong(f"QEMU returned {done.returncode}, not 1:\n{said}")
        if not self.promised(stage):
            raise Wrong("the guide does not say what to expect")
        for text in self.promised(stage):
            self.compare(text, said)

    def words(self, builder, flags):
        """The code for interrupts compiles, the messages are the kit's, and the links are good."""
        found = [text for _, language, text in self.blocks if language == "c" and text.startswith("/* for interrupts */")]
        builder.output.mkdir(parents=True, exist_ok=True)
        source = builder.output / "guide-interrupts.c"
        source.write_text(OWN_INTERRUPTS + "".join(found))
        if len(found) != 1:
            raise Wrong("the code for interrupts is not there")
        done = subprocess.run(["gcc", *flags, f"-I{self.kit}", "-c", source, "-o", source.with_suffix(".o")],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if done.returncode:
            raise Wrong(done.stdout)

        code = "".join(p.read_text() for p in sorted(self.kit.glob("*.c")))
        code = re.sub(r'"\s*(?:KIT_SAYS\s*)?"', "", code)		# one text in several pieces
        code = re.sub(r'fail\((\d), "', r'"KIT \1 FAIL: ', code)
        code = re.sub(r"\\n\s*", " ", code)
        table = self.text.split("## When it goes wrong")[1].split("\n\n")[2]
        fragments = [f for row in table.splitlines()[2:] for f in re.findall(r"`([^`]+)`", row.split("|")[1])]
        if len(fragments) < 20:
            raise Wrong("the table of messages was not found")
        for fragment in fragments:
            if fragment not in code:
                raise Wrong(f"the kit never says {fragment!r}")

        for target in re.findall(r"\]\(([^)]+)\)", self.text):
            path, _, anchor = target.partition("#")
            headings = {re.sub(r"[^\w -]", "", h).lower().replace(" ", "-") for h in re.findall(r"^#+ (.*)$", self.text, re.M)}
            if path and not (self.kit / path).exists() or not path and anchor not in headings:
                raise Wrong(f"the link {target} leads nowhere")
        return f"{len(fragments)} pieces of messages found"
