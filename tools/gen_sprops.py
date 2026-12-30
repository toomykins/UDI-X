#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Build a static UDI module table from udiprops.txt files.

    gen_sprops.py --target mk -o mk_modules.c PATH:SYMBOL [PATH:SYMBOL ...]

List the environment first, then metalanguages, mappers and drivers.
Use the name of the linked module's info object for SYMBOL.
PATH:SYMBOL@GROUP,GROUP marks a module for those minikernel test groups only.

Per module the table gets:

  name      metas (modules with a `provides` line): the FIRST provides name
            (udi, udi_gio, udi_nic, udi_bridge); everything else: shortname
  info      &SYMBOL
  is_meta   1 if the module has a `provides` line, else 0
  sprops    the NUL-separated property lines, byte-identical to the ELF
            .udiprops section the reference tools build
            (tools/common/set_abi.c:abi_make_string_table_sprops), i.e.
            a leading NUL, then each logical line NUL-terminated
  sprops_len  that length.  The C string literal adds one more NUL after
            it: udi_std_sprops_parse reads the byte at propstrings+len
            (its loop is cp <= end), so the extra NUL is load-bearing.

The generated PCI matcher uses the vendor and device IDs declared
in each module's PCI device properties.

Reduction (from tools/common/spparse.l and udimkpkg.c), exactly:
  * '#' at the start of a token begins a comment that runs to end of line;
    '#' inside a token is literal;
  * a backslash followed by blank or end-of-line continues the logical
    line on the next physical line; what follows it on this line is
    dropped (that is what the lexer does with `\\ # comment`);
  * \\_  \\H  \\\\  \\p  \\m  are message escapes and are kept verbatim;
  * tokens are separated by blanks/tabs and re-joined with ONE space;
  * empty lines vanish;
  * source_files, compile_options and source_requires lines are dropped.
Anything the 2001 lexer would treat oddly (a backslash followed by any
other character, non-ASCII bytes, lines over 512 chars) is an error here,
not an imitation.

--posix-test-frame un-comments the "## POSIX TEST FRAME" blocks as the
posix build does (env/common/udiget_common.sh); it exists only so the
output can be checked byte-for-byte against posix-built objects.

Compile flags per module (as udibuild/osdep_make.c pass them; --flags):
  meta:     -Dudi_meta_info=SYMBOL   (omitted if SYMBOL is udi_meta_info)
  other:    -Dudi_init_info=SYMBOL
  both:     -DUDI_VERSION=<the `requires udi` version>
            plus the module's own compile_options lines
Some modules need additional flags from the host build script.
"""
import argparse
import re
import sys

DROP = ("source_files", "compile_options", "source_requires")
ESCAPES = "_H\\pm"
FRAME_START = "## POSIX TEST FRAME START"
FRAME_END = "## POSIX TEST FRAME END"


class PropsError(Exception):
    pass


def logical_lines(text, path, posix_test_frame=False):
    """Yield (lineno, [tokens]) for each logical line, as spparse.l does."""
    if "\r" in text:
        raise PropsError(f"{path}: carriage return in file")
    phys = text.split("\n")
    if posix_test_frame:
        inframe = False
        for i, l in enumerate(phys):
            if FRAME_START in l:
                inframe = True
            if inframe and l.startswith("#"):
                phys[i] = l[1:]
            if FRAME_END in l:
                inframe = False
    tokens, start = [], None
    for n, line in enumerate(phys, 1):
        if len(line) > 512:
            raise PropsError(f"{path}:{n}: line longer than 512 chars")
        if any(ord(c) > 126 or (ord(c) < 32 and c != "\t") for c in line):
            raise PropsError(f"{path}:{n}: non-printable or non-ASCII character")
        if start is None:
            start = n
        i, L, cont = 0, len(line), False
        while i < L:
            while i < L and line[i] in " \t":
                i += 1
            if i >= L:
                break
            if line[i] == "#":
                break                          # comment to end of line
            tok = []
            while i < L and line[i] not in " \t":
                c = line[i]
                if c == "\\":
                    nxt = line[i + 1] if i + 1 < L else ""
                    if nxt in ("", " ", "\t"):
                        cont = True            # continuation; drop the rest
                        break
                    if nxt in ESCAPES:
                        tok.append(line[i:i + 2])
                        i += 2
                        continue
                    raise PropsError(
                        f"{path}:{n}: backslash before {nxt!r} (not one of "
                        f"\\_ \\H \\\\ \\p \\m, and not a continuation)")
                tok.append(c)
                i += 1
            if tok:
                tokens.append("".join(tok))
            if cont:
                break
        if cont:
            continue
        if tokens:
            yield start, tokens
        tokens, start = [], None
    if tokens:
        yield start, tokens


def reduce_props(path, posix_test_frame=False):
    """Return (section_bytes, info) for one udiprops.txt."""
    with open(path, "rb") as f:
        raw = f.read()
    try:
        text = raw.decode("ascii")
    except UnicodeDecodeError:
        raise PropsError(f"{path}: not ASCII")
    out = [b"\0"]                       # string tables begin with a NUL
    info = {"shortname": None, "provides": [], "udi_version": None,
            "compile_options": [], "module": None, "pci_ids": []}
    for n, toks in logical_lines(text, path, posix_test_frame):
        kw = toks[0]
        if kw == "shortname" and len(toks) > 1:
            info["shortname"] = toks[1]
        elif kw == "module" and len(toks) > 1:
            info["module"] = toks[1]
        elif kw == "provides" and len(toks) > 1:
            info["provides"].append(toks[1])
        elif kw == "requires" and len(toks) > 2 and toks[1] == "udi":
            info["udi_version"] = toks[2]
        elif kw == "compile_options":
            info["compile_options"].extend(toks[1:])
        elif kw == "device":
            # device <msgnum> <meta_idx> {<name> <type> <value>}...
            attrs, a = {}, toks[3:]
            if len(a) % 3:
                raise PropsError(f"{path}:{n}: device attributes are not "
                                 f"name/type/value triples")
            for i in range(0, len(a), 3):
                attrs[a[i]] = (a[i + 1], a[i + 2])
            if (attrs.get("bus_type") == ("string", "pci")
                    and "pci_vendor_id" in attrs
                    and "pci_device_id" in attrs):
                try:
                    ids = tuple(int(attrs[k][1], 0)
                                for k in ("pci_vendor_id", "pci_device_id"))
                except ValueError:
                    raise PropsError(f"{path}:{n}: bad PCI id")
                if any(not 0 <= v <= 0xFFFF for v in ids):
                    raise PropsError(f"{path}:{n}: PCI id out of range")
                info["pci_ids"].append(ids)
        if kw in DROP:
            continue
        line = " ".join(toks).encode("ascii")
        if len(line) > 512:
            raise PropsError(f"{path}:{n}: logical line longer than 512 chars")
        out.append(line + b"\0")
    if info["shortname"] is None:
        raise PropsError(f"{path}: no shortname")
    return b"".join(out), info


def c_string(data, indent="\t\t"):
    """Render bytes as C string-literal lines, one property line each."""
    parts, cur = [], ""
    for b in data:
        if b == 0:
            cur += "\\0"
            parts.append(cur)
            cur = ""
        elif b in (0x22, 0x5C):          # " and backslash
            cur += "\\" + chr(b)
        elif b == 0x3F:                  # ? : avoid trigraphs
            cur += "\\?"
        else:
            cur += chr(b)
    if cur:
        parts.append(cur)
    return "\n".join(f'{indent}"{p}"' for p in parts)


def main(targets=None, default=None):
    if targets is None:
        targets = {"mk": ("mk_modules.h", "unsigned int"),
                   "lvx": ("lvx_backend.h", "int")}
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--target", choices=targets, default=default,
                    help="host interface for the generated C table")
    ap.add_argument("modules", nargs="+", metavar="PATH:SYMBOL")
    ap.add_argument("-o", "--output", help="C file to write (default stdout)")
    ap.add_argument("--flags", action="store_true",
                    help="print the per-module -D flags instead of C")
    ap.add_argument("--section", metavar="FILE",
                    help="write the first module's raw section bytes to FILE "
                         "(for comparison with an object's .udiprops)")
    ap.add_argument("--posix-test-frame", action="store_true",
                    help=argparse.SUPPRESS)
    a = ap.parse_args()

    mods = []
    for spec in a.modules:
        path, sep, sym = spec.rpartition(":")
        sym, at, groups = sym.partition("@")
        if (not sep or not path or not re.fullmatch(r"[A-Za-z_]\w*", sym) or
                at and (a.target != "mk" or not re.fullmatch(r"[a-z0-9,-]+", groups))):
            ap.error(f"bad module spec {spec!r}; want PATH:SYMBOL or, for mk, "
                     f"PATH:SYMBOL@GROUP,GROUP")
        try:
            data, info = reduce_props(path, a.posix_test_frame)
        except (OSError, PropsError) as e:
            print(f"gen_sprops: {e}", file=sys.stderr)
            return 1
        is_meta = bool(info["provides"])
        name = info["provides"][0] if is_meta else info["shortname"]
        mods.append(dict(path=path, sym=sym, data=data, info=info,
                         is_meta=is_meta, name=name, groups=groups.split(",") if at else None))

    if a.section:
        with open(a.section, "wb") as f:
            f.write(mods[0]["data"])
        return 0

    if a.flags:
        for m in mods:
            fl = []
            if m["is_meta"]:
                if m["sym"] != "udi_meta_info":
                    fl.append(f"-Dudi_meta_info={m['sym']}")
            else:
                fl.append(f"-Dudi_init_info={m['sym']}")
            if m["info"]["udi_version"]:
                fl.append(f"-DUDI_VERSION={m['info']['udi_version']}")
            fl.extend(m["info"]["compile_options"])
            print(f"{m['name']}\t{m['path']}\t{' '.join(fl)}")
        return 0

    if not a.target:
        ap.error("--target is required for C output")
    if mods[0]["name"] != "udi" or not mods[0]["is_meta"]:
        ap.error("the first module must provide udi")
    header, result = targets[a.target]
    o = []
    o.append("/*\n * GENERATED by tools/gen_sprops.py -- do not edit.\n"
             " *\n * Inputs (in table order):")
    for m in mods:
        o.append(f" *   {m['path']}  ->  {m['sym']}")
    o.append(" */\n")
    o.append(f'#include "{header}"\n')
    o.append("/* Incomplete types: only the addresses are needed here. */")
    for m in mods:
        o.append(f"extern struct module_info_{m['sym']} {m['sym']};")
    o.append("")
    o.append(f"const {a.target}_module_t {a.target}_modules[] = {{")
    for m in mods:
        o.append(f"\t{{\t/* {m['path']} */")
        o.append(f"\t\t\"{m['name']}\",")
        o.append(f"\t\t(void *)&{m['sym']},")
        o.append(f"\t\t{1 if m['is_meta'] else 0},")
        o.append(c_string(m["data"]) + ",")
        o.append(f"\t\t{len(m['data'])}")
        if m["groups"]:
            o.append(f"\t\t, \"{' '.join(m['groups'])}\"")
        o.append("\t},")
    o.append("};\n")
    o.append(f"const unsigned int {a.target}_nmodules = {len(mods)};\n")
    ids = []
    for m in mods:
        for v, d in m["info"]["pci_ids"]:
            if (v, d) not in ids:
                ids.append((v, d))
    o.append("/* PCI vendor/device ids from the modules' `device` lines. */")
    o.append("static const unsigned int pci_ids[][2] = {")
    for v, d in ids:
        o.append(f"\t{{ 0x{v:04x}, 0x{d:04x} }},")
    o.append("\t{ 0xffffffffU, 0xffffffffU }\t/* end: no PCI function has it */")
    o.append("};\n")
    o.append(f"{result}\n{a.target}_pci_match(unsigned int vendor, unsigned int device)\n{{")
    o.append("\tunsigned int i;\n")
    o.append(f"\tfor (i = 0; i < {len(ids)}; i++)")
    o.append("\t\tif (pci_ids[i][0] == vendor && pci_ids[i][1] == device)")
    o.append("\t\t\treturn 1;")
    o.append("\treturn 0;\n}")
    text = "\n".join(o) + "\n"
    if a.output:
        with open(a.output, "w") as f:
            f.write(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
