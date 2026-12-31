#!/bin/sh
# tests/meta-check.sh -- static checks of the project metalanguages
# (META_CATALOGUE.md Part 1):
#   1. every meta/*/udi_x_*.h (and udi_usbhc.h, udi_usbdi.h) carries a
#      verbatim copy of the udi_x_common block of meta/common/udi_x_common.h;
#   2. every such header is a 0.9 draft: it defines <MACRO>_CURRENT 0x09m,
#      accepts exactly that, and rejects 0x100;
#   3. the meta's udiprops.txt provides that same version, release 0.9m;
#   4. the layout walker (tests/meta-layout.c) passes for every meta
#      library: layout codes are marshallable, every visible layout
#      matches its C struct, every cb has a stated bound.
# Prints one line per meta and "meta-check: PASS" at the end.
#
# Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
set -u
R=$(cd "$(dirname "$0")/.." && pwd)
T=$R/udiref-2001-09-30
M=$T/meta
OUT=${META_CHECK_OUT:-$R/build/meta-check}
mkdir -p "$OUT"
bad=0
blk() { sed -n '/^\/\* ---- BEGIN udi_x_common/,/^\/\* ---- END udi_x_common/p' "$1"; }
blk "$M/common/udi_x_common.h" > "$OUT/common.txt"
[ -s "$OUT/common.txt" ] || { echo "FAIL no common block"; exit 1; }
for h in "$M"/*/udi_x_*.h "$M/usbhc/udi_usbhc.h" "$M/usbdi/udi_usbdi.h"; do
	[ -f "$h" ] || continue
	case $h in *_edid.h|*/udi_x_common.h) continue ;; esac
	n=$(basename "$h" .h)
	why=
	blk "$h" > "$OUT/$n.blk"
	cmp -s "$OUT/common.txt" "$OUT/$n.blk" || why="$why common-block-differs"
	V=$(echo "$n" | sed 's/^udi_//' | tr a-z A-Z)
	V=UDI_${V}_VERSION
	cur=$(sed -n "s/^#define[[:space:]]*${V}_CURRENT[[:space:]]*\(0x[0-9a-fA-F]*\).*/\1/p" "$h")
	case $cur in 0x09?) ;; *) why="$why no-${V}_CURRENT-0x09m"; cur=0x090 ;; esac
	for v in $cur 0x100; do
		printf '#define %s %s\n#include "%s"\nint x;\n' "$V" "$v" "$h" > "$OUT/v.c"
		if cc -fsyntax-only -I"$T/pub_include" -include udi.h \
		   -DUDI_VERSION=0x101 -DUDI_PHYSIO_VERSION=0x101 \
		   -DUDI_PCI_VERSION=0x101 \
		   "$OUT/v.c" >/dev/null 2>"$OUT/v.err"; then ok=1; else ok=0; fi
		case $v in
		0x100) [ $ok = 0 ] || why="$why accepts-0x100" ;;
		*) [ $ok = 1 ] || why="$why rejects-$v($(grep -m1 error "$OUT/v.err" | sed 's/.*error: //' | cut -c1-60))" ;;
		esac
	done
	# A meta with no library has no udiprops.txt and skips check 3:
	# udi_x_platform is a bus binding (attributes over udi_bridge, like
	# udi_pci.h) whose channel part is not implemented yet.
	p=$(dirname "$h")/udiprops.txt
	if [ -f "$p" ]; then
		grep -Eq "^provides[[:space:]]+$n[[:space:]]+$cur" "$p" || why="$why props-provides-not-$cur"
		grep -Eq '^release[[:space:]]+[0-9]+[[:space:]]+0\.9' "$p" || why="$why props-release-not-0.9"
	fi
	if [ -z "$why" ]; then echo "ok   $n"; else echo "FAIL $n:$why"; bad=1; fi
done
if [ -f "$R/tests/meta-layout.sh" ]; then
	sh "$R/tests/meta-layout.sh" "$OUT" || bad=1
fi
[ $bad = 0 ] && echo "meta-check: PASS" || echo "meta-check: FAIL"
exit $bad
