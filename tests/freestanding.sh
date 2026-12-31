#!/bin/sh
# tests/freestanding.sh -- freestanding builds of every driver, project
# metalanguage and portable mapper, using C90, -pedantic, -Wall, -Wextra,
# -ffreestanding, -fno-builtin and -nostdinc.
#
#   tests/freestanding.sh [x86_64|i686|arm64|rv64|arm ...]   (default: all five)
#
# x86_64, i686 and arm64 compile the full collection. rv64 and arm cover a
# subset. Set UDI_HOST_BUILD to include a downstream host's NIC build.
#
# UDI_ONLY="udi_a udi_b" checks only these driver packages, and no metalanguage,
# mapper or host build. It says so in each line and is no substitute for the
# full check.
#
# Prints one line per arch:  PASS freestanding-<arch> (N units, 0 warnings)
# or FAIL ... with the offending lines in build/freestanding/<arch>.log.
# Exit status 1 if any arch fails.  A missing cross compiler is SKIP.
#
# Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
set -u
R=$(cd "$(dirname "$0")/.." && pwd)
T=$R/udiref-2001-09-30
OUT=$R/build/freestanding
mkdir -p "$OUT"
ARCHS=${*:-"x86_64 i686 arm64 rv64 arm"}

# every project meta directory (headers for the drivers)
METAINC=
for d in "$T"/meta/*/; do METAINC="$METAINC -I$d"; done

units_all() {
	for d in "$R"/drivers/*/; do
		[ -f "$d/udiprops.txt" ] || continue
		echo "drv:$d"
		if [ "${UDI_VARIANTS:-0}" = 1 ]; then
			for variant in "$d"*.txt; do
				[ "$variant" = "${d}udiprops.txt" ] || echo "variant:$variant"
			done
		fi
	done
	for c in "$T"/meta/*/udi_x_*.c "$T"/meta/usbhc/udi_usbhc.c \
		 "$T"/meta/usbdi/udi_usbdi.c; do
		[ -f "$c" ] && echo "meta:$c"
	done
	echo "src:$T/mapper/common/platform/fdt.c"
	echo "src:$T/mapper/common/platform/plat_dt.c"
	echo "src:$T/mapper/common/platform/plat_fb.c"
	echo "src:$R/drivers/common/isadma/isadma.c"	# helper, in no manifest
}
units_dt() {
	for d in udi_uart16550 udi_vioblk udi_viogpu udi_vioinput udi_vionet \
		 udi_viorng udi_vioscsi udi_vioserial; do
		echo "drv:$R/drivers/$d/"
	done
	for m in serial input blk display; do
		for c in "$T"/meta/$m/udi_x_*.c; do [ -f "$c" ] && echo "meta:$c"; done
	done
	echo "src:$T/mapper/common/platform/fdt.c"
	echo "src:$T/mapper/common/platform/plat_dt.c"
	echo "src:$T/mapper/common/platform/plat_fb.c"
}

# UDI_ONLY: the listed driver packages alone
only=
for d in ${UDI_ONLY:-}; do
	if [ ! -f "$R/drivers/$d/udiprops.txt" ]; then
		echo "FAIL freestanding (UDI_ONLY: no package drivers/$d)"
		exit 1
	fi
	only="$only $d"
done
units() {
	$U | while read -r u; do
		if [ -n "$only" ]; then
			case $u in drv:*|variant:*) ;; *) continue ;; esac
			p=${u#*:}
			case " $only " in *" $(basename "${p%/*}") "*) ;; *) continue ;; esac
		fi
		echo "$u"
	done
}

rc=0
for a in $ARCHS; do
	case $a in
	x86_64) CC=gcc AF="-m64"; U=units_all ;;
	i686)	CC=gcc AF="-m32 -march=i686"; U=units_all ;;
	arm64)	CC=aarch64-linux-gnu-gcc
		AF="-march=armv8-a -mgeneral-regs-only -mstrict-align -mno-outline-atomics"
		U=units_all ;;
	rv64)	CC=riscv64-unknown-elf-gcc
		AF="-march=rv64imac -mabi=lp64 -mcmodel=medany"; U=units_dt ;;
	arm)	CC=arm-none-eabi-gcc AF="-mcpu=cortex-a7"; U=units_dt ;;
	*)	echo "FAIL freestanding-$a (unknown arch)"; rc=1; continue ;;
	esac
	if ! command -v $CC >/dev/null 2>&1; then
		echo "SKIP freestanding-$a ($CC not installed)"
		continue
	fi
	log=$OUT/$a.log; : > "$log"
	ISYS=$($CC -print-file-name=include)
	F="-std=c90 -pedantic -Wall -Wextra -O2 -ffreestanding -fno-builtin -nostdinc -isystem $ISYS -fno-common $AF -I$T/pub_include $METAINC"
	n=0 bad=0
	for u in $(units); do
		kind=${u%%:*} p=${u#*:}
		case $kind in
		drv|variant)
			manifest="${p}udiprops.txt"
			if [ "$kind" = variant ]; then manifest=$p; p=$(dirname "$p")/; fi
			defs=$(sed -n 's/#.*//; s/^compile_options //p' "$manifest")
			srcs=$(sed -n 's/#.*//; s/^source_files//p' "$manifest" |
			       tr ' \t' '\n\n' | grep '\.c$')
			# a -I for every other directory source_files names
			# (as udibuild does: drivers/usbnet, drivers/virtio)
			inc=$(sed -n 's/#.*//; s/^source_files//p' "$manifest" |
			      tr ' \t' '\n\n' | grep / | sed 's#/[^/]*$##' |
			      sort -u | sed "s#^#-I$p#")
			for s in $srcs; do
				$CC $F $defs -I"$p" $inc -c -o "$OUT/$a.o" "$p/$s" >>"$log" 2>&1 ||
					{ echo "ERROR $p$s" >>"$log"; bad=$((bad+1)); }
				n=$((n+1))
			done ;;
		meta)	$CC $F -I"$(dirname "$p")" -c -o "$OUT/$a.o" "$p" >>"$log" 2>&1 ||
				{ echo "ERROR $p" >>"$log"; bad=$((bad+1)); }
			n=$((n+1)) ;;
		src)	$CC $F -DUDI_VERSION=0x101 -I"$(dirname "$p")" -I$T/meta/platform -c -o "$OUT/$a.o" "$p" >>"$log" 2>&1 ||
				{ echo "ERROR $p" >>"$log"; bad=$((bad+1)); }
			n=$((n+1)) ;;
		esac
	done
	case ${UDI_HOST_BUILD:+${only:-$a}} in
	x86_64|i686|rv64)
		if UDI_OUT=$OUT/env-$a sh "$UDI_HOST_BUILD" $a nic >>"$log" 2>&1; then
			n=$((n+1))
		else
			echo "ERROR $UDI_HOST_BUILD $a nic" >>"$log"; bad=$((bad+1))
		fi ;;
	esac
	part=
	[ -z "$only" ] || part=", FILTERED by UDI_ONLY to$only"
	if [ $n = 0 ]; then
		echo "SKIP freestanding-$a (this architecture has none of the packages$part)"
		continue
	fi
	w=$(grep -c 'warning:' "$log")
	if [ $bad = 0 ] && [ $w = 0 ]; then
		echo "PASS freestanding-$a ($n units, 0 warnings$part)"
	else
		echo "FAIL freestanding-$a ($n units, $bad errors, $w warnings$part; $log)"
		rc=1
	fi
done
exit $rc
