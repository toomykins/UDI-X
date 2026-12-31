#!/bin/sh
# tests/meta-layout.sh <outdir> -- build and run tests/meta-layout.c for
# every project meta library (called by tests/meta-check.sh).  The size
# table pairs every <PFX>_<X>_CB_NUM in the header with <pfx>_<x>_cb_t
# (the naming rule of META_CATALOGUE.md 1.11).
#
# Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
set -u
R=$(cd "$(dirname "$0")/.." && pwd)
T=$R/udiref-2001-09-30
OUT=${1:-$R/build/meta-check}
mkdir -p "$OUT"
bad=0
for c in "$T"/meta/*/udi_x_*.c "$T/meta/usbhc/udi_usbhc.c" "$T/meta/usbdi/udi_usbdi.c"; do
	[ -f "$c" ] || continue
	n=$(basename "$c" .c)
	h=$(dirname "$c")/$n.h
	V=$(echo "$n" | sed 's/^udi_//' | tr a-z A-Z); V=UDI_${V}_VERSION
	cur=$(sed -n "s/^#define[[:space:]]*${V}_CURRENT[[:space:]]*\(0x[0-9a-fA-F]*\).*/\1/p" "$h")
	g=$OUT/$n-gen.c
	{
		echo "#define UDI_VERSION 0x101"
		echo "#define $V $cur"
		echo "#include <udi.h>"
		echo "#include \"$h\""
		echo "extern udi_mei_init_t ml_meta_info;"
		echo "extern const udi_x_ret_entry_t ${n}_ret_tbl[] __attribute__((weak));"
		echo "const char *ml_meta_name = \"$n\";"
		echo "const void *ml_vecs_p;"
		echo "const void *ml_ret_p;"
		echo "__attribute__((constructor)) static void ml_init(void) {"
		echo "	ml_vecs_p = (const void *)ml_meta_info.ops_vec_template_list;"
		echo "	ml_ret_p = (const void *)${n}_ret_tbl; }"
		echo "struct ml_cb { int num; unsigned long vis_size; const char *name; };"
		echo "const struct ml_cb ml_cbs[] = {"
		for m in $(grep -o '^#define [A-Z_0-9]*_CB_NUM' "$h" | awk '{print $2}'); do
			t=$(echo "$m" | sed 's/_CB_NUM$//' | tr A-Z a-z)_cb_t
			echo "	{ $m, sizeof($t) - sizeof(udi_cb_t), \"$t\" },"
		done
		echo "	{ 0, 0, 0 } };"
		echo "void udi_mei_call(udi_cb_t *g, udi_mei_init_t *m, udi_index_t a, udi_index_t b, ...) { (void)g; (void)m; (void)a; (void)b; }"
	} > "$g"
	F="-O0 -w -I$T/pub_include -I$(dirname "$c") -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101"
	if cc $F -c -o "$OUT/$n-gen.o" "$g" 2>"$OUT/$n.err" &&
	   cc $F -D$V=$cur -Dudi_meta_info=ml_meta_info -c -o "$OUT/$n-meta.o" "$c" 2>>"$OUT/$n.err" &&
	   cc -O0 -w -c -o "$OUT/main.o" "$R/tests/meta-layout.c" 2>>"$OUT/$n.err" &&
	   cc -o "$OUT/$n-check" "$OUT/main.o" "$OUT/$n-gen.o" "$OUT/$n-meta.o" 2>>"$OUT/$n.err"; then
		"$OUT/$n-check" > "$OUT/$n.layout" 2>&1 || bad=1
		grep -v '^op ' "$OUT/$n.layout"
	else
		echo "FAIL $n: build ($(head -3 "$OUT/$n.err" | tr '\n' ' ' | cut -c1-200))"
		bad=1
	fi
done
exit $bad
