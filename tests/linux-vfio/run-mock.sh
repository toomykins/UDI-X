#!/bin/sh
# Copyright (c) 2026 the UDI-X port authors.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
# IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
# WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
# INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
# STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
# IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# tests/linux-vfio/run-mock.sh -- test plan (a): the linux-vfio env with
# the mock VFIO backend, no device and no root.
#
#   1. builds the three profiles for x86_64 and two for i686,
#      checking that only the driver's init symbol is exported.
#   2. frames: 200 frames each way of every length, contents compared,
#      then the leak check (heap and DMA use flat over 2 x 2048 frames),
#      under INTx (with VFIO's mask-on-delivery), MSI-style edges, no
#      interrupt (polled ISR), and BAR access by pread/pwrite instead of
#      mmap; every run must see no bad bus address, no DMA without bus
#      master and no undecoded access at the device;
#   3. TAP: in a user+network namespace (`unshare -rn', no root), ping
#      through udi0 -> net mapper -> driver -> device model -> a
#      responder on the model's wire, and back.
#
# Usage: tests/linux-vfio/run-mock.sh [quick]   (quick: 500-frame leak check)
set -u
R=$(cd "$(dirname "$0")/../.." && pwd)
E=$R/udiref-2001-09-30/env/linux-vfio
LEAK=2048
[ "${1:-}" = quick ] && LEAK=500
pass=0; fail=0
ok()  { pass=$((pass + 1)); echo "PASS $*"; }
bad() { fail=$((fail + 1)); echo "FAIL $*"; }

mkdir -p "$R/build"
for c in x86_64:nic x86_64:ne2k i686:ne2k x86_64:rtl8168 i686:rtl8168; do
  t=${c%:*}; p=${c#*:}
  if "$E/build.sh" "$t" "$p" > "$R/build/lvx-build-$t-$p.log" 2>&1; then
    o=$R/build/lvx-$t-$p
    driver=$p
    [ "$p" = nic ] && driver=shrkudi
    exports=$(nm -g --defined-only "$o/obj/drv_$driver.o" | awk '{print $NF}')
    if [ -n "${LVX_OBJECT_BUILD:-}" ] &&
       ! (cd "$o/source" && sha256sum -c --quiet "$o/build-ids.txt"); then
      bad "build $t/$p: driver or metalanguage objects differ from upstream build"
    elif [ "$exports" = "${driver}_init_info" ]; then
      ok "build $t/$p (exported $exports)"
    else
      bad "build $t/$p: unexpected driver exports: $exports"
    fi
  else
    bad "build $t/$p (see build/lvx-build-$t-$p.log)"
  fi
done

frames() {  # <tgt> <prof> <model> <label> [env...]
  t=$1; p=$2; m=$3; l=$4; shift 4
  b=$R/build/lvx-$t-$p/udi-lvx
  [ -x "$b" ] || { bad "frames $t/$m $l: no binary"; return; }
  log=$R/build/lvx-frames-$t-$m-$l.log
  if env "$@" LVX_LEAK_FRAMES=$LEAK timeout 600 "$b" --mock "$m" --frames 200 > "$log" 2>&1; then
    ok "frames $t/$m $l: $(grep -h '^frames: rx' "$log" | cut -d' ' -f2-), $(grep -h '^irq:' "$log")"
  else
    bad "frames $t/$m $l (see $log)"; grep -E '^frames|^mock|FAIL|grew' "$log" | head -5
  fi
}
frames x86_64 nic  tulip intx
frames x86_64 nic  tulip msi    LVX_MOCK_IRQ=msi
frames x86_64 nic  tulip polled LVX_MOCK_IRQ=none
frames x86_64 nic  tulip nommap LVX_MOCK_NOMMAP=1
frames x86_64 ne2k ne2k  intx
frames x86_64 ne2k ne2k  polled LVX_MOCK_IRQ=none
frames i686   ne2k ne2k  intx
frames i686   ne2k ne2k  msi    LVX_MOCK_IRQ=msi
frames x86_64 rtl8168 rtl8168 intx
frames x86_64 rtl8168 rtl8168 msi    LVX_MOCK_IRQ=msi
frames x86_64 rtl8168 rtl8168 polled LVX_MOCK_IRQ=none
frames i686   rtl8168 rtl8168 intx

# udi_rtl8168 built for MAC loopback (-DRT_LOOPBACK=1), the build the
# silicon test uses (scripts/laddy-rtl8168-vfio.sh): --loopback on the
# model's MAC loopback
o=$R/build/lvx-x86_64-rtl8168-loop
# INTx and MSI: under MSI a handler that leaves an event pending never
# gets another message (found on the RTL8168H); the model's loopback
# lands RX right after the ISR read, and --loopback fails when frames
# only come back on the driver's tick (> 100 ms)
if LVX_OUT=$o RTL8168_DEFS=-DRT_LOOPBACK=1 "$E/build.sh" x86_64 rtl8168 > "$R/build/lvx-build-rtl8168-loop.log" 2>&1; then
  for k in intx msi; do
    l=$R/build/lvx-loopback-rtl8168-$k.log
    if LVX_MOCK_IRQ=$k timeout 300 "$o/udi-lvx" --mock rtl8168 --loopback 1000 > "$l" 2>&1; then
      ok "loopback x86_64/rtl8168 $k: $(grep -h '^loopback:' "$l" | tr '\n' ' ')"
    else
      bad "loopback x86_64/rtl8168 $k (see build/lvx-loopback-rtl8168-$k.log)"
      grep -E '^loopback|^irq|udi-lvx' "$l" | head -6
    fi
  done
else
  bad "build x86_64/rtl8168 loopback (see build/lvx-build-rtl8168-loop.log)"
fi

tap_ping() {  # <tgt> <prof> <model>
  t=$1; p=$2; m=$3
  b=$R/build/lvx-$t-$p/udi-lvx
  log=$R/build/lvx-tap-$t-$m.log
  if ! unshare -rn true 2>/dev/null; then
    echo "SKIP tap $t/$m: no unprivileged user+network namespaces"; return
  fi
  out=$(unshare -rn sh -c "
    ip link set lo up
    '$b' --mock $m --tap udi0 --responder 10.9.9.2 --seconds 20 > '$log' 2>&1 &
    pid=\$!
    for i in \$(seq 100); do ip link show udi0 >/dev/null 2>&1 && break; sleep 0.1; done
    ip addr add 10.9.9.1/24 dev udi0 && ip link set udi0 up || exit 1
    ping -c 10 -i 0.2 -W 2 10.9.9.2 | tail -2 | head -1
    ping -c 5 -s 1472 -M do -i 0.2 -W 2 10.9.9.2 | tail -2 | head -1
    kill -INT \$pid; wait \$pid" 2>&1)
  if echo "$out" | grep -q '^10 packets transmitted, 10 received' &&
     echo "$out" | grep -q '^5 packets transmitted, 5 received' &&
     grep -q 'bad bus 0, DMA w/o master 0, undecoded 0' "$log" &&
     grep -q 'udi-lvx: exit 0' "$log"; then
    ok "tap $t/$m: ping 10/10 (56 B) and 5/5 (1472 B, DF) through udi0; $(grep '^tap:' "$log")"
  else
    bad "tap $t/$m (see $log)"; echo "$out" | sed 's/^/  /'
  fi
}
tap_ping x86_64 nic  tulip
tap_ping x86_64 ne2k ne2k
tap_ping i686   ne2k ne2k
tap_ping x86_64 rtl8168 rtl8168

echo "linux-vfio mock: $pass passed, $fail failed"
[ $fail = 0 ]
