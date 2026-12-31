# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# host/minikernel/run-group.sh -- the part of run-qemu.sh that boots a drop-in
# group, groups/NAME, or a variant of it, NAME.VARIANT. Sourced, never returns.
# groups/README.md is the manual.
GROUP=${SET%%.*} VARIANT=
case $SET in *.*) VARIANT=${SET#*.} ;; esac
G=$HERE/groups/$GROUP
ARCH=${MK_ARCH:-x86_64}

die() { echo "$*" >&2; exit 2; }
field() { sed -n "s/#.*//; s/^$1[[:space:]]\{1,\}//p" "$G/coverage"; }
case " $(field archs) " in *" $ARCH "*) ;; *) die "group $GROUP does not support $ARCH" ;; esac
[ -z "$VARIANT" ] || case " $(field variants) $(field "variants-$ARCH") " in
  *" $VARIANT "*) ;; *) die "group $GROUP has no variant '$VARIANT'" ;; esac

# MK_ONLY selects the image that build.sh made for this group alone.
[ -z "$MK_ONLY" ] || [ "$MK_ONLY" = "$GROUP" ] || die "MK_ONLY=$MK_ONLY cannot run $SET"
IMAGE=$OUT/mk${MK_ONLY:++$MK_ONLY}.${IMAGE##*.}
[ "$(cat "$OUT/status${MK_ONLY:++$MK_ONLY}" 2>/dev/null)" = ok ] || "$HERE/build.sh"

OUT=$(cd "$OUT" && pwd)
IMAGE=$OUT/${IMAGE##*/}
RUN=$OUT/run-$SET
# Two runs of one boot take turns. A run starts with an empty directory, so
# that verify() cannot take an earlier run's output for its own.
if command -v flock >/dev/null 2>&1; then exec 8>"$RUN.lock"; flock 8; fi
rm -rf "$RUN"
mkdir "$RUN"
: > "$RUN/boot.log"
export TMPDIR="$RUN"			# for snapshot=on
rc=0

# ---- helpers for run.sh ----
fail() { echo "FAIL: $*"; rc=1; }
# disk <tag> [sectors]: $RUN/disk<tag>.img in the pattern of disk_image.py
disk() { python3 -I "$HERE/disk_image.py" make "$RUN/disk$1.img" "$1" "${2:-2048}"; }
# keep <file>: unchanged <file> later compares it with this copy
keep() { cp "$1" "$1.orig"; }
unchanged() { cmp "$1.orig" "$1" || fail "$1 changed"; }
# pattern <seed> <bytes>: the stream of mk_pattern() on standard output
pattern() { python3 -I "$HERE/drive_group.py" pattern "$1" "$2"; }
# want <regex> <text>: at least one line of the log matches
want() { grep -Eq "$1" "$RUN/log" || fail "no $2"; }
# reject <regex> <text>: none does
reject() { ! grep -Eq "$1" "$RUN/log" || fail "unexpected $2"; }
# count <regex> <n> <text>
count() {
  n=$(grep -Ec "$1" "$RUN/log" || true)
  [ "$n" = "$2" ] || fail "$n of $2 $3"
}
# bindings <shortname> <n>: from the guest's mk_udi_report()
bindings() { count "^udi: bound $1 +#[0-9]+" "$2" "expected bindings for $1"; }
# result <passed>: the guest's final count. Every verify() must call it.
result() {
  checked=1
  want "^MK GROUP RESULT: $1 passed, $GUEST_FAILS failed\$" "result of $1 passed, $GUEST_FAILS failed"
}

# ---- run.sh sets these before or in prepare() ----
DEV=			# QEMU devices, split at blanks
DRIVE=			# "drive.py": its drive(guest) runs alongside the guest
LOG=board		# "pci" frees the UART of a virt board: its device is then
			# the one of DEV's -serial. kernel/console.c finds the card.
GUEST_FAILS=0		# checks that must fail in the guest, for a negative variant
BOOT=			# QEMU arguments instead of -kernel, for a boot from firmware
prepare() { :; }
verify() { fail "run.sh defines no verify()"; }
checked=
. "$G/run.sh"
prepare

case $LOG:$MACHINE in
  board:*) CONSOLE="-serial chardev:console" ;;
  pci:virt*) CONSOLE="-device pci-serial,bus=pcie.0,addr=1f.0,chardev=console" ;;
  *) die "LOG=$LOG does not work on $MACHINE" ;;
esac

set -- "$QEMU" -M "$MACHINE" -m 256M -display none -no-reboot
FW="-fw_cfg name=opt/org.udi-x/group,string=$GROUP"
[ -z "$VARIANT" ] || FW="$FW -fw_cfg name=opt/org.udi-x/variant,string=$VARIANT"
# shellcheck disable=SC2086
set -- "$@" $OPTIONS -net none $FW $DEV $CONSOLE $BOOT
[ -n "$BOOT" ] || set -- "$@" -kernel "$IMAGE"
QRC=0
# From $RUN, because the full path can be too long for a Unix socket.
(
  cd "$RUN"
  if [ -n "$DRIVE" ]; then
    timeout "${MK_TIMEOUT:-120}" python3 -I "$HERE/drive_group.py" run "$G/$DRIVE" "$RUN" "$VARIANT" "$@"
  else
    timeout "${MK_TIMEOUT:-120}" "$@" -chardev file,id=console,path=boot.log
  fi
) || QRC=$?
cat "$RUN/boot.log"
tr -d '\r' < "$RUN/boot.log" > "$RUN/log"
[ -s "$RUN/log" ] || fail "no guest log"

# The exit status. mk_exit(1) differs per machine, and PSCI has none to give.
status=0 expected=$SUCCESS
if [ "$GUEST_FAILS" != 0 ]; then
  status=1
  case $ARCH in x86_64) expected=3 ;; rv64) expected=1 ;; esac
fi
[ "$QRC" = "$expected" ] || fail "QEMU exit $QRC (expected $expected)"
[ "$ARCH" != arm64 ] || [ "$(tail -n 1 "$RUN/log")" = "MK EXIT: $status" ] ||
  fail "missing Arm64 exit status $status"
count '^FAIL' "$GUEST_FAILS" "expected guest failures"
want "^mk: group $GROUP${VARIANT:+, variant $VARIANT}\$" "group selection in the guest"
verify
[ -n "$checked" ] || fail "verify() did not check the result"
[ "$rc" = 0 ] && echo "RUN-QEMU $SET: PASS" || echo "RUN-QEMU $SET: FAIL"
exit "$rc"
