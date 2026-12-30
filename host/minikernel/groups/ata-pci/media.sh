# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The three images of ata-pci and ahci-cf, sourced by their run.sh.
#
# blkdebug fails one read and one write, but not before the guest has flushed
# the card (state 2).
CF=driver=raw,file.driver=blkdebug,file.image.driver=file,file.image.filename=cf.img
CF=$CF,file.set-state.0.event=flush_to_disk,file.set-state.0.state=1,file.set-state.0.new_state=2
CF=$CF,file.inject-error.0.event=read_aio,file.inject-error.0.state=2
CF=$CF,file.inject-error.0.sector=1600,file.inject-error.0.once=on
CF=$CF,file.inject-error.1.event=write_aio,file.inject-error.1.state=2
CF=$CF,file.inject-error.1.sector=1700,file.inject-error.1.once=on
MEDIA="-drive if=none,id=cf,$CF -drive if=none,id=disk,format=raw,file=disk.img"
MEDIA="$MEDIA -drive if=none,id=cd,format=raw,readonly=on,file=cd.img"
CFDEV=ide-cf,id=cf0,drive=cf,werror=report,rerror=report

prepare() {
  # seeds and sizes as in test.c
  pattern 1 $((2003 * 512)) > "$RUN/cf.img"
  pattern 2 $((3001 * 512)) > "$RUN/disk.img"
  pattern 3 $((517 * 2048)) > "$RUN/cd.img"
  if [ "$VARIANT" = badimage ]; then
    printf '\377' | dd of="$RUN/cf.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc 2>/dev/null
  fi
  for f in cf disk cd; do keep "$RUN/$f.img"; done
}
