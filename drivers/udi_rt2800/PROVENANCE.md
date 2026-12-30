# drivers/udi_rt2800: provenance

## Upstream

| | |
|---|---|
| Project | OpenBSD `src` |
| Files | `sys/dev/ic/rt2860.c` rev 1.104 (2024/09/20 jsg), `sys/dev/ic/rt2860reg.h` rev 1.35 (2018/10/02 kevlo); read for reference: `sys/dev/ic/rt2860var.h` rev 1.26, `sys/dev/pci/if_ral_pci.c` rev 1.29 |
| Fetched | 2026-12-14, from the GitHub mirror `openbsd/src`, branch `master` (raw files; the `$OpenBSD$` IDs above identify them) |
| Licence | ISC, Copyright (c) 2007-2010 Damien Bergamini (kept in both files) |
| Linux code | none. Linux `rt2800lib`/`rt2800pci` (GPL-2.0) was not used. |

Our additions are under the same ISC terms in `rt2800.c` (a port keeps
the upstream licence), with "Copyright (c) 2026 the UDI-X port
authors" added.  `udiprops.txt` is ours.

## What was taken

`rt2860reg.h`: the register and bit definitions, the descriptor bit
definitions, `RT2860_DEF_MAC`, `RT2860_DEF_BBP`, `RT2860_RF2850` (the
RF R1-R4 table), and the EEPROM map, mechanically extracted (see the
file's header for what was left out).

`rt2800.c`, function by function (OpenBSD name -> where):

| OpenBSD | Here |
|---|---|
| `rt2860_attach` (NIC wait, MAC version) | `probe_step` |
| `rt2860_eeprom_read_2` | `ee_list` (a PIO trans list) |
| `rt2860_read_eeprom` | `eeprom_parse` (eFUSE and RT3071+ parts dropped) |
| `rt2860_init` | `radio_on_step` steps 0-10 |
| `rt2860_load_microcode` | `radio_on_step` 0-2, `fw_list` |
| `rt2860_bbp_init` | `radio_on_step` 4-5 |
| `rt2860_txrx_enable` | `radio_on_step` 9, `rx_filter` |
| `rt2860_stop` | `radio_off_step`, `shutdown_step` |
| `rt2860_mcu_cmd`, `_mcu_bbp_write/_read`, `rt2860_rf_write` | `s_mcu`, `s_mcu_wait`, `s_bbp_w`, `s_bbp_r`, `s_rf` |
| `rt2860_set_chan`, `_select_chan_group`, `_switch_chan` | `s_switch_chan`, `s_select_chan_group` |
| `rt2860_tx` | `tx_put` |
| `rt2860_tx_intr`, `_drain_stats_fifo` | `tx_reclaim`, `tx_status` |
| `rt2860_rx_intr`, `_maxrssi_chain`, `_rssi2dbm` | `rx_next`, `rx_buf_done`, `rssi2dbm` |
| `rt2860_intr` | `isr_list` + `rt_intr_event_ind` |
| `rt2860_set_key`, `_delete_key` | `s_key_set`, `client_op` KEY_DEL |
| `rt2860_newassoc` / `_node_leave` (WCID table only) | `client_op` STA_ADD / STA_DEL |
| `rt2860_updateslot`, `_set_txpreamble`, `_set_basicrates`, `_updateprot`, `_updateedca`, `_enable_mrr` | `client_op` SET_BSS / SET_EDCA, `s_prot`, `s_edca`, `radio_on_step` 9 |
| `rt2860_setup_beacon`, `_enable_tsf_sync` | `client_op` BEACON, `s_tsf` |

## What changed, and why

- **No 802.11 state in the driver.**  `rt2860_newstate`, AMRR, scanning
  (the GP timer), node handling, net80211 crypto glue, radiotap/BPF,
  ioctl and the watchdog are gone: they belong to the client of
  `udi_x_wlan` (WLAN_DESIGN.md).  What net80211 told the driver
  (channel, BSSID, slot, preamble, basic rates, protection, EDCA, keys,
  beacon, TSF mode) arrives as `udi_x_wlan` control ops.
- **No blocking.**  Every `DELAY()` of 1 ms is a WAIT (a UDI timer);
  `DELAY(200)` between RF writes became 1 ms; busy-wait loops are POLLs
  in the register-script engine (from `drivers/udi_atl1e`, ours).  The
  MCU BBP access's `DELAY(1000)` became a poll of the agent's KICK bit.
  `rt2860_mcu_cmd(..., wait=1)` cannot search the four CID slots from a
  script: it waits for the mailbox to be taken and 1 ms, reads CID and
  STATUS (logged nowhere yet) and clears them.
- **DMA in 4 KiB grants**: 32-entry TX rings and RX
  ring (OpenBSD 64 / 128), 16 TX slots and 32 RX buffers of 2 KiB.  A
  TX frame is copied whole after its TXWI into one segment (OpenBSD:
  TXWI + header, then the mbuf's segments); the RX buffer is copied out
  and the descriptor handed back at once (OpenBSD swaps mbufs).  RX
  descriptors are re-armed with SDL0 = buffer size, not only DDONE
  cleared (robust whether or not the chip writes a length into SDL0).
- **Frames are the client's.**  OpenBSD writes the Duration field and
  picks the queue/rate; here the client does (`udi_x_wlan` TX fields).
  On receive the Protected bit is left as received (OpenBSD clears it
  for net80211) and `UDI_X_WLAN_RX_DECRYPTED` is set instead.
- **TX status per frame**: the TXWI packet ID is a 1..15 tag per frame
  (OpenBSD stores MCS + 1 and only counts per WCID); a frame's ack waits
  for its status FIFO entry, or 250 ms.
- **Hardware TX encryption** (TXD WIV clear, TXWI WCID = the station
  slot) only when the client asks (`UDI_X_WLAN_TX_HWCRYPT`); every
  other frame goes with WIV set and WCID 0xFF.
- **TKIP Michael keys**: `udi_x_wlan` defines key[16..23] as the key for
  frames this station sends; OpenBSD swaps net80211's halves by
  operating mode to get the same layout.
- **WEP IV**: from the client's `seq[]` (OpenBSD: `arc4random()` with
  the weak-IV skip; the client must do that skip now).
- **PCI command register**: the driver sets memory space and bus master
  itself (OpenBSD's PCI attach code does it).
- **Radio off**: also stops the WPDMA engines (OpenBSD leaves them on)
  and waits for the MCU to take the LED command before the next radio
  on resets it (the independent model flagged a command issued while
  that one was still pending; see WLAN_STATUS.md).
- **Not ported**: RT3071 and later (eFUSE, RF CSR, RT3090/RT3290/RT5390
  RF/BBP init): refused at bind.  `rt2860_calib` (TSSI temperature
  compensation), the 40 MHz power tables, 802.11n (OpenBSD's rt2860 has
  none either), power save (`ADVANCED_PS` is set from the MAC version
  because the PCI id is not at hand), the hardware radio switch GPIO.

## Firmware

`rt2860.bin` (8192 bytes, SHA-256
`67d5e8b32293cc2f31f67ebb112d4dabf1e23019a11c517036ba42cb48e4159c`) from
linux-firmware, under its `LICENCE.ralink-firmware.txt`.  Supply it separately
and verify the hash.  The driver asks its client for it by name (`udi_x_wlan` fw_req);
the host must register the file with its WLAN client before startup.
OpenBSD names the same image `ral-rt2860`.
