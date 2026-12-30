# Paz00 persistent RAM reader

The AC100 tree's Linux tegra20-paz00.dts and fs/pstore/ram.c and
ram_core.c supply the record sizes, order, ECC allocation, signature
and ring layout. The September probe reports a reserved 1 MiB region
with 16 bytes of parity per block. The UDI reader is read-only and
does not erase, repair, decompress or create records.

Require a stable, exclusive, read-only mapping at 0x0f000000/0x100000
with the Paz00 layout. Keep this reserved across warm boots and out
of image loading, general RAM allocation, DMA and scanout. Grant only
to a trusted log consumer. Logs may contain sensitive system data.
Do not enumerate a different layout at the same address.

Use the ramoops profile. GIO offsets are relative to the mapping.

| Zone | Offset | Size | Maximum data |
|---|---:|---:|---:|
| 15 crash records | i × 0x8000, i = 0..14 | 0x8000 | 29092 |
| Console | 0x78000 | 0x80000 | 466004 |
| Persistent messages | 0xf8000 | 0x8000 | 29092 |

Read exactly 12 bytes at a zone base for the little-endian signature
0x43474244, physical write index and valid byte count. Read 1..4096
bytes at base + 12 + logical offset for the oldest-to-newest payload.
The header is checked before each read. A corrupt or uninitialized
header, partial header request, or access beyond valid data fails.
Payload corruption is possible because parity is skipped.

The `make components` fixture checks a wrapped crash record, bounds,
write refusal and corrupt headers. Earlier model tests also covered
wrapped console and message rings.
