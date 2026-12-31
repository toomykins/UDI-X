# Provenance: block queue headers of sDDF

- Upstream: https://github.com/au-ts/sddf, the seL4 Device Driver Framework (sDDF)
- Commit: `650ace5dba984f5d9c7dd1a005648ff7b40655f7`, which is release 0.7.0 (2026-08-19)
- Licence: BSD-2-Clause. Each header has its notice, and the text is in
  [`LICENSES/BSD-2-Clause.txt`](LICENSES/BSD-2-Clause.txt).
- The files are at the same paths as upstream and unchanged.

SHA-256:

```
3aedabc2618dd11c18747e1ccc680b2841b4aa414de661ae9dc1d4602c0b93f0  LICENSES/BSD-2-Clause.txt
29efc411976e12202e197b79146d57ebad886d81df36784497a4d464b13f3220  include/sddf/blk/queue.h
62ddbd179a695e01eae35c73b60489b480d5b0245028d3b4c52768f27df109e8  include/sddf/blk/storage_info.h
3bdb9998dbaf67e25dc185ea299f5199f83eccace00147c989fcd7a8a2788761  include/sddf/util/fence.h
```

The three headers were the same on sDDF's main branch at
`94cdb7e3e61b050a87eefc98da912d5a6ee4c5c2` (2026-12-09).

`fence.h` includes `os/sddf.h`, which sDDF has once for each operating system. We do not
copy it. [Ours](../../host/microkit/mapper/os/sddf.h) only includes `microkit.h`.

Only [`host/microkit`](../../host/microkit/README.md) uses these headers.
