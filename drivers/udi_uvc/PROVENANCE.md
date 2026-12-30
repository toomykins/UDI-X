# udi_uvc: provenance

`drivers/udi_uvc` is a UDI 1.01 port of OpenBSD's uvideo(4) USB Video
Class driver. It is ported code (ISC licence, kept in `uvc.c`), as the
task allowed (OpenBSD `uvideo.c` was the preferred port source).

## Source

- Upstream: OpenBSD `src`, `sys/dev/usb`, fetched 2026-12-14 from the
  `openbsd/src` GitHub mirror, branch master
  (raw.githubusercontent.com/openbsd/src/master/sys/dev/usb/...).
- Files used, with their RCS ids as fetched:
  - `uvideo.c`: `$OpenBSD: uvideo.c,v 1.270 2026/12/10 10:28:01 mglocker Exp $`
  - `uvideo.h`: the UVC constants, the probe/commit layout and the
    `uvideo_ctrls[]` control table.
- Licence: ISC (Copyright (c) 2008 Robert Nagy, Marcus Glocker).
- Specification: USB Video Class 1.1 (Class Definitions for Video Devices,
  Uncompressed Payload, MJPEG Payload). No Linux code was read. The host
  test model was written separately
  from the specs; only its interface header was read for the test main.

## What was ported, and where it went

| OpenBSD | udi_uvc | Notes |
|---|---|---|
| `uvideo_vc_parse_desc`, `_header`, `_pu` | `parse_desc` (VC part) | One walk over the configuration from udi_usbdi's bind_ack. The VC interface is found as the one whose VC_HEADER lists our VS interface in baInterfaceNr. probe length 26 / 34 by bcdUVC as in `_header`. Only the first PU is kept. |
| `uvideo_vs_parse_desc_format_uncompressed`, `_mjpeg`, `uvideo_vs_parse_desc_frame` | `parse_desc` (VS part) | Formats and frames flattened into "modes" (format x frame size). FourCC from the GUID's first 4 bytes, YUY2 reported as YUYV. Frame-based and H.264 formats are not ported. |
| `uvideo_vc_parse_max_packet_size`, `uvideo_vs_parse_desc_alt` | `parse_desc` (alts) | Alt table; the choice of alt by bandwidth moved into udi_usbd (`INTFC_SELECT_ALT`), as in `uvideo_vs_set_alt` (smallest payload >= dwMaxPayloadTransferSize). |
| `uvideo_vs_negotiation` (and the closest discrete interval search) | `job_step` S_PROBE_SET .. S_ALT, `pick_interval` | Asynchronous: SET_CUR PROBE, GET_CUR PROBE, check format/frame, uncompressed dwMaxVideoFrameSize overridden, MJPEG 0 fixed from the frame descriptor, SET_CUR COMMIT. Quirks (bmHint format index) not ported. |
| `uvideo_vs_decode_stream_header` | `proc_run`, `frame_start`, `frame_end`, `deliver` | Header length/flags/FID/EOF/ERR checks as upstream. Changed: a frame ended by an FID toggle without EOF is delivered (flagged ERROR if short) instead of dropped; payloads after EOF with the old FID are ignored until it toggles; a lost isochronous packet marks the frame ERROR; PTS of the first header is kept. |
| `uvideo_ctrls[]`, `uvideo_vc_get_ctrl` / `_set_ctrl` | `uvc_ctrls[]`, `job_step` (J_CTRL) | PU controls only, mapped to UDI_X_VIDEO_CTRL_* ids. |

New (no upstream counterpart): the UDI structure (usbdi client, udi_x_video
provider, job queue for class requests, isochronous transfers with packet
records, payload staging into UDI buffers, teardown). Not ported: bulk
streaming, still images, the iSight/Ricoh firmware loaders, mmap/read
interfaces (V4L2), the extension-unit controls.
