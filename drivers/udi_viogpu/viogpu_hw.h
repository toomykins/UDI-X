/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The virtio GPU device's 2D subset (OASIS VIRTIO 1.2 section 5.7), as byte
 * offsets into little-endian structures. */
#ifndef VIOGPU_HW_H
#define VIOGPU_HW_H

#define VIOGPU_CONTROLQ			0

/* device configuration (5.7.4) */
#define VIOGPU_CFG_NUM_SCANOUTS		8
#define VIOGPU_MAX_SCANOUTS		16

/* control header, first in every request and response (5.7.6.7) */
#define VIOGPU_HDR_TYPE			0
#define VIOGPU_HDR_FLAGS		4
#define VIOGPU_HDR_FENCE_LO		8
#define VIOGPU_HDR_FENCE_HI		12
#define VIOGPU_HDR_LEN			24	/* then ctx_id, ring_idx: 0 */
#define VIOGPU_FLAG_FENCE		0x01

/* struct virtio_gpu_rect: le32 x, y, width, height */
#define VIOGPU_RECT_LEN			16

/* requests (5.7.6.8); the length includes the header */
#define VIOGPU_GET_DISPLAY_INFO		0x0100	/* header only */

#define VIOGPU_RESOURCE_CREATE_2D	0x0101	/* id, format, width, height */
#define VIOGPU_CREATE_ID		24
#define VIOGPU_CREATE_FORMAT		28
#define VIOGPU_CREATE_WIDTH		32
#define VIOGPU_CREATE_HEIGHT		36
#define VIOGPU_CREATE_LEN		40

#define VIOGPU_SET_SCANOUT		0x0103	/* rect, scanout, resource */
#define VIOGPU_SCANOUT_RECT		24
#define VIOGPU_SCANOUT_INDEX		40
#define VIOGPU_SCANOUT_ID		44	/* 0: disable the scanout */
#define VIOGPU_SCANOUT_LEN		48

#define VIOGPU_RESOURCE_FLUSH		0x0104	/* rect, id, padding */
#define VIOGPU_FLUSH_RECT		24
#define VIOGPU_FLUSH_ID			40
#define VIOGPU_FLUSH_LEN		48

#define VIOGPU_TRANSFER_TO_HOST_2D	0x0105	/* rect, le64 offset, id, pad */
#define VIOGPU_TRANSFER_RECT		24
#define VIOGPU_TRANSFER_OFFSET		40
#define VIOGPU_TRANSFER_ID		48
#define VIOGPU_TRANSFER_LEN		56

#define VIOGPU_ATTACH_BACKING		0x0106	/* id, count, then entries */
#define VIOGPU_ATTACH_ID		24
#define VIOGPU_ATTACH_COUNT		28
#define VIOGPU_ATTACH_LEN		32
#define VIOGPU_MEM_ENTRY_LEN		16	/* le64 addr, le32 len, pad */

/* responses */
#define VIOGPU_OK_NODATA		0x1100
#define VIOGPU_OK_DISPLAY_INFO		0x1101	/* 16 of rect, enabled, flags */
#define VIOGPU_PMODE_WIDTH		(VIOGPU_HDR_LEN + 8)
#define VIOGPU_PMODE_HEIGHT		(VIOGPU_HDR_LEN + 12)
#define VIOGPU_PMODE_ENABLED		(VIOGPU_HDR_LEN + VIOGPU_RECT_LEN)
#define VIOGPU_DISPLAY_INFO_LEN		(VIOGPU_HDR_LEN + 24 * VIOGPU_MAX_SCANOUTS)
#define VIOGPU_ERR_FIRST		0x1200
#define VIOGPU_ERR_OUT_OF_MEMORY	0x1201
#define VIOGPU_ERR_LAST			0x12FF

/* bytes B, G, R, X in memory: a little-endian 0xXXRRGGBB word */
#define VIOGPU_FORMAT_B8G8R8X8		2

#endif
