/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viosnd/viosnd_hw.h -- the virtio sound device's messages
 * (OASIS VIRTIO 1.2 §5.14).  Every field is little-endian.  Messages are
 * built and read a byte at a time at these offsets.
 */
#ifndef VIOSND_HW_H
#define VIOSND_HW_H

#define VIRTIO_ID_SOUND		25

/* queues (§5.14.2) */
#define VSND_VQ_CONTROL		0
#define VSND_VQ_EVENT		1
#define VSND_VQ_TX		2	/* playback */
#define VSND_VQ_RX		3	/* capture */
#define VSND_NVQ		4

/* device configuration (§5.14.4) */
#define VSND_CFG_JACKS		0	/* le32, then le32 streams */
#define VSND_CFG_CHMAPS		8	/* le32 */
#define VSND_CFG_LEN		12

/* requests (§5.14.6): le32 code first */
#define VSND_R_JACK_INFO	0x0001
#define VSND_R_PCM_INFO		0x0100
#define VSND_R_PCM_SET_PARAMS	0x0101
#define VSND_R_PCM_PREPARE	0x0102
#define VSND_R_PCM_RELEASE	0x0103
#define VSND_R_PCM_START	0x0104
#define VSND_R_PCM_STOP		0x0105
#define VSND_R_CHMAP_INFO	0x0200

/* the status that starts each response, and the one of an I/O message */
#define VSND_S_OK		0x8000
#define VSND_S_BAD_MSG		0x8001
#define VSND_S_NOT_SUPP		0x8002
#define VSND_S_IO_ERR		0x8003
#define VSND_HDR_LEN		4

/* events: le32 code, le32 data */
#define VSND_EVT_JACK_CONNECTED		0x1000
#define VSND_EVT_JACK_DISCONNECTED	0x1001
#define VSND_EVT_PCM_XRUN		0x1101
#define VSND_EVENT_LEN		8

/* the *_INFO request: code, then these.  The answer has count items */
#define VSND_Q_START		4	/* le32 start_id */
#define VSND_Q_COUNT		8	/* le32 */
#define VSND_Q_SIZE		12	/* le32, bytes per item */
#define VSND_Q_LEN		16

/* jack information (§5.14.6.4.1); the first word of every kind of item is
 * the HD Audio function group it belongs to */
#define VSND_INFO_NID		0	/* le32 */
#define VSND_JACK_DEFCONF	8	/* le32, HD Audio 1.0a §7.3.3.31 */
#define VSND_JACK_CAPS		12	/* le32, HD Audio 1.0a §7.3.4.9 */
#define VSND_JACK_CONNECTED	16
#define VSND_JACK_LEN		24

/* stream information (§5.14.6.6.2) */
#define VSND_PCM_FEATURES	4	/* le32, 1 << VSND_PCM_F_* */
#define VSND_PCM_FORMATS	8	/* le64, 1 << format */
#define VSND_PCM_RATES		16	/* le64, 1 << rate */
#define VSND_PCM_DIR		24
#define VSND_PCM_CH_MIN		25
#define VSND_PCM_CH_MAX		26
#define VSND_PCM_LEN		32
#define VSND_PCM_F_EVT_XRUNS	4

/* channel map information (§5.14.6.7.1) */
#define VSND_CHMAP_DIR		4
#define VSND_CHMAP_CHANNELS	5
#define VSND_CHMAP_POS		6
#define VSND_CHMAP_NPOS		18
#define VSND_CHMAP_LEN		24

#define VSND_D_OUTPUT		0
#define VSND_D_INPUT		1

/* PCM requests: code, le32 stream_id; SET_PARAMS goes on */
#define VSND_P_STREAM		4
#define VSND_P_LEN		8
#define VSND_SP_BUFFER		8	/* le32 bytes */
#define VSND_SP_PERIOD		12	/* le32 bytes */
#define VSND_SP_FEATURES	16	/* le32 */
#define VSND_SP_CHANNELS	20
#define VSND_SP_FORMAT		21
#define VSND_SP_RATE		22
#define VSND_SP_LEN		24

/* I/O messages (§5.14.6.8): le32 stream_id, the samples, then the status */
#define VSND_XFER_LEN		4
#define VSND_STATUS_LEN		8	/* le32 status, le32 latency_bytes */

/* sample formats that have a udi_x_audio equivalent */
#define VSND_FMT_U8		4
#define VSND_FMT_S16		5
#define VSND_FMT_S20_3		9
#define VSND_FMT_S24_3		11
#define VSND_FMT_S24		15	/* in the low bytes of 32 bits */
#define VSND_FMT_S32		17
#define VSND_FMT_FLOAT		19

/* HD Audio configuration default register */
#define HDCFG_PORT(c)		(((c) >> 30) & 3)	/* 1 none, 2 fixed */
#define HDCFG_LOCATION(c)	(((c) >> 24) & 0x3F)
#define HDCFG_DEVICE(c)		(((c) >> 20) & 0xF)
#define HDCFG_COLOR(c)		(((c) >> 12) & 0xF)
#define HDCFG_ASSOC(c)		(((c) >> 4) & 0xF)
#define HDCFG_SEQUENCE(c)	((c) & 0xF)
#define HDCAP_HP_DRIVE		0x08	/* pin capabilities */

#endif
