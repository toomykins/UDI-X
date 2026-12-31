/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A Trusted Platform Module as a udi_gio provider. Version 0.9, DRAFT.
 * udi_tpm and udi_tpm_i2c both offer it.
 *
 * The driver carries commands and responses as the TPM 1.2 or TPM 2.0
 * specification defines them and does not look at more than their length.
 * Sending TPM2_Startup or TPM_Startup, where no firmware has done it, and
 * TPM2_Shutdown before the power goes are up to the client. A client of this
 * interface can do everything that the TPM allows at locality 0. A host that
 * passes it on to applications has to filter the commands.
 *
 * THE CHILD has the attributes
 *
 *   gio_type         string   "tpm"
 *   tpm_family       string   "1.2" or "2.0"
 *   address_locator  string   "0"
 *
 * bind_ack reports the longest command or response in bytes.
 *
 * TPM_GIO_OP_TRANSMIT runs one command:
 *
 *   tr_params   udi_gio_rw_params_t, as for UDI_GIO_OP_READ
 *     offset_lo   time limit in ms from the start of the command, or 0 for
 *                 TPM_GIO_LIMIT_MS. Creating a key can take minutes.
 *     offset_hi   0
 *   data_buf    the command. Its header has its length. What follows it in
 *               data_buf is ignored. The answer is the response, and
 *               buf_size its length.
 *
 * A response with an error code of the TPM is an answer like any other:
 * udi_gio_xfer_ack. udi_gio_xfer_nak gives
 *   UDI_STAT_NOT_UNDERSTOOD  no whole command in data_buf, or a longer one
 *                            than the TPM takes
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            TPM_GIO_QUEUE requests are already waiting, or
 *                            another locality is using the TPM
 *   UDI_STAT_TIMEOUT         the time limit is over, or the TPM hangs
 *   UDI_STAT_ABORTED         cancelled, and the TPM gave no response
 *   UDI_STAT_NOT_RESPONDING  the TPM is gone
 *   UDI_STAT_DATA_ERROR      on I2C: the checksum of the command, which was
 *                            not run then, or of the response was wrong
 *   UDI_STAT_HW_PROBLEM      it broke the protocol or reports a failure
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * A command that failed may still have had its effect.
 *
 * TPM_GIO_OP_CANCEL has no data_buf and no parameters. It asks the TPM to
 * give up the command that is running, if there is one, and is acknowledged
 * at once. The command then ends soon, with the response TPM_RC_CANCELED or,
 * if that was quicker, its usual one. Commands that wait are not affected.
 */
#ifndef TPM_GIO_H
#define TPM_GIO_H

#define TPM_GIO_VERSION	0x090

#define TPM_GIO_TYPE	"tpm"		/* the gio_type attribute */

#define TPM_GIO_OP_TRANSMIT \
	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define TPM_GIO_OP_CANCEL (UDI_GIO_OP_CUSTOM + 1)

#define TPM_GIO_QUEUE	8
#define TPM_GIO_LIMIT_MS 120000UL
#define TPM_GIO_HEADER	10		/* tag, length, code: big-endian */

#endif
