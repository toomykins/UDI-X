/*
 * tests/models/usb/usbdev.h -- a USB device function modelled in
 * the host harness, the test oracle for a USB class driver.
 *
 * A model is a plain C object driven by one thread (the harness's).  It
 * sees the USB traffic the way a device's firmware does: setup packets
 * on the default pipe, and per endpoint the host's transfers.  The model self-tests
 * call the operations below directly.
 *
 * Network models also have an Ethernet side ("the wire"): frames the
 * device transmits go to wire_tx; the test injects received frames
 * with ops->wire_rx.  A model applies the receive filters the driver
 * programmed (its own MAC, multicast, promiscuous) exactly as the real
 * device would, so a frame the device would drop never reaches the host.
 *
 * Conventions for every op:
 *  - ep is the endpoint number 1..15 (no direction bit); an IN op is
 *    always an IN endpoint, an OUT op an OUT endpoint.
 *  - return MODEL_USBDEV_STALL for a STALL handshake, MODEL_USBDEV_NAK when
 *    the endpoint has nothing now (IN) or cannot take data now (OUT):
 *    the transport asks again later (the host's transfer stays pending).
 *  - out(): one call per host transfer as the host controller sent it
 *    (len may be 0: a zero-length packet).  A transfer that is not a
 *    multiple of the endpoint's wMaxPacketSize ended with a short
 *    packet; one that is a multiple did NOT end a USB "transfer" on the
 *    wire unless the host sends a 0-length one next.  Models of
 *    devices that delimit frames by short packets (CDC-ECM) must honour
 *    that.
 *  - in(): the host asks for up to max bytes (its transfer length,
 *    which may be larger or smaller than what the device has queued).
 *    Return the bytes put in data (0 = a zero-length packet).  The
 *    returned data ends the host's transfer; anything the device still
 *    holds is returned by later calls (data the host did not take is
 *    not lost: a real device would keep it in its FIFO).
 *  - control(): every request on the default pipe, standard ones
 *    included (GET_DESCRIPTOR, SET_ADDRESS is never seen,
 *    SET_CONFIGURATION, SET_INTERFACE, GET_STATUS, CLEAR_FEATURE...).
 *    For a device-to-host request fill data (up to wLength, which the
 *    caller guarantees fits) and return the length; for host-to-device
 *    data holds wLength bytes; return 0.  MODEL_USBDEV_STALL to refuse.
 *    The transport learns the descriptors (device, configurations,
 *    BOS) through this op too.
 *  - tick(): called often (every millisecond of harness time or more
 *    often) with the harness clock in milliseconds; timers, link
 *    changes and interrupt-endpoint notifications advance here.
 *
 * Counters in the object are for the tests' checks; violations counts
 * every host behaviour the real device would not accept (each logged
 * with fprintf(stderr, "[<model>] VIOLATION: ...") once at least).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef MODEL_USBDEV_H
#define MODEL_USBDEV_H

#include <stdint.h>

#define MODEL_USBDEV_STALL		(-1)
#define MODEL_USBDEV_NAK		(-2)

#define MODEL_USBDEV_FULL		1	/* 12 Mbit/s, bulk MPS 64 */
#define MODEL_USBDEV_HIGH		2	/* 480 Mbit/s, bulk MPS 512 */
#define MODEL_USBDEV_SUPER		3	/* 5 Gbit/s, bulk MPS 1024 */

typedef struct model_usbdev model_usbdev_t;

struct model_usbdev_ops {
	const char *name;		/* "cdc-ncm", "rtl8153", ... */
	int (*control)(model_usbdev_t *d, const uint8_t setup[8],
		       uint8_t *data);
	int (*out)(model_usbdev_t *d, int ep, const uint8_t *data, int len);
	int (*in)(model_usbdev_t *d, int ep, uint8_t *data, int max);
	void (*reset)(model_usbdev_t *d);		/* USB bus reset */
	void (*tick)(model_usbdev_t *d, uint64_t now_ms);
	/* the Ethernet side; 0 taken by the device, -1 dropped (filter,
	   receiver off, FIFO full: the matching counter says which) */
	int (*wire_rx)(model_usbdev_t *d, const uint8_t *frame, int len);
	void (*set_link)(model_usbdev_t *d, int up);	/* cable in/out */
	/* model-specific test controls (error injection...); "help" lists
	   them; returns 0 done, -1 unknown */
	int (*ctl)(model_usbdev_t *d, const char *cmd);
	void (*destroy)(model_usbdev_t *d);
};

struct model_usbdev {
	const struct model_usbdev_ops *ops;
	void *priv;			/* the model's state */
	int speed;			/* MODEL_USBDEV_* it connects at */
	/* the wire: frames the device transmits (set by the test) */
	void (*wire_tx)(void *ctx, const uint8_t *frame, int len);
	void *wire_ctx;
	/* counters (the model keeps them) */
	unsigned long tx_frames;	/* sent to the wire */
	unsigned long rx_frames;	/* taken from the wire, passed up */
	unsigned long rx_filtered;	/* dropped by the address filters */
	unsigned long rx_off;		/* dropped: receiver disabled */
	unsigned long rx_overflow;	/* dropped: device buffer full */
	unsigned long violations;
};

/* the models (each in usbdev_<name>.c) */
#define MODEL_CDC_ECM	0
#define MODEL_CDC_NCM	1
model_usbdev_t *model_usbdev_cdc_new(int function, int speed,
			       const uint8_t mac[6]);
/* chip 0x8152 (RTL8152B, USB 2.0, 10/100) or 0x8153 (RTL8153, gigabit) */
model_usbdev_t *model_usbdev_rtl815x_new(int chip, int speed, const uint8_t mac[6]);
/* LAN9512/LAN9514 (high speed only); mac NULL: no EEPROM, the driver
   must program an address itself (the chip then reads all-ones) */
model_usbdev_t *model_usbdev_smsc9512_new(const uint8_t mac[6]);

#endif /* MODEL_USBDEV_H */
