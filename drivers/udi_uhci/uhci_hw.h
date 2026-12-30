/*
 * drivers/udi_uhci/uhci_hw.h -- Intel UHCI register and descriptor
 * definitions for the udi_uhci driver.
 *
 * Ported from OpenBSD sys/dev/usb/uhcireg.h (rev 1.16, fetched at the
 * sys/dev/usb commit a4690fe69398): register offsets and bits, TD/QH
 * layout and bit fields, made C90 and endian-neutral (descriptors are
 * accessed as byte offsets through explicit little-endian helpers in
 * uhci.c, so the struct definitions became offsets).  Additions marked
 * "(ours)" come from the Intel UHCI Design Guide 1.1 and the PIIX/ICH
 * PCI configuration layout.  See PROVENANCE.md.
 *
 * Copyright (c) 1998 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * This code is derived from software contributed to The NetBSD Foundation
 * by Lennart Augustsson (lennart@augustsson.net) at
 * Carlstedt Research & Technology.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef UHCI_HW_H
#define UHCI_HW_H

/*** PCI config registers ***/

#define UHCI_PCI_COMMAND	0x04	/* (ours) PCI command register */
#define  UHCI_PCI_CMD_IO	0x0001	/* (ours) I/O space enable */
#define  UHCI_PCI_CMD_MASTER	0x0004	/* (ours) bus master enable */

#define UHCI_PCI_LEGSUP		0xc0	/* Legacy Support register */
#define  UHCI_LEGSUP_USBPIRQDEN	0x2000	/* USB PIRQ D Enable */
#define  UHCI_LEGSUP_INIT	0x8f00	/* (ours) SMI/trap enables off,
					   write-1-to-clear status bits */

/*** UHCI registers (I/O BAR 4) ***/

#define UHCI_IO_SIZE		32	/* (ours) */

#define UHCI_CMD		0x00
#define  UHCI_CMD_RS		0x0001
#define  UHCI_CMD_HCRESET	0x0002
#define  UHCI_CMD_GRESET	0x0004
#define  UHCI_CMD_EGSM		0x0008
#define  UHCI_CMD_FGR		0x0010
#define  UHCI_CMD_SWDBG		0x0020
#define  UHCI_CMD_CF		0x0040
#define  UHCI_CMD_MAXP		0x0080

#define UHCI_STS		0x02
#define  UHCI_STS_USBINT	0x0001
#define  UHCI_STS_USBEI		0x0002
#define  UHCI_STS_RD		0x0004
#define  UHCI_STS_HSE		0x0008
#define  UHCI_STS_HCPE		0x0010
#define  UHCI_STS_HCH		0x0020
#define  UHCI_STS_ALLINTRS	0x003f
#define  UHCI_STS_W1C		0x001f	/* (ours) the write-1-to-clear bits */

#define UHCI_INTR		0x04
#define  UHCI_INTR_TOCRCIE	0x0001
#define  UHCI_INTR_RIE		0x0002
#define  UHCI_INTR_IOCE		0x0004
#define  UHCI_INTR_SPIE		0x0008

#define UHCI_FRNUM		0x06
#define  UHCI_FRNUM_MASK	0x03ff

#define UHCI_FLBASEADDR		0x08

#define UHCI_SOF		0x0c
#define  UHCI_SOF_MASK		0x7f
#define  UHCI_SOF_DEFAULT	64	/* (ours) 12000 bit times per frame */

#define UHCI_PORTSC1		0x010
#define UHCI_PORTSC2		0x012
#define UHCI_PORTSC_CCS		0x0001
#define UHCI_PORTSC_CSC		0x0002
#define UHCI_PORTSC_PE		0x0004
#define UHCI_PORTSC_POEDC	0x0008
#define UHCI_PORTSC_LS		0x0030
#define UHCI_PORTSC_LS_SHIFT	4
#define UHCI_PORTSC_RD		0x0040
#define UHCI_PORTSC_LSDA	0x0100
#define UHCI_PORTSC_PR		0x0200
#define UHCI_PORTSC_OCI		0x0400
#define UHCI_PORTSC_OCIC	0x0800
#define UHCI_PORTSC_SUSP	0x1000

/* the bits a read-modify-write of PORTSC may write back */
#define UHCI_PORTSC_RWMASK \
	(UHCI_PORTSC_SUSP | UHCI_PORTSC_PR | UHCI_PORTSC_RD | UHCI_PORTSC_PE)
#define URWMASK(x)		((x) & UHCI_PORTSC_RWMASK)
/* (ours) the write-1-to-clear change bits */
#define UHCI_PORTSC_CHANGES \
	(UHCI_PORTSC_CSC | UHCI_PORTSC_POEDC | UHCI_PORTSC_OCIC)

#define UHCI_FRAMELIST_COUNT	1024
#define UHCI_FRAMELIST_ALIGN	4096

#define UHCI_TD_ALIGN		16
#define UHCI_QH_ALIGN		16

/* link pointer bits */
#define UHCI_PTR_T		0x00000001UL
#define UHCI_PTR_TD		0x00000000UL
#define UHCI_PTR_QH		0x00000002UL
#define UHCI_PTR_VF		0x00000004UL

/*
 * The Queue Heads and Transfer Descriptors are accessed by both the CPU
 * and the USB controller which run concurrently.  As long as the data
 * structures are not linked into the controller's frame list they
 * cannot be accessed by it and anything goes.  As soon as a TD is
 * accessible by the controller it "owns" the td_status field; it will
 * not be written by the CPU.  Similarly the controller "owns" the
 * qh_elink field.
 */

/* TD: four little-endian 32-bit words (byte offsets) */
#define UHCI_TD_LINK		0
#define UHCI_TD_STATUS		4
#define UHCI_TD_TOKEN		8
#define UHCI_TD_BUFFER		12
#define UHCI_TD_SIZE		16

/* td_status */
#define UHCI_TD_GET_ACTLEN(s)	(((s) + 1) & 0x7ff)
#define UHCI_TD_ZERO_ACTLEN(t)	((t) | 0x7ff)
#define UHCI_TD_BITSTUFF	0x00020000UL
#define UHCI_TD_CRCTO		0x00040000UL
#define UHCI_TD_NAK		0x00080000UL
#define UHCI_TD_BABBLE		0x00100000UL
#define UHCI_TD_DBUFFER		0x00200000UL
#define UHCI_TD_STALLED		0x00400000UL
#define UHCI_TD_ACTIVE		0x00800000UL
#define UHCI_TD_IOC		0x01000000UL
#define UHCI_TD_IOS		0x02000000UL
#define UHCI_TD_LS		0x04000000UL
#define UHCI_TD_GET_ERRCNT(s)	(((s) >> 27) & 3)
#define UHCI_TD_SET_ERRCNT(n)	((udi_ubit32_t)(n) << 27)
#define UHCI_TD_SPD		0x20000000UL

/* td_token */
#define UHCI_TD_PID_IN		0x00000069UL
#define UHCI_TD_PID_OUT		0x000000e1UL
#define UHCI_TD_PID_SETUP	0x0000002dUL
#define UHCI_TD_GET_PID(s)	((s) & 0xff)
#define UHCI_TD_SET_DEVADDR(a)	((udi_ubit32_t)(a) << 8)
#define UHCI_TD_GET_DEVADDR(s)	(((s) >> 8) & 0x7f)
#define UHCI_TD_SET_ENDPT(e)	(((udi_ubit32_t)(e) & 0xf) << 15)
#define UHCI_TD_GET_ENDPT(s)	(((s) >> 15) & 0xf)
#define UHCI_TD_SET_DT(t)	((udi_ubit32_t)(t) << 19)
#define UHCI_TD_GET_DT(s)	(((s) >> 19) & 1)
#define UHCI_TD_SET_MAXLEN(l)	((((udi_ubit32_t)(l) - 1) & 0x7ff) << 21)
#define UHCI_TD_GET_MAXLEN(s)	((((s) >> 21) + 1) & 0x7ff)
#define UHCI_TD_MAXLEN_MASK	0xffe00000UL

#define UHCI_TD_ERROR (UHCI_TD_BITSTUFF | UHCI_TD_CRCTO | UHCI_TD_BABBLE | \
		       UHCI_TD_DBUFFER | UHCI_TD_STALLED)

#define UHCI_TD_SETUP(len, endp, dev) (UHCI_TD_SET_MAXLEN(len) | \
	UHCI_TD_SET_ENDPT(endp) | UHCI_TD_SET_DEVADDR(dev) | UHCI_TD_PID_SETUP)
#define UHCI_TD_OUT(len, endp, dev, dt) (UHCI_TD_SET_MAXLEN(len) | \
	UHCI_TD_SET_ENDPT(endp) | UHCI_TD_SET_DEVADDR(dev) | \
	UHCI_TD_PID_OUT | UHCI_TD_SET_DT(dt))
#define UHCI_TD_IN(len, endp, dev, dt) (UHCI_TD_SET_MAXLEN(len) | \
	UHCI_TD_SET_ENDPT(endp) | UHCI_TD_SET_DEVADDR(dev) | \
	UHCI_TD_PID_IN | UHCI_TD_SET_DT(dt))

/* QH: two little-endian 32-bit words (byte offsets), 16-byte aligned */
#define UHCI_QH_HLINK		0
#define UHCI_QH_ELINK		4

#endif /* UHCI_HW_H */
