/* SPDX-License-Identifier: BSD-3-Clause */
/* Single nonaggregated RT3070 MPDU records. No host endian casts. */
#define MAX_MPDU 2352
#define USB_ROOM 2560
static const unsigned char legacy_rates[] = {2,4,11,22,12,18,24,36,48,72,96,108};

static unsigned header_size(const unsigned char *p, unsigned n, int tx)
{
	unsigned type, len;
	if (n < 24 || n > MAX_MPDU || (p[0] & 3) || (p[1] & 128))
		return 0;
	type = p[0] & 12;
	if (type == 0)
		return (p[1] & 3) ? 0 : 24;
	if (type != 8 || (p[1] & 3) != (tx ? 1 : 2))
		return 0;
	len = (p[0] & 128) ? 26 : 24;
	return n < len || (len == 26 && (p[24] & 128)) ? 0 : len;
}

#ifndef RT_LISTEN
/* Source is staged at byte 20. Insert L2 alignment only for QoS.
 * WIV, EDCA queue, long preamble, software sequence and no hardware key. */
static unsigned pack(unsigned char *p, unsigned n, unsigned rate, int ack)
{
	unsigned i, pad, body, h = header_size(p + 20, n, 1);
	if (!h) return 0;
	for (i = 0; i < sizeof legacy_rates && legacy_rates[i] != rate; ++i) {}
	if (i == sizeof legacy_rates) return 0;
	pad = h & 2;
	body = (16 + n + pad + 3) & ~3u;
	udi_memset(p, 0, 20);
	p[0] = body & 255;
	p[1] = body >> 8;
	p[3] = 5;
	p[5] = 3;	/* wait for the channel as for any frame */
	p[6] = i < 4 ? i : i - 4;
	p[7] = i < 4 ? 0 : 64;
	p[8] = !!ack;
	p[9] = 255;
	p[10] = n & 255;
	p[11] = n >> 8;
	if (pad) {
		for (i = n; i > h; --i)
			p[20+i+1] = p[20+i-1];
		p[20+h] = p[21+h] = 0;
	}
	udi_memset(p+20+n+pad, 0, 12+body-(20+n+pad));
	/* A length of whole USB packets would not end the transfer. */
	return 8+body + ((8+body) % 512 ? 0 : 4);
}
#endif

/* Reject transfer truncation, aggregated records, bad FCS, cipher
 * errors and unsupported PHY modes before exposing any payload. */
static unsigned unpack(unsigned char *p, unsigned total, unsigned *rate)
{
	unsigned body, n, h, pad, i, phy, mcs;
	if (total < 48 || total > USB_ROOM) return 0;
	body = p[0] + p[1]*256u;
	if (body < 40 || (body & 3) || body+8 > total || total > body+12)
		return 0;
	n = p[6] + (p[7] & 15)*256u;
	if (n > body-16 || (p[body+5] & 0x8f) || (p[body+6] & 1))
		return 0;
	h = header_size(p+20, n, 0);
	pad = (p[body+5] & 64) ? 2 : 0;
	if (!h || (pad && h != 26) || body != ((16+n+pad+3) & ~3u))
		return 0;
	phy = p[11] >> 6;
	mcs = p[10] & 127;
	/* CCK 8 to 11 are the same rates with a short preamble */
	if (phy > 1 || mcs > (phy ? 7u : 11u) || (p[10] & 128)) return 0;
	*rate = legacy_rates[phy ? mcs+4 : mcs & 3];
	if (pad)
		for (i = h; i < n; ++i)
			p[20+i] = p[22+i];
	return n;
}
