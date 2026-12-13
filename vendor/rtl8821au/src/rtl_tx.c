#include "rtl_tx.h"
#include <string.h>

/* SET_BITS_TO_LE_4BYTE equivalent: nbits starting at bitoff in the LE dword at byteoff. */
static void set_bits(uint8_t *d, int byteoff, int bitoff, int nbits, uint32_t val) {
    uint32_t cur = (uint32_t)d[byteoff] | ((uint32_t)d[byteoff+1] << 8) |
                   ((uint32_t)d[byteoff+2] << 16) | ((uint32_t)d[byteoff+3] << 24);
    uint32_t mask = ((nbits >= 32) ? 0xFFFFFFFFu : ((1u << nbits) - 1)) << bitoff;
    cur = (cur & ~mask) | ((val << bitoff) & mask);
    d[byteoff]   = cur & 0xff;
    d[byteoff+1] = (cur >> 8) & 0xff;
    d[byteoff+2] = (cur >> 16) & 0xff;
    d[byteoff+3] = (cur >> 24) & 0xff;
}

/* rtl8812a_cal_txdesc_chksum: XOR of the first 32 bytes (16 u16), field zeroed first. */
static void tx_checksum(uint8_t *desc) {
    set_bits(desc, 28, 0, 16, 0);
    uint16_t cs = 0;
    for (int i = 0; i < 16; i++)
        cs ^= (uint16_t)(desc[2*i] | (desc[2*i+1] << 8));
    set_bits(desc, 28, 0, 16, cs);
}

/* Pure descriptor serializer: no USB calls, suitable for offline conformance
 * tests against rtl8812a_xmit.h and ieee80211.h in the Linux reference. */
int rtl_tx_build_packet(const uint8_t *frame, int len, uint8_t rate, uint8_t qsel,
                        uint8_t *pkt, int capacity) {
    if (!frame || !pkt || len <= 0 || len > 4096 || capacity < RTL_TXDESC_SIZE + len)
        return LIBUSB_ERROR_INVALID_PARAM;
    uint8_t *desc = pkt;
    memset(desc, 0, RTL_TXDESC_SIZE);
    set_bits(desc, 0, 0, 16, (uint32_t)len);
    set_bits(desc, 0, 16, 8, RTL_TXDESC_SIZE);
    set_bits(desc, 0, 24, 1, (len >= 10 && (frame[4] & 1)) ? 1u : 0u);
    set_bits(desc, 0, 26, 1, 1);
    set_bits(desc, 0, 27, 1, 1);
    set_bits(desc, 0, 31, 1, 1);
    set_bits(desc, 4, 8, 5, qsel);
    /* Linux RATEID_IDX_B=8, RATEID_IDX_G=7. Values 1/2 select HT modes. */
    set_bits(desc, 4, 16, 5, (rate <= 0x03) ? 8u : 7u);
    set_bits(desc, 12, 8, 1, 1);
    set_bits(desc, 12, 10, 1, 1);
    set_bits(desc, 16, 0, 7, rate);
    set_bits(desc, 32, 15, 1, 0);
    if (len >= 24) {
        uint16_t seq_control = (uint16_t)frame[22] | ((uint16_t)frame[23] << 8);
        set_bits(desc, 36, 12, 12, seq_control >> 4);
    }
    tx_checksum(desc);
    memcpy(pkt + RTL_TXDESC_SIZE, frame, (size_t)len);
    return RTL_TXDESC_SIZE + len;
}

int rtl_tx_inject(libusb_device_handle *h, const uint8_t *frame, int len,
                  uint8_t rate, uint8_t qsel, uint8_t ep) {
    if (!h || !frame || len <= 0 || len > 4096) return LIBUSB_ERROR_INVALID_PARAM;
    uint8_t packet[RTL_TXDESC_SIZE + 4096];
    uint8_t copy[4096];
    memcpy(copy, frame, (size_t)len);
    static uint16_t sw_seq = 0;
    if (len >= 24 && copy[22] == 0 && copy[23] == 0) {
        sw_seq = (uint16_t)((sw_seq + 1) & 0x0fff);
        copy[22] = (uint8_t)(sw_seq << 4);
        copy[23] = (uint8_t)(sw_seq >> 4);
    }
    int total = rtl_tx_build_packet(copy, len, rate, qsel, packet, sizeof(packet));
    if (total < 0) return total;
    int sent = 0;
    int rc = libusb_bulk_transfer(h, ep, packet, total, &sent, 500);
    if (rc != 0) return rc;
    return (sent == total) ? 0 : LIBUSB_ERROR_IO;
}
