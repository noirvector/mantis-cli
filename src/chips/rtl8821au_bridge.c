/* Local monitor-RX + injection bridge to rtl8821au-macos. GPL-2.0; see vendor/rtl8821au/LICENSE. */
#include <stdlib.h>
#include <stdatomic.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <stdio.h>
#include "rtl_tx.h"
#include "rtl8821au.h"
#include "rtl_hal.h"
#include "rtl_rx.h"
#include "rtl_usb.h"

#define WK_IDLE_LIMIT 256
#define WK_FRAME_MAX 16384

typedef struct wk_pending {
    struct wk_pending *next;
    uint32_t len;
    int rssi;
    int crc_err;
    uint8_t frame[];
} wk_pending;

typedef struct {
    int lock_fd;
    wk_pending *head, *tail;
    unsigned queued;
    unsigned long idle_frames, idle_dropped;
    libusb_context *ctx;
    libusb_device_handle *usb;
    rtl_dev dev;
    rtl_chip_ops rx_ops;
    int claimed;
    int initialized;
} wk8821;

/* The upstream C backend has process-global RX state. Allow one instance. */
static atomic_flag in_use = ATOMIC_FLAG_INIT;

static void clear_pending(wk8821 *d) {
    while (d->head) {
        wk_pending *node = d->head;
        d->head = node->next;
        free(node);
    }
    d->tail = NULL;
    d->queued = 0;
}

/* Called by the USB event loop even while a synchronous TX/control transfer
 * is in progress. Copy before libusb reuses the transfer buffer. */
static void retain_idle(const uint8_t *frame, uint32_t len, const rtl_rx_sub *rx, void *v) {
    wk8821 *d = v;
    if (!frame || !rx || len > WK_FRAME_MAX || d->queued >= WK_IDLE_LIMIT) {
        d->idle_dropped++;
        return;
    }
    wk_pending *node = malloc(sizeof(*node) + len);
    if (!node) { d->idle_dropped++; return; }
    node->next = NULL; node->len = len;
    node->rssi = rx->rssi_dbm; node->crc_err = rx->crc_err;
    memcpy(node->frame, frame, len);
    if (d->tail) d->tail->next = node; else d->head = node;
    d->tail = node;
    d->queued++; d->idle_frames++;
}

void wk8821_close(wk8821 *d) {
    if (!d) return;
    if (d->initialized) {
        rtl_write8(d->usb, 0x0522, 0xff);
        rtl_rx_unbind();
    }
    if (d->claimed) libusb_release_interface(d->usb, 0);
    if (d->usb) libusb_close(d->usb);
    if (d->ctx) libusb_exit(d->ctx);
    clear_pending(d);
    if (d->lock_fd >= 0) close(d->lock_fd);
    free(d);
    atomic_flag_clear(&in_use);
}

int wk8821_open(unsigned short vid, unsigned short pid, wk8821 **out) {
    *out = NULL;
    if (vid != 0x2357 || pid != 0x0120) return LIBUSB_ERROR_NOT_SUPPORTED;
    if (atomic_flag_test_and_set(&in_use)) return LIBUSB_ERROR_BUSY;
    wk8821 *d = calloc(1, sizeof(*d));
    if (!d) { atomic_flag_clear(&in_use); return LIBUSB_ERROR_NO_MEM; }
    d->lock_fd = -1;
    char lock_path[128];
    snprintf(lock_path, sizeof(lock_path), "/tmp/mantis-2357-0120-%lu.lock", (unsigned long)getuid());
    d->lock_fd = open(lock_path, O_RDWR | O_CREAT | O_NOFOLLOW, 0600);
    if (d->lock_fd < 0 || flock(d->lock_fd, LOCK_EX | LOCK_NB) != 0) {
        wk8821_close(d); return LIBUSB_ERROR_BUSY;
    }
    int rc = libusb_init(&d->ctx);
    if (rc) { wk8821_close(d); return rc; }
    d->usb = libusb_open_device_with_vid_pid(d->ctx, vid, pid);
    if (!d->usb) { wk8821_close(d); return LIBUSB_ERROR_NO_DEVICE; }
    rc = libusb_claim_interface(d->usb, 0);
    if (rc) { wk8821_close(d); return rc; }
    d->claimed = 1;
    rtl_dev_bind(&d->dev, d->usb, vid, pid);
    d->rx_ops = *d->dev.ops;
    /* Injection stays available (tx_inject kept). IQ/LC calibration and the
     * vendored efuse TX-power path remain disabled: calibrate() is a no-op (as
     * on the 8812au) and set_tx_power writes the BB TXAGC registers directly. */
    d->rx_ops.txpwr_apply = NULL;
    d->rx_ops.txpwr_readback = NULL;
    d->rx_ops.lck = NULL;
    d->rx_ops.iqk = NULL;
    d->dev.ops = &d->rx_ops;
    *out = d;
    return 0;
}

int wk8821_init(wk8821 *d, int channel) {
    if (!d || d->initialized) return LIBUSB_ERROR_INVALID_PARAM;
    /* No IQ/LC calibration: these can emit RF. No association or TX calls. */
    int rc = rtl_hal_init_dev(&d->dev, channel, 0, 0);
    if (rc) return rc;
    /* Pause all TX queues and explicitly disable forced ACK in monitor mode. */
    rc = rtl_write8(d->usb, 0x0522, 0xff);
    if (rc) return rc;
    int read_rc = 0;
    uint32_t rcr = rtl_read32(d->usb, 0x0608, &read_rc);
    if (read_rc) return read_rc;
    rc = rtl_write32(d->usb, 0x0608, rcr & ~(1u << 26));
    if (rc) return rc;
    rtl_rx_bind(d->ctx, d->dev.ops);
    rtl_rx_set_idle_sink(retain_idle, d);
    d->initialized = 1;
    return 0;
}

static void discard_settling_frame(const uint8_t *frame, uint32_t len, const rtl_rx_sub *rx, void *ctx) {
    (void)frame; (void)len; (void)rx; (void)ctx;
}

int wk8821_channel_readback(wk8821 *d) {
    if (!d || !d->initialized) return LIBUSB_ERROR_INVALID_PARAM;
    return (int)rtl8821a_rf_read(d->usb, 0x18, 0xff);
}

int wk8821_channel(wk8821 *d, int channel) {
    if (!d || !d->initialized) return LIBUSB_ERROR_INVALID_PARAM;
    /* Cancel old URBs so old-channel frames cannot be relabelled. */
    rtl_rx_unbind();
    clear_pending(d);
    int rc = d->dev.ops->set_channel(d->usb, channel, 0);
    if (!rc && rtl8821a_rf_read(d->usb, 0x18, 0xff) != (uint32_t)channel)
        rc = LIBUSB_ERROR_IO;
    rtl_rx_bind(d->ctx, d->dev.ops);
    rtl_rx_set_idle_sink(retain_idle, d);
    if (!rc) {
        d->dev.channel = channel;
        /* Flush device-side RX data from the old tuning before exposing
         * frames with the new channel label. No TX is involved. */
        long settled = rtl_rx_poll_ex(d->usb, 20, discard_settling_frame, NULL);
        if (settled < 0) rc = (int)settled;
    }
    return rc;
}

int wk8821_mac(wk8821 *d, const unsigned char *mac) {
    if (!d || !d->initialized) return LIBUSB_ERROR_INVALID_PARAM;
    return rtl_reg_write_block(d->usb, 0x0610, mac, 6);
}

typedef void (*wk_cb)(const unsigned char *, unsigned int, int, int, void *);
typedef struct { wk_cb cb; void *ctx; } callback;
static void deliver(const uint8_t *frame, uint32_t len, const rtl_rx_sub *rx, void *v) {
    callback *c = v;
    c->cb(frame, len, rx->rssi_dbm, rx->crc_err, c->ctx);
}
long wk8821_poll(wk8821 *d, int ms, wk_cb cb, void *ctx) {
    if (!d || !d->initialized) return LIBUSB_ERROR_INVALID_PARAM;
    unsigned drained = 0;
    while (d->head) {
        wk_pending *node = d->head;
        d->head = node->next;
        cb(node->frame, node->len, node->rssi, node->crc_err, ctx);
        free(node); d->queued--; drained++;
    }
    d->tail = NULL;
    if (drained) return drained;
    callback c = { cb, ctx };
    return rtl_rx_poll_ex(d->usb, ms, deliver, &c);
}

int wk8821_rx_status(wk8821 *d, unsigned long *out) {
    if (!d || !d->initialized || !out) return LIBUSB_ERROR_INVALID_PARAM;
    out[0] = d->idle_frames; out[1] = d->idle_dropped; out[2] = d->queued;
    return 0;
}

/* General frame injection, matching the RTL8812AU driver's capability.
 * Lifts the monitor-mode TX-queue pause only for the duration of the transfer,
 * then restores it. rate = DESC_RATE index, qsel = RTL_QSLT_*. No IQ/LC
 * calibration is performed; TX uses the moderate default BB power. */
int wk8821_tx(wk8821 *d, const uint8_t *frame, int len, uint8_t rate, uint8_t qsel) {
    if (!d || !d->initialized || !frame || len < 10 || len > WK_FRAME_MAX)
        return LIBUSB_ERROR_INVALID_PARAM;
    int rc = rtl_write8(d->usb, 0x0522, 0);
    if (rc) return rc;
    int tx_rc = rtl_tx_inject(d->usb, frame, len, rate, qsel, d->dev.ops->tx_ep_mgmt);
    int pause_rc = rtl_write8(d->usb, 0x0522, 0xff);
    return pause_rc ? pause_rc : tx_rc;
}

/* Set path-A TX power. idx is a 0..0x3f TXAGC index (0.5 dB/step). 8821AU is
 * 1T1R, so only path A (0x0C20-0x0C3C) is written. VHT rates are reduced by a
 * few steps for PA linearity, mirroring the 8812au register layout. */
int wk8821_set_txpwr(wk8821 *d, int idx) {
    if (!d || !d->initialized || idx < 0 || idx > 0x3f) return LIBUSB_ERROR_INVALID_PARAM;
    uint32_t pw4 = (uint32_t)idx * 0x01010101u;
    uint32_t vht4 = (uint32_t)(idx > 4 ? idx - 4 : 0) * 0x01010101u;
    for (uint16_t off = 0; off < 6; off++) {
        int rc = rtl_write32(d->usb, 0x0C20 + off * 4, pw4);
        if (rc) return rc;
    }
    for (uint16_t off = 6; off < 8; off++) {
        int rc = rtl_write32(d->usb, 0x0C20 + off * 4, vht4);
        if (rc) return rc;
    }
    return 0;
}

/* Builds a bounded directed Probe Request, used by the mantis-tx-lab diagnostic. */
int wk8821_build_probe(const uint8_t *target, const uint8_t *source,
                      const uint8_t *ssid, unsigned ssid_len, unsigned sequence,
                      uint8_t *frame, unsigned capacity) {
    if (!target || !source || !ssid || !frame || !ssid_len || ssid_len > 32
        || (target[0] & 1) || (source[0] & 3) != 2 || sequence > 4095)
        return LIBUSB_ERROR_INVALID_PARAM;
    unsigned len = 26 + ssid_len + 10;
    if (capacity < len) return LIBUSB_ERROR_OVERFLOW;
    memset(frame, 0, len);
    frame[0] = 0x40;
    memcpy(frame + 4, target, 6);
    memcpy(frame + 10, source, 6);
    memcpy(frame + 16, target, 6);
    frame[22] = (uint8_t)(sequence << 4);
    frame[23] = (uint8_t)(sequence >> 4);
    frame[24] = 0;
    frame[25] = (uint8_t)ssid_len;
    memcpy(frame + 26, ssid, ssid_len);
    const uint8_t rates[10] = {1,8,0x82,0x84,0x8b,0x96,0x0c,0x12,0x18,0x24};
    memcpy(frame + 26 + ssid_len, rates, sizeof(rates));
    return (int)len;
}

/* Diagnostic register reads are not proof of over-air delivery. */
int wk8821_tx_status(wk8821 *d, uint32_t *out) {
    if (!d || !d->initialized || !out) return LIBUSB_ERROR_INVALID_PARAM;
    const uint16_t registers[] = {0x041a,0x0210,0x0522,0x0100,0x0200,0x0204,0x010c};
    const int widths[] = {2,4,1,2,4,4,2};
    for (int i = 0; i < 7; i++) {
        int rc = 0;
        out[i] = widths[i] == 4 ? rtl_read32(d->usb, registers[i], &rc)
               : widths[i] == 2 ? rtl_read16(d->usb, registers[i], &rc)
               : rtl_read8(d->usb, registers[i], &rc);
        if (rc) return rc;
    }
    return 0;
}
