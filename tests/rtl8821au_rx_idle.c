/* Regression tests for completions delivered outside a poll callback.
 * These include the production implementation but never open or touch USB. */
#include <assert.h>
#include <string.h>
#include "../vendor/rtl8821au/src/rtl_rx.c"
#include "../src/chips/rtl8821au_bridge.c"

static int fake_parse(const uint8_t *buf, int available, rtl_rx_sub *rx) {
    (void)buf;
    if (available < 5) return -1;
    memset(rx, 0, sizeof(*rx));
    rx->hdr_len = 1; rx->pkt_len = 4; rx->advance = 5;
    rx->rssi_dbm = -42;
    return 0;
}
static unsigned received;
static void read_pending(const uint8_t *data, uint32_t len, int rssi, int bad, void *ctx) {
    (void)ctx;
    assert(len == 4 && data[0] == 0x50 && data[1] == 0x12);
    assert(rssi == -42 && bad == 0);
    received++;
}
static void direct(const uint8_t *data, uint32_t len, const rtl_rx_sub *rx, void *ctx) {
    (void)data; (void)len; (void)rx;
    (*(unsigned *)ctx)++;
}
int main(void) {
    wk8821 d = {0}; d.lock_fd = -1; d.initialized = 1;
    rtl_chip_ops ops = {0}; ops.rxdesc_size = 1; ops.rx_parse_desc = fake_parse;
    uint8_t bytes[5] = {0,0x50,0x12,0x34,0x56};
    rx_engine engine = {0}; engine.ops = &ops; engine.stop = 1; engine.inflight = 1;
    struct libusb_transfer transfer = {0};
    transfer.user_data = &engine; transfer.buffer = bytes;
    transfer.actual_length = sizeof(bytes); transfer.status = LIBUSB_TRANSFER_COMPLETED;

    rtl_rx_set_idle_sink(retain_idle, &d);
    xfer_done(&transfer); /* cb/st intentionally NULL, like during a control TX */
    assert(d.queued == 1 && d.idle_frames == 1);
    memset(bytes, 0, sizeof(bytes)); /* libusb reuses the transfer buffer */
    assert(wk8821_poll(&d, 0, read_pending, NULL) == 1);
    assert(received == 1 && d.head == NULL && d.tail == NULL && d.queued == 0);

    /* A live callback must not also enqueue the same packet into the idle queue. */
    unsigned live = 0; rx_stats stats = {0};
    engine.cb = direct; engine.cbctx = &live; engine.st = &stats; engine.inflight = 1;
    xfer_done(&transfer);
    assert(live == 1 && stats.frames == 1 && d.queued == 0);

    /* Bound buffering; stop/rebind must release everything. */
    rtl_rx_sub meta = {0}; meta.rssi_dbm = -42;
    for (unsigned i = 0; i < WK_IDLE_LIMIT + 5; i++) retain_idle(bytes, sizeof(bytes), &meta, &d);
    assert(d.queued == WK_IDLE_LIMIT && d.idle_dropped == 5);
    clear_pending(&d);
    assert(!d.queued && !d.head && !d.tail);

    /* Unplug errors must surface instead of masquerading as an empty channel. */
    engine.inflight = 1; transfer.status = LIBUSB_TRANSFER_NO_DEVICE;
    xfer_done(&transfer);
    assert(engine.fatal && rtl_rx_last_error() == LIBUSB_ERROR_NO_DEVICE);
    rtl_rx_unbind();
    assert(g_idle_cb == NULL && g_idle_ctx == NULL);
    uint8_t other_mac[6] = {2,0,0,0,0,1};
    assert(!wk8821_target_allowed(other_mac, (const uint8_t *)"NotAllowed", 10, 6));
    for (unsigned i = 1; i <= WK_LAB_RULE_COUNT; i++) {
        const struct wk_lab_rule *rule = &wk_lab_rules[i];
        assert(wk8821_target_allowed(rule->mac, rule->ssid, rule->len, rule->channel));
        uint8_t mac[6], ssid[32]; memcpy(mac, rule->mac, 6); memcpy(ssid, rule->ssid, rule->len);
        mac[5] ^= 0x80; ssid[0] ^= 1;
        assert(!wk8821_target_allowed(mac, rule->ssid, rule->len, rule->channel));
        assert(!wk8821_target_allowed(rule->mac, ssid, rule->len, rule->channel));
        assert(!wk8821_target_allowed(rule->mac, rule->ssid, rule->len, rule->channel == 1 ? 2 : 1));
    }
    puts("PASS: compiled target allowlist rejects unknown MAC, SSID and channel (no USB access)");
    puts("PASS: idle RX lifetime, copy ownership, no duplicates, bounded queue, cleanup, unplug errors (no USB access)");
    return 0;
}
