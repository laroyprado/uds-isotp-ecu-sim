/* Test rig for the ISO-TP library: two links wired back to back with a virtual millisecond clock. */
#ifndef ISOTP_RIG_H
#define ISOTP_RIG_H
#include <stdint.h>
#include <string.h>

#include "isotp/isotp.h"

#define RIG_MSG_MAX 4095
#define RIG_FIFO 4096

typedef struct { uint32_t id; uint8_t len; uint8_t data[8]; uint32_t t; } rig_frame_t;
typedef struct { rig_frame_t q[RIG_FIFO]; int head, tail; } rig_fifo_t;

typedef struct rig_node {
    isotp_link_t link;
    isotp_config_t cfg;
    uint8_t canary_lo[16];
    uint8_t rxbuf[RIG_MSG_MAX];
    uint8_t canary_hi[16];
    uint8_t msg[RIG_MSG_MAX];
    uint16_t msg_len;
    int msgs;
    int tx_done, tx_aborted, rx_aborted;
    isotp_result_t tx_err, rx_err;
    rig_fifo_t *out;
    uint32_t *clock;
    int busy_sends;       /* answer BUSY this many times, then accept */
    int busy_forever;
    int fail_send;        /* answer ERR */
    int frames_sent;
    int drop_nth;         /* drop the nth frame this node sends (1-based), 0 = none */
    int dup_nth;          /* send the nth frame twice */
    rig_frame_t sent[RIG_FIFO];
} rig_node_t;

static int rig_send(void *ctx, uint32_t id, int ext, const uint8_t *d, uint8_t len) {
    rig_node_t *n = (rig_node_t *)ctx;
    (void)ext;
    if (n->busy_forever) return ISOTP_SEND_BUSY;
    if (n->busy_sends > 0) { n->busy_sends--; return ISOTP_SEND_BUSY; }
    if (n->fail_send) return ISOTP_SEND_ERR;
    n->frames_sent++;
    rig_frame_t f; f.id = id; f.len = len; memcpy(f.data, d, len); f.t = *n->clock;
    if (n->frames_sent < RIG_FIFO) n->sent[n->frames_sent - 1] = f;
    if (n->drop_nth == n->frames_sent) return ISOTP_SEND_OK;
    n->out->q[n->out->tail++ % RIG_FIFO] = f;
    if (n->dup_nth == n->frames_sent) n->out->q[n->out->tail++ % RIG_FIFO] = f;
    return ISOTP_SEND_OK;
}
static void rig_message(void *ctx, const uint8_t *d, uint16_t len) {
    rig_node_t *n = (rig_node_t *)ctx;
    memcpy(n->msg, d, len); n->msg_len = len; n->msgs++;
}
static void rig_event(void *ctx, isotp_event_t ev, isotp_result_t r) {
    rig_node_t *n = (rig_node_t *)ctx;
    if (ev == ISOTP_EV_TX_DONE) n->tx_done++;
    else if (ev == ISOTP_EV_TX_ABORTED) { n->tx_aborted++; n->tx_err = r; }
    else { n->rx_aborted++; n->rx_err = r; }
}

static void rig_node_init(rig_node_t *n, uint32_t tx_id, uint32_t rx_id, rig_fifo_t *out, uint32_t *clock) {
    memset(n, 0, sizeof *n);
    memset(n->canary_lo, 0x5A, sizeof n->canary_lo);
    memset(n->canary_hi, 0xA5, sizeof n->canary_hi);
    isotp_config_init(&n->cfg);
    n->cfg.tx_id = tx_id; n->cfg.rx_id = rx_id;
    n->cfg.rx_buf = n->rxbuf; n->cfg.rx_cap = RIG_MSG_MAX;
    n->cfg.send = rig_send; n->cfg.send_ctx = n;
    n->cfg.on_message = rig_message; n->cfg.on_event = rig_event; n->cfg.cb_ctx = n;
    n->out = out; n->clock = clock;
}
static isotp_result_t rig_node_start(rig_node_t *n) { return isotp_init(&n->link, &n->cfg); }

static int rig_canaries_ok(const rig_node_t *n) {
    for (int i = 0; i < 16; i++) if (n->canary_lo[i] != 0x5A || n->canary_hi[i] != 0xA5) return 0;
    return 1;
}

typedef struct { rig_node_t *a, *b; rig_fifo_t ab, ba; uint32_t now; } rig_t;

static void rig_setup(rig_t *r, rig_node_t *a, rig_node_t *b) {
    memset(&r->ab, 0, sizeof r->ab); memset(&r->ba, 0, sizeof r->ba);
    r->a = a; r->b = b; r->now = 1000;
    rig_node_init(a, 0x7E0, 0x7E8, &r->ab, &r->now);
    rig_node_init(b, 0x7E8, 0x7E0, &r->ba, &r->now);
}

/* Moves queued frames to the other side until both queues are empty. */
static void rig_deliver(rig_t *r) {
    for (;;) {
        int moved = 0;
        while (r->ab.head != r->ab.tail) {
            rig_frame_t f = r->ab.q[r->ab.head++ % RIG_FIFO];
            isotp_on_frame(&r->b->link, r->now, f.id, 0, f.data, f.len); moved = 1;
        }
        while (r->ba.head != r->ba.tail) {
            rig_frame_t f = r->ba.q[r->ba.head++ % RIG_FIFO];
            isotp_on_frame(&r->a->link, r->now, f.id, 0, f.data, f.len); moved = 1;
        }
        if (!moved) return;
    }
}

/* Runs `ms` milliseconds: deliver, poll both ends, advance the clock. */
static void rig_run(rig_t *r, uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        rig_deliver(r);
        isotp_poll(&r->a->link, r->now);
        isotp_poll(&r->b->link, r->now);
        rig_deliver(r);
        r->now++;
    }
}

/* tiny deterministic PRNG for the fuzz tests */
static uint32_t rig_rng_state = 12345;
static uint32_t rig_rand(void) {
    rig_rng_state ^= rig_rng_state << 13; rig_rng_state ^= rig_rng_state >> 17; rig_rng_state ^= rig_rng_state << 5;
    return rig_rng_state;
}
static void rig_fill(uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) p[i] = (uint8_t)rig_rand(); }

#endif
