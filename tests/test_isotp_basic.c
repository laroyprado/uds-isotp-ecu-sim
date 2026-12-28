/* ISO-TP: normal transfers (single frame, multi frame, flow control parameters, duplex). */
#include "isotp_rig.h"
#include "minitest.h"

static rig_t rig;
static rig_node_t A, B;

static void fresh(void) {
    rig_setup(&rig, &A, &B);
}
static void start(void) {
    CHECK_EQ(rig_node_start(&A), ISOTP_OK);
    CHECK_EQ(rig_node_start(&B), ISOTP_OK);
}

static void send_ok(const uint8_t *p, uint16_t n) { CHECK_EQ(isotp_send(&A.link, rig.now, p, n), ISOTP_OK); }

static void test_single_frame_lengths(void) {
    uint8_t p[7];
    for (uint16_t n = 1; n <= 7; n++) {
        fresh(); start();
        for (int i = 0; i < 7; i++) p[i] = (uint8_t)(0x10 * n + i);
        send_ok(p, n);
        rig_run(&rig, 3);
        CHECK_EQ(B.msgs, 1);
        CHECK_EQ(B.msg_len, n);
        CHECK_MEM(B.msg, p, n);
        CHECK_EQ(A.tx_done, 1);
        CHECK_EQ(A.frames_sent, 1);
        CHECK_EQ(A.sent[0].len, 8);              /* padded */
        CHECK_EQ(A.sent[0].data[0], n);          /* PCI: SF, length n */
        if (n < 7) CHECK_EQ(A.sent[0].data[1 + n], 0xCC);
    }
}

static void test_single_frame_without_padding(void) {
    fresh();
    A.cfg.padding = 0;
    start();
    const uint8_t p[3] = {0x22, 0xF1, 0x90};
    send_ok(p, 3);
    rig_run(&rig, 2);
    CHECK_EQ(A.sent[0].len, 4);
    CHECK_EQ(B.msg_len, 3);
}

static void test_argument_checks(void) {
    fresh(); start();
    uint8_t p[8] = {0};
    CHECK_EQ(isotp_send(&A.link, rig.now, p, 0), ISOTP_E_ARG);
    CHECK_EQ(isotp_send(&A.link, rig.now, NULL, 3), ISOTP_E_ARG);
    CHECK_EQ(isotp_send(&A.link, rig.now, p, 4096), ISOTP_E_TOO_LONG);

    isotp_config_t c = A.cfg;
    isotp_link_t l;
    c.rx_cap = 5000;      CHECK_EQ(isotp_init(&l, &c), ISOTP_E_ARG);
    c = A.cfg; c.send = 0; CHECK_EQ(isotp_init(&l, &c), ISOTP_E_ARG);
    c = A.cfg; c.n_cr_ms = 0; CHECK_EQ(isotp_init(&l, &c), ISOTP_E_ARG);
    c = A.cfg; c.tx_id = 0x800; CHECK_EQ(isotp_init(&l, &c), ISOTP_E_ARG);
    c = A.cfg; c.tx_id = 0x800; c.extended = 1; CHECK_EQ(isotp_init(&l, &c), ISOTP_OK);
}

static void test_multi_frame_sizes(void) {
    static uint8_t p[ISOTP_MAX_MESSAGE];
    const uint16_t sizes[] = {8, 9, 13, 14, 20, 100, 255, 256, 1000, 4094, 4095};
    for (size_t k = 0; k < sizeof sizes / sizeof sizes[0]; k++) {
        uint16_t n = sizes[k];
        fresh(); start();
        rig_fill(p, n);
        send_ok(p, n);
        rig_run(&rig, 50);
        CHECK_EQ(B.msgs, 1);
        CHECK_EQ(B.msg_len, n);
        CHECK_MEM(B.msg, p, n);
        CHECK_EQ(A.tx_done, 1);
        /* FF + ceil((n-6)/7) CFs from A, one FC from B */
        CHECK_EQ(A.frames_sent, 1 + (n - 6 + 6) / 7);
        CHECK_EQ(B.frames_sent, 1);
        CHECK_EQ(A.sent[0].data[0], 0x10 | (n >> 8));
        CHECK_EQ(A.sent[0].data[1], n & 0xFF);
        CHECK(rig_canaries_ok(&B));
    }
}

static void test_sequence_numbers_wrap(void) {
    static uint8_t p[200];
    fresh(); start();
    rig_fill(p, sizeof p);
    send_ok(p, sizeof p);
    rig_run(&rig, 10);
    CHECK_EQ(A.sent[1].data[0], 0x21);
    CHECK_EQ(A.sent[15].data[0], 0x2F);
    CHECK_EQ(A.sent[16].data[0], 0x20); /* wraps back to 0 */
    CHECK_EQ(B.msg_len, sizeof p);
}

static void test_block_size_and_stmin(void) {
    static uint8_t p[300];
    fresh();
    B.cfg.block_size = 4;
    B.cfg.st_min = 5;
    start();
    rig_fill(p, sizeof p);
    uint32_t t0 = rig.now;
    send_ok(p, sizeof p);
    rig_run(&rig, 400);
    CHECK_EQ(B.msg_len, sizeof p);
    CHECK_MEM(B.msg, p, sizeof p);
    int cfs = A.frames_sent - 1;                 /* 42 */
    CHECK_EQ(cfs, (300 - 6 + 6) / 7);
    CHECK_EQ(B.frames_sent, 1 + (cfs - 1) / 4);  /* one FC per block of 4 CFs, plus the first */
    for (int i = 2; i < A.frames_sent; i++) {    /* CFs inside a block are >= 5 ms apart */
        if ((i - 1) % 4 != 0) CHECK(A.sent[i].t - A.sent[i - 1].t >= 5);
    }
    CHECK(A.sent[A.frames_sent - 1].t - A.sent[1].t >= 31 * 5); /* 31 gaps of 5 ms */
    CHECK(A.sent[1].t >= t0);
    CHECK_EQ(isotp_stats(&B.link)->stmin_violations, 0);
}

static void test_stmin_decoding(void) {
    CHECK_EQ(isotp_stmin_to_ms(0), 0);
    CHECK_EQ(isotp_stmin_to_ms(20), 20);
    CHECK_EQ(isotp_stmin_to_ms(0x7F), 127);
    CHECK_EQ(isotp_stmin_to_ms(0xF1), 1);
    CHECK_EQ(isotp_stmin_to_ms(0xF9), 1);
    CHECK_EQ(isotp_stmin_to_ms(0x80), 127); /* reserved */
    CHECK_EQ(isotp_stmin_to_ms(0xFA), 127); /* reserved */
}

static void test_busy_and_reuse(void) {
    static uint8_t p[50];
    fresh(); start();
    rig_fill(p, sizeof p);
    send_ok(p, sizeof p);
    CHECK(isotp_tx_busy(&A.link));
    CHECK_EQ(isotp_send(&A.link, rig.now, p, 10), ISOTP_E_BUSY);
    rig_run(&rig, 20);
    CHECK(!isotp_tx_busy(&A.link));
    send_ok(p, 10);
    rig_run(&rig, 5);
    CHECK_EQ(B.msgs, 2);
    CHECK_EQ(isotp_stats(&A.link)->tx_messages, 2);
    CHECK_EQ(isotp_stats(&B.link)->rx_messages, 2);
}

static void test_full_duplex(void) {
    static uint8_t pa[700], pb[900];
    fresh(); start();
    rig_fill(pa, sizeof pa); rig_fill(pb, sizeof pb);
    CHECK_EQ(isotp_send(&A.link, rig.now, pa, sizeof pa), ISOTP_OK);
    CHECK_EQ(isotp_send(&B.link, rig.now, pb, sizeof pb), ISOTP_OK);
    rig_run(&rig, 50);
    CHECK_EQ(B.msg_len, sizeof pa);
    CHECK_MEM(B.msg, pa, sizeof pa);
    CHECK_EQ(A.msg_len, sizeof pb);
    CHECK_MEM(A.msg, pb, sizeof pb);
}

static void test_busy_bus_is_retried(void) {
    static uint8_t p[30];
    fresh(); start();
    rig_fill(p, sizeof p);
    A.busy_sends = 3;           /* the driver says "try later" three times */
    send_ok(p, sizeof p);
    CHECK_EQ(A.frames_sent, 0);
    rig_run(&rig, 30);
    CHECK_EQ(B.msg_len, sizeof p);
    CHECK_MEM(B.msg, p, sizeof p);
}

static void test_clock_wraparound(void) {
    static uint8_t p[500];
    fresh(); start();
    rig.now = 0xFFFFFF00u;
    rig_fill(p, sizeof p);
    B.cfg.st_min = 2;
    start();
    send_ok(p, sizeof p);
    rig_run(&rig, 400);         /* crosses 2^32 in the middle of the transfer */
    CHECK(rig.now < 1000u);
    CHECK_EQ(B.msg_len, sizeof p);
    CHECK_MEM(B.msg, p, sizeof p);
    CHECK_EQ(A.tx_done, 1);
}

static void test_extended_ids(void) {
    uint8_t d[8] = {0x02, 0x3E, 0x00};
    fresh();
    B.cfg.extended = 1; B.cfg.rx_id = 0x18DA00F1; B.cfg.tx_id = 0x18DAF100;
    start();
    CHECK_EQ(isotp_on_frame(&B.link, rig.now, 0x18DA00F1, 0, d, 8), 0); /* 11-bit frame, same number */
    CHECK_EQ(isotp_on_frame(&B.link, rig.now, 0x18DA00F1, 1, d, 8), 1);
    CHECK_EQ(B.msgs, 1);
}

int main(void) {
    RUN(test_single_frame_lengths);
    RUN(test_single_frame_without_padding);
    RUN(test_argument_checks);
    RUN(test_multi_frame_sizes);
    RUN(test_sequence_numbers_wrap);
    RUN(test_block_size_and_stmin);
    RUN(test_stmin_decoding);
    RUN(test_busy_and_reuse);
    RUN(test_full_duplex);
    RUN(test_busy_bus_is_retried);
    RUN(test_clock_wraparound);
    RUN(test_extended_ids);
    return TEST_REPORT();
}
