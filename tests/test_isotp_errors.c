/* ISO-TP: timeouts, aborts, malformed frames, lost and duplicated frames. */
#include "isotp_rig.h"
#include "minitest.h"

static rig_t rig;
static rig_node_t A, B;

static void fresh(void) { rig_setup(&rig, &A, &B); }
static void start(void) {
    CHECK_EQ(rig_node_start(&A), ISOTP_OK);
    CHECK_EQ(rig_node_start(&B), ISOTP_OK);
}
static void feed(rig_node_t *to, const uint8_t *d, uint8_t len) {
    isotp_on_frame(&to->link, rig.now, to->cfg.rx_id, 0, d, len);
}

static void test_n_bs_no_flow_control(void) {
    static uint8_t p[100];
    fresh(); start();
    rig_fill(p, sizeof p);
    B.cfg.rx_id = 0x555; start();        /* B never sees the frames, so no flow control comes back */
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 999);
    CHECK_EQ(A.tx_aborted, 0);
    CHECK(isotp_tx_busy(&A.link));
    rig_run(&rig, 2);
    CHECK_EQ(A.tx_aborted, 1);
    CHECK_EQ(A.tx_err, ISOTP_E_N_BS);
    CHECK(!isotp_tx_busy(&A.link));
    CHECK_EQ(A.tx_done, 0);
}

static void test_n_bs_custom_timeout(void) {
    static uint8_t p[100];
    fresh();
    A.cfg.n_bs_ms = 50;
    start();
    B.cfg.rx_id = 0x555; start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 49);
    CHECK_EQ(A.tx_aborted, 0);
    rig_run(&rig, 2);
    CHECK_EQ(A.tx_err, ISOTP_E_N_BS);
}

static void test_n_bs_after_block_end(void) {
    static uint8_t p[100];
    fresh();
    B.cfg.block_size = 3;
    start();
    rig_fill(p, sizeof p);
    B.drop_nth = 2;               /* lose the flow control that follows the first block of 3 CFs */
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 1100);
    CHECK_EQ(A.tx_aborted, 1);
    CHECK_EQ(A.tx_err, ISOTP_E_N_BS);
    CHECK_EQ(A.frames_sent, 1 + 3);
    /* B waits for the next CF and gives up too */
    CHECK_EQ(B.rx_aborted, 1);
    CHECK_EQ(B.rx_err, ISOTP_E_N_CR);
    CHECK_EQ(B.msgs, 0);
}

static void test_n_cr_missing_last_consecutive_frame(void) {
    static uint8_t p[100];
    fresh(); start();
    rig_fill(p, sizeof p);
    A.drop_nth = 15;              /* FF + 14 CFs: lose the last one */
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 990);
    CHECK_EQ(B.rx_aborted, 0);
    rig_run(&rig, 30);
    CHECK_EQ(B.rx_aborted, 1);
    CHECK_EQ(B.rx_err, ISOTP_E_N_CR);
    CHECK_EQ(B.msgs, 0);          /* a partial message is never delivered */
    CHECK(!isotp_rx_busy(&B.link));
    CHECK_EQ(A.tx_done, 1);       /* the sender cannot know: BS 0 means no more flow control */
}

static void test_lost_middle_frame_is_seen_by_the_sequence_number(void) {
    static uint8_t p[100];
    fresh(); start();
    rig_fill(p, sizeof p);
    A.drop_nth = 3;               /* lose the second CF; the third one arrives with SN 3 instead of 2 */
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 20);
    CHECK_EQ(B.rx_aborted, 1);
    CHECK_EQ(B.rx_err, ISOTP_E_WRONG_SN);
    CHECK_EQ(B.msgs, 0);
}

static void test_lost_first_frame(void) {
    static uint8_t p[100];
    fresh(); start();
    A.drop_nth = 1;
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 1100);
    CHECK_EQ(A.tx_err, ISOTP_E_N_BS);
    CHECK_EQ(B.rx_aborted, 0);    /* B never knew */
    CHECK_EQ(B.msgs, 0);
}

static void test_lost_flow_control(void) {
    static uint8_t p[100];
    fresh(); start();
    B.drop_nth = 1;
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 1100);
    CHECK_EQ(A.tx_err, ISOTP_E_N_BS);
    CHECK_EQ(B.rx_err, ISOTP_E_N_CR);
    CHECK_EQ(B.msgs, 0);
}

static void test_duplicated_consecutive_frame(void) {
    static uint8_t p[100];
    fresh(); start();
    rig_fill(p, sizeof p);
    A.dup_nth = 3;
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 20);
    CHECK_EQ(B.rx_aborted, 1);
    CHECK_EQ(B.rx_err, ISOTP_E_WRONG_SN);
    CHECK_EQ(B.msgs, 0);
}

static void test_recovery_after_abort(void) {
    static uint8_t p[100];
    fresh(); start();
    rig_fill(p, sizeof p);
    A.drop_nth = 3;
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 1100);
    CHECK_EQ(B.msgs, 0);
    A.drop_nth = 0;
    CHECK_EQ(isotp_send(&A.link, rig.now, p, sizeof p), ISOTP_OK);
    rig_run(&rig, 30);
    CHECK_EQ(B.msgs, 1);
    CHECK_MEM(B.msg, p, sizeof p);
}

static void test_wrong_sequence_number(void) {
    fresh(); start();
    uint8_t ff[8] = {0x10, 20, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    rig_run(&rig, 1);
    uint8_t cf[8] = {0x22, 7, 8, 9, 10, 11, 12, 13};   /* should be 0x21 */
    feed(&B, cf, 8);
    CHECK_EQ(B.rx_err, ISOTP_E_WRONG_SN);
    CHECK(!isotp_rx_busy(&B.link));
}

static void test_single_frame_interrupts_reception(void) {
    fresh(); start();
    uint8_t ff[8] = {0x10, 20, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    uint8_t sf[8] = {0x02, 0x3E, 0x00, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC};
    feed(&B, sf, 8);
    CHECK_EQ(B.rx_err, ISOTP_E_UNEXP_PDU);
    CHECK_EQ(B.msgs, 1);                   /* the SF is still delivered */
    CHECK_EQ(B.msg_len, 2);
    CHECK(!isotp_rx_busy(&B.link));
}

static void test_first_frame_restarts_reception(void) {
    fresh(); start();
    uint8_t ff[8] = {0x10, 20, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    uint8_t ff2[8] = {0x10, 10, 9, 9, 9, 9, 9, 9};
    feed(&B, ff2, 8);
    CHECK_EQ(B.rx_err, ISOTP_E_UNEXP_PDU);
    CHECK(isotp_rx_busy(&B.link));
    uint8_t cf[8] = {0x21, 7, 7, 7, 7, 0xCC, 0xCC, 0xCC};
    feed(&B, cf, 8);
    CHECK_EQ(B.msgs, 1);
    CHECK_EQ(B.msg_len, 10);
    CHECK_EQ(B.msg[0], 9);
    CHECK_EQ(B.msg[9], 7);
}

static void test_buffer_overflow(void) {
    static uint8_t p[300];
    fresh();
    B.cfg.rx_cap = 200;
    start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    rig_run(&rig, 20);
    CHECK_EQ(B.rx_aborted, 1);
    CHECK_EQ(B.rx_err, ISOTP_E_BUF_OVFLW);
    CHECK_EQ(A.tx_aborted, 1);
    CHECK_EQ(A.tx_err, ISOTP_E_BUF_OVFLW);
    CHECK_EQ(B.sent[0].data[0], 0x32);      /* FC, flow status 2 */
    CHECK_EQ(A.frames_sent, 1);             /* no CF was sent */
    CHECK(!isotp_rx_busy(&B.link));
}

static void test_flow_control_wait(void) {
    static uint8_t p[50];
    fresh();
    B.cfg.rx_id = 0x555; start();           /* we play the receiver by hand */
    isotp_send(&A.link, rig.now, p, sizeof p);
    uint8_t wait[3] = {0x31, 0, 0}, cts[3] = {0x30, 0, 0};
    for (int i = 0; i < 10; i++) { rig_run(&rig, 100); feed(&A, wait, 3); }   /* 10 WAITs, each re-arms N_Bs */
    CHECK_EQ(A.tx_aborted, 0);
    feed(&A, cts, 3);
    CHECK_EQ(A.tx_done, 1);
}

static void test_too_many_flow_control_waits(void) {
    static uint8_t p[50];
    fresh();
    A.cfg.max_fc_wait = 3;
    start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    uint8_t wait[3] = {0x31, 0, 0};
    for (int i = 0; i < 4; i++) feed(&A, wait, 3);
    CHECK_EQ(A.tx_err, ISOTP_E_WFT_OVRN);
}

static void test_invalid_flow_status(void) {
    static uint8_t p[50];
    fresh(); start();
    B.cfg.rx_id = 0x555; start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    uint8_t bad[3] = {0x35, 0, 0};
    feed(&A, bad, 3);
    CHECK_EQ(A.tx_err, ISOTP_E_INVALID_FS);
}

static void test_short_flow_control(void) {
    static uint8_t p[50];
    fresh(); start();
    B.cfg.rx_id = 0x555; start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    uint8_t shorty[2] = {0x30, 0};
    feed(&A, shorty, 2);
    CHECK_EQ(A.tx_err, ISOTP_E_DLC);
}

static void test_send_side_timeouts(void) {
    static uint8_t p[10];
    fresh();
    A.cfg.n_as_ms = 40;
    start();
    A.busy_forever = 1;
    isotp_send(&A.link, rig.now, p, 3);
    rig_run(&rig, 39);
    CHECK_EQ(A.tx_aborted, 0);
    rig_run(&rig, 2);
    CHECK_EQ(A.tx_err, ISOTP_E_N_AS);

    fresh();                                /* receiver cannot send its flow control: N_Ar */
    B.cfg.n_ar_ms = 30;
    start();
    B.busy_forever = 1;
    static uint8_t q[60];
    isotp_send(&A.link, rig.now, q, sizeof q);
    rig_run(&rig, 35);
    CHECK_EQ(B.rx_err, ISOTP_E_N_AR);
    CHECK_EQ(B.rx_aborted, 1);
}

static void test_hard_send_error(void) {
    static uint8_t p[10];
    fresh(); start();
    A.fail_send = 1;
    isotp_send(&A.link, rig.now, p, 3);
    CHECK_EQ(A.tx_err, ISOTP_E_BUS);
    CHECK(!isotp_tx_busy(&A.link));
}

static void test_ignored_frames(void) {
    fresh(); start();
    uint8_t d[8] = {0};
    CHECK_EQ(isotp_on_frame(&B.link, rig.now, 0x123, 0, d, 8), 0);   /* not our id */
    d[0] = 0x21;                                                     /* CF without a FF */
    feed(&B, d, 8);
    d[0] = 0x30;                                                     /* FC without a transfer */
    feed(&B, d, 8);
    d[0] = 0x40;                                                     /* reserved PCI */
    feed(&B, d, 8);
    d[0] = 0x00;                                                     /* SF of length 0 */
    feed(&B, d, 8);
    d[0] = 0x08;                                                     /* SF of length 8 does not exist */
    feed(&B, d, 8);
    d[0] = 0x05;                                                     /* SF says 5 bytes, frame has 3 */
    feed(&B, d, 3);
    d[0] = 0x10; d[1] = 0x05;                                        /* FF that should have been an SF */
    feed(&B, d, 8);
    CHECK_EQ(isotp_on_frame(&B.link, rig.now, 0x7E0, 0, d, 0), 1);   /* empty frame */
    CHECK_EQ(B.msgs, 0);
    CHECK_EQ(B.rx_aborted, 0);
    CHECK_EQ(isotp_stats(&B.link)->rx_ignored, 8);
    CHECK_EQ(B.frames_sent, 0);
}

static void test_single_frame_only_link(void) {
    fresh();
    B.cfg.single_frame_only = 1;
    start();
    uint8_t ff[8] = {0x10, 20, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    CHECK_EQ(B.frames_sent, 0);             /* no flow control on functional addressing */
    CHECK(!isotp_rx_busy(&B.link));
    uint8_t sf[8] = {0x01, 0x3E};
    feed(&B, sf, 8);
    CHECK_EQ(B.msgs, 1);
}

static void test_stmin_violation_counter(void) {
    static uint8_t p[100];
    fresh();
    B.cfg.st_min = 10;
    start();
    A.cfg.padding = 1;
    /* A is a well behaved sender that obeys STmin, so run it by hand without pacing instead */
    uint8_t ff[8] = {0x10, 30, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    rig_run(&rig, 1);
    uint8_t cf1[8] = {0x21, 1, 2, 3, 4, 5, 6, 7};
    uint8_t cf2[8] = {0x22, 1, 2, 3, 4, 5, 6, 7};
    feed(&B, cf1, 8);
    rig.now += 2;
    feed(&B, cf2, 8);                      /* 2 ms after the previous CF, STmin asked for 10 */
    CHECK_EQ(isotp_stats(&B.link)->stmin_violations, 1);
    CHECK_EQ(B.rx_aborted, 0);             /* tolerated by default */
    (void)p;
}

static void test_strict_stmin_aborts(void) {
    fresh();
    B.cfg.st_min = 10;
    B.cfg.strict_stmin = 1;
    start();
    uint8_t ff[8] = {0x10, 30, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    rig_run(&rig, 1);
    uint8_t cf1[8] = {0x21, 1, 2, 3, 4, 5, 6, 7};
    uint8_t cf2[8] = {0x22, 1, 2, 3, 4, 5, 6, 7};
    feed(&B, cf1, 8);
    rig.now += 2;
    feed(&B, cf2, 8);
    CHECK_EQ(B.rx_err, ISOTP_E_STMIN);
    CHECK_EQ(B.msgs, 0);
}

static void test_short_consecutive_frame(void) {
    fresh(); start();
    uint8_t ff[8] = {0x10, 20, 1, 2, 3, 4, 5, 6};
    feed(&B, ff, 8);
    rig_run(&rig, 1);
    uint8_t cf[3] = {0x21, 7, 8};          /* 7 data bytes are needed */
    feed(&B, cf, 3);
    CHECK_EQ(B.rx_err, ISOTP_E_DLC);
}

static void test_reset(void) {
    static uint8_t p[100];
    fresh(); start();
    B.cfg.rx_id = 0x555; start();
    isotp_send(&A.link, rig.now, p, sizeof p);
    CHECK(isotp_tx_busy(&A.link));
    isotp_reset(&A.link);
    CHECK(!isotp_tx_busy(&A.link));
    CHECK_EQ(A.tx_aborted, 0);              /* reset is silent */
    rig_run(&rig, 1200);
    CHECK_EQ(A.tx_aborted, 0);
}

int main(void) {
    RUN(test_n_bs_no_flow_control);
    RUN(test_n_bs_custom_timeout);
    RUN(test_n_bs_after_block_end);
    RUN(test_n_cr_missing_last_consecutive_frame);
    RUN(test_lost_middle_frame_is_seen_by_the_sequence_number);
    RUN(test_lost_first_frame);
    RUN(test_lost_flow_control);
    RUN(test_duplicated_consecutive_frame);
    RUN(test_recovery_after_abort);
    RUN(test_wrong_sequence_number);
    RUN(test_single_frame_interrupts_reception);
    RUN(test_first_frame_restarts_reception);
    RUN(test_buffer_overflow);
    RUN(test_flow_control_wait);
    RUN(test_too_many_flow_control_waits);
    RUN(test_invalid_flow_status);
    RUN(test_short_flow_control);
    RUN(test_send_side_timeouts);
    RUN(test_hard_send_error);
    RUN(test_ignored_frames);
    RUN(test_single_frame_only_link);
    RUN(test_stmin_violation_counter);
    RUN(test_strict_stmin_aborts);
    RUN(test_short_consecutive_frame);
    RUN(test_reset);
    return TEST_REPORT();
}
