/* ISO-TP: randomised tests with a fixed seed. They check properties, not exact traces:
 *  - random garbage never crashes a link or writes outside its buffer
 *  - a message is either delivered intact or not delivered at all, whatever the bus loses */
#include "isotp_rig.h"
#include "minitest.h"

static rig_t rig;
static rig_node_t A, B;

static void test_random_frames_do_not_break_the_link(void) {
    rig_setup(&rig, &A, &B);
    B.cfg.rx_cap = 300;
    B.cfg.block_size = 4;
    rig_node_start(&A); rig_node_start(&B);
    for (int i = 0; i < 200000; i++) {
        uint8_t d[8]; uint8_t len = (uint8_t)(rig_rand() % 10);   /* includes 9 and 0 */
        rig_fill(d, 8);
        if (rig_rand() % 3) d[0] = (uint8_t)((rig_rand() % 5) << 4 | (rig_rand() & 0x0F)); /* mostly valid PCI types */
        if ((d[0] >> 4) == 1 && rig_rand() % 2) d[1] = (uint8_t)(rig_rand() % 8);          /* FF with small/large DL */
        rig.now += rig_rand() % 40;
        isotp_on_frame(&B.link, rig.now, 0x7E0, 0, d, len);
        if (i % 7 == 0) isotp_poll(&B.link, rig.now);
        B.out->head = B.out->tail;                                 /* discard its flow control */
        if (B.msgs) CHECK(B.msg_len >= 1 && B.msg_len <= 300);
        B.msgs = 0;
    }
    CHECK(rig_canaries_ok(&B));
}

static void test_random_transfers_with_random_parameters(void) {
    static uint8_t p[ISOTP_MAX_MESSAGE];
    int delivered = 0;
    for (int i = 0; i < 400; i++) {
        rig_setup(&rig, &A, &B);
        B.cfg.block_size = (uint8_t)(rig_rand() % 6);
        B.cfg.st_min = (uint8_t)(rig_rand() % 4 == 0 ? 0xF1 + rig_rand() % 9 : rig_rand() % 4);
        A.cfg.padding = (uint8_t)(rig_rand() & 1);
        rig_node_start(&A); rig_node_start(&B);
        uint16_t n = (uint16_t)(1 + rig_rand() % (rig_rand() % 4 == 0 ? 4095 : 100));
        rig_fill(p, n);
        A.busy_sends = (int)(rig_rand() % 3);
        CHECK_EQ(isotp_send(&A.link, rig.now, p, n), ISOTP_OK);
        rig_run(&rig, 3000);
        CHECK_EQ(B.msgs, 1);
        CHECK_EQ(B.msg_len, n);
        CHECK_MEM(B.msg, p, n);
        CHECK_EQ(A.tx_done, 1);
        if (B.msgs == 1) delivered++;
        CHECK(rig_canaries_ok(&B));
    }
    CHECK_EQ(delivered, 400);
}

/* Drop, duplicate or lose frames at random: a message must never arrive damaged. */
static void test_lossy_bus_never_delivers_damaged_messages(void) {
    static uint8_t p[1500];
    int ok = 0, lost = 0;
    for (int i = 0; i < 300; i++) {
        rig_setup(&rig, &A, &B);
        B.cfg.block_size = (uint8_t)(rig_rand() % 5);
        A.cfg.n_bs_ms = 100; B.cfg.n_cr_ms = 100;
        rig_node_start(&A); rig_node_start(&B);
        uint16_t n = (uint16_t)(8 + rig_rand() % 1400);
        rig_fill(p, n);
        int frames = 1 + (n - 6 + 6) / 7;
        if (rig_rand() % 2) A.drop_nth = 1 + (int)(rig_rand() % (uint32_t)frames);
        if (rig_rand() % 3 == 0) A.dup_nth = 1 + (int)(rig_rand() % (uint32_t)frames);
        if (rig_rand() % 3 == 0) B.drop_nth = 1 + (int)(rig_rand() % 3);
        CHECK_EQ(isotp_send(&A.link, rig.now, p, n), ISOTP_OK);
        rig_run(&rig, 600);
        if (B.msgs) {
            CHECK_EQ(B.msgs, 1);
            CHECK_EQ(B.msg_len, n);
            CHECK_MEM(B.msg, p, n);
            ok++;
        } else {
            lost++;
            CHECK(B.rx_aborted > 0 || A.tx_aborted > 0 || isotp_rx_busy(&B.link) == 0);
        }
        CHECK(!isotp_tx_busy(&A.link));        /* nobody is stuck after the timeouts */
        CHECK(!isotp_rx_busy(&B.link));
        CHECK(rig_canaries_ok(&B));
    }
    CHECK(ok > 50);
    CHECK(lost > 50);
}

int main(void) {
    RUN(test_random_frames_do_not_break_the_link);
    RUN(test_random_transfers_with_random_parameters);
    RUN(test_lossy_bus_never_delivers_damaged_messages);
    return TEST_REPORT();
}
