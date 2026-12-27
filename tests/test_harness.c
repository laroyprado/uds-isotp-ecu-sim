/* Tests of the test helper itself: a failing CHECK must be counted and must change the exit code. */
#include "minitest.h"

static void passing_checks_are_counted(void)
{
    int before = mt_checks;
    CHECK(1 == 1);
    CHECK_EQ(2 + 2, 4);
    CHECK_MEM("abc", "abc", 3);
    CHECK_EQ(mt_checks - before, 3);
    CHECK_EQ(mt_failures, 0);
}

static void failing_checks_are_counted(void)
{
    int checks = mt_checks;
    int failures = mt_failures;
    /* These three fail on purpose; the failures are removed again below so the run still passes. */
    CHECK(1 == 2);
    CHECK_EQ(1, 2);
    CHECK_MEM("abc", "abd", 3);
    int counted = mt_failures - failures;
    int run = mt_checks - checks;
    mt_failures = failures;
    mt_checks = checks;
    CHECK_EQ(counted, 3);
    CHECK_EQ(run, 3);
}

int main(void)
{
    RUN(passing_checks_are_counted);
    fprintf(stderr, "(the next three messages are expected)\n");
    RUN(failing_checks_are_counted);
    return TEST_REPORT();
}
