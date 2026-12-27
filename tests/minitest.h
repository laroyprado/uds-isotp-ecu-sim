/* A very small test helper for C and C++: no dependencies, works with any compiler. */
#ifndef MINITEST_H
#define MINITEST_H
#include <stdio.h>
#include <string.h>

static int mt_failures = 0;
static int mt_checks = 0;

#define CHECK(cond) do { mt_checks++; if (!(cond)) { \
    fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); mt_failures++; } } while (0)

#define CHECK_EQ(a, b) do { long long mt_a = (long long)(a), mt_b = (long long)(b); mt_checks++; \
    if (mt_a != mt_b) { fprintf(stderr, "%s:%d: %s == %s failed (%lld vs %lld)\n", \
    __FILE__, __LINE__, #a, #b, mt_a, mt_b); mt_failures++; } } while (0)

#define CHECK_MEM(a, b, n) do { mt_checks++; if (memcmp((a), (b), (n)) != 0) { \
    fprintf(stderr, "%s:%d: memory differs: %s vs %s (%d bytes)\n", __FILE__, __LINE__, #a, #b, (int)(n)); \
    mt_failures++; } } while (0)

#define RUN(fn) do { printf("  %s\n", #fn); fn(); } while (0)

#define TEST_REPORT() (printf("%d checks, %d failed\n", mt_checks, mt_failures), mt_failures ? 1 : 0)

#endif
