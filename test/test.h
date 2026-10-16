/* Minimal host-side test helpers: no framework to vendor, enough for float math.
 * A test is a void function; CHECK_* report and count failures without stopping. */
#ifndef TEST_H
#define TEST_H

#include <math.h>
#include <stdio.h>

static int test_failures;
static int test_checks;

#define CHECK(cond)                                                            \
  do {                                                                         \
    test_checks++;                                                             \
    if (!(cond)) {                                                             \
      test_failures++;                                                         \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
    }                                                                          \
  } while (0)

/* Compared in double so the check itself adds no float rounding. */
#define CHECK_NEAR(actual, expected, tol)                                      \
  do {                                                                         \
    double a_ = (double)(actual), e_ = (double)(expected);                     \
    test_checks++;                                                             \
    if (!(fabs(a_ - e_) <= (double)(tol))) {                                   \
      test_failures++;                                                         \
      printf("  FAIL %s:%d: %s = %.6g, expected %.6g +- %g\n", __FILE__,       \
             __LINE__, #actual, a_, e_, (double)(tol));                        \
    }                                                                          \
  } while (0)

#define RUN(test)                                                              \
  do {                                                                         \
    int before_ = test_failures;                                               \
    test();                                                                    \
    printf("%s %s\n", test_failures == before_ ? "ok  " : "FAIL", #test);      \
  } while (0)

#define TEST_SUMMARY()                                                         \
  (printf("\n%d checks, %d failed\n", test_checks, test_failures),            \
   test_failures ? 1 : 0)

#endif
