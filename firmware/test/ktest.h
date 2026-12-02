#ifndef KTEST_H
#define KTEST_H
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
extern int k_pass, k_fail;
#define CHECK(cond, ...) do { \
    if (cond) { k_pass++; } else { k_fail++; \
        printf("  FAIL %s:%d  ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)
#define CHECK_NEAR(a, b, tol, ...) do { \
    double _a = (double)(a), _b = (double)(b); \
    if (fabs(_a - _b) <= (tol)) { k_pass++; } else { k_fail++; \
        printf("  FAIL %s:%d  got %.4f want %.4f (tol %.4f)  ", __FILE__, __LINE__, _a, _b, (double)(tol)); \
        printf(__VA_ARGS__); printf("\n"); } \
} while (0)
#define SUITE(name) printf("== %s\n", name)
#endif
