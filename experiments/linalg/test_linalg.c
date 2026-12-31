#include <math.h>
#include <stdio.h>
#include "mat.h"
#include "vec.h"

static int failures;

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "line %d: %s\n", __LINE__, #expr); \
        failures++; \
    } \
} while (0)

static void test_vectors(void)
{
    const double a[] = {1,2,3,4,5,6,7,8,9}, b[] = {2,3,4,5,6,7,8,9,10};
    // 与最直接的逐项累加对照，覆盖四路展开后的各种余数。
    double sum = 0;
    for (int n = 0; n <= 9; n++) {
        if (n > 0) sum += a[n-1] * b[n-1];
        CHECK(vec_dot(a, b, n) == sum);
        CHECK(dot(a, b, n) == sum);
    }
    double v[3];
    vec_add(a, b, v, 3);
    CHECK(v[0] == 3 && v[1] == 5 && v[2] == 7);
    vec_remove(a, b, v, 3);
    CHECK(v[0] == -1 && v[1] == -1 && v[2] == -1);
    vec_cross(a, b, v);
    CHECK(v[0] == -1 && v[1] == 2 && v[2] == -1);
    CHECK(fabs(vec_L2(a, 3) - sqrt(14.0)) < 1e-12);
}

static void test_matrices(void)
{
    const double A[] = {1,2,3, 4,5,6}, x[] = {1,0,2}, y[] = {-1,3};
    double v[2], At[6], G[4];
    mat_vec_mul(A, x, v, 2, 3);
    CHECK(v[0] == 7 && v[1] == 16);
    mat_vec_madd(A, x, y, v, 2, 3);
    CHECK(v[0] == 6 && v[1] == 19);
    mat_transpose(A, At, 2, 3);
    mat_mul(A, At, G, 2, 3, 2);
    CHECK(G[0] == 14 && G[1] == 32 && G[2] == 32 && G[3] == 77);

    // 把 A 的三列分别取出来做外积，累加后应与 A·Aᵀ 相等。
    double H[4] = {0}, total[4], delta[4];
    for (int i = 0; i < 3; i++) mat_rank1_update(H, At + 2*i, 1.0, 2);
    mat_add(G, H, total, 2, 2);
    mat_sub(G, H, delta, 2, 2);
    for (int i = 0; i < 4; i++) {
        CHECK(total[i] == 2 * G[i]);
        CHECK(delta[i] == 0);
    }
}

static void test_solve(void)
{
    double A[] = {0,2, 1,3}, singular[] = {1,2, 2,4}, x[2];
    const double b[] = {4,7};
    CHECK(mat_solve(A, x, b, 2) == 0);  // 首个主元为 0，必须交换两行
    CHECK(x[0] == 1 && x[1] == 2);
    CHECK(mat_solve(singular, x, b, 2) == -1);
    CHECK(mat_solve(A, x, b, 0) == -1);
}

int main(void)
{
    test_vectors();
    test_matrices();
    test_solve();
    return failures ? 1 : 0;
}
