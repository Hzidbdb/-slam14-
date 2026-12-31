#include <string.h>
#include <math.h>
#include "mat.h"
#include "vec.h"

// y = A * x   A[m×n], x[n], y[m] 矩阵向量乘法
void mat_vec_mul(const double *restrict A, const double *restrict x,
                 double *restrict y, int m, int n)
{
    for (int i = 0; i < m; i++) {
        y[i] = dot(A + i * n, x, n);
    }
}

// C = A * B   A[m×k], B[k×n], C[m×n]矩阵乘法
void mat_mul(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int k, int n)
{
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < n; j++) {
            double s = 0.0;
            for (int p = 0; p < k; p++) {
                s += A[i * k + p] * B[p * n + j];
            }
            C[i * n + j] = s;
        }
    }
}

// B = A^T   A[m×n], B[n×m] 转置矩阵
void mat_transpose(const double *restrict A, double *restrict B, int m, int n)
{
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < n; j++) {
            B[j * m + i] = A[i * n + j];
        }
    }
}

// C = A + B A[m×n], B[m×n], C[m×n]矩阵加法
void mat_add(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int n)
{
    int total = m * n;
    for (int i = 0; i < total; i++) {
        C[i] = A[i] + B[i];
    }
}

// C = A - B A[m×n], B[m×n], C[m×n]矩阵减法
void mat_sub(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int n)
{
    int total = m * n;
    for (int i = 0; i < total; i++) {
        C[i] = A[i] - B[i];
    }
}

// out = A * x + y    A[m×n], x[n], y[m], out[m] 矩阵乘加
void mat_vec_madd(const double *restrict A, const double *restrict x,
                  const double *restrict y, double *restrict out, int m, int n)
{
    for (int i = 0; i < m; i++) {
        out[i] = dot(A + i * n, x, n) + y[i];
    }
}

// A = A + alpha * x * x^T   rank-1 update A[n×n], x[n], alpha标量
void mat_rank1_update(double *restrict A, const double *restrict x,
                      double alpha, int n)
{
    for (int i = 0; i < n; i++) {
        double ai = alpha * x[i];
        for (int j = 0; j < n; j++) {
            A[i * n + j] += ai * x[j];
        }
    }
}


// 高斯消元法求解线性方程组 Ax = b，A是n×n矩阵，x是未知向量，b是常数向量
static int find_pivot(const double *A, int n, int col)
{
    int best = col;
    double best_val = fabs(A[col * n + col]);
    for (int row = col + 1; row < n; row++) {
        double v = fabs(A[row * n + col]);
        if (v > best_val) {
            best_val = v;
            best = row;
        }
    }
    return best;
}
// 交换矩阵A的两行以及对应的向量b的元素
static void swap_rows(double *A, double *b, int n, int r1, int r2)
{
    if (r1 == r2) return;
    for (int j = 0; j < n; j++) {
        double tmp = A[r1 * n + j];
        A[r1 * n + j] = A[r2 * n + j];
        A[r2 * n + j] = tmp;
    }
    double tmp = b[r1];
    b[r1] = b[r2];
    b[r2] = tmp;
}
// 返回0表示成功，-1表示维度无效或矩阵奇异
int mat_solve(double *A, double *x, const double *b, int n)
{
    if (n <= 0) return -1;

    // copy b into x (will be transformed into the solution)
    memcpy(x, b, (size_t)n * sizeof(double));

    // forward elimination
    for (int col = 0; col < n; col++) {
        int pivot = find_pivot(A, n, col);
        if (fabs(A[pivot * n + col]) < 1e-15) return -1;  // singular
        swap_rows(A, x, n, col, pivot);

        double piv = A[col * n + col];
        for (int row = col + 1; row < n; row++) {
            double factor = A[row * n + col] / piv;
            A[row * n + col] = 0.0;
            for (int j = col + 1; j < n; j++) {
                A[row * n + j] -= factor * A[col * n + j];
            }
            x[row] -= factor * x[col];
        }
    }

    // back substitution
    for (int i = n - 1; i >= 0; i--) {
        double s = x[i];
        for (int j = i + 1; j < n; j++) {
            s -= A[i * n + j] * x[j];
        }
        x[i] = s / A[i * n + i];
    }
    return 0;
}
