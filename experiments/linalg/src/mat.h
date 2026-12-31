#ifndef MAT_H
#define MAT_H

// y = A * x  (A: m rows, n cols)
void mat_vec_mul(const double *restrict A, const double *restrict x,
                 double *restrict y, int m, int n);

// C = A * B  (A: m×k, B: k×n, C: m×n)
void mat_mul(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int k, int n);

// B = A^T  (A: m×n, B: n×m)
void mat_transpose(const double *restrict A, double *restrict B, int m, int n);

// C = A + B
void mat_add(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int n);

// C = A - B
void mat_sub(const double *restrict A, const double *restrict B,
             double *restrict C, int m, int n);

// out = A * x + y   (fused multiply-add, common in optimization)
void mat_vec_madd(const double *restrict A, const double *restrict x,
                  const double *restrict y, double *restrict out, int m, int n);

// solve Ax = b by Gaussian elimination with partial pivoting (A is n×n, in-place modified)
// returns 0 on success, -1 if n <= 0 or singular
int mat_solve(double *A, double *x, const double *b, int n);

// A = A + alpha * x * x^T   (rank-1 update, common in quasi-Newton / normal equations)
void mat_rank1_update(double *restrict A, const double *restrict x,
                      double alpha, int n);

#endif // MAT_H
