#ifndef VEC_H
#define VEC_H

double vec_dot(const double *restrict a, const double *restrict b, int n);
double dot(const double *restrict a, const double *restrict b, int n);
void vec_add(const double *restrict a, const double *restrict b, double *restrict out, int n);
void vec_remove(const double *restrict a, const double *restrict b, double *restrict out, int n);
void vec_cross(const double a[3], const double b[3], double out[3]);
double vec_L2(const double *restrict a, int n);

#endif // VEC_H
