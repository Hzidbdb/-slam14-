#include <stdio.h>
#include "vec.h"
#include "math.h"
//restrict加多路向量点积计算
double vec_dot(const double *restrict a,const double *restrict b,int n){
    double s0 =0.0., s1 =0.0., s2 =0.0., s3 =0.0.;
    int i=0;
    for(;i+3<n;i+=4){
        s0 += a[i] * b[i];
        s1 += a[i+1] * b[i+1];
        s2 += a[i+2] * b[i+2];
        s3 += a[i+3] * b[i+3];
    }
  return s0 + s1 + s2 + s3;
}
//向量加法
void vec_add(const double *restrict a, const double *restrict b, double *restrict out, int n) {
    for (int i = 0; i < n; i++) {
        out[i] = a[i] + b[i];
    }
}
//向量减法
void vec_remove(const double *restrict a,const double *restrict b,double *restrict out,int n){
  for(int i=0;i<n;i++){
    out[i]=a[i]-b[i];
  }
}
//向量叉积
 void vec_cross(const double a[3], const double b[3], double out[3])
  {
      out[0] = a[1] * b[2] - a[2] * b[1];
      out[1] = a[2] * b[0] - a[0] * b[2];
      out[2] = a[0] * b[1] - a[1] * b[0];
  }

  //L2范数
  double vec_L2(const double *restrict a, int n) {
     double sum = sqrt(dot(a, a, n));
     return sum;
  }
