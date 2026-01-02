#ifndef _MATRIX_H
#define _MATRIX_H

#define R2D_FLOAT 57.2958f
#define R2D_DOUBLE 57.295779513
#define D2R_FLOAT 0.017453f
#define D2R_DOUBLE 0.01745329252

#define PI_FLOAT 3.141593f
#define PI_DOUBLE	3.141592654

#define N1 5
#define N2 10
int madd(float a[], float b[], float c[], int row, int col);
int msub(float a[], float b[], float c[], int row, int col);
int msca(float factor, float a[], float b[], int row, int col);
int mmul(float a[], float b[], float c[], int row_a, int col_a, int row_b, int col_b);
int mtra(float a[], float a_t[], int row, int col);
int minver(float a[], float inv_a[], int n);
void set_identity(float a[], float b[][N2], int n);
void pivot(float b[][N2],int k,int n);
float absolute(float a);
float vec_dot(float a[], float b[], int M);
float vec_norm(float a[], int M);
int vec_cross3(float a[3],float b[3],float c[3]);


float min(float u1, float u2);
float max(float u1, float u2);
float unwrap(float psi);

#define MAX(x,y) (x>y?x:y)
#define MIN(x,y) (x<y?x:y)


#endif //_MATRIX_H