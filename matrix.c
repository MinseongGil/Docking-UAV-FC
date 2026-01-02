#include "pch.h"


//
static int i,j,k,m,r, row_c,col_c;
static float amax, w, w1, w2;

/* Matrix Addition */
int madd(float a[], float b[], float c[], int row, int col)
{
	if(col<1 || row <1) return(999);
	for(i=0;i<row;i++){
		for(j=0;j<col;j++){
			c[i*col+j]=a[i*col+j]+b[i*col+j];
		}
	}
	return(0);
}

/* Matrix Subtraction */
int msub(float a[], float b[], float c[], int row, int col)
{
	if(col<1 || row<1) return(999);
	for(i=0;i<row;i++){
		for(j=0;j<col;j++){
			c[i*col+j]=a[i*col+j]-b[i*col+j];
		}
	}
	return(0);
}

/* Matrix Scaling */
int msca(float factor, float a[], float b[], int row, int col)
{
	if(col<1 || row<1) return(999);
	for(i=0;i<row;i++){
		for(j=0;j<col;j++){
			b[i*col+j]=factor*a[i*col+j];
		}
	}
	return(0);
}

/* Matrix Multiplication */
int mmul(float a[], float b[], float c[], int row_a, int col_a, int row_b, int col_b)
{
	row_c=row_a;
	col_c=col_b;
	if(row_c<1 || row_b<1 || col_c<1 || col_a!=row_b) return(999);

	for(i=0;i<row_c;i++){
		for(j=0;j<col_c;j++){
			w=0.0;
			for(k=0;k<row_b;k++) w+=a[i*col_a+k]*b[k*col_b+j];
			c[i*col_c+j]=w;
		}
	}
	return(0);
}

/* Matrix Transposition */
int mtra(float a[], float a_t[], int row, int col)
{
	if(row<1 || col<1) return(999);
	for(i=0; i<row; i++){
		for(j=0; j<col; j++){
			a_t[j*row+i]=a[i*col+j];
		}
	}
	return(0);
}

/* Matrix Inverse - Gauss-Jourdan method */
int minver(float a[], float inv_a[], int n)
{
	static float b[N1][N2];
	set_identity(a,b,n);

	for(k=0;k<n;k++){
		pivot(b,k,n);
		w1=b[k][k];
		for(i=0;i<n*2;i++){
			if (fabs(w1)>0.0001f)	b[k][i]/=w1;
		}
		for(i=0;i<n;i++){
			if(k==i) continue;
			w2=b[i][k];
			for(j=0;j<n*2;j++)
			b[i][j]-=w2*b[k][j];
		}
	}

	for(i=0;i<n;i++){
		for(j=0;j<n;j++){
			inv_a[i*n+j]=b[i][n+j];
		}
	}
	return(0);
}

void set_identity(float a[], float b[][N2], int n)
{
	for(i=0;i<n;i++){
		for(j=0;j<n;j++){
			b[i][j]=a[i*n+j];
		}
	}

	for(i=0;i<n;i++){
		for(j=n;j<(n*2);j++){
			if(i==(j-n)) b[i][j]=1.0;
			else         b[i][j]=0.0;
		}
	}
}

void pivot(float b[][N2],int k,int n)
{
	amax=fabs(b[k][k]);
	for(m=k,r=k;r<n;r++){
		if(amax<fabs(b[r][k])){
			amax=fabs(b[r][k]);
			m=r;
		}
	}

	if(amax==0.0f){
		return;
	}
	else if (m!=k){
		for(r=k;r<2*n;r++){
			w=b[k][r];
			b[k][r]=b[m][r];
			b[m][r]=w;
		}
	}
}

float absolute(float a)
{
	float b;

	if(a>0.0f) b=a;
	else b=-a;

	return b;
}

float vec_dot(float a[], float b[], int M)
{
	int i;
	float sum=0.0;

	for (i=0;i<M;i++){
		sum = sum + a[i]*b[i];
	}
	return(sum);
}

float vec_norm(float a[], int M)
{
	int i;
	float sum = 0.0;

	for(i=0;i<M;i++){
		sum = sum + a[i]*a[i];
	}
	return(sqrt(sum));
}

int vec_cross3(float a[3],float b[3],float c[3])
{
	c[0] = a[1]*b[2]-a[2]*b[1];
	c[1] = a[2]*b[0]-a[0]*b[2];
	c[2] = a[0]*b[1]-a[1]*b[0];

	return(0);
}

float min(float u1, float u2)
{
    float y;
    if(u1<u2) y = u1;
    else y = u2;
    return(y);
}

float max(float u1, float u2)
{
    float y;
    if(u1>u2) y = u1;
    else y = u2;
    return(y);
}

float unwrap(float psi) 
{
	static int n = 0;
	static float psi_prev = 0.0;
	static int start = 1;
	
	if (start) {
		start = 0;
	}
	else {
		if ((psi_prev - psi) > + D2R32(340.0f)) n++;
		if ((psi_prev - psi) < -D2R32(340.0f)) n--;
		if (fabs(n) > 1e6) n = 0;
	}
	psi_prev = psi;
	psi += (2 * PI32*n);
	
	return psi;
}
