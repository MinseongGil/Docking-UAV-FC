#ifndef _ESTIMATION_H
#define _ESTIMATION_H

//#define GYRO_BIAS_ESTIMATION

extern STACK estimation_task_stack[ESTIMATION_TASK_STACK];
void Estimation_Task(void* arg);

typedef struct{
	float pN, pE;
    float vN, vE, vD, pD, phi, theta, hdot, h;
	float aN, aE, aD;
    float an;
    float psi_gps;
	float VwindN_GPS;
	float VwindE_GPS;
	float biasVair_est;
	float IAS_estimation;
	float psi_LF;
}ESTIMATION;



int kf3_N(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int kf3_E(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int kf3_D(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int kf4_N(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int kf4_E(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int kf4_D(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag);
int EKF_Wind_Bias_Estimation(float VgndN, float VgndE, float Vair_meas, float *VwindN_est, float *VwindE_est, float *bias_est, float Pcheck[]);

int kf_gps_N(float p_meas, float v_meas, float *a_est, float sqrtP[]);
int kf_gps_E(float p_meas, float v_meas, float *a_est, float sqrtP[]);
int kf_gps_H(float p_meas, float v_meas, float *a_est, float sqrtP[]);
int kf_long1(float ah_asphi_meas, float q_meas, float Vair, float *BiasQ_est, float sqrtP[]);
int kf_lat(float as_meas, float p_meas, float r_meas, float Vair, float *BiasP_est, float *BiasR_est, float sqrtP[]);


#endif //_ESTIMATION_H