#include "pch.h"




#define Flag_NED_KF_GPS_Update  1
#define Flag_NED_KF_AHRS_Update 2

static float dT = 0.0f;
	
STACK estimation_task_stack[ESTIMATION_TASK_STACK];
void Estimation_Task(void* arg)
{
#ifdef PERIOD_100US
	Task_Start_Delay(30);
#else
	Task_Start_Delay(3);
#endif
	
//	
//	FLIGHTSENSOR uStrain;
//	ANALOG analog_estimation;
	ORB_POSITION position;
	ORB_VELOCITY velocity;
	ORB_AIRDATA airdata;
	ORB_BIAS bias;
	ORB_WIND wind;
	ORB_ATTITUDE_EST attitude_est;
	ORB_GYRO gyro;
	ORB_MODE mode;
	
	float wind_north = 0.0f;
	float wind_east = 0.0f;
	float indicated_airspeed_bias = 0.0f;

	
	FILTER vD_estimation_vD;
	FILTER vD_estimation_accD;
	
	float quater_seconds = 0.25f;
	float quater_seconds_counter = 0.0f;
	float Pcheck[9];
	
#ifdef GYRO_BIAS_ESTIMATION
	float accel_side = 0.0f;
	float accel_north = 0.0f;
	float accel_east = 0.0f;
	float accel_altitude = 0.0f;
	 float sqrtP[4];
#endif
	
	float gyro_p_bias = 0.0f;
	float gyro_q_bias = 0.0f;
	float gyro_r_bias = 0.0f;
	
	  
//	float aN=0.0f;
//	float aE=0.0f;
//	float aD=0.0f;
//	float vD = 0.0f;
//	float pD = 0.0f;
	Task_Start_Delay(6);
	dT = Get_Task_Period_Seconds();
	
	
	
	Initialize_Filter(&vD_estimation_vD,2.0f,0.0f,dT,LPF);
	Initialize_Filter(&vD_estimation_accD,2.0f,0.0f,dT,HPF_INTEG);
	
	Orb_Advertise((PVOID)&position,TYPE_POSITION);
	Orb_Advertise((PVOID)&velocity,TYPE_VELOCITY);
	Orb_Advertise((PVOID)&airdata,TYPE_AIRDATA);
	Orb_Advertise((PVOID)&wind,TYPE_WIND);
	Orb_Advertise((PVOID)&bias,TYPE_BIAS);
	Orb_Advertise((PVOID)&attitude_est,TYPE_ATTITUDE_EST);
	Orb_Advertise((PVOID)&gyro,TYPE_GYRO);
	Orb_Advertise((PVOID)&mode,TYPE_MODE);
	
	
	while(1)
	{
		
		//Orb_Subscribe((PVOID)&position);
		Orb_Subscribe((PVOID)&velocity);
		Orb_Subscribe((PVOID)&airdata);
		Orb_Subscribe((PVOID)&attitude_est);
		Orb_Subscribe((PVOID)&gyro);
		Orb_Subscribe((PVOID)&mode);
		if(quater_seconds_counter>quater_seconds)
		{
			if(velocity.gps_valid==GPS_ALL_VALID)// && ahrs_data_estimation.SpdOverGnd>1.0f
			{
				if(velocity.speed_over_ground>4.0f)
				{
					EKF_Wind_Bias_Estimation(velocity.velocity_north, velocity.velocity_east, 
										 airdata.indicated_airspeed_measure, 
										 &wind_north, &wind_east, 
										 &indicated_airspeed_bias, 
										 Pcheck); 
				}
#ifdef GYRO_BIAS_ESTIMATION
				kf_gps_N(position.position_north,velocity.velocity_north,&accel_north,sqrtP);
				kf_gps_E(position.position_east,velocity.velocity_east,&accel_east,sqrtP);
				kf_gps_H(position.alitude,-velocity.velocity_down,&accel_altitude,sqrtP);
				accel_side = -accel_north*sinf(attitude_est.psi_est)+accel_east*cosf(attitude_est.psi_est);
				if(airdata.indicated_airspeed>7.0f && mode.auto_manual == AUTO)
				{
					if((fabsf(gyro.p)<4.3633f) &&
					   (fabsf(gyro.q)<4.3633f) &&
						(fabsf(gyro.r)<4.3633f) &&
						(fabsf(accel_altitude)<50.0f) &&
					    (fabsf(accel_side)<50.0f))
					{
						
						kf_long1(accel_altitude+accel_side*attitude_est.phi_est, gyro.q, airdata.indicated_airspeed, &gyro_q_bias, sqrtP);
						kf_lat(accel_side, gyro.p, gyro.r, airdata.indicated_airspeed, &gyro_p_bias, &gyro_r_bias, sqrtP);
					}
				}
				
#else
				gyro_p_bias = D2R32(0.1802f);
				gyro_q_bias = D2R32(0.0186f);
				gyro_r_bias = D2R32(0.1267f);

//				gyro_p_bias = 0.0f;
//				gyro_q_bias = 0.0f;
//				gyro_r_bias = 0.0f;


#endif
				
			}
			quater_seconds_counter = 0.0f;
		}
		else
		{
			quater_seconds_counter = quater_seconds_counter+dT;
		}
		

		
		wind.wind_north = wind_north;
		wind.wind_east = wind_east;
		wind.wind = sqrtf(wind_north*wind_north+wind_east*wind_east);
		bias.indicated_airspeed_bias = indicated_airspeed_bias;
//		airdata.indicated_airspeed = airdata.indicated_airspeed_measure-airdata.indicated_airspeed_bias;
		bias.p_bias = gyro_p_bias;
		bias.q_bias = gyro_q_bias;
		bias.r_bias = gyro_r_bias;
		
		Orb_Publish((PVOID)&bias);
		Orb_Publish((PVOID)&wind);
		//		Orb_Publish((PVOID)&velocity);
		
//		if(position.gps_valid == GPS_ALL_VALID)
//		{
//			kf4_N(uStrain.pN, uStrain.vN, aN, &estimation.pN, &estimation.vN, &estimation.aN, Flag_NED_KF_GPS_Update);
//			kf4_E(uStrain.pE, uStrain.vE, aE, &estimation.pE, &estimation.vE, &estimation.aE, Flag_NED_KF_GPS_Update);
//			kf4_D(uStrain.pD, uStrain.vD, aD, &estimation.pD, &estimation.vD, &estimation.aD, Flag_NED_KF_GPS_Update);
//		}
		
//		
//		estimation.IAS_estimation = analog_estimation.IAS_measure-estimation.biasVair_est;
//		estimation.phi = Filter(&phi_estimation_roll_rate,uStrain.P_Rps) + 
//						estimation.IAS_estimation*GRAVITY_ACCELERATION_DIV_FLOAT*Filter(&phi_estimation_yaw_rate,uStrain.R_Rps);
//		estimation.vD = Filter(&vD_estimation_vD,uStrain.vD) +
//						Filter(&vD_estimation_accD,uStrain.accZ+GRAVITY_ACCELERATION_FLOAT);
//		estimation.hdot = -estimation.vD;
		
//		ENTER_CRITICALSECTION();
//		memcpy((void*)&uStrain,(void*)&ahrs_data,sizeof(FLIGHTSENSOR));
//		memcpy((void*)&analog_estimation,(void*)&analog,sizeof(ANALOG));
//		LEAVE_CRITICALSECTION();
//		
//		
//		//body2ned_Euler(uStrain.accX, uStrain.accY, uStrain.accZ, Est.phi, uStrain.theta, Est.psi, &aN, &aE, &accD);
//		//Estimation
//		ENTER_CRITICALSECTION();
//		if(sampling_time>24)
//		{
//			if(uStrain.GPS_Valid==GPS_ALL_VALID)// && ahrs_data_estimation.SpdOverGnd>1.0f
//			{
//				EKF_Wind_Bias_Estimation(uStrain.vN, uStrain.vE, 
//										 analog_estimation.IAS_measure, 
//										 &estimation.VwindN_GPS, &estimation.VwindE_GPS, 
//										 &estimation.biasVair_est, 
//										 Pcheck); 
//				estimation.psi_LF = atan2f(uStrain.vE-estimation.VwindE_GPS,uStrain.vN-estimation.VwindN_GPS);   // 기수각 추정
//				estimation.psi_LF = unwrap(estimation.psi_LF);
//			}
//			sampling_time = 0;
//		}
//		else
//		{
//			sampling_time++;
//		}
//		
//		if(uStrain.GPS_Valid==GPS_ALL_VALID)// && ahrs_data_estimation.SpdOverGnd>1.0f
//		{
//			kf4_N(uStrain.pN, uStrain.vN, aN, &estimation.pN, &estimation.vN, &estimation.aN, Flag_NED_KF_GPS_Update);
//			kf4_E(uStrain.pE, uStrain.vE, aE, &estimation.pE, &estimation.vE, &estimation.aE, Flag_NED_KF_GPS_Update);
//			kf4_D(uStrain.pD, uStrain.vD, aD, &estimation.pD, &estimation.vD, &estimation.aD, Flag_NED_KF_GPS_Update);
//		}
//		else
//		{
//            kf4_N(uStrain.pN, uStrain.vN, aN, &estimation.pN, &estimation.vN, &estimation.aN, Flag_NED_KF_AHRS_Update);
//            kf4_E(uStrain.pE, uStrain.vE, aE, &estimation.pE, &estimation.vE, &estimation.aE, Flag_NED_KF_AHRS_Update);
//            kf4_D(uStrain.pD, uStrain.vD, aD, &estimation.pD, &estimation.vD, &estimation.aD, Flag_NED_KF_AHRS_Update);
//		}
//		estimation.IAS_estimation = analog_estimation.IAS_measure-estimation.biasVair_est;
//		estimation.phi = Filter(&phi_estimation_roll_rate,uStrain.P_Rps) + 
//						estimation.IAS_estimation*GRAVITY_ACCELERATION_DIV_FLOAT*Filter(&phi_estimation_yaw_rate,uStrain.R_Rps);
//		estimation.vD = Filter(&vD_estimation_vD,uStrain.vD) +
//						Filter(&vD_estimation_accD,uStrain.accZ+GRAVITY_ACCELERATION_FLOAT);
//		estimation.hdot = -estimation.vD;
//		
//		Set_Control_Gain(estimation.IAS_estimation);
//		
		Wait_Task();
	}
}

// N,E,D Kalman Filter
// 상태변수에 jerk 포함
// 참조: 연구노트_비행역학_추정
int kf4_N(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025;    // sampling interval dT
	
    static int N = 4;           // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 1.0;    	// = 1^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.01;          // = 0.1^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 0.09; 	        // = 0.3^2  : measurement noise on acceleration in [m/s^2]

    // Process Noise
    static float ww1 = 1.0;   // E[w*w]= 1^2   where dj/dt = w
    static float Q[4][4];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts*0.004f;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*0.0139;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts*0.0333f;  Q[0][3] = ww1*Ts*Ts*Ts*Ts*0.0417f;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*0.0139f;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts*0.05f;      Q[1][2] = ww1*Ts*Ts*Ts*Ts*0.125f;      Q[1][3] = ww1*Ts*Ts*Ts*0.1667;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts*0.0333f;          Q[2][1] = ww1*Ts*Ts*Ts*Ts*0.125f;          Q[2][2] = ww1*Ts*Ts*Ts*0.333f;         Q[2][3] = ww1*Ts*Ts*0.5f;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts*0.0417f;             Q[3][1] = ww1*Ts*Ts*Ts*0.1667f;             Q[3][2] = ww1*Ts*Ts*0.5f;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0f;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts*0.5f;  PHI[0][3] = Ts*Ts*Ts*0.1667;
    PHI[1][0] = 0.0f;    PHI[1][1] = 1.0f;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts*0.5f;
    PHI[2][0] = 0.0f;    PHI[2][1] = 0.0f;    PHI[2][2] = 1.0f;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0f;    PHI[3][1] = 0.0f;    PHI[3][2] = 0.0f;        PHI[3][3] = 1.0f;

    // Measurement Matrix: M x N
    static float H[2][4];

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){				// GPS 측정값(위치,속도) Update 이면
    	M = 2; 								// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       					// measurement
    	z[1][0] = v_meas;       					// measurement
    	H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;	// measurement matrix
	H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;  H[1][3] = 0.0;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0;					// measurement noise matrix
    	R[1][0] = 0.0;  R[1][1] = vv2;					// measurement noise matrix
    }
    else{					                // 가속도 측정값 Update 이면
    	M = 1;								// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;						// measurement
    	H[0][0] = 0.0;	H[0][1] = 0.0;	H[0][2] = 1.0;	H[0][3] = 0.0;	// measurement matrix
    	R[0][0] = vv3;							// measurement noise matrix
    }

	//M=2
	//N=4
    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}

int kf4_E(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025f;    // sampling interval dT
    static int N = 4;           // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 1.0f;    	// = 1^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.01f;          // = 0.1^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 0.09f; 	        // = 0.3^2  : measurement noise on acceleration in [m/s^2]
    

    // Process Noise
    static float ww1 = 1.0f;   // E[w*w]= 1^2   where dj/dt = w
    static float Q[4][4];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts*0.004f;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*0.0139f;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts*0.0333f;  Q[0][3] = ww1*Ts*Ts*Ts*Ts*0.0417f;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*0.0139f;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts*0.05f;      Q[1][2] = ww1*Ts*Ts*Ts*Ts*0.125f;      Q[1][3] = ww1*Ts*Ts*Ts*0.1667f;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts*0.0333f;          Q[2][1] = ww1*Ts*Ts*Ts*Ts*0.125f;          Q[2][2] = ww1*Ts*Ts*Ts*0.333f;         Q[2][3] = ww1*Ts*Ts*0.5f;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts*0.0417f;             Q[3][1] = ww1*Ts*Ts*Ts*0.1667f;             Q[3][2] = ww1*Ts*Ts*0.5f;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0f;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts*0.5f;  PHI[0][3] = Ts*Ts*Ts*0.1667f;
    PHI[1][0] = 0.0f;    PHI[1][1] = 1.0f;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts*0.5f;
    PHI[2][0] = 0.0f;    PHI[2][1] = 0.0f;    PHI[2][2] = 1.0f;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0f;    PHI[3][1] = 0.0f;    PHI[3][2] = 0.0f;        PHI[3][3] = 1.0f;

    // Measurement Matrix: M x N
    static float H[2][4];

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0f, 0.0f, 0.0f, 0.0f};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 0.0f, 1.0f
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){				// GPS 측정값(위치,속도) Update 이면
    	M = 2; 								// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       					// measurement
    	z[1][0] = v_meas;       					// measurement
    	H[0][0] = 1.0f;  H[0][1] = 0.0f;  H[0][2] = 0.0f;  H[0][3] = 0.0f;	// measurement matrix
	H[1][0] = 0.0f;  H[1][1] = 1.0f;  H[1][2] = 0.0f;  H[1][3] = 0.0f;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0f;					// measurement noise matrix
    	R[1][0] = 0.0f;  R[1][1] = vv2;					// measurement noise matrix
    }
    else{					                // 가속도 측정값 Update 이면
    	M = 1;								// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;						// measurement
    	H[0][0] = 0.0f;	H[0][1] = 0.0f;	H[0][2] = 1.0f;	H[0][3] = 0.0f;	// measurement matrix
    	R[0][0] = vv3;							// measurement noise matrix
    }

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}

int kf4_D(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025;    // sampling interval dT
    static int N = 4;           // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 1.0;    	// = 1^2    : measurement noise on GPS position in [m]
    static float vv2 = 25.0;          // = 5^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 1.0; 	        // = 1^2  : measurement noise on acceleration in [m/s^2]

    
    // Process Noise
    static float ww1 = 1.0;   // E[w*w]= 1^2   where dj/dt = w
    static float Q[4][4];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts/252.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;  Q[0][3] = ww1*Ts*Ts*Ts*Ts/24.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;      Q[1][2] = ww1*Ts*Ts*Ts*Ts/8.0;      Q[1][3] = ww1*Ts*Ts*Ts/6.0;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;          Q[2][1] = ww1*Ts*Ts*Ts*Ts/8.0;          Q[2][2] = ww1*Ts*Ts*Ts/3.0;         Q[2][3] = ww1*Ts*Ts/2.0;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts/24.0;             Q[3][1] = ww1*Ts*Ts*Ts/6.0;             Q[3][2] = ww1*Ts*Ts/2.0;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;  PHI[0][3] = Ts*Ts*Ts/6.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts/2.0;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0;    PHI[3][1] = 0.0;    PHI[3][2] = 0.0;        PHI[3][3] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][4];

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){				// GPS 측정값(위치,속도) Update 이면
    	M = 2; 								// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       					// measurement
    	z[1][0] = v_meas;       					// measurement
    	H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;	// measurement matrix
	H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;  H[1][3] = 0.0;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0;					// measurement noise matrix
    	R[1][0] = 0.0;  R[1][1] = vv2;					// measurement noise matrix
    }
    else{					                // 가속도 측정값 Update 이면
    	M = 1;								// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;						// measurement
    	H[0][0] = 0.0;	H[0][1] = 0.0;	H[0][2] = 1.0;	H[0][3] = 0.0;	// measurement matrix
    	R[0][0] = vv3;							// measurement noise matrix
    }

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}


// N,E,D Kalman Filter
// 상태변수에 jerk 미포함
// 참조: 연구노트_비행역학_추정
// 2019.01
int kf3_N(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025;    // sampling interval dT
    static int N = 3;           // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 4.0;    	// = 2^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0009;  // = 0.03^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 0.01; 	 // = 0.1^2  : measurement noise on acceleration in [m/s^2]

    // Process Noise
    static float ww1 = 1.0;   // E[w*w]= 1^2   where  da/dt = w
    static float Q[3][3];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts/8.0;   Q[0][2] = ww1*Ts*Ts*Ts/6.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts/8.0;       Q[1][1] = ww1*Ts*Ts*Ts/3.0;      Q[1][2] = ww1*Ts*Ts/2.0;
    Q[2][0] = ww1*Ts*Ts*Ts/6.0;          Q[2][1] = ww1*Ts*Ts/2.0;         Q[2][2] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[3][3];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][3];

    // Identity Matrix: N x N
    static float I[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[3][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[3][2];         // Kalman Gain                   N x M
    float K_t[2][3];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[3][1];  // x_hat after time propagation  N x 1
    float P_tp[3][3];      // P after time propagation      N x N
    float PHI_t[3][3];     // Transpose of PHI              N x N

    float tempNNa[3][3];
    float tempNNb[3][3];
    float tempNNc[3][3];
    float tempNNd[3][3];
    float tempNNe[3][3];
    float tempNNf[3][3];
    float tempNMa[3][2];
    float tempMNa[2][3];
    float tempMMa[2][2];
    float tempN1a[3][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[3][1] = {0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration

    static float P[3][3] = {
        10000.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){		// GPS 측정값(위치,속도) Update 이면
    	M = 2; 						// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       			// measurement
    	z[1][0] = v_meas;       			// measurement
    	H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;	// measurement matrix
	H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0;			// measurement noise matrix
    	R[1][0] = 0.0;  R[1][1] = vv2;			// measurement noise matrix
    }
    else{					// 가속도 측정값 Update 이면
    	M = 1;						// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;				// measurement
    	H[0][0] = 0.0;	H[0][1] = 0.0;	H[0][2] = 1.0;	// measurement matrix
    	R[0][0] = vv3;					// measurement noise matrix
    }

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}

int kf3_E(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025;    // sampling interval dT
    static int N = 3;           // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 4.0;    	// = 2^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0009;  // = 0.03^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 0.01; 	// = 0.1^2  : measurement noise on acceleration in [m/s^2]

    // Process Noise
    static float ww1 = 1.0;   // E[w*w]= 1^2   where  da/dt = w
    static float Q[3][3];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts/8.0;   Q[0][2] = ww1*Ts*Ts*Ts/6.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts/8.0;       Q[1][1] = ww1*Ts*Ts*Ts/3.0;      Q[1][2] = ww1*Ts*Ts/2.0;
    Q[2][0] = ww1*Ts*Ts*Ts/6.0;          Q[2][1] = ww1*Ts*Ts/2.0;         Q[2][2] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[3][3];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][3];

    // Identity Matrix: N x N
    static float I[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[3][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[3][2];         // Kalman Gain                   N x M
    float K_t[2][3];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[3][1];  // x_hat after time propagation  N x 1
    float P_tp[3][3];      // P after time propagation      N x N
    float PHI_t[3][3];     // Transpose of PHI              N x N

    float tempNNa[3][3];
    float tempNNb[3][3];
    float tempNNc[3][3];
    float tempNNd[3][3];
    float tempNNe[3][3];
    float tempNNf[3][3];
    float tempNMa[3][2];
    float tempMNa[2][3];
    float tempMMa[2][2];
    float tempN1a[3][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[3][1] = {0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration

    static float P[3][3] = {
        10000.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){		// GPS 측정값(위치,속도) Update 이면
    	M = 2; 											// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       			// measurement
    	z[1][0] = v_meas;       			// measurement
    	H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;	// measurement matrix
	H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0;			// measurement noise matrix
    	R[1][0] = 0.0;  R[1][1] = vv2;			// measurement noise matrix
    }
    else{					// 가속도 측정값 Update 이면
    	M = 1;						// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;				// measurement
    	H[0][0] = 0.0;	H[0][1] = 0.0;	H[0][2] = 1.0;	// measurement matrix
    	R[0][0] = vv3;					// measurement noise matrix
    }

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}

int kf3_D(float x_meas, float v_meas, float a_meas, float *x_est, float *v_est, float *a_est, int Flag)
{
    static float Ts = 0.025;   // sampling interval dT
    static int N = 3;          // number of states
    static int M = 2;        	// number of measurements (위치+속도 (from GPS) 이냐 가속도 (from 관성센서)이냐에 따라 나중에 바뀌게 됨)

    static float R[2][2];		// Measurement Noise Matrix: M x M		(GPS 의 경우 2x2 , accel 의 경우 1x1)
    static float vv1 = 9.0;    // = 3^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0025; // = 0.05^2 : measurement noise on GPS velocity in [m/s]
    static float vv3 = 0.01; 	// = 0.1^2  : measurement noise on acceleration in [m/s^2]

    // Process Noise
    static float ww1 = 1.0;   // E[w*w]= 1^2   where  da/dt = w
    static float Q[3][3];		// Discrete Process Noise Matrix: N x N
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts/8.0;   Q[0][2] = ww1*Ts*Ts*Ts/6.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts/8.0;       Q[1][1] = ww1*Ts*Ts*Ts/3.0;      Q[1][2] = ww1*Ts*Ts/2.0;
    Q[2][0] = ww1*Ts*Ts*Ts/6.0;          Q[2][1] = ww1*Ts*Ts/2.0;         Q[2][2] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[3][3];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][3];

    // Identity Matrix: N x N
    static float I[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[3][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[3][2];         // Kalman Gain                   N x M
    float K_t[2][3];       // Transpose of Kalman Gain      M x N

    float x_hat_tp[3][1];  // x_hat after time propagation  N x 1
    float P_tp[3][3];      // P after time propagation      N x N
    float PHI_t[3][3];     // Transpose of PHI              N x N

    float tempNNa[3][3];
    float tempNNb[3][3];
    float tempNNc[3][3];
    float tempNNd[3][3];
    float tempNNe[3][3];
    float tempNNf[3][3];
    float tempNMa[3][2];
    float tempMNa[2][3];
    float tempMMa[2][2];
    float tempN1a[3][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[3][1] = {0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration

    static float P[3][3] = {
        10000.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    if(Flag == Flag_NED_KF_GPS_Update){		// GPS 측정값(위치,속도) Update 이면
    	M = 2; 						// number of measurements for position & velocity (from GPS))
    	z[0][0] = x_meas;       			// measurement
    	z[1][0] = v_meas;       			// measurement
    	H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;	// measurement matrix
	H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;	// measurement matrix
    	R[0][0] = vv1;  R[0][1] = 0.0;			// measurement noise matrix
    	R[1][0] = 0.0;  R[1][1] = vv2;			// measurement noise matrix
    }
    else{					// 가속도 측정값 Update 이면
    	M = 1;						// number of measurements for acceleration (from inertial sensor)
    	z[0][0] = a_meas;				// measurement
    	H[0][0] = 0.0;	H[0][1] = 0.0;	H[0][2] = 1.0;	// measurement matrix
    	R[0][0] = vv3;									// measurement noise matrix
    }

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    // ---------------- End of Measurement Update -------------------

    *x_est 	= x_hat[0][0];
    *v_est 	= x_hat[1][0];
    *a_est      = x_hat[2][0];

    return(0);
}





// --------------- Beginning of EKF for Wind and Airspeed Estimation -------------------


float tempNNa[3][3];    // Some of the array variables had to be moved out from the function
float tempNNb[3][3];    // in order to avoid strange error
float tempNNc[3][3];
float tempNNd[3][3];
float tempNNe[3][3];
float tempNNf[3][3];
float tempN1a[3][1];
float temp1Na[1][3];
float temp11a[1][1];

int EKF_Wind_Bias_Estimation(float VgndN, float VgndE, float Vair_meas, float *VwindN_est, float *VwindE_est, float *bias_est, float Pcheck[])
{
    static float R[1][1] = {0.25};   // = 0.5^2

	static float Ts = 0.25f;           // EKF Sampling Interval
static float ww1 = 0.0001  ;       // = 0.01^2
static float ww2 = 0.0001   ;      // = 0.01^2
static float ww3 = 0.0000000001;   // = 0.00001^2

	
static float Q[3][3] = {0.0f,};

    static float PHI[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };   // Transition matrix is a 2x2 identity matrix in this case

    static float I[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };   // Identity Matrix

    float z[1][1];
    float h_x_hat[1][1];
    float H[1][3];
    float H_t[3][3];       // Transpose of H matrix

    float VwindN, VwindE, bias;
    float temp_sqrt;

    float S[1][1];         // innovation covariance   1x1 in this case
    float invS[1][1];      // Inverse of Innovation
    float K[3][1];         // Kalman Gain
    float K_t[1][3];       // Transpose of Kalman Gain
    float x_hat_tp[3][1];  // x_hat after time propagation
    float P_tp[3][3];      // P after time propagation
    float PHI_t[3][3];     // Transpose of PHI


    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------

    static float x_hat[3][1] = {0.0, 0.0, 0.0};
    // 0.0 for VwindN, 0.0 for VwindE

    static float P[3][3] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 0.01
    };   // P11 = 1.0^2, P22 = 1.0^2, P33 = 0.1^2

	Q[0][0] = Ts*ww1;
	Q[1][1] = Ts*ww2;
	Q[2][2] = Ts*ww3;
	
	
    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, 3,3,3,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, 3,3);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, 3,3,3,3);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, 3,3,3,3);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, 3,3);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //    S = H*P_tp*H'+R               % S (innovation covariance): 1x1 scalar value in this case !
    //  K = P_tp*H'*inv(S)            % K (Kalman gain): 3x1
    //  x_hat = x_hat_tp+K*(z-h_x_hat)
    //  P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = Vair_meas;     // measurement
    VwindN = x_hat_tp[0][0];
    VwindE = x_hat_tp[1][0];
    bias   = x_hat_tp[2][0];

    temp_sqrt = sqrt(VgndN*VgndN-2.0*VgndN*VwindN+VwindN*VwindN + VgndE*VgndE-2.0*VgndE*VwindE+VwindE*VwindE);
    h_x_hat[0][0] = temp_sqrt + bias;

    if(temp_sqrt > 0.1){
        H[0][0] = (VwindN-VgndN)/temp_sqrt;
        H[0][1] = (VwindE-VgndE)/temp_sqrt;
        H[0][2] = 1.0;
    }
    else{
        H[0][0] = 0.0;
        H[0][1] = 0.0;
        H[0][2] = 1.0;
    }

    mtra((float *)H,        (float *)H_t, 1,3);                           //      H'                        : 3x1
    mmul((float *)H,        (float *)P_tp,    (float *)temp1Na, 1,3,3,3); //      H*P_tp                    : 1x3
    mmul((float *)temp1Na,  (float *)H_t,     (float *)temp11a, 1,3,3,1); //     (H*P_tp)*H'                : 1x1
    madd((float *)temp11a,  (float *)R,       (float *)S, 1,1);           // S = (H*P_tp*H')+R              : 1x1

    minver((float *)S,      (float *)invS, 1);                            //      inv(S)                    : 1x1
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempN1a,3,3,3,1);  //      P_tp*H'                   : 3x1
    mmul((float *)tempN1a,  (float *)invS,    (float *)K, 3,1,1,1);       // K = (P*H')*inv(S)              : 3x1

    msub((float *)z,        (float *)h_x_hat, (float *)temp11a,1,1);      //         z-h_x_hat              : 1x1
    mmul((float *)K,        (float *)temp11a, (float *)tempN1a,3,1,1,1);  //         K*(z-h_x_hat)          : 3x1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, 3,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : 3x1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, 3,1,1,3); //      K*H                       : 3x3
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, 3,3);     //      I-(K*H)                   : 3x3

    mtra((float *)tempNNb,  (float *)tempNNd, 3,3);                        //      (I-K*H)'                  : 3x3

    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, 3,3,3,3); //      (I-K*H)*P_tp              : 3x3
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,3,3,3,3);  //      {(I-K*H)*P_tp}*(I-K*H)'   : 3x3
    mtra((float *)K,        (float *)K_t,3,1);                            //      K'                        : 1x3
    mmul((float *)K,        (float *)R,       (float *)tempN1a, 3,1,1,1); //      K*R                       : 3x1
    mmul((float *)tempN1a,  (float *)K_t,     (float *)tempNNf,3,1,1,3);  //      (K*R)*K'                  : 3x3
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, 3,3);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): 3x3

    *VwindN_est = x_hat[0][0];
    *VwindE_est = x_hat[1][0];
    *bias_est   = x_hat[2][0];

    Pcheck[0] = P[0][0];  Pcheck[1] = P[0][1];  Pcheck[2] = P[0][2];
    Pcheck[3] = P[1][0];  Pcheck[4] = P[1][1];  Pcheck[5] = P[1][2];
    Pcheck[6] = P[2][0];  Pcheck[7] = P[2][1];  Pcheck[8] = P[2][2];

    return(0);
}



int kf_gps_N(float p_meas, float v_meas, float *a_est, float sqrtP[])
{
    static float Ts = 0.25;     // sampling interval
    static int N = 4;           // number of states
    static int M = 2;           // number of measurements

    // Measurement Noise Matrix: M x M
    static float vv1 = 25.0;    // = 5^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0025;  // = 0.05^2 : measurement noise on GPS velocity in [m/s]
    static float R[2][2];
    R[0][0] = vv1;  R[0][1] = 0.0;
    R[1][0] = 0.0;  R[1][1] = vv2;

    // Process Noise Matrix: N x N
    static float ww1 = 100.0;   // = 10^2
    static float Q[4][4];
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts/252.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;  Q[0][3] = ww1*Ts*Ts*Ts*Ts/24.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;      Q[1][2] = ww1*Ts*Ts*Ts*Ts/8.0;      Q[1][3] = ww1*Ts*Ts*Ts/6.0;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;          Q[2][1] = ww1*Ts*Ts*Ts*Ts/8.0;          Q[2][2] = ww1*Ts*Ts*Ts/3.0;         Q[2][3] = ww1*Ts*Ts/2.0;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts/24.0;             Q[3][1] = ww1*Ts*Ts*Ts/6.0;             Q[3][2] = ww1*Ts*Ts/2.0;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;  PHI[0][3] = Ts*Ts*Ts/6.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts/2.0;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0;    PHI[3][1] = 0.0;    PHI[3][2] = 0.0;        PHI[3][3] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][4];
    H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;
    H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;  H[1][3] = 0.0;

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N
    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = p_meas;       // measurement
    z[1][0] = v_meas;       // measurement

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    *a_est   = x_hat[2][0];

    sqrtP[0] = sqrt(P[0][0]);
    sqrtP[1] = sqrt(P[1][1]);
    sqrtP[2] = sqrt(P[2][2]);
    sqrtP[3] = sqrt(P[3][3]);

    return(0);
}

int kf_gps_E(float p_meas, float v_meas, float *a_est, float sqrtP[])
{
    static float Ts = 0.25;     // sampling interval
    static int N = 4;           // number of states
    static int M = 2;           // number of measurements

    // Measurement Noise Matrix: M x M
    static float vv1 = 25.0;    // = 5^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0025;  // = 0.05^2 : measurement noise on GPS velocity in [m/s]
    static float R[2][2];
    R[0][0] = vv1;  R[0][1] = 0.0;
    R[1][0] = 0.0;  R[1][1] = vv2;

    // Process Noise Matrix: N x N
    static float ww1 = 100.0;   // = 10^2
    static float Q[4][4];
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts/252.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;  Q[0][3] = ww1*Ts*Ts*Ts*Ts/24.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;      Q[1][2] = ww1*Ts*Ts*Ts*Ts/8.0;      Q[1][3] = ww1*Ts*Ts*Ts/6.0;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;          Q[2][1] = ww1*Ts*Ts*Ts*Ts/8.0;          Q[2][2] = ww1*Ts*Ts*Ts/3.0;         Q[2][3] = ww1*Ts*Ts/2.0;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts/24.0;             Q[3][1] = ww1*Ts*Ts*Ts/6.0;             Q[3][2] = ww1*Ts*Ts/2.0;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;  PHI[0][3] = Ts*Ts*Ts/6.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts/2.0;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0;    PHI[3][1] = 0.0;    PHI[3][2] = 0.0;        PHI[3][3] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][4];
    H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;
    H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;  H[1][3] = 0.0;

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N
    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = p_meas;       // measurement
    z[1][0] = v_meas;       // measurement

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    *a_est   = x_hat[2][0];

    sqrtP[0] = sqrt(P[0][0]);
    sqrtP[1] = sqrt(P[1][1]);
    sqrtP[2] = sqrt(P[2][2]);
    sqrtP[3] = sqrt(P[3][3]);

    return(0);
}

int kf_gps_H(float p_meas, float v_meas, float *a_est, float sqrtP[])
{
    static float Ts = 0.25;     // sampling interval
    static int N = 4;           // number of states
    static int M = 2;           // number of measurements

    // Measurement Noise Matrix: M x M
    static float vv1 = 25.0;    // = 5^2    : measurement noise on GPS position in [m]
    static float vv2 = 0.0025;  // = 0.05^2 : measurement noise on GPS velocity in [m/s]
    static float R[2][2];
    R[0][0] = vv1;  R[0][1] = 0.0;
    R[1][0] = 0.0;  R[1][1] = vv2;

    // Process Noise Matrix: N x N
    static float ww1 = 100.0;   // = 10^2
    static float Q[4][4];
    Q[0][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts*Ts/252.0;   Q[0][1] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;   Q[0][2] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;  Q[0][3] = ww1*Ts*Ts*Ts*Ts/24.0;
    Q[1][0] = ww1*Ts*Ts*Ts*Ts*Ts*Ts/72.0;       Q[1][1] = ww1*Ts*Ts*Ts*Ts*Ts/20.0;      Q[1][2] = ww1*Ts*Ts*Ts*Ts/8.0;      Q[1][3] = ww1*Ts*Ts*Ts/6.0;
    Q[2][0] = ww1*Ts*Ts*Ts*Ts*Ts/30.0;          Q[2][1] = ww1*Ts*Ts*Ts*Ts/8.0;          Q[2][2] = ww1*Ts*Ts*Ts/3.0;         Q[2][3] = ww1*Ts*Ts/2.0;
    Q[3][0] = ww1*Ts*Ts*Ts*Ts/24.0;             Q[3][1] = ww1*Ts*Ts*Ts/6.0;             Q[3][2] = ww1*Ts*Ts/2.0;            Q[3][3] = ww1*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = Ts*Ts/2.0;  PHI[0][3] = Ts*Ts*Ts/6.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = Ts;         PHI[1][3] = Ts*Ts/2.0;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;        PHI[2][3] = Ts;
    PHI[3][0] = 0.0;    PHI[3][1] = 0.0;    PHI[3][2] = 0.0;        PHI[3][3] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][4];
    H[0][0] = 1.0;  H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;
    H[1][0] = 0.0;  H[1][1] = 1.0;  H[1][2] = 0.0;  H[1][3] = 0.0;

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[4][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[4][2];         // Kalman Gain                   N x M
    float K_t[2][4];       // Transpose of Kalman Gain      M x N
    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][2];
    float tempMNa[2][4];
    float tempMMa[2][2];
    float tempN1a[4][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[4][4] = {
        10000.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
    };   // P11 = 100^2, P22 = 1^2, P33 = 1^2, P44 = 1^2


    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = p_meas;       // measurement
    z[1][0] = v_meas;       // measurement

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat_tp             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    *a_est   = x_hat[2][0];

    sqrtP[0] = sqrt(P[0][0]);
    sqrtP[1] = sqrt(P[1][1]);
    sqrtP[2] = sqrt(P[2][2]);
    sqrtP[3] = sqrt(P[3][3]);

    return(0);
}


int kf_long1(float ah_asphi_meas, float q_meas, float Vair, float *BiasQ_est, float sqrtP[])
{
    static float Ts = 0.25;     // sampling interval
    static int N = 2;           // number of states
    static int M = 2;           // number of measurements

    // Measurement Noise Matrix: M x M
    static float vv1 = 9.0;    // = 3^2    : measurement noise on a_h + a_s*phi estimate from GPS Kalman filter
    static float vv2 = 0.0004; // = 0.02^2 : % measurement noise on q in [rad/s]
    static float R[2][2];
    R[0][0] = vv1;  R[0][1] = 0.0;
    R[1][0] = 0.0;  R[1][1] = vv2;

    // Process Noise Matrix: N x N
    static float ww1 = 1.0;        // = 1^2:      process noise power onto d(q)/dt
    static float ww2 = 0.00000009; // = 0.0003^2: process noise power onto d(BiasQ)/dt
    static float Q[2][2];
    Q[0][0] = ww1*Ts;   Q[0][1] = 0.0;
    Q[1][0] = 0.0;      Q[1][1] = ww2*Ts;

    // Discrete State Transition Matrix: N x N
    static float PHI[2][2];
    PHI[0][0] = 1.0;    PHI[0][1] = 0.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;

    // Measurement Matrix: M x N
    static float H[2][2];
    H[0][0] = Vair; H[0][1] = 0.0;
    H[1][0] = 1.0;  H[1][1] = 1.0;

    // Identity Matrix: N x N
    static float I[2][2] = {
        1.0, 0.0,
        0.0, 1.0
    };  // Identity Matrix

    float z[2][1];         // Measurement Vector            M x 1
    float h_x_hat[2][1];   //                               M x 1
    float H_t[2][2];       // Transpose of H matrix         N x M

    float S[2][2];         // innovation covariance         M x M
    float invS[2][2];      // Inverse of Innovation         M x M
    float K[2][2];         // Kalman Gain                   N x M
    float K_t[2][2];       // Transpose of Kalman Gain      M x N
    float x_hat_tp[2][1];  // x_hat after time propagation  M x 1
    float P_tp[2][2];      // P after time propagation      N x N
    float PHI_t[2][2];     // Transpose of PHI              N x N

    float tempNNa[2][2];
    float tempNNb[2][2];
    float tempNNc[2][2];
    float tempNNd[2][2];
    float tempNNe[2][2];
    float tempNNf[2][2];
    float tempNMa[2][2];
    float tempMNa[2][2];
    float tempMMa[2][2];
    float tempN1a[2][1];
    float tempM1a[2][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[2][1] = {0.0, 0.0};
      // 0.0 for position, velocity, acceleration,jerk

    static float P[2][2] = {
        0.01, 0.0,
        0.0,  0.0001
    };   // P11 = 0.1^2, P22 = 0.01^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = ah_asphi_meas;    // measurement
    z[1][0] = q_meas;           // measurement

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    *BiasQ_est = x_hat[1][0];

    sqrtP[0] = sqrt(P[0][0]);
    sqrtP[1] = sqrt(P[1][1]);

    return(0);
}

int kf_lat(float as_meas, float p_meas, float r_meas, float Vair, float *BiasP_est, float *BiasR_est, float sqrtP[])
{
    static float Ts = 0.25;     // sampling interval
    static int N = 4;           // number of states
    static int M = 3;           // number of measurements

    // Measurement Noise Matrix: M x M
    static float vv1 = 1.0;    // = 1^2    : measurement noise on a_s estimate from GPS Kalman filter
    static float vv2 = 0.0025; // = 0.05^2 : measurement noise on p in [rad/s]
    static float vv3 = 0.0025; // = 0.05^2 : measurement noise on r in [rad/s]
    static float R[3][3];
    R[0][0] = vv1;  R[0][1] = 0.0;  R[0][2] = 0.0;
    R[1][0] = 0.0;  R[1][1] = vv2;  R[1][2] = 0.0;
    R[2][0] = 0.0;  R[2][1] = 0.0;  R[2][2] = vv3;


    // Process Noise Matrix: N x N
    static float ww1 = 0.0004;      // = 0.02^2 : process noise power onto d(phi)/dt
    static float ww2 = 0.01;        // = 0.1^2  : process noise power onto d(p)/dt
    static float ww3 = 0.00000025;  // = 0.0005^2: process noise power onto d(BiasP)/dt
    static float ww4 = 0.00000025;  // = 0.0005^2: process noise power onto d(BiasR)/dt

    static float Q[4][4];
    Q[0][0] = ww1*Ts+ww2*Ts*Ts*Ts/3.0;  Q[0][1] = ww2*Ts*Ts/2.0;    Q[0][2] = 0.0;      Q[0][3] = 0.0;
    Q[1][0] = ww2*Ts*Ts/2.0;            Q[1][1] = ww2*Ts;           Q[1][2] = 0.0;      Q[1][3] = 0.0;
    Q[2][0] = 0.0;                      Q[2][1] = 0.0;              Q[2][2] = ww3*Ts;   Q[2][3] = 0.0;
    Q[3][0] = 0.0;                      Q[3][1] = 0.0;              Q[3][2] = 0.0;      Q[3][3] = ww4*Ts;

    // State Transition Matrix: N x N
    static float PHI[4][4];
    PHI[0][0] = 1.0;    PHI[0][1] = Ts;     PHI[0][2] = 0.0;    PHI[0][3] = 0.0;
    PHI[1][0] = 0.0;    PHI[1][1] = 1.0;    PHI[1][2] = 0.0;    PHI[1][3] = 0.0;
    PHI[2][0] = 0.0;    PHI[2][1] = 0.0;    PHI[2][2] = 1.0;    PHI[2][3] = 0.0;
    PHI[3][0] = 0.0;    PHI[3][1] = 0.0;    PHI[3][2] = 0.0;    PHI[3][3] = 1.0;

    // Measurement Matrix: M x N
    static float H[3][4];
    static float g = 9.81;
    H[0][0] = g;        H[0][1] = 0.0;  H[0][2] = 0.0;  H[0][3] = 0.0;
    H[1][0] = 0.0;      H[1][1] = 1.0;  H[1][2] = 1.0;  H[1][3] = 0.0;
    H[2][0] = g/Vair;   H[2][1] = 0.0;  H[2][2] = 0.0;  H[2][3] = 1.0;

    // Identity Matrix: N x N
    static float I[4][4] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };  // Identity Matrix

    float z[3][1];         // Measurement Vector            M x 1
    float h_x_hat[3][1];   //                               M x 1
    float H_t[4][3];       // Transpose of H matrix         N x M

    float S[3][3];         // innovation covariance         M x M
    float invS[3][3];      // Inverse of Innovation         M x M
    float K[4][3];         // Kalman Gain                   N x M
    float K_t[3][4];       // Transpose of Kalman Gain      M x N
    float x_hat_tp[4][1];  // x_hat after time propagation  N x 1
    float P_tp[4][4];      // P after time propagation      N x N
    float PHI_t[4][4];     // Transpose of PHI              N x N

    float tempNNa[4][4];
    float tempNNb[4][4];
    float tempNNc[4][4];
    float tempNNd[4][4];
    float tempNNe[4][4];
    float tempNNf[4][4];
    float tempNMa[4][3];
    float tempMNa[3][4];
    float tempMMa[3][3];
    float tempN1a[4][1];
    float tempM1a[3][1];

    // --------------------------------------
    // Initialization of State and Covariance
    // --------------------------------------
    static float x_hat[4][1] = {0.0, 0.0, 0.0, 0.0};
      // 0.0 for phi_est, p_est, BiasP_est, BiasR_est

    static float P[4][4] = {
            0.01, 0.0,  0.0,    0.0,
            0.0,  0.01, 0.0,    0.0,
            0.0,  0.0,  0.0001, 0.0,
            0.0,  0.0,  0.0,    0.0001
    };   // P11 = 0.1^2, P22 = 0.1^2, P33 = 0.01^2, P44 = 0.01^2

    // --------------------------
    // Time Propagation (tp)
    //    x_hat_tp = PHI*x_hat
    //    P_tp     = PHI*P*PHI'+Q
    // --------------------------
    mmul((float *)PHI,     (float *)x_hat, (float *)x_hat_tp, N,N,N,1); // x_hat_tp  = PHI*x_hat
    mtra((float *)PHI,     (float *)PHI_t, N,N);                        //        PHI'
    mmul((float *)PHI,     (float *)P,     (float *)tempNNa, N,N,N,N);  //        PHI*P
    mmul((float *)tempNNa, (float *)PHI_t, (float *)tempNNb, N,N,N,N);  //        (PHI*P) * PHI'
    madd((float *)tempNNb, (float *)Q,     (float *)P_tp, N,N);         // P_tp = (PHI*P*PHI') + Q

    // --------------------------
    // Measurement Update
    //  S = H*P_tp*H'+R               % S (innovation covariance): 2x2 in this case !
    //	K = P_tp*H'*inv(S)            % K (Kalman gain): Nx2
    //	x_hat = x_hat_tp+K*(z-h_x_hat)
    //	P = (I-K*H)*P_tp*(I-K*H)'+K*R*K'
    // --------------------------
    z[0][0] = as_meas;      // measurement
    z[1][0] = p_meas;       // measurement
    z[2][0] = r_meas;		// measurement

    mmul((float *)H,        (float *)x_hat_tp,    (float *)h_x_hat, M,N,N,1); // h_x_hat = H*x_hat             : Mx1

    mtra((float *)H,        (float *)H_t, M,N);                           //      H'                        : NxM
    mmul((float *)H,        (float *)P_tp,    (float *)tempMNa, M,N,N,N); //      H*P_tp                    : MxN
    mmul((float *)tempMNa,  (float *)H_t,     (float *)tempMMa, M,N,N,M); //     (H*P_tp)*H'                : MxM
    madd((float *)tempMMa,  (float *)R,       (float *)S, M,M);           // S = (H*P_tp*H')+R              : MxM

    minver((float *)S,      (float *)invS, M);                            //      inv(S)                    : MxM
    mmul((float *)P_tp,     (float *)H_t,     (float *)tempNMa,N,N,N,M);  //      P_tp*H'                   : NxM
    mmul((float *)tempNMa,  (float *)invS,    (float *)K, N,M,M,M);       // K = (P*H')*inv(S)              : NxM

    msub((float *)z,        (float *)h_x_hat, (float *)tempM1a,M,1);      //         z-h_x_hat              : Mx1
    mmul((float *)K,        (float *)tempM1a, (float *)tempN1a,N,M,M,1);  //         K*(z-h_x_hat)          : Nx1
    madd((float *)x_hat_tp, (float *)tempN1a, (float *)x_hat, N,1);       // x_hat = x_hat_tp+K*(z-h_x_hat) : Nx1

    mmul((float *)K,        (float *)H,       (float *)tempNNa, N,M,M,N); //      K*H                       : NxN
    msub((float *)I,        (float *)tempNNa, (float *)tempNNb, N,N);     //      I-(K*H)                   : NxN
    mtra((float *)tempNNb,  (float *)tempNNd, N,N);                        //     (I-K*H)'                  : NxN
    mmul((float *)tempNNb,  (float *)P_tp,    (float *)tempNNc, N,N,N,N); //      (I-K*H)*P_tp              : NxN
    mmul((float *)tempNNc,  (float *)tempNNd, (float *)tempNNe,N,N,N,N);  //      {(I-K*H)*P_tp}*(I-K*H)'   : NxN
    mtra((float *)K,        (float *)K_t,N,M);                            //      K'                        : MxN
    mmul((float *)K,        (float *)R,       (float *)tempNMa, N,M,M,M); //      K*R                       : NxM
    mmul((float *)tempNMa,  (float *)K_t,     (float *)tempNNf,N,M,M,N);  //      (K*R)*K'                  : NxN
    madd((float *)tempNNe,  (float *)tempNNf, (float *)P, N,N);           // P=((I-K*H)*P_tp*(I-K*H)')+(K*R*K'): NxN

    *BiasP_est  = x_hat[2][0];
    *BiasR_est  = x_hat[3][0];

    sqrtP[0] = sqrt(P[0][0]);
    sqrtP[1] = sqrt(P[1][1]);
    sqrtP[2] = sqrt(P[2][2]);
    sqrtP[3] = sqrt(P[3][3]);

    return(0);
}


