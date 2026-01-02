#ifndef _CONTROL_H
#define _CONTROL_H

#define AIRSPEED_NOMINAL	11.8f
#define AIRSPEED_LANDING	11.8f;

extern STACK control_task_stack[CONTROL_TASK_STACK];
void Control_Task(void *arg);

typedef enum
{
	ROLL_SENSOR = 		0x00000000,
	ROLL_ESTIMATION =	0x00000001
}ROLL_SELECTION;


typedef enum
{
	AILERON = 0x00000001,
	ELEVATOR,
	THROTTLE,
	RUDDER,
	AILERON_LEFT,
	DEEPSTALL_ELEVATOR,
	FLAP
}CONTROL_SURFACE;

typedef enum
{
	REVERSE = 0x00,
	NORMAL
}PWM_DIRECTION;

typedef enum
{
	PWM_CHANNEL_1 = 0x00000001,
	PWM_CHANNEL_2,
	PWM_CHANNEL_3,
	PWM_CHANNEL_4,
	PWM_CHANNEL_5,
	PWM_CHANNEL_6,
	PWM_CHANNEL_7,
	PWM_CHANNEL_8,
	PWM_CHANNEL_9,
	PWM_CHANNEL_10,
	PWM_CHANNEL_11,
	PWM_CHANNEL_12,
}PWM_CHANNEL_ENUM;

typedef enum
{
	SEVEN = 950,
	EIGHT = 1050,
	NINE = 1129,
	TEN = 1265,
	TEN_HALF = 1383,
	ELEVEN = 1462,
	TWELVE = 1520,
	ONE = 1598,
	ONE_HALF = 1637,
	TWO = 1735,
	THREE = 1852,
	FOUR = 1990,
	FIVE = 2107
}DIAL_POSITION_OCLOCK;

typedef enum
{
	ZERO_STATE			= 0x00000000,
	GROUND_ACCEL		= 0x00000001,
	TAKEOFF_ASCEND		= 0x00000002,
	WAYPOINT_CIRCUM		= 0x00000004,
	CIRCLE_AROUND_HOME 	= 0x00000008,
	INITIAL_APPROACH	= 0x00000010,
	FINAL_APPROACH		= 0x00000020,
	AUTO_CRAB			= 0x00000040,
	RENDEZVOUS			= 0x00000080,
	POINT_FOLLOWING		= 0x00000100,
	RETRY_LANDING_PLAN	= 0x00000200,
	THERMAL_MODE		= 0x00000400,
	POWER_SAVE_MODE		= 0x00000800,
	MISSION				= 0x00001000,
	HOLD				= 0x00002000
}STATE;

typedef enum
{
	MICRO_SD_ENABLE = 0x00000001,
	MICRO_SD_DISABLE = 0x00000000
}MICRO_SD_STATE;

typedef enum
{
	DIAL_POSITION_0		= 0x00000001,
	DIAL_POSITION_1 	= 0x00000002,
	DIAL_POSITION_2 	= 0x00000004,
	DIAL_POSITION_3 	= 0x00000008,
	DIAL_POSITION_4 	= 0x00000010,
	DIAL_POSITION_5 	= 0x00000020,
	DIAL_POSITION_6 	= 0x00000040,
	DIAL_POSITION_7		= 0x00000080
}DIAL_POSITION;



typedef struct
{
	float kpsic_p;
	float kpsic_i;
	float kpsic_d;
	float kpsi_p;
	float kpsi_i;
	float kpsi_d;
	float kalt_p;
	float kalt_i;
	float kalt_d;
	float kv_p;
	float kv_i;
	float kv_d;
	float ktheta_p;
	float ktheta_i;
	float ktheta_d;
	float kphi_p;
	float kphi_i;
	float kphi_d;
	float kp_p;
	float kp_i;
	float kp_d;
	float kq_p;
	float kq_i;
	float kq_d;
	float kr_p;
	float kr_i;
	float kr_d;
	float tau_p_washout;
	float tau_q_washout;
	float tau_r_washout;
}GAIN;


#pragma pack(push,1)
typedef struct
{
	float positive_angle_radian;
	float negative_angle_radian;
	float positive_angle_pwm;
	float negative_angle_pwm;
	float neutral_pwm;
	float positive_pwm_to_positive_control_gradient;
	float positive_pwm_to_negative_control_gradient;
	float negative_pwm_to_positive_control_gradient;
	float negative_pwm_to_negative_control_gradient;
	float positive_control_to_pwm_gradient;
	float negative_control_to_pwm_gradient;
	float converted_angle_radian;
	float converted_pwm;
	uint32_t control_surface_type;
	uint32_t direction;
	uint16_t* pwm_channel;
	uint16_t* reserved;
}PWM_TO_CONTROL_DEFLECTION;
#pragma pack(pop)

typedef struct
{
	double LATgnd, LONgnd;
	float pNgnd, pEgnd, Hgnd, psi_runway, psi_select;
	float L, gamma0, gamma, gamma_initial, D_remaining;
	float alpha0, alpha, dL_shift, pNgnd_shift, pEgnd_shift, H_above_gnd_cmd;
	float H_at_start, H_final_straight, H_loiter, Rsmall, Rbig, Rs, Rf, Turn_Direction;
	float H_flare;
	float psi, vN, vE, vD;
	float PSIs_best, L_best, PSIf_best, StartDirection, FinishDirection;
	float L2, x, H_thrust_cut;
	int   Use_Laser_Altimeter_Value, Laser_On_Off;
	float Rabort, pNabort, pEabort;
	float H_deep_stall, H_deep_stall_nominal;
	float pNstart, pEstart, distance_beyond;
	float L_straight, gamma_straight;
	float S_vt_deep_stall, Vair_nominal_deep_stall, gamma_air_nominal_deep_stall, de_cmd_nominal_deep_stall, dr_cmd_nominal_deep_stall;
	float V_before_deep_stall, dT_deep_stall;
	float pNdeep, pEdeep, pDdeep;
}LANDING_APPROACH;

typedef struct
{
	int N;
	float dzeta, zeta_f;
	float R, Roll;
	float X0, Y0, Z0, Phi0, Theta0, Psi0;
	float Xf, Yf, Zf, Thetaf, Psif;
	float h_cmd;    // to be used for AutoApproach mode
}COMMAND_PATH;

typedef struct
{
    float de_cmd, dr_cmd, da_cmd, pow_cmd, da_cmd_R, da_cmd_L;
	float de_from_rc, dr_from_rc, da_from_rc, pow_from_rc;
//    float Gain_de, Gain_dr, Gain_da, Gain_pow;
//    float AxCmd, AyCmd, AzCmd;   // specific force acceleration command in XYZ frame
//    float RPM, Pcmd, phi_cmd,PsiC_cmd;
//    float pNref, pEref, pDref;
//    float Vaircmd, Vair, Vgnd, Vair_cmd, dP;
//    float hdot_cmd, theta_cmd;
//    float H_above_gnd;
//    float H_cmd_Update;
//    float pN, pE, pD, vN, vE, vD, h, psiC, h_cmd, h_cmd0;
//    float gamma_air_cmd, gamma_air, psi_cmd, dpsi;
}CONTROL;



void Initialize_Control_Surface(CONTROL_SURFACE surface_type,
								float maximum_angle_degree,float minimum_angle_degree,
								float maximum_pwm, float minimum_pwm, float neutral_pwm,PWM_CHANNEL_ENUM pwm_channel);
void Convert_PWM_To_Angle();
void Convert_Angle_To_PWM();
void Send_PWM();


float Theta_Tracking(float theta_cmd, float theta, float Q_Rps, float Ktheta, float KItheta, float Kq, uint32_t ModeSwitching, float de_cmd_prev, float additional_de);
float Phi_Tracking(float phi_cmd, float phi, float p, float r, float Kphi, float KIphi, float KDphi, float Kr, uint32_t ModeSwitching, float dr_cmd_prev);
float Bumpless_Antiwindup_Ctrl(float u_rest, float KI, float *IntegralVariable, float uMax, float uMin, uint32_t FirstTimeCIC, float u_current);
void Set_Control_Gain(float airspeed, GAIN *gain, float maximum_dynamic_pressure,float minimum_dynamic_pressure, UINT32 dial_position);
float Rate_Limit_Power_Command(float pow_cmd, int ModeSwitching, float dt);
INT32 Waypoint_Mission_Navigation(INT32 total_mission_waypoints,
								  F64 latitude_plane, F64 longitude_plane,
								  F32 velocity_north, F32 velocity_east,
								  INT32 *latitude_mission, INT32 *longitude_mission,
								  F32 *phi_cmd, F32* psi_course_command,
								  F32 gain_psi_course_p,
								  INT32 mission_update_status,
								  INT32 end_point_setting,
								  INT32* change_to_hold);
INT32 Circum_Hold_Navigation(F32 position_north, F32 position_east,
							 F32 velocity_north, F32 velocity_east,
							 F32 wind_north, F32 wind_east,
							 F32 *phi_cmd, F32* sin_eta,
							 INT32 mode_switching);
int Waypoint_Circum_Navigation(int Nt, double Lat, double Lon, 
	float rA_N, float rA_E, 
	float v_N, float v_E, 
	char FlagStart, float Time, 
	float *sine_of_eta, 
	float Vair, float vWind_N, float vWind_E, 
	float KpsiC, 
	float H_error, 
	float *phi_cmd, float *psiC_cmd, float *h_cmd, 
	float h);
void get_distance_and_direction_from_LL1_to_LL2(double Lat1, double Lon1, double Lat2, double Lon2, float *distance, float *psi);
float side_bearing_angle_guidance(int TURN_DIRECTION, float vA_N, float vA_E, float vT_N, float vT_E, float Rref, float sin_eta, float ksi, float DampingRatio);
float waypoint_guidance(double Lat_vehicle, double Lon_vehicle, double Lat_waypoint, double Lon_waypoint, float v_N, float v_E, float KpsiC, float *Distance_Remaining, float *psiC_cmd);
float compute_ksi(float vA_N, float vA_E, float vWind_N, float vWind_E, float vT_N, float vT_E);
float compute_sin_eta_from_GPS(float rA_N, float rA_E, float vA_N, float vA_E, float rT_N, float rT_E, float vT_N, float vT_E);

float Speed_Tracking_A(float Vair_cmd, float Vair, float Ax, float Kv, float KIv, float KDv, int ModeSwitching, float theta_cmd_prev);
float Altitude_Tracking_A(float h_cmd, float h, float Kh, float KIh, int ModeSwitching, float pow_cmd_prev, float Vair, float max_power, float min_power);
float Altitude_Tracking_A_Power_Limit(float h_cmd, float h, float Kh, float KIh, int ModeSwitching, float pow_cmd_prev, float Vair);
int setup_landing_plan(float pN, float pE, float h, float vN, float vE, float VwindN, float VwindE, float Vair_cmd, float phi);
int AutoApproach(float pXs, float pYs, 
	float eXst, float eYst, 
	float pXf, float pYf, 
	float eXft, float eYft, 
	float Rs, float Rf, 
	float StartDirection, float FinishDirection, 
	float *PSIs_best, float *L_best, float *PSIf_best);
int nonlinear_path_following_guidance(float *an_cmd, 
	int *idx_seg_found, int *idx_pt_found, 
	int Ns, float dL, float L1, 
	float pN, float pE, 
	float vN, float vE, 
	float psiC, 
	float *pNref_out, float *pEref_out, 
	int *idx_seg_near, int *idx_pt_near);
int find_RefPt(int Ns, float dL, 
	float pN, float pE, float pD, 
	float L1, int idx_start_seg, int idx_start_pt, 
	float *pNref, float *pEref, float *pDref, 
	int *idx_seg_found, int *idx_pt_found, int *idx_seg_near, int *idx_pt_near);
int guidance_logic(float pN, float pE, float pD, 
	float vN, float vE, float vD, 
	float pNref, float pEref, float pDref, 
	float *acmdN, float *acmdE, float *acmdD);
int setup_path(int CHOICE, float PSIs_best, float StartDirection, float L_best, float PSIf_best, float FinishDirection, float Rs, float Rf);
int generate_segment_info(float X0, float Y0, float Z0, float dX0, float dY0, float dZ0, int Ns, float dL);
int get_position_in_segment(COMMAND_PATH *segment, float zeta, float XYZ[3]);
int get_direction_in_segment(COMMAND_PATH *segment, float zeta, float *Theta, float *Psi);
void find_start_position_for_deep_stall(float pNgnd, float pEgnd, float H_deep_stall, float psi_select, float VwindN, float VwindE, float *pNstart, float *pEstart, float *pNdeep, float *pEdeep);
float circle_around_home_guidance(float R_ref, float rA_N, float rA_E, float v_N, float v_E, float vWind_N, float vWind_E, char FlagStart);
float Convert_An_cmd_to_Phi_Cmd(float an_cmd, float Vgnd, float Vair, float Vwind);
int Setup_Target_Points(int CHOICE, double lat_ref, double lon_ref);

UINT32 Get_State_From_Dial(UINT32 dial_pwm, UINT32 mode_switching);
UINT32 Set_Micro_SD_State_From_Dial(UINT32 dial_pwm);
UINT32 Get_Dial_Position(UINT32 dial_pwm);

float Rate_Limit_Vair_Cmd(float vair_cmd, int mode_switching, float vair_current, float dt);
float Rate_Limit_H_Cmd(float h_cmd, int mode_switching, float h_current,float dt);

float Create_Phi_Cmd_Under_Strong_Wind(float pN0, float pE0 ,
									   float pN, float pE, 
									   float vN, float vE,  
									   float psi_wind, 
									   int FirstTimeAutoCrab, 
									   double *Lat_wp, double *Lon_wp,
									   double latitude_reference, double longitude_reference,
									   float KpsiC, float *psiC_cmd);


void body2ned_Z(float x, float y, float z, float phi, float theta, float *D);


#endif