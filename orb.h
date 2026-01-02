#ifndef _ORB_H
#define _ORB_H

#define MAXIMUM_WAYPOINT_NUMBER 10
#define MAXIMUM_MISSION_WAYPOINT_NUMBER 30
typedef enum
{
	TYPE_ATTITUDE 	= 0x00000000,
	TYPE_POSITION 	= 0x00000001,
	TYPE_VELOCITY 	= 0x00000002,
	TYPE_CONTROL 	= 0x00000004,
	TYPE_TIME 		= 0x00000008,
	TYPE_PWM 		= 0x00000010,
	TYPE_MODE		= 0x00000020,
	TYPE_ADC		= 0x00000040,
	TYPE_SYSTEM		= 0x00000080,
	TYPE_PWM_AUTO	= 0x00000100,
	TYPE_COMMAND	= 0x00000200,
	TYPE_TARGET		= 0x00000400,
	TYPE_AIRDATA	= 0x00000800,
	TYPE_ACCEL		= 0x00001000,
	TYPE_GYRO		= 0x00002000,
	TYPE_ACCEL_NED	= 0x00004000,
	TYPE_POSITION_EST	= 0x00008000,
	TYPE_ATTITUDE_EST	= 0x00010000,
	TYPE_VELOCITY_EST	= 0x00020000,
	TYPE_WIND			= 0x00040000,
	TYPE_BIAS			= 0x00080000,
	TYPE_THERMAL		= 0x00100000,
	TYPE_MISSION		= 0x00200000,
	TYPE_LANDING		= 0x00400000,
	TYPE_CALIBRATION    = 0x00800000,
	TYPE_MICRO_SD		= 0x01000000
}ORB_DATA_TYPE;

typedef struct
{
	UINT32 type;
	F32 energy_rate;
	F32 energy_accel;
	UINT32 detection;
}ORB_THERMAL;

typedef struct
{
	UINT32 type;
	F32 indicated_airspeed_bias;
	F32 p_bias;
	F32 q_bias;
	F32 r_bias;
}ORB_BIAS;

typedef struct
{
	UINT32 type;
	F32 x;
	F32 y;
	F32 z;
}ORB_ACCEL;

typedef struct
{
	UINT32 type;
	F32 p;
	F32 q;
	F32 r;
}ORB_GYRO;

typedef struct
{
	UINT32 type;
	F32 north;
	F32 east;
	F32 down;
}ORB_ACCEL_NED;
typedef struct
{
	UINT32 type;
	UINT8 ahrs_status;
	F32 phi;
	F32 theta;
	F32 psi;
	F32 psi_course;
	F32 gamma_air;
}ORB_ATTITUDE;

typedef struct
{
	UINT32 type;
	F32 phi_est;
	F32 theta_est;
	F32 psi_est;
	F32 gamma_air_est;
}ORB_ATTITUDE_EST;

typedef struct
{
	UINT32 type;
	F32 position_north_est;
	F32 position_east_est;
	F32 position_down_est;
}ORB_POSITION_EST;

typedef struct
{
	UINT32 type;
	F32 velocity_north_est;
	F32 velocity_east_est;
	F32 velocity_down_est;
}ORB_VELOCITY_EST;

typedef struct
{
	UINT32 type;
	F32 wind_north;
	F32 wind_east;
	F32 wind;
}ORB_WIND;

typedef struct
{
	UINT32 type;
	F32 indicated_airspeed;
	F32 indicated_airspeed_measure;
}ORB_AIRDATA;
//8*2+4*6=40bytes
typedef struct
{
	UINT32 type;
	F64 latitude;
	F64 longitude;
	F64 latitude_reference;
	F64 longitude_reference;
	F32 alitude;
	F32 position_north;
	F32 position_east;
	F32 position_down;
	UINT16 gps_valid;
	UINT32 gps_capture;
}ORB_POSITION;

//4*10=40bytes
typedef struct
{
	UINT32 type;
	F32 velocity_north;
	F32 velocity_east;
	F32 velocity_down;
	F32 speed_inertia;
	F32 speed_over_ground;
	UINT16 gps_valid;
	UINT32 gps_capture;
}ORB_VELOCITY;

//4*13 = 52bytes;

typedef struct
{
	UINT32 type;
	UINT32 total_number_of_waypoints;
	INT32 latitude[MAXIMUM_MISSION_WAYPOINT_NUMBER];
	INT32 longitude[MAXIMUM_MISSION_WAYPOINT_NUMBER];
}ORB_MISSION;

#pragma pack(push,1)
typedef struct
{
	uint8_t pwm_header_msb;
	uint8_t pwm_header_lsb;
	uint16_t pwm_channel_1;
	uint16_t pwm_channel_2;
	uint16_t pwm_channel_3;
	uint16_t pwm_channel_4;
	uint16_t pwm_channel_5;
	uint16_t pwm_channel_6;
	uint16_t pwm_channel_7;
	uint16_t pwm_channel_8;
	uint16_t pwm_channel_9;
	uint16_t pwm_channel_10;
	uint16_t pwm_channel_11;
	uint16_t pwm_channel_12;
	uint8_t pwm_fletcher_msb;
	uint8_t pwm_fletcher_lsb;
}PWM_PACKET;


typedef struct
{
	UINT32 type;
	PWM_PACKET packet;
	UINT32 manual_auto_mode;
}ORB_PWM;
typedef struct
{
	UINT32 type;
	PWM_PACKET packet;
}ORB_PWM_AUTO;
#pragma pack(pop)

//4*6 = 24bytes
typedef struct
{
	UINT32 type;
	F32 aileron;
	F32 elevator;
	F32 throttle;
	F32 rudder;
	F32 aileron_left;
}ORB_CONTROL;

typedef struct
{
	UINT32 type;
	F32 altitude_command;
	F32 altitude_command_update;
	F32 airspeed_command;
	F32 airspeed_command_update;
	F32 phi_command;
	F32 theta_command;
	F32 psi_course_command;
	F32 an_command;
	F32 position_north_reference;
	F32 position_east_reference;
	F32 position_down_reference;
	F32 altitude_ground;
	F32 sin_eta;
	F32 nonlinear_guidance_logic_l1;
	F32 psi_command;
	F32 psi_course_integration_command;
}ORB_COMMAND;

typedef struct
{
	F64 latitude;
	F64 longitude;
	F32 position_north;
	F32 position_east;
	F32 altitude;
	F32 loitering_seconds;
	F32 loitering_radius;
}COMMANDED_TARGET;

typedef struct
{
	F64 latitude;
	F64 longitude;
	F32 altitude;
}DOKDO_TARGET;

typedef struct
{
	UINT32 type;
	UINT32 current_waypoint_number;
	UINT32 last_waypoint_number;
	UINT32 number_of_waypoints;
	F64 current_latitude;
	F64 current_longitude;
	F32 reference_position_north;
	F32 reference_position_east;
	F32 reference_position_down;
	UINT32 reference_point_found;
	COMMANDED_TARGET target[MAXIMUM_WAYPOINT_NUMBER];
}ORB_TARGET;

//4*7 = 28bytes
typedef struct
{
	UINT32 type;
	UINT32 auto_manual;
	UINT32 auto_mode;
	UINT32 state;
	UINT32 dial_position;
	UINT32 is_rf_received_data;
	UINT32 rf_received_data_type;
	UINT32 micro_sd_flag;
	UINT32 micro_sd_status;
	UINT32 calibration_command;
	UINT32 waypoint_update;
	UINT32 current_waypoint_number;
	UINT32 airspeed_command_update;
	UINT32 altitude_command_update;
	UINT32 thermal_mode;
	UINT32 power_save_mode;
	UINT32 is_mission_updated;
	UINT32 mission_end_point_setting; //repeat = 0, loiter = 1
	UINT32 landingpoint_update;
	UINT32 comm_status;
	UINT32 airspeed_flag;
	UINT32 altitude_flag;
}ORB_MODE;

//4*3 = 12bytes
typedef struct
{
	UINT32 type;
	INT32 year;
	INT32 month;
	INT32 day;
	INT32 hours;
	INT32 minutes;
	INT32 seconds;
	INT32 milleseconds;
}ORB_TIME;

//4*7 = 28bytes
typedef struct
{
	UINT32 type;
	UINT32 adc_channel_1;
	UINT32 adc_channel_2;
	UINT32 adc_channel_3;
	UINT32 adc_channel_4;
	UINT32 adc_channel_5;
	UINT32 adc_channel_6;
	UINT32 adc_channel_7;
	UINT32 adc_channel_8;
}ORB_ADC;

//4*4=16bytes
typedef struct
{
	UINT32 type;
	F32 voltage;
	F32 voltage_reference;
	F32 current_1;
	F32 current_2;
}ORB_SYSTEM;


typedef struct
{
	UINT32 type;
	UINT32 calibration_command;
}ORB_CALIBRATION;


typedef struct
{
	UINT32 type;
	UINT32 micro_sd_status;
}ORB_MICRO_SD;



typedef enum
{
	ORB_IN_USE 		= 0x00000001,
	ORB_RESERVED 	= 0x00000000
}ORB_STATUS_ENUM;


typedef struct
{				//by Lee
    double LATgnd, LONgnd;
    float pNgnd, pEgnd, H_gnd, h_s, h_B, psi_runway, psi_select, L_sf, Ngnd_shift, Egnd_shift;
    float alpha, h_flare, gamma_final;
    float h_thrust_cut;
    float H_cmd;
    float gamma0;
    float T_start_descent;
    float Ts;
}LANDING_POINT;

typedef struct
{				//by Lee
	UINT32 type;
	LANDING_POINT LNDG;
}ORB_LANDING;

typedef INT32 ORB_STATUS;

void Orb_Initialize();
BOOL Orb_Advertise(PVOID structure,ORB_DATA_TYPE type);
BOOL Orb_Subscribe(PVOID structure);
BOOL Orb_Publish(PVOID structure);
#endif //ORB_H