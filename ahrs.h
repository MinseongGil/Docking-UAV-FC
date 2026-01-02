#ifndef _ahrs_h
#define _ahrs_h

//#define HILS

extern STACK ahrs_comm_task_stack[AHRS_COMM_TASK_STACK];
void AHRS_Comm_Task(void *arg);

//packet structure
//header(2bytes)+AHRS_COMMAND_SET(1bytes) or AHRS_DATA_SET(1bytes)+TOTAL PAYLOAD LENGTH(1bytes)
//    + PAYLOADS + 16bits fletcher checksum

//Command set, located on AHRS_COMMAND_SET
typedef enum
{
	PACKET_HEADER = 0x7565,
	PACKET_HEADER_MSB = 0x75,
	PACKET_HEADER_LSB = 0x65
}AHRS_3DM_PACKET_HEADER;
typedef enum
{
	BASE_COMMAND_SET = 0x01,
	AHRS_3DM_COMMAND_SET = 0x0c,
	SYSTEM_COMMAND_SET = 0x7f
}AHRS_COMMAND_SET;

typedef enum
{
	AHRS_DATA = 0x80,
	GPS_DATA = 0x81
}AHRS_DATA_SET;

typedef enum
{
	AHRS_VALID = 0x01,
	AHRS_NOT_VALID = 0x00
}AHRS_STATUS;

//payload structure
//	field length + field descriptor + data
//payloads structure
//	(field length + field descriptor + data) + (field length + field descriptor + data)

//Field descriptor, located on PAYLOADS
typedef enum
{
	PING = 0x01,
	SET_TO_IDLE,
	RESUME = 0x06,
	GET_DEVICE_INFO = 0x03,
	GET_DEVICE_DESCRIPTOR_SET,
	DEVICE_BUILT_IN_TEST,
	DEVICE_RESET = 0x7e,
	REPLY = 0xf1
}AHRS_BASE_COMMAND_DESCRIPTOR;

typedef enum 
{
	PING_ECHO = 0x01,
	SET_TO_IDLE_ECHO = 0x02,
	RESUME_ECHO = 0x06,
	GET_DEVICE_INFO_ECHO = 0x03,
	GET_DEVICE_DESCRIPTOR_SET_ECHO = 0x04,
	DEVICE_BUILT_IN_TEST_ECHO = 0x05,
	DEVICE_RESET_ECHO = 0x7e
}COMMAND_ECHO_SET;

typedef enum
{
	ACK_NACK_REPLY = 0x00,
	SUPPRESS_ACK_NACK_REPLY = 0x01
}ACK_NACK_REPLY_OPTION;

typedef enum
{
	POLL_AHRS_DATA = 0x01,
	POLL_GPS_DATA=0x02,
	GET_AHRS_DATARATE_BASE = 0x06,
	GET_GPS_DATARATE_BASE,
	AHRS_MSG_FORMAT,
	GPS_MSG_FORMAT,
	ENABLE_DISABLE_DATA_STREAM = 0x11,
	DEVICE_STARTUP = 0x30,
	GPS_DYNAMICS_MODE = 0x34,
	AHRS_SIGNAL_CONDITIONING_SETTING,
	AHRS_TIMESTAMP,
	ACCEL_BIAS,
	GYRO_BIAS,
	CAPTURE_GYRO_BIAS,
	HARD_IRON_OFFSET = 0x3a,
	SOFT_IRON_MATRIX,
	IMU_AHRS_REALIGN_UP,
	AHRS_REALIGN_NORTH0x3d,
	UART_BAUD_RATE = 0x40,
	DEVICE_DATA_STREAM_FORMAT = 0x60,
	DEVICE_POWER_STATES,
	SAVE_RESTORE_ADVANCED_GPS_STARTUP_SETTING,
	DEVICE_STATUS,
	COMMUNICATION_MODE = 0x10
}AHRS_3DM_COMMAND_DESCRIPTOR;

typedef enum
{
	RAW_ACCEL = 0x01,
	RAW_GYRO,
	RAW_MAG,
	SCALED_ACCEL,
	SCALED_GYRO,
	SCALED_MAG,
	DELTA_THETA,
	DELTA_VELOCITY,
	ORITENTATION_MATRIX,
	QUATERNION,
	ORIENTATION_UPDATE_MATRIX,
	EULER_ANGLE,
	INTERNAL_TIMESTAMP,
	BEACONED_TIMESTAMP,
	STABILIZED_MAG,
	STABILIZED_ACCEL,
	GPS_CORRELATION_TIMESTAMP,
	WRAPPED_RAW_GX3_25_SINGLE_BYTE_PACKET = 0x82
}AHRS_DATA_REFERENCE_DESCRIPTOR;

typedef enum
{
	LLH_POSITION = 0x03,
	ECEF_POSITION,
	NED_VELOCITY,
	ECEF_VELOCITY,
	DOP,
	UTC,
	GPS_TIME,
	CLOCK_INFO,
	GPS_FIX_INFO,
	SPACE_VEHICLE_INFO,
	HARDWARE_STATUS,
	WRAPPED_RAW_NMEA = 0x01,
	WRAPPED_RAW_UBX
}GPS_DATA_REFERENCE_DESCRIPTOR;

typedef enum
{
	APPLY_NEW_SETTING = 0x01,
	READ_BACK_CURRENT_SETTING,
	SAVE_CURRENT_SETTING_AS_STARTUP_SETTING,
	LOAD_STARTUP_SETTING,
	LOAD_FACTORY_DEFAULT_SETTING
}POSSIBLE_FUNCTION_SELECTOR;

typedef enum
{
	DEVICE_AHRS = 0x01,
	DEVICE_GPS
}DEVICE_SELECTOR;

typedef enum
{
	AHRS_RATE_1000HZ = 0x01,
	AHRS_RATE_500HZ = 0x02,
	AHRS_RATE_250HZ = 0x04,
	AHRS_RATE_125HZ = 0x08,
	AHRS_RATE_100HZ = 0x0a,
	AHRS_RATE_50HZ = 0x14,
	AHRS_RATE_40HZ = 0x19,
	AHRS_RATE_20HZ = 0x32,
	AHRS_RATE_10HZ = 0x64
}AHRS_DATA_RATE;

typedef enum
{
	GPS_RATE_4HZ = 0x01,
	GPS_RATE_2HZ = 0x02,
	GPS_RATE_1HZ = 0x04
}GPS_DATA_RATE;

typedef enum
{
	NOT_COMPLETE_PARSE 				= 0x00000000,
	BASE_COMMAND_OK 				= 0x00000001,
	BASE_COMMAND_NOK 				= 0x00000002,
	AHRS_3DM_COMMAND_OK 			= 0x00000004,
	AHRS_3DM_COMMAND_NOK 			= 0x00000008,
	SYSTEM_COMMAND_OK 				= 0x00000010,
	SYSTEM_COMMAND_NOK 				= 0x00000020,
	ACCEL_DATA_PARSE 				= 0x00000040,
	GYRO_DATA_PARSE 				= 0x00000080,
	MAG_DATA_PARSE 					= 0x00000100,
	EULER_DATA_PARSE 				= 0x00000200,
	ORIENTATION_MATRIX_DATA_PARSE 	= 0x00000400,
	QUATERNION_DATA_PARSE 			= 0x00000800,
	LLH_DATA_PARSE 					= 0x00001000,
	NED_DATA_PARSE 					= 0x00002000,
	UTC_DATA_PARSE 					= 0x00004000
}PARSE_STATUS;

typedef enum
{
	GPS_NOT_VALID = 0x0000,
	LL_VALID = 0x0001,
	ELLIPSOID_VALID = 0x0002,
	MSL_VALID = 0x0004,
	HORIZONTAL_ACCURACY_VALID = 0x0008,
	VERTICAL_ACCURACY_VALID = 0x0010,
	GPS_ALL_VALID = 0x001f
}LLH_POSITION_VALID;

typedef enum
{
	VELOCITY_VALID = 0x0001,
	SPEED_VALID = 0x0002,
	GROUND_SPEED_VALID = 0x0004,
	HEADING_VALID = 0x0008,
	SPEED_ACCURACY_VALID = 0x0010,
	HEADING_ACCURACY_VALID = 0x0020
}NED_VELOCITY_VALID;

#pragma pack(push,1)
typedef struct
{
	uint8_t sync1;
	uint8_t sync2;
	uint8_t descriptor_set;
	uint8_t payload_length;
}MICROSTRAIN_AHRS_HEADER;

typedef struct
{
	uint8_t msb;
	uint8_t lsb;
}MICROSTRAIN_AHRS_CHECKSUM;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
}MICROSTRAIN_FIELD_DESCRIPTOR;


typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
}MICROSTRAIN_4BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
	uint8_t data_u8_3;
}MICROSTRAIN_5BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
	uint8_t data_u8_3;
	uint8_t data_u8_4;
}MICROSTRAIN_6BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
	uint8_t data_u8_3;
	uint8_t data_u8_4;
	uint8_t data_u8_5;
}MICROSTRAIN_7BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
	uint8_t data_u8_3;
	uint8_t data_u8_4;
	uint8_t data_u8_5;
	uint8_t data_u8_6;
	uint8_t data_u8_7;
	uint8_t data_u8_8;
}MICROSTRAIN_10BYTE_FIELD;


typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint8_t data_u8_1;
	uint8_t data_u8_2;
	uint8_t data_u8_3;
	uint8_t data_u8_4;
	uint8_t data_u8_5;
	uint8_t data_u8_6;
	uint8_t data_u8_7;
	uint8_t data_u8_8;
	uint8_t data_u8_9;
	uint8_t data_u8_10;
	uint8_t data_u8_11;
}MICROSTRAIN_13BYTE_FIELD;


typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint32_t data_u32_1;
	uint32_t data_u32_2;
	uint32_t data_u32_3;
}MICROSTRAIN_14BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint32_t data_u32_1;
	uint32_t data_u32_2;
	uint32_t data_u32_3;
	uint32_t data_u32_4;
}MICROSTRAIN_18BYTE_FIELD;


typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint32_t data_u32_1;
	uint32_t data_u32_2;
	uint32_t data_u32_3;
	uint32_t data_u32_4;
	uint32_t data_u32_5;
	uint32_t data_u32_6;
	uint32_t data_u32_7;
	uint32_t data_u32_8;
	uint32_t data_u32_9;
}MICROSTRAIN_38BYTE_FIELD;

typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint32_t data_u32_1;
	uint32_t data_u32_2;
	uint32_t data_u32_3;
	uint32_t data_u32_4;
	uint32_t data_u32_5;
	uint32_t data_u32_6;
	uint32_t data_u32_7;
	uint32_t data_u32_8;
	uint16_t data_u16_9;
}MICROSTRAIN_36BYTE_FIELD;


typedef struct
{
	uint8_t field_length;
	uint8_t field_descriptor;
	uint64_t data_u64_1;
	uint64_t data_u64_2;
	uint64_t data_u64_3;
	uint64_t data_u64_4;
	uint32_t data_u32_5;
	uint32_t data_u32_6;
	uint16_t data_u16_7;
}MICROSTRAIN_44BYTE_FIELD;


typedef struct
{
	MICROSTRAIN_AHRS_HEADER header;
	MICROSTRAIN_FIELD_DESCRIPTOR descriptor;
	MICROSTRAIN_AHRS_CHECKSUM checksum;
}MICROSTRAIN_PING_PACKET;

typedef struct
{
	MICROSTRAIN_AHRS_HEADER header;
	MICROSTRAIN_5BYTE_FIELD field;	
	MICROSTRAIN_AHRS_CHECKSUM checksum;
}MICROSTRAIN_SET_DATA_STREAM_FORMAT_PACKET;

typedef struct
{
	MICROSTRAIN_AHRS_HEADER header;
	MICROSTRAIN_13BYTE_FIELD field;
	MICROSTRAIN_AHRS_CHECKSUM checksum;
}MICROSTRAIN_SET_AHRS_MESSAGE_FORMAT_PACKET;

typedef struct
{
	MICROSTRAIN_AHRS_HEADER header;
	MICROSTRAIN_10BYTE_FIELD field;
	MICROSTRAIN_AHRS_CHECKSUM checksum;
}MICROSTRAIN_SET_GPS_MESSAGE_FORMAT_PACKET;


typedef struct
{
	MICROSTRAIN_AHRS_HEADER header;
	MICROSTRAIN_4BYTE_FIELD field;
	MICROSTRAIN_AHRS_CHECKSUM checksum;
}MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET;
#pragma pack(pop)

typedef struct{
	float accX, accY, accZ, P_Rps, Q_Rps, R_Rps, magX, magY, magZ, q0, q1, q2, q3, phi, theta, psi;
    float C11, C12, C13, C21, C22, C23, C31, C32, C33;  // NED --> Body
    double Lat, Lon, Ellipsoid,MSL;
    float Alt, pN, pE, pD, vN, vE, vD;
	float SpdGPS;
    float SpdOverGnd;
    float CourseOverGnd_Deg;
	uint16_t GPS_Valid;
	double LAT_REF;
	double LON_REF;
	uint32_t gps_capture;
}FLIGHTSENSOR;

extern FLIGHTSENSOR ahrs_data;

bool Microstrain_Ping();

bool Microstrain_Set_To_Idle();
bool Microstrain_Resume();

bool Microstrain_Set_Data_Stream(DEVICE_SELECTOR device, FunctionalState new_state);
bool Microstrain_Set_AHRS_Message_Format(AHRS_3DM_COMMAND_DESCRIPTOR command_3dm, AHRS_DATA_RATE data_rate);
bool Microstrain_Set_GPS_Message_Format(AHRS_3DM_COMMAND_DESCRIPTOR command_3dm, GPS_DATA_RATE data_rate);
void Microstrain_Packet_Generate_Checksum(void* packet, uint16_t length, MICROSTRAIN_AHRS_CHECKSUM* checksum);
bool Microstrain_Packet_Checksum_Match(uint8_t* packet,uint8_t length);
bool Microstrain_Poll_AHRS_Data();
bool Microstrain_Poll_GPS_Data();
uint32_t Microstrain_Packet_Parser(uint8_t* packet, uint16_t length);
uint32_t Microstrain_Base_Command(uint8_t* packet, uint16_t length);
uint32_t Microstrain_3DM_Command(uint8_t* packet, uint16_t length);
uint32_t Microstrain_System_Command(uint8_t* packet, uint16_t length);
uint32_t Microstrain_AHRS_Data(uint8_t* packet, uint16_t length);
uint32_t Microstrain_GPS_Data(uint8_t* packet, uint16_t length);


uint32_t ned2body(float N, float E, float D, float C11, float C12, float C13, float C21, float C22, float C23, float C31, float C32, float C33, float *x, float *y, float *z);
uint32_t body2ned(float x, float y, float z, float C11, float C12, float C13, float C21, float C22, float C23, float C31, float C32, float C33, float *N, float *E, float *D);
uint32_t body2ned_Euler(float x, float y, float z, float phi, float theta, float psi, float *N, float *E, float *D);


void Convert_NE_to_LL(float pN, float pE, double *lat, double *lon, double lat_ref, double lon_ref);
void Convert_LL_to_NE(double lat, double lon, float *pN, float *pE, double lat_ref, double lon_ref);


extern uint64_t Decode_8bytes(uint8_t *value, uint64_t* target);
extern uint32_t Decode_4bytes(uint8_t *value, uint32_t* target);
extern uint16_t Decode_2bytes(uint8_t *value, uint16_t* target);

#endif //_ahrs_h
