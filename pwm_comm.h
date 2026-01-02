#ifndef _pwm_comm_h
#define _pwm_comm_h

#define PWM_NEUTRAL 1520



extern STACK pwm_comm_task_stack[PWM_COMM_TASK_STACK];
void PWM_Comm_Task(void* arg);

typedef enum
{
	MANUAL = 0x00000000,
	AUTO
}MANUAL_AUTO_MODE;


extern uint32_t manual_auto_mode;

//#pragma pack(push,1)
//typedef struct
//{
//	uint8_t pwm_header_msb;
//	uint8_t pwm_header_lsb;
//	uint16_t pwm_channel_1;
//	uint16_t pwm_channel_2;
//	uint16_t pwm_channel_3;
//	uint16_t pwm_channel_4;
//	uint16_t pwm_channel_5;
//	uint16_t pwm_channel_6;
//	uint16_t pwm_channel_7;
//	uint16_t pwm_channel_8;
//	uint16_t pwm_channel_9;
//	uint16_t pwm_channel_10;
//	uint16_t pwm_channel_11;
//	uint16_t pwm_channel_12;
//	uint8_t pwm_fletcher_msb;
//	uint8_t pwm_fletcher_lsb;
//}PWM_PACKET;
//#pragma pack(pop)
typedef struct
{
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
}PWM_PACKET_UNALIGNED;

//extern PWM_PACKET pwm_packet;
//extern PWM_PACKET pwm_fcc_packet;
//extern PWM_PACKET_UNALIGNED pwm_packet_share;
//extern PWM_PACKET_UNALIGNED pwm_packet_for_automode;

BOOL PWM_Packet_Parse(uint8_t* buffer, uint32_t length, PVOID orb_pwm_structure);
void PWM_Packet_Generate_Checksum(uint8_t* buffer);
bool PWM_Packet_Checksum_Match(uint8_t* packet);
void PWM_Packet_Share();
void PWM_Packet_Share_For_Auto();
#endif //_pwm_comm_h