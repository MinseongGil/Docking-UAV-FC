#include "pch.h"

PWM_PACKET pwm_packet;
PWM_PACKET pwm_fcc_packet;


STACK pwm_comm_task_stack[PWM_COMM_TASK_STACK];

uint32_t manual_auto_mode = MANUAL;

void PWM_Comm_Task(void* arg)
{
	uint8_t receive_buffer[COMM_BUFFERLENGTH+1] = {0,};
	uint32_t receive_length = 0;
	ORB_PWM pwm;
	ORB_PWM_AUTO pwm_auto;
	Orb_Advertise((PVOID)&pwm,TYPE_PWM);
	Orb_Advertise((PVOID)&pwm_auto,TYPE_PWM_AUTO);
	while(1)
	{
		receive_length=USART_Receive(UART4,&receive_buffer[0]);
		PWM_Packet_Parse(&receive_buffer[0], receive_length,(PVOID)&pwm);
		
		if(pwm.packet.pwm_channel_5>1500)
		{
			pwm.manual_auto_mode = MANUAL;
		}
		else
		{
			pwm.manual_auto_mode = AUTO;
		}
		Orb_Publish((PVOID)&pwm);
		
		Orb_Subscribe((PVOID)&pwm_auto);
//		pwm_auto.packet.pwm_header_msb = 0x7e;
//		pwm_auto.packet.pwm_header_lsb = 0x81;
//		PWM_Packet_Generate_Checksum((uint8_t*)&pwm_auto.packet);
		
		
		USART_Transmit(UART4,(uint8_t*)&pwm_auto.packet,sizeof(PWM_PACKET));
		//printf("%d %d %d %d\r\n",pwm.packet.pwm_channel_1,pwm.packet.pwm_channel_2,pwm.packet.pwm_channel_3,pwm.packet.pwm_channel_4);
		
		//Wait_Task() must be placed on the end of while loop
		//to ensure loop time.
		Wait_Task();
	}
}

void PWM_Packet_Generate_Checksum(uint8_t* buffer)
{
	uint8_t i = 0;
	uint8_t length = sizeof(PWM_PACKET);
	uint8_t msb = 0;
	uint8_t lsb = 0;
	for(i=0;i<length-2;i++)
	{
		msb = msb+buffer[i];
		lsb = lsb+msb;
	}
	buffer[length-2] = msb;
	buffer[length-1] = lsb;
}

BOOL PWM_Packet_Parse(uint8_t* buffer, uint32_t length, PVOID orb_pwm_structure)
{
	uint32_t i = 0;
	static uint16_t header_detection = 0x0000;
	static uint8_t packet[64] = {0,};
	static uint8_t parse_mode = 0;
	static uint8_t packet_index = 0;
	static uint8_t packet_length = sizeof(PWM_PACKET);
	BOOL is_parsed = FALSE;
	ORB_PWM* p_pwm_packet = (ORB_PWM*)orb_pwm_structure;
	for(i=0;i<length;i++)
	{
		header_detection |= buffer[i];
		if(parse_mode==1 && packet_index<packet_length)
		{
			packet[packet_index] = buffer[i];
			packet_index++;
			if(packet_index==packet_length)
			{
				packet_index = 0;
				parse_mode = 0;
				if(PWM_Packet_Checksum_Match(&packet[0])==true)
				{
					memcpy((PVOID)&p_pwm_packet->packet,&packet[0],packet_length);
					is_parsed = TRUE;
				}
				memset(&packet[0],0,packet_length);
			}
		}
		if(header_detection == 0x7e81 && parse_mode==0)
		{
			parse_mode = 1;
			packet[0] = 0x7e;
			packet[1] = 0x81;
			packet_index = 2;
		}
		header_detection = header_detection<<8;
	}
	return is_parsed;
}

bool PWM_Packet_Checksum_Match(uint8_t* packet)
{
	uint8_t i = 0;
	uint8_t length = sizeof(PWM_PACKET);
	uint8_t msb = 0;
	uint8_t lsb = 0;
	for(i=0;i<length-2;i++)
	{
		msb = msb+packet[i];
		lsb = lsb+msb;
	}
	if(packet[length-2] == msb && packet[length-1] == lsb)
	{
		return true;
	}
	else
	{
		return false;
	}
}
