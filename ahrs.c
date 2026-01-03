#include "pch.h"

//#define HILS

static FLIGHTSENSOR ahrs_data;
STACK ahrs_comm_task_stack[AHRS_COMM_TASK_STACK];
void AHRS_Comm_Task(void *arg)
{
	uint32_t sampling_time = 0;
	ahrs_data.gps_capture = RESET;
	ORB_ATTITUDE attitude;
	ORB_POSITION position;
	ORB_VELOCITY velocity;
	ORB_ACCEL accel;
	ORB_GYRO gyro;
	float quater_seconds = 0.05f;
	float quater_seconds_counter = 0.0f;
	ahrs_data.GPS_Valid = 0x0000;
	float dT = 0.0f;
	
	Orb_Advertise((PVOID)&attitude,TYPE_ATTITUDE);
	Orb_Advertise((PVOID)&position,TYPE_POSITION);
	Orb_Advertise((PVOID)&velocity,TYPE_VELOCITY);
	Orb_Advertise((PVOID)&accel,TYPE_ACCEL);
	Orb_Advertise((PVOID)&gyro,TYPE_GYRO);
	
	
	position.gps_capture = RESET;
	position.gps_valid = 0x0000;
	velocity.gps_capture = RESET;
	velocity.gps_valid = 0x0000;
	dT = Get_Task_Period_Seconds();
	LED1_TOGGLE;
	
//	Task_Start_Delay(30000); //Wait for ahrs booting

#ifdef PERIOD_100US
	Sleep(30000);
#else
	Sleep(3000);
#endif
//	Sleep(30000); //Wait for ahrs booting

restart_ahrs:
	while(Microstrain_Ping()!=true)
	{
#ifdef PERIOD_100US
		Sleep(1000);
#else
		Sleep(100);
#endif
//		Sleep(1000);
		Wait_Task();
	}
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
		Sleep(1000);
#else
		Sleep(100);
#endif
	Microstrain_Set_To_Idle();
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
		Sleep(1000);
#else
		Sleep(100);
#endif
	Microstrain_Set_To_Idle();
	LED1_TOGGLE;
	LED2_TOGGLE;
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	Microstrain_Set_Data_Stream(DEVICE_AHRS,DISABLE);
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	Microstrain_Set_Data_Stream(DEVICE_GPS,DISABLE);
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	Microstrain_Set_AHRS_Message_Format(AHRS_MSG_FORMAT,AHRS_RATE_1000HZ);
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	Microstrain_Set_GPS_Message_Format(GPS_MSG_FORMAT,GPS_RATE_4HZ);
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	Microstrain_Resume();
	LED1_TOGGLE;
	
#ifdef PERIOD_100US
	Sleep(1000);
#else
	Sleep(100);
#endif
	
	while(1)
	{
		//Orb_Subscribe((PVOID)&attitude);
		//Orb_Subscribe((PVOID)&position);
		//Orb_Subscribe((PVOID)&velocity);
		
		//		Microstrain_Set_AHRS_Message_Format(AHRS_MSG_FORMAT, SCALED_ACCEL,AHRS_RATE_100HZ);
		if(quater_seconds_counter>=quater_seconds)
		{
			if(Microstrain_Poll_GPS_Data()==true)
			{
				LED1_TOGGLE;
			}
			if(ahrs_data.GPS_Valid == GPS_ALL_VALID)
			{
				if(ahrs_data.gps_capture == RESET)
				{
					ahrs_data.gps_capture = SET;
					ahrs_data.LAT_REF = ahrs_data.Lat;
					ahrs_data.LON_REF = ahrs_data.Lon;
					position.latitude_reference = ahrs_data.LAT_REF;
					position.longitude_reference = ahrs_data.LON_REF;
					
				}
				position.latitude = ahrs_data.Lat;
				position.longitude = ahrs_data.Lon;
				position.alitude = ahrs_data.MSL;
				Convert_LL_to_NE(ahrs_data.Lat,ahrs_data.Lon,&ahrs_data.pN,&ahrs_data.pE,ahrs_data.LAT_REF,ahrs_data.LON_REF);
				position.position_north = ahrs_data.pN;
				position.position_east = ahrs_data.pE;
				position.position_down = -ahrs_data.MSL;
				position.gps_valid = ahrs_data.GPS_Valid;
				position.gps_capture = ahrs_data.gps_capture;
				velocity.velocity_north = ahrs_data.vN;
				velocity.velocity_east = ahrs_data.vE;
				velocity.velocity_down = ahrs_data.vD;
				velocity.speed_over_ground = ahrs_data.SpdOverGnd;
				velocity.gps_valid = ahrs_data.GPS_Valid;
				velocity.gps_capture = ahrs_data.gps_capture;
				velocity.speed_inertia = sqrtf(velocity.velocity_north*velocity.velocity_north+
											   velocity.velocity_east*velocity.velocity_east+
												   velocity.velocity_down*velocity.velocity_down);
				if(!isnan(ahrs_data.CourseOverGnd_Deg))
				{
					attitude.psi_course = D2R32(ahrs_data.CourseOverGnd_Deg);
					//attitude.psi_course = atan2f(velocity.velocity_east,velocity.velocity_north);
				}
			}
			else
			{
				ahrs_data.gps_capture = RESET;
				position.gps_capture = RESET;
				position.gps_valid = ahrs_data.GPS_Valid;
				velocity.gps_capture = RESET;
				velocity.gps_valid = ahrs_data.GPS_Valid;
			}
			quater_seconds_counter = 0.0f;
		}
		else
		{
			if(Microstrain_Poll_AHRS_Data()==true)
			{
				attitude.ahrs_status = AHRS_VALID;
				//LED2_TOGGLE;
			}
			else
			{
				attitude.ahrs_status = AHRS_NOT_VALID;
				Orb_Publish((PVOID)&attitude);
				Orb_Publish((PVOID)&position);
				Orb_Publish((PVOID)&velocity);
				Orb_Publish((PVOID)&accel);
				Orb_Publish((PVOID)&gyro);
				goto restart_ahrs;
			}
			accel.x = ahrs_data.accX;
			accel.y = ahrs_data.accY;
			accel.z = ahrs_data.accZ;
			gyro.p = ahrs_data.P_Rps;
			gyro.q = ahrs_data.Q_Rps;
			gyro.r = ahrs_data.R_Rps;
			attitude.phi = ahrs_data.phi;
			attitude.theta = ahrs_data.theta;
			attitude.psi = ahrs_data.psi;
			
			quater_seconds_counter = quater_seconds_counter+dT;
		}
		
		Orb_Publish((PVOID)&attitude);
		Orb_Publish((PVOID)&position);
		Orb_Publish((PVOID)&velocity);
		Orb_Publish((PVOID)&accel);
		Orb_Publish((PVOID)&gyro);

		sampling_time=(sampling_time+1)%100;
		
		Wait_Task();
	}
}

bool Microstrain_Ping()
{
	MICROSTRAIN_PING_PACKET packet;
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	packet.header.sync1 = 0x75;
	packet.header.sync2 = 0x65;
	packet.header.descriptor_set = PING;
	packet.header.payload_length = sizeof(packet.descriptor);
	packet.descriptor.field_length = 0x02;
	packet.descriptor.field_descriptor = 0x01;
	Microstrain_Packet_Generate_Checksum(&packet,sizeof(MICROSTRAIN_PING_PACKET),&packet.checksum);
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#endif
        
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0],length)&BASE_COMMAND_OK) != 0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
	
}


bool Microstrain_Set_To_Idle()
{
	MICROSTRAIN_PING_PACKET packet;
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	packet.header.sync1 = 0x75;
	packet.header.sync2 = 0x65;
	packet.header.descriptor_set = PING;
	packet.header.payload_length = sizeof(packet.descriptor);
	packet.descriptor.field_length = sizeof(packet.descriptor);
	packet.descriptor.field_descriptor = SET_TO_IDLE;
	Microstrain_Packet_Generate_Checksum(&packet,sizeof(MICROSTRAIN_PING_PACKET),&packet.checksum);
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0],length)&BASE_COMMAND_OK) != 0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
	
}

bool Microstrain_Resume()
{
	MICROSTRAIN_PING_PACKET packet;
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	packet.header.sync1 = 0x75;
	packet.header.sync2 = 0x65;
	packet.header.descriptor_set = PING;
	packet.header.payload_length = sizeof(packet.descriptor);
	packet.descriptor.field_length = sizeof(packet.descriptor);
	packet.descriptor.field_descriptor = RESUME;
	Microstrain_Packet_Generate_Checksum(&packet,sizeof(MICROSTRAIN_PING_PACKET),&packet.checksum);
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&packet,sizeof(MICROSTRAIN_PING_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0],length)&BASE_COMMAND_OK) != 0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
	
}

bool Microstrain_Set_Data_Stream(DEVICE_SELECTOR device, FunctionalState new_state)
{
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	MICROSTRAIN_SET_DATA_STREAM_FORMAT_PACKET stream;
	
	stream.header.sync1 = 0x75;
	stream.header.sync2 = 0x65;
	stream.header.descriptor_set = AHRS_3DM_COMMAND_SET;
	stream.header.payload_length = sizeof(stream.field);
	stream.field.field_length = sizeof(stream.field);
	stream.field.field_descriptor = ENABLE_DISABLE_DATA_STREAM;
	stream.field.data_u8_1 = APPLY_NEW_SETTING;
	stream.field.data_u8_2 = (uint8_t)device;
	stream.field.data_u8_3 = (uint8_t)new_state;
	Microstrain_Packet_Generate_Checksum(&stream,sizeof(MICROSTRAIN_SET_DATA_STREAM_FORMAT_PACKET),&stream.checksum);
        
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&stream,sizeof(MICROSTRAIN_SET_DATA_STREAM_FORMAT_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&stream,sizeof(MICROSTRAIN_SET_DATA_STREAM_FORMAT_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0], length) & AHRS_3DM_COMMAND_OK) !=0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
}


bool Microstrain_Set_AHRS_Message_Format(AHRS_3DM_COMMAND_DESCRIPTOR command_3dm, AHRS_DATA_RATE data_rate)
{
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	MICROSTRAIN_SET_AHRS_MESSAGE_FORMAT_PACKET message_format;
	
	message_format.header.sync1 = 0x75;
	message_format.header.sync2 = 0x65;
	message_format.header.descriptor_set = AHRS_3DM_COMMAND_SET;
	message_format.header.payload_length = sizeof(message_format.field);
	message_format.field.field_length = sizeof(message_format.field);
	message_format.field.field_descriptor = command_3dm;
	message_format.field.data_u8_1 = APPLY_NEW_SETTING;
	message_format.field.data_u8_2 = 0x03;
	message_format.field.data_u8_3 = (uint8_t)SCALED_ACCEL;
	message_format.field.data_u8_4 = 0;
	message_format.field.data_u8_5 = data_rate;
	message_format.field.data_u8_6 = (uint8_t)SCALED_GYRO;
	message_format.field.data_u8_7 = 0;
	message_format.field.data_u8_8 = data_rate;
	message_format.field.data_u8_9 = (uint8_t)ORITENTATION_MATRIX;
	message_format.field.data_u8_10 = 0;
	message_format.field.data_u8_11 = data_rate;
	Microstrain_Packet_Generate_Checksum(&message_format,sizeof(MICROSTRAIN_SET_AHRS_MESSAGE_FORMAT_PACKET),&message_format.checksum);
	
	
        
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&message_format,sizeof(MICROSTRAIN_SET_AHRS_MESSAGE_FORMAT_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&message_format,sizeof(MICROSTRAIN_SET_AHRS_MESSAGE_FORMAT_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0], length) & AHRS_3DM_COMMAND_OK) !=0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
}

bool Microstrain_Set_GPS_Message_Format(AHRS_3DM_COMMAND_DESCRIPTOR device, GPS_DATA_RATE data_rate)
{
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	MICROSTRAIN_SET_GPS_MESSAGE_FORMAT_PACKET message_format;
	
	message_format.header.sync1 = 0x75;
	message_format.header.sync2 = 0x65;
	message_format.header.descriptor_set = AHRS_3DM_COMMAND_SET;
	message_format.header.payload_length = sizeof(message_format.field);
	message_format.field.field_length = sizeof(message_format.field);
	message_format.field.field_descriptor = device;
	message_format.field.data_u8_1 = APPLY_NEW_SETTING;
	message_format.field.data_u8_2 = 0x02;
	message_format.field.data_u8_3 = (uint8_t)LLH_POSITION;
	message_format.field.data_u8_4 = 0;
	message_format.field.data_u8_5 = data_rate;
	message_format.field.data_u8_6 = (uint8_t)NED_VELOCITY;
	message_format.field.data_u8_7 = 0;
	message_format.field.data_u8_8 = data_rate;
	Microstrain_Packet_Generate_Checksum(&message_format,sizeof(MICROSTRAIN_SET_GPS_MESSAGE_FORMAT_PACKET),&message_format.checksum);
	
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&message_format,sizeof(MICROSTRAIN_SET_GPS_MESSAGE_FORMAT_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&message_format,sizeof(MICROSTRAIN_SET_GPS_MESSAGE_FORMAT_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0], length) & AHRS_3DM_COMMAND_OK) !=0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
}
bool Microstrain_Poll_AHRS_Data()
{
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET packet;
	packet.header.sync1 = PACKET_HEADER_MSB;
	packet.header.sync2 = PACKET_HEADER_LSB;
	packet.header.descriptor_set = AHRS_3DM_COMMAND_SET;
	packet.header.payload_length = sizeof(packet.field);
	packet.field.field_length = sizeof(packet.field);
	packet.field.field_descriptor = POLL_AHRS_DATA; //
	packet.field.data_u8_1 = SUPPRESS_ACK_NACK_REPLY;
	packet.field.data_u8_2 = 0x00;
	Microstrain_Packet_Generate_Checksum(&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET),&packet.checksum);
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(60);
#else
	Sleep(6);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0], length) & (ACCEL_DATA_PARSE | GYRO_DATA_PARSE | ORIENTATION_MATRIX_DATA_PARSE)) !=0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
}

bool Microstrain_Poll_GPS_Data()
{
	uint8_t buffer[COMM_BUFFERLENGTH] = {0,};
	uint32_t length = 0;
	MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET packet;
	packet.header.sync1 = PACKET_HEADER_MSB;
	packet.header.sync2 = PACKET_HEADER_LSB;
	packet.header.descriptor_set = AHRS_3DM_COMMAND_SET;
	packet.header.payload_length = sizeof(packet.field);
	packet.field.field_length = sizeof(packet.field);
	packet.field.field_descriptor = POLL_GPS_DATA;
	packet.field.data_u8_1 = SUPPRESS_ACK_NACK_REPLY;
	packet.field.data_u8_2 = 0x00;
	Microstrain_Packet_Generate_Checksum(&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET),&packet.checksum);
        
#ifndef HILS
	USART_Transmit(USART3,(uint8_t*)&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET));
#else
	USART_Transmit(USART2,(uint8_t*)&packet,sizeof(MICROSTRAIN_POLL_AHRS_GPS_DATA_PACKET));
#endif
#ifdef PERIOD_100US
	Sleep(60);
#else
	Sleep(6);
#endif
        
#ifndef HILS
	length=USART_Receive(USART3,&buffer[0]);
#else
	length=USART_Receive(USART2,&buffer[0]);
#endif
	if(length==0)
	{
		return false;
	}
	if((Microstrain_Packet_Parser(&buffer[0], length) & (LLH_DATA_PARSE | NED_DATA_PARSE))!=0)
	{
		//		USART_Transmit(USART1,&buffer[0],length);
		return true;
	}
	else
	{
		return false;
	}
}


void Microstrain_Packet_Generate_Checksum(void* packet, uint16_t length, MICROSTRAIN_AHRS_CHECKSUM* checksum)
{
	uint16_t i = 0;
	uint8_t msb = 0;
	uint8_t lsb = 0;
	uint8_t *packet_pointer=(uint8_t*)packet;
	for(i=0;i<length-2;i++)
	{
		msb = msb+packet_pointer[i];
		lsb = lsb+msb;
	}
	checksum->msb = msb;
	checksum->lsb = lsb;
}


bool Microstrain_Packet_Checksum_Match(uint8_t* packet,uint8_t length)
{
	uint8_t i = 0;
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

uint32_t Microstrain_Base_Command(uint8_t* packet, uint16_t length)
{
	uint32_t parse_status = BASE_COMMAND_NOK;
	uint8_t header_packet_descriptor = packet[2];
	//	uint8_t payload_length = packet[3];
	//	uint8_t field_length = packet[4];
	uint8_t field_descriptor = packet[5];
	//	uint8_t field_echo_command = packet[6];
	uint8_t field_error_code = packet[7];
	
	if(header_packet_descriptor==BASE_COMMAND_SET)
	{
		if(field_descriptor==REPLY && field_error_code ==0)
		{
			parse_status = BASE_COMMAND_OK;
			return parse_status;
		}
		else
		{
			return parse_status;
		}
	}
	else
	{
		return parse_status;
	}
}
uint32_t Microstrain_3DM_Command(uint8_t* packet, uint16_t length)
{
	uint32_t parse_status = AHRS_3DM_COMMAND_NOK;
	uint8_t header_packet_descriptor = packet[2];
	uint8_t field_descriptor = packet[5];
	uint8_t field_error_code = packet[7];
	
	if(header_packet_descriptor == AHRS_3DM_COMMAND_SET)
	{
		if(field_descriptor == REPLY && field_error_code == 0)
		{
			parse_status = AHRS_3DM_COMMAND_OK;
			return parse_status;
		}
		else
		{
			return parse_status;
		}
	}
	else
	{
		return NOT_COMPLETE_PARSE;
	}
}
uint32_t Microstrain_System_Command(uint8_t* packet, uint16_t length)
{
	
	return NOT_COMPLETE_PARSE;
}

uint32_t Microstrain_AHRS_Data(uint8_t* packet, uint16_t length)
{
	uint32_t parse_status = NOT_COMPLETE_PARSE;
	uint8_t payload_length = packet[3];
	uint8_t field_length = packet[4];
	uint8_t payload_index = 4;
	uint8_t field_descriptor = packet[5];
	
	if(payload_length!=length-6)
	{
		return parse_status;
	}
	else
	{
		while(payload_length>0 && field_length!=0)
		{
			field_length = packet[payload_index];
			field_descriptor = packet[payload_index+1];
			
			switch(field_descriptor)
			{
				case RAW_ACCEL:
				break;
				case RAW_GYRO:
				break;
				case RAW_MAG:
				break;
				case SCALED_ACCEL:
				parse_status |= ACCEL_DATA_PARSE;
				Decode_4bytes(&packet[payload_index+2],(uint32_t*)&ahrs_data.accX);
				Decode_4bytes(&packet[payload_index+6],(uint32_t*)&ahrs_data.accY);
				Decode_4bytes(&packet[payload_index+10],(uint32_t*)&ahrs_data.accZ);
				ahrs_data.accX = ahrs_data.accX*GRAVITY_ACCELERATION_FLOAT;
				ahrs_data.accY = ahrs_data.accY*GRAVITY_ACCELERATION_FLOAT;
				ahrs_data.accZ = ahrs_data.accZ*GRAVITY_ACCELERATION_FLOAT;
				break;
				case SCALED_GYRO:
				parse_status |= GYRO_DATA_PARSE;
				Decode_4bytes(&packet[payload_index+2],(uint32_t*)&ahrs_data.P_Rps);
				Decode_4bytes(&packet[payload_index+6],(uint32_t*)&ahrs_data.Q_Rps);
				Decode_4bytes(&packet[payload_index+10],(uint32_t*)&ahrs_data.R_Rps);
				break;
				case SCALED_MAG:
				break;
				case DELTA_THETA:
				break;
				case DELTA_VELOCITY:
				break;
				case ORITENTATION_MATRIX:
				parse_status |= ORIENTATION_MATRIX_DATA_PARSE;
				Decode_4bytes(&packet[payload_index+2],(uint32_t*)&ahrs_data.C11);
				Decode_4bytes(&packet[payload_index+6],(uint32_t*)&ahrs_data.C12);
				Decode_4bytes(&packet[payload_index+10],(uint32_t*)&ahrs_data.C13);
				Decode_4bytes(&packet[payload_index+14],(uint32_t*)&ahrs_data.C21);
				Decode_4bytes(&packet[payload_index+18],(uint32_t*)&ahrs_data.C22);
				Decode_4bytes(&packet[payload_index+22],(uint32_t*)&ahrs_data.C23);
				Decode_4bytes(&packet[payload_index+26],(uint32_t*)&ahrs_data.C31);
				Decode_4bytes(&packet[payload_index+30],(uint32_t*)&ahrs_data.C32);
				Decode_4bytes(&packet[payload_index+34],(uint32_t*)&ahrs_data.C33);
				break;
				case QUATERNION:
				break;
				case ORIENTATION_UPDATE_MATRIX:
				break;
				case EULER_ANGLE:
				break;
			}
			payload_index = payload_index+field_length;
			payload_length = payload_length-field_length;
		}
		if (ahrs_data.C13 > 1.0)
		{
			ahrs_data.C13 = 1.0;
		}
		if (ahrs_data.C13 < -1.0) 
		{
			ahrs_data.C13 = -1.0;
		}
		
		ahrs_data.phi = atan2f(ahrs_data.C23, ahrs_data.C33);
		ahrs_data.theta = -asinf(ahrs_data.C13);
		ahrs_data.psi = atan2f(ahrs_data.C12, ahrs_data.C11);
		return parse_status;
	}
}


uint32_t Microstrain_GPS_Data(uint8_t* packet, uint16_t length)
{
	uint32_t parse_status = NOT_COMPLETE_PARSE;
	uint8_t payload_length = packet[3];
	uint8_t field_length = packet[4];
	uint8_t payload_index = 4;
	uint8_t field_descriptor = packet[5];
	if(payload_length!=length-6)
	{
		return parse_status;
	}
	else
	{
		while(payload_length>0 && field_length!=0)
		{
			field_length = packet[payload_index];
			field_descriptor = packet[payload_index+1];
			switch(field_descriptor)
			{
				case LLH_POSITION:
				parse_status |= LLH_DATA_PARSE;
				Decode_8bytes(&packet[payload_index+2],(uint64_t*)&ahrs_data.Lat);
				Decode_8bytes(&packet[payload_index+10],(uint64_t*)&ahrs_data.Lon);
				Decode_8bytes(&packet[payload_index+18],(uint64_t*)&ahrs_data.Ellipsoid);//Ellipsoid
				Decode_8bytes(&packet[payload_index+26],(uint64_t*)&ahrs_data.MSL);//MSL
				//Decode_4bytes(&packet[payload_index+34],(uint32_t*)&ahrs_data.test);
				//Decode_4bytes(&packet[payload_index+38],(uint32_t*)&ahrs_data.test);
				//Decode_4bytes(&packet[payload_index+42],(uint32_t*)&ahrs_data.test);
				Decode_2bytes(&packet[payload_index+42],(uint16_t*)&ahrs_data.GPS_Valid);
				ahrs_data.Alt = ahrs_data.MSL;
				break;
				case ECEF_POSITION:
				break;
				case NED_VELOCITY:
				parse_status |= NED_DATA_PARSE;
				Decode_4bytes(&packet[payload_index+2],(uint32_t*)&ahrs_data.vN);
				Decode_4bytes(&packet[payload_index+6],(uint32_t*)&ahrs_data.vE);
				Decode_4bytes(&packet[payload_index+10],(uint32_t*)&ahrs_data.vD);
				Decode_4bytes(&packet[payload_index+14],(uint32_t*)&ahrs_data.SpdGPS);
				Decode_4bytes(&packet[payload_index+18],(uint32_t*)&ahrs_data.SpdOverGnd);
				Decode_4bytes(&packet[payload_index+22],(uint32_t*)&ahrs_data.CourseOverGnd_Deg);
				break;
				case ECEF_VELOCITY:
				break;
				case UTC:
				parse_status |= UTC_DATA_PARSE;
				break;
				case GPS_TIME:
				break;
			}
			payload_index = payload_index+field_length;
			payload_length = payload_length-field_length;
		}
		return parse_status;
	}
}

uint32_t Microstrain_Packet_Parser(uint8_t* buffer, uint16_t length)
{
	
	uint16_t i=0;
	static uint8_t packet[256]={0,};
	static uint8_t packet_index = 0;
	static uint8_t payload_length = 0;
	static uint16_t header_detection = 0x0000;
	static uint8_t parse_mode=0;
	static uint8_t command_set = 0x00;
	static uint32_t parse_status = NOT_COMPLETE_PARSE;
	static uint8_t length_without_payload = sizeof(MICROSTRAIN_AHRS_HEADER)+sizeof(MICROSTRAIN_AHRS_CHECKSUM);
	for(i=0;i<length;i++)
	{
		header_detection |= buffer[i];
		
		if(parse_mode==1)
		{
			packet[packet_index] = buffer[i];
			switch(packet_index)
			{
				case 2:
				command_set = packet[packet_index];
				break;
				case 3:
				payload_length = packet[packet_index];
				break;
			}
			packet_index++;
			if(packet_index ==(payload_length+length_without_payload) && packet_index>3)
			{
				if(Microstrain_Packet_Checksum_Match(&packet[0],packet_index)==true)
				{
					switch(command_set)
					{
						case BASE_COMMAND_SET:
						parse_status |= Microstrain_Base_Command(&packet[0],packet_index);
						break;
						case AHRS_3DM_COMMAND_SET:
						parse_status |= Microstrain_3DM_Command(&packet[0],packet_index);
						break;
						case SYSTEM_COMMAND_SET:
						//parse_status |=SYSTEM_COMMAND_PARSE;
						break;
						case AHRS_DATA:
						parse_status |=Microstrain_AHRS_Data(&packet[0],packet_index);
						break;
						case GPS_DATA:
						parse_status |=Microstrain_GPS_Data(&packet[0],packet_index);
						break;
					}
				}
				parse_mode = 0;
				packet_index = 0;
				payload_length = 0;
				command_set = 0x00;
				memset(packet,0,256);
			}
		}
		
		if(header_detection == PACKET_HEADER)
		{
			parse_mode = 1;
			packet[0] = PACKET_HEADER_MSB;
			packet[1] = PACKET_HEADER_LSB;
			packet_index = 2;
			payload_length = 0;
			command_set = 0x00;
		}
		header_detection = header_detection<<8;
	}
	
	return parse_status;
}


uint32_t ned2body(float N, float E, float D, float C11, float C12, float C13, float C21, float C22, float C23, float C31, float C32, float C33, float *x, float *y, float *z)
{
	
	*x = C11*N+C12*E+C13*D;
	*y = C21*N+C22*E+C23*D;
	*z = C31*N+C32*E+C33*D;
	
	return 0;
}

uint32_t body2ned(float x, float y, float z, float C11, float C12, float C13, float C21, float C22, float C23, float C31, float C32, float C33, float *N, float *E, float *D)
{
	*N = C11*x+C21*y+C31*z;
	*E = C12*x+C22*y+C32*z;
	*D = C13*x+C23*y+C33*z;
	
	return 0;
}

uint32_t body2ned_Euler(float x, float y, float z, float phi, float theta, float psi, float *N, float *E, float *D)
{
	float C11, C12, C13, C21, C22, C23, C31, C32, C33;
	
	C11=  cosf(psi)*cosf(theta);
	C12=  sinf(psi)*cosf(theta);
	C13= -sinf(theta);
	
	C21= -sinf(psi)*cosf(phi)+cosf(psi)*sinf(theta)*sinf(phi);
	C22=  cosf(psi)*cosf(phi)+sinf(psi)*sinf(theta)*sinf(phi);
	C23=  cosf(theta)*sinf(phi);
	
	C31=  sinf(psi)*sinf(phi)+cosf(psi)*sinf(theta)*cosf(phi);
	C32= -cosf(psi)*sinf(phi)+sinf(psi)*sinf(theta)*cosf(phi);
	C33=  cosf(theta)*cosf(phi);
	
	*N = C11*x+C21*y+C31*z;
	*E = C12*x+C22*y+C32*z;
	*D = C13*x+C23*y+C33*z;
	
	return 0;
}


void Convert_NE_to_LL(float pN, float pE, double *lat, double *lon, double lat_ref, double lon_ref)
{
	*lat = ahrs_data.LAT_REF + (double)pN * R2D_DOUBLE * R_EARTH_DIV;
	*lon = ahrs_data.LON_REF + (double)pE * R2D_DOUBLE * R_EARTH_DIV / cos(*lat*D2R_DOUBLE);
}

void Convert_LL_to_NE(double lat, double lon, float *pN, float *pE, double lat_ref, double lon_ref)
{
	*pN = (float)(R_EARTH * (lat-lat_ref) * D2R_DOUBLE);
	*pE = (float)(R_EARTH * (lon-lon_ref) * D2R_DOUBLE * cos(lat*D2R_DOUBLE));
}