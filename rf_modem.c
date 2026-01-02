#include "pch.h"

typedef enum
{
	AUTHORITY_GCS = 0x00000000,
	AUTHORITY_LTE = 0xFFFFFFFF
}AUTHORITY_TYPEDEF;
static COMMANDED_TARGET Target[MAXIMUM_WAYPOINT_NUMBER];
STACK rf_modem_task_stack[RF_COMM_TASK_STACK];

void RF_Modem_Task(void* arg)
{
	
	UINT8 buffer[COMM_BUFFERLENGTH] = {0,};
	UINT8 buffer_lte[COMM_BUFFERLENGTH] = {0,};
	UINT32 received_length = 0;
	UINT32 received_length_lte = 0;
	UAV_TRANSMIT_PROTOCOL transmit_protocol;
	AUTHORITY_TYPEDEF authority = AUTHORITY_GCS;

	UINT32 received_data_counter = 0;
	F32 airspeed_command = 11.0f;
	F32 altitude_command = 100.0f;
	ORB_ATTITUDE attitude;
	ORB_POSITION position;
	ORB_VELOCITY velocity;
	ORB_MODE mode;
	ORB_SYSTEM system;
	ORB_TARGET target;
	ORB_COMMAND command;
	ORB_CONTROL control;
	ORB_AIRDATA airdata;
	ORB_WIND wind;
	ORB_ATTITUDE_EST attitude_est;
	ORB_POSITION_EST position_est;
	ORB_MISSION mission;
	INT32* mission_latitude = &mission.latitude[0];
	INT32* mission_longitude = &mission.longitude[0];
	UINT32* mission_number_of_waypoints = (UINT32*)&mission.total_number_of_waypoints;
	UINT64 yymmddhhmmss = 20191007150859;
	UINT16 milleseconds = 0;
#ifdef PERIOD_100US
	Task_Start_Delay(50);
#else
	Task_Start_Delay(9);
#endif
	//	Task_Start_Delay(50);
	
	Orb_Advertise((PVOID)&attitude,TYPE_ATTITUDE);
	Orb_Advertise((PVOID)&position,TYPE_POSITION);
	Orb_Advertise((PVOID)&velocity,TYPE_VELOCITY);
	Orb_Advertise((PVOID)&mode,TYPE_MODE);
	Orb_Advertise((PVOID)&system,TYPE_SYSTEM);
	Orb_Advertise((PVOID)&target,TYPE_TARGET);
	Orb_Advertise((PVOID)&command,TYPE_COMMAND);
	Orb_Advertise((PVOID)&control,TYPE_CONTROL);
	Orb_Advertise((PVOID)&airdata,TYPE_AIRDATA);
	Orb_Advertise((PVOID)&wind,TYPE_WIND);
	Orb_Advertise((PVOID)&attitude_est,TYPE_ATTITUDE_EST);
	Orb_Advertise((PVOID)&position_est,TYPE_POSITION_EST);
	Orb_Advertise((PVOID)&mission,TYPE_MISSION);
	memset(&transmit_protocol,0,sizeof(transmit_protocol));
	
	while(1)
	{
		Orb_Subscribe((PVOID)&attitude);
		Orb_Subscribe((PVOID)&position);
		Orb_Subscribe((PVOID)&velocity);
		Orb_Subscribe((PVOID)&mode);
		Orb_Subscribe((PVOID)&system);
		Orb_Subscribe((PVOID)&target);
		Orb_Subscribe((PVOID)&command);
		Orb_Subscribe((PVOID)&control);
		Orb_Subscribe((PVOID)&airdata);
		Orb_Subscribe((PVOID)&wind);
		Orb_Subscribe((PVOID)&attitude_est);
		Orb_Subscribe((PVOID)&position_est);
		Get_Local_Time(&yymmddhhmmss,&milleseconds);
		
		transmit_protocol.header1 = 0x7e;
		transmit_protocol.header2 = 0x81;
		transmit_protocol.id = 0x53;
		transmit_protocol.latitude = (int)(position.latitude*1000000.0);
		transmit_protocol.longitude =(int)(position.longitude*1000000.0);
		transmit_protocol.altitude = (unsigned short)(-position_est.position_down_est* 10);
		transmit_protocol.altitude_command = (unsigned short)(command.altitude_command_update*10);
		transmit_protocol.roll = (short)(attitude_est.phi_est*R2D_FLOAT*100.0f);
		transmit_protocol.pitch = (short)(attitude_est.theta_est*R2D_FLOAT*100.0f);
		transmit_protocol.heading = (unsigned short)(attitude.psi_course*R2D_FLOAT*100.0f);
		transmit_protocol.wind_north = (short)(wind.wind_north*100.0f);
		transmit_protocol.wind_east = (short)(wind.wind_east*100.0f);
		transmit_protocol.utc_time = yymmddhhmmss;
		transmit_protocol.ms = milleseconds;

		if(airdata.indicated_airspeed>0.0f)
		{
			transmit_protocol.indicated_airspeed = (unsigned short)(airdata.indicated_airspeed*100.0f);
		}
		else
		{
			transmit_protocol.indicated_airspeed = 0;
		}
		transmit_protocol.indicated_airspeed_command = (unsigned short)(command.airspeed_command_update*100.0f);
		transmit_protocol.gps_speed = (unsigned short)(sqrt(velocity.velocity_north*velocity.velocity_north+
															velocity.velocity_east*velocity.velocity_east+
																velocity.velocity_down*velocity.velocity_down)*100.0f);
		transmit_protocol.voltage = (unsigned short)(system.voltage * 10.0f);
		system.current_1 = system.current_1;
		system.current_2 = system.current_2;
		
		if(system.current_1>25.5f)
		{
			system.current_1 = 25.5f;
		}
		if(system.current_2 >25.5f)
		{
			system.current_2 = 25.5f;
		}
		if(system.current_1<0.0f)
		{
			system.current_1 = 0.0f;
		}
		if(system.current_2 <0.0f)
		{
			system.current_2 = 0.0f;
		}
		
		transmit_protocol.current_1 = (unsigned char)(system.current_1 * 10.0f);
		transmit_protocol.current_2 = (unsigned char)(system.current_2 * 10.0f);
		transmit_protocol.waypoint_number = (UINT8)mode.current_waypoint_number;
		transmit_protocol.receiving_command_status = mode.rf_received_data_type;
		//transmit_protocol.micro_sd_status = mode.micro_sd_status;
		transmit_protocol.ahrs_status = attitude.ahrs_status;
		
//		switch(mode.state)
//		{
//		case ZERO_STATE:
//			if(mode.auto_manual==AUTO)
//			{
//				transmit_protocol.automode = 52;
//			}
//			else
//			{
//				transmit_protocol.automode = 0;
//			}
//			break;
//		case GROUND_ACCEL:
//			transmit_protocol.automode = 10;
//			break;
//		case TAKEOFF_ASCEND:
//			transmit_protocol.automode = 11;
//			break;
//		case WAYPOINT_CIRCUM:
//			transmit_protocol.automode = 20;
//			break;
//		case AUTO_CRAB:
//			transmit_protocol.automode = 53;
//			break;
//		case INITIAL_APPROACH:
//			transmit_protocol.automode = 50;
//			break;
//		case FINAL_APPROACH:
//			transmit_protocol.automode = 51;
//			break;
//		case MISSION:
//			transmit_protocol.automode = 54;
//			break;
//		case HOLD:
//			transmit_protocol.automode = 55;
//			break;
//		}
		
		transmit_protocol.power_command = (unsigned char)(control.throttle*100.0f);
		if(position.gps_valid ==GPS_ALL_VALID)
		{
			transmit_protocol.gps_fix = 1;
		}
		else
		{
			transmit_protocol.gps_fix = 0;
		}
		
		RF_Generate_Checksum((PVOID)&transmit_protocol,sizeof(UAV_TRANSMIT_PROTOCOL),&transmit_protocol.checksum_1,&transmit_protocol.checksum_2);
		USART_Transmit(USART1,(PUINT8)&transmit_protocol,sizeof(UAV_TRANSMIT_PROTOCOL));
		USART_Transmit(USART3,(PUINT8)&transmit_protocol,sizeof(UAV_TRANSMIT_PROTOCOL));

		received_length = 0;
		received_length = USART_Receive(USART1,buffer);
		if(TRUE == Parsing_Command_Protocol(buffer,received_length,
											&mode.rf_received_data_type,&airspeed_command,&altitude_command,&target.number_of_waypoints,
											position.latitude_reference,position.longitude_reference,
											mission_latitude,mission_longitude,mission_number_of_waypoints,
											&yymmddhhmmss,&milleseconds))
		{
			switch(mode.rf_received_data_type)
			{
			case 1://waypoint
				memcpy(&target.target[0],&Target[0],sizeof(COMMANDED_TARGET)*target.number_of_waypoints);
				mode.waypoint_update = 1;
				Orb_Publish((PVOID)&target);
				break;
//			case 4: // circum/waypoint
//				mode.state = WAYPOINT_CIRCUM;
//				mode.thermal_mode = ZERO_STATE;
//				mode.power_save_mode = ZERO_STATE;
//				break;
//			case 5: //landing
//				mode.state = INITIAL_APPROACH;
//				break;
			case 6: //altitude
				command.altitude_command_update = altitude_command;
				mode.altitude_command_update = 1;
				break;
			case 8: //airspeed
				command.airspeed_command_update = airspeed_command;
				mode.airspeed_command_update = 1;
				break;
//			case 9: //calibration
//				mode.calibration_command = 1;
//				break;
//			case 11: //Crabbing
//				mode.state = AUTO_CRAB;
//				mode.thermal_mode = ZERO_STATE;
//				mode.power_save_mode = ZERO_STATE;
//				break;
//			case 12: //Thermal Mode
//				mode.thermal_mode = THERMAL_MODE;
//				break;
//			case 13: //Power Save Mode
//				mode.power_save_mode = POWER_SAVE_MODE;
//				break;
//			case 14: //Hold Mode
//				mode.state = HOLD;
//				break;
//			case 15: 
//				mode.state = MISSION;
//				mode.mission_end_point_setting = 0;//repeat
//				break;
//			case 16:
//				mode.state = MISSION;
//				mode.mission_end_point_setting = 1;//loitering
//				break;
			case 17: //Mission Data
				mode.is_mission_updated = 1;
				Orb_Publish((PVOID)&mission);
				break;
			case 0xfc:
				authority = AUTHORITY_GCS;
				break;
			case 0xfd:
				authority = AUTHORITY_LTE;
				break;
			case 0xff: //Sync FCC Local Time to GCS Local Time
				break;
			}
			Orb_Publish((PVOID)&command);
			Orb_Publish((PVOID)&mode);
		}
		if(mode.rf_received_data_type!=0 && received_data_counter<10)
		{
			received_data_counter++;
			if(received_data_counter==10)
			{
				mode.rf_received_data_type = 0;
				received_data_counter = 0;
			}
		}
		
		received_length_lte = 0;
		received_length_lte = USART_Receive(USART3,buffer_lte);
		
		if(authority != AUTHORITY_GCS)
		{
			if(TRUE == Parsing_Command_Protocol_LTE(buffer_lte,received_length_lte,
												&mode.rf_received_data_type,&airspeed_command,&altitude_command,&target.number_of_waypoints,
												position.latitude_reference,position.longitude_reference,
												mission_latitude,mission_longitude,mission_number_of_waypoints,
												&yymmddhhmmss,&milleseconds))
			{
				switch(mode.rf_received_data_type)
				{
				case 6: //altitude
					if((INT32)(command.altitude_command_update*10.0f)!=(INT32)(altitude_command*10.0f))
					{
						command.altitude_command_update = altitude_command;
						mode.altitude_command_update = 1;
					}
					else
					{
						mode.rf_received_data_type = 0;
					}
					break;
				case 8: //airspeed
					if((INT32)(command.airspeed_command_update*10.0f)!=(INT32)(airspeed_command*10.0f))
					{
						command.airspeed_command_update = airspeed_command;
						mode.airspeed_command_update = 1;
					}
					else
					{
						mode.rf_received_data_type = 0;
					}
					break;
				}
				
				Orb_Publish((PVOID)&command);
				Orb_Publish((PVOID)&mode);
			}
			
		}
		if(mode.rf_received_data_type!=0 && received_data_counter<10)
		{
			received_data_counter++;
			if(received_data_counter==10)
			{
				mode.rf_received_data_type = 0;
				received_data_counter = 0;
			}
		}
		
		Orb_Publish((PVOID)&mode);
		
		Wait_Task();
	}
}


BOOL Parsing_Command_Protocol(UINT8* buffer, INT32 length, 
							  UINT32* mode, F32 *vair_command, F32 *altitude_command, UINT32 *total_number_of_waypoint,
							  double latitude_reference, double longitude_reference, INT32* latitude_mission, INT32* longitude_mission, UINT32* number_of_waypoint_mission,
							  UINT64* yymmddhhmmss,UINT16*milleseconds)
{
	INT32 i=0,j=0;
	static UINT16 header_check = 0x0000;
	static UINT8 parsing_buffer_index = 0;
	static UINT8 parsing_buffer[512] = {0,};
	static UINT8 parsing_flag = 0;
	static UINT8 packet_length = 0;
	static UINT8 waypoint_packet = 0;
	static UINT8 mission_packet = 0;
	static UINT8 descriptor = 0x00;
	UINT16 vair_command_fixed_point = 0;
	UINT16 altitude_command_fixed_point = 0;
	//F64 floating_64bit = 0.0;
	//F32 floating_32bit = 0.0f;
	INT32 integer_32bit = 0;
	UINT16 unsigned_integer_16bit = 0;
	UINT32 unsigned_integer_32bit = 0;
	INT32 total_waypoint = 0;
	BOOL parse_complete = false;
	for(i=0;i<length;i++)
	{
		header_check |= buffer[i];
		
		if(parsing_flag == 1)
		{
			parsing_buffer[parsing_buffer_index] = buffer[i];
			
			if(parsing_buffer_index==2)
			{
				switch(parsing_buffer[parsing_buffer_index])
				{
				case 2: case 4: case 5: case 9: case 10: case 11: case 14: case 15: case 16:  case 0xfc: case 0xfd:
					packet_length = 6;
					break;
				case 6: case 7: case 8:
					packet_length = 7;
					break;
				case 1:
					waypoint_packet = 1;
					packet_length = 0;
					break;
				case 0x11:
					mission_packet = 1;
					packet_length = 0;
					break;
				case 0xFF:
					packet_length = 15;
					break;
				}
				descriptor = buffer[i];
			}
			if(waypoint_packet==1 && parsing_buffer_index==3)
			{
				packet_length = parsing_buffer[parsing_buffer_index];
			}
			if(mission_packet==1 && parsing_buffer_index==3)
			{
				packet_length = parsing_buffer[parsing_buffer_index];
			}
			
			if(parsing_buffer_index+1==packet_length)
			{
				if(Parsing_Command_Checksum(&parsing_buffer[0],packet_length)==true)
				{
					parse_complete = true;
					*mode = descriptor;
					switch(descriptor)
					{
					case 2: case 4: case 5: case 9: case 10: case 11: case 14: case 15: case 16: case 0xfc: case 0xfe:
						
						break;
					case 8:
						memcpy(&vair_command_fixed_point,&parsing_buffer[3],2);
						if(vair_command!=NULL)
							*vair_command = 0.1f*((float)vair_command_fixed_point);
						
						break;
					case 6: case 7:
						memcpy(&altitude_command_fixed_point,&parsing_buffer[3],2);
						if(altitude_command!=NULL)
							*altitude_command = 0.1f*((float)altitude_command_fixed_point);
						break;
					case 1:
						total_waypoint = (UINT32)((float)(packet_length-6)/17.0);
						if(total_waypoint>MAXIMUM_WAYPOINT_NUMBER)
						{
							total_waypoint = MAXIMUM_WAYPOINT_NUMBER;
						}
						*total_number_of_waypoint = total_waypoint;
						for(j=0;j<total_waypoint;j++)
						{
							memcpy(&integer_32bit,&parsing_buffer[4+j*17],sizeof(INT32));
							Target[j].latitude = 0.000001*((F64)(integer_32bit));
							memcpy(&integer_32bit,&parsing_buffer[4+j*17+4],sizeof(INT32));
							Target[j].longitude = 0.000001*((F64)(integer_32bit));
							memcpy(&unsigned_integer_16bit,&parsing_buffer[4+j*17+8],sizeof(UINT16));
							Target[j].altitude = 0.1*((F32)(unsigned_integer_16bit));
							if(parsing_buffer[4+j*17+10]==0)
							{
								Target[j].loitering_seconds = 0.0;
								Target[j].loitering_radius = 0.0;
							}
							else
							{
								memcpy(&unsigned_integer_32bit,&parsing_buffer[4+j*17+11],sizeof(UINT32));
								Target[j].loitering_seconds = (F32)(unsigned_integer_32bit);
								memcpy(&unsigned_integer_16bit,&parsing_buffer[4+j*17+15],sizeof(UINT16));
								Target[j].loitering_radius= (F32)(unsigned_integer_16bit);
								
							}
							Convert_LL_to_NE(Target[j].latitude, Target[j].longitude, &(Target[j].position_north), &(Target[j].position_east),latitude_reference,longitude_reference);
							//Target[j].
						}
						break;
					case 0x11:
						memset(latitude_mission,0,sizeof(INT32)*MAXIMUM_MISSION_WAYPOINT_NUMBER);
						memset(longitude_mission,0,sizeof(INT32)*MAXIMUM_MISSION_WAYPOINT_NUMBER);
						*number_of_waypoint_mission = (UINT32)((packet_length-6)/8);
						for(j=0;j<*number_of_waypoint_mission;j++)
						{
							memcpy(&integer_32bit,&parsing_buffer[4+j*8],sizeof(INT32));
							latitude_mission[j] = integer_32bit;
							memcpy(&integer_32bit,&parsing_buffer[4+j*8+4],sizeof(INT32));
							longitude_mission[j] = integer_32bit;
						}
						break;
					case 0xff:
						memcpy(yymmddhhmmss,&parsing_buffer[3],sizeof(UINT64));
						memcpy(milleseconds,&parsing_buffer[3+sizeof(UINT64)],sizeof(UINT16));
						break;
					}
				}
				parsing_buffer_index = 0;
				parsing_flag = 0;
				packet_length = 0;
				waypoint_packet = 0;
				mission_packet = 0;
				descriptor = 0x00;
				memset(parsing_buffer,0,512);
			}
			else
			{
				parsing_buffer_index++;
			}
		}                    
		
		/*if shift & or operation result equals header, enable parsing flag*/
		if (header_check == 0x7e81)
		{
			parsing_buffer[0] = 0x7e;
			parsing_buffer[1] = 0x81;
			parsing_flag = 1;
			parsing_buffer_index = 2;
		}
		header_check = header_check << 8;
	}
	return parse_complete;
}



BOOL Parsing_Command_Protocol_LTE(UINT8* buffer, INT32 length, 
							  UINT32* mode, F32 *vair_command, F32 *altitude_command, UINT32 *total_number_of_waypoint,
							  double latitude_reference, double longitude_reference, INT32* latitude_mission, INT32* longitude_mission, UINT32* number_of_waypoint_mission,
							  UINT64* yymmddhhmmss,UINT16*milleseconds)
{
	INT32 i=0,j=0;
	static UINT16 header_check = 0x0000;
	static UINT8 parsing_buffer_index = 0;
	static UINT8 parsing_buffer[512] = {0,};
	static UINT8 parsing_flag = 0;
	static UINT8 packet_length = 0;
	static UINT8 waypoint_packet = 0;
	static UINT8 mission_packet = 0;
	static UINT8 descriptor = 0x00;
	UINT16 vair_command_fixed_point = 0;
	UINT16 altitude_command_fixed_point = 0;
	//F64 floating_64bit = 0.0;
	//F32 floating_32bit = 0.0f;
	INT32 integer_32bit = 0;
	UINT16 unsigned_integer_16bit = 0;
	UINT32 unsigned_integer_32bit = 0;
	INT32 total_waypoint = 0;
	BOOL parse_complete = false;
	for(i=0;i<length;i++)
	{
		header_check |= buffer[i];
		
		if(parsing_flag == 1)
		{
			parsing_buffer[parsing_buffer_index] = buffer[i];
			
			if(parsing_buffer_index==2)
			{
				switch(parsing_buffer[parsing_buffer_index])
				{
				case 2: case 4: case 5: case 9: case 10: case 11: case 14: case 15: case 16:  case 0xfc: case 0xfd:
					packet_length = 6;
					break;
				case 6: case 7: case 8:
					packet_length = 7;
					break;
				case 1:
					waypoint_packet = 1;
					packet_length = 0;
					break;
				case 0x11:
					mission_packet = 1;
					packet_length = 0;
					break;
				case 0xFF:
					packet_length = 15;
					break;
				}
				descriptor = buffer[i];
			}
			if(waypoint_packet==1 && parsing_buffer_index==3)
			{
				packet_length = parsing_buffer[parsing_buffer_index];
			}
			if(mission_packet==1 && parsing_buffer_index==3)
			{
				packet_length = parsing_buffer[parsing_buffer_index];
			}
			
			if(parsing_buffer_index+1==packet_length)
			{
				if(Parsing_Command_Checksum(&parsing_buffer[0],packet_length)==true)
				{
					parse_complete = true;
					*mode = descriptor;
					switch(descriptor)
					{
					case 2: case 4: case 5: case 9: case 10: case 11: case 14: case 15: case 16: case 0xfc: case 0xfe:
						
						break;
					case 8:
						memcpy(&vair_command_fixed_point,&parsing_buffer[3],2);
						if(vair_command!=NULL)
							*vair_command = 0.1f*((float)vair_command_fixed_point);
						
						break;
					case 6: case 7:
						memcpy(&altitude_command_fixed_point,&parsing_buffer[3],2);
						if(altitude_command!=NULL)
							*altitude_command = 0.1f*((float)altitude_command_fixed_point);
						break;
					case 1:
						total_waypoint = (UINT32)((float)(packet_length-6)/17.0);
						if(total_waypoint>MAXIMUM_WAYPOINT_NUMBER)
						{
							total_waypoint = MAXIMUM_WAYPOINT_NUMBER;
						}
						*total_number_of_waypoint = total_waypoint;
						for(j=0;j<total_waypoint;j++)
						{
							memcpy(&integer_32bit,&parsing_buffer[4+j*17],sizeof(INT32));
							Target[j].latitude = 0.000001*((F64)(integer_32bit));
							memcpy(&integer_32bit,&parsing_buffer[4+j*17+4],sizeof(INT32));
							Target[j].longitude = 0.000001*((F64)(integer_32bit));
							memcpy(&unsigned_integer_16bit,&parsing_buffer[4+j*17+8],sizeof(UINT16));
							Target[j].altitude = 0.1*((F32)(unsigned_integer_16bit));
							if(parsing_buffer[4+j*17+10]==0)
							{
								Target[j].loitering_seconds = 0.0;
								Target[j].loitering_radius = 0.0;
							}
							else
							{
								memcpy(&unsigned_integer_32bit,&parsing_buffer[4+j*17+11],sizeof(UINT32));
								Target[j].loitering_seconds = (F32)(unsigned_integer_32bit);
								memcpy(&unsigned_integer_16bit,&parsing_buffer[4+j*17+15],sizeof(UINT16));
								Target[j].loitering_radius= (F32)(unsigned_integer_16bit);
								
							}
							Convert_LL_to_NE(Target[j].latitude, Target[j].longitude, &(Target[j].position_north), &(Target[j].position_east),latitude_reference,longitude_reference);
							//Target[j].
						}
						break;
					case 0x11:
						memset(latitude_mission,0,sizeof(INT32)*MAXIMUM_MISSION_WAYPOINT_NUMBER);
						memset(longitude_mission,0,sizeof(INT32)*MAXIMUM_MISSION_WAYPOINT_NUMBER);
						*number_of_waypoint_mission = (UINT32)((packet_length-6)/8);
						for(j=0;j<*number_of_waypoint_mission;j++)
						{
							memcpy(&integer_32bit,&parsing_buffer[4+j*8],sizeof(INT32));
							latitude_mission[j] = integer_32bit;
							memcpy(&integer_32bit,&parsing_buffer[4+j*8+4],sizeof(INT32));
							longitude_mission[j] = integer_32bit;
						}
						break;
					case 0xff:
						memcpy(yymmddhhmmss,&parsing_buffer[3],sizeof(UINT64));
						memcpy(milleseconds,&parsing_buffer[3+sizeof(UINT64)],sizeof(UINT16));
						break;
					}
				}
				parsing_buffer_index = 0;
				parsing_flag = 0;
				packet_length = 0;
				waypoint_packet = 0;
				mission_packet = 0;
				descriptor = 0x00;
				memset(parsing_buffer,0,512);
			}
			else
			{
				parsing_buffer_index++;
			}
		}                    
		
		/*if shift & or operation result equals header, enable parsing flag*/
		if (header_check == 0x7e81)
		{
			parsing_buffer[0] = 0x7e;
			parsing_buffer[1] = 0x81;
			parsing_flag = 1;
			parsing_buffer_index = 2;
		}
		header_check = header_check << 8;
	}
	return parse_complete;
}


BOOL Parsing_Command_Checksum(UINT8* buffer, INT32 length)
{
	UINT8 checksum_1 = 0;
	UINT8 checksum_2 = 0;
	INT32 i = 0;
	for(i=0;i<length-2;i++)
	{
		checksum_1 = (checksum_1+buffer[i]);
		checksum_2 = (checksum_2+checksum_1);
	}
	if((checksum_1==buffer[length-2])
	   && (checksum_2 == buffer[length-1]))
	{
		return true;
	}
	else
	{
		return false;
	}
}

void RF_Generate_Checksum(void* packet, UINT32 length, PUINT8 pmsb,PUINT8 plsb)
{
	UINT32 i=0;
	PUINT8 packet_pointer = (PUINT8)packet;

	*pmsb = 0;
	*plsb = 0;
	for(i=0;i<length-2;i++)
	{
		*pmsb = (*pmsb+packet_pointer[i]);
		*plsb = (*plsb+*pmsb);
	}
}

void Get_Local_Time(UINT64* yymmddhhmmss, UINT16 *milleseconds)
{
	static double rf_task_local_time = 0.0;
	static UINT32 first_time_run = 0;
	double delta_second_ms = 0;
	static double delta_second = 0;
//	UINT64 local_yymmddhhmmss = 0;
	UINT16 local_milleseconds = 0;
	UINT64 local_second = 0;
//	UINT64 local_minute = 0;
//	UINT64 local_hour = 0;
//	UINT64 local_day = 0;
//	UINT32 local_month = 0;
//	UINT32 local_year = 0;
	
	UINT64 glocal_year = 0;
	UINT64 glocal_month = 0;
	UINT64 glocal_day = 0;
	UINT64 glocal_hour = 0;
	UINT64 glocal_minute = 0;
	UINT64 glocal_second = 0;
	
	
	if(first_time_run!=0)
	{
		delta_second_ms =  (Get_System_Time()-rf_task_local_time);
		rf_task_local_time = Get_System_Time();
	}
	else
	{
		rf_task_local_time = Get_System_Time();
		delta_second_ms = rf_task_local_time ;
		first_time_run = 1;
	}
	delta_second = delta_second+delta_second_ms;
	local_milleseconds = (UINT16)((UINT64)(rf_task_local_time*1000.0)-(UINT64)(rf_task_local_time)*1000);
	
//	local_hour = (UINT64)(system_time/3600.0);
	local_second = (UINT64)(rf_task_local_time)%3600;
//	local_minute = (UINT64)((F32)local_second/60.0);
	local_second = local_second % 60;
//	
	glocal_year =   (UINT64)((*yymmddhhmmss)/10000000000);
	glocal_month =  (UINT64)((*yymmddhhmmss)/100000000)-glocal_year*100;
	glocal_day =    (UINT64)((*yymmddhhmmss)/1000000)-glocal_month*100-glocal_year*10000;
	glocal_hour =   (UINT64)((*yymmddhhmmss)/10000)-glocal_day*100-glocal_month*10000-glocal_year*1000000;
	glocal_minute = (UINT64)((*yymmddhhmmss)/100)-glocal_hour*100-glocal_day*10000-glocal_month*1000000-glocal_year*100000000;
	glocal_second = (UINT64)((*yymmddhhmmss))-glocal_minute*100-glocal_hour*10000-glocal_day*1000000-glocal_month*100000000-glocal_year*10000000000;
	
	
	if(delta_second>=1.0)
	{
		glocal_second = glocal_second+1;
		delta_second = fmod(delta_second,1.0);
	}
	
	if(glocal_second>=60)
	{
		glocal_second = 0;
		glocal_minute = glocal_minute+1;
	}
	if(glocal_minute>=60)
	{
		glocal_minute = 0;
		glocal_hour = glocal_hour+1;
	}
	if(glocal_hour>=24)
	{
		glocal_hour = 0;
		glocal_day = glocal_day+1;
	}
	switch(glocal_month)
	{
	case 1:case 3: case 5: case 7: case 8: case 10: case 12:
		if(glocal_day>=32)
		{
			glocal_day = 1;
			glocal_month = glocal_month+1;
		}
		break;
	case 4: case 6: case 9: case 11:
		if(glocal_day>=31)
		{
			glocal_day = 1;
			glocal_month = glocal_month+1;
		}
		break;
	case 2:
		if((glocal_year%4 == 0)&&(glocal_year%100!=0))
		{
			if(glocal_day>=30)
			{
				glocal_day = 1;
				glocal_month = glocal_month+1;
			}
		}
		if((glocal_year%4 == 0)&&(glocal_year%100==0))
		{
			if(glocal_day>=30)
			{
				glocal_day = 1;
				glocal_month = glocal_month+1;
			}
		}
		if((glocal_year%4!=0))
		{
			if(glocal_day>=29)
			{
				glocal_day = 1;
				glocal_month = glocal_month+1;
			}
		}
		break;
	}
	if(glocal_month>=13)
	{
		glocal_month = 1;
		glocal_year = glocal_year+1;
	}
	*yymmddhhmmss = (UINT64)glocal_year*10000000000+
		(UINT64)glocal_month*100000000+
			(UINT64)glocal_day*1000000+
				(UINT64)glocal_hour*10000+
					(UINT64)glocal_minute*100+
						(UINT64)glocal_second;
	*milleseconds = local_milleseconds;
	
}