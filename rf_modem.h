#ifndef _RF_MODEM_H
#define _RF_MODEM_H

#pragma pack(1)
typedef struct
{
  unsigned char header1;
  unsigned char header2;
  UINT8 id;
  int latitude;
  int longitude;
  unsigned short altitude;
  unsigned short altitude_command;
  short roll;
  short pitch;
  unsigned short heading;
  unsigned short indicated_airspeed;
  unsigned short indicated_airspeed_command;
  unsigned short gps_speed;
  short wind_north;
  short wind_east;
  unsigned short voltage;
  unsigned char current_1;
  unsigned char current_2;
  unsigned char waypoint_number;
  unsigned char receiving_command_status;
  unsigned char automode;
  unsigned char power_command;
  unsigned char gps_fix;
  unsigned char micro_sd_status;
  unsigned char ahrs_status;
  UINT64 utc_time;
  unsigned short ms;
  unsigned char checksum_1;
  unsigned char checksum_2;
}UAV_TRANSMIT_PROTOCOL;
#pragma pack()


extern STACK rf_modem_task_stack[RF_COMM_TASK_STACK];
void RF_Modem_Task(void* arg);

BOOL Parsing_Command_Protocol(UINT8* buffer, INT32 length, 
							  UINT32* mode, F32 *vair_command, F32 *altitude_command, UINT32 *total_number_of_waypoint,
							  double latitude_reference, double longitude_reference, INT32* latitude_mission, INT32* longitude_mission, UINT32* number_of_waypoint_mission,
							  UINT64* yymmddhhmmss,UINT16*milleseconds);
BOOL Parsing_Command_Protocol_LTE(UINT8* buffer, INT32 length, 
							  UINT32* mode, F32 *vair_command, F32 *altitude_command, UINT32 *total_number_of_waypoint,
							  double latitude_reference, double longitude_reference, INT32* latitude_mission, INT32* longitude_mission, UINT32* number_of_waypoint_mission,
							  UINT64* yymmddhhmmss,UINT16*milleseconds);
BOOL Parsing_Command_Checksum(UINT8* buffer, INT32 length);
void RF_Generate_Checksum(void* packet, UINT32 length, PUINT8 pmsb,PUINT8 plsb);
void Get_Local_Time(UINT64* yymmddhhmmss, UINT16 *milleseconds);
#endif //_RF_MODEM_H