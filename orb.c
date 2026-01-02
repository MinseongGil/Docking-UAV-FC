#include "pch.h"


static INT32 is_initialized = 0;
static ORB_ATTITUDE orb_attitude;
static ORB_POSITION orb_position;
static ORB_VELOCITY orb_velocity;
static ORB_CONTROL orb_control;
static ORB_PWM orb_pwm;
static ORB_TIME orb_time;
static ORB_MODE orb_mode;
static ORB_ADC orb_adc;
static ORB_SYSTEM orb_system;
static ORB_PWM_AUTO orb_pwm_auto;
static ORB_COMMAND orb_command;
static ORB_TARGET orb_target;
static ORB_AIRDATA orb_airdata;
static ORB_STATUS orb_status;
static ORB_ACCEL orb_accel;
static ORB_GYRO orb_gyro;
static ORB_ACCEL_NED orb_accel_ned;
static ORB_POSITION_EST orb_position_est;
static ORB_VELOCITY_EST orb_velocity_est;
static ORB_ATTITUDE_EST orb_attitude_est;
static ORB_WIND orb_wind;
static ORB_BIAS orb_bias;
static ORB_MISSION orb_mission;
static ORB_LANDING orb_landing;
static ORB_CALIBRATION orb_calibration;
static ORB_MICRO_SD orb_micro_sd;

void Orb_Initialize()
{
	if(is_initialized==0)
	{
		memset(&orb_attitude,0,sizeof(ORB_ATTITUDE));
		memset(&orb_position,0,sizeof(ORB_POSITION));
		memset(&orb_velocity,0,sizeof(ORB_VELOCITY));
		memset(&orb_control,0,sizeof(ORB_CONTROL));
		memset(&orb_pwm,0,sizeof(ORB_PWM));
		memset(&orb_time,0,sizeof(ORB_TIME));
		memset(&orb_mode,0,sizeof(ORB_MODE));
		memset(&orb_adc,0,sizeof(ORB_ADC));
		memset(&orb_system,0,sizeof(ORB_SYSTEM));
		memset(&orb_pwm_auto,0,sizeof(ORB_PWM_AUTO));
		memset(&orb_command,0,sizeof(ORB_COMMAND));
		memset(&orb_target,0,sizeof(ORB_TARGET));
		memset(&orb_airdata,0,sizeof(ORB_AIRDATA));
		memset(&orb_accel,0,sizeof(ORB_ACCEL));
		memset(&orb_gyro,0,sizeof(ORB_GYRO));
		memset(&orb_accel_ned,0,sizeof(ORB_ACCEL_NED));
		memset(&orb_position_est,0,sizeof(ORB_POSITION_EST));
		memset(&orb_attitude_est,0,sizeof(ORB_ATTITUDE_EST));
		memset(&orb_velocity_est,0,sizeof(ORB_VELOCITY_EST));
		memset(&orb_wind,0,sizeof(ORB_WIND));
		memset(&orb_bias,0,sizeof(ORB_BIAS));
		memset(&orb_mission,0,sizeof(ORB_MISSION));
		memset(&orb_landing,0,sizeof(ORB_LANDING));
		memset(&orb_calibration,0,sizeof(ORB_CALIBRATION));
		memset(&orb_micro_sd,0,sizeof(ORB_MICRO_SD));
		
		
		orb_attitude.type = TYPE_ATTITUDE;
		orb_position.type = TYPE_POSITION;
		orb_velocity.type = TYPE_VELOCITY;
		orb_control.type = TYPE_CONTROL;
		orb_pwm.type = TYPE_PWM;
		orb_time.type = TYPE_TIME;
		orb_mode.type = TYPE_MODE;
		orb_adc.type = TYPE_ADC;
		orb_system.type = TYPE_SYSTEM;
		orb_pwm_auto.type = TYPE_PWM_AUTO;
		orb_command.type = TYPE_COMMAND;
		orb_target.type = TYPE_TARGET;
		orb_airdata.type = TYPE_AIRDATA;
		orb_accel.type = TYPE_ACCEL;
		orb_gyro.type = TYPE_GYRO;
		orb_accel_ned.type = TYPE_ACCEL_NED;
		orb_position_est.type = TYPE_POSITION_EST;
		orb_velocity_est.type = TYPE_VELOCITY_EST;
		orb_attitude_est.type = TYPE_ATTITUDE_EST;
		orb_wind.type = TYPE_WIND;
		orb_bias.type = TYPE_BIAS;
		orb_mission.type = TYPE_MISSION;
		orb_landing.type = TYPE_LANDING;
		orb_calibration.type = TYPE_CALIBRATION;
		orb_micro_sd.type = TYPE_MICRO_SD;
		
		is_initialized = 1;
		orb_status = ORB_RESERVED;
	}
}

BOOL Orb_Advertise(PVOID structure,ORB_DATA_TYPE type)
{
	PUINT32 descriptor = (PUINT32)structure;
	BOOL is_registered = TRUE;
	
	switch(type)
	{
		case TYPE_ATTITUDE:
		memset(structure,0,sizeof(ORB_ATTITUDE));
		*descriptor = (UINT32)TYPE_ATTITUDE;
		break;
		case TYPE_POSITION:
		memset(structure,0,sizeof(ORB_POSITION));
		*descriptor = (UINT32)TYPE_POSITION;
		break;
		case TYPE_VELOCITY:
		memset(structure,0,sizeof(ORB_VELOCITY));
		*descriptor = (UINT32)TYPE_VELOCITY;
		break;
		case TYPE_CONTROL:
		memset(structure,0,sizeof(ORB_CONTROL));
		*descriptor = (UINT32)TYPE_CONTROL;
		break;
		case TYPE_TIME:
		memset(structure,0,sizeof(ORB_TIME));
		*descriptor = (UINT32)TYPE_TIME;
		break;
		case TYPE_PWM:
		memset(structure,0,sizeof(ORB_PWM));
		*descriptor = (UINT32)TYPE_PWM;
		break;
		case TYPE_MODE:
		memset(structure,0,sizeof(ORB_MODE));
		*descriptor = (UINT32)TYPE_MODE;
		break;
		case TYPE_ADC:
		memset(structure,0,sizeof(ORB_ADC));
		*descriptor = (UINT32)TYPE_ADC;
		break;
		case TYPE_SYSTEM:
		memset(structure,0,sizeof(ORB_SYSTEM));
		*descriptor = (UINT32)TYPE_SYSTEM;
		break;
		case TYPE_PWM_AUTO:
		memset(structure,0,sizeof(ORB_PWM_AUTO));
		*descriptor = (UINT32)TYPE_PWM_AUTO;
		break;
		case TYPE_COMMAND:
		memset(structure,0,sizeof(ORB_COMMAND));
		*descriptor = (UINT32)TYPE_COMMAND;
		break;
		case TYPE_TARGET:
		memset(structure,0,sizeof(ORB_TARGET));
		*descriptor = (UINT32)TYPE_TARGET;
		break;
		case TYPE_AIRDATA:
		memset(structure,0,sizeof(ORB_AIRDATA));
		*descriptor = (UINT32)TYPE_AIRDATA;
		break;
		case TYPE_ACCEL:
		memset(structure,0,sizeof(ORB_ACCEL));
		*descriptor = (UINT32)TYPE_ACCEL;
		break;
		case TYPE_GYRO:
		memset(structure,0,sizeof(ORB_GYRO));
		*descriptor = (UINT32)TYPE_GYRO;
		break;
		case TYPE_ACCEL_NED:
		memset(structure,0,sizeof(ORB_ACCEL_NED));
		*descriptor = (UINT32)TYPE_ACCEL_NED;
		break;
		case TYPE_POSITION_EST:
		memset(structure,0,sizeof(ORB_POSITION_EST));
		*descriptor = (UINT32)TYPE_POSITION_EST;
		break;
		case TYPE_ATTITUDE_EST:
		memset(structure,0,sizeof(ORB_ATTITUDE_EST));
		*descriptor = (UINT32)TYPE_ATTITUDE_EST;
		break;
		case TYPE_VELOCITY_EST:
		memset(structure,0,sizeof(ORB_VELOCITY_EST));
		*descriptor = (UINT32)TYPE_VELOCITY_EST;
		break;
		case TYPE_WIND:
		memset(structure,0,sizeof(ORB_WIND));
		*descriptor = (UINT32)TYPE_WIND;
		break;
		case TYPE_BIAS:
		memset(structure,0,sizeof(ORB_BIAS));
		*descriptor = (UINT32)TYPE_BIAS;
		break;
		case TYPE_MISSION:
		memset(structure,0,sizeof(ORB_MISSION));
		*descriptor = (UINT32)TYPE_MISSION;
		break;
		case TYPE_LANDING:
		memset(structure,0,sizeof(ORB_LANDING));
		*descriptor = (UINT32)TYPE_LANDING;
		case TYPE_CALIBRATION:
		memset(structure,0,sizeof(ORB_CALIBRATION));
		*descriptor = (UINT32)TYPE_CALIBRATION;
		break;
		case TYPE_MICRO_SD:
		memset(structure,0,sizeof(ORB_MICRO_SD));
		*descriptor = (UINT32)TYPE_MICRO_SD;
		break;
		
		default:
		is_registered = FALSE;
		break;
	}
	return is_registered;
}

BOOL Orb_Subscribe(PVOID structure)
{
	PUINT32 descriptor = (PUINT32)structure;
	BOOL assignment = TRUE;
	ENTER_CRITICALSECTION();
	if(orb_status==ORB_RESERVED)
	{
		orb_status = ORB_IN_USE;
		switch(*descriptor)
		{
			case TYPE_ATTITUDE:
			memcpy(structure,(PVOID)&orb_attitude,sizeof(ORB_ATTITUDE));
			break;
			case TYPE_POSITION:
			memcpy(structure,(PVOID)&orb_position,sizeof(ORB_POSITION));
			break;
			case TYPE_VELOCITY:
			memcpy(structure,(PVOID)&orb_velocity,sizeof(ORB_VELOCITY));
			break;
			case TYPE_CONTROL:
			memcpy(structure,(PVOID)&orb_control,sizeof(ORB_CONTROL));
			break;
			case TYPE_TIME:
			memcpy(structure,(PVOID)&orb_time,sizeof(ORB_TIME));
			break;
			case TYPE_PWM:
			memcpy(structure,(PVOID)&orb_pwm,sizeof(ORB_PWM));
			break;
			case TYPE_MODE:
			memcpy(structure,(PVOID)&orb_mode,sizeof(ORB_MODE));
			break;
			case TYPE_ADC:
			memcpy(structure,(PVOID)&orb_adc,sizeof(ORB_ADC));
			break;
			case TYPE_SYSTEM:
			memcpy(structure,(PVOID)&orb_system,sizeof(ORB_SYSTEM));
			break;
			case TYPE_PWM_AUTO:
			memcpy(structure,(PVOID)&orb_pwm_auto,sizeof(ORB_PWM_AUTO));
			break;
			case TYPE_COMMAND:
			memcpy(structure,(PVOID)&orb_command,sizeof(ORB_COMMAND));
			break;
			case TYPE_TARGET:
			memcpy(structure,(PVOID)&orb_target,sizeof(ORB_TARGET));
			break;
			case TYPE_AIRDATA:
			memcpy(structure,(PVOID)&orb_airdata,sizeof(ORB_AIRDATA));
			break;
			case TYPE_ACCEL:
			memcpy(structure,(PVOID)&orb_accel,sizeof(ORB_ACCEL));
			break;
			case TYPE_GYRO:
			memcpy(structure,(PVOID)&orb_gyro,sizeof(ORB_GYRO));
			break;
			case TYPE_ACCEL_NED:
			memcpy(structure,(PVOID)&orb_accel_ned,sizeof(ORB_ACCEL_NED));
			break;
			case TYPE_POSITION_EST:
			memcpy(structure,(PVOID)&orb_position_est,sizeof(ORB_POSITION_EST));
			break;
			case TYPE_ATTITUDE_EST:
			memcpy(structure,(PVOID)&orb_attitude_est,sizeof(ORB_ATTITUDE_EST));
			break;
			case TYPE_VELOCITY_EST:
			memcpy(structure,(PVOID)&orb_velocity_est,sizeof(ORB_VELOCITY_EST));
			break;
			case TYPE_WIND:
			memcpy(structure,(PVOID)&orb_wind,sizeof(ORB_WIND));
			break;
			case TYPE_BIAS:
			memcpy(structure,(PVOID)&orb_bias,sizeof(ORB_BIAS));
			break;
			case TYPE_MISSION:
			memcpy(structure,(PVOID)&orb_mission,sizeof(ORB_MISSION));
			break;
			case TYPE_LANDING:
			memcpy(structure,(PVOID)&orb_landing,sizeof(ORB_LANDING));
			break;
			case TYPE_CALIBRATION:
			memcpy(structure,(PVOID)&orb_calibration,sizeof(ORB_CALIBRATION));
			break;
			case TYPE_MICRO_SD:
			memcpy(structure,(PVOID)&orb_micro_sd,sizeof(ORB_MICRO_SD));
			break;
			
			default:
			assignment = FALSE;
			break;
		}
		orb_status = ORB_RESERVED;
	}
	else
	{
		assignment = FALSE;
	}
	LEAVE_CRITICALSECTION();
	return assignment;
}


BOOL Orb_Publish(PVOID structure)
{
	PUINT32 descriptor = (PUINT32)structure;
	BOOL assignment = TRUE;
	ENTER_CRITICALSECTION();
	if(orb_status == ORB_RESERVED)
	{
		orb_status = ORB_IN_USE;
		switch(*descriptor)
		{
			case TYPE_ATTITUDE:
			memcpy((PVOID)&orb_attitude,structure,sizeof(ORB_ATTITUDE));
			break;
			case TYPE_POSITION:
			memcpy((PVOID)&orb_position,structure,sizeof(ORB_POSITION));
			break;
			case TYPE_VELOCITY:
			memcpy((PVOID)&orb_velocity,structure,sizeof(ORB_VELOCITY));
			break;
			case TYPE_CONTROL:
			memcpy((PVOID)&orb_control,structure,sizeof(ORB_CONTROL));
			break;
			case TYPE_TIME:
			memcpy((PVOID)&orb_time,structure,sizeof(ORB_TIME));
			break;
			case TYPE_PWM:
			memcpy((PVOID)&orb_pwm,structure,sizeof(ORB_PWM));
			break;
			case TYPE_MODE:
			memcpy((PVOID)&orb_mode,structure,sizeof(ORB_MODE));
			break;
			case TYPE_ADC:
			memcpy((PVOID)&orb_adc,structure,sizeof(ORB_ADC));
			break;
			case TYPE_SYSTEM:
			memcpy((PVOID)&orb_system,structure,sizeof(ORB_SYSTEM));
			break;
			case TYPE_PWM_AUTO:
			memcpy((PVOID)&orb_pwm_auto,structure,sizeof(ORB_PWM_AUTO));
			break;
			case TYPE_COMMAND:
			memcpy((PVOID)&orb_command,structure,sizeof(ORB_COMMAND));
			break;
			case TYPE_TARGET:
			memcpy((PVOID)&orb_target,structure,sizeof(ORB_TARGET));
			break;
			case TYPE_AIRDATA:
			memcpy((PVOID)&orb_airdata,structure,sizeof(ORB_AIRDATA));
			break;
			case TYPE_ACCEL:
			memcpy((PVOID)&orb_accel,structure,sizeof(ORB_ACCEL));
			break;
			case TYPE_GYRO:
			memcpy((PVOID)&orb_gyro,structure,sizeof(ORB_GYRO));
			break;
			case TYPE_ACCEL_NED:
			memcpy((PVOID)&orb_accel_ned,structure,sizeof(ORB_ACCEL_NED));
			break;
			case TYPE_POSITION_EST:
			memcpy((PVOID)&orb_position_est,structure,sizeof(ORB_POSITION_EST));
			break;
			case TYPE_ATTITUDE_EST:
			memcpy((PVOID)&orb_attitude_est,structure,sizeof(ORB_ATTITUDE_EST));
			break;
			case TYPE_VELOCITY_EST:
			memcpy((PVOID)&orb_velocity_est,structure,sizeof(ORB_VELOCITY_EST));
			break;
			case TYPE_WIND:
			memcpy((PVOID)&orb_wind,structure,sizeof(ORB_WIND));
			break;
			case TYPE_BIAS:
			memcpy((PVOID)&orb_bias,structure,sizeof(ORB_BIAS));
			break;
			case TYPE_MISSION:
			memcpy((PVOID)&orb_mission,structure,sizeof(ORB_MISSION));
			break;
			case TYPE_LANDING:
			memcpy((PVOID)&orb_landing,structure,sizeof(ORB_LANDING));
			break;
			case TYPE_CALIBRATION:
			memcpy((PVOID)&orb_calibration,structure,sizeof(ORB_CALIBRATION));
			break;
			case TYPE_MICRO_SD:
			memcpy((PVOID)&orb_micro_sd,structure,sizeof(ORB_MICRO_SD));
			break;
			default:
			assignment = FALSE;
			break;
		}
		orb_status = ORB_RESERVED;
	}
	else
	{
		assignment = FALSE;
	}
	LEAVE_CRITICALSECTION();
	return assignment;
}