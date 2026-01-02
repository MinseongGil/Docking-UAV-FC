#include "pch.h"



STACK micro_sd_task_stack[MICRO_SD_TASK_STACK];
//static FLIGHTSENSOR ahrs_data_sd;
//static ESTIMATION estimation_sd;
//static ANALOG analog_sd;
//static PWM_PACKET pwm_sd;

void Micro_SD_Task(void* arg)
{
	
	
#ifdef PERIOD_100US
	Task_Start_Delay(100);
#else
	Task_Start_Delay(10);
#endif
//	Task_Start_Delay(50);
	
	ORB_ATTITUDE attitude;
	ORB_POSITION position;
	ORB_TARGET target;
	ORB_MODE mode;
	ORB_SYSTEM system_power;
	ORB_ADC adc;
	ORB_COMMAND command;
	ORB_VELOCITY velocity;
	ORB_PWM pwm;
	ORB_PWM pwm_auto;
	ORB_CONTROL control;
	ORB_AIRDATA airdata;
	ORB_ACCEL accel;
	ORB_GYRO gyro;
	ORB_WIND wind;
	ORB_ATTITUDE_EST attitude_est;
	ORB_BIAS bias;
	ORB_POSITION_EST position_est;
	ORB_VELOCITY_EST velocity_est;
	
	Orb_Advertise((PVOID)&control,TYPE_CONTROL);
	Orb_Advertise((PVOID)&pwm,TYPE_PWM);
	Orb_Advertise((PVOID)&pwm_auto,TYPE_PWM_AUTO);
	Orb_Advertise((PVOID)&attitude,TYPE_ATTITUDE);
	Orb_Advertise((PVOID)&position,TYPE_POSITION);
	Orb_Advertise((PVOID)&target,TYPE_TARGET);
	Orb_Advertise((PVOID)&mode,TYPE_MODE);
	Orb_Advertise((PVOID)&system_power,TYPE_SYSTEM);
	Orb_Advertise((PVOID)&command,TYPE_COMMAND);
	Orb_Advertise((PVOID)&adc,TYPE_ADC);
	Orb_Advertise((PVOID)&velocity,TYPE_VELOCITY);
	Orb_Advertise((PVOID)&airdata,TYPE_AIRDATA);
	Orb_Advertise((PVOID)&accel,TYPE_ACCEL);
	Orb_Advertise((PVOID)&gyro,TYPE_GYRO);
	Orb_Advertise((PVOID)&wind,TYPE_WIND);
	Orb_Advertise((PVOID)&attitude_est,TYPE_ATTITUDE_EST);
	Orb_Advertise((PVOID)&bias,TYPE_BIAS);
	Orb_Advertise((PVOID)&position_est,TYPE_POSITION_EST);
	Orb_Advertise((PVOID)&velocity_est,TYPE_VELOCITY_EST);
	
	
	
//		
//	
//	uint32_t ADC_value[NUMBER_ADC_CHANNELS];
	int file_index = 0;
	FATFS fatfs[_DRIVES];       /* File system object for each logical drive */
	FIL file_1;
//	FILINFO file_exist;
	
	char filename[25];
	
	uint32_t fsync_counter = 0;
//	float micro_sd_task_local_time = 0.0f;
	
restart_micro_sd:
	mode.micro_sd_status = 0;
	Orb_Publish((PVOID)&mode);
	Orb_Subscribe((PVOID)&mode);
		
	while(mode.micro_sd_flag==MICRO_SD_DISABLE)
	{
		Orb_Subscribe((PVOID)&mode);
		Wait_Task();
	}
//	printf("micro sd mount\r\n");
#ifdef PERIOD_100US
	Sleep(100);
#else
	Sleep(10);
#endif
	LED2_TOGGLE;
//	while(f_mount(0, &fatfs[0])==FR_INVALID_DRIVE)//file mount..
//	{
//		Sleep(0);
//	}
	f_mount(0, &fatfs[0]);
#ifdef PERIOD_100US
	Sleep(100);
#else
	Sleep(10);
#endif
	LED2_TOGGLE;
//	printf("check file\r\n");
	for(file_index=0;file_index<100;file_index++)
	{
		sprintf(filename,"record%d.dat",file_index);
		
		if(f_open(&file_1, filename,  FA_CREATE_NEW) != FR_EXIST)
		{
			break;
		}
#ifdef PERIOD_100US
		Sleep(200);
#else
		Sleep(20);
#endif
		LED2_TOGGLE;
		
	}
	/*while((f_stat(filename,&file_exist)!=FR_NO_FILE))
	{
		file_index++;
		sprintf(filename,"record%d.dat",file_index);
		Sleep(1000);
	}*/
//	printf("create file\r\n");
#ifdef PERIOD_100US
	Sleep(200);
#else
	Sleep(20);
#endif
	f_open(&file_1,filename,FA_WRITE | FA_CREATE_ALWAYS);
//	printf("create file completed\r\n");
#ifdef PERIOD_100US
	Sleep(500);
#else
	Sleep(50);
#endif
	LED2_TOGGLE;
	while(mode.micro_sd_flag == MICRO_SD_ENABLE)
	{
//		ENTER_CRITICALSECTION();
//		memcpy(&ahrs_data_sd,(void *)&ahrs_data,sizeof(FLIGHTSENSOR));
//		memcpy(&estimation_sd,(void*)&estimation,sizeof(ESTIMATION));
//		memcpy(&analog_sd,(void*)&analog,sizeof(ANALOG));
//		memcpy(&pwm_sd,(void*)&pwm_packet_share,sizeof(PWM_PACKET));
//		
//		LEAVE_CRITICALSECTION();
		Orb_Subscribe((PVOID)&control);
		Orb_Subscribe((PVOID)&pwm);
		Orb_Subscribe((PVOID)&pwm_auto);
		Orb_Subscribe((PVOID)&attitude);
		Orb_Subscribe((PVOID)&position);
		Orb_Subscribe((PVOID)&target);
		Orb_Subscribe((PVOID)&mode);
		Orb_Subscribe((PVOID)&system_power);
		Orb_Subscribe((PVOID)&command);
		Orb_Subscribe((PVOID)&adc);
		Orb_Subscribe((PVOID)&velocity);
		Orb_Subscribe((PVOID)&airdata);
		Orb_Subscribe((PVOID)&accel);
		Orb_Subscribe((PVOID)&gyro);
		Orb_Subscribe((PVOID)&wind);
		Orb_Subscribe((PVOID)&attitude_est);
		Orb_Subscribe((PVOID)&bias);
		Orb_Subscribe((PVOID)&position_est);
		Orb_Subscribe((PVOID)&velocity_est);
		
			LED2_TOGGLE;
//			data[0] = (INT32)(1000.0*Get_System_Time());      // dummy 0.0 to be replaced below with time
//			data[1] = (int)mode.auto_manual;
//			data[2] = (int)mode.state;
//			data[3] = (int)(accel.x * 100);
//			data[4] = (int)(accel.y * 100);
//			data[5] = (int)(accel.z * 100);
//			data[6] = (int)(gyro.p * 1000);
//			data[7] = (int)(gyro.q * 1000);
//			data[8] = (int)(gyro.r * 1000);
//			data[9] = (int)(attitude.phi * 1000);
//			data[10] = (int)(attitude.theta* 1000);
//			data[11] = (int)(attitude.psi * 1000);
//			data[12] = (int)(position.position_north * 100);
//			data[13] = (int)(position.position_east * 100);
//			data[14] = (int)(position.position_down * 100);
//			data[15] = (int)(velocity.velocity_north * 100);
//			data[16] = (int)(velocity.velocity_east * 100);
//			data[17] = (int)(velocity.velocity_down * 100);
//			data[18] = (int)(attitude_est.phi_est * 1000);
//			data[19] = (int)0;//(velocity.velocity_down_est * 100);
//			data[20] = (int)(control.elevator * 1000);
//			data[21] = (int)(control.rudder * 1000);
//			data[22] = (int)(control.throttle * 1000);
//			data[23] = 1; //Long A Only
//			data[24] = (int)(target.reference_position_north * 100);
//			data[25] = (int)(target.reference_position_east * 100);
//			data[26] = (int)(0); //will be added
//			data[27] = (int)(command.phi_command * 1000);
//			data[28] = (int)(command.airspeed_command * 10);   //2015_03_05
//			data[29] = (int)(command.theta_command * 1000);
//			data[30] = (int)(airdata.indicated_airspeed * 100);
//			data[31] = (int)(position.alitude * 100);
//			//data[32] = (int)(Ctrl.H_cmd_Update*100);
//			data[32] = (int)(command.altitude_command * 100);
//			data[33] = target.reference_point_found;
//			data[34] = (int)(command.nonlinear_guidance_logic_l1);
//			data[35] = (int)(command.sin_eta * 100);
//			data[36] = (int)(wind.wind_north * 100);
//			data[37] = (int)(wind.wind_east * 100);
//			data[38] = (int)(bias.indicated_airspeed_bias * 100);
//			data[39] = (int)(command.psi_course_command * 100);
//			data[40] = (int)(position.alitude * 100); //was altitude estimation value
//			data[41] = (int)(command.an_command * 100);
//			data[42] = (int)(target.target[target.current_waypoint_number].latitude * 1000000);
//			data[43] = (int)(target.target[target.current_waypoint_number].longitude * 1000000);
//			data[44] = (int)Get_System_Time();
//			data[45] = (int)(system_power.voltage * 1000);
//			//data[46] = (int)(AD.I_to_esc*1000);
//			data[46] = (int)(system_power.current_1*1000); //Solar
//			data[47] = (int)(system_power.current_2*1000); //Motor
//			data[48] = (int)(position.latitude_reference * 1000000);
//			data[49] = (int)(position.longitude_reference * 1000000);
//			data[50] = (int)(attitude_est.psi_est * 1000);
//			data[51] = (int)adc.adc_channel_1;
//			data[52] = (int)adc.adc_channel_2;
//			data[53] = (int)adc.adc_channel_3;
//			data[54] = (int)adc.adc_channel_4;
//			data[55] = (int)adc.adc_channel_5;
//			data[56] = (int)adc.adc_channel_6;
//			data[57] = (int)adc.adc_channel_7;
//			data[58] = (int)adc.adc_channel_8;
//			data[59] = (int)(bias.p_bias*1000.0f);
//			data[60] = (int)(bias.q_bias*1000.0f);
//			data[61] = (int)(bias.r_bias*1000.0f);
//			data[62] = (int)(position_est.position_down_est*100.0f);
//			data[63] = (int)(velocity_est.velocity_down_est*100.0f);
//			data[64] = (int)(position.latitude*100000.0f);
//			data[65] = (int)(position.longitude*100000.0f);
			
			f_printf(&file_1,"%d ", (INT32)(1000.0*Get_System_Time()));      // dummy 0.0 to be replaced below with time
			f_printf(&file_1,"%d ", (int)mode.auto_manual);
			f_printf(&file_1,"%d ", (int)mode.state);
			f_printf(&file_1,"%d ", (int)(accel.x * 100));
			f_printf(&file_1,"%d ", (int)(accel.y * 100));
			f_printf(&file_1,"%d ", (int)(accel.z * 100));
			f_printf(&file_1,"%d ", (int)(gyro.p * 1000));
			f_printf(&file_1,"%d ", (int)(gyro.q * 1000));
			f_printf(&file_1,"%d ", (int)(gyro.r * 1000));
			f_printf(&file_1,"%d ", (int)(attitude.phi * 1000));
			f_printf(&file_1,"%d ", (int)(attitude.theta* 1000));
			f_printf(&file_1,"%d ", (int)(attitude.psi * 1000));
			f_printf(&file_1,"%d ", (int)(position.position_north * 100));
			f_printf(&file_1,"%d ", (int)(position.position_east * 100));
			f_printf(&file_1,"%d ", (int)(position.position_down * 100));
			f_printf(&file_1,"%d ", (int)(velocity.velocity_north * 100));
			f_printf(&file_1,"%d ", (int)(velocity.velocity_east * 100));
			f_printf(&file_1,"%d ", (int)(velocity.velocity_down * 100));
			f_printf(&file_1,"%d ", (int)(attitude_est.phi_est * 1000));
			f_printf(&file_1,"%d ", (int)0);//(velocity.velocity_down_est * 100);
			f_printf(&file_1,"%d ", (int)(control.elevator * 1000));
			f_printf(&file_1,"%d ", (int)(control.rudder * 1000));
			f_printf(&file_1,"%d ", (int)(control.throttle * 1000));
			f_printf(&file_1,"%d ", 1); //Long A Only
			f_printf(&file_1,"%d ", (int)(target.reference_position_north * 100));
			f_printf(&file_1,"%d ", (int)(target.reference_position_east * 100));
			f_printf(&file_1,"%d ", (int)(0)); //will be added
			f_printf(&file_1,"%d ", (int)(command.phi_command * 1000));
			f_printf(&file_1,"%d ", (int)(command.airspeed_command * 10));   //2015_03_05
			f_printf(&file_1,"%d ", (int)(command.theta_command * 1000));
			f_printf(&file_1,"%d ", (int)(airdata.indicated_airspeed * 100));
			f_printf(&file_1,"%d ", (int)(position.alitude * 100));
			f_printf(&file_1,"%d ", (int)(command.altitude_command * 100));
			f_printf(&file_1,"%d ", target.reference_point_found);
			f_printf(&file_1,"%d ", (int)(command.nonlinear_guidance_logic_l1));
			f_printf(&file_1,"%d ", (int)(command.sin_eta * 100));
			f_printf(&file_1,"%d ", (int)(wind.wind_north * 100));
			f_printf(&file_1,"%d ", (int)(wind.wind_east * 100));
			f_printf(&file_1,"%d ", (int)(bias.indicated_airspeed_bias * 100));
			f_printf(&file_1,"%d ", (int)(command.psi_course_command * 100));
			f_printf(&file_1,"%d ", (int)(position.alitude * 100)); //was altitude estimation value
			f_printf(&file_1,"%d ", (int)(command.an_command * 100));
			f_printf(&file_1,"%d ", (int)(target.target[target.current_waypoint_number].latitude * 1000000));
			f_printf(&file_1,"%d ", (int)(target.target[target.current_waypoint_number].longitude * 1000000));
			f_printf(&file_1,"%d ", (int)Get_System_Time());
			f_printf(&file_1,"%d ", (int)(system_power.voltage * 1000));
			f_printf(&file_1,"%d ", (int)(system_power.current_1*1000)); //Solar
			f_printf(&file_1,"%d ", (int)(system_power.current_2*1000)); //Motor
			f_printf(&file_1,"%d ", (int)(position.latitude_reference * 1000000));
			f_printf(&file_1,"%d ", (int)(position.longitude_reference * 1000000));
			f_printf(&file_1,"%d ", (int)(attitude_est.psi_est * 1000));
			f_printf(&file_1,"%d ", (int)adc.adc_channel_1);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_2);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_3);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_4);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_5);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_6);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_7);
			f_printf(&file_1,"%d ", (int)adc.adc_channel_8);
			f_printf(&file_1,"%d ", (int)(bias.p_bias*1000.0f));
			f_printf(&file_1,"%d ", (int)(bias.q_bias*1000.0f));
			f_printf(&file_1,"%d ", (int)(bias.r_bias*1000.0f));
			f_printf(&file_1,"%d ", (int)(position_est.position_down_est*100.0f));
			f_printf(&file_1,"%d ", (int)(velocity_est.velocity_down_est*100.0f));
			f_printf(&file_1,"%d ", (int)(position.latitude*100000.0f));
			f_printf(&file_1,"%d ", (int)(position.longitude*100000.0f));
			
			f_printf(&file_1,"\n");
			
//		
//
//		f_printf(&file_1,"%d ", data[0]);
//		f_printf(&file_1,"%d ", data[1]);
//		f_printf(&file_1,"%d ", data[2]);
//		f_printf(&file_1,"%d ", data[3]);
//		f_printf(&file_1,"%d ", data[4]);
//		f_printf(&file_1,"%d ", data[5]);
//		f_printf(&file_1,"%d ", data[6]);
//		f_printf(&file_1,"%d ", data[7]);
//		f_printf(&file_1,"%d ", data[8]);
//		f_printf(&file_1,"%d ", data[9]);
//		f_printf(&file_1,"%d ", data[10]);
//		f_printf(&file_1,"%d ", data[11]);
//		f_printf(&file_1,"%d ", data[12]);
//		f_printf(&file_1,"%d ", data[13]);
//		f_printf(&file_1,"%d ", data[14]);
//		f_printf(&file_1,"%d ", data[15]);
//		f_printf(&file_1,"%d ", data[16]);
//		f_printf(&file_1,"%d ", data[17]);
//		f_printf(&file_1,"%d ", data[18]);
//		f_printf(&file_1,"%d ", data[19]);
//		f_printf(&file_1,"%d ", data[20]);
//		f_printf(&file_1,"%d ", data[21]);
//		f_printf(&file_1,"%d ", data[22]);
//		f_printf(&file_1,"%d ", data[23]);
//		f_printf(&file_1,"%d ", data[24]);
//		f_printf(&file_1,"%d ", data[25]);
//		f_printf(&file_1,"%d ", data[26]);
//		f_printf(&file_1,"%d ", data[27]);
//		f_printf(&file_1,"%d ", data[28]);
//		f_printf(&file_1,"%d ", data[29]);
//		f_printf(&file_1,"%d ", data[30]);
//		f_printf(&file_1,"%d ", data[31]);
//		f_printf(&file_1,"%d ", data[32]);
//		f_printf(&file_1,"%d ", data[33]);
//		f_printf(&file_1,"%d ", data[34]);
//		f_printf(&file_1,"%d ", data[35]);
//		f_printf(&file_1,"%d ", data[36]);
//		f_printf(&file_1,"%d ", data[37]);
//		f_printf(&file_1,"%d ", data[38]);
//		f_printf(&file_1,"%d ", data[39]);
//		f_printf(&file_1,"%d ", data[40]);
//		f_printf(&file_1,"%d ", data[41]);
//		f_printf(&file_1,"%d ", data[42]);
//		f_printf(&file_1,"%d ", data[43]);
//		f_printf(&file_1,"%d ", data[44]);
//		f_printf(&file_1,"%d ", data[45]);
//		f_printf(&file_1,"%d ", data[46]);
//		f_printf(&file_1,"%d ", data[47]);
//		f_printf(&file_1,"%d ", data[48]);
//		f_printf(&file_1,"%d ", data[49]);
//		f_printf(&file_1,"%d ", data[50]);
//		f_printf(&file_1,"%d ", data[51]);
//		f_printf(&file_1,"%d ", data[52]);
//		f_printf(&file_1,"%d ", data[53]);
//		f_printf(&file_1,"%d ", data[54]);
//		f_printf(&file_1,"%d ", data[55]);
//		f_printf(&file_1,"%d ", data[56]);
//		f_printf(&file_1,"%d ", data[57]);
//		f_printf(&file_1,"%d ", data[58]);
//		f_printf(&file_1,"%d ", data[59]);
//		f_printf(&file_1,"%d ", data[60]);
//		f_printf(&file_1,"%d ", data[61]);
//		f_printf(&file_1,"%d ", data[62]);
//		f_printf(&file_1,"%d ", data[63]);
//		f_printf(&file_1,"%d ", data[64]);
//		f_printf(&file_1,"%d ", data[65]);
//		f_printf(&file_1,"\n");
//		LED1_TOGGLE;
		if(fsync_counter==40)
		{
			f_sync(&file_1);
			fsync_counter = 0;
			
		}
		else
		{
			fsync_counter++;
		}
		mode.micro_sd_status = 1;
		Orb_Publish((PVOID)&mode);
		Wait_Task();
	}
	f_close(&file_1);
	goto restart_micro_sd;
}