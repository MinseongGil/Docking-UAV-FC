#include "pch.h"

STACK adc_task_stack[ADC_TASK_STACK];

ORB_CALIBRATION calibration;
	
	
void ADC_Task(void* arg)
{
	FILTER analog_dynamic_pressure_filter;
	FILTER analog_dynamic_pressure_trim_filter;
	FILTER voltage_filter;
	FILTER mppt_current_filter;
	FILTER mppt_current_trim_filter;
	FILTER system_current_filter;
	FILTER system_current_trim_filter;
	FILTER indicated_airspeed_filter;
	
	MEDIAN_FILTER_VARIABLE median_current_from_mppt;
	MEDIAN_FILTER_VARIABLE median_current_to_system;
	MEDIAN_FILTER_VARIABLE median_current_from_mppt_trim;
	MEDIAN_FILTER_VARIABLE median_current_to_system_trim;
	
	ANALOG analog;

	UINT32 adc_value[NUMBER_ADC_CHANNELS] = {0,};
	float dT = 0.0f;
	
	ORB_ADC adc;
	ORB_AIRDATA airdata;
	ORB_SYSTEM system;
	//ORB_MODE mode;
	ORB_BIAS bias;
	ORB_ATTITUDE attitude;
	ORB_ACCEL accel;
	
	memset(&analog,0,sizeof(ANALOG));
	memset(&median_current_from_mppt,0,sizeof(MEDIAN_FILTER_VARIABLE));
	memset(&median_current_to_system,0,sizeof(MEDIAN_FILTER_VARIABLE));
	memset(&median_current_from_mppt_trim,0,sizeof(MEDIAN_FILTER_VARIABLE));
	memset(&median_current_to_system_trim,0,sizeof(MEDIAN_FILTER_VARIABLE));
	
	Orb_Advertise((PVOID)&adc,TYPE_ADC);
	Orb_Advertise((PVOID)&system,TYPE_SYSTEM);
	Orb_Advertise((PVOID)&airdata,TYPE_AIRDATA);
	//Orb_Advertise((PVOID)&mode,TYPE_MODE);
	Orb_Advertise((PVOID)&bias,TYPE_BIAS);
	Orb_Advertise((PVOID)&attitude,TYPE_ATTITUDE);
	Orb_Advertise((PVOID)&accel,TYPE_ACCEL);
	Orb_Advertise((PVOID)&calibration,TYPE_CALIBRATION);
	
	Read_ADC((PVOID)adc_value);
	Set_Analog_Parameters(&analog,4096);
//	Sleep(10);//wait until adc to dma transfer completes for 1ms(not 10ms)
#ifdef PERIOD_100US
	Sleep(10);
#else
	Sleep(1);
#endif
	
	dT = Get_Task_Period_Seconds();
	Initialize_Pitot_Trim(&analog,2890.0f);
	Initialize_Filter(&analog_dynamic_pressure_filter,	0.1f,	0.0f,	dT,	LPF);
	Initialize_Filter(&voltage_filter,					0.1f,	0.0f,	dT,	LPF);
	Initialize_Filter(&mppt_current_filter,				0.5f,	0.0f,	dT,	LPF);
	Initialize_Filter(&system_current_filter,			0.5f,	0.0f,	dT,	LPF);
	
	Initialize_Filter(&analog_dynamic_pressure_trim_filter, 		1.0f, 	0.0f, 	dT,	LPF);
	Initialize_Filter(&mppt_current_trim_filter,					0.5f,	0.0f,	dT,	LPF);
	Initialize_Filter(&system_current_trim_filter,					0.5f,	0.0f,	dT,	LPF);
	
	Initialize_Filter(&indicated_airspeed_filter, 1.0f, 0.0f, dT, LPF);
	
	Initialize_Voltage_Trim(&analog, 0.0f);
	//Initialize_Current_Sensor_Trim(&analog,0.0f,0.027583f,MPPT_CURRENT);
	//Initialize_Current_Sensor_Trim(&analog,0.0f,0.027583f,SYSTEM_CURRENT);
//	Initialize_Current_Sensor_Trim(&analog,0.0f,0.029304f,MPPT_CURRENT);
//	Initialize_Current_Sensor_Trim(&analog,0.0f,0.029304f,SYSTEM_CURRENT);
	Initialize_Current_Sensor_Trim(&analog,0.0f,0.032127f*1.5647f,MPPT_CURRENT); //0.15647f for 1st
	Initialize_Current_Sensor_Trim(&analog,0.0f,0.032127f*1.5647f,SYSTEM_CURRENT);//0.15647f for 1st
	
	analog.voltage_battery_raw = Link_Analog_Channel(&adc_value[0]);
	analog.current_to_system_raw = Link_Analog_Channel(&adc_value[1]);
	analog.current_from_mppt_raw = Link_Analog_Channel(&adc_value[2]);
	analog.dynamic_pressure_raw = Link_Analog_Channel(&adc_value[3]);
	analog.voltage_reference_raw = Link_Analog_Channel(&adc_value[7]);
	
	while(1)
	{
		Orb_Subscribe((PVOID)&airdata);
		//Orb_Subscribe((PVOID)&mode);
		Orb_Subscribe((PVOID)&adc);
		Orb_Subscribe((PVOID)&bias);
		Orb_Subscribe((PVOID)&calibration);
		
		
		Read_ADC((PVOID)adc_value);
		adc.adc_channel_1 = adc_value[0];
		adc.adc_channel_2 = adc_value[1];
		adc.adc_channel_3 = adc_value[2];
		adc.adc_channel_4 = adc_value[3];
		adc.adc_channel_5 = adc_value[4];
		adc.adc_channel_6 = adc_value[5];
		adc.adc_channel_7 = adc_value[6];
		adc.adc_channel_8 = adc_value[7];
		
		//analog.trim.current_from_mppt_trim_capture = Filter(&mppt_current_trim_filter,Median_filter((float)(*analog.current_from_mppt_raw), &median_current_from_mppt_trim));
		//analog.trim.current_to_system_trim_capture = Filter(&system_current_trim_filter,Median_filter((float)(*analog.current_to_system_raw), &median_current_to_system_trim));
		analog.trim.dynamic_pressure_trim_capture = Filter(&analog_dynamic_pressure_trim_filter,(float)(*analog.dynamic_pressure_raw));
//		F32 temp = (F32)(*analog.current_from_mppt_raw);
		analog.current_from_mppt_median= Median_filter((F32)(*analog.current_from_mppt_raw), &median_current_from_mppt);
		analog.current_to_system_median = Median_filter((F32)(*analog.current_to_system_raw), &median_current_to_system);

		if(calibration.calibration_command!=0)
		{
			//analog.trim.current_from_mppt_trim = analog.trim.current_from_mppt_trim_capture;
			//analog.trim.current_to_system_trim = analog.trim.current_to_system_trim_capture;
//			analog.trim.current_from_mppt_trim = 0.0f;
//			analog.trim.current_to_system_trim = 0.0f;
			analog.trim.dynamic_pressure_trim = analog.trim.dynamic_pressure_trim_capture;
			calibration.calibration_command = 0;
		}
		Get_Voltage(&analog);
		Get_Current(&analog);
		Get_Dynamic_Pressure(&analog);
		
		analog.voltage_battery = Filter(&voltage_filter,analog.voltage_battery);
		analog.current_from_mppt = Filter(&mppt_current_filter,analog.current_from_mppt);
		analog.current_to_system = Filter(&system_current_filter,analog.current_to_system);
		
		//analog.dynamic_pressure = Filter(&analog_dynamic_pressure_filter,analog.dynamic_pressure);
		
		analog.indicated_airspeed_measure = Filter(&indicated_airspeed_filter, sqrtf(analog.dynamic_pressure*1.632653f));				
		airdata.indicated_airspeed_measure = analog.indicated_airspeed_measure;
		airdata.indicated_airspeed = airdata.indicated_airspeed_measure - bias.indicated_airspeed_bias;
		
		//printf("%d\r\n",100*(INT32)velocity.indicated_airspeed_measure*100);
		system.voltage = analog.voltage_battery;
		system.voltage_reference = analog.voltage_reference;
		system.current_1 = analog.current_from_mppt;
		system.current_2 = analog.current_to_system;
		Orb_Publish((PVOID)&adc);
		Orb_Publish((PVOID)&airdata);
		//Orb_Publish((PVOID)&mode);
		Orb_Publish((PVOID)&calibration);
		Orb_Publish((PVOID)&system);
		
		Wait_Task();
	}
}

PUINT32 Link_Analog_Channel(PUINT32 adc_channel)
{
	return adc_channel;
}

void Set_Analog_Parameters(ANALOG* analog, UINT32 resolution)
{
	analog->resolution = (float)resolution;
	analog->resolution_inv = 1/analog->resolution;
}

void Get_Voltage(ANALOG* analog)
{
	//Get Reference Voltage(VDD)
	if((analog->voltage_reference_raw!=NULL_PTR) && (*analog->voltage_reference_raw>1000))
	{
		analog->voltage_reference = 3.3f;//4914.0f/((float)*analog->voltage_reference_raw);
		analog->resolution_voltage_per_adc = analog->voltage_reference*analog->resolution_inv;
	}
	//Get Battery Voltage
	if(analog->voltage_battery_raw!=NULL_PTR)
	{
		analog->voltage_battery = analog->gradient.voltage_battery_gradient*((float)*analog->voltage_battery_raw);
	}
}


void Get_Current(ANALOG* analog)
{
	if((analog->current_from_mppt_raw!=NULL_PTR))
	{
		analog->current_from_mppt = analog->gradient.current_from_mppt_gradient*(-analog->trim.current_from_mppt_trim+analog->current_from_mppt_median);
	}
	if((analog->current_to_system_raw!=NULL_PTR))
	{
		analog->current_to_system = analog->gradient.current_to_system_gradient*(-analog->trim.current_to_system_trim+analog->current_to_system_median);
	}
}

void Get_Dynamic_Pressure(ANALOG* analog)
{
	if(analog->dynamic_pressure_raw!=NULL_PTR)
	{
		analog->dynamic_pressure = analog->gradient.dynamic_pressure_gradient*(((F32)*analog->dynamic_pressure_raw) - analog->trim.dynamic_pressure_trim);
	}
	if(analog->dynamic_pressure<0.0f)
	{
		analog->dynamic_pressure = 0.0f;
	}
}
void Initialize_Pitot_Trim(ANALOG* analog, float dP_trim)
{
	analog->gradient.dynamic_pressure_gradient = -0.181596f; //HSCSNBN002NDAA5, 
	analog->trim.dynamic_pressure_trim = dP_trim;
}

void Initialize_Voltage_Trim(ANALOG* analog, float voltage_trim)
{
	//float resistor_1 = 100.0f;
	//float resistor_2 = 10.0f;
	float voltage_divider = 0.0f;
	float maximum_measurement_voltage = 44.4f;
	float resolution = 4096.0f;
	//voltage_divider = resistor_2/(resistor_1+resistor_2);
	voltage_divider = 3.31f/44.4f;
	maximum_measurement_voltage = 3.31f/voltage_divider;
	analog->gradient.voltage_battery_gradient = maximum_measurement_voltage/resolution*1.03f*1.3410468f;//1.3207f for 1st, 1.2175f for 2nd.
	analog->trim.voltage_battery_trim = 0.0f;
	
//	analog->gradient.voltage_battery_gradient = 0.008862f; //(reference_voltage*inv(R2/(R1+R2))/(2^12) == gradient
}

void Initialize_Current_Sensor_Trim(ANALOG* analog, float current_trim, float current_sensor_sensitivity, UINT32 type_current_sensor)
{
	analog->current_sensor_sensitivity = current_sensor_sensitivity;
	analog->current_sensor_sensitivity_inv = 1/analog->current_sensor_sensitivity;
	analog->resolution_voltage_per_adc = 3.31f/4096.0f;
	analog->gradient.current_from_mppt_gradient = analog->resolution_voltage_per_adc*analog->current_sensor_sensitivity_inv;
	analog->gradient.current_to_system_gradient = analog->gradient.current_from_mppt_gradient;
	Update_Current_Sensor_Trim(analog,current_trim,type_current_sensor);
}

void Update_Current_Sensor_Trim(ANALOG* analog, float current_trim, UINT32 type_current_sensor)
{
	switch(type_current_sensor)
	{
		case MPPT_CURRENT:
		analog->trim.current_from_mppt_trim = current_trim;
		break;
		case SYSTEM_CURRENT:
		analog->trim.current_to_system_trim = current_trim;
		break;
	}
}

void Initialize_Median_Data(MEDIAN_FILTER_VARIABLE* pmedian)
{
	memset(&pmedian->Queue_median[0],(0),sizeof(int)*(MEDIAN_BUF_LENGTH+1));
	pmedian->head_median = 0;
}

void swap_median(volatile float *a, volatile float *b)
{
	volatile float tmp = *a;
	*a = *b;
	*b = tmp;
}

void sort_median(float arr[])
{
	int i=0, j=0;
	for(i=0;i<MEDIAN_BUF_LENGTH ;i++)
	{
		for (j = i+1; j<MEDIAN_BUF_LENGTH +1; j++)
		{
			if(arr[i] > arr[j]) swap_median(&arr[i], &arr[j]);
		}
	}
}

float Median_filter(float data, MEDIAN_FILTER_VARIABLE* pmedian)
{
	pmedian->Queue_median[pmedian->head_median] = data;
	pmedian->head_median = (pmedian->head_median+1)%MEDIAN_BUF_LENGTH;
	sort_median(pmedian->Queue_median);
	return pmedian->Queue_median[MEDIAN_BUF_LENGTH-10];
	/*
	Queue_median[head_median] = data;
	head_median = (head_median+1)%MEDIAN_BUF_LENGTH ;
	sort_median(Queue_median);
	return Queue_median[MEDIAN_BUF_LENGTH - 10];*/
}