#ifndef _ADC_H
#define _ADC_H

extern STACK adc_task_stack[ADC_TASK_STACK];
void ADC_Task(void* arg);

typedef enum
{
	MPPT_CURRENT = 0x4d505054,
	SYSTEM_CURRENT = 0x42415454
}TYPE_CURRENT_SENSOR;

typedef enum
{
	BATTERY_VOLTAGE = 0x42415454,
	REFERENCE_VOLTAGE = 0x56414444
}TYPE_VOLTAGE;

typedef struct
{
    float dynamic_pressure_trim;
    float current_to_system_trim;
    float current_from_mppt_trim;
	float voltage_system_trim;
	float voltage_battery_trim;
    float dynamic_pressure_trim_capture;
    float current_to_system_trim_capture;
    float current_from_mppt_trim_capture;
	float voltage_system_trim_capture;
	float voltage_battery_trim_capture;
}ADC_TRIM;

typedef struct
{
	float dynamic_pressure_gradient;
	float current_to_system_gradient;
	float current_from_mppt_gradient;
	float voltage_system_gradient;
	float voltage_battery_gradient;
}ADC_GRADIENT;

typedef struct{
	UINT32 adc_channel_1;
	UINT32 adc_channel_2;
	UINT32 adc_channel_3;
	UINT32 adc_channel_4;
	UINT32 adc_channel_5;
	UINT32 adc_channel_6;
	UINT32 adc_channel_7;
	UINT32 adc_channel_8;
	
    float voltage_system, voltage_battery, voltage_reference;
	float current_to_system, temperature;
    float current_from_mppt;
	float dynamic_pressure;
	float indicated_airspeed_measure;
    float indicated_airspeed;
	float resolution;
	float resolution_inv;
	float current_sensor_sensitivity;
	float current_sensor_sensitivity_inv;
	float resolution_voltage_per_adc;
	
	
	PUINT32 current_from_mppt_raw;
	PUINT32 current_to_system_raw;
	PUINT32 voltage_battery_raw;
	PUINT32 voltage_system_raw;
	PUINT32 voltage_reference_raw;
	PUINT32 dynamic_pressure_raw;
	
	float current_from_mppt_median;
	float current_to_system_median;
    // for Calibration
	ADC_TRIM trim;
	ADC_GRADIENT gradient;
}ANALOG;

#define MEDIAN_BUF_LENGTH 20

typedef struct
{
	float Queue_median[MEDIAN_BUF_LENGTH +1];
	int head_median;
}MEDIAN_FILTER_VARIABLE;

PUINT32 Link_Analog_Channel(PUINT32 adc_channel);
void Set_Analog_Parameters(ANALOG* analog, UINT32 resolution);
void Initialize_Pitot_Trim(ANALOG* analog, float dP_trim);
void Initialize_Voltage_Trim(ANALOG* analog, float voltage_trim);
void Initialize_Current_Sensor_Trim(ANALOG* analog, float current_trim, float current_sensor_sensitivity, UINT32 type_current_sensor);
void Update_Current_Sensor_Trim(ANALOG* analog, float current_trim, UINT32 type_current_sensor);
void Get_Voltage(ANALOG* analog);
void Get_Current(ANALOG* analog);
void Get_Dynamic_Pressure(ANALOG* analog);
void Initialize_Median_Data(MEDIAN_FILTER_VARIABLE* pmedian);
void swap_median(volatile float *a, volatile float *b);
void sort_median(float arr[]);
float Median_filter(float data, MEDIAN_FILTER_VARIABLE* pmedian);
#endif //_ADC_H