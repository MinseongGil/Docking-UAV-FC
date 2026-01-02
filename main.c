#include "pch.h"

int main()
{
	Initialize_System(); 
	Orb_Initialize();
	Create_Task(PWM_Comm_Task,_NULL_PTR,PWM_COMM_TASK_PERIOD,pwm_comm_task_stack,PWM_COMM_TASK_STACK,1);
	Create_Task(ADC_Task,_NULL_PTR,ADC_TASK_PERIOD,adc_task_stack,ADC_TASK_STACK,2);
	Create_Task(AHRS_Comm_Task,_NULL_PTR,AHRS_COMM_TASK_PERIOD,ahrs_comm_task_stack,AHRS_COMM_TASK_STACK,3);
	Create_Task(Control_Task,_NULL_PTR,CONTROL_TASK_PERIOD,control_task_stack,CONTROL_TASK_STACK,4);
	Create_Task(Estimation_Task,_NULL_PTR,ESTIMATION_TASK_PERIOD,estimation_task_stack,ESTIMATION_TASK_STACK,5);
	Create_Task(RF_Modem_Task,_NULL_PTR,RF_COMM_TASK_PERIOD,rf_modem_task_stack,RF_COMM_TASK_STACK,6);
	Create_Task(Micro_SD_Task,_NULL_PTR,MICRO_SD_TASK_PERIOD,micro_sd_task_stack,MICRO_SD_TASK_STACK,7);
//	Create_Task(Record_Task,NULL,20,record_stack,2048,3);
	Start_Operating_System();
	
	//SYSTEM_START_OPERATING;
	
}
