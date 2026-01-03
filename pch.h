#ifndef _PCH_H
#define _PCH_H

#define AHRS_COMM_TASK_STACK 700
#define CONTROL_TASK_STACK	2900
#define ESTIMATION_TASK_STACK 800
//#define GUIDANCE_TASK_STACK	512
#define MICRO_SD_TASK_STACK 2700
#define PWM_COMM_TASK_STACK	400
#define RF_COMM_TASK_STACK	2400
#define ADC_TASK_STACK	1200
//#define MODE_TASK_STACK	64
//#define PATH_PLAN_TASK_STACK 256


#ifdef PERIOD_100US
	#define AHRS_COMM_TASK_PERIOD 100
	#define CONTROL_TASK_PERIOD 250
	#define ESTIMATION_TASK_PERIOD 1000
	//#define GUIDANCE_TASK_PERIOD 200
	#define MICRO_SD_TASK_PERIOD 250
	#define PWM_COMM_TASK_PERIOD 100
	#define RF_COMM_TASK_PERIOD 2500
	#define ADC_TASK_PERIOD 250
#else
	#define AHRS_COMM_TASK_PERIOD 10
	#define CONTROL_TASK_PERIOD 25
	#define ESTIMATION_TASK_PERIOD 25
	//#define GUIDANCE_TASK_PERIOD 200
	#define MICRO_SD_TASK_PERIOD 25
	#define PWM_COMM_TASK_PERIOD 10
	#define RF_COMM_TASK_PERIOD 500
	#define ADC_TASK_PERIOD 20
#endif

//Standard Header Files
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>


//STM32 F40x System Header Files


#include "matrix.h"
#include "Driver.h"
#include "OperatingSystem.h"
#include "orb.h"
#include "diskio.h"
#include "ff.h"

#include "ahrs.h"
#include "adc.h"
#include "pwm_comm.h"
#include "rf_modem.h"
#include "estimation.h"
#include "filter.h"
#include "control.h"
#include "micro_sd.h"
#include "global_preprocessor.h"



#endif //_PCH_H