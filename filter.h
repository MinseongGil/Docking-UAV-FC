#ifndef _FILTER_H
#define _FILTER_H

typedef enum
{
	LPF = 1,
	HPF = 2,
	HPF_INTEG= 3, //HPF + integrator for 1st Order Complementary Filter
	DERIV = 4,
	DERIV_DIF = 5
}FILTER_SELECTION;

typedef struct
{
	float time_constant;
	float error_previous;
	float error;
	float out_previous;
	float out;
	float derivative;
	float sampling_time;
	float sampling_time_div;
	float input;
	float gain_1; //time_constant/sampling_time
	float gain_2; //1/(1+gain_1)
	uint32_t selection;
}FILTER;

void Initialize_Filter(FILTER* filter, float time_constant, float initial_value, float sampling_time, FILTER_SELECTION selection);
float Low_Pass_Filter(FILTER* filter, float input);
float High_Pass_Filter(FILTER* filter, float input);
float High_Pass_Filter_with_Integrator(FILTER* filter, float input);
float Filter(FILTER* filter, float input);

#endif