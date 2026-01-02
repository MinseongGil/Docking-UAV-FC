#include "pch.h"

void Initialize_Filter(FILTER* filter, float time_constant, float initial_value, float sampling_time, FILTER_SELECTION selection)
{
	filter->out = initial_value;
	filter->out_previous = initial_value;
	filter->time_constant = time_constant;
	filter->error_previous = 0.0f;
	filter->error = filter->out;
	filter->out_previous = filter->out;
	filter->derivative = 0.0f;
	filter->sampling_time = sampling_time;
	filter->sampling_time_div = 1.0f/sampling_time;
	filter->gain_1 = 0.0f;
	filter->gain_2 = 0.0f;
	filter->selection = selection;
	filter->input = 0.0f;
	switch(selection)
	{ 
	case LPF:
		filter->gain_1 = 1/(filter->time_constant+filter->sampling_time);
		break;
	case HPF:
		filter->gain_1 = filter->time_constant/(filter->time_constant+filter->sampling_time);
		break;
	case HPF_INTEG:
		filter->gain_1 = filter->time_constant/(filter->time_constant+filter->sampling_time);
		break;
	}
}

//deprecated
float Low_Pass_Filter(FILTER* filter, float input)
{
	filter->derivative = (filter->out - filter->out_previous)*filter->sampling_time_div;
	filter->error = input - filter->time_constant*filter->derivative;
	filter->out = filter->error;
	filter->out_previous = filter->out;
	return filter->out;
}

//deprecated
float High_Pass_Filter(FILTER* filter, float input)
{
	filter->error = input - filter->out_previous;
	filter->derivative = (filter->error-filter->error_previous)*filter->sampling_time_div;
	filter->out = filter->derivative*filter->time_constant;
	filter->error_previous = filter->error;
	filter->out_previous = filter->out;
	return filter->out;
}

//deprecated
float High_Pass_Filter_with_Integrator(FILTER* filter, float input)
{
	filter->derivative = (filter->out - filter->out_previous)*filter->sampling_time_div;
	filter->error = input - filter->derivative;
	filter->out = filter->time_constant*filter->error;
	filter->out_previous = filter->out;
	return filter->out;
}

float Filter(FILTER* filter, float input)
{
	switch(filter->selection)
	{
	case LPF:
		filter->out = filter->gain_1*(input*filter->sampling_time + filter->time_constant*filter->out); //y = K1*(u - K2*y0)
		filter->input = input;
		return filter->out;
		break;
	case HPF:
		filter->out = filter->gain_1*(input-filter->input+filter->out);
		filter->input = input;
		return filter->out;
		break;
	case HPF_INTEG:
		filter->out = filter->gain_1*(filter->out+filter->sampling_time*input);
		filter->input = input;
		return filter->out;
		break;
	case DERIV:
		filter->out = (input-filter->out_previous)*filter->sampling_time_div;
		filter->out_previous = input;
		break;
	case DERIV_DIF:
		if(filter->out_previous!=input)
		{
			filter->out = (input-filter->out_previous)*filter->sampling_time_div;
			filter->out_previous = input;
		}
		break;
	default:
		return 0.0f;
		break;
	}
	return filter->out;
}