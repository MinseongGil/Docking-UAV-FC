#ifndef _micro_sd_h
#define _micro_sd_h



extern STACK micro_sd_task_stack[MICRO_SD_TASK_STACK];
void Micro_SD_Task(void* arg);


#endif //_micro_sd_h