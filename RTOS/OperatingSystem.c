/**************************************************************************//**
 * @file     OperatingSystem.c
 * @brief    Micro Simple Operating System(uSOS)
 * @version  V1.1
 * @date     30. June 2019
 * @Author   Yong-rae Kim, kimyr911125@gmail.com
 *
 * @note
 *
 ******************************************************************************/



#include <pch.h>

//=============================================================================
//operating system variable definition
//=============================================================================
uint32_t total_number_of_task;
uint32_t total_number_of_task_wo_idle;
TASK_CONTROL_BLOCK task_control_blocks[MAXIMUM_TASK_NUMBER];
STACK idle_task_stack[IDLE_TASK_STACK_SIZE];

TASK_CONTROL_BLOCK* current_task_control_block; //when task control block called, R0 indicates stack pointer
TASK_CONTROL_BLOCK* next_task_control_block;
STACK* idle_stack_pointer;
STACK* current_stack_pointer;

SYSTEM_TIME system_time;
//=============================================================================
//function definition
//=============================================================================
void Set_System_Stack_Alignment()
{
#ifdef STM32F10X_HD
	SCB->CCR |= SCB_CCR_STKALIGN_Msk; //set double word stack alignment if revision version of chip is r1p1.
#endif
}
#pragma optimize=none 
void Idle_Task(void* p_argument)
{
	while(1)
	{
		//WWDG_SetCounter(127);
		asm volatile("nop");
	}
}
#pragma optimize=none 
void Exit_Task(void* p_argument)
{
	while(1)
	{}
}
#pragma optimize=none 
void Create_Task(void(*task)(void* p_argument),void *p_argument, uint32_t period, STACK* stack, uint32_t task_stack_size, PRIORITY priority)
{
	//index initialize
	STACK* stack_pointer = stack;
	int i=0;
	DISABLE_INTERRUPT_PRIMASK();
	//initialize stack
	for(i=0;i<task_stack_size;i++)
	{
		stack_pointer[i] = 0xfefefefe;
	}
	
	//stack is full descending
	//stack frame
	stack_pointer = &stack[task_stack_size-1];
	stack_pointer = stack_pointer-1; //
	--stack_pointer; *stack_pointer = 0x01000000;                          //xPSR(Program Status Register)
	--stack_pointer; *stack_pointer = (uint32_t)task;         			//PC(Program Counter)
	--stack_pointer; *stack_pointer = (TASK)Exit_Task;                      //LR(Link Register)
	--stack_pointer; *stack_pointer = 0x00000012;                      //R12
	--stack_pointer; *stack_pointer = 0x00000003;                      //R3
	--stack_pointer; *stack_pointer = 0x00000002;                      //R2
	--stack_pointer; *stack_pointer = 0x00000001;                      //R1
	--stack_pointer; *stack_pointer = (TASK)p_argument;                //R0 (End of Exception Frame Stack)
	--stack_pointer; *stack_pointer = 0xfffffffd;					   //EXC_RETURN == 0xFFFFFFFD(PSP,NO FPU)
	--stack_pointer; *stack_pointer = 0x00000011;                      //R11
	--stack_pointer; *stack_pointer = 0x00000010;                      //R10
	--stack_pointer; *stack_pointer = 0x00000009;                      //R9
	--stack_pointer; *stack_pointer = 0x00000008;                      //R8
	--stack_pointer; *stack_pointer = 0x00000007;                      //R7
	--stack_pointer; *stack_pointer = 0x00000006;                      //R6
	--stack_pointer; *stack_pointer = 0x00000005;                      //R5
	--stack_pointer; *stack_pointer = 0x00000004;                      //R4 (Process Stack Pointer)
	

	//set task information to task control block
	task_control_blocks[total_number_of_task].period = period;
	task_control_blocks[total_number_of_task].task_status = TASK_WAIT;
	task_control_blocks[total_number_of_task].task_status_save = TASK_WAIT;
	task_control_blocks[total_number_of_task].stack_pointer = stack_pointer;
	task_control_blocks[total_number_of_task].priority = priority;
	task_control_blocks[total_number_of_task].counter = 0;
	task_control_blocks[total_number_of_task].sleep = 0;
	task_control_blocks[total_number_of_task].timeout = 0;
	task_control_blocks[total_number_of_task].timeout_status = TIMEOUT_RESET;
	total_number_of_task++;
	ENABLE_INTERRUPT_PRIMASK();
}
#pragma optimize=none 
void Initialize_Operating_System()
{

	//initialize task number counting
	total_number_of_task = 0;
	//Set_System_Stack_Alignment();
	
	system_time = 0.0;
	//initialize task control block
	DISABLE_INTERRUPT_PRIMASK();
	//Set Idle Task
	//task_control_blocks[0].task_status = TASK_IDLE;
	//current_task_control_block = &task_control_blocks[0];
	
	ENABLE_INTERRUPT_PRIMASK();
//	Orb_Initialize();
	//assign idle task
}

#pragma optimize=none 
void Set_Initial_Stack_2_MSP()
{
	__set_MSP(*(__IO uint32_t*)SCB->VTOR);
}
#pragma optimize=none 
void Start_Operating_System()
{
	//system clock setting
	SYSTEM_CLOCKS clocks;
	DISABLE_INTERRUPT_PRIMASK(); //will be enabled on SVC Handler
	Create_Task(Idle_Task,_NULL_PTR,0,idle_task_stack,IDLE_TASK_STACK_SIZE,255); //idle task has the lowest priority
	task_control_blocks[total_number_of_task-1].task_status = TASK_IDLE;
	current_task_control_block = &task_control_blocks[total_number_of_task-1];
	total_number_of_task_wo_idle = total_number_of_task-1;
	
	idle_stack_pointer = task_control_blocks[total_number_of_task-1].stack_pointer;
	RCC_GetClocksFreq(&clocks.clocks);
//	printf("System : %d\n",clocks.clocks.SYSCLK_Frequency);
#ifdef PERIOD_100US
	SysTick_Config(clocks.clocks.SYSCLK_Frequency/10000);
#else
	SysTick_Config(clocks.clocks.SYSCLK_Frequency/1000);
#endif
	NVIC_SetPriority(SysTick_IRQn,0x00);
	NVIC_SetPriority(PendSV_IRQn,0xFF);
	  /* FPU settings ------------------------------------------------------------*/
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
  SCB->CPACR |= ((3UL << 10*2)|(3UL << 11*2));  /* set CP10 and CP11 Full Access */

  /*set ASPEN and LSPEN automatic preservation and restoration  */
  FPU->FPCCR |= (1UL << FPU_FPCCR_ASPEN_Pos) | (1UL << FPU_FPCCR_LSPEN_Pos);
#endif
	ENABLE_INTERRUPT_PRIMASK();
	asm volatile("svc 0");
}

/**/
#pragma optimize=none
STACK* Current_Task_SVC()
{
	return current_task_control_block->stack_pointer;
}
#pragma optimize=none 
STACK* Context_Switch(STACK* current_task_stack_ptr)
{
	current_task_control_block->stack_pointer = current_task_stack_ptr;
	current_task_control_block = next_task_control_block;
	DISABLE_INTERRUPT_PRIMASK();
	current_stack_pointer = current_task_control_block->stack_pointer;
	ENABLE_INTERRUPT_PRIMASK();
	return current_stack_pointer;
}

#pragma optimize=none 
STACK* Idle_Task_Stack()
{
	return task_control_blocks[0].stack_pointer;
}

static uint32_t tcb_idx = 0;
static uint32_t context_change = 0;
static uint32_t no_task = 0;
#pragma optimize=none 
void SysTick_Handler(void)
{
	//need to save current context to current stack pointer
//	current_task_control_block->stack_pointer = Save_Current_Context();
	context_change = 0;
	//for(tcb_idx = 0;tcb_idx<total_number_of_task_wo_idle;tcb_idx++)
	tcb_idx = 0;
	no_task = 0;
	while(tcb_idx<total_number_of_task_wo_idle)
	{
		if(task_control_blocks[tcb_idx].counter>=task_control_blocks[tcb_idx].period-1)
		{
			task_control_blocks[tcb_idx].task_status = TASK_RUN;
			task_control_blocks[tcb_idx].task_status_save = TASK_RUN;
			/*if(task_control_blocks[tcb_idx].priority<current_task_control_block->priority)
			{
				task_control_blocks[tcb_idx].next_task_control_block = current_task_control_block;
				current_task_control_block = &task_control_blocks[tcb_idx];
			}*/
			task_control_blocks[tcb_idx].counter = 0;
			no_task = 1;
		}
		else
		{
			task_control_blocks[tcb_idx].counter++;
		}
		if(task_control_blocks[tcb_idx].sleep>0)
		{
			task_control_blocks[tcb_idx].sleep--;
		}
		if(task_control_blocks[tcb_idx].sleep == 0)
		{
			task_control_blocks[tcb_idx].task_status = task_control_blocks[tcb_idx].task_status_save;
		}
		if(task_control_blocks[tcb_idx].activate_delay>0)
		{
			task_control_blocks[tcb_idx].activate_delay--;
			task_control_blocks[tcb_idx].counter = 0;
		}
		if(task_control_blocks[tcb_idx].timeout>0)
		{
			task_control_blocks[tcb_idx].timeout--;
		}
		if(context_change==0 && task_control_blocks[tcb_idx].task_status == TASK_RUN)
		{
			next_task_control_block = &task_control_blocks[tcb_idx];
			context_change = 1;
			no_task = 1;
		}
		tcb_idx++;
	}


	if(context_change==0 && no_task == 0)
	{
		if(idle_stack_pointer != current_stack_pointer)
		{
			next_task_control_block = &task_control_blocks[total_number_of_task-1];
			context_change = 1;
		}
	}
	if(context_change ==1)
	{
		SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
	}
}

#pragma optimize=none 
void Wait_Task()
{
	DISABLE_INTERRUPT_PRIMASK();
	current_task_control_block->task_status = TASK_WAIT;
	current_task_control_block->task_status_save = current_task_control_block->task_status ;
	ENABLE_INTERRUPT_PRIMASK();
	while(current_task_control_block->task_status == TASK_WAIT)
	{
	}
}

#pragma optimize=none 
void Sleep(uint32_t sleep)
{
	DISABLE_INTERRUPT_PRIMASK();
	if(sleep==0)
	{
		current_task_control_block->sleep = 1;
	}
	else
	{
		current_task_control_block->sleep = sleep;
	}
	if(current_task_control_block->task_status!=TASK_PEND)
	{
		current_task_control_block->task_status_save = current_task_control_block->task_status ;
	}
	current_task_control_block->task_status=TASK_PEND;
	ENABLE_INTERRUPT_PRIMASK();
	while(current_task_control_block->sleep>0)
	{
	}
}

#pragma optimize=none 
void Task_Start_Delay(uint32_t delay)
{
	DISABLE_INTERRUPT_PRIMASK();
	current_task_control_block->task_status = TASK_WAIT;
	current_task_control_block->activate_delay = delay;
	ENABLE_INTERRUPT_PRIMASK();
	while(current_task_control_block->activate_delay>0)
	{
	}
}

#pragma optimize=none
TIMEOUT Time_Out(uint32_t timeout)
{
	ENTER_CRITICALSECTION();
	if(current_task_control_block->timeout_status !=TIMEOUT_SET)
	{
		current_task_control_block->timeout_status = TIMEOUT_SET;
		current_task_control_block->timeout = timeout;
		LEAVE_CRITICALSECTION();
		return TIMEOUT_SET;
	}
	else
	{
		if(current_task_control_block->timeout>0)
		{
			LEAVE_CRITICALSECTION();
			return TIMEOUT_SET;
		}
		else
		{
			current_task_control_block->timeout_status = TIMEOUT_RESET;
			LEAVE_CRITICALSECTION();
			return TIMEOUT_RESET;
		}
	}
	
}

#pragma optimize=none
SYSTEM_TIME Get_Task_Period_Seconds()
{
	SYSTEM_TIME	return_task_period = 0.0f;
	ENTER_CRITICALSECTION();
#ifdef PERIOD_100US
	return_task_period = 0.0001f*(float)current_task_control_block->period;
#else
	return_task_period = 0.001f*(float)current_task_control_block->period;
#endif
	LEAVE_CRITICALSECTION();
	return return_task_period;
}

#pragma optimize = none
SYSTEM_TIME Get_System_Time()
{
	SYSTEM_TIME return_local_time = 0.0f;
	ENTER_CRITICALSECTION();
	return_local_time = system_time;
	LEAVE_CRITICALSECTION();
	return return_local_time;
}