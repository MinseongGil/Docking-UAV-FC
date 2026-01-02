/**************************************************************************//**
 * @file     OperatingSystem.h
 * @brief    Micro Simple Operating System(uSOS)
 * @version  V1.1
 * @date     30. June 2019
 * @Author   Yong-rae Kim, kimyr911125@gmail.com
 *
 * @note
 *
 ******************************************************************************/



#ifndef _OPERATING_SYSTEM_H
#define _OPERATING_SYSTEM_H

//#define PERIOD_100US
#define PERIOD_1MS


//=============================================================================
//Preprocessor declaration
//=============================================================================
#define ENABLE_INTERRUPT_PRIMASK() asm volatile("CPSIE i")
#define DISABLE_INTERRUPT_PRIMASK() asm volatile("CPSID i")
#define ENABLE_INTERRUPT_FAULTMASK() asm volatile("CPSIE f")
#define DISABLE_INTERRUPT_FAULTMASK() asm volatile("CPSID f")

#define ENTER_CRITICALSECTION() asm volatile("CPSID i")
#define LEAVE_CRITICALSECTION() asm volatile("CPSIE i")

#define MAXIMUM_TASK_NUMBER	12
#define MAXIMUM_STACK_SIZE 1024

#ifdef STM32F10X_HD
#define IDLE_TASK_STACK_SIZE 64 //16 for general purpose register, 16 for reserved
#else
#define IDLE_TASK_STACK_SIZE 64 //16 for general purpose register, 16 for reserved
#endif

#define _NULL_PTR ((void*)0)
#define SYSTEM_START_OPERATING while(1){asm volatile("nop");};

//=============================================================================
//type definition
//=============================================================================
typedef uint32_t STACK;
typedef uint32_t TASK;
typedef uint8_t PRIORITY;
typedef double SYSTEM_TIME;

typedef enum
{
	REALTIME	= 0x00,
	NON_REALTIME = 0x01
}REALTIME_SELECTION;

typedef enum
{
	TASK_WAIT = 0x00,
	TASK_RUN = 0x01,
	TASK_PEND = 0x02,
	TASK_READY = 0x03,
	TASK_IDLE = 0xff
}TASK_STATUS;

typedef enum
{
	TIMEOUT_RESET 	= 0x00000000,
	TIMEOUT_SET 	= 0x00000001
}TIMEOUT;

struct TASK_CONTROL_BLOCK_FRAME
{
	STACK* stack_pointer; //will be R0 when context switching.
	uint32_t period;
	uint32_t counter;
	TASK_STATUS task_status;
	TASK_STATUS task_status_save;
	PRIORITY priority;
	uint32_t sleep;
	uint32_t activate_delay;
	uint32_t timeout;
	uint32_t timeout_status;
#ifdef ROUND_ROBIN
	struct TASK_CONTROL_BLOCK_FRAME* next_task_control_block;
#endif
};
typedef struct TASK_CONTROL_BLOCK_FRAME TASK_CONTROL_BLOCK;



//=============================================================================
//function declaration
//=============================================================================
void Set_System_Stack_Alignment();
void Idle_Task(void* p_argument);
void Exit_Task(void* p_argument);
void Initialize_Operating_System();
void Create_Task(void(*task)(void* p_argument),void *p_argument, uint32_t period, STACK* stack, uint32_t task_stack_size, PRIORITY priority);
void Start_Operating_System(); //<-located on OperatingSystemasm.s
__ramfunc void Task_Start_Delay(uint32_t delay);
__ramfunc void Sleep(uint32_t sleep);
__ramfunc STACK* Current_Task_SVC();
__ramfunc STACK* Context_Switch(STACK* current_task_stack_ptr);
__ramfunc STACK* Idle_Task_Stack();
void Set_Initial_Stack_2_MSP();
__ramfunc TIMEOUT Time_Out(uint32_t timeout);

__ramfunc STACK* Save_Current_Context();
//#pragma call_graph_root = "task"
void Load_Context(STACK* stack_pointer);

//#pragma call_graph_root = "task"
__ramfunc void Wait_Task();

__ramfunc extern uint64_t Endian_U64(uint64_t *value);
__ramfunc extern uint32_t Endian_U32(uint32_t *value);
__ramfunc extern uint16_t Endian_U16(uint16_t *value);


__ramfunc SYSTEM_TIME Get_Task_Period_Seconds();
__ramfunc SYSTEM_TIME Get_System_Time();
#endif /*_OPERATING_SYSTEM_H*/