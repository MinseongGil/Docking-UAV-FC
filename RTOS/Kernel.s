;/**************************************************************************//**
; * @file     Kernel.s
; * @brief    Micro Simple Operating System(uSOS)
; * @version  V1.1
; * @date     30. June 2019
; * @Author   Yong-rae Kim, kimyr911125@gmail.com
; *
; * @note
; *
; ******************************************************************************/


		RSEG CODE:CODE(2)
		thumb
		
;Declare Interrupt Service Routine		
		PUBLIC SVC_Handler
		PUBLIC PendSV_Handler
		PUBLIC Save_Current_Context
		PUBLIC Load_Context
		PUBLIC Return_Context_To_Idle
		
;Declare Extern Function that already declared in OperatingSystem.h
		EXTERN Context_Switch
		EXTERN Current_Task_SVC
		EXTERN Idle_Task_Stack
		EXTERN current_stack_pointer
;Declare Fast Endian Conversion Function
		PUBLIC Endian_U64
		PUBLIC Endian_U32
		PUBLIC Endian_U16
		PUBLIC Decode_2bytes
		PUBLIC Decode_4bytes
		PUBLIC Decode_8bytes
		
		
	Save_Current_Context:
		mrs r0,psp
		stmdb r0!,{r4-r11}
		bx lr
	Load_Context:
		ldmia r0!, {r4-r11}
		msr psp, r0
		bx lr
		
	SVC_Handler:
		bl Current_Task_SVC			
		ldmia r0!, {r4-r11,lr}		
		msr psp,r0				
;		ldr lr, =0xfffffffd		
		mov r0, #0x3			
		msr CONTROL, r0			
		dsb
		isb					
		bx lr			

	PendSV_Handler:
		mrs r0, psp
		#if defined __ARMVFP__
		tst r14,#0x10
		it eq
		vstmdbeq r0!,{s16-s31}
		#endif
		stmdb r0!,{r4-r11,lr}
		dsb
		isb
		bl Context_Switch
		ldmia r0!,{r4-r11,lr}
		
		isb
		#if defined __ARMVFP__
		tst r14,#0x10
		it eq
		vldmiaeq r0!,{s16-s31}

		#endif
		msr psp,r0
		isb
		bx lr
		
	Return_Context_To_Idle:
		mrs r0,psp
		stmdb r0!,{r4-r11}
		mov r4,lr
		bl Idle_Task_Stack
		mov lr, r4
		ldmia r0!,{r4-r11}
		msr psp, r0
		bx lr
		
	Endian_U64: ; Reverse Endianess for 64bit unsigned value
		ldmia r0,{r2-r3}
		rev r2,r2
		rev r3,r3
		stmia r0,{r2-r3}
		bx lr
		
	Endian_U32: ;Reverse Endianess for 32bit unsigned value
		ldr r1, [r0,#0]
		rev r1, r1
		str r1, [r0,#0]
		bx lr
	Endian_U16:  ;Reverse Endianess for 16bit unsigned value
		ldr r1, [r0,#0]
		rev16 r1, r1
		str r1, [r0,#0]
		bx lr
		
	Decode_2bytes:
		ldr r2,[r0,#0]
		rev16 r2,r2
		str r2, [r1,#0]
		bx lr
	Decode_4bytes:
		ldr r2,[r0,#0]
		rev r2, r2
		str r2, [r1,#0]
		bx lr
	Decode_8bytes:
		ldrt r5, [r0]
		ldrt r6, [r0,#4]
		rev r5, r5
		rev r6, r6
		strt r6, [r1]
		strt r5, [r1,#4]
		bx lr
		END
