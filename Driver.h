#ifndef _DRIVER_H
#define _DRIVER_H


#include "stm32f4xx.h"

#include "misc.h"
#include "stm32f4xx_it.h"
#include "stm32f4xx_rcc.h"

//FCLPARK

#define COMM_BUFFERLENGTH 256
#define NUMBER_ADC_CHANNELS 8

#define LED1_ON (GPIOA->BRR = GPIO_Pin_0)
#define LED1_OFF (GPIOA->BSRR = GPIO_Pin_0)
#define LED1_TOGGLE (GPIOA->ODR ^= GPIO_Pin_0)

#define LED2_ON (GPIOA->BRR = GPIO_Pin_1)
#define LED2_OFF (GPIOA->BSRR = GPIO_Pin_1)
#define LED2_TOGGLE (GPIOA->ODR ^= GPIO_Pin_1)

typedef struct
{
	RCC_ClocksTypeDef clocks;
}SYSTEM_CLOCKS;

typedef struct
{
	uint8_t buffer[COMM_BUFFERLENGTH+1];
	uint32_t received_length;
}COMM_BUFFER;

typedef struct
{
	uint8_t buffer[COMM_BUFFERLENGTH+1];
	uint32_t index;
}RECEIVE_BUFFER;



void Initialize_System();
void RCC_Configuration();
void Driver_Configuration();

void GPIO_Configuration(GPIO_TypeDef* GPIOx, 
						uint32_t GPIO_pin_x,
						GPIOMode_TypeDef GPIO_Mode,
						GPIOSpeed_TypeDef GPIO_Speed,
						GPIOOType_TypeDef GPIO_OType,
						GPIOPuPd_TypeDef GPIO_PuPd);

void ADC_Configuration();
void SPI_Configuration();
void Read_ADC(PVOID adc_data);
void USART_Configuration(USART_TypeDef* USARTx, uint32_t baudrate,uint16_t word_length, uint16_t stopbits, uint16_t parity,FunctionalState dma_mode);
void USART_Transmit(USART_TypeDef* USARTx, uint8_t* transmit_buffer, uint32_t transmit_length);
uint32_t USART_Receive(USART_TypeDef* USARTx, uint8_t* receive_buffer);

bool Link_USART_to_Printf(USART_TypeDef* USARTx);

#endif //_DRIVER_H

