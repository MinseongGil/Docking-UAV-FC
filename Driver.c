#include "pch.h"

//#define PRINTF_SERIAL

//#define NUCLEO



uint32_t adc_dma_buffer[NUMBER_ADC_CHANNELS];

USART_TypeDef *printf_usart;

COMM_BUFFER usart1_transmit_buffer;
COMM_BUFFER usart1_receive_buffer;
COMM_BUFFER usart2_transmit_buffer;
COMM_BUFFER usart2_receive_buffer;
COMM_BUFFER usart3_transmit_buffer;
COMM_BUFFER usart3_receive_buffer;
COMM_BUFFER uart4_receive_buffer;
COMM_BUFFER uart4_transmit_buffer;
COMM_BUFFER uart5_receive_buffer;
COMM_BUFFER uart5_transmit_buffer;


RCC_ClocksTypeDef clock;

void Initialize_System()
{
	RCC_Configuration();
	Driver_Configuration();
}

void RCC_Configuration()
{
	//Nucleo Board, 8Mhz HSE Input Crystal
#ifdef NUCLEO
	UINT32 pll_m = 4;
	UINT32 pll_n = 168;
	UINT32 pll_p = 2;
	UINT32 pll_q = 4;
#else
	//FCC, 12Mhz HSE Input Crystal
	UINT32 pll_m = 6;
	UINT32 pll_n = 168;
	UINT32 pll_p = 2;
	UINT32 pll_q = 4;
#endif
	DISABLE_INTERRUPT_PRIMASK();
	
	
	RCC_DeInit();
	RCC_PLLCmd(DISABLE);
	RCC_HSEConfig(RCC_HSE_ON);
	
	while(RCC_WaitForHSEStartUp()!=SUCCESS)
	{
	}
	FLASH_SetLatency(FLASH_Latency_5);
	RCC_PLLConfig(RCC_PLLSource_HSE, pll_m, pll_n,pll_p, pll_q);
	RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
#ifdef NUCLEO
	RCC_HCLKConfig(RCC_SYSCLK_Div1);
	RCC_PCLK1Config(RCC_HCLK_Div4);
	RCC_PCLK2Config(RCC_HCLK_Div2);
#else
	RCC_HCLKConfig(RCC_SYSCLK_Div1);
	RCC_PCLK1Config(RCC_HCLK_Div4);
	RCC_PCLK2Config(RCC_HCLK_Div2);
	
#endif
	
	RCC_PLLCmd(ENABLE);

	
	while(RCC_GetFlagStatus(RCC_FLAG_PLLRDY)==RESET)
	{
	}
	
	
//	RCC_APB1PeriphClockCmd(RCC_APB1Periph_WWDG, ENABLE);
//	WWDG_SetPrescaler(WWDG_Prescaler_8);
//	WWDG_SetWindowValue(0x50);
//	WWDG_Enable(0x7f);
	
	
	
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA |
						   RCC_AHB1Periph_GPIOB |
						   RCC_AHB1Periph_GPIOC |
						   RCC_AHB1Periph_GPIOD |
						   RCC_AHB1Periph_DMA1 |
							RCC_AHB1Periph_DMA2,ENABLE);
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 |
						   RCC_APB1Periph_USART3 |
							RCC_APB1Periph_UART4 |
							RCC_APB1Periph_UART5,
							ENABLE);
	
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | 
						   RCC_APB2Periph_ADC1 |
							RCC_APB2Periph_SPI1, 
							ENABLE);
	
	RCC_GetClocksFreq(&clock);
	
	ENABLE_INTERRUPT_PRIMASK();

	
}

void Driver_Configuration()
{
	GPIO_Configuration(GPIOA,GPIO_Pin_0 | GPIO_Pin_1, GPIO_Mode_OUT,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_NOPULL);
	ADC_Configuration();
	SPI_Configuration();
	USART_Configuration(USART1,115200,USART_WordLength_8b,USART_StopBits_1,USART_Parity_No,ENABLE);
	USART_Configuration(USART2,230400,USART_WordLength_8b,USART_StopBits_1,USART_Parity_No,ENABLE);
	USART_Configuration(USART3,230400,USART_WordLength_8b,USART_StopBits_1,USART_Parity_No,DISABLE);
	USART_Configuration(UART4,230400,USART_WordLength_8b,USART_StopBits_1,USART_Parity_No,DISABLE);
	USART_Configuration(UART5,2250000,USART_WordLength_8b,USART_StopBits_1,USART_Parity_No,ENABLE);
	
#ifdef PRINTF_SERIAL
	if(!Link_USART_to_Printf(USART3))
	{
		//failed to set USARTx as printf port
	}
	else
	{
		//set USARTx as printf port
	}
#endif
}


void GPIO_Configuration(GPIO_TypeDef* GPIOx,
						uint32_t GPIO_pin_x,
						GPIOMode_TypeDef GPIO_Mode,
						GPIOSpeed_TypeDef GPIO_Speed,
						GPIOOType_TypeDef GPIO_OType,
						GPIOPuPd_TypeDef GPIO_PuPd)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Pin = GPIO_pin_x;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd;
	
	if(GPIO_Mode != GPIO_Mode_AN || GPIO_Mode != GPIO_Mode_IN)
	{
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed;
		GPIO_InitStructure.GPIO_OType = GPIO_OType; //PP, OD
	}
	GPIO_Init(GPIOx, &GPIO_InitStructure);
}


void ADC_Configuration()
{
	DMA_InitTypeDef dma_inittype;
	ADC_InitTypeDef adc_inittype;
	ADC_CommonInitTypeDef adc_commoninit;
	
	GPIO_Configuration(GPIOC,GPIO_Pin_0,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	GPIO_Configuration(GPIOC,GPIO_Pin_1,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	GPIO_Configuration(GPIOC,GPIO_Pin_2,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	GPIO_Configuration(GPIOC,GPIO_Pin_3,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	GPIO_Configuration(GPIOC,GPIO_Pin_4,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	GPIO_Configuration(GPIOC,GPIO_Pin_5,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
	
	
	memset(&adc_dma_buffer[0],0,sizeof(uint32_t)*NUMBER_ADC_CHANNELS);
	DMA_DeInit(DMA2_Stream0);
	
	dma_inittype.DMA_Channel = DMA_Channel_0;
	dma_inittype.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
	dma_inittype.DMA_Memory0BaseAddr = (uint32_t)adc_dma_buffer;
	dma_inittype.DMA_DIR = DMA_DIR_PeripheralToMemory;
	dma_inittype.DMA_BufferSize = NUMBER_ADC_CHANNELS;
	dma_inittype.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	dma_inittype.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
	dma_inittype.DMA_MemoryInc = DMA_MemoryInc_Enable;
	dma_inittype.DMA_MemoryDataSize = DMA_MemoryDataSize_Word;
	dma_inittype.DMA_Mode = DMA_Mode_Circular;
	dma_inittype.DMA_Priority = DMA_Priority_High;
	dma_inittype.DMA_MemoryBurst = DMA_MemoryBurst_Single;
	dma_inittype.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
	dma_inittype.DMA_FIFOMode = DMA_FIFOMode_Disable;
	dma_inittype.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;;
	
	
	DMA_Init(DMA2_Stream0,&dma_inittype);
	DMA_ITConfig(DMA2_Stream0,DMA_IT_TC,ENABLE);
	
	DMA_Cmd(DMA2_Stream0,ENABLE);
	
	adc_commoninit.ADC_Mode = ADC_Mode_Independent;
	adc_commoninit.ADC_Prescaler = ADC_Prescaler_Div2;
	adc_commoninit.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
	adc_commoninit.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
	
	ADC_CommonInit(&adc_commoninit);
	
	adc_inittype.ADC_ContinuousConvMode = ENABLE;
	adc_inittype.ADC_ScanConvMode = ENABLE;
	adc_inittype.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;
	adc_inittype.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T1_CC1;
	adc_inittype.ADC_DataAlign = ADC_DataAlign_Right;
	adc_inittype.ADC_NbrOfConversion = NUMBER_ADC_CHANNELS;
	adc_inittype.ADC_Resolution = ADC_Resolution_12b;
	
	ADC_Init(ADC1,&adc_inittype);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_10,1,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_11,2,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_12,3,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_13,4,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_14,5,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_15,6,ADC_SampleTime_28Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_TempSensor,7,ADC_SampleTime_480Cycles);
	ADC_RegularChannelConfig(ADC1,ADC_Channel_Vbat,8,ADC_SampleTime_480Cycles);
	
	ADC_TempSensorVrefintCmd(ENABLE);
	ADC_VBATCmd(ENABLE);
	
	ADC_DMARequestAfterLastTransferCmd(ADC1, ENABLE);
	ADC_DMACmd(ADC1,ENABLE);
	ADC_Cmd(ADC1,ENABLE);
	ADC_SoftwareStartConv(ADC1);
	
}	


//void GPIO_Configuration(GPIO_TypeDef* GPIOx,
//						uint32_t GPIO_pin_x,
//						GPIOMode_TypeDef GPIO_Mode,
//						GPIOSpeed_TypeDef GPIO_Speed,
//						GPIOOType_TypeDef GPIO_OType,
//						GPIOPuPd_TypeDef GPIO_PuPd)
//{
//	GPIO_InitTypeDef GPIO_InitStructure;
//	GPIO_InitStructure.GPIO_Pin = GPIO_pin_x;
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode;
//	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd;
//	
//	if(GPIO_Mode != GPIO_Mode_AN || GPIO_Mode != GPIO_Mode_IN)
//	{
//		GPIO_InitStructure.GPIO_Speed = GPIO_Speed;
//		GPIO_InitStructure.GPIO_OType = GPIO_OType; //PP, OD
//	}
//	GPIO_Init(GPIOx, &GPIO_InitStructure);
//}

//GPIO_Configuration(GPIOA,GPIO_Pin_9,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
//			GPIO_Configuration(GPIOA,GPIO_Pin_10,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
//			GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1);
//			GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1);

//	GPIO_Configuration(GPIOC,GPIO_Pin_0,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	GPIO_Configuration(GPIOC,GPIO_Pin_1,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	GPIO_Configuration(GPIOC,GPIO_Pin_2,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	GPIO_Configuration(GPIOC,GPIO_Pin_3,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	GPIO_Configuration(GPIOC,GPIO_Pin_4,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	GPIO_Configuration(GPIOC,GPIO_Pin_5,GPIO_Mode_AN,NULL,NULL,GPIO_PuPd_NOPULL);
//	


void SPI_Configuration()
{
	SPI_InitTypeDef   SPI_InitStructure;
	
	GPIO_Configuration(GPIOB,GPIO_Pin_0,GPIO_Mode_IN,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);

	GPIO_Configuration(GPIOA,GPIO_Pin_4,GPIO_Mode_OUT,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_NOPULL); //NSS
	GPIO_Configuration(GPIOA,GPIO_Pin_5,GPIO_Mode_AF,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_NOPULL); //CLK
	GPIO_Configuration(GPIOA,GPIO_Pin_6,GPIO_Mode_AF,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_NOPULL); //MISO
	GPIO_Configuration(GPIOA,GPIO_Pin_7,GPIO_Mode_AF,GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_NOPULL); //MOSI

	GPIO_PinAFConfig(GPIOA,GPIO_PinSource4,GPIO_AF_SPI1);
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource5,GPIO_AF_SPI1);
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource6,GPIO_AF_SPI1);
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource7,GPIO_AF_SPI1);
	
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256; // 72000kHz/256=281kHz < 400kHz
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
	SPI_InitStructure.SPI_CRCPolynomial = 7;

	SPI_Init(SPI1, &SPI_InitStructure);
	SPI_CalculateCRC(SPI1, DISABLE);
	SPI_Cmd(SPI1, ENABLE);

	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
	{
	}
	SPI_I2S_ReceiveData(SPI1);

}

void USART_Configuration(USART_TypeDef* USARTx, uint32_t baudrate,uint16_t word_length, uint16_t stopbits, uint16_t parity,FunctionalState dma_mode)
{
	USART_InitTypeDef usart_init;
	NVIC_InitTypeDef nvic_init;
	DMA_InitTypeDef dma_init;
	DMA_Stream_TypeDef* dma_stream_receive;
	DMA_Stream_TypeDef* dma_stream_transmit;
	COMM_BUFFER *usart_transmit_buffer;
	COMM_BUFFER *usart_receive_buffer;
	uint32_t dma_channel_receive = 0x00000000;
	uint32_t dma_channel_transmit = 0x00000000;
	
	switch((uint32_t)USARTx)
	{
		case (uint32_t)USART1:
			//dma2 stream channel 2 : rx
			//dam2 stream channel 7 : tx
			if(dma_mode==ENABLE)
			{
				dma_stream_receive = DMA2_Stream2;
				dma_stream_transmit = DMA2_Stream7;
				dma_channel_receive = DMA_Channel_4;
				dma_channel_transmit = DMA_Channel_4;
				nvic_init.NVIC_IRQChannel = DMA2_Stream2_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
				nvic_init.NVIC_IRQChannel = DMA2_Stream7_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
			}
			GPIO_Configuration(GPIOA,GPIO_Pin_9,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_Configuration(GPIOA,GPIO_Pin_10,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1);
			GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1);
			usart_transmit_buffer = &usart1_transmit_buffer;
			usart_receive_buffer = &usart1_receive_buffer;
		break;
		case (uint32_t)USART2:
			//dma1 stream channel 5 : rx
			//dam1 stream channel 6 : tx
			if(dma_mode==ENABLE)
			{
				dma_stream_receive = DMA1_Stream5;
				dma_stream_transmit = DMA1_Stream6;
				dma_channel_receive = DMA_Channel_4;
				dma_channel_transmit = DMA_Channel_4;
				nvic_init.NVIC_IRQChannel = DMA1_Stream5_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
				nvic_init.NVIC_IRQChannel = DMA1_Stream6_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
			}
			GPIO_Configuration(GPIOA,GPIO_Pin_2,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_Configuration(GPIOA,GPIO_Pin_3,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_PinAFConfig(GPIOA,GPIO_PinSource2,GPIO_AF_USART2);
			GPIO_PinAFConfig(GPIOA,GPIO_PinSource3,GPIO_AF_USART2);
			usart_transmit_buffer = &usart2_transmit_buffer;
			usart_receive_buffer = &usart2_receive_buffer;
		break;
		case (uint32_t)USART3:
			//dma1 stream channel 1 : rx
			//dam1 stream channel 3 : tx
			if(dma_mode==ENABLE)
			{
				dma_stream_receive = DMA1_Stream1;
				dma_stream_transmit = DMA1_Stream3;
				dma_channel_receive = DMA_Channel_4;
				dma_channel_transmit = DMA_Channel_4;
				nvic_init.NVIC_IRQChannel = DMA1_Stream1_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
				nvic_init.NVIC_IRQChannel = DMA1_Stream3_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
			}
			GPIO_Configuration(GPIOB,GPIO_Pin_10,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_Configuration(GPIOB,GPIO_Pin_11,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_PinAFConfig(GPIOB,GPIO_PinSource10,GPIO_AF_USART3);
			GPIO_PinAFConfig(GPIOB,GPIO_PinSource11,GPIO_AF_USART3);
			usart_transmit_buffer = &usart3_transmit_buffer;
			usart_receive_buffer = &usart3_receive_buffer;
		break;
		case (uint32_t)UART4:
			//dma1 stream channel 1 : rx
			//dam1 stream channel 3 : tx
			if(dma_mode==ENABLE)
			{
				dma_stream_receive = DMA1_Stream2;
				dma_stream_transmit = DMA1_Stream4;
				dma_channel_receive = DMA_Channel_4;
				dma_channel_transmit = DMA_Channel_4;
				nvic_init.NVIC_IRQChannel = DMA1_Stream2_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
				nvic_init.NVIC_IRQChannel = DMA1_Stream4_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
			}
			GPIO_Configuration(GPIOC,GPIO_Pin_10,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_Configuration(GPIOC,GPIO_Pin_11,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_PinAFConfig(GPIOC,GPIO_PinSource10,GPIO_AF_UART4);
			GPIO_PinAFConfig(GPIOC,GPIO_PinSource11,GPIO_AF_UART4);
			usart_transmit_buffer = &uart4_transmit_buffer;
			usart_receive_buffer = &uart4_receive_buffer;
		break;
		case (uint32_t)UART5:
			//dma1 stream channel 1 : rx
			//dam1 stream channel 3 : tx
			if(dma_mode==ENABLE)
			{
				dma_stream_receive = DMA1_Stream0;
				dma_stream_transmit = DMA1_Stream7;
				dma_channel_receive = DMA_Channel_4;
				dma_channel_transmit = DMA_Channel_4;
				nvic_init.NVIC_IRQChannel = DMA1_Stream0_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
				nvic_init.NVIC_IRQChannel = DMA1_Stream7_IRQn;
				nvic_init.NVIC_IRQChannelCmd = ENABLE;
				nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
				nvic_init.NVIC_IRQChannelSubPriority = 1;
				NVIC_Init(&nvic_init);
			}
			GPIO_Configuration(GPIOC,GPIO_Pin_12,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_Configuration(GPIOD,GPIO_Pin_2,GPIO_Mode_AF, GPIO_Fast_Speed,GPIO_OType_PP,GPIO_PuPd_UP);
			GPIO_PinAFConfig(GPIOC,GPIO_PinSource12,GPIO_AF_UART5);
			GPIO_PinAFConfig(GPIOD,GPIO_PinSource2,GPIO_AF_UART5);
			usart_transmit_buffer = &uart5_transmit_buffer;
			usart_receive_buffer = &uart5_receive_buffer;
		break;
	}
	if(dma_mode==ENABLE)
	{
		DMA_DeInit(dma_stream_receive);
		dma_init.DMA_PeripheralBaseAddr = (uint32_t)&USARTx->DR;
		dma_init.DMA_Memory0BaseAddr = (uint32_t)usart_receive_buffer->buffer;
		dma_init.DMA_Channel = dma_channel_receive;
		dma_init.DMA_DIR = DMA_DIR_PeripheralToMemory;
		dma_init.DMA_BufferSize = COMM_BUFFERLENGTH;
		dma_init.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
		dma_init.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
		dma_init.DMA_MemoryInc = DMA_MemoryInc_Enable;
		dma_init.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
		dma_init.DMA_Mode = DMA_Mode_Normal;
		dma_init.DMA_Priority = DMA_Priority_VeryHigh;
		dma_init.DMA_MemoryBurst = DMA_MemoryBurst_Single;
		dma_init.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
		dma_init.DMA_FIFOMode = DMA_FIFOMode_Disable;
		dma_init.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
		DMA_Init(dma_stream_receive,&dma_init);
		
		memset((void*)&dma_init,0,sizeof(DMA_InitTypeDef));
		
		DMA_DeInit(dma_stream_transmit);
		dma_init.DMA_PeripheralBaseAddr = (uint32_t)&USARTx->DR;
		dma_init.DMA_Memory0BaseAddr = (uint32_t)usart_transmit_buffer->buffer;
		dma_init.DMA_Channel = dma_channel_transmit;
		dma_init.DMA_DIR = DMA_DIR_MemoryToPeripheral;
		dma_init.DMA_BufferSize = COMM_BUFFERLENGTH;
		dma_init.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
		dma_init.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
		dma_init.DMA_MemoryInc = DMA_MemoryInc_Enable;
		dma_init.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
		dma_init.DMA_Mode = DMA_Mode_Normal;
		dma_init.DMA_Priority = DMA_Priority_VeryHigh;
		dma_init.DMA_MemoryBurst = DMA_MemoryBurst_Single;
		dma_init.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
		dma_init.DMA_FIFOMode = DMA_FIFOMode_Disable;
		dma_init.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
		DMA_Init(dma_stream_transmit,&dma_init);
	}
	else
	{
		switch((uint32_t)USARTx)
		{
			case (uint32_t)USART1:
			nvic_init.NVIC_IRQChannel = USART1_IRQn;
			nvic_init.NVIC_IRQChannelCmd = ENABLE;
			nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
			nvic_init.NVIC_IRQChannelSubPriority = 1;
			break;
			case (uint32_t)USART2:
			nvic_init.NVIC_IRQChannel = USART2_IRQn;
			nvic_init.NVIC_IRQChannelCmd = ENABLE;
			nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
			nvic_init.NVIC_IRQChannelSubPriority = 2;
			break;
			case (uint32_t)USART3:
			nvic_init.NVIC_IRQChannel = USART3_IRQn;
			nvic_init.NVIC_IRQChannelCmd = ENABLE;
			nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
			nvic_init.NVIC_IRQChannelSubPriority = 3;
			break;
			case (uint32_t)UART4:
			nvic_init.NVIC_IRQChannel = UART4_IRQn;
			nvic_init.NVIC_IRQChannelCmd = ENABLE;
			nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
			nvic_init.NVIC_IRQChannelSubPriority = 4;
			break;
			case (uint32_t)UART5:
			nvic_init.NVIC_IRQChannel = UART5_IRQn;
			nvic_init.NVIC_IRQChannelCmd = ENABLE;
			nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
			nvic_init.NVIC_IRQChannelSubPriority = 5;
			break;
			
		}
		NVIC_Init(&nvic_init);
	}
	memset(usart_transmit_buffer,0,sizeof(COMM_BUFFER));
	memset(usart_receive_buffer,0,sizeof(COMM_BUFFER));

	usart_init.USART_BaudRate = baudrate;
	usart_init.USART_WordLength = word_length;
	usart_init.USART_StopBits = stopbits;
	usart_init.USART_Parity = parity;
	usart_init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	usart_init.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USARTx,&usart_init);
	if(baudrate>921600)
	{
		USART_OverSampling8Cmd(USARTx,ENABLE);
	}
	
	if(dma_mode == ENABLE)
	{
		DMA_ITConfig(dma_stream_transmit,DMA_IT_TC,ENABLE);
		DMA_ITConfig(dma_stream_receive,DMA_IT_TC,ENABLE);
		
		DMA_Cmd(dma_stream_receive,ENABLE);
		DMA_Cmd(dma_stream_transmit,ENABLE);
		USART_DMACmd(USARTx,USART_DMAReq_Tx | USART_DMAReq_Rx,ENABLE);
		
		USART_Cmd(USARTx, ENABLE);
		
	}
	else
	{
		USART_ITConfig(USARTx, USART_IT_RXNE,ENABLE);
		USART_Cmd(USARTx, ENABLE);
	}
  	
}

void USART_Transmit(USART_TypeDef* USARTx, uint8_t* transmit_buffer, uint32_t transmit_length)
{
	uint32_t i=0;
	DMA_Stream_TypeDef * dma_stream_transmit;
	COMM_BUFFER *usart_transmit_buffer;
	if((USARTx->CR3 & USART_DMAReq_Tx)!=0x00000000)
	{
		if((USARTx->SR & USART_FLAG_TC)!=0x00000000)
		{
			USARTx->SR &=~USART_FLAG_TC;
		}
		
		switch((uint32_t)USARTx)
		{
			case(uint32_t)USART1:
			dma_stream_transmit = DMA2_Stream7;
			usart_transmit_buffer = &usart1_transmit_buffer;
			break;
			case(uint32_t)USART2:
			dma_stream_transmit = DMA1_Stream6;
			usart_transmit_buffer = &usart2_transmit_buffer;
			break;
			case(uint32_t)USART3:
			dma_stream_transmit = DMA1_Stream3;
			usart_transmit_buffer = &usart3_transmit_buffer;
			break;
			case(uint32_t)UART4:
			dma_stream_transmit = DMA1_Stream4;
			usart_transmit_buffer = &uart4_transmit_buffer;
			break;
			case(uint32_t)UART5:
			dma_stream_transmit = DMA1_Stream7;
			usart_transmit_buffer = &uart5_transmit_buffer;
			break;
		}
		if(transmit_length<=COMM_BUFFERLENGTH)
		{
			memcpy(&usart_transmit_buffer->buffer[0],transmit_buffer,transmit_length);
		}
		else
		{
			memcpy(&usart_transmit_buffer->buffer[0],transmit_buffer,COMM_BUFFERLENGTH);
		}
		DMA_Cmd(dma_stream_transmit,DISABLE);
		dma_stream_transmit->NDTR = transmit_length;
		dma_stream_transmit->M0AR = (uint32_t)usart_transmit_buffer->buffer;
		DMA_Cmd(dma_stream_transmit,ENABLE);

	}
	else
	{
		for(i=0;i<transmit_length;i++)
		{
			USARTx->DR = (transmit_buffer[i] & (uint16_t)0x01ff);
			while(!(USARTx->SR & USART_FLAG_TXE))
			{
			}
		}
	}
}


//if err, return 0xffffffff
uint32_t USART_Receive(USART_TypeDef* USARTx, uint8_t* receive_buffer)
{
	DMA_Stream_TypeDef * dma_stream_receive;
	COMM_BUFFER *usart_receive_buffer;
	uint32_t received_length = 0x00000000;
	switch((uint32_t)USARTx)
	{
		case (uint32_t)USART1:
		dma_stream_receive = DMA2_Stream2;
		usart_receive_buffer = &usart1_receive_buffer;
		break;
		case (uint32_t)USART2:
		dma_stream_receive = DMA1_Stream5;
		usart_receive_buffer = &usart2_receive_buffer;
		break;
		case (uint32_t)USART3:
		dma_stream_receive = DMA1_Stream1;
		usart_receive_buffer = &usart3_receive_buffer;
		break;
		case (uint32_t)UART4:
		dma_stream_receive = DMA1_Stream2;
		usart_receive_buffer = &uart4_receive_buffer;
		break;
		case (uint32_t)UART5:
		dma_stream_receive = DMA1_Stream0;
		usart_receive_buffer = &uart5_receive_buffer;
		break;
		default:
		received_length = 0xffffffff;
		return received_length;
		break;
	}
	if((USARTx->CR3 & USART_DMAReq_Rx))
	{
		dma_stream_receive->CR &= ~(uint32_t)DMA_SxCR_EN;
		usart_receive_buffer->received_length = COMM_BUFFERLENGTH-dma_stream_receive->NDTR;
		if(usart_receive_buffer->received_length <= COMM_BUFFERLENGTH)
		{
			memcpy(receive_buffer,usart_receive_buffer->buffer,usart1_receive_buffer.received_length);
			dma_stream_receive->NDTR = COMM_BUFFERLENGTH;
		}
		else
		{
			dma_stream_receive->CR |= (uint32_t)DMA_SxCR_EN;
			received_length = 0xffffffff;
			return received_length;
		}
		dma_stream_receive->CR |= (uint32_t)DMA_SxCR_EN;
		received_length = usart_receive_buffer->received_length;
		usart_receive_buffer->received_length = 0;
	}
	else
	{
		if(usart_receive_buffer->received_length!=0)
		{
			memcpy(receive_buffer,usart_receive_buffer->buffer,usart_receive_buffer->received_length);
			received_length = usart_receive_buffer->received_length;
			usart_receive_buffer->received_length = 0;
		}
	}
	return received_length;
	
}

void Read_ADC(PVOID adc_data)
{
	uint32_t ADC_value[NUMBER_ADC_CHANNELS] = {0,};
	uint32_t length = NUMBER_ADC_CHANNELS;
	uint32_t *address = (uint32_t*)adc_data;
	while(length>0)
	{
		length=length-1;
		ADC_value[length] = adc_dma_buffer[length];
	}
	address[0] = ADC_value[0];
	address[1] = ADC_value[1];
	address[2] = ADC_value[2];
	address[3] = ADC_value[3];
	address[4] = ADC_value[4];
	address[5] = ADC_value[5];
	address[6] = ADC_value[6];	//Internal temperature sensor
	address[7] = ADC_value[7];	//V_REFINT
	
//	adc_data->adc_channel_1 = ADC_value[0];
//	adc_data->adc_channel_2 = ADC_value[1];
//	adc_data->adc_channel_3 = ADC_value[2];
//	adc_data->adc_channel_4 = ADC_value[3];
//	adc_data->adc_channel_5 = ADC_value[4];
//	adc_data->adc_channel_6 = ADC_value[5];
}


bool Link_USART_to_Printf(USART_TypeDef* USARTx)
{
	if(!(USARTx->CR3 & USART_DMAReq_Tx))
	{
		printf_usart = USARTx;
		return true;
	}
	else
	{
		return false;
	}
}
#ifdef PRINTF_SERIAL
int fputc(int ch, FILE* f)
{
	if(ch=='\n')
	{
		printf_usart->DR = ((uint16_t)'\r' & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
		printf_usart->DR = ((uint16_t)'\n' & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
	}
	else
	{
		printf_usart->DR = ((uint16_t)ch & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
	}
	return ch; 
}

int putchar(int ch)
{
	if(ch=='\n')
	{
		printf_usart->DR = ((uint16_t)'\r' & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
		printf_usart->DR = ((uint16_t)'\n' & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
	}
	else
	{
		printf_usart->DR = ((uint16_t)ch & (uint16_t)0x01ff);
		while(!(printf_usart->SR & USART_FLAG_TXE))
		{
		}
	}
	return ch; 
}
#endif


#pragma call_graph_root="interrupt"
void DMA2_Stream2_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF2 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA2->HISR;
	}
	else
	{
		tmpreg = DMA2->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF2)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF2&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA2->HIFCR = (uint32_t)(DMA_IT_TCIF2 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA2->LIFCR = (uint32_t)(DMA_IT_TCIF2 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		//
		DMA2_Stream2->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA2_Stream2->NDTR = COMM_BUFFERLENGTH;
		DMA2_Stream2->CR |= (uint32_t)DMA_SxCR_EN;
	}
}


#pragma call_graph_root="interrupt"
void DMA2_Stream7_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF7 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA2->HISR;
	}
	else
	{
		tmpreg = DMA2->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF7)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF7&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA2->HIFCR = (uint32_t)(DMA_IT_TCIF7 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA2->LIFCR = (uint32_t)(DMA_IT_TCIF7 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream5_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF5 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF5)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF5&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF5 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF5 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		DMA1_Stream5->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA1_Stream5->NDTR = COMM_BUFFERLENGTH;
		DMA1_Stream5->CR |= (uint32_t)DMA_SxCR_EN;
	}
//	if(DMA_GetFlagStatus(DMA1_Stream5,DMA_FLAG_TCIF5))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream5,DMA_IT_TCIF5);
//		DMA1_Stream5->CR &= ~(uint32_t)DMA_SxCR_EN;
//		DMA1_Stream5->NDTR = COMM_BUFFERLENGTH;
//		DMA1_Stream5->CR |= (uint32_t)DMA_SxCR_EN;
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream6_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF6 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF6)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF6&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF6 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF6 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
	}
	
//	if(DMA_GetFlagStatus(DMA1_Stream6,DMA_FLAG_TCIF6))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream6,DMA_IT_TCIF6);
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream1_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF1 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF1)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF1&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF1 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF1 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		DMA1_Stream1->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA1_Stream1->NDTR = COMM_BUFFERLENGTH;
		DMA1_Stream1->CR |= (uint32_t)DMA_SxCR_EN;
	}
//	if(DMA_GetFlagStatus(DMA1_Stream1,DMA_FLAG_TCIF1))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream1,DMA_IT_TCIF1);
//		DMA1_Stream1->CR &= ~(uint32_t)DMA_SxCR_EN;
//		DMA1_Stream1->NDTR = COMM_BUFFERLENGTH;
//		DMA1_Stream1->CR |= (uint32_t)DMA_SxCR_EN;
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream3_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF3 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF3)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF3&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF3 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF3 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
	}
//	if(DMA_GetFlagStatus(DMA1_Stream3,DMA_FLAG_TCIF3))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream3,DMA_IT_TCIF3);
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream2_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF2 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF2)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF2&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF2 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF2 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		DMA1_Stream2->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA1_Stream2->NDTR = COMM_BUFFERLENGTH;
		DMA1_Stream2->CR |= (uint32_t)DMA_SxCR_EN;
	}
//	if(DMA_GetFlagStatus(DMA1_Stream1,DMA_FLAG_TCIF1))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream1,DMA_IT_TCIF1);
//		DMA1_Stream1->CR &= ~(uint32_t)DMA_SxCR_EN;
//		DMA1_Stream1->NDTR = COMM_BUFFERLENGTH;
//		DMA1_Stream1->CR |= (uint32_t)DMA_SxCR_EN;
//	}
}

#pragma call_graph_root="interrupt"
void DMA1_Stream4_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF4 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF4)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF4&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF4 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF4 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
	}
//	if(DMA_GetFlagStatus(DMA1_Stream3,DMA_FLAG_TCIF3))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream3,DMA_IT_TCIF3);
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream0_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF0 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF0)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF0&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF0 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF0 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		DMA1_Stream0->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA1_Stream0->NDTR = COMM_BUFFERLENGTH;
		DMA1_Stream0->CR |= (uint32_t)DMA_SxCR_EN;
	}
//	if(DMA_GetFlagStatus(DMA1_Stream1,DMA_FLAG_TCIF1))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream1,DMA_IT_TCIF1);
//		DMA1_Stream1->CR &= ~(uint32_t)DMA_SxCR_EN;
//		DMA1_Stream1->NDTR = COMM_BUFFERLENGTH;
//		DMA1_Stream1->CR |= (uint32_t)DMA_SxCR_EN;
//	}
}


#pragma call_graph_root="interrupt"
void DMA1_Stream7_IRQHandler(void)
{
	uint32_t tmpreg = 0x00000000;
	if((DMA_FLAG_TCIF7 & 0x20000000) !=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
	{
		tmpreg = DMA1->HISR;
	}
	else
	{
		tmpreg = DMA1->LISR;
	}
	tmpreg &= 0x0F7D0F7D; //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
	if((tmpreg&DMA_FLAG_TCIF7)!=(uint32_t)RESET)
	{
		//DMA_ClearITPendingBit(DMA2_Stream2,DMA_IT_TCIF2);
		if((DMA_IT_TCIF7&0x20000000)!=(uint32_t)RESET) //0x20000000 = HIGH_ISR_MASK
		{
			DMA1->HIFCR = (uint32_t)(DMA_IT_TCIF7 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		else
		{
			DMA1->LIFCR = (uint32_t)(DMA_IT_TCIF7 & 0x0F7D0F7D); //RESERVED_MASK           (uint32_t)0x0F7D0F7D  
		}
		DMA1_Stream7->CR &= ~(uint32_t)DMA_SxCR_EN;
		DMA1_Stream7->NDTR = COMM_BUFFERLENGTH;
		DMA1_Stream7->CR |= (uint32_t)DMA_SxCR_EN;
	}
//	if(DMA_GetFlagStatus(DMA1_Stream1,DMA_FLAG_TCIF1))
//	{
//		DMA_ClearITPendingBit(DMA1_Stream1,DMA_IT_TCIF1);
//		DMA1_Stream1->CR &= ~(uint32_t)DMA_SxCR_EN;
//		DMA1_Stream1->NDTR = COMM_BUFFERLENGTH;
//		DMA1_Stream1->CR |= (uint32_t)DMA_SxCR_EN;
//	}
}



#pragma call_graph_root="interrupt"
void USART1_IRQHandler(void)
{
	uint32_t bitpos = 0x00000000;
	uint32_t itmask = 0x00000000;
	uint32_t usartreg = 0x00000000;
	usartreg = (((uint8_t)USART_IT_RXNE) >> 0x05);
	itmask = USART_IT_RXNE & 0x001f; //0x001f = USART interrupt mask
	itmask = (uint32_t)0x01 << itmask;
		switch(usartreg)
	{
		case 0x01:
		itmask &= USART1->CR1;
		break;
		case 0x02:
		itmask &= USART1->CR2;
		break;
		default:
		itmask &= USART1->CR3;
		break;
	}
	bitpos = USART_IT_RXNE >> 0x08;
	bitpos = (uint32_t)0x01 << bitpos;
	bitpos &= USART1->SR;
	if ((itmask != (uint16_t)RESET)&&(bitpos != (uint16_t)RESET))
	{
		usart1_receive_buffer.buffer[usart1_receive_buffer.received_length]=(uint16_t)(USART1->DR & (uint16_t)0x01FF);
		usart1_receive_buffer.received_length=(usart1_receive_buffer.received_length+1)%COMM_BUFFERLENGTH;
	}
	USART1->SR = (uint16_t)~USART_IT_RXNE;
}


#pragma call_graph_root="interrupt"
void USART2_IRQHandler(void)
{
	uint32_t bitpos = 0x00000000;
	uint32_t itmask = 0x00000000;
	uint32_t usartreg = 0x00000000;
	usartreg = (((uint8_t)USART_IT_RXNE) >> 0x05);
	itmask = USART_IT_RXNE & 0x001f; //0x001f = USART interrupt mask
	itmask = (uint32_t)0x01 << itmask;
		switch(usartreg)
	{
		case 0x01:
		itmask &= USART2->CR1;
		break;
		case 0x02:
		itmask &= USART2->CR2;
		break;
		default:
		itmask &= USART2->CR3;
		break;
	}
	bitpos = USART_IT_RXNE >> 0x08;
	bitpos = (uint32_t)0x01 << bitpos;
	bitpos &= USART2->SR;
	if ((itmask != (uint16_t)RESET)&&(bitpos != (uint16_t)RESET))
	{
		usart2_receive_buffer.buffer[usart2_receive_buffer.received_length]=(uint16_t)(USART2->DR & (uint16_t)0x01FF);
		usart2_receive_buffer.received_length=(usart2_receive_buffer.received_length+1)%COMM_BUFFERLENGTH;
	}
	USART2->SR = (uint16_t)~USART_IT_RXNE;
}


#pragma call_graph_root="interrupt"
void USART3_IRQHandler(void)
{
	uint32_t bitpos = 0x00000000;
	uint32_t itmask = 0x00000000;
	uint32_t usartreg = 0x00000000;
	usartreg = (((uint8_t)USART_IT_RXNE) >> 0x05);
	itmask = USART_IT_RXNE & 0x001f; //0x001f = USART interrupt mask
	itmask = (uint32_t)0x01 << itmask;
		switch(usartreg)
	{
		case 0x01:
		itmask &= USART3->CR1;
		break;
		case 0x02:
		itmask &= USART3->CR2;
		break;
		default:
		itmask &= USART3->CR3;
		break;
	}
	bitpos = USART_IT_RXNE >> 0x08;
	bitpos = (uint32_t)0x01 << bitpos;
	bitpos &= USART3->SR;
	if ((itmask != (uint16_t)RESET)&&(bitpos != (uint16_t)RESET))
	{
		usart3_receive_buffer.buffer[usart3_receive_buffer.received_length]=(uint16_t)(USART3->DR & (uint16_t)0x01FF);
		usart3_receive_buffer.received_length=(usart3_receive_buffer.received_length+1)%COMM_BUFFERLENGTH;
	}
	USART3->SR = (uint16_t)~USART_IT_RXNE;
}


#pragma call_graph_root="interrupt"
void UART4_IRQHandler(void)
{
	uint32_t bitpos = 0x00000000;
	uint32_t itmask = 0x00000000;
	uint32_t usartreg = 0x00000000;
	usartreg = (((uint8_t)USART_IT_RXNE) >> 0x05);
	itmask = USART_IT_RXNE & 0x001f; //0x001f = USART interrupt mask
	itmask = (uint32_t)0x01 << itmask;
		switch(usartreg)
	{
		case 0x01:
		itmask &= UART4->CR1;
		break;
		case 0x02:
		itmask &= UART4->CR2;
		break;
		default:
		itmask &= UART4->CR3;
		break;
	}
	bitpos = USART_IT_RXNE >> 0x08;
	bitpos = (uint32_t)0x01 << bitpos;
	bitpos &= UART4->SR;
	if ((itmask != (uint16_t)RESET)&&(bitpos != (uint16_t)RESET))
	{
		uart4_receive_buffer.buffer[uart4_receive_buffer.received_length]=(uint16_t)(UART4->DR & (uint16_t)0x01FF);
		uart4_receive_buffer.received_length=(uart4_receive_buffer.received_length+1)%COMM_BUFFERLENGTH;
	}
	UART4->SR = (uint16_t)~USART_IT_RXNE;
}


#pragma call_graph_root="interrupt"
void UART5_IRQHandler(void)
{
	uint32_t bitpos = 0x00000000;
	uint32_t itmask = 0x00000000;
	uint32_t usartreg = 0x00000000;
	usartreg = (((uint8_t)USART_IT_RXNE) >> 0x05);
	itmask = USART_IT_RXNE & 0x001f; //0x001f = USART interrupt mask
	itmask = (uint32_t)0x01 << itmask;
		switch(usartreg)
	{
		case 0x01:
		itmask &= UART5->CR1;
		break;
		case 0x02:
		itmask &= UART5->CR2;
		break;
		default:
		itmask &= UART5->CR3;
		break;
	}
	bitpos = USART_IT_RXNE >> 0x08;
	bitpos = (uint32_t)0x01 << bitpos;
	bitpos &= USART3->SR;
	if ((itmask != (uint16_t)RESET)&&(bitpos != (uint16_t)RESET))
	{
		uart5_receive_buffer.buffer[uart5_receive_buffer.received_length]=(uint16_t)(UART5->DR & (uint16_t)0x01FF);
		uart5_receive_buffer.received_length=(uart5_receive_buffer.received_length+1)%COMM_BUFFERLENGTH;
	}
	UART5->SR = (uint16_t)~USART_IT_RXNE;
}