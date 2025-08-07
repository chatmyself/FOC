#include "foc.h"
#include "pid.h"
#include "VOFA.h"
#include "usart.h"
char RxBuff[Rxbuff_Size];  
uint8_t RxBuffer;			   
uint8_t Rx_Cnt = 0;	

float JustFloat_Send[9];
uint8_t JustFloat_Send_Data[40] = {0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0x80,0x7F};

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	UNUSED(huart);
	if(Rx_Cnt >= 255)
	{
		Rx_Cnt = 0;
		memset(RxBuff,0x00,sizeof(RxBuff));
		HAL_UART_Transmit(&huart1, (uint8_t *)"????", 10,0xFFFF); 	        
	}
	else
	{
		RxBuff[Rx_Cnt++] = RxBuffer;
	}
	HAL_UART_Receive_IT(&huart1, (uint8_t *)&RxBuffer, 1);
}


void VOFA_Message_Send(void)
{
	JustFloat_Send[0] = Iq;
	JustFloat_Send[1] = Id;
	JustFloat_Send[2] = Iq_ref;
	JustFloat_Send[3] = Vq;
	JustFloat_Send[4] = Vd;
	JustFloat_Send[5] = pos_ref;
	JustFloat_Send[6] = xian_vel_filt;
	JustFloat_Send[7] = total_angle;
	JustFloat_Send[8] = encoder_offset;
	memcpy(JustFloat_Send_Data, (uint8_t *)&JustFloat_Send, sizeof(JustFloat_Send));
	HAL_UART_Transmit_DMA(&huart1,(uint8_t *)JustFloat_Send_Data,10*4);
}