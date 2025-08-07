#include "ABZ.h"
#include "stdio.h"

int First_z = 0;
float encode;
float encoder_offset;


float Read_Encode(void)
{
    // Read the encoder value from the TIM3 counter register
    return __HAL_TIM_GET_COUNTER(&htim3);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_8) // Assuming GPIO_PIN_8 is the pin connected to the encoder
    {
        Set_Encoder_Zero();
        //printf("Encoder zero point set\r\n");
        //VOFA_Message_Send();
        //HAL_GPIO_WritePin(GPIOA,GPIO_PIN_15, GPIO_PIN_SET); // Set PA15 high to indicate zero point set
    }
}

void encode_start(void)
{
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
}

void Set_Encoder_Zero()
{
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    First_z = 1;
}

float CalSensorAngle(void)
{
    encode = Read_Encode();

    //float corrected_counts = encode - encoder_offset;
	
	  float corrected_counts = encode - 3592;

    float mechanical_angle_rad = (corrected_counts / 4000.0f) * 360.0f ;

    return mechanical_angle_rad;
}