/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc.h"
#include "tim.h"
#include "gpio.h"

#include "string.h"
#include "math.h"

#include "trans.h"

#include "position_pid.h"
#include "pid.h"
#include "foc.h"
#include "ABZ.h"
#include "VOFA.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define KEY3_Pin GPIO_PIN_13
#define KEY3_GPIO_Port GPIOC
#define KEY1_Pin GPIO_PIN_0
#define KEY1_GPIO_Port GPIOA
#define U__Pin GPIO_PIN_13
#define U__GPIO_Port GPIOB
#define V__Pin GPIO_PIN_14
#define V__GPIO_Port GPIOB
#define W__Pin GPIO_PIN_15
#define W__GPIO_Port GPIOB
#define KEY2_Pin GPIO_PIN_2
#define KEY2_GPIO_Port GPIOG
#define KEY4_Pin GPIO_PIN_3
#define KEY4_GPIO_Port GPIOG
#define KEY5_Pin GPIO_PIN_4
#define KEY5_GPIO_Port GPIOG
#define EncoderZ_Pin GPIO_PIN_8
#define EncoderZ_GPIO_Port GPIOC
#define EncoderZ_EXTI_IRQn EXTI9_5_IRQn
#define U_A8_Pin GPIO_PIN_8
#define U_A8_GPIO_Port GPIOA
#define V_A9_Pin GPIO_PIN_9
#define V_A9_GPIO_Port GPIOA
#define W_A10_Pin GPIO_PIN_10
#define W_A10_GPIO_Port GPIOA
#define SD_Pin GPIO_PIN_12
#define SD_GPIO_Port GPIOG

/* USER CODE BEGIN Private defines */
#define ADC_12BIT (4096.0f)
#define ADC_REF (3.3f)
#define OPAMP_AU (20.0f)
#define CURRENT_RS (0.02f)

#define Pole_pair 4.0f;

#define GI_D_FREQUENCY (20000.0f)
#define GI_D_KP (0.1f)//1.0f Drag_IF_Mode
#define GI_D_KI (0.1f)//24.0f  Drag_IF_Mode
#define GI_D_KD (0.0f)
#define GI_D_KIS (20.0f)
#define GI_D_RANGE (12.0f)

#define GI_Q_FREQUENCY (20000.0f)
#define GI_Q_KP (0.1f)//1.0f Drag_IF_Mode
#define GI_Q_KI (0.1f)//24.0f  Drag_IF_Mode
#define GI_Q_KD (0.0f)
#define GI_Q_KIS (20.0f)
#define GI_Q_RANGE (12.0f)

#define GVEL_FREQUENCY (4000.0f)
#define GVEL_KP (0.01f)
#define GVEL_KI (0.05f)
#define GVEL_KD (0.0f)
#define GVEL_KIS (0.0f)
#define GVEL_RANGE (6.0f)

#define GPOS_FREQUENCY (2500.0f)
#define GPOS_KP (10.0f)	
#define GPOS_KI (0.00f)
#define GPOS_KD (0.0f)
#define GPOS_KIS (0.0f)

#define GPOS_RANGE (300.0f)

#define fmax3(a, b, c) fmaxf(a, fmaxf(b, c))
#define fmin3(a, b, c) fminf(a, fminf(b, c))

extern Pid_Controller_t GI_D,GI_Q,GVEL,GPOS;
extern volatile float Ia, Ib, Ic;
extern volatile float watchangle;
extern 	volatile float Iq_kp, Iq_ki, Id_kp, Id_ki;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
