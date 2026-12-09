/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim4;

extern TIM_HandleTypeDef htim5;

extern TIM_HandleTypeDef htim12;

/* USER CODE BEGIN Private defines */

/* PD12: TIM4_CH1 */
#define Servo_Trigger_TIM (&htim4)
#define Servo_Trigger_Channel TIM_CHANNEL_1

/* PD13: TIM4_CH2 */
#define Turn_Limit_TIM (&htim4)
#define Turn_Limit_Channel TIM_CHANNEL_2

/* PD14: TIM4_CH3 */
#define Servo_Turn_LeftFront_TIM (&htim4)
#define Servo_Turn_LeftFront_Channel TIM_CHANNEL_3

/* PD15: TIM4_CH4 */
#define Servo_Turn_LeftBack_TIM (&htim4)
#define Servo_Turn_LeftBack_Channel TIM_CHANNEL_4

/* PH10: TIM5_CH1 */
#define Servo_Turn_RightFront_TIM (&htim5)
#define Servo_Turn_RightFront_Channel TIM_CHANNEL_1

/* PH11: TIM5_CH2 */
#define Servo_Turn_RightBack_TIM (&htim5)
#define Servo_Turn_RightBack_Channel TIM_CHANNEL_2

/* USER CODE END Private defines */

void MX_TIM4_Init(void);
void MX_TIM5_Init(void);
void MX_TIM12_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */

