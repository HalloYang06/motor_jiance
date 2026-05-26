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
#include "stm32g0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
extern  ADC_HandleTypeDef hadc1;
extern  DMA_HandleTypeDef hdma_adc1;
extern  UART_HandleTypeDef huart1;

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
  /*串口数据包*/
typedef struct {
  uint8_t header;
  float voltage;
  float current;
  float power;
  uint8_t checksum;
}Data_t;
  typedef struct {
    float q;        // 过程噪声协方差 - 系统不确定性
    float r;        // 测量噪声协方差 - 传感器噪声
    float x;        // 最优估计值（滤波后的值）
    float p;        // 估计误差协方差
    float k;        // 卡尔曼增益
    float last_x;   // 上一次的最优估计值
  } KalmanFilter_t;

extern uint8_t uart_tx_done;
extern volatile float voltage_value ;
extern volatile float current_value ;
extern volatile float power_value ;

extern volatile float voltage_value_kalman;

extern volatile float current_value_kalman;

extern volatile float  power_value_kalman;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define DMA_BUFFER_SIZE 512u
#define LVBO_SIZE 32
#define error_sum 0.0f    //这个值加在计算完后的输出电压值（已废弃，包含在error_PA02real中）
#define error_PA02real 0.143f   // PA0采样偏移校准值（基于4-9V测试平均值）
extern volatile uint16_t adc_dma_buffer[DMA_BUFFER_SIZE];
extern volatile uint8_t dma_half_flag ;
extern volatile uint8_t dma_clt_flag ;


extern uint16_t voltage_buffer[LVBO_SIZE];
extern uint16_t current_buffer[LVBO_SIZE];
extern uint8_t buf_index;
extern uint8_t youxiao_num;
extern uint8_t buffer_full;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
