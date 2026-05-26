/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "stdio.h"
#include <math.h>  //
#include <stdlib.h>
/* USER CODE END 0 */

UART_HandleTypeDef huart1;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PB6     ------> USART1_TX
    PB7     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF0_USART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PB6     ------> USART1_TX
    PB7     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6|GPIO_PIN_7);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
uint8_t cal_checknum(Data_t data) {
  uint8_t checknum = 0;
  checknum = data.header + data.voltage + data.current + data.power;
  checknum = checknum & 0xFF;
  return checknum;
}

/**
 * @brief  校正电流值,将采样值转换为实际电流值
 * @param  raw_current: 串口采样得到的原始电流值
 * @retval 校正后的实际电流值
 * @note   拟合公式: y = 0.253*x + 0.082 (线性拟合)
 */
float calibrate_current(float raw_current) {
  // 线性拟合校正: y = 0.253 * x + 0.082
  float calibrated = 0.253f * raw_current + 0.082f;
  return calibrated;
}
float calibrate_volatge(float raw_current) {
  float calibrated = raw_current+(9-raw_current)*2/15;
  return calibrated;
}

void send_data(Data_t data) {

  if (!uart_tx_done) {
    return;
  }


  extern uint8_t buffer_full;
  if (!buffer_full) {
    return;
  }

  //  验证数据有效性
  if (!isfinite(voltage_value_kalman) ||
      !isfinite(current_value_kalman) ||
      !isfinite(power_value_kalman)) {
    return;
  }

  // 取绝对值并按照协议要求转换
  float abs_voltage = fabsf(calibrate_volatge(voltage_value_kalman))-0.2;
  float abs_current = fabsf(calibrate_current(current_value_kalman))-0.01;
  float abs_power = fabsf(power_value_kalman);


  uint8_t data1 = (uint8_t)(abs_voltage * 10);
  uint8_t data2 = (uint8_t)(abs_current * 100);
  uint8_t data3 = (uint8_t)(abs_power * 100);

  data.header = 0x55;
  data.voltage = data1;
  data.current = data2;
  data.power = data3;
  data.checksum = cal_checknum(data);

  // 发送二进制协议数据
  static uint8_t buffer[10];
  static uint8_t tx_buffer[5];
  tx_buffer[0] = data.header;
  tx_buffer[1] = data.voltage;
  tx_buffer[2] = data.current;
  tx_buffer[3] = data.power;
  tx_buffer[4] = data.checksum;

  uart_tx_done = 0;  // 标记为正在发送
  HAL_UART_Transmit_IT(&huart1, tx_buffer, 5);
  /*int len =sprintf(buffer,"data1:%.1f,data2:%.2f,data3:%.2f",abs_voltage,abs_current,abs_power);
  HAL_UART_Transmit_IT(&huart1, buffer, 5);*/
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if(huart->Instance == USART1) {
    uint32_t errors = huart->ErrorCode;

    // 噪声错误处理 (STM32G0)
    if(errors & HAL_UART_ERROR_NE) {
      volatile uint32_t tmp = huart->Instance->RDR; // 读取RDR寄存器
      (void)tmp;
      __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_NEF); // 清除噪声错误标志
    }

    // 帧错误处理
    if(errors & HAL_UART_ERROR_FE) {
      volatile uint32_t tmp = huart->Instance->RDR;
      (void)tmp;
      __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_FEF); // 清除帧错误标志
    }

    // 奇偶校验错误处理
    if(errors & HAL_UART_ERROR_PE) {
      volatile uint32_t tmp = huart->Instance->RDR;
      (void)tmp;
      __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_PEF); // 清除奇偶错误标志
    }

    // 溢出错误处理
    if(errors & HAL_UART_ERROR_ORE) {
      __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF); // 清除溢出错误标志
    }

    // 重置错误代码
    huart->ErrorCode = HAL_UART_ERROR_NONE;


  }
}

/* USER CODE END 1 */
