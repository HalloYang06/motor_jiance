/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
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
#include "stdio.h"
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "adc.h"

/* USER CODE BEGIN 0 */
KalmanFilter_t voltage_kalman;
KalmanFilter_t current_kalman;
KalmanFilter_t power_kalman;
volatile float voltage_value_kalman = 0.0f;     // 卡尔曼滤波后的电压
volatile float current_value_kalman = 0.0f;     // 卡尔曼滤波后的电流
volatile float power_value_kalman = 0.0f;       // 卡尔曼滤波后的功率
/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* ADC1 init function */
void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_1CYCLE_5;
  hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_1CYCLE_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */
    /* ADC1 clock enable */
    __HAL_RCC_ADC_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**ADC1 GPIO Configuration
    PA0     ------> ADC1_IN0
    PA1     ------> ADC1_IN1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* ADC1 DMA Init */
    /* ADC1 Init */
    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Request = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(adcHandle,DMA_Handle,hdma_adc1);

  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)
{

  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC_CLK_DISABLE();

    /**ADC1 GPIO Configuration
    PA0     ------> ADC1_IN0
    PA1     ------> ADC1_IN1
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0|GPIO_PIN_1);

    /* ADC1 DMA DeInit */
    HAL_DMA_DeInit(adcHandle->DMA_Handle);
  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
void ADC_Start_DMA(void)
{

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma_buffer,DMA_BUFFER_SIZE ) != HAL_OK)
  {
    Error_Handler();
  }
}
void Kalman_Init(KalmanFilter_t *kf, float q, float r, float initial_value) {
  kf->q = q;
  kf->r = r;
  kf->x = initial_value;
  kf->last_x = initial_value;
  kf->p = 1.0f;  // 初始估计误差，可以设为1
  kf->k = 0;
}

// 卡尔曼滤波更新
float Kalman_Update(KalmanFilter_t *kf, float measurement) {
  // 预测阶段
  kf->x = kf->last_x;                    // 状态预测：假设系统没有变化
  kf->p = kf->p + kf->q;                 // 误差协方差预测

  // 更新阶段
  kf->k = kf->p / (kf->p + kf->r);       // 计算卡尔曼增益
  kf->x = kf->x + kf->k * (measurement - kf->x);  // 状态更新
  kf->p = (1 - kf->k) * kf->p;           // 误差协方差更新

  kf->last_x = kf->x;                    // 保存当前状态

  return kf->x;
}
float getVoltage(uint16_t PA0value) {
  float PA0_adc_voltage = 3.3*PA0value/4095;
  float voltage =(PA0_adc_voltage-error_PA02real-2.48)*20+error_sum;
  return voltage;
}

float getCurrent(uint16_t PA1value) {
  float PA1_adc_voltage = 3.3*PA1value/4095;
  float current=(PA1_adc_voltage-2.48-error_PA02real)*3/8;
  return current;
}

float getPower(float voltage,float current) {
  return voltage*current;
}
volatile uint8_t data_processing=0;
/**平均值滤波**/
void data_process2(void) {
  uint32_t voltage_sum = 0;
  uint32_t current_sum = 0;
  for (int i = 0; i < youxiao_num; i++) {
    voltage_sum+=voltage_buffer[i];
    current_sum+=current_buffer[i];
  }
  uint16_t voltage_average = voltage_sum/youxiao_num;
  uint16_t current_average = current_sum/youxiao_num;

  voltage_value=getVoltage(voltage_average);
  current_value=getCurrent(current_average);
  power_value=getPower(voltage_value,current_value);


  static uint8_t kalman_initialized = 0;
  if (!kalman_initialized) {
    voltage_kalman.x = voltage_value;
    voltage_kalman.last_x = voltage_value;
    current_kalman.x = current_value;
    current_kalman.last_x = current_value;
    power_kalman.x = power_value;
    power_kalman.last_x = power_value;
    kalman_initialized = 1;
  }

  voltage_value_kalman=Kalman_Update(&voltage_kalman,voltage_value);
  current_value_kalman=Kalman_Update(&current_kalman,current_value);
  power_value_kalman=Kalman_Update(&power_kalman,power_value);
}

void data_process1(uint16_t start_index,uint16_t end_index  ) {
  uint32_t voltage_sum = 0;
  uint32_t current_sum = 0;
  uint32_t grounp_num = 0;
  if (data_processing){return;}
  data_processing=1;
  for (int i = start_index; i < end_index; i+=2)
  {
    uint16_t temp_value = adc_dma_buffer[i];
    voltage_sum+=adc_dma_buffer[i];
    current_sum+=adc_dma_buffer[i+1];

    grounp_num++;
  }
  if (grounp_num >0) {
    voltage_buffer[buf_index]=voltage_sum/grounp_num;
    current_buffer[buf_index]=current_sum/grounp_num;
    buf_index++;
    if (!buffer_full && buf_index>=LVBO_SIZE) {
      buffer_full=1;
    }
    if (buf_index>=LVBO_SIZE) {
      buf_index=0;
    }
    if (buffer_full==0) {
      youxiao_num=buf_index;
    }
    else {
      youxiao_num=LVBO_SIZE;
    }

    if (buffer_full) {
      youxiao_num = LVBO_SIZE;
      data_process2();
    } else {
      youxiao_num = buf_index;
    }
    data_processing=0;
  }
}


/* USER CODE END 1 */
