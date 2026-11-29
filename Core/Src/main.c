/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "math.h"
#include "stdlib.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct{
  CAN_HandleTypeDef* CAN_handle;
  CAN_TxHeaderTypeDef txconf;
  uint32_t tx_id;
  uint32_t tx_mailbox;
  uint8_t tx_buf[8];
  uint8_t rx_buf[8];
  uint32_t rx_id;
  uint32_t rx_len;
}CANInstance;
CANInstance motor1;
typedef struct{
  //原始数据
  uint16_t ecd;
  uint16_t speed_rpm;
  uint16_t real_current;
  uint8_t temperature;
  //处理后的数据
  int16_t real_current_handle;
  float speed_aps;
  uint16_t last_ecd;
  float angle_single_rount;
  float total_angle;
  int32_t total_round;
}DJI_Motor_Measure_s;
DJI_Motor_Measure_s motor1_measured;
float t=0.0f;
int16_t current;
float current_fittler=0.0f;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
void MotorDataRead(void){
  motor1_measured.ecd=(uint16_t)motor1.rx_buf[0]<<8|(uint16_t)motor1.rx_buf[1];
  motor1_measured.speed_rpm=(uint16_t)motor1.rx_buf[2]<<8|(uint16_t)motor1.rx_buf[3];
  motor1_measured.real_current=(uint16_t)motor1.rx_buf[4]<<8|(uint16_t)motor1.rx_buf[5];
  motor1_measured.temperature=(uint16_t)motor1.rx_buf[6];
}
static void CANFIFOxCallback(CAN_HandleTypeDef* _hcan,uint32_t fifox){
  static CAN_RxHeaderTypeDef rxconf;
  static uint8_t ecd_inited=0;
  uint8_t can_rx_buff[8];
  while(HAL_CAN_GetRxFifoFillLevel(_hcan,fifox)){
    HAL_CAN_GetRxMessage(_hcan,fifox,&rxconf,can_rx_buff);
    if(_hcan==motor1.CAN_handle&&rxconf.StdId==motor1.rx_id){
      motor1.rx_len=rxconf.DLC;
      memcpy(motor1.rx_buf,can_rx_buff,motor1.rx_len);
      motor1_measured.last_ecd=motor1_measured.ecd;
      MotorDataRead();
      motor1_measured.angle_single_rount=360.0f/8192.0f*(float)motor1_measured.ecd;
      motor1_measured.speed_aps=(1.0f-0.85f)*motor1_measured.speed_aps+0.85f*(360.0f/60.0f)*(float)motor1_measured.speed_rpm;
      motor1_measured.real_current_handle=(1.0f-current_fittler)*motor1_measured.real_current_handle+current_fittler*(float)motor1_measured.real_current;
      if(ecd_inited==0){
        ecd_inited=1;
      }
      else if(motor1_measured.ecd-motor1_measured.last_ecd>4096){
        motor1_measured.total_round--;
      }
      else if(motor1_measured.ecd-motor1_measured.last_ecd<-4096){
        motor1_measured.total_round++;
      }
      motor1_measured.total_angle=motor1_measured.total_round*360.0f+motor1_measured.angle_single_rount;
    }
  }
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan){
  CANFIFOxCallback(hcan,CAN_FILTER_FIFO0);
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan){
  CANFIFOxCallback(hcan,CAN_FILTER_FIFO1);
}
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define PI 3.14159265358979f
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO1_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_OVERRUN);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO1_OVERRUN);

  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO1_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_OVERRUN);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO1_OVERRUN);

  motor1.txconf.StdId=0x200;
  motor1.txconf.IDE=CAN_ID_STD;
  motor1.txconf.RTR=CAN_RTR_DATA;
  motor1.txconf.DLC=8;
  motor1.CAN_handle=&hcan1;
  motor1.tx_id=motor1.txconf.StdId;
  motor1.rx_id=motor1.tx_id+1;

  CAN_FilterTypeDef can_filter_conf;
  static uint8_t can1_filter_idx=0,can2_filter_idx=14;
  can_filter_conf.FilterMode=CAN_FILTERMODE_IDLIST;
  can_filter_conf.FilterScale=CAN_FILTERSCALE_16BIT;
  can_filter_conf.FilterFIFOAssignment=(motor1.tx_id&1)?CAN_RX_FIFO0:CAN_RX_FIFO1;
  can_filter_conf.SlaveStartFilterBank=14;

  can_filter_conf.FilterIdLow=motor1.rx_id<<5;
  can_filter_conf.FilterMaskIdLow=motor1.rx_id<<5;
  can_filter_conf.FilterIdHigh=motor1.rx_id<<5;
  can_filter_conf.FilterMaskIdHigh=motor1.rx_id<<5;

  can_filter_conf.FilterBank=motor1.CAN_handle==&hcan1?(can1_filter_idx++):(can2_filter_idx++);
  can_filter_conf.FilterActivation=CAN_FILTER_ENABLE;
  if(HAL_CAN_ConfigFilter(motor1.CAN_handle,&can_filter_conf)!=HAL_OK){
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    current=(int16_t)(1000*sin(t*PI));
    t+=0.02f;
    if(HAL_CAN_GetTxMailboxesFreeLevel(motor1.CAN_handle)==0){

    }
    else{
      motor1.tx_buf[0]=(uint8_t)(current>>8);
      motor1.tx_buf[1]=(uint8_t)(current&0x00FF);
      motor1.tx_buf[2]=0;
      motor1.tx_buf[3]=0;
      motor1.tx_buf[4]=0;
      motor1.tx_buf[5]=0;
      motor1.tx_buf[6]=0;
      motor1.tx_buf[7]=0;
      if(HAL_CAN_AddTxMessage(motor1.CAN_handle,&motor1.txconf,motor1.rx_buf,&motor1.tx_mailbox)!=HAL_OK){

      }
    HAL_Delay(20);
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
