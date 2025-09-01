/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "can.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_comm.hpp"
#include "odrive_stm_can.hpp"
#include "modules_init.hpp"
#include "robomaster_motor.hpp"
#include"robomaster_motor_group.hpp"
#include"incremental_encoder.hpp"
#include"dc_motor.hpp"
#include"math.h"
#include "stdio.h"
#include "stdarg.h"
#include "stdint.h"
#include "steer_controller.hpp"
#include"pid_velocity.hpp"
#include"uart_controller.hpp"
#include"BNO055.hpp"
#include"odometry_calculator.hpp"
#include"box.hpp"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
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
uint32_t ts = 0;
  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM12_Init();
  MX_TIM13_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_CAN2_Init();
  MX_CAN3_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  ControllerData ps3 = {0};
  ControllerData PcData = {0};
  double rad_0 = 0;
  double rad_1 = 0;
  double rad_2 = 0;
  double rad_3 = 0;
  g_LED0->Off();
  g_LED1->Off();
  g_LED2->Off();
  g_LED3->Off();
  g_LED4->Off();
  g_LED5->Off();
  g_LED6->Off();
  g_LED7->Off();
  bool init_flag0 = true;
  bool init_flag1 = true;
  bool init_flag2 = true;
  bool init_flag3 = true;
  bool reset_flag0 = false;
  bool reset_flag1 = false;
  bool reset_flag2 = false;
  bool reset_flag3 = false;
  double rotation0 = 0.0;
  double rotation1 = 0.0;
  double rotation2 = 0.0;
  double rotation3 = 0.0;;

  float x_velocity, y_velocity;
  float per;
  float yaw = 0;
  int box_flag = 0;
  VelocityPIDController pidoutput(0.5f, 0.1f, 0.02f, 0.01f);
  ThreeSteerOutput output0, output1, output2,output3;
  ArmController left_arm_controller(g_rmMotor6, g_rmMotor7);
  ArmController right_arm_controller(g_rmMotor4, g_rmMotor5);
  InitializeModules();

  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    if (HAL_GetTick() > ts + 10) {
      ts = HAL_GetTick();

      //update
      g_LED1 ->Toggle();
      UpdateModules();

      /*Uartコントローラー更新*/
      if( g_uart_controller != nullptr && g_uart_controller -> Update()){
        ps3 = g_uart_controller -> GetControllerData();
      }
      /*Canコントローラー更新*/
      if (g_can_controller != nullptr){
        ps3 = g_can_controller->GetControllerData();
      }
      /*ROSコントローラー更新*/
      if (g_ros_controller != nullptr && g_ros_controller->Update()){
        PcData = g_ros_controller->GetControllerData();
        g_LED5 ->Toggle();
        // printf("x: %f, y: %f, omega: %f, state: %d", PcData.x_velocity, PcData.y_velocity, PcData.angular_velocity, PcData.state);
      }


      /*ステア初期位置設定*/
      if(ps3.button_data.maru){
        reset_flag0 = true;
        reset_flag1 = true;
        reset_flag2 = true;
        reset_flag3 = true;
        PcData.x_velocity = 0.5f;
      }else{
        reset_flag0 = false;
        reset_flag1 = false;
        reset_flag2 = false;
        reset_flag3 = false;
      }


      /*~~~~~~~~~~~~~~ステア角関連~~~~~~~~~~~~~~*/

      /*磁気磁気エンコーダー*/
      g_can_comm->GetDecodedDoubleMessageById(0x000, rad_0);
      g_can_comm->GetDecodedDoubleMessageById(0x001, rad_1);
      g_can_comm->GetDecodedDoubleMessageById(0x002, rad_2);
      g_can_comm->GetDecodedDoubleMessageById(0x003, rad_3);

      /*ステア誤差補正（ステアを正面に向けるため）*/
      rotation0 = rad_0 - 1.12777;
      rotation1 = rad_1 - 1.75;
      rotation2 = rad_2 + 1.4055;
      rotation3 = rad_3 + 1.21111;

      /*回転しすぎ防止の為のフラグ*/
      // プログラム始まって1回目は必ず０度まで初期化、その後は５回転以上すると初期化
      init_flag0 = g_steer0->checkRotationInitFlag(rotation0);
      init_flag1 = g_steer1->checkRotationInitFlag(rotation1);
      init_flag2 = g_steer2->checkRotationInitFlag(rotation2);
      init_flag3 = g_steer3->checkRotationInitFlag(rotation3);
      
      /*~~~~~~~~~~~steerとwheelの計算、目標値入力別~~~~~~~~~~~~~*/

      /*PS3コントローラーでの操縦（ロボット座標）*/
      output0 = g_steer0->computeOutput(rotation0 * PI, g_encoder0->getVelocity(),init_flag0, ps3.x_velocity, ps3.y_velocity,ps3.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag0);
      output1 = g_steer1->computeOutput(rotation1 * PI, g_encoder1->getVelocity(),init_flag1, ps3.x_velocity, ps3.y_velocity,ps3.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag1);
      output2 = g_steer2->computeOutput(rotation2 * PI, g_encoder2->getVelocity(),init_flag2, ps3.x_velocity, ps3.y_velocity,ps3.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag2);
      output3 = g_steer3->computeOutput(rotation3 * PI, g_encoder3->getVelocity(),init_flag3, ps3.x_velocity, ps3.y_velocity,ps3.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag3);

      /*PCからのROS操縦*/
      // output0 = g_steer0->computeOutput(rotation0 * PI, g_encoder0->getVelocity(),init_flag0, PcData.x_velocity, PcData.y_velocity,PcData.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag0);
      // output1 = g_steer1->computeOutput(rotation1 * PI, g_encoder1->getVelocity(),init_flag1, PcData.x_velocity, PcData.y_velocity,PcData.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag1);
      // output2 = g_steer2->computeOutput(rotation2 * PI, g_encoder2->getVelocity(),init_flag2, PcData.x_velocity, PcData.y_velocity,PcData.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag2);
      // output3 = g_steer3->computeOutput(rotation3 * PI, g_encoder3->getVelocity(),init_flag3, PcData.x_velocity, PcData.y_velocity,PcData.angular_velocity, CoordinateSystem::ROBOT, yaw,reset_flag3);


      /*PS3コントローラーでの操縦（ワールド座標）*/
      // float theta = yaw;
      // float vx = -(ps3.x_velocity * cos(theta) + ps3.y_velocity * sin(theta));
      // float vy = -(-ps3.x_velocity * sin(theta) + ps3.y_velocity * cos(theta));
      // float vtheta = ps3.angular_velocity;

      // output0 = g_steer0->computeOutput(rotation0 * PI, g_encoder0->getVelocity(),init_flag0, vx, vy,vtheta*1.5, CoordinateSystem::ROBOT, yaw,reset_flag0);
      // output1 = g_steer1->computeOutput(rotation1 * PI, g_encoder1->getVelocity(),init_flag1, vx, vy,vtheta*1.5, CoordinateSystem::ROBOT, yaw,reset_flag1);
      // output2 = g_steer2->computeOutput(rotation2 * PI, g_encoder2->getVelocity(),init_flag2, vx, vy,vtheta*1.5, CoordinateSystem::ROBOT, yaw,reset_flag2);
      // output3 = g_steer3->computeOutput(rotation3 * PI, g_encoder3->getVelocity(),init_flag3, vx, vy,vtheta*1.5, CoordinateSystem::ROBOT, yaw,reset_flag3);


// 経路移動中のステア修正時にwheelが回ったままになって経路がずれるのを防止するために、init_flagがtrueのときはwheelを0にする
      if (init_flag0) {
          output0.wheel = 0.0f; 
      }
      if (init_flag1) {
          output1.wheel = 0.0f;
      }
      if (init_flag2) {
          output0.wheel = 0.0f; 
      }
      if (init_flag3) {
          output1.wheel = 0.0f;
      }


      /*~~~~~~~~~~~~~~出力関連~~~~~~~~~~~~~~~*/
      /*DCモーター出力（PWM）*/
      g_dcMotor0->SetOutput(output0.wheel);
      g_dcMotor1->SetOutput(output1.wheel);
      g_dcMotor2->SetOutput(output2.wheel);
      g_dcMotor3->SetOutput(output3.wheel);
      /*ロボマスモーター出力（PWM）*/
      g_rmMotor0->SetOutput(output0.steer);
      g_rmMotor1->SetOutput(output1.steer);
      g_rmMotor2->SetOutput(output2.steer);
      g_rmMotor3->SetOutput(output3.steer);


      /*~~~~~~~~~~~~~デバック管理~~~~~~~~~~~~~~*/
      /*LED関連メモ*/
      /*
      LED0点灯＿モジュールのInitialize完了で点灯
      LED1点滅＿メインループで点滅
      LED2点滅＿CAN受信割り込み(ROS,コントローラー)で点滅
      LED3点滅＿CAN受信割り込み(磁気エンコーダー)で点滅
      LED4点滅＿モジュールのUpdateで点滅
      LED5点滅＿ROSからのデータ受信で点滅
      */
    
      /*プリント*/
      // printf("0 = %d\t  1 = %d\t  2 = %d\t  3 = %d\t",(int)(rotation0 * 180),(int)(rotation1 * 180),(int)(rotation2 * 180),(int)(rotation3 * 180));
      // printf("init = %d, %d, %d, %d\t\n\r",(int)init_flag0,(int)init_flag1,(int)init_flag2,(int)init_flag3);
      // printf("steer = %d\t\r\n" , (int)(output0.steer));
      // printf("ts = %d\t" , (int)(ts));
      // printf("steer = %d, deg = %d\t\r\n" ,(int)(output0.steer),(int)(rotation0 * 180));
      // printf("encoder0 = %d \t" ,(int)(g_encoder0->getVelocity()*1000));
      // printf("encoder1 = %d \t" ,(int)(g_encoder1->getVelocity()*1000));
      // printf("encoder2 = %d \t" ,(int)(g_encoder2->getVelocity()*1000));
      // printf("encoder3 = %d \t\r\n" ,(int)(g_encoder3->getVelocity()*1000));
      printf("x: %d, y: %d, omega: %d\t\r\n",(int) (ps3.x_velocity*100), (int)(ps3.y_velocity*100), (int)(ps3.angular_velocity*100));
      // printf("%d\t\r\n",(int) (ps3.angular_velocity));
    
    
  }
  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void){
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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

#ifdef  USE_FULL_ASSERT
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
