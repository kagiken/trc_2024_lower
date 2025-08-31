#ifndef MODULE_INIT_HPP
#define MODULE_INIT_HPP

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief すべてのモジュール（コントローラーおよびエンコーダ・オドメトリ）の初期化をまとめて行う関数
 */
void InitializeModules(void);

/**
 * @brief 割り込みを除くすべてのモジュール（エンコーダ・オドメトリ）の更新をまとめて行う関数
 */
void UpdateModules(void);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
#include "can_controller.hpp"
#include "ros_controller.hpp"
#include "motor.hpp"
#include "dc_motor.hpp"
#include "gpio_manager.hpp"
#include "odrive_stm_can.hpp"
#include "can_comm.hpp"
#include"robomaster_motor.hpp"
#include"robomaster_motor_group.hpp"
#include"incremental_encoder.hpp"
#include"steer_controller.hpp"
#include"uart_controller.hpp"
#include"odometry_calculator.hpp"

// #include "ssd1306.hpp"
extern volatile uint8_t last_rx_data7;

/* LED用グローバル変数 */
extern GpioManager* g_LED0;
extern GpioManager* g_LED1;
extern GpioManager* g_LED2;
extern GpioManager* g_LED3;
extern GpioManager* g_LED4;
extern GpioManager* g_LED5;
extern GpioManager* g_LED6;
extern GpioManager* g_LED7;

/* スイッチ用グローバル変数 */
extern GpioManager* g_SW0;
extern GpioManager* g_SW1;
extern GpioManager* g_SW2;
extern GpioManager* g_SW3;

/* AIR用グローバル関数 */
extern GpioManager* g_AIR0_0;
extern GpioManager* g_AIR0_1;
extern GpioManager* g_AIR1_0;
extern GpioManager* g_AIR1_1;
extern GpioManager* g_AIR2_0;
extern GpioManager* g_AIR2_1;
extern GpioManager* g_AIR2_2;
extern GpioManager* g_AIR2_3;

/* リミットスイッチ用グローバル変数 */
extern GpioManager* g_LIMIT_SW0;
extern GpioManager* g_LIMIT_SW1;

/* フォトインタラプタ用グローバル変数 */
extern GpioManager* g_PHOTO_INT0;
extern GpioManager* g_PHOTO_INT1;

/* コントローラー用グローバル変数 */
extern CanController*   g_can_controller;
extern RosController*   g_ros_controller;

/* Can送受信用グローバル変数 */
extern CanComm* g_can_comm;
extern CanComm* g_ros_comm;



/* モータ用グローバル変数 */
/* DCモータ（PWM出力） */
extern Motor* g_dcMotor0;
extern Motor* g_dcMotor1;
extern Motor* g_dcMotor2;
extern Motor* g_dcMotor3;
extern Motor* g_dcMotor4;
extern Motor* g_dcMotor5;
extern Motor* g_dcMotor6;
extern Motor* g_dcMotor7;
/* Robomaster用 */
extern RobomasterMotor* g_rmMotor0;
extern RobomasterMotor* g_rmMotor1;
extern RobomasterMotor* g_rmMotor2;
extern RobomasterMotor* g_rmMotor3;
extern RobomasterMotor* g_rmMotor4;
extern RobomasterMotor* g_rmMotor5;
extern RobomasterMotor* g_rmMotor6;
extern RobomasterMotor* g_rmMotor7;

extern RobomasterMotorGroup* g_robomasMotorGroup;

extern RobomasterMotor* g_rmMotor8;
extern RobomasterMotor* g_rmMotor9;
extern RobomasterMotor* g_rmMotor10;
extern RobomasterMotor* g_rmMotor11;
extern RobomasterMotor* g_rmMotor12;
extern RobomasterMotor* g_rmMotor13;
extern RobomasterMotor* g_rmMotor14;
extern RobomasterMotor* g_rmMotor15;

extern RobomasterMotorGroup* g_robomasMotorGroup2;


/* エンコーダ用グローバル変数 */
extern IncrementalEncoder* g_encoder0;
extern IncrementalEncoder* g_encoder1;
extern IncrementalEncoder* g_encoder2;
extern IncrementalEncoder* g_encoder3;
extern IncrementalEncoder* g_encoder4;

/* ステア用 */
extern SteerController* g_steer0;
extern SteerController* g_steer1;
extern SteerController* g_steer2;
extern SteerController* g_steer3;


/* Odrive用 */
extern ODriveCAN* g_odrive0;
extern ODriveCAN* g_odrive1;


extern OdometryCalculator* g_odometryCalc;


/* コントローラー用グローバル変数 */
extern UartController* g_uart_controller;
// extern CanController*   g_can_controller;
// extern RosController*   g_ros_controller;


#endif

#endif // MODULE_INIT_HPP
