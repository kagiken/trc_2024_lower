#include "modules_init.hpp"
#include "usart.h"
#include "can.h"
#include "tim.h"
#include "stm32f7xx_hal.h"
#include"robomaster_motor.hpp"
#include"robomaster_motor_group.hpp"
#include"dc_motor.hpp"
#include"incremental_encoder.hpp"
#include"steer_controller.hpp"
#include"uart_controller.hpp"
#include "ros_controller.hpp"
#include"BNO055.hpp"
#include <cstdio>
#include"odometry_calculator.hpp"
#include"box.hpp"

volatile uint8_t last_rx_data7;

/*~~~~~~~~~~~~~~エンコーダー、センサー、アクチュエーター関連設定~~~~~~~~~~~~~~~~~*/

/* LED関連 */
static GpioManager LED0(LED0_GPIO_Port, LED0_Pin);
static GpioManager LED1(LED1_GPIO_Port, LED1_Pin);
static GpioManager LED2(LED2_GPIO_Port, LED2_Pin);
static GpioManager LED3(LED3_GPIO_Port, LED3_Pin);
static GpioManager LED4(LED4_GPIO_Port, LED4_Pin);
static GpioManager LED5(LED5_GPIO_Port, LED5_Pin);
static GpioManager LED6(LED6_GPIO_Port, LED6_Pin);
static GpioManager LED7(LED7_GPIO_Port, LED7_Pin);
GpioManager* g_LED0 = &LED0;
GpioManager* g_LED1 = &LED1;
GpioManager* g_LED2 = &LED2;
GpioManager* g_LED3 = &LED3;
GpioManager* g_LED4 = &LED4;
GpioManager* g_LED5 = &LED5;
GpioManager* g_LED6 = &LED6;
GpioManager* g_LED7 = &LED7;

/* スイッチ関連 */
static GpioManager SW0(SW0_GPIO_Port, SW0_Pin);
static GpioManager SW1(SW1_GPIO_Port, SW1_Pin);
static GpioManager SW2(SW2_GPIO_Port, SW2_Pin);
static GpioManager SW3(SW3_GPIO_Port, SW3_Pin);
GpioManager* g_SW0 = &SW0;
GpioManager* g_SW1 = &SW1;
GpioManager* g_SW2 = &SW2;
GpioManager* g_SW3 = &SW3;

/* Air関連 */
static GpioManager AIR0_0(AIR0_0_GPIO_Port, AIR0_0_Pin);
static GpioManager AIR0_1(AIR0_1_GPIO_Port, AIR0_1_Pin);
static GpioManager AIR1_0(AIR1_0_GPIO_Port, AIR1_0_Pin);
static GpioManager AIR1_1(AIR1_1_GPIO_Port, AIR1_1_Pin);
static GpioManager AIR2_0(AIR2_0_GPIO_Port, AIR2_0_Pin);
static GpioManager AIR2_1(AIR2_1_GPIO_Port, AIR2_1_Pin);
GpioManager* g_AIR0_0 = &AIR0_0;
GpioManager* g_AIR0_1 = &AIR0_1;
GpioManager* g_AIR1_0 = &AIR1_0;
GpioManager* g_AIR1_1 = &AIR1_1;
// GpioManager* g_AIR2_0 = &AIR2_0;
// GpioManager* g_AIR2_1 = &AIR2_1;

// /* リミットスイッチ */
// static GpioManager LIMIT_SW0(LIMIT_SW0_GPIO_Port, LIMIT_SW0_Pin);
// GpioManager* g_LIMIT_SW0 = &LIMIT_SW0;
// static GpioManager LIMIT_SW1(LIMIT_SW1_GPIO_Port, LIMIT_SW1_Pin);
// GpioManager* g_LIMIT_SW1 = &LIMIT_SW1;

// /* フォトインタラプタ */
// static GpioManager PHOTO_INT0(PHOTO0_GPIO_Port, PHOTO0_Pin, true);
// static GpioManager PHOTO_INT1(PHOTO1_GPIO_Port, PHOTO1_Pin, true);
// GpioManager* g_PHOTO_INT0 = &PHOTO_INT0;
// GpioManager* g_PHOTO_INT1 = &PHOTO_INT1;


static IncrementalEncoder encoder0(&htim2, 0.055f, 4.0f, 2.1333f, 2048.0f,true);//odometryの時はマイナスかける
static IncrementalEncoder encoder1(&htim1, 0.055f, 4.0f, 2.1333f, 2048.0f);
static IncrementalEncoder encoder2(&htim8, 0.055f, 4.0f, 2.1333f, 2048.0f);
static IncrementalEncoder encoder3(&htim3, 0.055f, 4.0f, 2.1333f, 2048.0f);
static IncrementalEncoder encoder4(&htim4, 0.055f, 4.0f, 2.1333f, 2048.0f,true);
IncrementalEncoder* g_encoder0 = &encoder0;
IncrementalEncoder* g_encoder1 = &encoder1;
IncrementalEncoder* g_encoder2 = &encoder2;
IncrementalEncoder* g_encoder3 = &encoder3;
IncrementalEncoder* g_encoder4 = &encoder4;

/* オドメトリー計算用の接地エンコーダー*/
// static OdometryCalculator odometryCalc(&encoder0, &encoder1, 1.0f, 1.0f);
// OdometryCalculator* g_odometryCalc = &odometryCalc;
// static void InitializeOdometry() {
//     odometryCalc.Init();
// }


/* モータ関連のグローバル変数 */
/* DCモータ：PWM 出力を担当 */
static DCMotor dcMotor0(&htim5, TIM_CHANNEL_1, MOTOR0_0_GPIO_Port, MOTOR0_0_Pin, MOTOR0_1_GPIO_Port, MOTOR0_1_Pin, {3.0f, 1.0f, 0.0f, -100.0f, 100.0f},true);  // 奥側左のモータ
static DCMotor dcMotor1(&htim5, TIM_CHANNEL_2, MOTOR1_0_GPIO_Port, MOTOR1_0_Pin, MOTOR1_1_GPIO_Port, MOTOR1_1_Pin, {3.0f, 1.0f, 0.0f, -100.0f, 100.0f}, true); // 手前左側のモータ
static DCMotor dcMotor2(&htim5, TIM_CHANNEL_3, MOTOR2_0_GPIO_Port, MOTOR2_0_Pin, MOTOR2_1_GPIO_Port, MOTOR2_1_Pin, {3.0f, 1.0f, 0.0f, -100.0f, 100.0f}); // 奥側右のモータ
static DCMotor dcMotor3(&htim5, TIM_CHANNEL_4, MOTOR3_0_GPIO_Port, MOTOR3_0_Pin, MOTOR3_1_GPIO_Port, MOTOR3_1_Pin, {3.0f, 1.0f, 0.0f, -100.0f, 100.0f}); // 手前右側のモータ

Motor* g_dcMotor0 = &dcMotor0;
Motor* g_dcMotor1 = &dcMotor1;
Motor* g_dcMotor2 = &dcMotor2;
Motor* g_dcMotor3 = &dcMotor3;

/* RoboMasterモータ：ID等の設定 */
static RobomasterMotor rmMotor0(0, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.035f,0.001f,0.00f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor1(1, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.31f,0.09f,0.08f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor2(2, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.035f,0.001f,0.00f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor3(3, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.31f,0.09f,0.08f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor4(4, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor5(5, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor6(6, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor7(7, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
RobomasterMotor* g_rmMotor0 = &rmMotor0;
RobomasterMotor* g_rmMotor1 = &rmMotor1;
RobomasterMotor* g_rmMotor2 = &rmMotor2;
RobomasterMotor* g_rmMotor3 = &rmMotor3;
RobomasterMotor* g_rmMotor4 = &rmMotor4;
RobomasterMotor* g_rmMotor5 = &rmMotor5;
RobomasterMotor* g_rmMotor6 = &rmMotor6;
RobomasterMotor* g_rmMotor7 = &rmMotor7;
static std::array<RobomasterMotor*, 8> rmMotorsPtrs = {
    g_rmMotor0, g_rmMotor1, g_rmMotor2, g_rmMotor3,
    g_rmMotor4, g_rmMotor5, g_rmMotor6, g_rmMotor7
};

static RobomasterMotorGroup rmMotorGroup(&hcan2, rmMotorsPtrs);
RobomasterMotorGroup* g_robomasMotorGroup = &rmMotorGroup;


static RobomasterMotor rmMotor8(0, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.035f,0.001f,0.00f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor9(1, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.31f,0.09f,0.08f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor10(2, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.035f,0.001f,0.00f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor11(3, (3591.0 / 187.0) * (43.0 / 51.0), 0.127f, {30.0f,5.0f,0.01f,-100.0f,100.0f}, {0.31f,0.09f,0.08f,-100.0f,100.0f},0.01f,true);
static RobomasterMotor rmMotor12(4, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor13(5, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor14(6, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
static RobomasterMotor rmMotor15(7, (3591.0 / 187.0) / 1.28125f, 0.1016f, {20.0f,20.0f,0.05f,-100.0f,100.0f}, {2.0f,0.2f,0.1f,-100.0f,100.0f},0.01f);
RobomasterMotor* g_rmMotor8 = &rmMotor8;
RobomasterMotor* g_rmMotor9 = &rmMotor9;
RobomasterMotor* g_rmMotor10 = &rmMotor10;
RobomasterMotor* g_rmMotor11 = &rmMotor11;
RobomasterMotor* g_rmMotor12 = &rmMotor12;
RobomasterMotor* g_rmMotor13 = &rmMotor13;
RobomasterMotor* g_rmMotor14 = &rmMotor14;
RobomasterMotor* g_rmMotor15 = &rmMotor15;
static std::array<RobomasterMotor*, 8> rmMotorsPtrs2 = {
    g_rmMotor8, g_rmMotor9, g_rmMotor10, g_rmMotor11,
    g_rmMotor12, g_rmMotor13, g_rmMotor14, g_rmMotor15
};

static RobomasterMotorGroup rmMotorGroup2(&hcan1, rmMotorsPtrs2);
RobomasterMotorGroup* g_robomasMotorGroup2 = &rmMotorGroup2;


 /* ステア設定 (機体中心からの距離, 旋回時の角度[rad], 最大速度[m/s], 最大角速度[rad/s], 速度型PIDゲイン, 位置型PIDゲイン) */
static SteerController steer0(0.177922f, atan(-177.4415/177.423), 1, {6.0f, 1.0f, 0.1f,-85.0f,85.0f}, {0.7f,0.1f,0.08f,-100.0f,100.0f});
static SteerController steer1(0.177922f, atan(177.4415/177.423), -1, {6.0f, 1.0f, 0.1f,-85.0f,85.0f}, {0.7f,0.1f,0.1f,-100.0f,100.0f});
static SteerController steer2(0.177922f, atan(177.4415/-177.423),-1, {6.0f, 1.0f, 0.1f,-85.0f,85.0f}, {0.7f,0.1f,0.08f,-100.0f,100.0f});
static SteerController steer3(0.177922f, atan(-177.4415/-177.423),1, {6.0f, 1.0f, 0.1f,-85.0f,85.0f}, {0.7f,0.1f,0.08f,-100.0f,100.0f});

SteerController* g_steer0 = &steer0;
SteerController* g_steer1 = &steer1;
SteerController* g_steer2 = &steer2;
SteerController* g_steer3 = &steer3;


static void InitializeMotors() {
    // DCモータ用PWM出力開始
    dcMotor0.Init();
    dcMotor1.Init();
    dcMotor2.Init();
    dcMotor3.Init();
    // dcMotor4.Init();
    // dcMotor5.Init();
    // dcMotor6.Init();
    // dcMotor7.Init();
    dcMotor0.SetControlMode(MotorControlMode::PWM);
    dcMotor1.SetControlMode(MotorControlMode::PWM);
    dcMotor2.SetControlMode(MotorControlMode::PWM);
    dcMotor3.SetControlMode(MotorControlMode::PWM);
    // dcMotor4.SetControlMode(MotorControlMode::PWM);
    // dcMotor5.SetControlMode(MotorControlMode::PWM);
    // dcMotor6.SetControlMode(MotorControlMode::PWM);
    // dcMotor7.SetControlMode(MotorControlMode::PWM);

    rmMotor0.SetControlMode(MotorControlMode::PWM);
    rmMotor1.SetControlMode(MotorControlMode::PWM);
    rmMotor2.SetControlMode(MotorControlMode::PWM);
    rmMotor3.SetControlMode(MotorControlMode::PWM);
    rmMotor4.SetControlMode(MotorControlMode::PWM);
    rmMotor5.SetControlMode(MotorControlMode::PWM);
    // rmMotor4.SetControlMode(MotorControlMode::POSITION_PID);

}
static void InitializeEncoders() {
    encoder0.Init();
    encoder1.Init();
    encoder2.Init();
    encoder3.Init();
    encoder4.Init();
}


/*~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~通信関連（CAN,UART,TIM）~~~~~~~~~~~~~~~~~~~~~~~~~~~~*/

// /* Odrive用グローバル変数 */
// ODriveCanIntfWrapper can_wrapper = wrap_can_intf(hcan1);
// // odrive S1 right
// uint32_t odrive0_node_id = 0;
// static ODriveCAN odrive0(can_wrapper, odrive0_node_id);
// ODriveCAN* g_odrive0 = &odrive0;
// // odrive S1 left
// uint32_t odrive1_node_id = 1;
// static ODriveCAN odrive1(can_wrapper, odrive1_node_id);
// ODriveCAN* g_odrive1 = &odrive1;

/* コントローラーのグローバル変数 */
CanController* g_can_controller = nullptr;
RosController* g_ros_controller = nullptr;
UartController* g_uart_controller = nullptr;

/* CANコントローラー初期化関数 */
static void InitializeCanController() {
    static CanController can_ctrl(&hcan3, 2.0f, M_PI, 1.0f, M_PI);
    g_can_controller = &can_ctrl;
    if (!can_ctrl.Initialize()) {
        printf("CANコントローラーの初期化に失敗しました。\n");
    }   
}

/* UARTコントローラー初期化関数 */
static void InitializeUartController() {
    static UartController uart_ctrl(&huart3);
    g_uart_controller = &uart_ctrl;
    uart_ctrl.SetMaxSpeed(2.0);
    uart_ctrl.SetMaxAngularSpeed(M_PI);
    if (!uart_ctrl.Initialize()) {
        printf("UARTコントローラーの初期化に失敗しました。\n");
    }
}
/* ROSコントローラー初期化関数 */
static void InitializeRosController() {
    static RosController ros_ctrl(&hcan3);
    g_ros_controller = &ros_ctrl;
    if (!ros_ctrl.Initialize()) {
        printf("ROSコントローラーの初期化に失敗しました。\n");
    }
}


/* Can送受信のグローバル変数の設定*/
static CanComm can_comm(&hcan1);
CanComm* g_can_comm = &can_comm;
static CanComm ros_comm(&hcan3);
CanComm* g_ros_comm = &ros_comm;



/* CANフィルタ設定 */
// MX_CAN_INIT内に記述すると何故上手くいかない
static void SetCanFilterPassAll(CAN_HandleTypeDef* hcan) {
    CAN_FilterTypeDef filterConfig;
    filterConfig.FilterBank = 0;
    filterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    filterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    filterConfig.FilterIdHigh = (0x0000);
    filterConfig.FilterIdLow = (0x0000);
    filterConfig.FilterMaskIdHigh = (0x000);
    filterConfig.FilterMaskIdLow = 0x0000;
    filterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    filterConfig.FilterActivation = ENABLE;
    filterConfig.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(hcan, &filterConfig);
    if (HAL_CAN_ConfigFilter(&hcan1, &filterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

/*~~~~~~~~~~~~~~~~~~~~~~モジュールの更新~~~~~~~~~~~~~~~~~~~~~~~*/
/* すべてのモジュールの初期化 */
void InitializeModules(void) {
    SetCanFilterPassAll(&hcan1);
    SetCanFilterPassAll(&hcan2);
    SetCanFilterPassAll(&hcan3);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_Start(&hcan3);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan3, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_TIM_Base_Start_IT(&htim10);
    // InitializeUartController();
    InitializeCanController();
    // InitializeRosController();
    InitializeMotors();
    InitializeEncoders();
    g_steer0 -> steer_init();
    g_steer1 -> steer_init();
    g_steer2 -> steer_init();
    g_steer3 -> steer_init();
    // HAL_UART_Receive_IT(&huart3, g_uart_controller->GetReceivedByteAddress(), 1);    

    // BNO055_Init();
    // InitializeOdometry();
    // while (!g_odrive0->setAbsolutePosition(0.0f)) {}
    // while (!g_odrive1->setAbsolutePosition(0.0f)) {}
    // SSD1306_Init();
    

    printf("すべてのモジュールが初期化されました。\n\r");
}

/* すべてのモジュールのアップデート */
void UpdateModules(void) {
    encoder0.Update();
    encoder1.Update();
    encoder2.Update();
    encoder3.Update();
    encoder4.Update();
    // odometryCalc.Update();
    // rmMotor0.UpdateFeedback(rmMotor0.GetConvertedLinearSpeed());
    // rmMotor1.UpdateFeedback(rmMotor1.GetConvertedLinearSpeed());
    // rmMotor2.UpdateFeedback(rmMotor2.GetConvertedLinearSpeed());
    // rmMotor3.UpdateFeedback(rmMotor3.GetConvertedLinearSpeed());
    // rmMotor4.UpdateFeedback(rmMotor4.GetTotalAngle());
    // uart_ctrl.Update();
    // uart_ctrl.GetControllerData();
    // BNO055_Update_Data();
    // g_ros_comm->TransmitThreeFloat16TwoInt8Message(0x312, odometryCalc.getOdometry().x, odometryCalc.getOdometry().y, odometryCalc.getOdometry().omega, 0, 0);
    g_robomasMotorGroup->SendCommands();
    g_LED0 ->On();
}

extern "C" {
/*~~~~~~~~~~~~~~~~~~~~ CAN,Usart,TIM,受信割り込みコールバック関数 ~~~~~~~~~~~~~~~~~~~~~~~~~*/

    void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
            if (g_can_controller != nullptr && hcan == g_can_controller->getHandle()) {
                g_can_controller->ProcessCanMessage(rx_header, rx_data);
                g_LED2 ->Toggle();
            }
            if (g_can_comm != nullptr && hcan == g_can_comm->getHandle()) {
                g_can_comm->EnqueueMessage(rx_header, rx_data);
                g_LED3 ->Toggle();
            }
            if (g_ros_controller != nullptr && hcan == g_ros_controller->getHandle()) {
                g_ros_controller->ProcessRosCanMessage(rx_header, rx_data);
                if(rx_header.StdId == 0x342) {
                // last_rx_data7 = rx_data[7];
                }
                g_LED2 ->Toggle();
            }
            if (g_robomasMotorGroup != nullptr && hcan == g_robomasMotorGroup->getHandle()) {
                g_robomasMotorGroup->ProcessFeedback(rx_header, rx_data);
                g_rmMotor5 -> UpdateFeedbackFromCAN(rx_data);
                g_LED6->Toggle();
            // if(rx_header.StdId == 0x205){
            //     g_robomasMotorGroup->ProcessFeedback(rx_header, rx_data);
            //     g_rmMotor5 -> UpdateFeedbackFromCAN(rx_data);
            //     g_LED6->Toggle();
            // }
            // if(rx_header.StdId == 0x206){//使うCANのIDに合わせて変更
            //     g_robomasMotorGroup->ProcessFeedback(rx_header, rx_data);
            //     g_rmMotor6 -> UpdateFeedbackFromCAN(rx_data);
            //     g_LED3->Toggle();
            // }
            }

            // g_odrive0->onReceive((rx_header.IDE == CAN_ID_EXT) ? (rx_header.ExtId | 0x80000000) : rx_header.StdId, rx_header.DLC, rx_data);
            // g_odrive1->onReceive((rx_header.IDE == CAN_ID_EXT) ? (rx_header.ExtId | 0x80000000) : rx_header.StdId, rx_header.DLC, rx_data);
        }
    }

    void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    if (g_uart_controller != nullptr && huart == g_uart_controller->getHandle()) {
        g_uart_controller->EnqueueData(g_uart_controller->GetReceivedByte());
        HAL_UART_Receive_IT(huart, g_uart_controller->GetReceivedByteAddress(), 1);
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
    }
}


    void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
        if (htim == &htim10) {
            UpdateModules();
            g_LED4 ->Toggle();
        }
        else if (htim == &htim13) {
            // g_tapeLedGroup->Setting();
        }
    }
} // extern "C"

