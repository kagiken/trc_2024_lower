#include"box.hpp"
#include"robomaster_motor.hpp"
#include"robomaster_motor_group.hpp"
#include"modules_init.hpp"
#include "main.h"

ArmController::ArmController(RobomasterMotor* box_motor, RobomasterMotor* arm_motor)
    : box_motor_(box_motor),
      arm_motor_(arm_motor),
      current_state_(SEQ_IDLE),
      timer_(0)
{}

// --- トリガー関数 ---
void ArmController::startDownSequence() {
    if (current_state_ == SEQ_IDLE || current_state_ == SEQ_DONE) {
        box_motor_->SetOutput(10.0f); // ボックスを開く動作を開始
        current_state_ = SEQ_OPENING;
        timer_ = 1; // 0以外にしてダウンシーケンスであることを示す（仮）
    }
}

void ArmController::startUpSequence() {
    if (current_state_ == SEQ_IDLE || current_state_ == SEQ_DONE) {
        box_motor_->SetOutput(10.0f); // ボックスを開く動作を開始
        current_state_ = SEQ_OPENING;
        timer_ = 2; // 0以外にしてアップシーケンスであることを示す（仮）
    }
}

// --- 状態機械（ステートマシン）本体 ---
void ArmController::run() {
    switch(current_state_) {
        case SEQ_IDLE:
        case SEQ_DONE:
            // 何もせず待機
            break;

        case SEQ_OPENING:
            if (isBoxOpenComplete()) {
                if (timer_ == 1) { // ダウンシーケンスの場合
                    arm_motor_->SetTargetAngle(3000.0f);
                    current_state_ = SEQ_LOWERING;
                } else { // アップシーケンスの場合
                    arm_motor_->SetTargetAngle(0.0f);
                    current_state_ = SEQ_RAISING;
                }
            }
            break;

        case SEQ_LOWERING:
            if (isArmDownComplete()) {
                box_motor_->SetOutput(-10.0f);
                current_state_ = SEQ_CLOSING;
            }
            break;

        case SEQ_RAISING:
            if (isArmUpComplete()) {
                box_motor_->SetOutput(-10.0f);
                current_state_ = SEQ_CLOSING;
            }
            break;

        case SEQ_CLOSING:
            if (isBoxCloseComplete()) {
                // box_motor_->SetOutput(0.0f); // isBoxCloseComplete内で停止される
                current_state_ = SEQ_DONE; // 完了！
            }
            break;
    }
}

// --- 完了判定関数 ---
bool ArmController::isBoxOpenComplete() {
    int16_t current = abs(box_motor_->GetRawCurrent());
    if (current > 500) {
        box_motor_->SetOutput(0.0f);
        return true;
    }
    return false;
}

bool ArmController::isBoxCloseComplete() {
    int16_t current = abs(box_motor_->GetRawCurrent());
    if (current > 1100) { // しきい値
        box_motor_->SetOutput(0.0f);
        return true;
    }
    return false;
}

bool ArmController::isArmDownComplete() {
    float angle = arm_motor_->GetTotalAngle();
    return (angle > 2950.0f && angle < 3050.0f);
}

bool ArmController::isArmUpComplete() {
    float angle = arm_motor_->GetTotalAngle();
    return (angle > -50.0f && angle < 50.0f);
}


void ArmController::printDebugInfo(const char* arm_name) {
    // printf("--- %s Debug Info ---\r\n", arm_name);
    // printf("State: %s\r\n", getStateString());
    
    // // ボックス用モーターの情報
    // printf("  Box Motor:\r\n");
    // printf("Total Ang: %.1f\r\n", box_motor_->GetTotalAngle());
    printf("    Current: %d, Command: %d\r\n", box_motor_->GetRawCurrent(), box_motor_->getCommand());

    // 昇降用アームのモーター情報
    // printf("  Arm Motor:\r\n");
    // printf("Total Ang: %.1f\r\n", arm_motor_->GetTotalAngle());
    // printf("    Current: %d, Command: %d\r\n", arm_motor_->GetRawCurrent(), arm_motor_->getCommand());

    // printf("------------------------\r\n\r\n");
}


const char* ArmController::getStateString() const {
    switch(current_state_) {
        case SEQ_IDLE:      return "IDLE";
        case SEQ_OPENING:   return "OPENING";
        case SEQ_LOWERING:  return "LOWERING";
        case SEQ_RAISING:   return "RAISING";
        case SEQ_CLOSING:   return "CLOSING";
        case SEQ_DONE:      return "DONE";
        default:            return "UNKNOWN";
    }
}

// static BoxAutoState box_state = BOX_IDLE;
// static uint32_t state_start_time = 0;
// uint16_t current = 0;
// static int16_t threshold_current = 1000; // 電流のしきい値（適宜調整）


// void Receive_Ros_Command(){
//     if(last_rx_data7 == 1){//ROSからのコマンドを受け取ったら
//         start_auto_collect_box();
//     }else{
//         box_state = BOX_IDLE;
//     }
// }

// void setup_box(){
//   box_state = BOX_IDLE;
// }

// void start_auto_collect_box()
// {
//     collect_box();
//     if(box_state == BOX_IDLE){
//         box_state = BOX_AUTO_START;
//     }
//     state_start_time = HAL_GetTick();
// }

// void collect_box() {
//     switch(box_state) {
//         case BOX_AUTO_START:
//             box_open();
//             if(box_state == BOX_DONE){
//                 box_state = BOX_AUTO_STEP2;
//             }
//             break;
//         case BOX_AUTO_STEP2:
//             arm_down();
//             if(box_state == BOX_DONE){
//                 box_state = BOX_AUTO_STEP3;
//             }
//             break;
//         case BOX_AUTO_STEP3:
//             box_close();
//             if(box_state == BOX_DONE){
//                 box_state = BOX_AUTO_STEP4;
//             }
//             break;
//         case BOX_AUTO_STEP4:
//             arm_up();
//             if(box_state == BOX_DONE){
//                 box_state = BOX_DONE;
//             }
//             break;
//         case BOX_DONE:
//             // 完了
//             break;
//     }
// }

// int box_manual_control(int manual_command){
//     switch(manual_command) {
//         case 1:
//             return box_open();
//             break;
//         case 2:
//             return arm_down();
//             break;
//         case 3:
//             return box_close();
//             break;
//         case 4:
//             return arm_up();
//             break;
//         case 0:
//             // 停止
//             g_rmMotor0 -> SetOutput(0.0f);
//             g_rmMotor1 -> SetOutput(0.0f);
//             box_state = BOX_IDLE;
//             break;
//     }
// }

// int box_open(){//あける方は位置制御の方がいいかも
//   if(box_state != BOX_DONE){
//       g_rmMotor1 -> SetOutput(20.0f);//アームを開く
//       current = g_rmMotor1->GetRawCurrent();//電流値を取得
//   if(current > threshold_current) { // 電流値が1000を超えたら
//       box_state = BOX_DONE;//状態を完了にする
//       g_rmMotor1 -> SetOutput(0.0f);
//       return 0;
//   }
//   return 1;
//   } 
// }

// int box_close(){
//   if(box_state != BOX_DONE){
//       g_rmMotor1 -> SetOutput(-20.0f);//アームを閉じる
//       current = g_rmMotor1->GetRawCurrent();//電流値を取得
//   if(current < -threshold_current) { // 電流値が-1000を超えたら
//       box_state = BOX_DONE;//状態を完了にする
//       g_rmMotor1 -> SetOutput(0.0f);
//       return 0;
//   }
//   return 2;
//   } 
// }

// int arm_down(){
//   g_rmMotor0->SetTargetAngle(-1920.0f); // アーム下げる
//   if(HAL_GetTick() - state_start_time > 700) { // どのくらいかかるのかによって調整
//     box_state = BOX_DONE;
//     state_start_time = HAL_GetTick();
//     return 0;
//   }
//   return 3;
// }

// int arm_up(){
//   g_rmMotor0->SetTargetAngle(1920.0f); // アーム上げる
//   if(HAL_GetTick() - state_start_time > 700) { // どのくらいかかるのかによって調整
//     box_state = BOX_DONE;
//     state_start_time = HAL_GetTick();
//     return 0;
//   }
//   return 4;
// }




      // if(g_SW0->isPushed()){//open
      //   box_flag = 1;
      // }else if(g_SW1->isPushed()){//close
      //   box_flag = 2;
      // }else if(g_SW2->isPushed()){//down
      //   box_flag = 3;
      // }else if(g_SW3->isPushed()){//up
      //   box_flag = 4;
      // }
      //   box_flag =  box_manual_control(box_flag);