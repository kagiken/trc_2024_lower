#include"box.hpp"
#include"robomaster_motor.hpp"
#include"robomaster_motor_group.hpp"
#include"modules_init.hpp"


static BoxAutoState box_state = BOX_IDLE;
static uint32_t state_start_time = 0;
uint16_t current = 0;
static int16_t threshold_current = 1000; // 電流のしきい値（適宜調整）


void Receive_Ros_Command(){
    if(last_rx_data7 == 1){//ROSからのコマンドを受け取ったら
        start_auto_collect_box();
    }else{
        box_state = BOX_IDLE;
    }
}

void setup_box(){
  box_state = BOX_IDLE;
}

void start_auto_collect_box()
{
    collect_box();
    if(box_state == BOX_IDLE){
        box_state = BOX_AUTO_START;
    }
    state_start_time = HAL_GetTick();
}

void collect_box() {
    switch(box_state) {
        case BOX_AUTO_START:
            box_open();
            if(box_state == BOX_DONE){
                box_state = BOX_AUTO_STEP2;
            }
            break;
        case BOX_AUTO_STEP2:
            arm_down();
            if(box_state == BOX_DONE){
                box_state = BOX_AUTO_STEP3;
            }
            break;
        case BOX_AUTO_STEP3:
            box_close();
            if(box_state == BOX_DONE){
                box_state = BOX_AUTO_STEP4;
            }
            break;
        case BOX_AUTO_STEP4:
            arm_up();
            if(box_state == BOX_DONE){
                box_state = BOX_DONE;
            }
            break;
        case BOX_DONE:
            // 完了
            break;
    }
}

int box_manual_control(int manual_command){
    switch(manual_command) {
        case 1:
            return box_open();
            break;
        case 2:
            return arm_down();
            break;
        case 3:
            return box_close();
            break;
        case 4:
            return arm_up();
            break;
        case 0:
            // 停止
            g_rmMotor0 -> SetOutput(0.0f);
            g_rmMotor1 -> SetOutput(0.0f);
            box_state = BOX_IDLE;
            break;
    }
}

int box_open(){//あける方は位置制御の方がいいかも
  if(box_state != BOX_DONE){
      g_rmMotor1 -> SetOutput(20.0f);//アームを開く
      current = g_rmMotor1->GetRawCurrent();//電流値を取得
  if(current > threshold_current) { // 電流値が1000を超えたら
      box_state = BOX_DONE;//状態を完了にする
      g_rmMotor1 -> SetOutput(0.0f);
      return 0;
  }
  return 1;
  } 
}

int box_close(){
  if(box_state != BOX_DONE){
      g_rmMotor1 -> SetOutput(-20.0f);//アームを閉じる
      current = g_rmMotor1->GetRawCurrent();//電流値を取得
  if(current < -threshold_current) { // 電流値が-1000を超えたら
      box_state = BOX_DONE;//状態を完了にする
      g_rmMotor1 -> SetOutput(0.0f);
      return 0;
  }
  return 2;
  } 
}

int arm_down(){
  g_rmMotor0->SetTargetAngle(-1920.0f); // アーム下げる
  if(HAL_GetTick() - state_start_time > 700) { // どのくらいかかるのかによって調整
    box_state = BOX_DONE;
    state_start_time = HAL_GetTick();
    return 0;
  }
  return 3;
}

int arm_up(){
  g_rmMotor0->SetTargetAngle(1920.0f); // アーム上げる
  if(HAL_GetTick() - state_start_time > 700) { // どのくらいかかるのかによって調整
    box_state = BOX_DONE;
    state_start_time = HAL_GetTick();
    return 0;
  }
  return 4;
}