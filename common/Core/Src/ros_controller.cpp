#include "ros_controller.hpp"
#include "modules_init.hpp"
#include "can.h"
#include <cstdio>
#include <cstring>

RosController::RosController(CAN_HandleTypeDef* can_handle)
    : data_updated_(false),
      can_handle_(can_handle) {
  memset(&pc_data_, 0, sizeof(pc_data_));
}

RosController::~RosController() {}

bool RosController::Initialize() {
  // ROS用CAN通信の初期化処理（フィルタ設定等は module_init で行う前提）
  return true;
}

bool RosController::Update() {
  bool updated = data_updated_;
  data_updated_ = false;
  return updated;
}

ControllerData RosController::GetControllerData() const {
  ControllerData data{};
  // ROS側で既にスケール済みの値が送られていると仮定する
  // PcSteer の並進速度は LinearVector 型なので、x, yでアクセス
  data.x_velocity       = pc_data_.Steer.linear.x;
  data.y_velocity       = pc_data_.Steer.linear.y;
  data.angular_velocity = pc_data_.Steer.omega;
  data.state           = pc_data_.Steer.state;

  return data;
}

void RosController::SetMaxSpeed(double /*max_speed*/) {
  // ROSでは送信側でスケール済みのため通常は不要
}

void RosController::SetMaxAngularSpeed(double /*max_angular_speed*/) {
  // 同上
}

void RosController::ProcessRosCanMessage(const CAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]) {
  if (rx_header.StdId == ROS_R1_VELOCITY_ID) {
    g_LED0->Toggle();
    // 受信データから各値を抽出し、pc_data_を更新する
    // 先頭2バイト：x、次の2バイト：y、次の2バイト：omega、最後の2バイト：state
    pc_data_.Steer.linear.x = ((float)((int16_t)((rx_data[0] << 8) | rx_data[1]))) / 1000.0f;
    pc_data_.Steer.linear.y = ((float)((int16_t)((rx_data[2] << 8) | rx_data[3]))) / 1000.0f;
    pc_data_.Steer.omega    = ((float)((int16_t)((rx_data[4] << 8) | rx_data[5]))) / 1000.0f;
    pc_data_.Steer.state    = (int16_t)((rx_data[6] << 8) | rx_data[7]);
    data_updated_ = true;
  }
}

CAN_HandleTypeDef* RosController::getHandle() const {
  return can_handle_;
}
