#include "can_controller.hpp"
#include <cstring>
#include <cstdio>

#include "tim.h"

CanController::CanController(CAN_HandleTypeDef* can_handle,
                             double max_speed,
                             double max_angular_speed,
                             double max_acceleration,
                             double max_angular_acceleration)
    : Controller(max_speed, max_angular_speed, max_acceleration, max_angular_acceleration),
      can_handle_(can_handle),
      last_update_time_(HAL_GetTick()) {
  memset(&ps3_data_, 0, sizeof(ps3_data_));
  data_updated_ = false;
}

CanController::~CanController() {}

bool CanController::Initialize() {
  if (HAL_CAN_Start(can_handle_) != HAL_OK) {
    return false;
  }
  return true;
}

void CanController::ProcessCanMessage(const CAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]) {
  // 受信データの先頭6バイトをそのままPS3形式として内部に保存
  if (rx_header.StdId != 0x000) {
    return;
  }
  memcpy(ps3_data_.raw, rx_data, 6);
  data_updated_ = true;
}

bool CanController::Update() {
  bool updated = data_updated_;
  data_updated_ = false;
  return updated;
}

ControllerData CanController::GetControllerData() const {
  ControllerData data{};
  const double norm_factor = 128.0;
  double left_x  = static_cast<double>(ps3_data_.bits.left_analog_x) / norm_factor;
  double left_y  = -static_cast<double>(ps3_data_.bits.left_analog_y) / norm_factor;
  double right_x = static_cast<double>(ps3_data_.bits.right_analog_x) / norm_factor;

  double target_x = left_x * max_speed_;
  double target_y = left_y * max_speed_;
  double target_angular = right_x * max_angular_speed_;

  uint32_t current_time = HAL_GetTick();
  double delta_time = (current_time - last_update_time_) / 1000.0; // 秒単位に変換
  last_update_time_ = current_time;

  auto ramp = [&](double cur, double target, double max_accel) {
    double delta = target - cur;
    double max_delta = max_accel * delta_time;
    if (delta > max_delta) delta = max_delta;
    if (delta < -max_delta) delta = -max_delta;
    return cur + delta;
  };

  current_x_velocity_ = ramp(current_x_velocity_, target_x, max_acceleration_);
  current_y_velocity_ = ramp(current_y_velocity_, target_y, max_acceleration_);
  current_angular_velocity_ = ramp(current_angular_velocity_, target_angular, max_angular_acceleration_);

  data.x_velocity = current_x_velocity_;
  data.y_velocity = current_y_velocity_;
  data.angular_velocity = current_angular_velocity_;

  data.stick_data.left_analog_x  = ps3_data_.bits.left_analog_x;
  data.stick_data.left_analog_y  = ps3_data_.bits.left_analog_y;
  data.stick_data.right_analog_x = ps3_data_.bits.right_analog_x;
  data.stick_data.right_analog_y = ps3_data_.bits.right_analog_y;

  data.button_data.sankaku  = (ps3_data_.bits.sankaku != 0);
  data.button_data.maru     = (ps3_data_.bits.maru != 0);
  data.button_data.batu     = (ps3_data_.bits.batu != 0);
  data.button_data.shikaku  = (ps3_data_.bits.shikaku != 0);
  data.button_data.l_2      = (ps3_data_.bits.l_2 != 0);
  data.button_data.r_2      = (ps3_data_.bits.r_2 != 0);
  data.button_data.l_1      = (ps3_data_.bits.l_1 != 0);
  data.button_data.r_1      = (ps3_data_.bits.r_1 != 0);
  data.button_data.select   = (ps3_data_.bits.select != 0);
  data.button_data.start    = (ps3_data_.bits.start != 0);
  data.button_data.up       = (ps3_data_.bits.up != 0);
  data.button_data.right    = (ps3_data_.bits.right != 0);
  data.button_data.down     = (ps3_data_.bits.down != 0);
  data.button_data.left     = (ps3_data_.bits.left != 0);

  return data;
}

void CanController::SetMaxSpeed(double max_speed) {
  max_speed_ = max_speed;
}

void CanController::SetMaxAngularSpeed(double max_angular_speed) {
  max_angular_speed_ = max_angular_speed;
}

CAN_HandleTypeDef* CanController::getHandle() const {
  return can_handle_;
}
