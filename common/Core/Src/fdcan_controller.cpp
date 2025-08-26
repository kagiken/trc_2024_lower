#include "fdcan_controller.hpp"
#include <cstring>
#include <cstdio>

#include "tim.h"

FdcanController::FdcanController(FDCAN_HandleTypeDef* fdcan_handle,
                             double max_speed,
                             double max_angular_speed,
                             double max_acceleration,
                             double max_angular_acceleration)
    : Controller(max_speed, max_angular_speed, max_acceleration, max_angular_acceleration),
      fdcan_handle_(fdcan_handle),
      last_update_time_(HAL_GetTick()) {
  memset(&ps3_data_, 0, sizeof(ps3_data_));
  data_updated_ = false;
}

FdcanController::~FdcanController() {}

bool FdcanController::Initialize() {
  if (HAL_FDCAN_Start(fdcan_handle_) != HAL_OK) {
    return false;
  }
  return true;
}

void FdcanController::ProcessCanMessage(const FDCAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]) {
  // 受信データの先頭6バイトをそのままPS3形式として内部に保存
  if (rx_header.Identifier != 0x000) {
    return;
  }
  memcpy(ps3_data_.raw, rx_data, 6);
  data_updated_ = true;
}

bool FdcanController::Update() {
  bool updated = data_updated_;
  data_updated_ = false;
  return updated;
}

ControllerData FdcanController::GetControllerData() const {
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

void FdcanController::SetMaxSpeed(double max_speed) {
  max_speed_ = max_speed;
}

void FdcanController::SetMaxAngularSpeed(double max_angular_speed) {
  max_angular_speed_ = max_angular_speed;
}

FDCAN_HandleTypeDef* FdcanController::getHandle() const {
  return fdcan_handle_;
}