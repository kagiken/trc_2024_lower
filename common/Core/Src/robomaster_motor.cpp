#include "robomaster_motor.hpp"
#include <cmath>
#include <algorithm>
#include <stdio.h>

RobomasterMotor::RobomasterMotor(uint8_t channelIndex, float gearRatio, float tireDiameter,
                                 const PIDParameters& velParams, const PIDParameters& posParams,
                                 float dt, bool reverse)
    : Motor(reverse),                         // 基底クラスの初期化（reverse_ に値をセット）
      channelIndex_(channelIndex),
      gearRatio_(gearRatio),
      tireDiameter_(tireDiameter),
      command_(0),
      targetPercentage_(0.0f),
      targetAngle_(0.0f),
      targetSpeed_(0.0f),
      velPID_(velParams, dt),
      posPID_(posParams, dt),
      measuredValue_(0.0f),
      raw_angle_(0),
      raw_speed_(0),
      raw_current_(0),
      temperature_(0),
      converted_angle_(0.0f),
      converted_rpm_(0.0f),
      converted_angular_velocity_(0.0f),
      converted_linear_speed_(0.0f),
      total_angle_(0.0f),
      last_raw_angle_(0),
      first_feedback_(true)
{
}

void RobomasterMotor::SetOutput(float percentage) {
    targetPercentage_ = percentage;
    if(GetControlMode() == MotorControlMode::PWM) {
        float clamped = std::max(-100.0f, std::min(percentage, 100.0f));
        // PID計算の場合と同様、出力に反転係数をかける
        int16_t multiplier = (reverse_ ? -1 : 1);
        command_ = static_cast<int16_t>((clamped / 100.0f) * 16384.0f * multiplier);
    }
    // PIDモードの場合は UpdateFeedback() で出力更新
}

void RobomasterMotor::SetRawOutput(int16_t output) {
    int16_t multiplier = (reverse_ ? -1 : 1);
    command_ = output * multiplier;
    targetPercentage_ = (static_cast<float>(command_) / 16384.0f) * 100.0f;
}

void RobomasterMotor::UpdateFeedback(float measured) {
    // この関数はセンサ等からの生の測定値を用いたPID制御用に利用される場合の例です。
    // もし measured に既に反転後の値が入っているなら、そのままPIDに渡してもよいですが、
    // 出力計算時に最終的に反転係数をかけることで補正しています。
    measuredValue_ = measured;
    int16_t multiplier = (reverse_ ? -1 : 1);
    if(GetControlMode() == MotorControlMode::VELOCITY_PID) {
        float pidOutput = velPID_.computeControl(targetSpeed_, measuredValue_);
        pidOutput = std::max(-100.0f, std::min(pidOutput, 100.0f));
        command_ = static_cast<int16_t>((pidOutput / 100.0f) * 16384.0f * multiplier);
    }
    else if(GetControlMode() == MotorControlMode::POSITION_PID) {
        float pidOutput = posPID_.computeControl(targetAngle_, measuredValue_);
        pidOutput = std::max(-100.0f, std::min(pidOutput, 100.0f));
        command_ = static_cast<int16_t>((pidOutput / 100.0f) * 16384.0f * multiplier);
    }
}

int16_t RobomasterMotor::getCommand() const {
    return command_;
}

void RobomasterMotor::ResetTotalAngle() {
    total_angle_ = 0.0f;
    last_raw_angle_ = raw_angle_;
    first_feedback_ = true;
}

void RobomasterMotor::SetTargetAngle(float angle) {
    targetAngle_ = angle;
}

void RobomasterMotor::SetTargetSpeed(float speed) {
    targetSpeed_ = speed;
}

void RobomasterMotor::SetGearRatio(float gearRatio) {
    gearRatio_ = gearRatio;
}

void RobomasterMotor::SetTireDiameter(float tireDiameter) {
    tireDiameter_ = tireDiameter;
}

float RobomasterMotor::getGearRatio() const {
    return gearRatio_;
}

float RobomasterMotor::getTireDiameter() const {
    return tireDiameter_;
}

void RobomasterMotor::UpdateFeedbackFromCAN(const uint8_t rx_data[8]) {
    // 受信データフォーマット:
    // [0]-[1]: 生角度 (uint16_t)
    // [2]-[3]: 生RPM (int16_t)
    // [4]-[5]: 生実電流 (int16_t)
    // [6]: 温度 (uint8_t)
    uint16_t rx_raw_angle = (static_cast<uint16_t>(rx_data[0]) << 8) | rx_data[1];
    int16_t rx_raw_speed = (static_cast<int16_t>(rx_data[2]) << 8) | rx_data[3];
    int16_t rx_raw_current = (static_cast<int16_t>(rx_data[4]) << 8) | rx_data[5];
    uint8_t rx_temp = rx_data[6];
    
    // ここでは、速度だけ反転（物理的な回転方向に合わせる）
    if(reverse_) {
        rx_raw_speed = -rx_raw_speed;
    }
    
    raw_angle_   = rx_raw_angle;
    raw_speed_   = rx_raw_speed;
    raw_current_ = rx_raw_current;
    temperature_ = rx_temp;
    
    // 変換計算（角度・RPM等）
    float conv_angle = (static_cast<float>(raw_angle_) / 8192.0f) * 360.0f / gearRatio_;
    // 角度も反転設定の場合、符号反転
    if(reverse_) {
        conv_angle = -conv_angle;
    }
    converted_angle_ = conv_angle;
    converted_rpm_ = static_cast<float>(raw_speed_) / gearRatio_;
    converted_angular_velocity_ = converted_rpm_ * 2.0f * M_PI / 60.0f;
    converted_linear_speed_ = (converted_rpm_ * tireDiameter_ * M_PI) / 60.0f;
    
    // 総回転角の更新（生角度は 0～8191 でラップする前提）
    if(first_feedback_) {
        last_raw_angle_ = raw_angle_;
        first_feedback_ = false;
    } else {
        // 差分計算（ラップアラウンド補正）
        int16_t delta = static_cast<int16_t>(raw_angle_) - static_cast<int16_t>(last_raw_angle_);
        if(delta > 4096)
            delta -= 8192;
        else if(delta < -4096)
            delta += 8192;
        // 1エンコーダ単位あたりの角度（deg）
        float delta_angle = (delta * (360.0f / 8192.0f)) / gearRatio_;
        if(reverse_) {
            delta_angle = -delta_angle;
        }
        total_angle_ += delta_angle;
        last_raw_angle_ = raw_angle_;
    }
}
