#include "pid_velocity.hpp"
#include <algorithm>
#include <stdio.h>

VelocityPIDController::VelocityPIDController(float kp, float ki, float kd, float dt,
                                               float output_min, float output_max)
    : kp_(kp), ki_(ki), kd_(kd), dt_(dt),
      output_min_(output_min), output_max_(output_max),
      error_(0.0f), prev_error_(0.0f), prev_prev_error_(0.0f),prev_delta_d_(0.0f),
      op_value_(0.0f)
{
}

VelocityPIDController::VelocityPIDController(const PIDParameters& params, float dt)
    : VelocityPIDController(params.Kp, params.Ki, params.Kd, dt, params.output_min, params.output_max)
{
}

float VelocityPIDController::computeControl(float target, float observed) {
    error_ = target - observed;
    float delta_p = kp_ * (error_ - prev_error_);
    float delta_i = ki_ * dt_ * error_;
    float delta_d = kd_ / dt_ * (error_ - 2.0f * prev_error_ + prev_prev_error_);
    float delta_op = delta_p + delta_i + delta_d;
    float new_op = op_value_ + delta_op;

    // アンチワインドアップ
    if ((new_op > output_max_ && error_ > 0.0f) ||
        (new_op < output_min_ && error_ < 0.0f)) {
        new_op = op_value_ + (delta_p + delta_d);
    }
    new_op = std::max(output_min_, std::min(new_op, output_max_));

    prev_prev_error_ = prev_error_;
    prev_error_ = error_;
    op_value_ = new_op;
    return op_value_;
}

float VelocityPIDController::computeControlOldType(float target, float observed) {
    error_ = target - observed;
    // printf("error = %d\t " , (int)(error_ * 1000));
    float delta_p = kp_ * (error_ - prev_error_);
    float delta_i = ki_* error_;
    float delta_d = (dt_ * prev_delta_d_) + kd_ * (error_ - (2 * prev_error_) + prev_prev_error_);
    float delta_op = delta_p + delta_i + delta_d;
    float new_op = op_value_ + delta_op;

    // アンチワインドアップ
    if ((new_op > output_max_ && error_ > 0.0f) ||
        (new_op < output_min_ && error_ < 0.0f)) {
        new_op = op_value_ + (delta_p + delta_d);
    }
    new_op = std::max(output_min_, std::min(new_op, output_max_));

    prev_prev_error_ = prev_error_;
    prev_error_ = error_;
    prev_delta_d_ = delta_d;
    op_value_ = new_op;
    // printf("error = %d \t op_value_ = %d \t " , (int)(error_ * 1000), (int)(op_value_ * 100));
    return op_value_;
}

void VelocityPIDController::resetState() {
    error_ = 0.0f;
    prev_error_ = 0.0f;
    prev_prev_error_ = 0.0f;
    op_value_ = 0.0f;
}
