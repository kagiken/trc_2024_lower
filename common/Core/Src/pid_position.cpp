#include "pid_position.hpp"
#include <algorithm>

PositionPIDController::PositionPIDController(float kp, float ki, float kd, float dt,
                                               float output_min, float output_max)
    : kp_(kp), ki_(ki), kd_(kd), dt_(dt),
      output_min_(output_min), output_max_(output_max),
      error_(0.0f), prev_error_(0.0f), sum_error_(0.0f), op_value_(0.0f)
{
}

PositionPIDController::PositionPIDController(const PIDParameters& params, float dt)
    : PositionPIDController(params.Kp, params.Ki, params.Kd, dt, params.output_min, params.output_max)
{
}

float PositionPIDController::computeControl(float target, float observed) {
    error_ = target - observed;
    sum_error_ += (prev_error_ + error_) / 2.0f * dt_;
    float p_term = kp_ * error_;
    float i_term = ki_ * sum_error_;
    float d_term = kd_ * (error_ - prev_error_) / dt_;
    float output = p_term + i_term + d_term;
    if ((output > output_max_ && error_ > 0.0f) ||
        (output < output_min_ && error_ < 0.0f)) {
        sum_error_ -= (prev_error_ + error_) / 2.0f * dt_;
        output = p_term + ki_ * sum_error_ + d_term;
    }
    output = std::max(output_min_, std::min(output, output_max_));
    prev_error_ = error_;
    op_value_ = output;
    return op_value_;
}

void PositionPIDController::resetState() {
    error_ = 0.0f;
    prev_error_ = 0.0f;
    sum_error_ = 0.0f;
    op_value_ = 0.0f;
}
