#include "incremental_encoder.hpp"
#include <math.h>

IncrementalEncoder::IncrementalEncoder(TIM_HandleTypeDef* timer,
                                       float wheelDiameter,
                                       float edgeEvaluation,
                                       float gearRatio,
                                       float pulseEncoder,
                                       bool invertDirection)
    : timer_(timer),
      diff_(0),
      velocity_(0.0f),
      prevTimestamp_(HAL_GetTick()),
      wheelDiameter_(wheelDiameter),
      edgeEvaluation_(edgeEvaluation),
      gearRatio_(gearRatio),
      pulseEncoder_(pulseEncoder),
      encoderCoefficient_((wheelDiameter_ * M_PI) / (edgeEvaluation_ * pulseEncoder_ * gearRatio_)),
      invertDirection_(invertDirection) {}

void IncrementalEncoder::Init() {
    HAL_TIM_Encoder_Start(timer_, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(timer_, 0x7FFF);
    prevTimestamp_ = HAL_GetTick();
}

void IncrementalEncoder::Update() {
    uint32_t currentTime = HAL_GetTick();
    int32_t count = __HAL_TIM_GET_COUNTER(timer_);
    int32_t rawDiff = count - 0x7FFF;
    __HAL_TIM_SET_COUNTER(timer_, 0x7FFF);
    diff_ = invertDirection_ ? -rawDiff : rawDiff;
    uint32_t dt = currentTime - prevTimestamp_;
    if (dt == 0) dt = 1;
    // 速度 (m/s) = 差分 * encoderCoefficient_ * (1000/dt)
    velocity_ = static_cast<float>(diff_) * encoderCoefficient_ * (1000.0f / dt);
    prevTimestamp_ = currentTime;
}

int32_t IncrementalEncoder::getDiff() const {
    return diff_;
}

float IncrementalEncoder::getVelocity() const {
    return velocity_;
}

float IncrementalEncoder::getDistancePerPulse() const {
    return encoderCoefficient_;
}
