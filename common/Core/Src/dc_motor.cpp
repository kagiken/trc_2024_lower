#include "dc_motor.hpp"
#include <cmath>
#include <algorithm>
#include <cstdio>

DCMotor::DCMotor(TIM_HandleTypeDef* htim, uint32_t channel,
                 GPIO_TypeDef* gpioPort0, uint16_t gpioPin0,
                 GPIO_TypeDef* gpioPort1, uint16_t gpioPin1,
                 const PIDParameters& pidParams,
                 bool invertOutput)
    : htim_(htim), channel_(channel),
      gpioPort0_(gpioPort0), gpioPin0_(gpioPin0),
      gpioPort1_(gpioPort1), gpioPin1_(gpioPin1),
      pid_(pidParams, 0.01f), // dtを0.01秒（10ms）として設定
      targetPercentage_(0.0f), measuredSpeed_(0.0f),
      invertOutput_(invertOutput)
{
}

void DCMotor::SetCompare(int compare, int direction) {
    output_ = compare;
    direction_ = invertOutput_ ? -direction : direction;
    if(output_ == 0) {
        HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
        HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
    } else if(direction_ > 0) {
        HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
        HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(htim_, channel_, compare);
}

void DCMotor::SetOutput(float percentage) {
    targetPercentage_  = percentage;
    if(GetControlMode() == MotorControlMode::PWM) {
        targetPercentage_ = invertOutput_ ? -percentage : percentage;
        float absPerc = std::fabs(targetPercentage_);
        direction_ = (targetPercentage_ >= 0) ? 1 : -1;
        if(absPerc == 0.0f) {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
        } else if(direction_ > 0) {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_RESET);
        }
        output_ = static_cast<int>(__HAL_TIM_GET_AUTORELOAD(htim_) * (absPerc / 100.0f) * 0.95f); // MD10Cを使う内は0.95をかけて95%に制限
        __HAL_TIM_SET_COMPARE(htim_, channel_, output_);
    }
    // PIDモードの場合は UpdateFeedback() 内で制御出力が計算されます。
}

void DCMotor::UpdateFeedback(float measured) {
    measuredSpeed_ = measured;
    if(GetControlMode() == MotorControlMode::VELOCITY_PID) {
        float pidOutput = pid_.computeControl(targetPercentage_, measuredSpeed_);
        pidOutput = invertOutput_ ? -pidOutput : pidOutput;
        pidOutput = std::max(-100.0f, std::min(pidOutput, 100.0f));
        direction_ = (pidOutput >= 0) ? 1 : -1;
        float absPerc = std::fabs(pidOutput);
        if(absPerc == 0.0f) {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
        } else if(direction_ > 0) {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
            HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_RESET);
        }
        output_ = static_cast<int>(htim_->Init.Period * (absPerc / 100.0f));
        __HAL_TIM_SET_COMPARE(htim_, channel_, output_);
    }
}

void DCMotor::Init() {
    HAL_TIM_PWM_Start(htim_, channel_);
    HAL_GPIO_WritePin(gpioPort0_, gpioPin0_, GPIO_PIN_SET);
    HAL_GPIO_WritePin(gpioPort1_, gpioPin1_, GPIO_PIN_SET);
}