#ifndef DC_MOTOR_HPP
#define DC_MOTOR_HPP

#include "motor.hpp"
#include "tim.h"
#include "gpio.h"
#include "pid_velocity.hpp"

/**
 * @brief DCMotor クラス
 *
 * PWM出力とGPIO方向制御によるDCモーター駆動。制御モードがPWMの場合は直接出力、
 * VELOCITY_PIDの場合は内部の速度型PIDによる制御出力を用います。
 */
class DCMotor : public Motor {
public:
    // 出力反転フラグを指定できるように、追加パラメータ invertOutput（デフォルトは false）
    DCMotor(TIM_HandleTypeDef* htim, uint32_t channel,
            GPIO_TypeDef* gpioPort0, uint16_t gpioPin0,
            GPIO_TypeDef* gpioPort1, uint16_t gpioPin1,
            const PIDParameters& pidParams,
            bool invertOutput = false);
    virtual ~DCMotor() {}

    void SetCompare(int compare, int direction);
    void SetOutput(float percentage) override;
    float GetOutputPercentage() const override { return targetPercentage_; }
    void UpdateFeedback(float measured) override;
    void Init();

    bool IsInverted() const { return invertOutput_; }
    int getOutput() const { return output_; }
    int getDirection() const { return invertOutput_ ? -direction_ : direction_; }
    void setPIDOpValue(float op_value) { pid_.setOpValue(op_value); }

private:
    TIM_HandleTypeDef* htim_;
    uint32_t channel_;
    GPIO_TypeDef* gpioPort0_;
    uint16_t gpioPin0_;
    GPIO_TypeDef* gpioPort1_;
    uint16_t gpioPin1_;
    int output_;
    int direction_;

    VelocityPIDController pid_;
    float targetPercentage_;
    float measuredSpeed_;
    bool invertOutput_;
};

#endif // DC_MOTOR_HPP
