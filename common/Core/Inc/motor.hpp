#ifndef MOTOR_HPP
#define MOTOR_HPP

#ifdef __cplusplus
#include <cstdint>

/**
 * @brief モーター制御モード
 */
enum class MotorControlMode : uint8_t {
    PWM,          ///< オープンループPWM制御
    VELOCITY_PID, ///< 速度PID制御
    POSITION_PID  ///< 位置PID制御
};

/**
 * @brief Motor 抽象基底クラス
 *
 * すべてのモーター出力用クラスはこのインターフェースを実装し、
 * SetOutput() で -100〜100% の指令値を設定できるようにします。
 * また、内部で制御モード（PWM／PID）を選択できるようにしています。
 */
class Motor {
public:
    Motor(bool reverse = false)
        :reverse_(reverse), controlMode_(MotorControlMode::PWM){}
    virtual ~Motor() {}
    virtual void SetOutput(float percentage) = 0;
    virtual float GetOutputPercentage() const = 0;
    virtual void UpdateFeedback(float measured) { }
    
    void SetControlMode(MotorControlMode mode) { controlMode_ = mode; }
    MotorControlMode GetControlMode() const { return controlMode_; }
    
protected:
    bool reverse_ = false;
    MotorControlMode controlMode_ = MotorControlMode::PWM;
};

#endif // __cplusplus

#endif // MOTOR_HPP
