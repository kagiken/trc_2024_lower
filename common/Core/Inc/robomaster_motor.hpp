#ifndef ROBOMASTER_MOTOR_HPP
#define ROBOMASTER_MOTOR_HPP

#include "motor.hpp"
#include "pid_velocity.hpp"
#include "pid_position.hpp"
#include "pid.hpp"
#include <cstdint>

/**
 * @brief RobomasterMotor クラス
 *
 * 各ロボマスター用モーターは内部に速度型PIDと位置型PIDの両方を持ち、
 * 制御モードに応じた出力を算出します。また、個別の変換パラメータ（ギア比、タイヤ径）と
 * CANからのフィードバック情報（生値および変換後値、さらに総回転角）を保持します。
 */
class RobomasterMotor : public Motor {
public:
    /**
     * @brief コンストラクタ
     * @param channelIndex モーターのチャンネル番号 (0～7)
     * @param gearRatio 初期ギア比（デフォルト1.0）
     * @param tireDiameter 初期タイヤ径 (m)（デフォルト0.1016）
     * @param velParams 速度PIDパラメータ
     * @param posParams 位置PIDパラメータ
     * @param dt 制御周期（秒）
     * @param reverse 出力反転フラグ（true のとき出力が反転）
     */
    RobomasterMotor(uint8_t channelIndex, float gearRatio = 1.0f, float tireDiameter = 0.1016f,
                    const PIDParameters& velParams = {1.0f, 0.0f, 0.0f, -1.0f, 1.0f},
                    const PIDParameters& posParams = {2.0f, 0.2f, 0.1f, -1.0f, 1.0f},
                    float dt = 0.01f,
                    bool reverse = false);
    virtual ~RobomasterMotor() {}

    // ユーザー用インターフェース：パーセンテージで出力指令を設定
    void SetOutput(float percentage) override;
    // 内部用：生の出力コマンド値を設定（必要に応じて利用）
    void SetRawOutput(int16_t output);
    float GetOutputPercentage() const override { return targetPercentage_; }
    int16_t getCommand() const;

    // 総角度リセット
    void ResetTotalAngle();
    
    // 目標値設定（PIDの場合）
    void SetTargetAngle(float angle);
    void SetTargetSpeed(float speed);
    
    // PID制御用フィードバック更新（非CANの場合）
    void UpdateFeedback(float measured) override;
    
    // CANから受信したフィードバックデータを更新
    void UpdateFeedbackFromCAN(const uint8_t rx_data[8]);

    // ギア比・タイヤ径設定
    void SetGearRatio(float gearRatio);
    void SetTireDiameter(float tireDiameter);
    float getGearRatio() const;
    float getTireDiameter() const;

    // フィードバック取得用ゲッター
    uint16_t GetRawAngle() const { return raw_angle_; }
    int16_t GetRawSpeed() const { return raw_speed_; }
    int16_t GetRawCurrent() const { return raw_current_; }
    uint8_t GetTemperature() const { return temperature_; }
    float GetConvertedAngle() const { return converted_angle_; }
    float GetConvertedRPM() const { return converted_rpm_; }
    float GetConvertedAngularVelocity() const { return converted_angular_velocity_; }
    float GetConvertedLinearSpeed() const { return converted_linear_speed_; }
    float GetTotalAngle() const { return total_angle_; }

private:
    uint8_t channelIndex_;
    float gearRatio_;
    float tireDiameter_;
    int16_t command_;
    float targetPercentage_; // PWMモード入力
    float targetAngle_;      // 位置PID用目標角度（deg）
    float targetSpeed_;      // 速度PID用目標速度

    VelocityPIDController velPID_;
    PositionPIDController posPID_;
    
    float measuredValue_;

    // CANフィードバック情報（最新の生データと変換後の値）
    uint16_t raw_angle_;
    int16_t raw_speed_;
    int16_t raw_current_;
    uint8_t temperature_;
    float converted_angle_;
    float converted_rpm_;
    float converted_angular_velocity_;
    float converted_linear_speed_;

    // 総回転角の管理用（deg単位）
    float total_angle_;
    uint16_t last_raw_angle_;
    bool first_feedback_;
};

#endif // ROBOMASTER_MOTOR_HPP
