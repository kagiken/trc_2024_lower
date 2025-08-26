#ifndef PID_VELOCITY_HPP
#define PID_VELOCITY_HPP

#include "pid.hpp"

/**
 * @brief 速度型PIDコントローラクラス
 *
 * 目標値と実測値の速度誤差から制御出力（通常 -1.0～1.0）を算出する
 */
class VelocityPIDController {
public:
    // 6引数コンストラクタ
    VelocityPIDController(float kp, float ki, float kd, float dt,
                          float output_min = -1.0f, float output_max = 1.0f);
    // オーバーロード：PIDParameters と dt を指定
    VelocityPIDController(const PIDParameters& params, float dt);

    float computeControl(float target, float observed);
    float computeControlOldType(float target, float observed);
    void resetState();

private:
    float kp_;
    float ki_;
    float kd_;
    float dt_;
    float output_min_;
    float output_max_;

    float error_;
    float prev_error_;
    float prev_prev_error_;
    float prev_delta_d_;
    float op_value_;

public:
    float getKp() const { return kp_; }
    float getKi() const { return ki_; }
    float getKd() const { return kd_; }
    float getDt() const { return dt_; }
    float getOutputMin() const { return output_min_; }
    float getOutputMax() const { return output_max_; }
    void setOpValue(float op_value) { op_value_ = op_value; }
};

#endif // PID_VELOCITY_HPP
