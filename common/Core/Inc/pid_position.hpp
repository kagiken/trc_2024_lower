#ifndef PID_POSITION_HPP
#define PID_POSITION_HPP

#include "pid.hpp"

/**
 * @brief 位置型PIDコントローラクラス
 *
 * 目標位置と実測位置から制御出力を算出します。
 */
class PositionPIDController {
public:
    PositionPIDController(float kp, float ki, float kd, float dt,
                          float output_min = -1.0f, float output_max = 1.0f);
    PositionPIDController(const PIDParameters& params, float dt);

    float computeControl(float target, float observed);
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
    float sum_error_;
    float op_value_;
};

#endif // PID_POSITION_HPP
