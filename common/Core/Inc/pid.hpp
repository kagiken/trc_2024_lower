#ifndef PID_HPP
#define PID_HPP

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID制御パラメータ
 *
 * Kp, Ki, Kd: 比例・積分・微分ゲイン  
 * output_min, output_max: 制御出力の下限・上限（例: -1.0～1.0）
 */
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float output_min;
    float output_max;
} PIDParameters;

#ifdef __cplusplus
}
#endif

#endif // PID_HPP
