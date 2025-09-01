#ifndef STEER_CONTROLLER_HPP
#define STEER_CONTROLLER_HPP

#include <cstdint>
#include "pid_position.hpp"
#include "pid_velocity.hpp"

#define ABS(x) ((x)>0?(x):-(x))

enum class CoordinateSystem : uint8_t {
    ROBOT,  ///< ロボット座標系
    WORLD,  ///< ワールド座標系
};

struct ThreeSteerOutput {
    float wheel;
    float steer;
};
struct FourSteerOutput {
    float wheel;
    float steer;
};

struct SteerOutput {
    float wheel;
    float steer;
};

struct TargetVector {
    float x;
    float y;
    float omega;
};

class SteerController {
public:
    explicit SteerController(float R , float pose,  int32_t inversion, const PIDParameters& velParams, const PIDParameters& posParams);
    ThreeSteerOutput computeOutput(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle,bool reset);
    FourSteerOutput computeOutput_4(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle);
    SteerOutput computeOutput_normal(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle);
    bool checkRotationInitFlag(double rotation);
    float normalize(float rad);
    float normalize2(float rad);
    TargetVector computeSteerVector(float data_x,float data_y, float data_omega);
    void steer_init();
private:
    bool init_flag_ = true;
    float R_;
    float pose_;
    int32_t inversion_ = 1;
    float prev_vx_;
    float prev_vy_;
    float prev_omega_;
    VelocityPIDController pidvel_;
    PositionPIDController pidpos_;
    ThreeSteerOutput outputs_;
    FourSteerOutput outputs_4;
    SteerOutput outputs_1;

    enum InitState {
    INIT_STARTUP,       // 起動直後の初期化
    RUNNING_WITH_SAFETY // 通常運転（安全装置のみ）
};
    InitState init_state_ ; 
};

#endif // STEER_CONTROLLER_HPP