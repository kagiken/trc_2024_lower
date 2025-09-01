#include "steer_controller.hpp"
#include "uart_controller.hpp"
#include <cmath>
#include "stdio.h"

SteerController::SteerController(float R , float pose, int32_t inversion, const PIDParameters& velParams, const PIDParameters& posParams)
    :R_(R),
    pose_(pose),
    inversion_(inversion),
    init_flag_(false),
    prev_vx_(0),
    prev_vy_(0),
    prev_omega_(0),
    pidvel_(velParams, 0.01f),
    pidpos_(posParams, 0.01f)     
{
}

ThreeSteerOutput SteerController::computeOutput(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle, bool reset) {
    ThreeSteerOutput targets;
    float normalized_deg, normalized2_deg, inverse, correction;
    
    float vx_steer = vx;
    float vy_steer = vy;
    float omega_steer = omega  * inversion_ ;
    float chassis_rad  = chassis_angle * (M_PI / 180);
    TargetVector steer_v = computeSteerVector(vx_steer, vy_steer, omega_steer);

    if(coordSystem == CoordinateSystem::WORLD){
        observed_rad = observed_rad - chassis_rad;
        correction = chassis_rad;
    }else{
        correction = 0;
    }
    

    // targets.steer =  atan2(steer_v.x,steer_v.y);
    targets.steer = atan2((steer_v.x + (R_ * steer_v.omega) * sinf(pose_ -  correction)) , (steer_v.y + (R_ * steer_v.omega) * cosf(pose_ - correction)));

    // printf("vx = %d\t vy = %d\t target_deg = %d\t\n\r" ,(int)(vx * 100),(int)(vy*100),(int)(targets.steer * 180/PI));
    targets.wheel = sqrt(pow(vx_steer + (R_ * omega_steer) * sinf(pose_), 2) + pow(vy_steer + (R_ * omega_steer) * cosf(pose_), 2));

    normalized_deg = normalize(targets.steer - observed_rad);
    normalized2_deg = normalize2(targets.steer - observed_rad);
    // printf("vx = %d\t vy = %d\t target_deg = %d\t omega_steer = %d\t\n\r" ,(int)(vx * 100),(int)(vy*100),(int)(normalized_deg),(int)(omega_steer));
    if (ABS(normalized2_deg - normalized_deg) <= 90){
        inverse = 1;
    }else{
        inverse = -1;
    }

    if(init){
        outputs_.steer = -pidpos_.computeControl(observed_rad * 180 / M_PI, 0);
    }else{
        if(reset){
            outputs_.steer = pidpos_.computeControl(0, observed_rad);
            outputs_.wheel = 0.0;
        }else{
            outputs_.steer = pidpos_.computeControl(normalized_deg, 0);
        }
    }
     outputs_.wheel = pidvel_.computeControlOldType(inverse * targets.wheel, observed_velo);

    return outputs_;
}

FourSteerOutput SteerController::computeOutput_4(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle) {
    FourSteerOutput targets;
    float normalized_deg, normalized2_deg, inverse, correction;
    
    float vx_steer = vx;
    float vy_steer = vy;
    float omega_steer = omega * inversion_;
    float chassis_rad  = chassis_angle * (M_PI / 180);
    TargetVector steer_v = computeSteerVector(vx_steer, vy_steer, omega_steer);
    if(coordSystem == CoordinateSystem::WORLD){
        observed_rad = observed_rad - chassis_rad;
        correction = chassis_rad;
    }else{
        correction = 0;
    }
    targets.steer = atan2((steer_v.x + (R_ * steer_v.omega) * sinf(pose_ -  correction)) , (steer_v.y + (R_ * steer_v.omega) * cosf(pose_ - correction)));
    targets.wheel = sqrt(pow(vx_steer + (R_ * omega_steer) * sinf(pose_), 2) + pow(vy_steer + (R_ * omega_steer) * cosf(pose_), 2));

    normalized_deg = normalize(targets.steer - observed_rad);
    normalized2_deg = normalize2(targets.steer - observed_rad);
    if (ABS(normalized2_deg - normalized_deg) <= 90){
        inverse = 1;
    }else{
        inverse = -1;
    }
    outputs_4.wheel = pidvel_.computeControlOldType(inverse * targets.wheel, observed_velo);
    if(init){
        outputs_4.steer = -pidpos_.computeControl(observed_rad * 180 / M_PI, 0);
    }else{
        outputs_4.steer = pidpos_.computeControl(normalized_deg, 0);
    }

    return outputs_4;
}

// SteerOutput SteerController::computeOutput_normal(float observed_rad , float observed_velo, bool init, float vx, float vy, float omega,CoordinateSystem coordSystem,float chassis_angle){

// StickData ps3 = {0};
// SteerOutput targets;
// float normalized_deg, normalized2_deg, inverse, correction;
// float Max_Velocity = 1.0;
// float Max_Omega = 1.0;
// float vx_steer = vx;
// float vy_steer = vy;
// float omega = 0;
// float Velocity = 0;
// float rad = 0;
// float omega_steer = omega * inversion_;
// float chassis_rad  = chassis_angle * (M_PI / 180);
// TargetVector steer_v = computeSteerVector(vx_steer, vy_steer, omega_steer);

// omega = ps3.left_analog_x * Max_Omega / 128;
// float tx =  (ps3.left_analog_x * Max_Velocity) / 128;
// float ty =  (-ps3.left_analog_y * Max_Velocity) / 128;
// Velocity = (float)sqrt(tx *tx + ty * ty);
// rad = -atan2(tx,ty) * 180/PI;

// normalized_deg = normalize(targets.steer - observed_rad);
// normalized2_deg = normalize2(targets.steer - observed_rad);

//     if (ABS(normalized2_deg - normalized_deg) <= 90){
//         inverse = 1;
//     }else{
//         inverse = -1;
//     }
//     outputs_.wheel = pidvel_.computeControlOldType(inverse * targets.wheel, observed_velo);
//     if(init){
//         outputs_.steer = -pidpos_.computeControl(observed_rad * 180 / M_PI, 0);
//     }else{
//         outputs_.steer = pidpos_.computeControl(normalized_deg, 0);
//     }

//     return outputs_1;
// }



bool SteerController::checkRotationInitFlag(double rotation){
    switch (init_state_) {
        case INIT_STARTUP:
            // 起動後は必ずゼロ度に戻す
            if (fabs(rotation) > 0.5) {
                init_flag_ = true;   // 初期化中
            } else {
                init_flag_ = false;  // 初期化完了
                init_state_ = RUNNING_WITH_SAFETY; // 通常モードへ
            }
            break;

        case RUNNING_WITH_SAFETY:
            if(fabs(rotation) > 5){
                init_flag_ = true;
            }else if(fabs(rotation) > 0.5 && init_flag_ == true){
                init_flag_ = true;
            }else{
                init_flag_ =  false;
            }
            break;
    }
    // printf("init_flag = %d\t state = %d\t rotation = %d\t\n\r",(int)init_flag_,(int)init_state_,(int)(rotation*180));
    return init_flag_;
}

float SteerController::normalize(float theta)
{
	theta = atan2(sinf(theta), cosf(theta));
	if (theta > M_PI_2)
	{
		theta -= M_PI;
	}
	else if (theta < -M_PI_2)
	{
		theta += M_PI;
	}
	return theta * 180 / M_PI;
}

float SteerController::normalize2(float theta)
{
	return atan2(sinf(theta), cosf(theta)) * 180 / M_PI;
}

TargetVector SteerController::computeSteerVector(float data_x,float data_y, float data_omega){
    TargetVector v;
    if(data_x == 0 && data_y == 0 && data_omega == 0){
        v.x = prev_vx_;
        v.y = prev_vy_;
        v.omega = prev_omega_;
    }else{
        v.x = data_x;
        v.y = data_y;
        v.omega = data_omega;
    }
    prev_vx_ = v.x;
    prev_vy_ = v.y;
    prev_omega_ = v.omega;
    return v;
}


void SteerController::steer_init() {
    init_state_ = INIT_STARTUP;
    init_flag_ = true;
    prev_vx_ = prev_vy_ = prev_omega_ = 0.0f;
}