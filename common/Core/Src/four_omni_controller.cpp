#include "four_omni_controller.hpp"
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

FourOmniController::FourOmniController(float R)
    : R_(R)
{
}

FourWheelSpeeds FourOmniController::computeWheelSpeeds(float vx, float vy, float omega,
                                                         CoordinateSystem coordSystem,
                                                         float chassis_angle) {
    // ROBOT座標系の場合は chassis_angle は無視
    float local_vx = vx;
    float local_vy = vy;
    
    FourWheelSpeeds speeds;
    if (coordSystem == CoordinateSystem::ROBOT) {
        float factor = sqrtf(2.0f) * 0.5f; // √2/2 ≒ 0.707
        // 各輪の速度計算（前右、前左、後左、後右）
        speeds.wheel0 = - (local_vx * factor) + (local_vy * factor) - (R_ * omega);  // Front Right
        speeds.wheel1 = - (local_vx * factor) - local_vy * factor - (R_ * omega);  // Front Left
        speeds.wheel2 = (local_vx * factor) - (local_vy * factor) - (R_ * omega); // Rear Left
        speeds.wheel3 = (local_vx * factor) + (local_vy * factor) - (R_ * omega); // Rear Right
    }else if(coordSystem == CoordinateSystem::WORLD){
        // 各輪の速度計算（前右、前左、後左、後右）
        speeds.wheel0 = (local_vx * cosf((chassis_angle + 135) * (M_PI / 180))) + (local_vy * sinf((chassis_angle + 135) * (M_PI / 180))) - (R_ * omega);  // Front Right
        speeds.wheel1 = (local_vx * cosf((chassis_angle + 225) * (M_PI / 180))) + (local_vy * sinf((chassis_angle + 225) * (M_PI / 180))) - (R_ * omega);  // Front Left
        speeds.wheel2 = (local_vx * cosf((chassis_angle + 315) * (M_PI / 180))) + (local_vy * sinf((chassis_angle + 315) * (M_PI / 180))) - (R_ * omega); // Rear Left
        speeds.wheel3 = (local_vx * cosf((chassis_angle + 45) * (M_PI / 180))) + (local_vy * sinf((chassis_angle + 45) * (M_PI / 180))) - (R_ * omega); // Rear Right
    }
    
    return speeds;
}
