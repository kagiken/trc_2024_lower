#include "odometry_calculator.hpp"
#include "BNO055.hpp"
#include <math.h>

float OdometryCalculator::getCurrentYaw() const {
    return BNO055_Get_Euler_Yaw();
}

OdometryCalculator::OdometryCalculator(IncrementalEncoder* encoderForward,
                                           IncrementalEncoder* encoderLateral,
                                           float offsetX, float offsetY)
    : encoderForward_(encoderForward),
      encoderLateral_(encoderLateral),
      offsetX_(-offsetX),
      offsetY_(-offsetY)
{
    Init();
}

void OdometryCalculator::Init() {
    float currentYaw = getCurrentYaw();
    odometry_.omega = currentYaw;
    float rad = currentYaw * (M_PI / 180.0f);
    odometry_.x = -offsetX_ * cosf(rad) + offsetY_ * sinf(rad);
    odometry_.y = -offsetX_ * sinf(rad) - offsetY_ * cosf(rad);
}

void OdometryCalculator::Update() {
    // 各エンコーダ―は既に update() により差分が更新されている前提
    int32_t diffForward = encoderForward_->getDiff();
    int32_t diffLateral = encoderLateral_->getDiff();
    
    // 各エンコーダ―ごとの1パルスあたりの距離を個別に取得
    float distancePerPulseForward = encoderForward_->getDistancePerPulse();
    float distancePerPulseLateral = encoderLateral_->getDistancePerPulse();
    
    float deltaForward = diffForward * distancePerPulseForward;
    float deltaLateral = diffLateral * distancePerPulseLateral;
    
    // 現在のヨー角（度）を取得してラジアン変換
    float currentYaw = getCurrentYaw();
    odometry_.omega = currentYaw;
    float rad = currentYaw * (M_PI / 180.0f);
    
    // ロボットの局所座標系での移動量をグローバル座標に変換
    float deltaX = deltaForward * cosf(rad) - deltaLateral * sinf(rad);
    float deltaY = deltaForward * sinf(rad) + deltaLateral * cosf(rad);
    
    // 内部オドメトリ更新（エンコーダの寄与分）
    odometry_.x += deltaX;
    odometry_.y += deltaY;
}

point2D OdometryCalculator::getOdometry() const {
    // オフセットを現在の姿勢（ヨー角）で回転させ、オドメトリに加える
    float currentYaw = getCurrentYaw();
    float rad = currentYaw * (M_PI / 180.0f);
    float offsetRotatedX = offsetX_ * cosf(rad) - offsetY_ * sinf(rad);
    float offsetRotatedY = offsetX_ * sinf(rad) + offsetY_ * cosf(rad);
    
    point2D result;
    result.x = odometry_.x + offsetRotatedX;
    result.y = odometry_.y + offsetRotatedY;
    result.omega = odometry_.omega;
    return result;
}

void OdometryCalculator::setOffset(float offsetX, float offsetY) {
    offsetX_ = offsetX;
    offsetY_ = offsetY;
}
