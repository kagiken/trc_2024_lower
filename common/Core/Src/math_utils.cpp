#include "math_utils.hpp"

/**
 * @brief 度単位の角度を正規化する関数
 */
float normalizeDeg(float theta) {
    // 入力をラジアンに変換しnormalizeRad()で正規化後、度に戻す
    return normalizeRad(theta * DEG_TO_RAD) * RAD_TO_DEG;
}

/**
 * @brief ラジアン単位の角度を正規化して -π～π に変換する関数
 */
float normalizeRad(float theta) {
    // atan2による正規化：-π～π の範囲に収める
    theta = std::atan2(std::sin(theta), std::cos(theta));
    // 補正（必要に応じて）
    if (theta > M_PI_2) {
        theta -= M_PI;
    } else if (theta < -M_PI_2) {
        theta += M_PI;
    }
    return theta;
}

/**
 * @brief ラジアン単位の角度の回転を正規化する関数
 */
float normalizeRotate(float theta) {
    // 2倍回転させた後、正規化して元に戻す
    return normalizeRad(theta * 2 * M_PI) / (2 * M_PI);
}

/**
 * @brief 度単位の角度を正規化する関数（別実装例）
 */
float normalizeDeg2(float theta) {
    return normalizeRad2(theta * DEG_TO_RAD) * RAD_TO_DEG;
}

/**
 * @brief ラジアン単位の角度を正規化して -π～π に変換する関数（別実装例）
 */
float normalizeRad2(float theta) {
    return std::atan2(std::sin(theta), std::cos(theta));
}

/**
 * @brief ラジアン単位の角度の回転を正規化する関数（別実装例）
 */
float normalizeRotate2(float theta) {
    return normalizeRad2(theta * 2 * M_PI) / (2 * M_PI);
}

/**
 * @brief 2次元ベクトルのノルムを計算する関数
 */
float getNorm(float x, float y) {
    return std::sqrt(x * x + y * y);
}

/**
 * @brief 線形ベクトルを指定角度だけ回転させる関数
 */
LinearVector rotateVector(LinearVector vector, float degree) {
    float angle = degree * DEG_TO_RAD;
    LinearVector result;
    result.x = vector.x * std::cos(angle) - vector.y * std::sin(angle);
    result.y = vector.x * std::sin(angle) + vector.y * std::cos(angle);
    return result;
}

/**
 * @brief ロボットの速度情報を回転させる関数
 */
RobotVelocity rotateVelocity(RobotVelocity velocity, float degree) {
    RobotVelocity result;
    result.linear = rotateVector(velocity.linear, degree);
    // 角速度はそのまま（または必要に応じて符号反転等の処理を行う）
    result.angular = velocity.angular;
    return result;
}

/**
 * @brief ロボットの速度情報を生成する関数
 */
RobotVelocity generateVelocity(float x, float y, float omega) {
    RobotVelocity result;
    result.linear.x = x;
    result.linear.y = y;
    result.angular.omega = omega;
    return result;
}
