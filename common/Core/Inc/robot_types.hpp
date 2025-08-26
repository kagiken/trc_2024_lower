#ifndef ROBOT_TYPES_HPP
#define ROBOT_TYPES_HPP

/**
 * @brief システム動作モード
 */
enum OperatingMode {
    READY,      ///< 準備完了
    OPERATION,  ///< 動作中
    EMERGENCY   ///< 緊急停止
};

/**
 * @brief 制御モード
 */
enum ControlMode {
    WAIT,       ///< 待機
    INITIALIZE, ///< 初期化中
    MANUAL,     ///< マニュアル制御
    AUTO        ///< 自動制御
};

/**
 * @brief 2次元の線形ベクトル
 */
struct LinearVector {
    float x;  ///< x軸成分
    float y;  ///< y軸成分
};

/**
 * @brief 角速度を表す構造体
 */
struct AngularVelocity {
    double omega;  ///< 角速度（単位は用途に応じて）
};

/**
 * @brief ロボットの速度情報（並進および回転）を保持する構造体
 */
struct RobotVelocity {
    LinearVector linear;      ///< 並進速度成分
    AngularVelocity angular;  ///< 回転速度成分
};

/**
 * @brief 極座標でのベクトルを表す構造体
 */
struct PolarVector {
    float norm; ///< 大きさ
    float rad;  ///< 角度（ラジアン）
};

/**
 * @brief ロボットの姿勢（位置と向き）を表す構造体
 */
struct Pose {
    LinearVector linear; ///< 位置情報
    float angle;         ///< 向き（度またはラジアン、用途に応じる）
};

#endif // ROBOT_TYPES_HPP
