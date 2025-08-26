#ifndef FOUR_OMNI_CONTROLLER_HPP
#define FOUR_OMNI_CONTROLLER_HPP

#include <cstdint>
#include "steer_controller.hpp"
/**
 * @brief 座標系を示す列挙型
 *
 * ROBOT座標系の場合、機体前方が x 軸、右側が負、左側が正とします。
 * WORLD座標系の場合、グローバルな座標系として chassis_angle による変換が行われます。
 */
// enum class CoordinateSystem : uint8_t {
//     ROBOT,  ///< ロボット座標系
//     WORLD   ///< ワールド座標系
// };

/**
 * @brief 4輪オムニの各輪の目標速度を保持する構造体
 *
 * 各メンバの対応は以下の通り：
 * - wheel0: 前右 (Front Right) ホイール
 * - wheel1: 前左 (Front Left) ホイール
 * - wheel2: 後左 (Rear Left) ホイール
 * - wheel3: 後右 (Rear Right) ホイール
 *
 * 単位は、キネマティクス計算に合わせた任意の速度単位（例：m/s）となります。
 */
struct FourWheelSpeeds {
    float wheel0; ///< Front Right wheel speed
    float wheel1; ///< Front Left  wheel speed
    float wheel2; ///< Rear Left   wheel speed
    float wheel3; ///< Rear Right  wheel speed
};

/**
 * @brief FourOmniController クラス
 *
 * このクラスは、機体の目標x速度 (vx)、y速度 (vy) および旋回速度 (omega) を入力として、
 * 4輪オムニロボットの各ホイールの目標速度を計算して返します。
 *
 * - ROBOT座標系の場合、入力 vx, vy はそのまま使用され、chassis_angle は無視されます。
 * - WORLD座標系の場合は、chassis_angle を用いて入力速度をロボット座標系に変換します。
 *
 * ※ 注意：今回、前後方向および旋回方向は問題なく動作しているものの、
 * 左右方向（y成分）が反対になっているとの指摘を受けたため、
 * 内部で local_vy の符号を反転（corrected_vy = -local_vy）して計算しています。
 *
 * 計算式の一例（各項に √2/2 ≒ 0.707 を掛ける）：
 *
 * \f[
 *   \begin{array}{rcl}
 *   v_{front\_right} &=& v_x \cdot 0.707 - v_y \cdot 0.707 - R \cdot \omega, \\
 *   v_{front\_left}  &=& v_x \cdot 0.707 + v_y \cdot 0.707 - R \cdot \omega, \\
 *   v_{rear\_left}   &=& -v_x \cdot 0.707 + v_y \cdot 0.707 - R \cdot \omega, \\
 *   v_{rear\_right}  &=& -v_x \cdot 0.707 - v_y \cdot 0.707 - R \cdot \omega.
 *   \end{array}
 * \f]
 *
 * （実際のホイール配置に応じ、必要に応じて定数 R や符号は調整してください。）
 */
class FourOmniController {
public:
    /**
     * @brief コンストラクタ
     * @param R タイヤまでの距離または影響する定数（m）
     */
    explicit FourOmniController(float R);

    /**
     * @brief 各輪の目標速度を計算する
     *
     * @param vx 目標 x 速度（m/s）
     * @param vy 目標 y 速度（m/s）
     * @param omega 目標旋回速度（rad/s）
     * @param coordSystem 座標系。既定は ROBOT 座標系。
     * @param chassis_angle 機体の現在角度（rad）。WORLD座標系の場合に利用され、ROBOT座標系の場合は 0.0f が使われます。
     * @return FourWheelSpeeds 各ホイールの目標速度
     */
    FourWheelSpeeds computeWheelSpeeds(float vx, float vy, float omega,
                                         CoordinateSystem coordSystem = CoordinateSystem::ROBOT,
                                         float chassis_angle = 0.0f);
    
private:
    float R_;  ///< タイヤまでの距離（m）
};

#endif // FOUR_OMNI_CONTROLLER_HPP
