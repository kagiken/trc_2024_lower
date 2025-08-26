#ifndef ODOMETRY_CALCULATOR_HPP
#define ODOMETRY_CALCULATOR_HPP

#include "incremental_encoder.hpp"

/**
 * @brief オドメトリ（ロボットの座標と姿勢角）を計算するクラス
 *
 * 前方エンコーダ―と横方向エンコーダ―の出力（差分値）と現在のヨー角（外部センサから取得）を用いて、
 * 機体中心の座標 (x, y) と姿勢角 (ω, 度) を更新します。  
 * また、エンコーダ―設置位置のオフセットを設定できるようにします。
 */
class OdometryCalculator {
public:
    /**
     * @brief コンストラクタ
     * @param encoderForward 前方エンコーダ―へのポインタ
     * @param encoderLateral 横方向エンコーダ―へのポインタ
     * @param offsetX エンコーダ―設置位置のX方向オフセット (m)（機体中心からの相対位置）
     * @param offsetY エンコーダ―設置位置のY方向オフセット (m)
     */
    OdometryCalculator(IncrementalEncoder* encoderForward,
                       IncrementalEncoder* encoderLateral,
                       float offsetX = 0.0f, float offsetY = 0.0f);

    /**
     * @brief オドメトリの初期化
     *
     * オフセットと機体角度を用いて、
     * 内部の座標を初期化します。
     */
    void Init();

    /**
     * @brief オドメトリ更新処理
     *
     * 各エンコーダ―の差分値と、BNO055等から取得する現在のヨー角（度）を用いて、
     * 内部の座標を更新します。
     */
    void Update();

    /**
     * @brief 現在のオドメトリを取得する
     * @return point2D 構造体（x, y, ω[度]）
     */
    point2D getOdometry() const;

    /**
     * @brief オフセットの再設定
     * @param offsetX 新しいXオフセット (m)
     * @param offsetY 新しいYオフセット (m)
     */
    void setOffset(float offsetX, float offsetY);

private:
    IncrementalEncoder* encoderForward_;
    IncrementalEncoder* encoderLateral_;
    point2D odometry_;   // 内部的に更新される座標（エンコーダ寄与分）
    float offsetX_;      // エンコーダ設置オフセット（X方向）
    float offsetY_;      // エンコーダ設置オフセット（Y方向）

    /**
     * @brief 現在のヨー角（度）を取得する
     * ※ 外部センサ（BNO055など）から取得する関数。実装済みと仮定。
     * @return ヨー角 (度)
     */
    float getCurrentYaw() const;
};

#endif // ODOMETRY_CALCULATOR_HPP
