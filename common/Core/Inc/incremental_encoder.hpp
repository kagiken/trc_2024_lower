#ifndef INCREMENTAL_ENCODER_HPP
#define INCREMENTAL_ENCODER_HPP

#include "tim.h"
#include <cstdint>
#include <cmath>

// 機体座標・オドメトリ用の構造体（x,y座標と姿勢角[度]）
struct point2D {
    float x;      ///< X座標 (m)
    float y;      ///< Y座標 (m)
    float omega;  ///< 姿勢角 (度)
};

// エンコーダ―出力値の構造体（差分と速度）
struct encoder_value {
    int32_t diff;   ///< カウント差分
    float velocity; ///< 速度 (m/s)
};

/**
 * @brief 単一エンコーダ―クラス
 *
 * 1チャネル分のインクリメンタルエンコーダ―の動作を管理します。
 * コンストラクタ引数により、ホイール直径、エッジ数、ギア比、パルス数、
 * およびエンコーダの向き（反転するかどうか）を設定できます。
 */
class IncrementalEncoder {
public:
    /**
     * @brief コンストラクタ
     * @param timer エンコーダ―に接続するタイマーのハンドル
     * @param wheelDiameter ホイール直径 (m) [デフォルト: 0.1016]
     * @param edgeEvaluation エッジ数 [デフォルト: 4.0]
     * @param gearRatio ギア比 [デフォルト: 1.0]
     * @param pulseEncoder パルス数 [デフォルト: 2048.0]
     * @param invertDirection エンコーダの向きを反転する場合は true [デフォルト: false]
     */
    explicit IncrementalEncoder(TIM_HandleTypeDef* timer,
                                float wheelDiameter = 0.1016f,
                                float edgeEvaluation = 4.0f,
                                float gearRatio = 1.0f,
                                float pulseEncoder = 2048.0f,
                                bool invertDirection = false);

    /// タイマーをエンコーダ―モードで開始し、カウンタを初期値にセットする
    void Init();

    /// 現在のカウンタ値との差分を更新し、速度計算を行う
    void Update();

    /// 最新の差分値を取得する
    int32_t getDiff() const;

    /// 計算された速度を取得する
    float getVelocity() const;

    /// 1パルスあたりの移動距離 (m/パルス) を返す
    float getDistancePerPulse() const;

private:
    TIM_HandleTypeDef* timer_;
    int32_t diff_;
    float velocity_;
    uint32_t prevTimestamp_;

    // 各パラメータ
    float wheelDiameter_;
    float edgeEvaluation_;
    float gearRatio_;
    float pulseEncoder_;
    float encoderCoefficient_; // (wheelDiameter_ * M_PI) / (edgeEvaluation_ * pulseEncoder_ * gearRatio_)

    // エンコーダの向き反転フラグ
    bool invertDirection_;
};

#endif // INCREMENTAL_ENCODER_HPP
