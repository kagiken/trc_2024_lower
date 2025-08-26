#ifndef MULTI_ENCODER_ESTIMATOR_HPP
#define MULTI_ENCODER_ESTIMATOR_HPP

#include <cmath>
#include <algorithm>
#include <limits>

/**
 * @brief エンコーダ値から絶対位置を推定するクラス
 *
 * センサ１（直接接続）とセンサ２（ギア比経由）のエンコーダ値（0～encoder_resolution_-1）
 * から、絶対パルス数および回転数を推定します。  
 * ギア比やエンコーダの分解能、候補探索の上限（最大回転数）および許容誤差は
 * コンストラクタやアクセサで変更可能です。
 */
class MultiEncoderEstimator {
public:
    /**
     * @brief コンストラクタ
     * 
     * @param encoderRes エンコーダの分解能（1回転あたりのパルス数）
     * @param gearRatio ギア比（例: 18.0/19.0）
     * @param maxRotations 候補探索の上限となる回転数 基本的に周期と同一値（例: 19回転分）
     * @param errorThreshold 許容するパルス単位の誤差
     */
    MultiEncoderEstimator(int encoderRes = 16384, double gearRatio = 18.0/19.0, int maxRotations = 19, int errorThreshold = 500);

    /**
     * @brief センサ値から絶対パルス数を推定する
     *
     * センサ１の値を基準に候補
     * \f$ n = \text{sensor1} + k \times \text{encoder\_resolution} \quad (k=0,1,\dots,\text{maxRotations}-1) \f$
     * を生成し、各候補についてセンサ２の予測値と実測値の環状差を計算します。  
     * 最も誤差が小さい候補が許容誤差内であれば、その候補を絶対パルス数として採用します。
     * 
     * @param sensor1 センサ１のモジュロ値（0～encoder_resolution_-1）
     * @param sensor2 センサ２のモジュロ値（0～encoder_resolution_-1）
     * @param estimatedPulses 推定された絶対パルス数（結果として返す）
     * @return true 推定成功
     * @return false 許容誤差内の候補が見つからなかった場合
     */
    bool estimateAbsolutePulses(int sensor1, int sensor2, long &estimatedPulses) const;

    /**
     * @brief センサ値から回転数を推定する
     *
     * 推定された絶対パルス数をもとに、回転数（絶対パルス数／encoder_resolution_）を算出します。
     *
     * @param sensor1 センサ１のモジュロ値（0～encoder_resolution_-1）
     * @param sensor2 センサ２のモジュロ値（0～encoder_resolution_-1）
     * @param rotation 推定された回転数を結果として返す(-maxRotations_/2～maxRotations_/2)
     * @return true 推定成功
     * @return false 推定失敗
     */
    bool estimateRotation(int sensor1, int sensor2, double &rotation) const;

    /// @brief エンコーダ分解能を設定する
    void setEncoderResolution(int res);
    /// @brief ギア比を設定する
    void setGearRatio(double ratio);
    /// @brief 最大回転数（候補探索範囲）を設定する
    void setMaxRotations(int rotations);
    /// @brief 許容誤差（パルス単位）を設定する
    void setErrorThreshold(int threshold);
    /// @brief センサのオフセットを設定する
    void setOffset(int sensor1, int sensor2);

private:
    int encoder_resolution_; ///< エンコーダの分解能（1回転あたりのパルス数）
    double gear_ratio_;      ///< ギア比
    int max_rotations_;      ///< 候補探索の上限となる回転数
    int error_threshold_;    ///< 許容する誤差（パルス単位）
    int sensor1_offset_;     ///< センサ１のオフセット
    int sensor2_offset_;     ///< センサ２のオフセット

    /**
     * @brief 環状（周期的）な差を計算する補助関数
     *
     * @param a 値 a
     * @param b 値 b
     * @param mod モジュロ（周期）
     * @return int 最小の環状差
     */
    int circularDiff(int a, int b, int mod) const;
};

#endif // MULTI_ENCODER_ESTIMATOR_HPP
