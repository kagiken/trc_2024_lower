#ifndef MATH_UTILS_HPP
#define MATH_UTILS_HPP

#include "robot_types.hpp"  // LinearVector, RobotVelocity などの定義
#include <cmath>

/**
 * @brief ラジアンから度に変換する定数
 */
const double RAD_TO_DEG = 180.0 / M_PI;

/**
 * @brief 度からラジアンに変換する定数
 */
const double DEG_TO_RAD = M_PI / 180.0;

/**
 * @brief 度単位の角度を正規化する関数
 * @param theta 入力角度（度）
 * @return 正規化された角度（度）
 */
float normalizeDeg(float theta);

/**
 * @brief ラジアン単位の角度を正規化して -π～π に変換する関数
 * @param theta 入力角度（ラジアン）
 * @return 正規化された角度（ラジアン）
 */
float normalizeRad(float theta);

/**
 * @brief ラジアン単位の角度の回転を正規化する関数
 * @param theta 入力角度（ラジアン）
 * @return 正規化された角度（ラジアン）
 */
float normalizeRotate(float theta);

/**
 * @brief 度単位の角度を正規化する関数（別実装例）
 * @param theta 入力角度（度）
 * @return 正規化された角度（度）
 */
float normalizeDeg2(float theta);

/**
 * @brief ラジアン単位の角度を正規化して -π～π に変換する関数（別実装例）
 * @param theta 入力角度（ラジアン）
 * @return 正規化された角度（ラジアン）
 */
float normalizeRad2(float theta);

/**
 * @brief ラジアン単位の角度の回転を正規化する関数（別実装例）
 * @param theta 入力角度（ラジアン）
 * @return 正規化された角度（ラジアン）
 */
float normalizeRotate2(float theta);

/**
 * @brief 2次元ベクトルのノルム（大きさ）を計算する関数
 * @param x x成分
 * @param y y成分
 * @return ノルム
 */
float getNorm(float x, float y);

/**
 * @brief 線形ベクトルを指定角度だけ回転させる関数
 * @param vector 回転させる元の線形ベクトル
 * @param degree 回転角度（度）
 * @return 回転後の線形ベクトル
 */
LinearVector rotateVector(LinearVector vector, float degree);

/**
 * @brief ロボットの速度情報を回転させる関数
 * @param velocity 元のRobotVelocity
 * @param degree 回転角度（度）
 * @return 回転後のRobotVelocity
 */
RobotVelocity rotateVelocity(RobotVelocity velocity, float degree);

/**
 * @brief ロボットの速度情報を生成する関数
 * @param x 並進速度 x
 * @param y 並進速度 y
 * @param omega 角速度
 * @return 生成されたRobotVelocity
 */
RobotVelocity generateVelocity(float x, float y, float omega);

#endif  // MATH_UTILS_HPP
