#ifndef FDCAN_CONTROLLER_HPP
#define FDCAN_CONTROLLER_HPP

#include "controller.hpp"
#include "fdcan.h"  // CAN_HandleTypeDef, CAN_RxHeaderTypeDef の定義
#include <cstddef>
#include <cstdint>
#include <cstring>

/**
 * @brief CAN通信によるコントローラー実装クラス（ROS用以外）
 *
 * CANメッセージの先頭6バイトがPS3形式（ボタン情報＋アナログ値）であることを前提とします。
 */
class FdcanController : public Controller {
 public:
  /**
   * @brief コンストラクタ
   * @param can_handle CAN通信に使用するハンドル（例: &hcan1）
   */
  explicit FdcanController(FDCAN_HandleTypeDef* fdcan_handle,
                         double max_speed = 1.0,
                         double max_angular_speed = 1.0,
                         double max_acceleration = 100.0,
                         double max_angular_acceleration = 100.0);

  /**
   * @brief デストラクタ
   */
  virtual ~FdcanController();

  /**
   * @brief CANハードウェアの初期化を行う
   * @return 初期化成功なら true を返す
   */
  bool Initialize() override;

  /**
   * @brief 新しいCANメッセージを処理する
   * @return 新規データがあれば true を返す
   */
  bool Update() override;

  /**
   * @brief 最新のコントローラーデータを取得する
   * @return ControllerData構造体（速度情報とボタン状態）
   */
  ControllerData GetControllerData() const override;

  /**
   * @brief 最大直線速度のスケーリング係数を設定する
   * @param max_speed 最大直線速度
   */
  void SetMaxSpeed(double max_speed) override;

  /**
   * @brief 最大角速度のスケーリング係数を設定する
   * @param max_angular_speed 最大角速度
   */
  void SetMaxAngularSpeed(double max_angular_speed) override;

  /**
   * @brief 受信したCANメッセージを処理する
   *
   * CANメッセージの先頭6バイトをPS3形式として内部データに保存します。
   *
   * @param rx_header 受信CANメッセージヘッダ
   * @param rx_data 8バイトのCANメッセージデータ
   */
  void ProcessCanMessage(const FDCAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]);

  /**
   * @brief 使用しているCANハンドルを取得する
   * @return CAN_HandleTypeDef* 型のCANハンドル
   */
  FDCAN_HandleTypeDef* getHandle() const;

 private:
  /**
   * @brief PS3形式のデータを保持する内部union
   */
  union PS3Data {
    uint8_t raw[6];  ///< 生データ6バイト
    struct {
      // Byte 0
      unsigned char sankaku  : 1;
      unsigned char maru     : 1;
      unsigned char batu     : 1;
      unsigned char shikaku  : 1;
      unsigned char l_2      : 1;
      unsigned char r_2      : 1;
      unsigned char l_1      : 1;
      unsigned char r_1      : 1;
      // Byte 1
      unsigned char select   : 1;
      unsigned char start    : 1;
      unsigned char unused   : 2;
      unsigned char up       : 1;
      unsigned char right    : 1;
      unsigned char down     : 1;
      unsigned char left     : 1;
      // Bytes 2-5: アナログ値 (int8_t: -127 ～ 128)
      int8_t left_analog_x;
      int8_t left_analog_y;
      int8_t right_analog_x;
      int8_t right_analog_y;
    } bits;
  } ps3_data_;

  bool data_updated_;        ///< 新規データ受信フラグ

  FDCAN_HandleTypeDef* fdcan_handle_;  ///< 使用するCANハンドル
  mutable double current_x_velocity_;       ///< 現在のX方向直線速度
  mutable double current_y_velocity_;       ///< 現在のY方向直線速度
  mutable double current_angular_velocity_; ///< 現在の角速度

  mutable uint32_t last_update_time_;  ///< 最後の更新時間
};

#endif  // FDCAN_CONTROLLER_HPP_