#ifndef ROS_CONTROLLER_FDCAN_HPP
#define ROS_CONTROLLER_FDCAN_HPP

#include "controller.hpp"
#include "fdcan.h"        // CAN_HandleTypeDef, CAN_RxHeaderTypeDef
#include "robot_types.hpp"  // LinearVector, など
#include <cstddef>
#include <cstdint>
#include <cstring>

/* ここからROS用の定義（従来の can_ros.hpp の内容を統合） */

/**
 * @brief ROS用CAN IDの列挙型
 */
enum RosCanId {
    ROS_R1_ODOM_ID      = 0x31,
    ROS_R2_ODOM_ID      = 0x32,
    ROS_R2_DEBUG_ID     = 0x32F,
    ROS_R1_VELOCITY_ID  = 0x342,
    ROS_R2_VELOCITY_ID  = 0x352,
    ROS_R2_ARM_ID,
    MICON_ODOM_ID       = 0x362,
    ROS_VELOCITY_ID     = 0x372
};

/**
 * @brief ROS用PcSteer構造体  
 *        ※ロボットの速度情報として、並進成分はLinearVector、角速度はomega、状態情報をstateとして保持
 */
typedef struct {
    LinearVector linear;  ///< 並進速度（x, y）
    float omega;          ///< 角速度
    int16_t state;        ///< 状態情報（例：エラー状態等）
} PcSteer;

/**
 * @brief ROS用PcData構造体
 */
typedef struct {
    PcSteer Steer;
} PcData;

/* ここまでROS用定義 */

/* 以降、ROSコントローラークラスの定義 */

/**
 * @brief ROSからのCANデータを処理し、Controllerインターフェースとして提供するクラス
 *
 * ROS_R1_VELOCITY_ID のメッセージを受信した場合、内部のPcDataを更新し、速度情報を提供します。
 */
class RosControllerFdcan : public Controller {
 public:
  /**
   * @brief コンストラクタ
   * @param can_handle ROS用CAN通信に使用するハンドル（例: &hcan2）
   */
  explicit RosControllerFdcan(FDCAN_HandleTypeDef* can_handle);

  /**
   * @brief デストラクタ
   */
  virtual ~RosControllerFdcan();

  /**
   * @brief ROS用CAN通信の初期化を行う
   * @return 初期化成功なら true を返す
   */
  bool Initialize() override;

  /**
   * @brief 最新のROSデータを更新する
   * @return 新規データがあれば true を返す
   */
  bool Update() override;

  /**
   * @brief 最新のROSデータからコントローラーデータを取得する
   * @return ControllerData構造体
   */
  ControllerData GetControllerData() const override;

  /**
   * @brief 最大直線速度のスケーリング係数の設定（ROSでは通常不要）
   * @param max_speed 最大直線速度
   */
  void SetMaxSpeed(double max_speed) override;

  /**
   * @brief 最大角速度のスケーリング係数の設定（ROSでは通常不要）
   * @param max_angular_speed 最大角速度
   */
  void SetMaxAngularSpeed(double max_angular_speed) override;

  /**
   * @brief 受信したROS用CANメッセージを処理する
   *
   * ROS_R1_VELOCITY_ID のメッセージの場合、内部のPcDataを更新します。
   *
   * @param rx_header 受信CANメッセージヘッダ
   * @param rx_data 8バイトのCANメッセージデータ
   */
  void ProcessRosCanMessage(const FDCAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]);

  /**
   * @brief 使用しているCANハンドルを取得する
   * @return CAN_HandleTypeDef* 型のCANハンドル
   */
  FDCAN_HandleTypeDef* getHandle() const;

 private:
  PcData pc_data_;       ///< ROSからの最新データ
  bool data_updated_;    ///< 新規データ受信フラグ
  FDCAN_HandleTypeDef* fdcan_handle_;  ///< 使用するCANハンドル
};

#endif  // ROS_CONTROLLER_FDCAN_HPP