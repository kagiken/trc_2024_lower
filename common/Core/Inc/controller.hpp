#ifndef CONTROLLER_HPP
#define CONTROLLER_HPP

#include <cstdint>
#include <cstdio>
#include <iostream>

/**
 * @brief 各ボタン状態を保持する構造体
 */
struct ButtonData {
  bool sankaku;  // 三角ボタン
  bool maru;     // 丸ボタン
  bool batu;     // バツボタン
  bool shikaku;  // 四角ボタン
  bool l_2;      // L2ボタン
  bool r_2;      // R2ボタン
  bool l_1;      // L1ボタン
  bool r_1;      // R1ボタン
  bool select;   // セレクトボタン
  bool start;    // スタートボタン
  bool up;       // 上ボタン
  bool right;    // 右ボタン
  bool down;     // 下ボタン
  bool left;     // 左ボタン
};

/**
 * @brief スティック状態を保持する構造体
 */
struct StickData {
  int8_t left_analog_x;   // 左スティックX軸
  int8_t left_analog_y;   // 左スティックY軸
  int8_t right_analog_x;  // 右スティックX軸
  int8_t right_analog_y;  // 右スティックY軸
};

/**
 * @brief コントローラーデータ（速度情報とボタン状態）を保持する構造体
 */
struct ControllerData {
  int state;          // コントローラーの状態(pc限定)
  float x_velocity;       // X方向直線速度
  float y_velocity;       // Y方向直線速度
  float angular_velocity; // 角速度
  ButtonData button_data; // ボタン状態
  StickData stick_data;   // スティック状態
};

/**
 * @brief コントローラーの抽象インターフェース
 */
class Controller {
 public:
  virtual ~Controller() {}
/**
* @brief コンストラクタ（各種最大値を初期化）
* @param max_speed 最大直線速度
* @param max_angular_speed 最大角速度
* @param max_acceleration 最大直線加速度
* @param max_angular_acceleration 最大角加速度
*/
Controller(double max_speed = 1.0,
           double max_angular_speed = 1.0,
           double max_acceleration = 1.0,
           double max_angular_acceleration = 1.0)
    : max_speed_(max_speed),
      max_angular_speed_(max_angular_speed),
      max_acceleration_(max_acceleration),
      max_angular_acceleration_(max_angular_acceleration) {}


  /**
   * @brief ハードウェアの初期化を行う
   * @return 初期化成功なら true を返す
   */
  virtual bool Initialize() = 0;

  /**
   * @brief 新しい入力データの処理を行う
   * @return 新規データがあれば true を返す
   */
  virtual bool Update() = 0;

  /**
   * @brief 最新のコントローラーデータを取得する
   * @return ControllerData 構造体
   */
  virtual ControllerData GetControllerData() const = 0;

  /**
   * @brief 最大直線速度のスケーリング係数を設定する
   * @param max_speed 最大直線速度
   */
  virtual void SetMaxSpeed(double max_speed) = 0;

  /**
   * @brief 最大角速度のスケーリング係数を設定する
   * @param max_angular_speed 最大角速度
   */
  virtual void SetMaxAngularSpeed(double max_angular_speed) = 0;

  /**
   * @brief 最大直線加速度を設定する
   * @param max_acceleration 最大直線加速度
   */
  virtual void SetMaxAcceleration(double max_acceleration) {
    max_acceleration_ = max_acceleration;
  }
  
  /**
   * @brief 最大角加速度を設定する
   * @param max_angular_acceleration 最大角加速度
   */
  virtual void SetMaxAngularAcceleration(double max_angular_acceleration) {
    max_angular_acceleration_ = max_angular_acceleration;
  }

  /**
   * @brief エッジ検出を更新する
   *
   * 現在のボタン状態と前回状態を比較し、今回新たに押されたボタン（立ち上がり）を検出します。
   */
  void EdgeUpdate() {
      ControllerData current = GetControllerData();
      ButtonData current_buttons = current.button_data;
      button_edge_.sankaku  = current_buttons.sankaku  && !previous_button_data_.sankaku;
      button_edge_.maru     = current_buttons.maru     && !previous_button_data_.maru;
      button_edge_.batu     = current_buttons.batu     && !previous_button_data_.batu;
      button_edge_.shikaku  = current_buttons.shikaku  && !previous_button_data_.shikaku;
      button_edge_.l_2      = current_buttons.l_2      && !previous_button_data_.l_2;
      button_edge_.r_2      = current_buttons.r_2      && !previous_button_data_.r_2;
      button_edge_.l_1      = current_buttons.l_1      && !previous_button_data_.l_1;
      button_edge_.r_1      = current_buttons.r_1      && !previous_button_data_.r_1;
      button_edge_.select   = current_buttons.select   && !previous_button_data_.select;
      button_edge_.start    = current_buttons.start    && !previous_button_data_.start;
      button_edge_.up       = current_buttons.up       && !previous_button_data_.up;
      button_edge_.right    = current_buttons.right    && !previous_button_data_.right;
      button_edge_.down     = current_buttons.down     && !previous_button_data_.down;
      button_edge_.left     = current_buttons.left     && !previous_button_data_.left;
      
      // 前回状態を更新
      previous_button_data_ = current_buttons;
  }

  /**
   * @brief 立ち上がり状態を取得する
   * @return 各ボタンがこの更新周期で新たに押された場合 true を返す ButtonData
   */
  ButtonData GetButtonEdge() const {
      return button_edge_;
  }

  /**
   * @brief 速度情報を表示する関数
   */
  void PrintVelocities() const {
      ControllerData data = GetControllerData();
      printf("x: %f, y: %f, z: %f\n\r", data.x_velocity, data.y_velocity, data.angular_velocity);
  }

 protected:
  // 前回のボタン状態
  ButtonData previous_button_data_{};
  // 立ち上がり（エッジ）状態
  ButtonData button_edge_{};
  // 最大直線速度
  double max_speed_{0.0};
  // 最大角速度
  double max_angular_speed_{0.0};
  // 最大加速度
  double max_acceleration_{0.0};
  double max_angular_acceleration_{0.0};
};

#endif  // CONTROLLER_HPP
