#ifndef UART_CONTROLLER_HPP
#define UART_CONTROLLER_HPP

#include "controller.hpp"
#include "usart.h"
#include <cstddef>
#include <cstdint>
#include <cstring>

/**
 * @brief UART通信によるコントローラー実装クラス（修正版）
 */
class UartController : public Controller {
 public:
  /**
   * @brief コンストラクタ
   * @param uart_handle UART通信に使用するハンドル（例: &huart3）
   */
  explicit UartController(UART_HandleTypeDef* uart_handle);

  /**
   * @brief デストラクタ
   */
  virtual ~UartController();

  /**
   * @brief UARTハードウェアの初期化
   * @return 初期化成功なら true
   */
  bool Initialize() override;

  /**
   * @brief リングバッファ内の受信データを処理しパケットを組み立てる
   * @return 新規データがあれば true
   */
  bool Update() override;

  /**
   * @brief 最新のコントローラーデータを取得する
   * @return ControllerData構造体
   */
  ControllerData GetControllerData() const override;

  /**
   * @brief 最大直線速度のスケーリング係数を設定する
   */
  void SetMaxSpeed(double max_speed) override;

  /**
   * @brief 最大角速度のスケーリング係数を設定する
   */
  void SetMaxAngularSpeed(double max_angular_speed) override;

  /**
   * @brief UARTで受信した1バイトをリングバッファに格納する
   */
  void EnqueueData(uint8_t data);

  /**
   * @brief UARTハンドルを取得する
   */
  UART_HandleTypeDef* getHandle() const;

  /**
   * @brief 受信バイト変数のアドレスを取得する
   */
  uint8_t* GetReceivedByteAddress();

  /**
   * @brief 受信バイト変数の値を取得する
   */
  uint8_t GetReceivedByte() const;

 private:
  static const size_t kBufferSize = 256;  // リングバッファサイズ
  uint8_t buffer_[kBufferSize];           // リングバッファ
  size_t buffer_put_;                     // 書き込みインデックス
  size_t buffer_get_;                     // 読み出しインデックス

  // パケット復号用状態
  bool packet_started_;   // 0x7E（開始シンボル）検出済み
  bool escape_next_;      // 次のバイトをエスケープ（XOR 0x20）すべきか
  size_t temp_index_;     // 復号済みデータのバイト数
  uint8_t temp_buffer_[13];  // 復号済みパケット一時バッファ（7バイト分）

  /**
   * @brief PS3コントローラー形式のデータを保持する内部union
   */
  union PS3Data {
    uint8_t raw[6];  // 生データ6バイト
    struct __attribute__((packed)) {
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

  bool data_updated_;         // 新規データ受信フラグ
  double max_speed_;          // 最大直線速度スケーリング係数
  double max_angular_speed_;  // 最大角速度スケーリング係数

  UART_HandleTypeDef* uart_handle_;  // 使用するUARTハンドル
  uint8_t received_byte_;            // 受信1バイト用変数

  /**
   * @brief リングバッファ内のデータを処理し、エスケープ処理付きでパケットを組み立てる
   */
  void ProcessBuffer();
};

#endif  // UART_CONTROLLER_HPP
