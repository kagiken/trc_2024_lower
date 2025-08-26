#include "uart_controller.hpp"
#include <cstring>
#include <cstdio>

UartController::UartController(UART_HandleTypeDef* uart_handle)
    : buffer_put_(0),
      buffer_get_(0),
      packet_started_(false),
      escape_next_(false),
      temp_index_(0),
      data_updated_(false),
      max_speed_(1.0),
      max_angular_speed_(1.0),
      uart_handle_(uart_handle),
      received_byte_(0) {
  memset(buffer_, 0, sizeof(buffer_));
  memset(temp_buffer_, 0, sizeof(temp_buffer_));
}

UartController::~UartController() {}

bool UartController::Initialize() {
  // 1バイト受信割り込み開始
  HAL_UART_Receive_IT(uart_handle_, &received_byte_, 1);
  return true;
}

void UartController::EnqueueData(uint8_t data) {
  buffer_[buffer_put_++] = data;
  buffer_put_ %= kBufferSize;
}

/**
 * @brief ProcessBuffer() (修正版)
 *
 * リングバッファから1バイトずつ取り出し、
 * ・開始シンボル（0x7E）を検出したらパケットの復号を開始
 * ・0x7D が来たら次のバイトを XOR 0x20 して復号
 * ・復号済みバイトが7バイト溜まったらチェックサム検証を行い、正しければ内部データを更新
 */
void UartController::ProcessBuffer() {
  while (buffer_get_ != buffer_put_) {
    uint8_t byte = buffer_[buffer_get_++];
    buffer_get_ %= kBufferSize;

    // パケット開始待ち状態
    if (!packet_started_) {
      if (byte == 0x7E) {  // 開始シンボル
        packet_started_ = true;
        temp_index_ = 0;
        escape_next_ = false;
      }
      continue;
    } else {
      // エスケープ状態なら XOR 0x20 して通常バイトとする
      if (escape_next_) {
        byte ^= 0x20;
        escape_next_ = false;
      } else if (byte == 0x7D) {
        // 次のバイトはエスケープ対象とする
        escape_next_ = true;
        continue;
      }
      // 復号済みデータに格納
      temp_buffer_[temp_index_++] = byte;

      // 7バイト分の復号済みデータが得られた
      if (temp_index_ == 7) {
        // チェックサム検証：最初6バイトの XOR が7バイト目と一致するか
        uint8_t checksum = 0;
        for (size_t i = 0; i < 6; i++) {
          checksum ^= temp_buffer_[i];
        }
        if (checksum == temp_buffer_[6]) {
          // 正常なパケットなら内部データを更新
          for (int i = 0; i < 6; i++) {
            reinterpret_cast<uint8_t*>(&ps3_data_)[i] = temp_buffer_[i];
          }
          data_updated_ = true;
        }
        // 次のパケット処理のためリセット
        packet_started_ = false;
        temp_index_ = 0;
        escape_next_ = false;
      }
    }
  }
}

bool UartController::Update() {
  ProcessBuffer();
  bool updated = data_updated_;
  data_updated_ = false;
  return updated;
}

ControllerData UartController::GetControllerData() const {
  ControllerData data{};
  const double norm_factor = 128.0;
  double left_x  = static_cast<double>(ps3_data_.bits.left_analog_x) / norm_factor;
  double left_y  = -static_cast<double>(ps3_data_.bits.left_analog_y) / norm_factor;
  double right_x = static_cast<double>(ps3_data_.bits.right_analog_x) / norm_factor;

  data.x_velocity       = left_x * max_speed_;
  data.y_velocity       = left_y * max_speed_;
  data.angular_velocity = right_x * max_angular_speed_;

  data.stick_data.left_analog_x  = ps3_data_.bits.left_analog_x;
  data.stick_data.left_analog_y  = ps3_data_.bits.left_analog_y;
  data.stick_data.right_analog_x = ps3_data_.bits.right_analog_x;
  data.stick_data.right_analog_y = ps3_data_.bits.right_analog_y;

  data.button_data.sankaku  = (ps3_data_.bits.sankaku != 0);
  data.button_data.maru     = (ps3_data_.bits.maru != 0);
  data.button_data.batu     = (ps3_data_.bits.batu != 0);
  data.button_data.shikaku  = (ps3_data_.bits.shikaku != 0);
  data.button_data.l_2      = (ps3_data_.bits.l_2 != 0);
  data.button_data.r_2      = (ps3_data_.bits.r_2 != 0);
  data.button_data.l_1      = (ps3_data_.bits.l_1 != 0);
  data.button_data.r_1      = (ps3_data_.bits.r_1 != 0);
  data.button_data.select   = (ps3_data_.bits.select != 0);
  data.button_data.start    = (ps3_data_.bits.start != 0);
  data.button_data.up       = (ps3_data_.bits.up != 0);
  data.button_data.right    = (ps3_data_.bits.right != 0);
  data.button_data.down     = (ps3_data_.bits.down != 0);
  data.button_data.left     = (ps3_data_.bits.left != 0);

  return data;
}

void UartController::SetMaxSpeed(double max_speed) {
  max_speed_ = max_speed;
}

void UartController::SetMaxAngularSpeed(double max_angular_speed) {
  max_angular_speed_ = max_angular_speed;
}

UART_HandleTypeDef* UartController::getHandle() const {
  return uart_handle_;
}

uint8_t* UartController::GetReceivedByteAddress() {
  return &received_byte_;
}

uint8_t UartController::GetReceivedByte() const {
  return received_byte_;
}
