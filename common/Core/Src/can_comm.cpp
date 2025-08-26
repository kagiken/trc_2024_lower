#include "can_comm.hpp"

CanComm::CanComm(CAN_HandleTypeDef* hcan)
    : hcan_(hcan), rxHead_(0), rxTail_(0)
{
}

bool CanComm::Transmit(uint32_t stdId, const uint8_t* data, uint8_t dlc) {
    CAN_TxHeaderTypeDef txHeader;
    txHeader.StdId = stdId;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = dlc;
    txHeader.TransmitGlobalTime = DISABLE;
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(hcan_, &txHeader, const_cast<uint8_t*>(data), &mailbox) == HAL_OK) {
        return true;
    }
    return false;
}

void CanComm::packUint16(uint16_t value, uint8_t* buffer) {
    buffer[0] = static_cast<uint8_t>(value >> 8);
    buffer[1] = static_cast<uint8_t>(value & 0xFF);
}

void CanComm::packUint32(uint32_t value, uint8_t* buffer) {
    buffer[0] = static_cast<uint8_t>(value >> 24);
    buffer[1] = static_cast<uint8_t>((value >> 16) & 0xFF);
    buffer[2] = static_cast<uint8_t>((value >> 8) & 0xFF);
    buffer[3] = static_cast<uint8_t>(value & 0xFF);
}

bool CanComm::TransmitInt16(uint32_t stdId, int16_t value) {
    uint8_t data[2];
    packUint16(static_cast<uint16_t>(value), data);
    return Transmit(stdId, data, 2);
}

bool CanComm::TransmitInt32(uint32_t stdId, int32_t value) {
    uint8_t data[4];
    packUint32(static_cast<uint32_t>(value), data);
    return Transmit(stdId, data, 4);
}

bool CanComm::TransmitDouble(uint32_t stdId, double value) {
    uint8_t data[8];
    memcpy(data, &value, sizeof(double));
    return Transmit(stdId, data, 8);
}

uint16_t CanComm::floatToHalf(float f) {
    union { float f; uint32_t u; } f32;
    f32.f = f;
    uint32_t sign = (f32.u >> 16) & 0x8000;
    int32_t exponent = ((f32.u >> 23) & 0xFF) - 127;
    uint32_t mantissa = f32.u & 0x007FFFFF;
    if (exponent > 15) {
        return sign | 0x7C00; // Infinity
    } else if (exponent > -15) {
        exponent += 15;
        mantissa = mantissa >> 13;
        return static_cast<uint16_t>(sign | (exponent << 10) | mantissa);
    } else {
        return static_cast<uint16_t>(sign);
    }
}

float CanComm::halfToFloat(uint16_t h) {
    uint32_t sign = (h & 0x8000) << 16;
    uint32_t exponent = (h >> 10) & 0x1F;
    uint32_t mantissa = h & 0x3FF;
    uint32_t f;
    if (exponent == 0) {
        if (mantissa == 0) {
            f = sign;
        } else {
            f = sign;
        }
    } else if (exponent == 0x1F) {
        f = sign | 0x7F800000 | (mantissa << 13);
    } else {
        f = sign | ((exponent + (127 - 15)) << 23) | (mantissa << 13);
    }
    union { uint32_t u; float f; } f32;
    f32.u = f;
    return f32.f;
}

void CanComm::packFloat16(float f, uint8_t* buffer) {
    uint16_t half = floatToHalf(f);
    buffer[0] = static_cast<uint8_t>(half >> 8);
    buffer[1] = static_cast<uint8_t>(half & 0xFF);
}

float CanComm::unpackFloat16(const uint8_t* buffer) {
    uint16_t half = (static_cast<uint16_t>(buffer[0]) << 8) | buffer[1];
    return halfToFloat(half);
}

void CanComm::packInt8(int8_t value, uint8_t* buffer) {
    buffer[0] = static_cast<uint8_t>(value);
}

int8_t CanComm::unpackInt8(const uint8_t* buffer) {
    return static_cast<int8_t>(buffer[0]);
}

void CanComm::packThreeFloat16TwoInt8Message(float f1, float f2, float f3, int8_t i1, int8_t i2, uint8_t* buffer) {
    packFloat16(f1, buffer);         // バイト0-1
    packFloat16(f2, buffer + 2);       // バイト2-3
    packFloat16(f3, buffer + 4);       // バイト4-5
    packInt8(i1, buffer + 6);          // バイト6
    packInt8(i2, buffer + 7);          // バイト7
}

void CanComm::unpackThreeFloat16TwoInt8Message(const uint8_t* buffer, float &f1, float &f2, float &f3, int8_t &i1, int8_t &i2) {
    f1 = unpackFloat16(buffer);
    f2 = unpackFloat16(buffer + 2);
    f3 = unpackFloat16(buffer + 4);
    i1 = unpackInt8(buffer + 6);
    i2 = unpackInt8(buffer + 7);
}

bool CanComm::TransmitThreeFloat16TwoInt8Message(uint32_t stdId, float f1, float f2, float f3, int8_t i1, int8_t i2) {
    uint8_t data[8];
    packThreeFloat16TwoInt8Message(f1, f2, f3, i1, i2, data);
    return Transmit(stdId, data, 8);
}

// 受信リングバッファ関連
// ※ 内部の ReceivedMessage 型は public で定義済み

bool CanComm::DequeueMessage(ReceivedMessage &msg) {
    if (rxHead_ == rxTail_) {
        return false;
    }
    msg = rxBuffer_[rxTail_];
    rxTail_ = (rxTail_ + 1) % RX_BUFFER_SIZE;
    return true;
}

void CanComm::EnqueueMessage(const CAN_RxHeaderTypeDef& header, const uint8_t data[8]) {
    uint8_t next = (rxHead_ + 1) % RX_BUFFER_SIZE;
    // オーバーフロー時は古いメッセージを上書き
    if (next == rxTail_) {
        // 必要に応じてログ出力
        // printf("CAN receive buffer overflow: dropping oldest message\n");
        rxTail_ = (rxTail_ + 1) % RX_BUFFER_SIZE;
    }
    rxBuffer_[rxHead_].header = header;
    memcpy(rxBuffer_[rxHead_].data, data, 8);
    rxHead_ = next;
}

bool CanComm::GetDecodedInt16MessageById(uint32_t targetId, int16_t &value) {
    ReceivedMessage tempBuffer[RX_BUFFER_SIZE];
    uint8_t tempCount = 0;
    bool found = false;
    ReceivedMessage msg;
    while (DequeueMessage(msg)) {
        if (!found && (msg.header.StdId == targetId)) {
            value = static_cast<int16_t>((static_cast<uint16_t>(msg.data[0]) << 8) | msg.data[1]);
            found = true;
        } else {
            tempBuffer[tempCount++] = msg;
        }
    }
    for (uint8_t i = 0; i < tempCount; i++) {
        EnqueueMessage(tempBuffer[i].header, tempBuffer[i].data);
    }
    return found;
}

bool CanComm::GetDecodedInt32MessageById(uint32_t targetId, int32_t &value) {
    ReceivedMessage tempBuffer[RX_BUFFER_SIZE];
    uint8_t tempCount = 0;
    bool found = false;
    ReceivedMessage msg;
    while (DequeueMessage(msg)) {
        if (!found && (msg.header.StdId == targetId)) {
            value = static_cast<int32_t>((static_cast<uint32_t>(msg.data[0]) << 24) |
                                         (static_cast<uint32_t>(msg.data[1]) << 16) |
                                         (static_cast<uint32_t>(msg.data[2]) << 8) |
                                         msg.data[3]);
            found = true;
        } else {
            tempBuffer[tempCount++] = msg;
        }
    }
    for (uint8_t i = 0; i < tempCount; i++) {
        EnqueueMessage(tempBuffer[i].header, tempBuffer[i].data);
    }
    return found;
}


bool CanComm::GetDecodedInt64MessageById(uint32_t targetId, int64_t &value) {
    ReceivedMessage tempBuffer[RX_BUFFER_SIZE];
    uint8_t tempCount = 0;
    bool found = false;
    ReceivedMessage msg;
    while (DequeueMessage(msg)) {
        if (!found && (msg.header.StdId == targetId)) {
            value = static_cast<int64_t>((static_cast<uint64_t>(msg.data[0]) << 56) |
                                         (static_cast<uint64_t>(msg.data[1]) << 48) |
                                         (static_cast<uint64_t>(msg.data[2]) << 40) |
                                         (static_cast<uint64_t>(msg.data[3]) << 32) |
                                         (static_cast<uint64_t>(msg.data[4]) << 24) |
                                         (static_cast<uint64_t>(msg.data[5]) << 16) |
                                         (static_cast<uint64_t>(msg.data[6]) << 8)  |
                                         (static_cast<uint64_t>(msg.data[7])));
            found = true;
        } else {
            tempBuffer[tempCount++] = msg;
        }
    }
    return found;
}

bool CanComm::GetDecodedDoubleMessageById(uint32_t targetId, double &value) {
    ReceivedMessage tempBuffer[RX_BUFFER_SIZE];
    uint8_t tempCount = 0;
    bool found = false;
    ReceivedMessage msg;

    // メッセージをキューから確認
    while (DequeueMessage(msg)) {
        // ターゲット ID が一致していて、データ長が 8 バイトの場合のみ処理
        if (!found && (msg.header.StdId == targetId) && (msg.header.DLC == 8)) {
            // 8 バイトのデータを double に変換
            memcpy(&value, msg.data, sizeof(double));
            found = true;
        } else {
            // 見つからなかった場合は再度キューに入れる
            tempBuffer[tempCount++] = msg;
        }
    }

    // 残りのメッセージを再キュー
    for (uint8_t i = 0; i < tempCount; i++) {
        EnqueueMessage(tempBuffer[i].header, tempBuffer[i].data);
    }

    return found;
}

bool CanComm::GetDecodedThreeFloat16TwoInt8MessageById(uint32_t targetId, float &f1, float &f2, float &f3, int8_t &i1, int8_t &i2) {
    ReceivedMessage tempBuffer[RX_BUFFER_SIZE];
    uint8_t tempCount = 0;
    bool found = false;
    ReceivedMessage msg;
    while (DequeueMessage(msg)) {
        if (!found && (msg.header.StdId == targetId)) {
            unpackThreeFloat16TwoInt8Message(msg.data, f1, f2, f3, i1, i2);
            found = true;
        } else {
            tempBuffer[tempCount++] = msg;
        }
    }
    for (uint8_t i = 0; i < tempCount; i++) {
        EnqueueMessage(tempBuffer[i].header, tempBuffer[i].data);
    }
    return found;
}

void CanComm::ProcessReceivedMessage() {
    ReceivedMessage msg;
    while (DequeueMessage(msg)) {
        // 例: 受信したCANメッセージのCAN IDと先頭4バイトの値を表示（%03lX を使用）
        printf("Processed CAN message ID: 0x%03lX\n", static_cast<unsigned long>(msg.header.StdId));
    }
}
