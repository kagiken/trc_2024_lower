#pragma once

#include <stdint.h>
#include <string.h>
#include <assert.h>

// STM32 は little-endian のため、isIntel は true である前提です。
// 万一 isIntel==false となった場合は、アサートで検出します。

template<typename T>
T can_get_signal_raw(const uint8_t* buf, const size_t startBit, const size_t length, const bool isIntel = true) {
    assert(isIntel && "STM32 environment supports only little-endian (Intel) byte order.");
    // length が 64 以上の場合は全ビットを扱う
    const uint64_t mask = (length < 64) ? ((1ULL << length) - 1ULL) : ~0ULL;
    const uint8_t shift = startBit; // little-endian なので単純に startBit をシフト値とする
    uint64_t tempVal = 0;
    memcpy(&tempVal, buf, sizeof(uint64_t));
    tempVal = (tempVal >> shift) & mask;
    
    T retVal;
    memcpy(&retVal, &tempVal, sizeof(T));
    return retVal;
}

template<typename T>
void can_set_signal_raw(uint8_t* buf, const T val, const size_t startBit, const size_t length, const bool isIntel = true) {
    assert(isIntel && "STM32 environment supports only little-endian (Intel) byte order.");
    const uint64_t mask = (length < 64) ? ((1ULL << length) - 1ULL) : ~0ULL;
    const uint8_t shift = startBit;
    
    uint64_t valAsBits = 0;
    memcpy(&valAsBits, &val, sizeof(T));
    
    uint64_t data = 0;
    memcpy(&data, buf, sizeof(uint64_t));
    data &= ~(mask << shift);
    data |= (valAsBits & mask) << shift;
    
    memcpy(buf, &data, sizeof(uint64_t));
}

template<typename T>
float can_get_signal_raw(
    const uint8_t* buf,
    const size_t startBit,
    const size_t length,
    const bool isIntel,
    const float factor,
    const float offset
) {
    T retVal = can_get_signal_raw<T>(buf, startBit, length, isIntel);
    return (retVal * factor) + offset;
}

template<typename T>
constexpr void can_set_signal_raw(
    uint8_t* buf,
    const float val,
    const size_t startBit,
    const size_t length,
    const bool isIntel,
    const float factor,
    const float offset
) {
    T scaledVal = static_cast<T>((val - offset) / factor);
    can_set_signal_raw<T>(buf, scaledVal, startBit, length, isIntel);
}

// 以下はメッセージ型に対する信号操作関数。
// can_msg_get_payload(msg) は各メッセージ型が用意するメソッドとして仮定しています。
template<typename T, typename TMsg>
constexpr T can_get_signal(const TMsg& msg, const size_t startBit, const size_t length, const bool isIntel = true) {
    return can_get_signal_raw<T>(can_msg_get_payload(msg).data(), startBit, length, isIntel);
}

template<typename T, typename TMsg>
constexpr void can_set_signal(TMsg& msg, const T val, const size_t startBit, const size_t length, const bool isIntel = true) {
    can_set_signal_raw<T>(can_msg_get_payload(msg).data(), val, startBit, length, isIntel);
}
