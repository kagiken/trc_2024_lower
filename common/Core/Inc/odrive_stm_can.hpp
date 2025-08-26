#pragma once

#include "odrive_can.hpp"      // 高レベルの ODriveCAN クラス定義
#include "can.h"  

// STM32 用の CAN メッセージ送受信ラッパー

// 送信関数
// hcan: CAN_HandleTypeDef の参照（初期化済み）
// id: 送信する CAN ID（MSB が 1 の場合は拡張ID）
// length: 送信データの長さ（通常 8 バイト以内）
// data: 送信するデータバッファ
static bool sendMsg(CAN_HandleTypeDef& hcan, uint32_t id, uint8_t length, const uint8_t* data) {
    CAN_TxHeaderTypeDef TxHeader = {0};
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = length;
    TxHeader.TransmitGlobalTime = DISABLE;

    // ID の判定（MSB が立っていれば拡張ID）
    if (id & 0x80000000) {
        TxHeader.IDE = CAN_ID_EXT;
        TxHeader.ExtId = id & 0x1FFFFFFF;
    } else {
        TxHeader.IDE = CAN_ID_STD;
        TxHeader.StdId = id & 0x7FF;
    }

    uint32_t TxMailbox;
    if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, const_cast<uint8_t*>(data), &TxMailbox) != HAL_OK) {
        return false;
    }
    return true;
}

// 受信時のコールバック関数
// STM32 の CAN 割り込み等で受信した際に呼び出し、ODriveCAN クラスの onReceive() を起動します。
// RxHeader: 受信ヘッダ、data: 受信データ
static void onReceive(const CAN_RxHeaderTypeDef& RxHeader, const uint8_t* data, ODriveCAN& odrive) {
    uint32_t id = 0;
    if (RxHeader.IDE == CAN_ID_EXT) {
        id = RxHeader.ExtId | 0x80000000;
    } else {
        id = RxHeader.StdId;
    }
    odrive.onReceive(id, RxHeader.DLC, data);
}

// pumpEvents 関数
// 受信割り込みではなくポーリングでメッセージを処理したい場合用。
// STM32 の場合、通常は割り込みで受信するため不要な場合もあります。
static void pumpEvents(CAN_HandleTypeDef& hcan) {
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t rxData[8];
    // FIFO0 から受信メッセージがあれば取り出す（エラーチェック等は必要に応じて追加）
    while (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &RxHeader, rxData) == HAL_OK) {
        // ここで onReceive() を呼び出すなど、受信メッセージの処理を実施します。
        // ※ グローバルな ODriveCAN インスタンスやコールバックを用いて処理する方法も考えられます。
    }
}

// ODriveCAN で使用するためのラッパーマクロ（ODriveCAN.h 内で定義されるマクロと同様）
CREATE_CAN_INTF_WRAPPER(CAN_HandleTypeDef)
