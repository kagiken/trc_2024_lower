#include "odrive_can.hpp"

bool ODriveCAN::clearErrors() {
    Clear_Errors_msg_t msg;
    return send(msg);
}

bool ODriveCAN::setPosition(float position, float velocity_feedforward, float torque_feedforward) {
    Set_Input_Pos_msg_t msg;
    msg.Input_Pos = position;
    msg.Vel_FF = velocity_feedforward;
    msg.Torque_FF = torque_feedforward;
    return send(msg);
}

bool ODriveCAN::setVelocity(float velocity, float torque_feedforward) {
    Set_Input_Vel_msg_t msg;
    msg.Input_Vel = velocity;
    msg.Input_Torque_FF = torque_feedforward;
    return send(msg);
}

bool ODriveCAN::setControllerMode(uint8_t control_mode, uint8_t input_mode) {
    Set_Controller_Mode_msg_t msg;
    msg.Control_Mode = control_mode;
    msg.Input_Mode = input_mode;
    return send(msg);
}

bool ODriveCAN::setTorque(float torque) {
    Set_Input_Torque_msg_t msg;
    msg.Input_Torque = torque;
    return send(msg);
}

bool ODriveCAN::setState(ODriveAxisState requested_state) {
    Set_Axis_State_msg_t msg;
    msg.Axis_Requested_State = static_cast<uint32_t>(requested_state);
    return send(msg);
}

bool ODriveCAN::setLimits(float velocity_limit, float current_soft_max) {
    Set_Limits_msg_t msg;
    msg.Velocity_Limit = velocity_limit;
    msg.Current_Limit = current_soft_max;
    return send(msg);
}

bool ODriveCAN::setPosGain(float pos_gain) {
    Set_Pos_Gain_msg_t msg;
    msg.Pos_Gain = pos_gain;
    return send(msg);
}

bool ODriveCAN::setVelGains(float vel_gain = 0.16f, float vel_integrator_gain = 0.32f) {
    Set_Vel_Gains_msg_t msg;
    msg.Vel_Gain = vel_gain;
    msg.Vel_Integrator_Gain = vel_integrator_gain;
    return send(msg);
}

bool ODriveCAN::setAbsolutePosition(float abs_pos) {
    Set_Absolute_Position_msg_t msg;
    msg.Position = abs_pos;
    return send(msg);
}

bool ODriveCAN::setTrapezoidalVelLimit(float vel_limit) {
    Set_Traj_Vel_Limit_msg_t msg;
    msg.Traj_Vel_Limit = vel_limit;
    return send(msg);
}

bool ODriveCAN::setTrapezoidalAccelLimits(float accel_limit, float decel_limit) {
    Set_Traj_Accel_Limits_msg_t msg;
    msg.Traj_Accel_Limit = accel_limit;
    msg.Traj_Decel_Limit = decel_limit;
    return send(msg);
}

bool ODriveCAN::reset(uint8_t action) {
    Reboot_msg_t msg;
    msg.Action = action;
    return send(msg);
}

// 非同期で受信した各メッセージを内部に保存する処理
void ODriveCAN::onReceive(uint32_t id, uint8_t length, const uint8_t* data) {
    if (node_id_ != (id >> kNodeIdShift))
        return;
    
    uint8_t cmdId = id & kCmdIdBits;
    switch (cmdId) {
        case Get_Encoder_Estimates_msg_t::cmd_id:
            const_cast<Get_Encoder_Estimates_msg_t&>(m_feedback).decode_buf(data);
            break;
        case Heartbeat_msg_t::cmd_id:
            const_cast<Heartbeat_msg_t&>(m_heartbeat).decode_buf(data);
            break;
        case Get_Torques_msg_t::cmd_id:
            const_cast<Get_Torques_msg_t&>(m_torques).decode_buf(data);
            break;
        case Get_Version_msg_t::cmd_id:
            const_cast<Get_Version_msg_t&>(m_version).decode_buf(data);
            break;
        case Get_Error_msg_t::cmd_id:
            const_cast<Get_Error_msg_t&>(m_error).decode_buf(data);
            break;
        case Get_Temperature_msg_t::cmd_id:
            const_cast<Get_Temperature_msg_t&>(m_temperature).decode_buf(data);
            break;
        case Get_Iq_msg_t::cmd_id:
            const_cast<Get_Iq_msg_t&>(m_iq).decode_buf(data);
            break;
        case Get_Bus_Voltage_Current_msg_t::cmd_id:
            const_cast<Get_Bus_Voltage_Current_msg_t&>(m_busVI).decode_buf(data);
            break;
        case Get_Powers_msg_t::cmd_id:
            const_cast<Get_Powers_msg_t&>(m_powers).decode_buf(data);
            break;
        case Address_msg_t::cmd_id:
            const_cast<Address_msg_t&>(m_address).decode_buf(data);
            break;
        case Estop_msg_t::cmd_id:
            const_cast<Estop_msg_t&>(m_estop).decode_buf(data);
            break;
        default:
            // その他のメッセージは必要に応じて処理または無視
            break;
    }
}

bool ODriveCAN::ensureClosedLoop() {
    // 最新のハートビートから状態を取得
    uint8_t procedure_result = getLatestHeartbeat().Procedure_Result;
    uint8_t state = getLatestHeartbeat().Axis_State;

    // エラーが発生している場合はクリア
    if (getLatestError().Active_Errors != 0 || getLatestError().Disarm_Reason != 0) {
        clearErrors();
    }

    // state == UNDEFINED の場合は IDLE に遷移
    if (state == ODriveAxisState::AXIS_STATE_UNDEFINED) {
        setState(ODriveAxisState::AXIS_STATE_IDLE);
    }

    // state == IDLE かつ procedure_result == NOT_CALIBRATED の場合はフルキャリブレーションを実行
    if (state == ODriveAxisState::AXIS_STATE_IDLE && procedure_result == ODriveProcedureResult::PROCEDURE_RESULT_NOT_CALIBRATED) {
        setState(ODriveAxisState::AXIS_STATE_FULL_CALIBRATION_SEQUENCE);
    }
    // キャリブレーション中は何もしない
    if (state == ODriveAxisState::AXIS_STATE_FULL_CALIBRATION_SEQUENCE ||
        state == ODriveAxisState::AXIS_STATE_MOTOR_CALIBRATION ||
        state == ODriveAxisState::AXIS_STATE_ENCODER_OFFSET_CALIBRATION) {
    }

    // state == IDLE かつ procedure_result == SUCCESS の場合は閉ループ制御に遷移
    if (state == ODriveAxisState::AXIS_STATE_IDLE && procedure_result == ODriveProcedureResult::PROCEDURE_RESULT_SUCCESS) {
        setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    }

    // state == IDLE かつ procedure_result == CANCELLED の場合は閉ループ制御に遷移
    if (state == ODriveAxisState::AXIS_STATE_IDLE && procedure_result == ODriveProcedureResult::PROCEDURE_RESULT_CANCELLED) {
        setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    }

    // state == CLOSED_LOOP_CONTROL の場合は閉ループ制御状態
    if (state == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
        return true;
    }

    return false;
}