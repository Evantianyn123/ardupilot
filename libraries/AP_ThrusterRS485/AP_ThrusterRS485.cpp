#include "AP_ThrusterRS485.h"

#if AP_THRUSTER_RS485_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <RC_Channel/RC_Channel.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL &hal;

AP_ThrusterRS485 *AP_ThrusterRS485::_singleton;

static constexpr uint8_t NUM_MOTORS = 8;
static constexpr uint8_t INVALID_MOTOR_CHAN = 0xFF;
// Modbus RTU heartbeat, independent of the motor output rate.
static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;

static uint8_t rs485_address(int16_t address)
{
    return uint8_t(constrain_int16(address, 0, 247));
}

const AP_Param::GroupInfo AP_ThrusterRS485::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Thruster RS485 enable
    // @Description: Enable RS485 Modbus thruster output on the configured serial port. When enabled, all servo channels assigned Motor1 through Motor8 functions are driven over RS485 instead of PWM.
    // @Values: 0:Disabled,1:Enabled
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_ThrusterRS485, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: RVMASK
    // @DisplayName: Thruster reverse mask
    // @Description: Bitmask to reverse Motor1 through Motor8 RS485 output mapping. Prefer MOT_n_DIRECTION for direction tuning.
    // @Bitmask: 0:Motor1,1:Motor2,2:Motor3,3:Motor4,4:Motor5,5:Motor6,6:Motor7,7:Motor8
    // @User: Advanced
    AP_GROUPINFO("RVMASK", 2, AP_ThrusterRS485, _reverse_mask, 0),

    // @Param: RATE
    // @DisplayName: Thruster RS485 output rate
    // @Description: Thruster RS485 frame output rate in Hz.
    // @Units: Hz
    // @Range: 1 400
    // @User: Standard
    AP_GROUPINFO("RATE", 3, AP_ThrusterRS485, _rate, 50),

    // @Param: FWDMIN
    // @DisplayName: Minimum forward voltage
    // @Description: Minimum forward thruster voltage at the smallest non-zero forward command. This value is used directly. The driver stop band is 4.5V to 5.5V, so a start above 4.5V may not spin.
    // @Units: V
    // @Range: 1.5 4.5
    // @User: Advanced
    AP_GROUPINFO("FWDMIN", 4, AP_ThrusterRS485, _fwd_min, 4.5f),

    // @Param: REVMIN
    // @DisplayName: Minimum reverse voltage
    // @Description: Minimum reverse thruster voltage at the smallest non-zero reverse command. This value is used directly. The driver stop band is 4.5V to 5.5V, so a start below 5.5V may not spin.
    // @Units: V
    // @Range: 5.5 9.0
    // @User: Advanced
    AP_GROUPINFO("REVMIN", 5, AP_ThrusterRS485, _rev_min, 5.5f),

    // @Param: FWDMAX
    // @DisplayName: Full forward voltage
    // @Description: Voltage at full forward command. Output scales linearly from FWDMIN to this value. Lower voltage is more forward thrust. Values outside 0 to 10 are clamped, and 10V is never exceeded.
    // @Units: V
    // @Range: 0 4.5
    // @User: Advanced
    AP_GROUPINFO("FWDMAX", 9, AP_ThrusterRS485, _fwd_max, 1.5f),

    // @Param: REVMAX
    // @DisplayName: Full reverse voltage
    // @Description: Voltage at full reverse command. Output scales linearly from REVMIN to this value. Higher voltage is more reverse thrust. Values outside 0 to 10 are clamped, and 10V is never exceeded.
    // @Units: V
    // @Range: 5.5 10
    // @User: Advanced
    AP_GROUPINFO("REVMAX", 10, AP_ThrusterRS485, _rev_max, 9.0f),

    // @Param: HBCRC
    // @DisplayName: Heartbeat CRC enable
    // @Description: Append Modbus CRC16 to heartbeat frames only. Disabled sends 11 bytes; enabled sends 13 bytes with low CRC byte first. Motor frames always retain CRC. Change only while disarmed to match the receiver protocol.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("HBCRC", 6, AP_ThrusterRS485, _heartbeat_crc, 0),

    // @Param: MADDR
    // @DisplayName: Thruster RS485 motor address
    // @Description: Modbus slave address written as the first byte of motor frames. The next frame uses the new value. Values outside 0 to 247 are clamped.
    // @Range: 0 247
    // @User: Advanced
    AP_GROUPINFO("MADDR", 7, AP_ThrusterRS485, _motor_addr, 1),

    // @Param: HBADDR
    // @DisplayName: Thruster RS485 heartbeat address
    // @Description: Modbus slave address written as the first byte of heartbeat frames. CRC is recalculated from the address in use. The next heartbeat uses the new value. Values outside 0 to 247 are clamped.
    // @Range: 0 247
    // @User: Advanced
    AP_GROUPINFO("HBADDR", 8, AP_ThrusterRS485, _heartbeat_addr, 30),

    AP_GROUPEND
};

AP_ThrusterRS485::AP_ThrusterRS485() :
    _uart(nullptr),
    _servo_ch_mask(0),
    _last_send_ms(0),
    _last_heartbeat_ms(0),
    _last_frame_us(0),
    _frame_wait_us(0),
    _baudrate(0),
    _frame_gap_us(0),
    _startup_heartbeat_count(0),
    _motor_started(false),
    _heartbeat_started(false),
    _heartbeat_tx_active(false),
    _stop_pending(false),
    _initialised(false)
{
    AP_Param::setup_object_defaults(this, var_info);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_ThrusterRS485 must be singleton");
    }
#endif
    _singleton = this;

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        _motor_chan[i] = INVALID_MOTOR_CHAN;
    }
}

void AP_ThrusterRS485::init()
{
    if (_enable.get() == 0) {
        return;
    }

    if (_uart == nullptr) {
        _uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_ThrusterRS485, 0);
        if (_uart == nullptr) {
            return;
        }
        _uart->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    }

    _baudrate = AP::serialmanager().find_baudrate(AP_SerialManager::SerialProtocol_ThrusterRS485, 0);
    if (_baudrate == 0) {
        return;
    }
    // At most 11 bits per RTU character. Above 19200 baud use >=1.75ms.
    _frame_gap_us = MAX(1750U, (38500000U + _baudrate - 1U) / _baudrate);

    _servo_ch_mask = 0;
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        _motor_chan[i] = INVALID_MOTOR_CHAN;
        uint8_t chan;
        if (SRV_Channels::find_channel(SRV_Channel::Function(SRV_Channel::k_motor1 + i), chan)) {
            _servo_ch_mask |= (1U << chan);
            _motor_chan[i] = chan;
        }
    }

    if (_servo_ch_mask == 0) {
        return;
    }

    SRV_Channels::set_digital_outputs(_servo_ch_mask, _servo_ch_mask);
    _initialised = true;
}

uint16_t AP_ThrusterRS485::get_motor_protocol_value(uint8_t motor_index, bool force_stop) const
{
    if (motor_index >= NUM_MOTORS) {
        return 0;
    }

    const uint16_t stop_value = ThrusterRS485::voltage_to_protocol(5.0f);
    if (_motor_chan[motor_index] == INVALID_MOTOR_CHAN || force_stop) {
        return stop_value;
    }

    const SRV_Channel *c = SRV_Channels::srv_channel(_motor_chan[motor_index]);
    if (c == nullptr) {
        return stop_value;
    }

    uint16_t pwm = constrain_int16(c->get_output_pwm(), 1000, 2000);
    if (_reverse_mask & (1U << motor_index)) {
        pwm = 2000 - pwm;
    }

    const float voltage = ThrusterRS485::pwm_to_voltage(pwm, _fwd_min, _rev_min, _fwd_max, _rev_max);
    return ThrusterRS485::voltage_to_protocol(voltage);
}

uint32_t AP_ThrusterRS485::transaction_time_us(uint8_t frame_length) const
{
    // Transmit only: reserve request wire time and the following RTU gap.
    // No reply is required or waited for.
    return (uint32_t(frame_length) * 11000000U + _baudrate - 1U) / _baudrate + _frame_gap_us;
}

bool AP_ThrusterRS485::bus_ready(uint32_t now_us)
{
    if (_uart->tx_pending()) {
        // Some HALs report only software buffering, not physical wire idle.
        // Retain a full wire-time budget after the last pending observation.
        _last_frame_us = now_us;
        return false;
    }
    return now_us - _last_frame_us >= _frame_wait_us;
}

bool AP_ThrusterRS485::write_frame(const uint8_t *frame, uint8_t length, uint32_t now_us)
{
    if (_uart->txspace() < length) {
        return false;
    }
    const size_t written = _uart->write(frame, length);
    if (written > 0) {
        // Even a partial write occupies the bus, but must not advance timers.
        _last_frame_us = now_us;
        _frame_wait_us = transaction_time_us(length);
    }
    return written == length;
}

void AP_ThrusterRS485::update(bool force)
{
    if (_enable.get() == 0) {
        _startup_heartbeat_count = 0;
        _motor_started = false;
        _heartbeat_started = false;
        _heartbeat_tx_active = false;
        return;
    }

    if (!_initialised) {
        init();
        return;
    }

    if (_servo_ch_mask == 0 || _uart == nullptr) {
        return;
    }

    const bool outputs_allowed = hal.util->get_soft_armed() &&
        hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
    if (!outputs_allowed) {
        // Send a single true zero-protocol frame after an active output session.
        // Keep this latched through TX congestion and rapid re-arming.
        _stop_pending |= _motor_started;
        _startup_heartbeat_count = 0;
        _motor_started = false;
        _heartbeat_started = false;
        _heartbeat_tx_active = false;
        if (!_stop_pending) {
            return; // Startup/disarmed idle stays silent.
        }
    }

    const uint32_t now_us = AP_HAL::micros();
    if (_heartbeat_tx_active) {
        // Keep all motor writes suspended through queued TX, physical wire
        // time and the following RTU gap. Never block the scheduler here.
        if (!bus_ready(now_us)) {
            return;
        }
        _heartbeat_tx_active = false;
    } else if (!bus_ready(now_us)) {
        return;
    }
    const uint8_t motor_addr = rs485_address(_motor_addr);
    const uint8_t heartbeat_addr = rs485_address(_heartbeat_addr);
    if (_stop_pending) {
        const uint16_t neutral_values[NUM_MOTORS] = {};
        uint8_t frame[25];
        ThrusterRS485::pack_modbus_frame(neutral_values, frame, motor_addr);
        if (write_frame(frame, sizeof(frame), now_us)) {
            _stop_pending = false;
            log_motor_frame(neutral_values);
        }
        // No heartbeat or active motor command may precede a pending stop.
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    // Send current motor values before the first heartbeat after arming.
    // Heartbeat scheduling is independent of RATE and forced motor updates.
    const bool startup_heartbeat = _startup_heartbeat_count < 4;
    if (_motor_started && (startup_heartbeat || !_heartbeat_started || now_ms - _last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS)) {
        uint8_t heartbeat[13];
        // Per output session: CRC, CRC, raw, raw. Then use the parameter.
        // Increment only on a complete write; the TX-exclusive gate separates frames.
        const bool include_crc = startup_heartbeat ? _startup_heartbeat_count < 2 : _heartbeat_crc.get() != 0;
        const uint8_t heartbeat_length = ThrusterRS485::pack_heartbeat_frame(heartbeat, include_crc, heartbeat_addr);
        // Even a partial attempt owns the bus until its TX budget expires.
        // Incomplete writes do not advance the heartbeat timer and are retried.
        _heartbeat_tx_active = true;
        if (write_frame(heartbeat, heartbeat_length, now_us)) {
            _last_heartbeat_ms = now_ms;
            _heartbeat_started = true;
            if (startup_heartbeat) {
                _startup_heartbeat_count++;
            }
        }
        return;
    }

    const uint16_t rate_hz = constrain_int16(_rate, 1, 400);
    if (!force && _motor_started && now_ms - _last_send_ms < 1000U / rate_hz) {
        return;
    }
    if (_heartbeat_started &&
        (HEARTBEAT_INTERVAL_MS - (now_ms - _last_heartbeat_ms)) * 1000U <= 2U * transaction_time_us(25) + 2000U) {
        // Start draining early: budget queued wire time plus our conservative
        // post-pending wait. No new motor frame enters this guard window.
        return;
    }

    uint16_t motor_values[NUM_MOTORS];
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        motor_values[i] = get_motor_protocol_value(i, false);
    }

    uint8_t frame[25];
    if (!ThrusterRS485::pack_modbus_frame(motor_values, frame, motor_addr)) {
        return;
    }

    if (!write_frame(frame, sizeof(frame), now_us)) {
        return;
    }
    _last_send_ms = now_ms;
    _motor_started = true;
    log_motor_frame(motor_values);
}

void AP_ThrusterRS485::log_motor_frame(const uint16_t motor_values[8]) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: THRS
    // @Description: RS485 thruster frame as sent on the bus
    // @Field: TimeUS: Time since system startup
    // @Field: Yaw: yaw channel input
    // @Field: Fwd: forward channel input
    // @Field: Lat: lateral channel input
    // @Field: Thr: throttle channel input
    // @Field: M1: Motor1 protocol value
    // @Field: M2: Motor2 protocol value
    // @Field: M3: Motor3 protocol value
    // @Field: M4: Motor4 protocol value
    // @Field: M5: Motor5 protocol value
    // @Field: M6: Motor6 protocol value
    // @Field: M7: Motor7 protocol value
    // @Field: M8: Motor8 protocol value
    AP::logger().Write("THRS",
                       "TimeUS,Yaw,Fwd,Lat,Thr,M1,M2,M3,M4,M5,M6,M7,M8",
                       "s------------",
                       "F------------",
                       "QHHHHHHHHHHHH",
                       AP_HAL::micros64(),
                       rc().get_yaw_channel().get_radio_in(),
                       rc().get_forward_channel().get_radio_in(),
                       rc().get_lateral_channel().get_radio_in(),
                       rc().get_throttle_channel().get_radio_in(),
                       motor_values[0], motor_values[1], motor_values[2], motor_values[3],
                       motor_values[4], motor_values[5], motor_values[6], motor_values[7]);
#else
    (void)motor_values;
#endif
}

bool AP_ThrusterRS485::pre_arm_check(char *failure_msg, const uint8_t failure_msg_len) const
{
    if (_enable.get() == 0) {
        return true;
    }

    AP_HAL::UARTDriver *uart = _uart;
    if (uart == nullptr) {
        uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_ThrusterRS485, 0);
    }
    if (uart == nullptr) {
        hal.util->snprintf(failure_msg, failure_msg_len, "No uart");
        return false;
    }

    uint32_t motor_mask = _servo_ch_mask;
    if (motor_mask == 0) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            uint8_t chan;
            if (SRV_Channels::find_channel(SRV_Channel::Function(SRV_Channel::k_motor1 + i), chan)) {
                motor_mask |= (1U << chan);
            }
        }
    }
    if (motor_mask == 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, "No motor channels");
        return false;
    }

    return true;
}

#endif  // AP_THRUSTER_RS485_ENABLED
