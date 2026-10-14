#include "AP_ThrusterRS485.h"

#if AP_THRUSTER_RS485_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <RC_Channel/RC_Channel.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL &hal;

AP_ThrusterRS485 *AP_ThrusterRS485::_singleton;

static constexpr uint8_t NUM_MOTORS = 8;
static constexpr uint8_t INVALID_MOTOR_CHAN = 0xFF;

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
    // @Description: Minimum forward thruster voltage at the smallest non-zero forward command. Values above 4.0 are clipped to 4.0 to stay clear of the driver stop band.
    // @Units: V
    // @Range: 1.5 4.0
    // @User: Advanced
    AP_GROUPINFO("FWDMIN", 4, AP_ThrusterRS485, _fwd_min, 4.0f),

    // @Param: REVMIN
    // @DisplayName: Minimum reverse voltage
    // @Description: Minimum reverse thruster voltage at the smallest non-zero reverse command. Values below 6.0 are clipped to 6.0 to stay clear of the driver stop band.
    // @Units: V
    // @Range: 6.0 9.0
    // @User: Advanced
    AP_GROUPINFO("REVMIN", 5, AP_ThrusterRS485, _rev_min, 6.0f),

    AP_GROUPEND
};

AP_ThrusterRS485::AP_ThrusterRS485() :
    _uart(nullptr),
    _servo_ch_mask(0),
    _last_send_ms(0),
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

    if (_motor_chan[motor_index] == INVALID_MOTOR_CHAN) {
        return 0;
    }

    if (force_stop) {
        return 0;
    }

    const SRV_Channel *c = SRV_Channels::srv_channel(_motor_chan[motor_index]);
    if (c == nullptr) {
        return 0;
    }

    uint16_t pwm = constrain_int16(c->get_output_pwm(), 1000, 2000);
    if (_reverse_mask & (1U << motor_index)) {
        pwm = 2000 - pwm;
    }

    const float voltage = ThrusterRS485::pwm_to_voltage(pwm, _fwd_min, _rev_min);
    return ThrusterRS485::voltage_to_protocol(voltage);
}

void AP_ThrusterRS485::update(bool force)
{
    if (_enable.get() == 0) {
        return;
    }

    if (!_initialised) {
        init();
        return;
    }

    if (_servo_ch_mask == 0 || _uart == nullptr) {
        return;
    }

    if (!hal.util->get_soft_armed() ||
        hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        return;
    }

    const uint16_t rate_hz = constrain_int16(_rate, 1, 400);
    const uint32_t now_ms = AP_HAL::millis();
    if (!force && now_ms - _last_send_ms < 1000U / rate_hz) {
        return;
    }

    while (_uart->available() > 0) {
        _uart->read();
    }

    uint16_t motor_values[NUM_MOTORS];
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        motor_values[i] = get_motor_protocol_value(i, false);
    }

    uint8_t frame[25];
    if (!ThrusterRS485::pack_modbus_frame(motor_values, frame)) {
        return;
    }

    _uart->write(frame, sizeof(frame));
    _last_send_ms = now_ms;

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
