#pragma once

#include "AP_ThrusterRS485_config.h"

#if AP_THRUSTER_RS485_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>

class AP_ThrusterRS485 {
public:
    AP_ThrusterRS485();

    CLASS_NO_COPY(AP_ThrusterRS485);

    static const struct AP_Param::GroupInfo var_info[];

    static AP_ThrusterRS485 *get_singleton() {
        return _singleton;
    }

    void update(bool force = false);

    bool pre_arm_check(char *failure_msg, const uint8_t failure_msg_len) const;

private:
    static AP_ThrusterRS485 *_singleton;

    void init();
    void log_motor_frame(const uint16_t motor_values[8]) const;

    uint16_t get_motor_protocol_value(uint8_t motor_index, bool force_stop) const;
    bool bus_ready(uint32_t now_us);
    uint32_t transaction_time_us(uint8_t frame_length) const;
    bool write_frame(const uint8_t *frame, uint8_t length, uint32_t now_us);

    AP_HAL::UARTDriver *_uart;
    AP_Int8 _enable;
    AP_Int32 _reverse_mask;
    AP_Int16 _rate;
    AP_Float _fwd_min;
    AP_Float _rev_min;
    AP_Float _fwd_max;
    AP_Float _rev_max;
    AP_Int8 _heartbeat_crc;
    AP_Int16 _motor_addr;
    AP_Int16 _heartbeat_addr;

    uint32_t _servo_ch_mask;
    uint8_t _motor_chan[8];
    uint32_t _last_send_ms;
    uint32_t _last_heartbeat_ms;
    uint32_t _last_frame_us;
    uint32_t _frame_wait_us;
    uint32_t _baudrate;
    uint32_t _frame_gap_us;
    uint8_t _startup_heartbeat_count;
    bool _motor_started;
    bool _heartbeat_started;
    bool _heartbeat_tx_active;
    bool _stop_pending;
    bool _initialised;
};

namespace ThrusterRS485 {
float pwm_to_voltage(uint16_t pwm, float fwd_min, float rev_min, float fwd_max, float rev_max);
uint16_t voltage_to_protocol(float v);
bool pack_modbus_frame(const uint16_t motor_values[8], uint8_t frame[25], uint8_t address);
uint8_t pack_heartbeat_frame(uint8_t frame[13], bool include_crc, uint8_t address);
}

#endif  // AP_THRUSTER_RS485_ENABLED
