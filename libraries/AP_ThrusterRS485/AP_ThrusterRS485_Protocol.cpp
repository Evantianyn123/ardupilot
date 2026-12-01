#include "AP_ThrusterRS485.h"

#if AP_THRUSTER_RS485_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>

namespace ThrusterRS485 {

static constexpr float OUTPUT_LIMIT_V = 10.0f;
static constexpr float THRUST_DEADBAND = 0.02f;

float pwm_to_voltage(uint16_t pwm, float fwd_min, float rev_min, float fwd_max, float rev_max)
{
    float thrust = (float((int)pwm) - 1500.0f) / 500.0f;
    thrust = constrain_float(thrust, -1.0f, 1.0f);
    fwd_max = constrain_float(fwd_max, 0.0f, OUTPUT_LIMIT_V);
    rev_max = constrain_float(rev_max, 0.0f, OUTPUT_LIMIT_V);

    if (fabsf(thrust) < THRUST_DEADBAND) {
        return 0.0f;
    }
    if (thrust > 0) {
        const float fwd_start = fwd_min;
        const float t = (thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
        return fwd_start - t * (fwd_start - fwd_max);
    }
    const float rev_start = rev_min;
    const float t = (-thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
    return rev_start + t * (rev_max - rev_start);
}

uint16_t voltage_to_protocol(float v)
{
    v = constrain_float(v, 0.0f, OUTPUT_LIMIT_V);
    return uint16_t(lroundf(v * 1000.0f));
}

bool pack_modbus_frame(const uint16_t motor_values[8], uint8_t frame[25], uint8_t address)
{
    static const uint8_t header[7] = {0x01, 0x10, 0x00, 0x00, 0x00, 0x08, 0x10};
    memcpy(frame, header, sizeof(header));
    frame[0] = address;

    for (uint8_t i = 0; i < 8; i++) {
        const uint16_t val = motor_values[i];
        frame[7 + i * 2] = val >> 8;
        frame[7 + i * 2 + 1] = val & 0xFF;
    }

    const uint16_t crc = calc_crc_modbus(frame, 23);
    frame[23] = crc & 0xFF;
    frame[24] = crc >> 8;
    return true;
}

uint8_t pack_heartbeat_frame(uint8_t frame[13], bool include_crc, uint8_t address)
{
    static const uint8_t payload[11] = {0x1E, 0x10, 0x00, 0x03, 0x00, 0x02, 0x04, 0x00, 0x02, 0x00, 0x0D};
    memcpy(frame, payload, sizeof(payload));
    frame[0] = address;
    if (!include_crc) {
        return sizeof(payload);
    }
    const uint16_t crc = calc_crc_modbus(frame, sizeof(payload));
    frame[11] = crc & 0xFF;
    frame[12] = crc >> 8;
    return 13;
}

}

#endif  // AP_THRUSTER_RS485_ENABLED
