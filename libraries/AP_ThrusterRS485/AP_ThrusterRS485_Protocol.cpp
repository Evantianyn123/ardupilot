#include "AP_ThrusterRS485.h"

#if AP_THRUSTER_RS485_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>

namespace ThrusterRS485 {

static constexpr float FWD_MAX_ACTIVE = 1.5f;
static constexpr float REV_MAX_ACTIVE = 9.0f;
static constexpr float THRUST_DEADBAND = 0.005f;

// the driver treats 4.5V to 5.5V as a stop band, so the smallest non-zero
// command must start clear of those edges or small yaw demands never spin
static constexpr float FWD_START_MAX = 4.0f;
static constexpr float REV_START_MIN = 6.0f;

float pwm_to_voltage(uint16_t pwm, float fwd_min, float rev_min)
{
    float thrust = (float((int)pwm) - 1500.0f) / 500.0f;
    thrust = constrain_float(thrust, -1.0f, 1.0f);

    if (fabsf(thrust) < THRUST_DEADBAND) {
        return 0.0f;
    }
    if (thrust > 0) {
        const float fwd_start = MIN(fwd_min, FWD_START_MAX);
        const float t = (thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
        return fwd_start - t * (fwd_start - FWD_MAX_ACTIVE);
    }
    const float rev_start = MAX(rev_min, REV_START_MIN);
    const float t = (-thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
    return rev_start + t * (REV_MAX_ACTIVE - rev_start);
}

uint16_t voltage_to_protocol(float v)
{
    v = constrain_float(v, 0.0f, REV_MAX_ACTIVE);
    return uint16_t(lroundf(v * 1000.0f));
}

bool pack_modbus_frame(const uint16_t motor_values[8], uint8_t frame[25])
{
    static const uint8_t header[7] = {0x01, 0x10, 0x00, 0x00, 0x00, 0x08, 0x10};
    memcpy(frame, header, sizeof(header));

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

}

#endif  // AP_THRUSTER_RS485_ENABLED
