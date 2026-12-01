#pragma once
#include <cstdint>
class SRV_Channel {
public:
    enum Function { k_motor1 = 33 };
    uint16_t pwm = 1500;
    uint16_t get_output_pwm() const { return pwm; }
};
namespace SRV_Channels {
inline bool find_channel(SRV_Channel::Function fn, uint8_t &channel) {
    channel = uint8_t(fn) - 33;
    return channel < 8;
}
inline SRV_Channel *srv_channel(uint8_t index) {
    static SRV_Channel channels[8];
    return index < 8 ? &channels[index] : nullptr;
}
inline void set_digital_outputs(uint32_t, uint32_t) {}
}
