#pragma once
#include "AP_HAL_Boards.h"
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#define CLASS_NO_COPY(name) name(const name &) = delete; name &operator=(const name &) = delete
namespace AP_HAL {
extern uint64_t test_time_us;
inline uint32_t millis() { return uint32_t(test_time_us / 1000); }
inline uint32_t micros() { return uint32_t(test_time_us); }
inline uint64_t micros64() { return test_time_us; }
class UARTDriver {
public:
    enum flow_control { FLOW_CONTROL_DISABLE };
    virtual ~UARTDriver() = default;
    virtual uint32_t available() = 0;
    virtual int16_t read() = 0;
    virtual bool tx_pending() = 0;
    virtual uint32_t txspace() = 0;
    virtual size_t write(const uint8_t *, size_t) = 0;
    virtual void set_flow_control(flow_control) {}
};
class Util {
public:
    enum safety_state { SAFETY_DISARMED, SAFETY_ARMED };
    bool armed = true;
    safety_state safety = SAFETY_ARMED;
    bool get_soft_armed() const { return armed; }
    safety_state safety_switch_state() const { return safety; }
    int snprintf(char *buffer, size_t length, const char *fmt, ...) {
        va_list args;
        va_start(args, fmt);
        const int result = std::vsnprintf(buffer, length, fmt, args);
        va_end(args);
        return result;
    }
};
struct HAL { Util *util; };
}
