#pragma once
#include <AP_HAL/AP_HAL.h>
extern AP_HAL::UARTDriver *test_uart;
extern uint32_t test_baudrate;
class AP_SerialManager {
public:
    enum SerialProtocol { SerialProtocol_ThrusterRS485 = 51 };
    AP_HAL::UARTDriver *find_serial(SerialProtocol, uint8_t) const { return test_uart; }
    uint32_t find_baudrate(SerialProtocol, uint8_t) const { return test_baudrate; }
};
namespace AP {
inline AP_SerialManager &serialmanager() { static AP_SerialManager manager; return manager; }
}
