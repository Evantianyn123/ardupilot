#pragma once

#include "AP_Baro_Backend.h"
#include "AP_Baro_Serial_Protocol.h"

#if AP_BARO_SERIAL_ENABLED

class AP_Baro_Serial : public AP_Baro_Backend {
public:
    AP_Baro_Serial(AP_Baro &baro, AP_Baro::SerialProtocol protocol, AP_Baro::baro_type_t type);
    ~AP_Baro_Serial() override;

    void update() override;
    void update_healthy_flag(uint8_t instance) override;

    static AP_Baro_Backend *probe(AP_Baro &baro);

private:
    AP_Baro_Serial_Protocol *create_protocol(AP_Baro::SerialProtocol protocol);

    AP_HAL::UARTDriver *_uart;
    AP_Baro_Serial_Protocol *_protocol;
    uint8_t _instance;
    AP_Baro::baro_type_t _baro_type;

    float _sum_pressure;
    float _sum_temperature;
    uint16_t _count;
};

#endif // AP_BARO_SERIAL_ENABLED
