#include "AP_Baro_Serial.h"

#if AP_BARO_SERIAL_ENABLED

#include "AP_Baro_Serial_NMEA.h"
#include <AP_SerialManager/AP_SerialManager.h>

extern const AP_HAL::HAL &hal;

AP_Baro_Serial::AP_Baro_Serial(AP_Baro &baro, AP_Baro::SerialProtocol protocol, AP_Baro::baro_type_t type) :
    AP_Baro_Backend(baro),
    _uart(nullptr),
    _protocol(nullptr),
    _baro_type(type)
{
    _instance = _frontend.register_sensor();

    const AP_SerialManager &sm = AP::serialmanager();
    _uart = sm.find_serial(AP_SerialManager::SerialProtocol_Baro, 0);
    if (_uart == nullptr) {
        return;
    }

    const int8_t port_num = sm.find_portnum(AP_SerialManager::SerialProtocol_Baro, 0);
    set_bus_id(_instance, AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SERIAL, port_num, 0,
                                                      AP_Baro_Backend::DEVTYPE_BARO_SERIAL));

    _uart->begin(sm.find_baudrate(AP_SerialManager::SerialProtocol_Baro, 0));

    _protocol = create_protocol(protocol);
    if (_protocol != nullptr) {
        _protocol->reset();
    }

    _frontend.set_type(_instance, _baro_type);
}

AP_Baro_Serial::~AP_Baro_Serial()
{
    delete _protocol;
}

AP_Baro_Serial_Protocol *AP_Baro_Serial::create_protocol(AP_Baro::SerialProtocol protocol)
{
    switch (protocol) {
    case AP_Baro::SerialProtocol::NMEA:
        return new AP_Baro_Serial_NMEA();
    case AP_Baro::SerialProtocol::None:
    default:
        return nullptr;
    }
}

void AP_Baro_Serial::update_healthy_flag(uint8_t instance)
{
    (void)instance;

    if (_instance >= _frontend._num_sensors) {
        return;
    }

    WITH_SEMAPHORE(_sem);

    // Serial baro receives discrete external PBRP frames; bench setups may
    // hold pressure constant. Require recent fusion, not value change.
    const uint32_t now = AP_HAL::millis();
    _frontend.sensors[_instance].healthy =
        (now - _frontend.sensors[_instance].last_update_ms < BARO_TIMEOUT_MS) &&
        !is_zero(_frontend.sensors[_instance].pressure);

    if (_frontend.sensors[_instance].temperature < -200 ||
        _frontend.sensors[_instance].temperature > 200) {
        _frontend.sensors[_instance].healthy = false;
    }
}

AP_Baro_Backend *AP_Baro_Serial::probe(AP_Baro &baro)
{
    const AP_Baro::SerialProtocol protocol =
        AP_Baro::SerialProtocol(baro._serial_protocol.get());

    if (protocol == AP_Baro::SerialProtocol::None) {
        return nullptr;
    }

    const AP_SerialManager &sm = AP::serialmanager();
    if (!sm.have_serial(AP_SerialManager::SerialProtocol_Baro, 0)) {
        return nullptr;
    }

    const AP_Baro::baro_type_t type =
        AP_Baro::baro_type_t(baro._serial_baro_type.get());

    return new AP_Baro_Serial(baro, protocol, type);
}

void AP_Baro_Serial::update()
{
    if (_uart == nullptr || _protocol == nullptr) {
        return;
    }

    float pressure_pa = 0;
    float temperature_c = 25.0f;

    int16_t nbytes = _uart->available();
    while (nbytes-- > 0) {
        const int16_t c = _uart->read();
        if (c < 0) {
            break;
        }

        if (_protocol->parse_char(char(c), pressure_pa, temperature_c)) {
            if (pressure_ok(pressure_pa)) {
                _sum_pressure += pressure_pa;
                _sum_temperature += temperature_c;
                _count++;
            }
        }
    }

    if (_count > 0) {
        const float avg_pressure = _sum_pressure / _count;
        const float avg_temperature = _sum_temperature / _count;

        WITH_SEMAPHORE(_sem);
        _copy_to_frontend(_instance, avg_pressure, avg_temperature);

        _sum_pressure = 0;
        _sum_temperature = 0;
        _count = 0;
    }
}

#endif // AP_BARO_SERIAL_ENABLED
