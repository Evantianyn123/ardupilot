#pragma once

#include "AP_Baro_config.h"
#include "AP_Baro_Serial_Protocol.h"

#if AP_BARO_SERIAL_ENABLED

class AP_Baro_Serial_NMEA : public AP_Baro_Serial_Protocol {
public:
    void reset() override;
    bool parse_char(char c, float &pressure_pa, float &temperature_c) override;
    ParseError get_and_clear_error() override;

private:
    bool decode(char c);
    bool decode_latest_term();

    char _term[24];
    uint8_t _term_number;
    uint8_t _term_offset;
    uint8_t _checksum;
    bool _term_is_checksum;
    bool _sentence_valid;
    bool _sentence_done;

    float _parsed_pressure;
    float _parsed_temperature;
    bool _have_pressure;
    bool _have_temperature;

    ParseError _last_error;
};

#endif // AP_BARO_SERIAL_ENABLED
