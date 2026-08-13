#include "AP_Baro_Serial_NMEA.h"

#if AP_BARO_SERIAL_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

void AP_Baro_Serial_NMEA::reset()
{
    _term_number = 0;
    _term_offset = 0;
    _checksum = 0;
    _term_is_checksum = false;
    _sentence_valid = false;
    _sentence_done = true;
    _parsed_pressure = 0;
    _parsed_temperature = 25.0f;
    _have_pressure = false;
    _have_temperature = false;
    _last_error = ParseError::None;
}

AP_Baro_Serial_Protocol::ParseError AP_Baro_Serial_NMEA::get_and_clear_error()
{
    const ParseError err = _last_error;
    _last_error = ParseError::None;
    return err;
}

bool AP_Baro_Serial_NMEA::parse_char(char c, float &pressure_pa, float &temperature_c)
{
    if (decode(c)) {
        if (_have_pressure) {
            pressure_pa = _parsed_pressure;
            temperature_c = _have_temperature ? _parsed_temperature : 25.0f;
            _have_pressure = false;
            _have_temperature = false;
            return true;
        }
    }
    return false;
}

bool AP_Baro_Serial_NMEA::decode(char c)
{
    switch (c) {
    case ',':
        _checksum ^= c;
        FALLTHROUGH;
    case '\r':
    case '\n':
    case '*':
    {
        if (!_sentence_done && _sentence_valid) {
            _term[_term_offset] = 0;
            const bool valid = decode_latest_term();
            _term_number++;
            _term_offset = 0;
            _term_is_checksum = (c == '*');
            return valid;
        }
        return false;
    }
    case '$':
        _term_number = 0;
        _term_offset = 0;
        _checksum = 0;
        _term_is_checksum = false;
        _sentence_done = false;
        _sentence_valid = true;
        return false;
    }

    if (_term_offset < sizeof(_term) - 1) {
        _term[_term_offset++] = c;
    }
    if (!_term_is_checksum) {
        _checksum ^= c;
    }
    return false;
}

bool AP_Baro_Serial_NMEA::decode_latest_term()
{
    if (_term_is_checksum) {
        _sentence_done = true;
        uint8_t nibble_high = 0;
        uint8_t nibble_low = 0;
        if (!hex_to_uint8(_term[0], nibble_high) || !hex_to_uint8(_term[1], nibble_low)) {
            _last_error = ParseError::Checksum;
            return false;
        }
        const uint8_t checksum = (nibble_high << 4U) | nibble_low;
        if (checksum != _checksum) {
            _last_error = ParseError::Checksum;
            return false;
        }
        return _have_pressure;
    }

    if (_term_number == 0) {
        // talker ID (2 chars) + sentence type
        if (strlen(_term) < 5) {
            _sentence_valid = false;
            _last_error = ParseError::InvalidSentence;
            return false;
        }
        const char *term_type = &_term[2];
        if (strcmp(term_type, "PBRP") != 0) {
            _sentence_valid = false;
            _last_error = ParseError::InvalidSentence;
        }
        return false;
    }

    // $PBRP,pressure_pa,temp_c*XX
    if (_term_number == 1) {
        _parsed_pressure = strtof(_term, nullptr);
        _have_pressure = is_positive(_parsed_pressure);
    } else if (_term_number == 2) {
        _parsed_temperature = strtof(_term, nullptr);
        _have_temperature = true;
    }

    return false;
}

#endif // AP_BARO_SERIAL_ENABLED
