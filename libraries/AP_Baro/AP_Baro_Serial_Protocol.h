#pragma once

#include <stdint.h>

/*
  Abstract protocol parser for serial barometer backends.
  Each protocol implements a byte-at-a-time state machine.
 */
class AP_Baro_Serial_Protocol {
public:
    virtual ~AP_Baro_Serial_Protocol() {}

    virtual void reset() {}

    /*
      Parse one character. Returns true when a complete valid
      measurement is available. pressure_pa in Pascals,
      temperature_c in degrees Celsius.
     */
    virtual bool parse_char(char c, float &pressure_pa, float &temperature_c) = 0;

    enum class ParseError : uint8_t {
        None = 0,
        Checksum,
        InvalidSentence,
    };

    virtual ParseError get_and_clear_error()
    {
        return ParseError::None;
    }
};
