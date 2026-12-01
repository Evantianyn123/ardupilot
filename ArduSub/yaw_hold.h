#pragma once

#include <cmath>
#include <stdint.h>

// State transitions are independent of the attitude controller so timing and
// stop detection can be tested without simulated vehicle dynamics.
class SubYawHold
{
public:
    enum class State : uint8_t {
        PILOT,
        BRAKE,
        HOLD,
    };

    struct Result {
        State state;
        bool reset_target;
        bool timeout_warning;
    };

    void reset(uint32_t now_ms)
    {
        _state = State::BRAKE;
        _brake_start_ms = now_ms;
        _stopped_since_ms = now_ms;
        _below_rate = false;
        _timeout_reported = false;
        _reset_target = true;
    }

    Result update(uint32_t now_ms, bool pilot_input, float yaw_rate_dps,
                  float stopped_rate_dps, uint16_t stopped_time_ms, uint16_t timeout_ms)
    {
        Result result{_state, _reset_target, false};

        if (pilot_input) {
            result.reset_target = _state != State::PILOT;
            _state = State::PILOT;
            _below_rate = false;
            _timeout_reported = false;
        } else if (_state == State::PILOT) {
            reset(now_ms);
            result.reset_target = true;
        }

        if (_state == State::BRAKE) {
            if (std::isfinite(yaw_rate_dps) && fabsf(yaw_rate_dps) <= stopped_rate_dps) {
                if (!_below_rate) {
                    _stopped_since_ms = now_ms;
                    _below_rate = true;
                }
                if (uint32_t(now_ms - _stopped_since_ms) >= stopped_time_ms) {
                    _state = State::HOLD;
                    result.reset_target = true;
                }
            } else {
                _below_rate = false;
            }

            // A timeout is a warning, not evidence of being stopped. Keep braking
            // until the measured rate qualifies or the pilot requests another turn.
            if (_state == State::BRAKE && !_timeout_reported &&
                uint32_t(now_ms - _brake_start_ms) >= timeout_ms) {
                _timeout_reported = true;
                result.timeout_warning = true;
            }
        }

        result.state = _state;
        _reset_target = false;
        return result;
    }

private:
    State _state{State::BRAKE};
    uint32_t _brake_start_ms{0};
    uint32_t _stopped_since_ms{0};
    bool _below_rate{false};
    bool _timeout_reported{false};
    bool _reset_target{true};
};
