#include "../yaw_hold.h"

#include <cassert>
#include <cstdio>
#include <limits>

using State = SubYawHold::State;

static SubYawHold::Result update(SubYawHold &hold, uint32_t now, bool pilot, float rate,
                                 float threshold = 1.5f, uint16_t stopped_ms = 400,
                                 uint16_t timeout_ms = 8000)
{
    return hold.update(now, pilot, rate, threshold, stopped_ms, timeout_ms);
}

int main()
{
    SubYawHold hold;

    // Mode entry while moving must brake, never immediately capture heading.
    hold.reset(100);
    assert(update(hold, 100, false, 40).state == State::BRAKE);
    assert(update(hold, 350, false, 35).state == State::BRAKE);

    // A full continuous low-rate interval is required, including its boundary.
    assert(update(hold, 1000, false, 1).state == State::BRAKE);
    assert(update(hold, 1399, false, -1).state == State::BRAKE);
    auto result = update(hold, 1400, false, 0);
    assert(result.state == State::HOLD && result.reset_target);
    result = update(hold, 2000, false, 0.3f);
    assert(result.state == State::HOLD && !result.reset_target);
    result = update(hold, 2005, false, 20);
    assert(result.state == State::HOLD && !result.reset_target);

    // A new input resumes pilot control once; continuous input preserves target shaping.
    result = update(hold, 2010, true, 0);
    assert(result.state == State::PILOT && result.reset_target);
    result = update(hold, 2020, true, 20);
    assert(result.state == State::PILOT && !result.reset_target);
    result = update(hold, 2030, false, 20);
    assert(result.state == State::BRAKE && result.reset_target);
    assert(update(hold, 2280, false, 20).state == State::BRAKE);

    // Both positive and negative motion reset stopped confirmation.
    update(hold, 3000, false, 1);
    assert(update(hold, 3399, false, 2).state == State::BRAKE);
    update(hold, 3400, false, 1);
    assert(update(hold, 3799, false, -2).state == State::BRAKE);
    update(hold, 3800, false, 0);
    assert(update(hold, 4199, false, 0).state == State::BRAKE);
    assert(update(hold, 4200, false, 0).state == State::HOLD);

    // Invalid rates cannot be mistaken for a stopped vehicle.
    hold.reset(5000);
    update(hold, 5000, false, 0);
    update(hold, 5399, false, std::numeric_limits<float>::quiet_NaN());
    update(hold, 5400, false, 0);
    update(hold, 5799, false, std::numeric_limits<float>::infinity());
    assert(update(hold, 5800, false, 0).state == State::BRAKE);
    assert(update(hold, 6200, false, 0).state == State::HOLD);

    // Timeout warns once and never forces heading capture or blocks later recovery.
    hold.reset(10000);
    assert(!update(hold, 17999, false, 30).timeout_warning);
    result = update(hold, 18000, false, 30);
    assert(result.state == State::BRAKE && result.timeout_warning);
    assert(!update(hold, 19000, false, 30).timeout_warning);
    update(hold, 20000, false, 0);
    assert(update(hold, 20400, false, 0).state == State::HOLD);

    // Pilot input cancels braking even after its timeout and starts a fresh deadline.
    hold.reset(30000);
    update(hold, 38000, false, 20);
    assert(update(hold, 39000, true, 20).state == State::PILOT);
    update(hold, 40000, false, 20);
    assert(!update(hold, 47999, false, 20).timeout_warning);
    assert(update(hold, 48000, false, 20).timeout_warning);

    // Non-default threshold, confirmation and warning timing are honored.
    hold.reset(50000);
    assert(update(hold, 50000, false, 2, 3, 1200, 3000).state == State::BRAKE);
    assert(update(hold, 51199, false, -3, 3, 1200, 3000).state == State::BRAKE);
    assert(update(hold, 51200, false, 3, 3, 1200, 3000).state == State::HOLD);

    // Unsigned elapsed-time arithmetic must work across the 49-day clock wrap.
    constexpr uint32_t before_wrap = UINT32_MAX - 199;
    hold.reset(before_wrap);
    update(hold, before_wrap, false, 0);
    assert(update(hold, 199, false, 0).state == State::BRAKE);
    assert(update(hold, 200, false, 0).state == State::HOLD);
    hold.reset(UINT32_MAX - 999);
    result = update(hold, 7000, false, 30);
    assert(result.state == State::BRAKE && result.timeout_warning);

    // Reinitialization must discard a previous hold and its partially elapsed timers.
    hold.reset(9000);
    result = update(hold, 9000, false, 0);
    assert(result.state == State::BRAKE && result.reset_target);
    hold.reset(9300);
    assert(update(hold, 9300, false, 0).state == State::BRAKE);
    assert(update(hold, 9600, false, 0).state == State::BRAKE);
    assert(update(hold, 9700, false, 0).state == State::HOLD);

    std::puts("SubYawHold: all transition, timing, invalid-rate and wraparound assertions passed");
    return 0;
}
