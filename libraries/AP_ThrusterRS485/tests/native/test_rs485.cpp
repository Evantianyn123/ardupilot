// Native integration test: compile the actual driver/packer/CRC with mock I/O.
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <cassert>
#include <cstdio>
#include <vector>
#include <limits>
#define private public
#include "../../AP_ThrusterRS485.h"
#undef private
#include <SRV_Channel/SRV_Channel.h>

uint64_t AP_HAL::test_time_us = 0;
AP_HAL::Util test_util;
const AP_HAL::HAL test_hal{&test_util};
const AP_HAL::HAL &hal = test_hal;
AP_HAL::UARTDriver *test_uart = nullptr;
uint32_t test_baudrate = 9600;

struct Packet {
    uint64_t time_us;
    std::vector<uint8_t> bytes;
};
class UART : public AP_HAL::UARTDriver {
public:
    std::vector<Packet> packets;
    uint32_t space = 128;
    uint32_t rx = 0;
    uint32_t receive_calls = 0;
    bool pending = false;
    bool partial = false;
    uint32_t available() override { receive_calls++; return rx; }
    int16_t read() override { receive_calls++; if (rx) { rx--; } return 0; }
    bool tx_pending() override { return pending; }
    uint32_t txspace() override { return space; }
    size_t write(const uint8_t *data, size_t length) override {
        if (partial) { length--; }
        packets.push_back({AP_HAL::test_time_us, std::vector<uint8_t>(data, data + length)});
        return length;
    }
};

static void prepare(AP_ThrusterRS485 &driver, UART &uart, uint64_t start = 1000000)
{
    test_uart = &uart;
    AP_HAL::test_time_us = start;
    test_util.armed = true;
    test_util.safety = AP_HAL::Util::SAFETY_ARMED;
    driver._enable = 1;
    driver._rate = 30;
    driver._heartbeat_crc = 1;
    driver._motor_addr = 1;
    driver._heartbeat_addr = 30;
    driver._fwd_min = 4.5f;
    driver._rev_min = 5.5f;
    driver._fwd_max = 1.5f;
    driver._rev_max = 9.0f;
    driver.update();
    assert(driver._initialised);
}

static void tick(AP_ThrusterRS485 &driver, uint32_t duration_ms, bool force = false)
{
    for (uint32_t i = 0; i < duration_ms; i++) {
        AP_HAL::test_time_us += 1000;
        driver.update(force);
    }
}

static void cadence(uint16_t rate, uint32_t baud, bool force, uint64_t start = 1000000)
{
    test_baudrate = baud;
    UART uart;
    AP_ThrusterRS485 driver;
    prepare(driver, uart, start);
    uart.rx = 3; // Unexpected RX bytes must not affect this transmit-only driver.
    driver._rate = rate;
    tick(driver, 3100, force);
    assert(uart.packets.front().bytes[0] == 1); // Fresh command before watchdog enable.
    unsigned hearts = 0;
    uint64_t last = 0;
    for (size_t i = 0; i < uart.packets.size(); i++) {
        const Packet &p = uart.packets[i];
        if (p.bytes.size() != 11) { assert(calc_crc_modbus(p.bytes.data(), p.bytes.size()) == 0); }
        if (i) {
            const auto &previous = uart.packets[i-1];
            const uint64_t minimum = (previous.bytes.size()*11000000ULL+baud-1)/baud + driver._frame_gap_us;
            assert(p.time_us-previous.time_us >= minimum);
        }
        if (p.bytes[0] == 0x1E) {
            assert(p.bytes.size() == ((hearts == 2 || hearts == 3) ? 11U : 13U));
            if (hearts >= 4) {
                assert(p.time_us-last == 500000);
                const uint64_t guard = 2U * driver.transaction_time_us(25) + 2000U;
                for (size_t j=0; j<i; j++) {
                    if (uart.packets[j].bytes[0] == 1) {
                        assert(uart.packets[j].time_us < p.time_us - guard);
                    }
                }
            }
            last = p.time_us;
            hearts++;
        } else {
            assert(p.bytes.size() == 25 && p.bytes[0] == 1);
        }
    }
    assert(hearts >= 6);
    assert(uart.receive_calls == 0 && uart.rx == 3);
}

int main()
{
    uint8_t heartbeat[13];
    assert(ThrusterRS485::pack_heartbeat_frame(heartbeat, true, 0x1E) == 13);
    const uint8_t expected[] = {0x1E,0x10,0x00,0x03,0x00,0x02,0x04,0x00,0x02,0x00,0x0D,0xB7,0x6B};
    assert(memcmp(heartbeat, expected, sizeof(expected)) == 0);
    static_assert(sizeof(heartbeat) == sizeof(expected), "Heartbeat must have exactly 13 bytes");
    assert(calc_crc_modbus(heartbeat, sizeof(heartbeat)) == 0);
    printf("Heartbeat:");
    for (uint8_t v : heartbeat) { printf(" %02X", v); }
    puts("");
    cadence(1,9600,false); // Heartbeats must not inherit a 1Hz motor setting.
    cadence(30,9600,false);
    cadence(400,115200,true); // force must not bypass the heartbeat or frame gap.
    cadence(400,9600,false,uint64_t(UINT32_MAX-1000U)*1000ULL); // millis wrap.
    cadence(30,9600,false,uint64_t(UINT32_MAX)-1000000ULL); // micros wrap.

    UART uart;
    AP_ThrusterRS485 driver;
    prepare(driver, uart);
    uart.space = 0;
    tick(driver, 600);
    assert(uart.packets.empty() && !driver._heartbeat_started && !driver._motor_started);
    uart.space = 128;
    uart.partial = true;
    tick(driver, 1);
    assert(!driver._motor_started && driver._last_send_ms == 0);
    uart.partial = false;
    tick(driver, 100);
    assert(driver._heartbeat_started);
    const uint32_t heart_time = driver._last_heartbeat_ms;
    uart.pending = true;
    tick(driver, 1200);
    assert(driver._last_heartbeat_ms == heart_time);
    uart.pending = false;
    uart.space = 0;
    tick(driver, 50);
    assert(driver._last_heartbeat_ms == heart_time);
    uart.space = 128;
    uart.partial = true;
    tick(driver, 1);
    assert(driver._last_heartbeat_ms == heart_time);
    uart.partial = false;
    tick(driver, 100);
    assert(driver._last_heartbeat_ms != heart_time);

    const size_t count = uart.packets.size();
    test_util.armed = false;
    tick(driver, 700,true);
    assert(uart.packets.size() == count+1 && !driver._heartbeat_started);
    for (unsigned i=7; i<23; i++) { assert(uart.packets.back().bytes[i] == 0); }
    test_util.armed = true;
    tick(driver, 100);
    assert(uart.packets[count+1].bytes[0] == 1); // Re-arm also refreshes commands first.
    test_util.safety = AP_HAL::Util::SAFETY_DISARMED;
    const size_t safe_count = uart.packets.size();
    tick(driver, 700,true);
    assert(uart.packets.size() == safe_count+1 && !driver._heartbeat_started);
    test_util.safety = AP_HAL::Util::SAFETY_ARMED;
    driver._enable = 0;
    tick(driver, 700,true);
    assert(uart.packets.size() == safe_count+1);
    // Heartbeat owns TX while the HAL reports pending data.
    UART exclusive_uart;
    AP_ThrusterRS485 exclusive;
    prepare(exclusive, exclusive_uart);
    tick(exclusive, 40);
    assert(exclusive._heartbeat_tx_active);
    const auto exclusive_count = exclusive_uart.packets.size();
    exclusive_uart.pending = true;
    tick(exclusive, 100, true);
    assert(exclusive._heartbeat_tx_active && exclusive_uart.packets.size() == exclusive_count);
    exclusive_uart.pending = false;
    tick(exclusive, 5, true);
    assert(exclusive_uart.packets.size() == exclusive_count);
    tick(exclusive, 100, true);
    assert(exclusive_uart.packets.size() > exclusive_count);
    // Toggle the real parameter and verify actual UART lengths, not just packing.
    UART selectable_uart;
    AP_ThrusterRS485 selectable;
    prepare(selectable, selectable_uart);
    selectable._heartbeat_crc = 0;
    tick(selectable, 1100);
    unsigned raw_count = 0;
    unsigned selectable_hearts = 0;
    for (const auto &packet : selectable_uart.packets) {
        if (packet.bytes[0] == 0x1E) {
            assert(packet.bytes.size() == (selectable_hearts < 2 ? 13U : 11U));
            assert(memcmp(packet.bytes.data(), expected, 11) == 0);
            selectable_hearts++;
            if (packet.bytes.size() == 11) { raw_count++; }
        } else {
            assert(packet.bytes.size() == 25 && calc_crc_modbus(packet.bytes.data(), 25) == 0);
        }
    }
    assert(raw_count >= 2);
    const auto toggle_count = selectable_uart.packets.size();
    selectable._heartbeat_crc = 1;
    tick(selectable, 1100);
    unsigned crc_count = 0;
    for (size_t i=toggle_count; i<selectable_uart.packets.size(); i++) {
        const auto &packet = selectable_uart.packets[i];
        assert(calc_crc_modbus(packet.bytes.data(), packet.bytes.size()) == 0);
        if (packet.bytes[0] == 0x1E) {
            assert(packet.bytes.size() == 13);
            crc_count++;
        }
    }
    assert(crc_count >= 2);
    for (int crc_setting = 0; crc_setting < 2; crc_setting++) {
        UART stop_uart;
        AP_ThrusterRS485 stopping;
        prepare(stopping, stop_uart);
        stopping._heartbeat_crc = crc_setting;
        // Never-armed startup remains silent.
        test_util.armed = false;
        tick(stopping, 100);
        assert(stop_uart.packets.empty());
        SRV_Channels::srv_channel(0)->pwm = 1700;
        test_util.armed = true;
        tick(stopping, 2200);
        assert(stop_uart.packets.back().bytes[0] == 1 && stop_uart.packets.back().bytes[7] != 0);
        const auto active_count = stop_uart.packets.size();
        stop_uart.pending = true;
        test_util.armed = false;
        tick(stopping, 100);
        assert(stopping._stop_pending && stop_uart.packets.size() == active_count);
        stop_uart.pending = false;
        stop_uart.space = 0;
        tick(stopping, 100);
        assert(stopping._stop_pending && stop_uart.packets.size() == active_count);
        stop_uart.space = 128;
        stop_uart.partial = true;
        tick(stopping, 100);
        assert(stopping._stop_pending);
        stop_uart.partial = false;
        tick(stopping, 100);
        assert(!stopping._stop_pending);
        const auto &zero = stop_uart.packets.back().bytes;
        assert(zero.size() == 25 && zero[0] == 1 && calc_crc_modbus(zero.data(), zero.size()) == 0);
        for (unsigned i=7; i<23; i++) { assert(zero[i] == 0); }
        const auto stopped_count = stop_uart.packets.size();
        tick(stopping, 1500);
        assert(stop_uart.packets.size() == stopped_count);
        // A quick re-arm must send the queued zero before a fresh active frame.
        test_util.armed = true;
        tick(stopping, 200);
        stop_uart.pending = true;
        test_util.armed = false;
        tick(stopping, 1);
        assert(stopping._stop_pending);
        const auto rapid_count = stop_uart.packets.size();
        test_util.armed = true;
        stop_uart.pending = false;
        tick(stopping, 200);
        assert(stop_uart.packets[rapid_count].bytes[0] == 1);
        for (unsigned i=7; i<23; i++) { assert(stop_uart.packets[rapid_count].bytes[i] == 0); }
        assert(stop_uart.packets[rapid_count+1].bytes[0] == 1 && stop_uart.packets[rapid_count+1].bytes[7] != 0);
        SRV_Channels::srv_channel(0)->pwm = 1500;
    }
    // Startup writes must not be skipped by congestion or partial writes.
    UART boot_uart;
    AP_ThrusterRS485 boot;
    prepare(boot, boot_uart);
    tick(boot, 1);
    assert(boot._motor_started && boot._startup_heartbeat_count == 0);
    boot_uart.space = 0;
    tick(boot, 100);
    assert(boot._startup_heartbeat_count == 0);
    boot_uart.space = 128;
    boot_uart.partial = true;
    tick(boot, 100);
    assert(boot._startup_heartbeat_count == 0);
    boot_uart.partial = false;
    const auto boot_retry = boot_uart.packets.size();
    tick(boot, 250);
    assert(boot._startup_heartbeat_count == 4);
    unsigned boot_hearts = 0;
    for (size_t i=boot_retry; i<boot_uart.packets.size(); i++) {
        const auto &packet = boot_uart.packets[i];
        if (packet.bytes[0] == 0x1E) {
            assert(packet.bytes.size() == (boot_hearts < 2 ? 13U : 11U));
            assert(memcmp(packet.bytes.data(), expected, 11) == 0);
            boot_hearts++;
        }
    }
    assert(boot_hearts == 4);
    test_util.armed = false;
    tick(boot, 200);
    assert(boot._startup_heartbeat_count == 0);
    const auto reboot_start = boot_uart.packets.size();
    test_util.armed = true;
    tick(boot, 250);
    assert(boot._startup_heartbeat_count == 4);
    assert(boot_uart.packets[reboot_start].bytes[0] == 1);
    for (unsigned i=0; i<4; i++) {
        const auto &packet = boot_uart.packets[reboot_start+1+i];
        assert(packet.bytes[0] == 0x1E && packet.bytes.size() == (i<2 ? 13U : 11U));
    }
    puts("PASS: startup CRC CRC raw raw, disarm zero retry/silence/rearm, HBCRC selectable 11/13-byte heartbeat, motor CRC, independent 500ms cadence, exclusive heartbeat TX guard, no receive calls, TX/RTU gaps, rollover, backpressure, partial writes, arming/safety/enable gates");
}
