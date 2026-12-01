# Native RS485 heartbeat tests

Run from the repository root on Linux/WSL (no vehicle connection):

```sh
g++ -std=c++11 -Wall -Wextra -Werror \
    -Ilibraries/AP_ThrusterRS485/tests/stubs -Ilibraries \
    libraries/AP_ThrusterRS485/tests/native/test_rs485.cpp \
    libraries/AP_ThrusterRS485/AP_ThrusterRS485.cpp \
    libraries/AP_ThrusterRS485/AP_ThrusterRS485_Protocol.cpp \
    libraries/AP_Math/crc.cpp -o /tmp/test_thruster_rs485
/tmp/test_thruster_rs485
```

The test compiles the actual output driver, frame packer and CRC implementation.
Only HAL I/O, parameter storage, servo channels and logger are replaced with
small test doubles. Parameter defaults/metadata and ChibiOS UART integration
still require the target-board build. These tests do not validate the external
controller's 1000ms watchdog or physical motor stopping. The driver transmits
only, with a 500ms heartbeat period and a heartbeat selected by SERVO_THR_HBCRC: 0 (default) sends 11 bytes without CRC, 1 sends 13 bytes with Modbus CRC16 (low byte first); no receive API or reply wait is used.

Heartbeat TX is exclusive within this driver: early motor-drain guard and TX-pending/post-wire gap block motor writes, including forced updates. This is not a receiver acknowledgement guarantee.

After an active session, disarm/hardware safety closure queues one zero-protocol motor frame before silence. Native tests cover both HBCRC settings, nonzero output, TX backpressure/partial writes, and re-arm/rapid re-arm ordering. Initial disarmed startup remains silent.

Each armed output session sends a fresh motor frame, then heartbeat lengths 13/13/11/11 (CRC/CRC/raw/raw), with exclusive TX gaps. Subsequent heartbeats follow HBCRC at 500ms. Tests cover repeat arming and startup write retries.
