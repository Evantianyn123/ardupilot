# RS485 推进器：相对原版 ArduPilot 的改动

当前行为以本文件为准。设计过程见 [RS485_Thruster_Firmware_Plan.md](RS485_Thruster_Firmware_Plan.md)，踩坑见 [Development_Lessons_Learned.md](Development_Lessons_Learned.md)。

## 相对原版新增

原版 ArduPilot 没有 RS485 推进器输出。本分支新增库 `libraries/AP_ThrusterRS485/`，并在以下位置挂接：

| 位置 | 作用 |
|---|---|
| `SRV_Channels` | 参数组 `SERVO_THR_*`，在 `push()` 末尾调用 `update()` |
| `AP_SerialManager` | `SERIALn_PROTOCOL = 51`（ThrusterRS485） |
| `AP_Arming` | 预解锁检查：无串口或无 Motor 通道则拒绝解锁 |

不改 `ArduSub` 模式、不改 `AP_Motors6DOF` 混控。手动 / 姿态保持 / 深度保持的差别仍由上游 PWM 大小决定，RS485 只读 `get_output_pwm()`。

## 发送规则（相对最初实现的行为变化）

| 状态 | 当前固件 | 最初实现 |
|---|---|---|
| 未解锁或安全开关锁定 | **不发帧** | 发停止值 |
| PWM 在 1500（死区约 ±2） | `00 00`（0V） | `13 88`（5.0V） |
| 已解锁且有推力 | 协议值 = 电压 × **1000** | 同为 ×1000 |
| 最小正转起点 | **≤ 4.0V**（离开 4.5–5.5V 停止区） | 4.5V，落在停止区边缘 |
| 最小反转起点 | **≥ 6.0V** | 5.5V，落在停止区边缘 |
| 推力死区 | `|PWM-1500|/500 < 0.005` | `0.02`（小偏航被收成 0） |

死区缩小、起点内收，是为了让姿态/深度保持的小偏航差速（PWM 约 1510–1600）进入驱动器旋转区，而不是停在 `00 00` 或 4.5–5.5V。

## 帧格式

8 路，25 字节，无 `\r`/`\n`。帧间隔靠发送周期（20Hz 时约 50ms），不另插静默字节。

```
01 10 00 00 00 08 10  [M1..M8 各 uint16 大端]  [CRC 低字节在前]
```

| PWM | 电压 | 协议值 | 字节 |
|---|---|---|---|
| 1500 | 0 | 0 | `00 00` |
| 1505 | 约 4.0V | 约 3987 | `0F 93` |
| 2000 | 1.5V | 1500 | `05 DC` |
| 1495 | 约 6.0V | 约 6015 | `17 7F` |
| 1000 | 9.0V | 9000 | `23 28` |
| 未配置 Motor | — | 0 | `00 00` |

驱动器文档波特率是 **9600**。固件不写死波特率，必须把 `SERIALn_BAUD` 设成与驱动器一致。

## 参数

改完 `ENABLE` 和 `SERIALn_PROTOCOL` 后断电重启。已烧录过的板子若仍是旧默认值，把 `FWDMIN` / `REVMIN` 改成下表，或刷机时重置参数。代码还会把正转起点钳到 ≤4.0V、反转起点钳到 ≥6.0V。

| 参数 | 默认 | 说明 |
|---|---|---|
| `SERVO_THR_ENABLE` | 0 | 1 = 接管已分配的 Motor1–8，改后需重启 |
| `SERVO_THR_RATE` | 50 | 发送频率 Hz，范围 1–400。实机常用 20 |
| `SERVO_THR_FWDMIN` | **4.0** | 最小正转电压 V，范围 1.5–4.0。大于 4.0 会被钳到 4.0 |
| `SERVO_THR_REVMIN` | **6.0** | 最小反转电压 V，范围 6.0–9.0。小于 6.0 会被钳到 6.0 |
| `SERVO_THR_RVMASK` | 0 | bit0–7 对应 Motor1–8，置位则该路 `2000-pwm`。方向优先用 `MOT_n_DIRECTION` |
| `SERIALn_PROTOCOL` | — | **51**。QGC 显示「未知: 51」正常。Pixhawk6C 的 Telem1 是 `SERIAL1` |
| `SERIALn_BAUD` | — | 与驱动器一致，文档为 9600 |
| `SERIALn_OPTIONS` | 0 | 保持 0。不要把 RTS 接到手动 DE/RE |

`SERIAL0`（USB）保持 MAVLink，不要改成 51。

仍有效、不必为 RS485 改掉的参数：`FRAME_CONFIG`、`SERVOn_FUNCTION`（Motor1–N）、`MOT_n_DIRECTION`、`MOT_PWM_MIN/MAX`。

## 读取 THRS 日志

解锁并真正发出一帧后，DataFlash 里多一条 `THRS`，频率等于 `SERVO_THR_RATE`。未解锁不发帧，也就没有这条。

| 字段 | 含义 |
|---|---|
| `TimeUS` | 开机后的微秒 |
| `Yaw` `Fwd` `Lat` `Thr` | 手柄对应通道的 PWM（`radio_in`） |
| `M1`–`M8` | 该帧写入总线的协议值。0 = `00 00` |

取出：QGC → Analyze View → Log Download，下载最新 `.BIN`。

查看：

- Mission Planner：Flight Data → DataFlash Logs → Review a Log。勾选 `THRS.Yaw` 与 `THRS.M1`–`M4`，横轴为 `TimeUS`。
- 命令行：`mavlogdump.py --types THRS 000000xx.BIN`

摇杆 `Yaw` 离开 1500 而 `M1`–`M4` 仍为 0，说明上游 PWM 仍在死区内，发送映射没有把偏航收成停止电压。`M1`–`M4` 已到约 4000 或 6000 以上而船体不转，再查接线和驱动器波特率。
