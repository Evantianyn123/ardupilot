# RS485 推进器 Modbus 协议实施计划

> 当前实现（参数、发送规则、THRS 日志）以 [RS485_Firmware_Changes.md](RS485_Firmware_Changes.md) 为准。本文是设计过程，其中电压缩放和停止值若与该文件冲突，以该文件为准。
> 踩坑记录见 [Development_Lessons_Learned.md](Development_Lessons_Learned.md)。

## 协议规格（已确认）


| 字段          | 内容                                           |
| ----------- | -------------------------------------------- |
| 帧头（固定 7 字节） | `01 10 00 00 00 08 10`                       |
| 数据（16 字节）   | 8 路推进器，大端 uint16，Motor1→Motor8 顺序            |
| CRC         | Modbus RTU CRC16，2 字节，低字节在前                  |
| 总长度         | 25 字节                                        |
| 物理层         | Pixhawk TTL UART → 外围 RS485 模块，**不用 RTS/DE** |
| 刷新率         | 50Hz（`THR_RATE` 可配）                          |


帧格式（Modbus 写多寄存器 FC=0x10）：

```
[01][10][00 00][00 08][10][M1_H M1_L]...[M8_H M8_L][CRC_L CRC_H]
```

示例（Motor1=0.4V 停止区，其余为 0）：

```
01 10 00 00 00 08 10  01 90  00 00 00 00 00 00 00 00 00 00 00 00 00 00  [CRC]
                      └─400=0.4V─┘
```

**数值含义**：`protocol_value / 1000.0 = 控制电压(V)`。中位与未配置路为 `00 00`，不是 5.0V。细节见 [RS485_Firmware_Changes.md](RS485_Firmware_Changes.md)。

## 电压分区与 PWM 映射

驱动器电压语义（用户确认）：

```mermaid
flowchart LR
    subgraph stopZones [停止区]
        Z1["0 ~ 1.5V"]
        Z2["4.5 ~ 5.5V"]
        Z3["9 ~ 10V"]
    end
    Fwd["正转区 1.5V~4.5V\n1.5V=最大正转"]
    Rev["反转区 5.5V~9.0V\n9.0V=最大反转"]
    Z1 --- Fwd
    Fwd --- Z2
    Z2 --- Rev
    Rev --- Z3
```

**禁止**：输出 > 10V（protocol_value > 1000）

### PWM → 电压转换（`AP_ThrusterRS485_Protocol.cpp`）

读取 `[AP_Motors6DOF::calc_thrust_to_pwm()](libraries/AP_Motors/AP_Motors6DOF.cpp)` 输出的 PWM（中性 1500，范围通常 1000–2000）。

**映射原则**：仅零推力落在停止区；任意非零推力必须映射到可旋转电压区间，避免小指令落在 4.5–5.5V 死区。

```mermaid
flowchart TD
    Pwm[PWM 1000-2000] --> Thrust["thrust = (pwm-1500)/500"]
    Thrust --> Deadband{"|thrust| < DB?"}
    Deadband -->|是| StopV["5.0V 停止区"]
    Deadband -->|thrust > 0| FwdZone["4.5V -> 1.5V 正转区"]
    Deadband -->|thrust < 0| RevZone["5.5V -> 9.0V 反转区"]
    FwdZone --> Proto["×100 → uint16 BE"]
    RevZone --> Proto
    StopV --> Proto
```

驱动器电压区间（用户确认，以此为准）：正转 **4.5V→1.5V**（1.5V 为正转最大），反转 **5.5V→9.0V**（9.0V 为反转最大），零推力停 **5.0V**。

```cpp
// 可旋转区间边界（用户确认的驱动器电压语义）
static constexpr float STOP_V         = 5.0f;  // 零推力停止
static constexpr float FWD_MIN_ACTIVE = 4.5f;  // 最小正转电压（正转区起点）
static constexpr float FWD_MAX_ACTIVE = 1.5f;  // 最大正转
static constexpr float REV_MIN_ACTIVE = 5.5f;  // 最小反转电压（反转区起点）
static constexpr float REV_MAX_ACTIVE = 9.0f;  // 最大反转
static constexpr float THRUST_DEADBAND = 0.02f; // |thrust|<2% 视为停止

// fwd_min / rev_min 由参数注入（默认 4.5 / 5.5），其余为常量
float pwm_to_voltage(uint16_t pwm, float fwd_min, float rev_min) {
    float thrust = (float((int)pwm) - 1500.0f) / 500.0f;
    thrust = constrain_float(thrust, -1.0f, 1.0f);

    if (fabsf(thrust) < THRUST_DEADBAND) {
        return STOP_V;
    }
    if (thrust > 0) {
        // 将 (DB, 1] 线性映射到 [fwd_min, FWD_MAX_ACTIVE]
        const float t = (thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
        return fwd_min - t * (fwd_min - FWD_MAX_ACTIVE);
    }
    // 将 [-1, -DB) 线性映射到 [rev_min, REV_MAX_ACTIVE]
    const float t = (-thrust - THRUST_DEADBAND) / (1.0f - THRUST_DEADBAND);
    return rev_min + t * (REV_MAX_ACTIVE - rev_min);
}

uint16_t voltage_to_protocol(float v) {
    v = constrain_float(v, 0.0f, REV_MAX_ACTIVE);  // 硬限 <=9.0V，绝不发 >10V
    return uint16_t(lroundf(v * 100.0f));
}
```

| PWM | thrust | 电压 | 协议值 | 帧字节 | 含义 |
|-----|--------|------|--------|--------|------|
| 2000 | +1.0 | 1.5V | 150 | 00 96 | 最大正转 |
| 1510 | +0.02 | 4.5V | 450 | 01 C2 | 最小正转（正转区起点） |
| 1500 | 0 | 5.0V | 500 | 01 F4 | 停止 |
| 1490 | -0.02 | 5.5V | 550 | 02 26 | 最小反转（反转区起点） |
| 1000 | -1.0 | 9.0V | 900 | 03 84 | 最大反转 |
| 未配置/多余路 | — | — | 0000 | 00 00 | 0V 停止区 |

边界电压可通过参数 `SERVO_THR_FWDMIN` / `SERVO_THR_REVMIN`（单位 V，默认 4.5 / 5.5）实船微调；若最小指令仍不起转，可略低于 4.5（正转）/ 略高于 5.5（反转）少量进入旋转区。

**安全态**（未解锁/安全开关）：已配置路发 `500`（5.0V 停止），未配置路发 `0`，绝不发 >9V。

**电机顺序**：按推力矩阵 Motor1–Motor8，通过 `SRV_Channels::find_channel(k_motor1 + i, chan)` 定位物理通道后取 `get_output_pwm()`，**不是** SERVO 通道号顺序。

## 架构（不变）

```mermaid
flowchart LR
    Motors6DOF[AP_Motors6DOF] --> rc_write[rc_write PWM]
    rc_write --> SRV[SRV_Channels]
    SRV --> push[SRV_Channels::push]
    push --> ThrRS485[AP_ThrusterRS485::update]
    ThrRS485 --> pack[pack_modbus_frame]
    pack --> UART[TTL UART]
    SRV --> RCOut[hal.rcout 禁用MASK通道]
```

挂接点：`[SRV_Channels::push()](libraries/SRV_Channel/SRV_Channels.cpp)` 末尾（与 FETtec/Volz 同级）。

参考实现：`[AP_FETtecOneWire](libraries/AP_FETtecOneWire/AP_FETtecOneWire.cpp)`（MASK、`set_digital_outputs`、`update()` 限速）。

## 新建文件

```
libraries/AP_ThrusterRS485/
  AP_ThrusterRS485_config.h       # AP_THRUSTER_RS485_ENABLED
  AP_ThrusterRS485.h / .cpp       # 主类(含 get_singleton/pre_arm_check)、参数、init()/update()
  AP_ThrusterRS485_Protocol.cpp   # pwm_to_voltage()、pack_frame()、calc_crc_modbus()
  wscript
```

成员：`_uart`（缓存）、`_servo_ch_mask`、`_motor_chan[8]`、`_last_send_ms`、`_initialised`、`_singleton`（供 AP_Arming 钩子）。

### `pack_frame()` 核心逻辑

```cpp
// 复用已有 Modbus CRC: calc_crc_modbus() in libraries/AP_Math/crc.h
uint8_t frame[25];
frame[0..6] = {0x01,0x10,0x00,0x00,0x00,0x08,0x10};
for (i=0; i<8; i++) {
    uint16_t val = get_motor_protocol_value(i);  // Motor1+i
    frame[7+i*2]   = val >> 8;
    frame[7+i*2+1] = val & 0xFF;
}
uint16_t crc = calc_crc_modbus(frame, 23);
frame[23] = crc & 0xFF;
frame[24] = crc >> 8;
uart->write(frame, 25);
```

### `init()` 流程（只执行一次，优化点 #6）

1. `find_serial(SerialProtocol_ThrusterRS485, 0)` 获取并**缓存** `_uart` 指针
2. `_uart->set_flow_control(FLOW_CONTROL_DISABLE)`（TTL 普通串口，只设一次）
3. 自动检测：遍历 Motor1–8，`find_channel(k_motor1+i, chan)` 成功者即推进器通道，记入 `_servo_ch_mask` 并缓存 `_motor_chan[i]`（见下「通道自动检测」）
4. `SRV_Channels::set_digital_outputs(_servo_ch_mask, _servo_ch_mask)` — **第二参数必须等于通道掩码**（修正 #1：推进器为双向，reversible=1 → `servo_trim` 保持 1500，`get_output_pwm()` 中位正确为 1500；若传 0，中位会退化成 1000 → 零推力被误判为满反转 9V，严重危险）
5. `_initialised = true`

### `update()` 流程（在 `SRV_Channels::push()` 中调用）

1. `!_initialised` 或 `!SERVO_THR_ENABLE` 或 `_servo_ch_mask==0` → 直接返回
2. 50Hz 限速（修正 #2，防除零）：`const uint16_t rate = constrain_int16(THR_RATE, 1, 400); if (millis() - _last_send_ms < 1000U/rate) return;`
3. 若 `_uart == nullptr` → 返回（串口未分配）
4. 排空 RX（记录 #3）：`while (_uart->available() > 0) { _uart->read(); }` — 丢弃从站对上一帧的 Modbus 应答，防缓冲区溢出
5. 遍历 Motor1–8：用 init 缓存的 `_motor_chan[i]`（有效时）取 `srv_channel(_motor_chan[i])->get_output_pwm()` → `pwm_to_voltage(pwm, FWD_MIN, REV_MIN)`；无效则协议值 `0`
6. 未解锁 (`!hal.util->get_soft_armed()`) 或安全开关 `SAFETY_DISARMED` → 已配置路全部 `500`(5.0V 停止)，未配置路 `0`
7. `pack_frame()` + `_uart->write(frame, 25)`；`_last_send_ms = millis()`

### 通道自动检测（修正 #5，去掉 THR_MASK）

不设 `THR_MASK`。`SERVO_THR_ENABLE=1` 时自动接管**所有已分配 `Motor1–8` 功能的通道**，通道来源即 `SERVOn_FUNCTION`，读值与禁 PWM 同源，无错位风险：

```cpp
_servo_ch_mask = 0;
for (uint8_t i = 0; i < 8; i++) {
    _motor_chan[i] = 0xFF;  // 无效标记
    uint8_t chan;
    if (SRV_Channels::find_channel(SRV_Channel::Function(SRV_Channel::k_motor1 + i), chan)) {
        _servo_ch_mask |= (1U << chan);  // 该 Motor 已分配 → 禁 PWM 并走 RS485
        _motor_chan[i] = chan;           // 缓存供 update() 读 PWM
    }
}
```

读 PWM：`SRV_Channels::srv_channel(_motor_chan[i])->get_output_pwm()`（1000–2000，与 FETtec 相同）；`_motor_chan[i]==0xFF` 的路帧值填 `0`。

用户只需配好 `SERVOn_FUNCTION` 为 `Motor1–N`（本就是 ArduSub 标准配置），无需额外掩码。

## 需修改的现有文件


| 文件                                                                                                   | 修改                                                           |
| ---------------------------------------------------------------------------------------------------- | ------------------------------------------------------------ |
| `[libraries/SRV_Channel/SRV_Channel.h](libraries/SRV_Channel/SRV_Channel.h)`                         | 增加 `AP_ThrusterRS485 thruster_rs485` 成员                      |
| `[libraries/SRV_Channel/SRV_Channels.cpp](libraries/SRV_Channel/SRV_Channels.cpp)`                   | `AP_SUBGROUPINFO(thruster_rs485, "_THR_", 45, ...)` 注册参数（index **45**；43 已被 `_32_ENABLE` 占用）；`push()` 内 `#if AP_THRUSTER_RS485_ENABLED thruster_rs485.update(); #endif` |
| `[libraries/AP_SerialManager/AP_SerialManager.h](libraries/AP_SerialManager/AP_SerialManager.h)`     | 新增 `SerialProtocol_ThrusterRS485 = 51`（`IOMCU=50` 之后、`NumProtocols` 之前）  |
| `[libraries/AP_SerialManager/AP_SerialManager.cpp](libraries/AP_SerialManager/AP_SerialManager.cpp)` | `SERIALn_PROTOCOL` `@Values` 追加 `51:ThrusterRS485`（供 `param_parse.py` 生成元数据；**QGC 下拉需单独更新元数据**，见下「QGC 显示 ThrusterRS485」） |
| `[libraries/AP_Arming/AP_Arming.cpp](libraries/AP_Arming/AP_Arming.cpp)` / `.h`                       | 修正 #4：仿 FETtec，加 `thruster_rs485_checks()`，在 `pre_arm_checks()` 内 `#if AP_THRUSTER_RS485_ENABLED &thruster_rs485_checks(report) #endif` 调 `AP_ThrusterRS485::get_singleton()->pre_arm_check(msg,len)`（改共享库、**非 ArduSub**，各载具通用） |
| `[Tools/ardupilotwaf/ardupilotwaf.py](Tools/ardupilotwaf/ardupilotwaf.py)`                           | 加入 `AP_ThrusterRS485`                                        |
| `[Tools/scripts/build_options.py](Tools/scripts/build_options.py)`                                   | `AP_THRUSTER_RS485_ENABLED` 编译开关                             |


**不修改**：`ArduSub/`、`AP_Motors6DOF`、模式/控制器逻辑（pre-arm 钩子加在共享库 `AP_Arming`，非 ArduSub）。

## 参数设计（简化，去掉 THR_ADDR）

协议为固定地址 `0x01` 单帧广播，**无需** `THR_ADDR`*：


| 参数                  | 默认  | 说明                                   |
| ------------------- | --- | ------------------------------------ |
| `SERVO_THR_ENABLE`  | 0   | 总开关；=1 自动接管所有已分配 `Motor1–8` 通道。未解锁不发帧 |
| `SERVO_THR_RVMASK`  | 0   | 驱动层方向翻转（`2000-pwm` 镜像），bit0–7=Motor1–8，优先用 `MOT_n_DIRECTION` |
| `SERVO_THR_RATE`    | 50  | 发送频率 Hz（`@Range: 1 400`）。实机常用 20，同时是 `THRS` 日志频率 |
| `SERVO_THR_FWDMIN` | 4.0 | 最小正转电压 V。范围 1.5–4.0，大于 4.0 钳到 4.0，避开 4.5–5.5V 停止区 |
| `SERVO_THR_REVMIN` | 6.0 | 最小反转电压 V。范围 6.0–9.0，小于 6.0 钳到 6.0 |


串口（QGC 标准路径，非硬编码）：

- `SERIALn_PROTOCOL = 51`（ThrusterRS485）
- `SERIALn_BAUD` = 实机波特率（如 115200）
- `SERIALn_OPTIONS = 0`

## 烧录后 QGC 配置清单

**必改**：

1. `SERIALn_PROTOCOL` → `ThrusterRS485`
2. `SERIALn_BAUD` → 与驱动器一致
3. `SERVO_THR_ENABLE` → `1`（自动接管所有 Motor 通道）
4. `SERVO_THR_RATE` → `50`
5. 确认 `SERVOn_FUNCTION` 已设为 `Motor1–N`（标准 ROV 配置）

**检查（原有参数，仍全部有效）**：

- `FRAME_CONFIG` → 匹配 ROV 构型
- `SERVOn_FUNCTION` → `Motor1`–`Motor6`（或实际路数）
- `MOT_n_DIRECTION` → 正反转方向（**推荐用这个调方向**）
- `MOT_PWM_MIN/MAX` → 推力满量程端点（默认 1000/2000）
- `SERVOn_MIN/MAX` → 通常保持 1000/2000

**通常不改**：`ATC_`*、`PSC_`*、`RC_SPEED`、传感器参数

## QGC 显示 ThrusterRS485（自定义固件）

QGC 的 `SERIALn_PROTOCOL` 下拉来自**内置 Parameter Repository**，不读固件 `@Values`。自定义协议 51 会显示「未知: 51」，**功能正常**。

要在 QGC 下拉显示 `ThrusterRS485`：

```bash
cd ~/ardupilot
python3 Tools/autotest/param_metadata/param_parse.py --vehicle Sub --format json
# 生成 apm.pdef.json，其中 SERIAL1_PROTOCOL 等已含 51:ThrusterRS485
```

然后任选其一：

1. **Mission Planner（推荐）**：用生成的元数据替换 `%UserProfile%/Documents/Mission Planner/ParameterMetaData.xml`（或编辑该 XML 在 SERIALx_PROTOCOL 的 Values 中追加 `51:ThrusterRS485`），重启 MP。
2. **QGC**：关闭 QGC → 在 `%APPDATA%/QGroundControl.org/` 搜索含 `SERIAL1_PROTOCOL` 的 json/xml → 备份后，将其中 Values 追加 `51:ThrusterRS485`（或替换为 `apm.pdef.json` 中对应段）→ 重启 QGC。
3. **不折腾**：手动输入 `51` 保存即可，固件已识别。

## 原有参数兼容性（正反转等是否仍可用）

**结论：可以。** RS485 驱动只替换"最后一公里的输出方式"，读取的是混控完成后的 PWM，上游参数逻辑不变。

```mermaid
flowchart LR
    Frame[FRAME_CONFIG 混控矩阵] --> Mix[AP_Motors6DOF 混控]
    Dir[MOT_n_DIRECTION 推力反向] --> Mix
    PwmRange[MOT_PWM_MIN/MAX] --> Pwm[calc_thrust_to_pwm]
    Mix --> Pwm
    ServoFn[SERVOn_FUNCTION] --> SRV[SRV_Channels]
    Pwm --> rc_write --> SRV
    ServoRev[SERVOn_REVERSED] --> SRV
    SRV --> RS485[AP_ThrusterRS485 读 get_output_pwm]
    RS485 --> Voltage[PWM 转 0-10V 协议值]
```


| 参数                 | 是否仍有效 | 作用阶段      | 说明                                                      |
| ------------------ | ----- | --------- | ------------------------------------------------------- |
| `FRAME_CONFIG`     | 是     | 混控矩阵      | 决定各 Motor 对 roll/pitch/yaw/forward/lateral 的贡献，RS485 不改 |
| `MOT_n_DIRECTION`  | 是     | 混控        | 在 `_thrust_rpyt_out` 上乘 ±1 翻转推力符号，**调正反转首选**            |
| `MOT_PWM_MIN/MAX`  | 是     | PWM 生成    | 定义推力 -1~+1 映射到 PWM 的端点，影响 RS485 电压满量程                   |
| `SERVOn_FUNCTION`  | 是     | 通道分配      | 必须正确设为 Motor1–Motor8，驱动按 Motor 编号取 PWM                  |
| `SERVOn_MIN/MAX`   | 是     | 通道缩放      | 经 `calc_pwm()` 影响最终 `get_output_pwm()`                  |
| `SERVOn_REVERSED`  | 是     | 通道输出      | 翻转该 SERVO 通道 PWM，效果等同硬件反向；**与 MOT_n_DIRECTION 二选一**     |
| `SERVO_THR_RVMASK` | 是（新增） | RS485 驱动层 | 类似 FETtec，在驱动内做 `2000-pwm` 镜像；**仅硬件接线无法通过上述参数纠正时使用**    |


**调正反转推荐顺序**：

1. 优先 `MOT_n_DIRECTION = -1`（与 PWM 时代相同，QGC Motor 页面可调）
2. 若仍不对，再试 `SERVOn_REVERSED = 1`
3. 最后才用 `SERVO_THR_RVMASK`（避免同一电机叠加重复反向）

**Motor Test / 模式控制**：地面站 Motor Test、MANUAL、ALT_HOLD 等仍走 `AP_Motors6DOF → rc_write`，RS485 自动跟随，调参流程与 PWM 时代一致。

## 安全与 pre_arm_check（修正 #4）

- 未解锁 (`get_soft_armed()==false`) / 安全开关 `SAFETY_DISARMED`：已配置路发 `500`（5.0V 停止），未配置路发 `0`
- **pre_arm_check 落点**：驱动提供单例 `get_singleton()` 与 `bool pre_arm_check(char *buf, size_t len)`；在 `libraries/AP_Arming/AP_Arming.cpp` 仿 FETtec 加 `thruster_rs485_checks()`（`#if AP_THRUSTER_RS485_ENABLED` 包裹），检查项：串口已分配、至少检测到一个已分配 `Motor` 通道（`_servo_ch_mask != 0`）。**改共享 AP_Arming 库，不改 ArduSub**，与 upstream `fettec_checks()` 同范式
- 硬限：`voltage_to_protocol` 内 `constrain` 至 0–9000，**绝不发 >10V**

## 实施阶段

### 阶段 1：框架 + 协议

- 新建 `AP_ThrusterRS485` 库，挂接 `SRV_Channels::push()`
- 实现 `pwm_to_voltage()` + `pack_frame()` + `calc_crc_modbus()`
- SITL 编译 `./waf sub`，串口日志验证 25 字节帧内容与 50Hz 间隔

### 阶段 2：联调

- TTL 侧接串口助手/逻辑分析仪，验证：
  - 中性：8 路 `01 F4`（500）
  - Motor Test 单电机：对应路电压变化，其余路 0 或 500
  - 正转/反转边界：不超过 1500/9000
- 外围 RS485 模块 + 实船 MANUAL → ALT_HOLD

### 阶段 3：文档

- 更新 `[Cursor_texts/RS485_Thruster_Firmware_Plan.md](Cursor_texts/RS485_Thruster_Firmware_Plan.md)` 协议章节

## 验证用例


| 场景           | Motor1 预期      | 其余路             |
| ------------ | -------------- | --------------- |
| 上电未解锁        | `01 F4` (5.0V) | `01 F4`         |
| PWM=1500 中性  | `01 F4` (5.0V) | 按实际             |
| PWM=1510 小正转 | `11 94` (4.5V) | 按实际（正转区起点）    |
| PWM=2000 满正转 | `05 DC` (1.5V) | 按实际             |
| PWM=1490 小反转 | `15 7C` (5.5V) | 按实际（反转区起点）    |
| PWM=1000 满反转 | `03 84` (9.0V) | 按实际             |
| Frame 仅 6 路  | M1–M6 有值       | M7–M8 = `00 00` |
| 50Hz 发送      | 帧间隔 ≈20ms      | CRC 正确          |


## 待执行前确认项（记录 #3，编码到此步骤时再与用户确认）

**Modbus 0x01 是单播地址（广播为 0x00），从站对 FC=0x10 会回一帧应答 `01 10 00 00 00 08 [CRC]`。** 需确认：

1. 从站是否真的回应答？若回：`update()` 已加 RX 排空丢弃（步骤 4），确认不需解析
2. 外围自动方向模块能否在 50Hz 背靠背帧下及时切回接收（廉价模块可能丢字节，需实测波形）
3. 若厂商实为「只收不回」的广播语义，地址应改 `0x00`
4. **健康/超时监测**：纯开环（不解析应答）下 `SERVO_THR_TIMEOUT` 无实际链路反馈，暂不加该参数；若需失效保护，须基于应答帧实现——待此步确认后决定是否加回

## 风险

- **起转电压标定**：`SERVO_THR_FWDMIN` / `SERVO_THR_REVMIN`（默认 4.5 / 5.5，区间起点）需实船验证；若最小指令不转，可少量越过边界进入旋转区
- **自动方向 RS485 模块**：50Hz 连续发送需选用支持背靠背帧的模块
- **Modbus 地址固定 0x01**：总线仅一组推进器，多从站需协议扩展

## 实现状态（已完成）

已新增库 `libraries/AP_ThrusterRS485/`：

- `AP_ThrusterRS485_config.h` — `AP_THRUSTER_RS485_ENABLED` 编译开关
- `AP_ThrusterRS485.h` / `AP_ThrusterRS485.cpp` — 主类、`init()`/`update()`、`pre_arm_check()`
- `AP_ThrusterRS485_Protocol.cpp` — `pwm_to_voltage()`、`voltage_to_protocol()`、`pack_modbus_frame()`

已修改：

- `libraries/SRV_Channel/SRV_Channel.h` / `SRV_Channels.cpp` — 成员与 `push()` 挂接
- `libraries/AP_SerialManager/` — `SerialProtocol_ThrusterRS485 = 51`
- `libraries/AP_Arming/` — `thruster_rs485_checks()`
- `Tools/ardupilotwaf/ardupilotwaf.py`、`Tools/scripts/build_options.py`

协议映射已用 Python 脚本验证（PWM 2000/1510/1500/1490/1000 → 150/450/500/550/900，25 字节帧 CRC 正确）。

本地 Windows 环境无 g++/clang，SITL 编译需在 Linux/WSL 或已装工具链的环境执行：`./waf configure --board sitl && ./waf sub`。
