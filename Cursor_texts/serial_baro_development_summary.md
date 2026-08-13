# 串口 Baro 开发总结

> 基线：ArduPilot Sub-4.5 / Pixhawk1 (fmuv3)  
> 功能 diff：`serial_baro_vs_upstream_Sub-4.5.diff`（14 文件，+451 行）

---

## 1. 开发目的

### 1.1 核心目标

本次开发有两层目标：

1. **支持外接 Baro**  
   在飞控 spare serial 口（本项目中为 Serial4 / GPS2）接入独立于板载 I2C/SPI 的气压/水压传感器，经现有 **AP_Baro frontend** 注册为 baro 实例，供 EKF3 及 vehicle 层（如 ArduSub 定深）使用。

2. **为不同协议的 Baro 提供可扩展架构**  
   串口 baro 不应把解析逻辑写死在 backend 中，而应通过 **Backend + Protocol** 分层，使后续新增 Modbus、厂商私有帧等协议时，只需增加协议实现类，无需改动串口 I/O 与 AP_Baro 集成代码。

### 1.2 本次实现范围

| 范围 | 说明 |
|------|------|
| **已实现** | 串口 backend 框架 + **NMEA 协议**（PBRP 句子） |
| **未实现** | 其他协议（枚举预留，无对应解析类） |
| **验证平台** | ArduSub + Pixhawk1，外接传感器类型为水压计（`BARO_SER_TYPE=1`） |

本次开发**只针对 NMEA 协议**；架构上已为多协议扩展预留接口，但固件中仅注册并测试了 `AP_Baro_Serial_NMEA` 一种实现。

### 1.3 设计原则

- 复用 AP_Baro backend 模式，与 MS5611、MS5837 等驱动并列
- Backend 负责 UART、sensor 注册、数据融合；Protocol 负责帧解析
- 不修改 vehicle 定深/高度控制逻辑，外接 baro 通过 AP_Baro 标准接口接入
- Serial 口专用于传感器通信，不在该口回写 debug 文本

---

## 2. 方案设计

### 2.1 分层架构

```mermaid
flowchart TB
    subgraph extensibility [可扩展协议层]
        ProtocolBase["AP_Baro_Serial_Protocol 抽象接口"]
        NMEA["AP_Baro_Serial_NMEA 已实现"]
        Future["未来: Modbus / 其他协议 未实现"]
    end

    subgraph backend [串口 Backend 层]
        SerialBackend["AP_Baro_Serial"]
        Frontend["AP_Baro Frontend"]
    end

    subgraph io [硬件层]
        UART["SERIALx_PROTOCOL=49 Baro"]
        ExtBaro["外接 Baro 设备"]
    end

    ExtBaro --> UART
    UART --> SerialBackend
    SerialBackend -->|"create_protocol(BARO_SER_PROT)"| ProtocolBase
    ProtocolBase --> NMEA
    ProtocolBase -.-> Future
    NMEA -->|"parse_char → P,T"| SerialBackend
    SerialBackend -->|"_copy_to_frontend"| Frontend
```

**扩展新协议的路径**（本次未做，架构已支持）：

1. 在 `AP_Baro::SerialProtocol` 枚举中增加新值
2. 新增 `AP_Baro_Serial_XXX` 类，继承 `AP_Baro_Serial_Protocol`
3. 在 `AP_Baro_Serial::create_protocol()` 的 `switch` 中注册
4. 在 `BARO_SER_PROT` 参数 `@Values` 中补充说明

Backend 的 `update()`、healthy 判定、UART 绑定等代码**无需修改**。

### 2.2 Backend 与 Protocol 职责划分

| 组件 | 类 | 职责 |
|------|-----|------|
| Backend | `AP_Baro_Serial` | 绑定 `SerialProtocol_Baro` 串口；`probe()` / 构造 / `update()`；注册 sensor、设置 `bus_id` 与 sensor type；覆盖 `update_healthy_flag()` |
| 协议接口 | `AP_Baro_Serial_Protocol` | 定义 `parse_char()` 逐字节解析；可选 `ParseError` / `get_and_clear_error()` |
| NMEA 实现 | `AP_Baro_Serial_NMEA` | 解析 PBRP NMEA 句子，输出压力（Pa）与温度（°C） |

协议选择由参数 `BARO_SER_PROT` 驱动，`create_protocol()` 按枚举实例化：

```cpp
switch (protocol) {
case AP_Baro::SerialProtocol::NMEA:
    return new AP_Baro_Serial_NMEA();
case AP_Baro::SerialProtocol::None:
default:
    return nullptr;
}
```

当前枚举定义（`AP_Baro.h`）：

```cpp
enum class SerialProtocol : uint8_t {
    None = 0,
    NMEA = 1,   // 本次唯一实现的协议
};
```

### 2.3 外接 Baro 接入 AP_Baro 的流程

```mermaid
sequenceDiagram
    participant Param as 参数 BARO_SER_PROT/TYPE
    participant Probe as AP_Baro_Serial::probe
    participant UART as Serial Baro 口
    participant Proto as AP_Baro_Serial_NMEA
    participant FE as AP_Baro Frontend

    Param->>Probe: SER_PROT=1, SERIALx=49
    Probe->>Probe: have_serial(Baro)?
    Probe->>FE: register_sensor()
    Probe->>UART: begin(baud)
    Probe->>Proto: create_protocol(NMEA)
    Probe->>FE: set_type(Air/Water)

    loop 每周期 update()
        UART->>Proto: 逐字节 parse_char
        Proto-->>Probe: 完整帧 P,T
        Probe->>FE: _copy_to_frontend()
    end
```

外接 baro 与板载 baro 一样成为 frontend 中的一个 **instance**；vehicle 层通过 `barometer.get_type()` / `barometer.healthy()` 等既有 API 使用，无需感知数据来自 serial 还是 I2C。

### 2.4 本次 NMEA 协议：PBRP 句子

NMEA 是本次实现的唯一协议；其中 sentence type 为 **PBRP**（Pressure Baro Report）。

格式（标准 NMEA XOR 校验）：

```text
$<TalkerID>PBRP,<pressure_pa>,<temperature_c>*<checksum>\r\n
```

示例：

```text
$PBPBRP,101325.0,25.0*XX\r\n
```

`AP_Baro_Serial_NMEA` 解析规则：

| Term | 内容 | 说明 |
|------|------|------|
| 0 | `<TalkerID>PBRP` | 从第 3 字符起须为 `PBRP` |
| 1 | 压力 | 单位 Pa，须为正值 |
| 2 | 温度 | 单位 °C，可选，缺省 25.0 |
| checksum | 2 位十六进制 | XOR，与 NMEA 规范一致 |

### 2.5 Healthy 判定

外接 baro 可能长时间输出恒定压力（稳定深度或台架），默认 backend 要求 2 s 内压力**变化**会导致 `healthy=0`。

`AP_Baro_Serial` 覆盖 `update_healthy_flag()`：只要求 500 ms 内有更新且压力非零，不要求数值变化。外接设备须以 ≥ 2 Hz 持续发送，否则仍会超时。

### 2.6 参数配置

| 参数 | 典型值 | 说明 |
|------|--------|------|
| `SERIALx_PROTOCOL` | 49 | `SerialProtocol_Baro`，分配 serial 口给外接 baro |
| `SERIALx_BAUD` | 9600 | 与外接设备一致 |
| `BARO_SER_PROT` | 1 | NMEA（本次唯一可用协议）；0=禁用 serial baro |
| `BARO_SER_TYPE` | 0/1 | 0=Air，1=Water（Sub 帧）；决定 `BARO_TYPE_*` |

本项目验证使用 Serial4 + Water 型，供 ArduSub 将实例识别为深度传感器；Air 型同样经 AP_Baro 接入，供 Copter/Plane 等使用。

---

## 3. 功能代码修改说明

以下不含编译工具链（`Tools/imp_compat/`、`build_options.py` 等）。

### 3.1 新增：协议抽象层

**`libraries/AP_Baro/AP_Baro_Serial_Protocol.h`**

- 抽象基类，定义统一解析入口 `parse_char(c, pressure_pa, temperature_c)`
- `ParseError` 与 `get_and_clear_error()` 供各协议实现记录错误（预留，backend 当前不消费）

### 3.2 新增：NMEA 协议实现（本次唯一协议）

**`libraries/AP_Baro/AP_Baro_Serial_NMEA.h` / `.cpp`**

- 继承 `AP_Baro_Serial_Protocol`
- NMEA 状态机：`decode()` / `decode_latest_term()`
- 仅识别 PBRP 句子，输出 Pa / °C

### 3.3 新增：串口 Backend

**`libraries/AP_Baro/AP_Baro_Serial.h` / `.cpp`**

| 接口 | 作用 |
|------|------|
| `probe()` | `BARO_SER_PROT≠None` 且存在 Baro serial 口时创建 backend |
| 构造函数 | `register_sensor()` → UART → `bus_id`（`DEVTYPE_BARO_SERIAL`）→ `create_protocol()` → `set_type()` |
| `create_protocol()` | **协议扩展点**：按 `BARO_SER_PROT` 实例化具体 Protocol 类 |
| `update()` | 读 UART → 委托 Protocol 解析 → 周期平均 → `_copy_to_frontend()` |
| `update_healthy_flag()` | 外接 baro 专用 healthy 逻辑 |

`register_sensor()` 为 AP_Baro frontend 方法，backend 通过 `_frontend` 调用。

### 3.4 修改：AP_Baro 集成

**`libraries/AP_Baro/AP_Baro.h`**

- `SerialProtocol` 枚举（None / NMEA）
- 参数 `_serial_protocol`、`_serial_baro_type`
- `friend class AP_Baro_Serial`

**`libraries/AP_Baro/AP_Baro.cpp`**

- 参数 `BARO_SER_PROT`、`BARO_SER_TYPE`
- `init()` 中 `ADD_BACKEND(AP_Baro_Serial::probe(*this))`

**`libraries/AP_Baro/AP_Baro_Backend.h`**

- `DEVTYPE_BARO_SERIAL = 0x15`
- `virtual update_healthy_flag()` 供 serial backend 覆盖

**`libraries/AP_Baro/AP_Baro_config.h`**

- `AP_BARO_SERIAL_ENABLED` 编译开关

### 3.5 修改：串口管理

**`libraries/AP_SerialManager/AP_SerialManager.h`**

- `SerialProtocol_Baro = 49`

**`libraries/AP_SerialManager/AP_SerialManager.cpp`**

- `SERIALx_PROTOCOL` 文档 Values 增加 `49:Baro`

### 3.6 Vehicle 层

**无功能改动。** 外接 baro 经 AP_Baro 注册后，ArduSub 等 vehicle 通过现有 `get_type()` / `healthy()` / `_copy_to_frontend()` 路径自动使用。

---

## 4. 文件变更清单

| 文件 | 类型 | 说明 |
|------|------|------|
| `AP_Baro_Serial_Protocol.h` | 新增 | 协议抽象接口（扩展基础） |
| `AP_Baro_Serial_NMEA.h/.cpp` | 新增 | NMEA/PBRP 实现（本次唯一协议） |
| `AP_Baro_Serial.h/.cpp` | 新增 | 串口 backend + `create_protocol()` 扩展点 |
| `AP_Baro_config.h` | 修改 | 功能编译开关 |
| `AP_Baro_Backend.h` | 修改 | 设备 ID、virtual healthy |
| `AP_Baro.h` / `AP_Baro.cpp` | 修改 | 枚举、参数、backend 注册 |
| `AP_SerialManager.h/.cpp` | 修改 | `SerialProtocol_Baro = 49` |

---

## 5. 协议扩展示例（未实现，供参考）

新增例如 Modbus 协议时，典型步骤：

```cpp
// AP_Baro.h
enum class SerialProtocol : uint8_t {
    None = 0,
    NMEA = 1,
    Modbus = 2,  // 新增
};

// AP_Baro_Serial.cpp — create_protocol()
case AP_Baro::SerialProtocol::Modbus:
    return new AP_Baro_Serial_Modbus();

// 新建 AP_Baro_Serial_Modbus.h/.cpp
class AP_Baro_Serial_Modbus : public AP_Baro_Serial_Protocol {
    bool parse_char(char c, float &pressure_pa, float &temperature_c) override;
    // ...
};
```

Backend、UART 绑定、frontend 融合逻辑均保持不变。

---

## 6. 已回退的非功能代码

| 内容 | 说明 |
|------|------|
| `BARO_SER_DEBUG` / Serial 口 debug 打印 | 避免占用外接 baro 通信口 |
| `SUB_DEPTH_DEBUG` | 同上 |
| `test_serial_baro.py` / `test_depth_hold.py` | 台架脚本，非固件功能 |

---

## 7. 验证要点（Sub + NMEA 部署）

```text
SERIAL4_PROTOCOL = 49
SERIAL4_BAUD     = 9600
BARO_SER_PROT    = 1    # NMEA
BARO_SER_TYPE    = 1    # Water（Sub 深度应用）
```

1. 外接设备持续发送 PBRP（≥ 2 Hz），baro 实例 `healthy=1`
2. `BARO_DEVID` 为 serial 类型（0x15）
3. 压力数据进入 EKF3；Sub 下可进入 ALT_HOLD 且深度控制响应压力变化

---

## 8. 小结

| 维度 | 结论 |
|------|------|
| 开发目的 | 外接 Baro + 多协议可扩展架构 |
| 本次协议 | 仅 NMEA（PBRP） |
| 扩展方式 | 新增 `AP_Baro_Serial_Protocol` 子类 + `create_protocol()` 分支 |
| 集成方式 | AP_Baro backend，vehicle 层零改动 |
