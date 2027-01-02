# 纯测速 DVL 接入 ArduSub 实现 Position Hold 开发指南

> 记录日期：2027-01-01  
> 适用分支：`FST_JL`（目标飞控默认 2MB Flash 板卡，如 `Pixhawk6C`）  
> 文档定位：供后续开发人员接入第三方**纯测速（无 XYZ 位置输出）DVL** 并实现 ArduSub `POSHOLD` 定点模式时直接查阅与落地。

## 1. 文档目的与目标工况

### 1.1 背景与目标工况

- **当前生态现状**：ArduSub + BlueOS 体系目前通过官方 Docker Extension 集成 **Water Linked DVL（A50 / A125）**，以及社区的 Cerulean DVL 扩展。
- **目标工况**：计划引入其他品牌/型号的第三方 DVL，该设备**只能提供速度测量数据（如机体系三维速度 `vx, vy, vz`，或仅水平二维速度 `vx, vy`），无法输出局部或绝对 XYZ 位置数据**。
- **功能目标**：在此纯测速工况下，在 ArduSub 中稳定进入并运行 **`POSHOLD`（Position Hold）** 模式，支持推杆移动、松杆刹停及抗流悬停。
- **项目硬件上下文**：当前 `FST_JL` 分支的构建配置（参见 `.github/workflows/build_fst_sub.yml`）默认面向 `Pixhawk6C` 等 **2MB Flash** 主控板，默认编译开启 `EK3_FEATURE_BODY_ODOM` 与 `EK3_FEATURE_EXTERNAL_NAV`（参见 `libraries/AP_NavEKF3/AP_NavEKF3_feature.h`）。

### 1.2 核心结论速览（TL;DR）

1. **无需修改 ArduPilot 飞控固件**，纯测速 DVL 原生即可支撑 `POSHOLD` 模式。
2. **不要只发送 `VISION_SPEED_ESTIMATE`**：该消息在 ArduPilot EKF3 中无法单独启动相对定位模式，会导致飞控永久停留在 `AID_NONE`（`CONST_POS_MODE`），无法切入 `POSHOLD`。
3. **推荐做法**：编写 BlueOS Extension（独立 Docker 容器），将 DVL 输出的**机体系 FRD 速度**按采样周期折算为位移增量，发送 **`VISION_POSITION_DELTA`** 消息给飞控；EKF3 收到后会在内部立即除回时间还原为机体系速度，通过 `FuseBodyVel()` 融合并进入 `AID_RELATIVE` 相对定位模式，从而原生驱动 `POSHOLD`。
4. **特别注意 2D 纯水平 DVL 的 Z 轴耦合问题**：EKF3 的 `FuseBodyVel()` 默认同时融合 X/Y/Z 三轴速度且不受 `EK3_SRC1_VELZ = 0` 屏蔽；若新 DVL 无 `vz`，**严禁将 `dz` 填为 `0`**（详见第 6.1 节）。

---

## 2. 现状架构剖析：BlueOS（含 Extensions）与 Water Linked DVL

### 2.1 BlueOS Core 与 Extensions 的职责划分

- **BlueOS Core（`bluerobotics/BlueOS`）本身不包含 DVL 驱动**。它仅提供底层基础设施服务：
  - `ardupilot_manager`：管理飞控连接、固件与 MAVLink 路由。
  - `mavlink2rest`：以 HTTP/JSON 形式提供 MAVLink 收发代理（Extension 容器内默认访问地址为 `http://host.docker.internal/mavlink2rest`）。
  - `kraken`：BlueOS Docker Extension 的安装、启停与管理框架。
  - `cable_guy`：板载以太网与网络配置服务。
- **DVL 驱动均以独立 BlueOS Extension 容器方式部署**。官方扩展源（`bluerobotics/BlueOS-Extensions-Repository`）目前收录了：
  - `bluerobotics/BlueOS-Water-Linked-DVL`（Water Linked DVL A50 / A125）
  - `CeruleanSonar/BlueOS-Cerulean-DVL`（Cerulean DVL）

### 2.2 Water Linked DVL 扩展实际发送的数据

剖析 `BlueOS-Water-Linked-DVL` 仓库中的 `dvl-a50/dvl.py` 与 `dvl-a50/mavlink2resthelper.py` 可知，该扩展支持三种 MAVLink 发送模式，且**默认模式就是只依赖速度帧的 `POSITION_DELTA`**：

| 发送模式（`MessageType`） | 数据来源（DVL JSON） | 发送的 MAVLink 消息 | 是否依赖 DVL 内部 XYZ | 说明 |
| --- | --- | --- | --- | --- |
| `POSITION_DELTA`（**默认**） | TCP 16171 端口 `type == "velocity"` 帧（`vx, vy, vz, time, fom, velocity_valid`） | `VISION_POSITION_DELTA` | **否** | 计算 `dx = dt * vx, dy = dt * vy, dz = dt * vz` 并发送；`fom` 线性映射为 `confidence`（0–100）。 |
| `POSITION_ESTIMATE`（可选） | `type == "position_local"` 帧（`x, y, z, roll, pitch, yaw, ts`） | `GLOBAL_VISION_POSITION_ESTIMATE` | 是 | 使用 DVL 内部航位推算的 XYZ 位姿。 |
| `SPEED_ESTIMATE`（可选） | `type == "velocity"` 帧 | `VISION_SPEED_ESTIMATE` | 否 | 注意：该扩展实现中未将机体系速度旋转至 NED，且在无 XYZ 位置源时无法单独进入 `POSHOLD`。 |

其他关键细节：

- **关于 `angle_delta`**：Water Linked 扩展虽然从 `position_local` 读取欧拉角并计算帧间角增量 `dRoll, dPitch, dYaw` 填入 `VISION_POSITION_DELTA.angle_delta`，但 **EKF3 内部并未融合该字段**（只保存在 `bodyOdmDataNew.angRate` 中）。Cerulean DVL 扩展已直接将 `angle_delta` 固定填为 `[0, 0, 0]`。
- **测底高度转发**：若 `altitude > 0.05 m` 且开启高度计选项，扩展会额外发送 `DISTANCE_SENSOR`（配合飞控 `RNGFND1_TYPE = 10`）。
- **原点管理**：通过 `SET_GPS_GLOBAL_ORIGIN` 设置飞控 EKF Origin；若已有 Origin，则配合 `GLOBAL_VISION_POSITION_ESTIMATE` 或 `MAV_CMD_EXTERNAL_POSITION_ESTIMATE`（`COMMAND_INT`，`MAV_FRAME_GLOBAL`，`z = NaN`）重置位置。

> **关键启示**：BlueOS 官方推荐的 DVL-only 模式，本质上**就已经是纯测速驱动模式**，并未依赖 Water Linked DVL 提供的 XYZ 位置输出。

---

## 3. ArduPilot / ArduSub 底层源码链路与核心避坑

### 3.1 `POSHOLD` 模式准入与水平控制闭环

ArduSub 中 `POSHOLD` 的进入检查与控制闭环如下：

1. **模式切换准入检查**：
   - `ArduSub/mode.cpp` 中的 `Sub::set_mode()` 检查 `new_flightmode->requires_GPS() && !sub.position_ok()`。
   - `ArduSub/mode_poshold.cpp` 中的 `ModePoshold::init()` 同样仅检查 `sub.position_ok()`。
2. **相对定位有效性判定**：
   - `ArduSub/system.cpp` 中的 `Sub::position_ok()` 返回 `ekf_position_ok() || optflow_position_ok()`。
   - `Sub::optflow_position_ok()` 虽然函数名带有 `optflow`，但源码同时检查 **`visual_odom.enabled()`**（即 `VISO_TYPE != 0`）：
     - 未解锁时：只要 EKF3 标志 `PRED_HORIZ_POS_REL` 为真即返回 `true`。
     - 已解锁时：只要不在 `CONST_POS_MODE` 且 `HORIZ_POS_REL` 为真即返回 `true`。
3. **局部位置与速度闭环控制**：
   - `ArduSub/mode_poshold.cpp` 中的 `ModePoshold::control_horizontal()` 将操作杆目标速率从机体系转到地球系，送入 `AC_PosControl::input_vel_accel_NE_cm()` 并调用 `NE_update_controller()`。
   - `libraries/AC_AttitudeControl/AC_PosControl.cpp` 中的 `AC_PosControl::update_estimates()` 向 `AP_AHRS` 读取 `get_relative_position_NED_origin()` 与 `get_velocity_NED()`。
   - `libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp` 中的 `NavEKF3_core::getPosNE()` 只要满足 **`PV_AidingMode != AID_NONE`**（包括 **`AID_RELATIVE`**），就返回 EKF3 基于 IMU + DVL 速度航位推算得到的局部 NE 位置。
   - 位置控制器输出经 `ArduSub/motors.cpp` 中的 `Sub::translate_pos_control_rp()` 映射为 `forward_out` 与 `lateral_out` 推进器指令。

### 3.2 关键对比：`VISION_POSITION_DELTA` 与 `VISION_SPEED_ESTIMATE`

为什么纯测速 DVL **必须优先走 `VISION_POSITION_DELTA`**，而不能走看似更直观的 `VISION_SPEED_ESTIMATE`？直接对比两条 EKF3 源码链路：

| 对比维度 | `VISION_POSITION_DELTA`（Body Odometry 链路） | `VISION_SPEED_ESTIMATE`（ExtNav Vel 链路） |
| --- | --- | --- |
| **MAVLink 入口** | `GCS_MAVLINK::handle_vision_position_delta()` (`libraries/GCS_MAVLink/GCS_Common.cpp`) | `GCS_MAVLINK::handle_vision_speed_estimate()` (`libraries/GCS_MAVLink/GCS_Common.cpp`) |
| **VisualOdom 转发** | `AP_VisualOdom_Backend::handle_vision_position_delta_msg()` (`libraries/AP_VisualOdom/AP_VisualOdom_Backend.cpp`) | `AP_VisualOdom_MAV::handle_vision_speed_estimate()` (`libraries/AP_VisualOdom/AP_VisualOdom_MAV.cpp`) |
| **EKF3 写入函数** | `NavEKF3_core::writeBodyFrameOdom()` (`libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp`) | `NavEKF3_core::writeExtNavVelData()` (`libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp`) |
| **EKF3 内部物理量** | **写入时立即还原为速度**：`bodyOdmDataNew.vel = delPos * (1.0 / delTime)` | 直接作为速度观测写入 `storedExtNavVel` |
| **融合入口** | `SelectBodyOdomFusion()` → `FuseBodyVel()` (`libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp`) | `SelectVelPosFusion()` → `FuseVelPosNED()` (`libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp`) |
| **坐标系要求** | **机体系 FRD**（前 X、右 Y、下 Z）；支持 `VISO_ORIENT` 旋转与 `VISO_POS_*` 杆臂角速度补偿 | **地球系 NED**（北 X、东 Y、下 Z）；不能直接填 DVL 机体系速度 |
| **能否单独离开 `AID_NONE`** | **可以**：`readyToUseBodyOdm()` 满足条件即可从 `AID_NONE` 进入 **`AID_RELATIVE`** | **不可以**：`setAidingMode()` 中进 `AID_ABSOLUTE` 需 `readyToUseExtNav()`（强依赖 `extNavDataToFuse`，即必须有 XYZ 位置）；进 `AID_RELATIVE` 只认光流或 BodyOdom |
| **是否置位 `horiz_pos_rel`** | **是**：`updateFilterStatus()` 中 `doingBodyVelNav` 直接置位 `horiz_pos_rel = true` | **否**：`updateFilterStatus()` 的 `horiz_pos_rel` 条件不包含 `extNavVel`；即使此前靠 GPS 进过 `AID_ABSOLUTE`，水下失 GPS 超时后也无法维持 `horiz_pos_rel` |
| **适用结论** | **纯测速 DVL 实现 `POSHOLD` 的正确路径** | 仅适合作为有位置源时的辅助 NED 速度观测 |

源码关键条件摘录（`libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp`）：

- `readyToUseBodyOdm()` 要求：
  - `EK3_SRCx_VELXY` 包含 `EXTNAV (6)`（或 `WHEEL_ENCODER (7)`）。
  - `(imuSampleTime_ms - bodyOdmMeasTime_ms < 200)` 且 `bodyOdmDataNew.velErr < 1.0f`。
  - `tiltAlignComplete && delAngBiasLearned`（不需要提前完成罗盘 yaw 对齐即可启动机体系融合）。
- `updateFilterStatus()` 中：
  - `doingBodyVelNav = (PV_AidingMode != AID_NONE) && (imuSampleTime_ms - prevBodyVelFuseTime_ms < 5000)`。
  - 只要 `doingBodyVelNav && filterHealthy`，`horiz_pos_rel` 与 `pred_horiz_pos_rel` 均为 `true`。
  - 仅在超过 5 秒未成功融合有效 BodyOdom 数据时，`setAidingMode()` 才会从 `AID_RELATIVE` 退回 `AID_NONE`。

---

## 4. 三种接入方案对比与详细实施指南

| 方案 | 实现位置 | 飞控固件改动 | 推荐度 | 适用场景 |
| --- | --- | --- | --- | --- |
| **方案一**：BlueOS Extension 发送 `VISION_POSITION_DELTA` | 伴随计算机（Docker Extension） | **无需修改** | **强烈推荐** | 有 BlueOS / 伴随计算机，接入各类串口或网口纯测速 DVL |
| **方案二**：Companion 端自行积分 XYZ 发 `VISION_POSITION_ESTIMATE` | 伴随计算机（外部积分） | 无需修改 | 不推荐 | 仅适合自带高精度 INS、内部已解算低漂移位姿的组合导航一体机 |
| **方案三**：飞控端 C++ 驱动直接调用 `writeBodyFrameOdom()` | ArduPilot 固件源码 | 需新增驱动 | 备选（无 BlueOS 时） | 无伴随计算机、DVL 直接接入飞控 UART 的场景 |

### 4.1 方案一（推荐）：编写 BlueOS Extension 将速度转为 `VISION_POSITION_DELTA`

#### 数据流架构

```mermaid
flowchart LR
    DVL["第三方纯测速 DVL\n(串口 / TCP / UDP)"] --> EXT["BlueOS Extension 容器\n协议解析 -> FRD 转换 -> 降采样"]
    EXT -->|"VISION_POSITION_DELTA\n(8-15 Hz)"| M2R["mavlink2rest / MAVLink Router"]
    EXT -->|"DISTANCE_SENSOR\n(可选底距高度)"| M2R
    EXT -->|"SET_GPS_GLOBAL_ORIGIN\n(启动时一次，可选)"| M2R
    M2R --> VISO["ArduSub AP_VisualOdom\n(VISO_TYPE = 1)"]
    VISO -->|"writeBodyFrameOdom()"| EKF["EKF3 (FuseBodyVel)\n进入 AID_RELATIVE"]
    EKF -->|"HORIZ_POS_REL\n局部 NE 位置与速度"| POSH["ModePoshold / AC_PosControl\n闭环推力输出"]
```

#### 驱动开发规范

1. **坐标系定义与转换**：
   - 目标坐标系为 **ROV 机体系 FRD**：`+X` 指向船头前、`+Y` 指向右舷、`+Z` 指向垂直向下。
   - 若 DVL 安装方向与 FRD 不同，**推荐在 Extension 中一次性转换到 FRD，并将飞控参数 `VISO_ORIENT` 保持为 `0`**，或者 Extension 保持 DVL 原生系并在飞控设置 `VISO_ORIENT`。切勿两侧重复旋转。
2. **增量消息计算公式**：
   - `dt`：当前有效帧与上一有效帧之间的实际时间间隔（单位：秒，建议优先使用 DVL 硬件时间戳差值，其次用单调时钟 `time.monotonic()`）。
   - `position_delta = [vx * dt, vy * dt, vz * dt]`（单位：m）。
   - `time_delta_usec = int(dt * 1e6)`（单位：µs）。
   - `angle_delta = [0.0, 0.0, 0.0]`（EKF3 不融合该字段）。
   - **底锁无效（`valid == false`）时直接丢弃，不要发送 `[0, 0, 0]`**，否则会误导 EKF 认为 ROV 瞬间静止。
3. **频率与时间窗口硬约束**（直接来自 EKF3 / VisualOdom 源码）：
   - **最小帧间隔（频率上限）**：`writeBodyFrameOdom()` 中 `sensorIntervalMin_ms = 50 ms`（即飞控最多接受 **20 Hz**）且要求 `delTime >= dtEkfAvg`（通常 ≥ 10 ms，`dt` 绝不能为 0 或负数）。
   - **最大帧间隔（频率下限）**：`readyToUseBodyOdm()` 要求 `(imuSampleTime_ms - bodyOdmMeasTime_ms) < 200 ms`（即必须 **> 5 Hz**），`AP_VisualOdom_Backend::healthy()` 超时为 `300 ms`。
   - **推荐发送频率：8–15 Hz（推荐 10 Hz / 100 ms）**。如果新 DVL 原始输出高于 20 Hz（例如 50 Hz），必须在 Extension 内做速度均值/位移累加降采样后再发送，并用实际累积的时间段作为 `time_delta_usec`。
4. **置信度（`confidence`）与噪声映射**：
   - EKF3 内部速度 1-sigma 观测噪声计算公式（`libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp`）：

     ```text
     velErr = EK3_VIS_VERR_MIN + (EK3_VIS_VERR_MAX - EK3_VIS_VERR_MIN) * (1.0 - 0.01 * confidence)
     ```

   - `confidence` 取值范围 `0–100`。若 DVL 输出标准差/品质因数 `fom`（单位 m/s），可参考 Water Linked 映射：

     ```python
     fom_max = 0.4  # 根据新 DVL 手册量程与精度调整
     confidence = 100.0 * (1.0 - min(fom_max, max(0.0, fom)) / fom_max)
     ```

   - 若新 DVL 无 `fom` 字段、仅有底锁布尔标志：锁定有效时建议填 `80–100`，弱锁填 `40–60`，失锁直接不发送。
   - 确保 `velErr < 1.0 m/s`（否则无法通过 `readyToUseBodyOdm()` 检查）。
5. **MAVLink 发送通道**：
   - **方式 A（`mavlink2rest` HTTP POST）**：开发最简单，复用 BlueOS 内置服务，无需额外维护 UDP 端口。
   - **方式 B（`pymavlink` UDP 直连 BlueOS MAVLink Router）**：若发现 HTTP 请求导致时间戳抖动或延迟偏高，推荐改用 `pymavlink` 直连 MAVLink 端点发送 `vision_position_delta_send`。

   `mavlink2rest` JSON 负载模板（向 `http://host.docker.internal/mavlink2rest/mavlink` 发起 POST）：

   ```json
   {
     "header": {
       "system_id": 255,
       "component_id": 0,
       "sequence": 0
     },
     "message": {
       "type": "VISION_POSITION_DELTA",
       "time_usec": 0,
       "time_delta_usec": 100000,
       "angle_delta": [0.0, 0.0, 0.0],
       "position_delta": [0.012, -0.003, 0.000],
       "confidence": 90.0
     }
   }
   ```

6. **Extension 工程结构建议**：
   - 可直接 Fork `bluerobotics/BlueOS-Water-Linked-DVL`（当前账号下已有 fork：`Evantianyn123/BlueOS-Water-Linked-DVL`），保留 Web UI 框架、`Dockerfile`、`service.json` 与 `mavlink2resthelper.py`，仅替换底层连接与协议解析模块。
   - 串口 DVL 需在 BlueOS 容器配置中挂载对应设备（如 `/dev/ttyUSB0` 或通过 BlueOS Bridges 映射为 TCP/UDP 端口后再由容器连接）。
   - 网口 DVL 可直接走容器网络（`network_mode: host` 或与 ROV 局域网互通）连接 TCP/UDP。
   - Web 页面建议保留：启用/禁用开关、安装方向选择、串口/IP/端口配置、当前底锁状态与 `vx/vy/vz/alt/fom` 实时显示、一键加载 DVL 参数按钮、设置 Origin 按钮。

### 4.2 方案二（备选，不推荐用于纯测速 DVL）：外部积分 XYZ

在 Companion 端订阅飞控 `ATTITUDE` 姿态，将 DVL 机体系速度旋转到 NED 后自行积分出 `(x, y, z)`，再通过 `VISION_POSITION_ESTIMATE` 或 `GLOBAL_VISION_POSITION_ESTIMATE` 发给飞控，并配置 `EK3_SRC1_POSXY = 6`。

**不推荐原因**：

- 通过 MAVLink 获取的 `ATTITUDE` 存在通信与调度延迟，外部积分精度与动态响应显著低于 EKF3 内部高频 IMU 延迟缓冲融合。
- EKF3 会进入 `AID_ABSOLUTE`，把持续累积漂移的推算坐标当作绝对真值处理，导致位置协方差失真。
- 一旦飞控发生 Yaw 修正或重置，外部积分坐标系与飞控内部航向解耦，容易触发新息拒收或位置跳变。
- 仅推荐用于**自带高精度光纤陀螺/INS、直接输出低漂移 6DOF 位姿**的导航一体机。

### 4.3 方案三（无 BlueOS 场景备选）：飞控端 C++ 驱动直连

如果目标平台不配备 BlueOS / 伴随计算机，DVL 直接连接到 Pixhawk UART：

- 在 ArduPilot 中新增协议解析驱动，收到有效速度帧后直接调用 `AP::ahrs().writeBodyFrameOdom(...)`，底层仍完全复用 EKF3 的 `FuseBodyVel()` 与 `AID_RELATIVE` 路径，保持与上游架构一致。
- **不建议修改 EKF3 强行让 `VISION_SPEED_ESTIMATE` 进入 `AID_RELATIVE`**：DVL 原始测量值位于机体系，走 NED 速度通道会引入额外的外部姿态依赖与坐标变换，且脱离上游 ArduPilot 维护主线。

---

## 5. ArduSub 参数配置清单

### 5.1 纯 DVL 相对定点工况（推荐基线）

| 参数名 | 推荐值 | 说明 | 需重启 |
| --- | --- | --- | --- |
| `AHRS_EKF_TYPE` | `3` | 启用 EKF3 | 是 |
| `EK3_ENABLE` | `1` | 开启 EKF3 | 是 |
| `EK2_ENABLE` | `0` | 关闭 EKF2 节省算力与内存 | 是 |
| `VISO_TYPE` | `1` | 启用 MAVLink Visual Odometry 后端 | **是** |
| `EK3_SRC1_POSXY` | `0` | 无水平绝对位置源（纯测速 DVL） | 否 |
| `EK3_SRC1_VELXY` | `6` | `ExternalNav`（关键参数：启用 BodyOdom 速度融合） | 否 |
| `EK3_SRC1_POSZ` | `1` | `Baro`（水下深度计） | 否 |
| `EK3_SRC1_VELZ` | `0` | `None`（注：不屏蔽 `FuseBodyVel()` 的 Z 轴，见第 6.1 节） | 否 |
| `EK3_SRC1_YAW` | `1` | `Compass`（无外部航向源时） | 否 |
| `VISO_ORIENT` | `0` | 若 Extension 已转换为机体系 FRD 则填 `0` | 否 |
| `VISO_POS_X` / `Y` / `Z` | 实测值（m） | DVL 换能器相对飞控 IMU/机体原点的偏移（FRD：前/右/下为正） | 否 |
| `VISO_DELAY_MS` | `20`–`50` | DVL 测量+通信总延迟估计（ms），**不可过大**（见第 6.3 节） | 否 |
| `EK3_VIS_VERR_MIN` | `0.05`–`0.1` | `confidence = 100` 时的速度 1-sigma 噪声（m/s） | 否 |
| `EK3_VIS_VERR_MAX` | `0.9` | `confidence = 0` 时的速度 1-sigma 噪声（m/s），需 `< 1.0` 才能启动融合 | 否 |
| `RNGFND1_TYPE` | `10` | 仅当 Extension 转发 `DISTANCE_SENSOR` 底距时设置为 `MAVLink` | 是 |
| `AHRS_ORIGIN_LAT` / `LON` / `ALT` | 作业水域坐标 | 无 GPS 时提供默认原点（配合 `AHRS_OPTIONS`） | 否 |
| `AHRS_OPTIONS` | 置位 bit 4 (`16`) | 开启 `UseRecordedOriginForNonGPS`，开机自动加载记录的 Origin | 否 |

> 注意：旧文档中常见的 `EK3_GPS_TYPE = 3` 在当前 ArduPilot 代码中已废弃（见 `libraries/AP_NavEKF3/AP_NavEKF3.cpp` 参数转换逻辑），请统一使用 `EK3_SRC1_*` 系列参数。

### 5.2 扩展工况：水面 GPS + 水下纯测速 DVL

若载体水面有 GPS 而在水下仅依靠纯测速 DVL：

- 配置 `EK3_SRC1_POSXY = 3`（GPS）、`EK3_SRC1_VELXY = 6`（ExternalNav）。
- 水面时使用 GPS 约束绝对位置与 EKF Origin；下潜丢失 GPS 后，`setAidingMode()` 中只要 `bodyOdmUsed` 维持为真，即使触发位置超时（`posTimeout = true`），仍能保留 `velTimeout = false`，且 `updateFilterStatus()` 中 `doingBodyVelNav` 会继续保持 `horiz_pos_rel = true`，从而维持相对 `POSHOLD`（注：实际切换边界行为务必在目标水域或 SITL 下完整验证）。
- 如希望彻底隔离水面 GPS 噪声与水下定位，也可配置 `EK3_SRC1_*`（GPS）与 `EK3_SRC2_*`（纯 DVL），通过 MAVLink 命令、Lua 脚本或摇杆/AUX 开关显式切换源集合。

---

## 6. 关键工程风险与排坑手册

### 6.1 风险一：Z 轴速度耦合陷阱（重点关注 2D DVL）

- **源码事实**：`NavEKF3_core::FuseBodyVel()` (`libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp`) 内部循环 `for (uint8_t obsIndex = 0; obsIndex <= 2; obsIndex++)`，**会无条件同时融合机体系 X、Y、Z 三轴速度**，不受 `EK3_SRC1_VELZ = 0` 控制。
- **后果**：
  - 若新 DVL 是常规 4 波束 3D 测速（输出有效 `vx, vy, vz`）：直接按 FRD 符号填入 `dz = vz * dt` 即可正常工作。
  - 若新 DVL **只能测水平 `(vx, vy)` 而没有 `vz`**：**严禁把 `dz` 硬填为 `0`**。一旦 ROV 上浮或下潜，`0` 垂直速度会与深度计（Baro）严重冲突，导致 `XKFD` Z 轴新息超限拒收，甚至把垂直速度/深度估计拉偏。
- **应对方案（二选一）**：
  1. **零改固件（Extension 侧）**：读取飞控实时深度变化率或 `LOCAL_POSITION_NED.vz` / `VFR_HUD.climb` 及当前姿态 `ATTITUDE`，反算机体系等效 `vz` 后填入 `dz`（需注意通信延迟匹配）。
  2. **最小固件改动**：在 `FST_JL` 固件 `NavEKF3_core::FuseBodyVel()` 中增加条件控制（或开关参数），仅融合水平分量 / 跳过 `obsIndex == 2`（仅当确定传感器不提供有效 `vz` 时使用）。注意：改动前应遵循 `AGENTS.md` 与 `Cursor_texts/Development_Lessons_Learned.md` 规范。

### 6.2 风险二：杆臂偏置 `VISO_POS_X/Y/Z` 未配置

- `FuseBodyVel()` 会利用飞控陀螺仪角速度进行传感器偏置速度补偿：

  ```text
  bodyVelPred += angRate × (VISO_POS - accelPosOffset)
  ```

- 若 DVL 换能器明显偏离飞控 IMU / 机体中心而未填写 `VISO_POS_X/Y/Z`，ROV 原地偏航（Yaw）旋转时，DVL 测得的切向线速度会被 EKF 误判为整机侧移或前进，导致 `POSHOLD` 在转向时明显漂移甚至发散。

### 6.3 风险三：`VISO_DELAY_MS` 过大触发超时门限

- `writeBodyFrameOdom()` 会先执行 `timeStamp_ms -= delay_ms`，再将减完延迟后的时间戳赋给 `bodyOdmMeasTime_ms`。
- `readyToUseBodyOdm()` 要求 `(imuSampleTime_ms - bodyOdmMeasTime_ms) < 200 ms`。
- 因此必须满足 **`VISO_DELAY_MS + 帧间隔 < 200 ms`**（留足余量建议 `< 150 ms`）。例如帧率 10 Hz（100 ms 周期）时，若 `VISO_DELAY_MS` 设为 `120`，EKF3 会永远判定数据不新鲜而无法进入 `AID_RELATIVE`。

### 6.4 风险四：未设置 EKF Origin 导致告警或拦截解锁

- 虽然 `AID_RELATIVE` 本身可在无 Origin 时计算局部相对位置，但 `ArduSub/AP_Arming_Sub.cpp` 中的 `AP_Arming_Sub::arm()` 会检查 `ahrs.get_origin()`：
  - 若无 Origin，会发送警告 `"Compass performance degraded"`；
  - 若开启了参数检查（`Check::PARAMETERS`），会直接拦截解锁并提示 `"No world position, check AHRS_ORIGIN_* parameters"`。
- 解决方法：在 Extension 启动时发送一次 `SET_GPS_GLOBAL_ORIGIN`；或在飞控固化 `AHRS_ORIGIN_LAT` / `AHRS_ORIGIN_LON` / `AHRS_ORIGIN_ALT` 并置位 `AHRS_OPTIONS` bit 4。

### 6.5 风险五：飞控 Flash 容量限制

- `libraries/AP_NavEKF3/AP_NavEKF3_feature.h` 中定义：
  - `EK3_FEATURE_BODY_ODOM` 默认仅在 `HAL_PROGRAM_SIZE_LIMIT_KB > 1024`（即 2MB Flash 板卡）或 Rover/Replay 下启用。
- `Pixhawk6C`、`Navigator`、`CubeOrange` 等 2MB 主控默认支持；**若切换为 1MB 老硬件（如 `Pixhawk1-1M`），该特性会被编译裁剪导致无法使用**。

### 6.6 风险六：水下磁干扰与航向漂移

- 纯速度航位推算没有外部绝对位置闭环纠偏，机体系速度旋转到 NED 全靠飞控 Yaw 估计。
- 大电流动力线、推进器磁场或钢结构船体/水池壁造成的罗盘偏航误差，会直接导致 `POSHOLD` 慢漂或缓慢画圈。
- 应确保：动力线绞线走线远离飞控/罗盘、做好水下/岸上磁罗盘校准、必要时评估外置航向基准或光纤罗盘。

---

## 7. 联调测试与验收清单

### 7.1 通信与 EKF 状态检查

1. 地面站（QGC / Cockpit）`STATUSTEXT` 应依次收到：
   - `EKF3 IMU0 tilt alignment complete`
   - `EKF3 IMU0 started relative aiding`
   - `EKF3 IMU0 fusing odometry`
2. MAVLink `EKF_STATUS_REPORT` 标志位检查：
   - `EKF_POS_HORIZ_REL` = `1`
   - `EKF_PRED_POS_HORIZ_REL` = `1`
   - `EKF_CONST_POS_MODE` = `0`
   - `EKF_VELOCITY_HORIZ` = `1`

### 7.2 DataFlash 日志排查项

| 日志消息 | 核心字段 | 合格判据与排查意义 |
| --- | --- | --- |
| `VISO` | `dt`, `PosDX`, `PosDY`, `PosDZ`, `conf` | `dt` 稳定在 `0.05–0.15 s`；人工/水下推车验证前/右/下移动时 `PosDX/PosDY/PosDZ` 符号与 FRD 一致；`conf` 合理反映底锁质量。 |
| `XKFD` | `IX`, `IY`, `IZ`, `IVX`, `IVY`, `IVZ` | 新息为 `IX/IY/IZ`，新息方差为 `IVX/IVY/IVZ`。依据 `FuseBodyVel()` 门限公式 `I² / (25 * IV) < 1.0`（即 `|I| < 5 * sqrt(IV)`）判断各轴是否稳定通过检验；若频繁超限，优先排查轴向符号、`VISO_POS_*` 杆臂、`VISO_DELAY_MS` 及 Z 轴问题。 |
| `XKF1` | `VN`, `VE`, `VD`, `PN`, `PE`, `PD`, `Yaw` | 移动 ROV 时速度 `VN/VE` 和位置 `PN/PE` 平滑跟随无突跳；静止悬停时无持续异常漂移。 |

### 7.3 分阶段实测步骤

1. **协议与桌面干测（无桨/陆上）**：
   - 使用模拟数据或厂商测试模式推送速度帧，确认 BlueOS Extension 稳定维持 8–15 Hz 发送，无丢包、无 `dt = 0`、无 NaN。
   - 验证 `VISO` 正负号与 FRD 约定一致；验证 `STATUSTEXT` 三条 EKF 就绪日志正常打印。
   - 检查无明显 `No world position` 解锁拦截。
2. **水池静态验证**：
   - 保持 `DEPTH_HOLD` 确认深度正常后，手动推 ROV 沿前/后/左/右移动并旋转 360°，检查 `XKFD` 三轴新息与 `XKF1` 轨迹方向是否吻合（旋转时检查杆臂补偿 `VISO_POS_*` 是否正确）。
3. **水池 `POSHOLD` 闭环验证**：
   - 切入 `POSHOLD` 模式，确认不再出现 `Mode change failed: Position Hold requires position`。
   - 松杆观察静止悬停稳定性（至少 3 分钟无画圈/持续单向漂移）。
   - 推杆移动后松杆，观察刹停响应与稳态保持精度。
   - 人工遮挡 DVL 波束模拟失锁：确认 Extension 停止发送 `VISION_POSITION_DELTA`（而非发送 0 速度），确认 EKF3 5 秒超时后平滑退出相对导航且不会突然猛冲。
   - 解除遮挡验证底锁恢复后能否重新输出 `fusing odometry` 并恢复 `POSHOLD`。

---

## 8. 后续开发待补充信息清单

接入具体型号 DVL 时，开发者需先确认以下参数并补全到实现设计中：

- DVL 型号与固件版本
- 物理接口与通信参数（UART 波特率 / RS232 / RS485 / 以太网 TCP/UDP 及端口）
- 协议格式（如 NMEA、PD0、PD6、Nortek、Rowe 或厂商私有帧）
- 速度维度：仅水平 2D `(vx, vy)` 还是完整 3D `(vx, vy, vz)`
- 原始输出频率（决定是否需要在 Extension 中降采样）
- 是否有 `fom` / 速度精度指标、底锁有效位 `valid`、底距高度 `altitude`
- 安装位置与飞控 IMU 相对坐标（用于标定 `VISO_POS_X/Y/Z` 与轴向变换）

---

## 9. 参考源码与外部仓库索引

### 9.1 本仓库（ArduPilot / `FST_JL`）关键文件

- `ArduSub/mode.cpp`：`Sub::set_mode()` 模式切换与 `position_ok()` 准入检查
- `ArduSub/mode_poshold.cpp`：`ModePoshold::init()` 与 `ModePoshold::control_horizontal()`
- `ArduSub/system.cpp`：`Sub::position_ok()`、`Sub::ekf_position_ok()`、`Sub::optflow_position_ok()`
- `ArduSub/motors.cpp`：`Sub::translate_pos_control_rp()`
- `ArduSub/AP_Arming_Sub.cpp`：`AP_Arming_Sub::arm()` 中 Origin 解锁检查
- `libraries/GCS_MAVLink/GCS_Common.cpp`：`handle_vision_position_delta()`、`handle_vision_speed_estimate()`、`handle_command_int_external_position_estimate()`
- `libraries/AP_VisualOdom/AP_VisualOdom.h` / `AP_VisualOdom.cpp`：`VISO_*` 参数定义与 `AP_VISUALODOM_TIMEOUT_MS`
- `libraries/AP_VisualOdom/AP_VisualOdom_Backend.cpp`：`handle_vision_position_delta_msg()`
- `libraries/AP_VisualOdom/AP_VisualOdom_MAV.cpp`：`handle_vision_speed_estimate()`
- `libraries/AP_VisualOdom/LogStructure.h`：`VISO` 日志结构
- `libraries/AP_NavEKF/AP_NavEKF_Source.cpp`：`EK3_SRC1_*` 融合源配置参数
- `libraries/AP_NavEKF3/AP_NavEKF3_feature.h`：`EK3_FEATURE_BODY_ODOM` 与 `EK3_FEATURE_EXTERNAL_NAV` 编译宏
- `libraries/AP_NavEKF3/AP_NavEKF3.h` / `AP_NavEKF3.cpp`：`sensorIntervalMin_ms`、`EK3_VIS_VERR_MIN/MAX` 及废弃的 `EK3_GPS_TYPE` 转换逻辑
- `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp`：`setAidingMode()`、`readyToUseBodyOdm()`、`readyToUseExtNav()`、`updateFilterStatus()`
- `libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp`：`writeBodyFrameOdom()`、`writeExtNavVelData()`
- `libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp`：`SelectVelPosFusion()`、`FuseVelPosNED()`、`FuseBodyVel()`、`SelectBodyOdomFusion()`
- `libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp`：`getPosNE()`、`getFilterStatus()`
- `libraries/AP_NavEKF3/LogStructure.h` / `AP_NavEKF3_Logging.cpp`：`XKF1`、`XKFD` 日志结构与记录实现
- `libraries/AC_AttitudeControl/AC_PosControl.cpp`：`update_estimates()`
- `libraries/AP_AHRS/AP_AHRS.cpp`：`use_recorded_origin_maybe()` 与 `AHRS_OPTIONS` / `AHRS_ORIGIN_*`
- `.github/workflows/build_fst_sub.yml`：`FST_JL` 默认编译目标板配置（`Pixhawk6C`）

### 9.2 外部参考仓库

- `https://github.com/bluerobotics/BlueOS`（BlueOS Core 服务框架）
- `https://github.com/bluerobotics/BlueOS-Extensions-Repository`（BlueOS 官方扩展清单）
- `https://github.com/bluerobotics/BlueOS-Water-Linked-DVL`（重点参考 `dvl-a50/dvl.py` 与 `dvl-a50/mavlink2resthelper.py`）
- `https://github.com/CeruleanSonar/BlueOS-Cerulean-DVL`（社区 DVL Extension 参考实现，`angle_delta = [0, 0, 0]`）
