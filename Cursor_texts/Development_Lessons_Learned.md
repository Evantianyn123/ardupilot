# 自定义功能开发踩坑记录

> 项目：ArduSub RS485 推进器（`feature/thruster-rs485`）  
> 记录时间：2026-07-14  
> 用途：新功能开发前必读，避免重复踩坑。

---

## 1. 参数全名超过 16 字符 → FMU 无法启动

### 现象

- 烧录自定义固件后 Pixhawk6C **FMU ACT 灯不亮**，QGC 无法连接
- 官方固件正常 → 排除硬件问题
- SITL 可能尚未跑到 `check_var_info()` 就表现为「能编译」

### 根因

ArduPilot 参数**全名**上限 16 字符。启动时 `AP_Vehicle` 调用 `AP_Param::check_var_info()`，超长会 `AP_HAL::panic("Bad parameter table")`，FMU 直接挂掉。

嵌套参数全名 = 各级 `AP_SUBGROUPINFO` 名字拼接。例如：

```text
SERVO          (5)  ← ArduSub ParametersG2 顶层
+ _THR_         (5)  ← SRV_Channels 子组
+ FWD_MIN       (7)  ← AP_ThrusterRS485 参数
= SERVO_THR_FWD_MIN  (17)  ← 超限！
```

### 修复

缩短参数短名（不是改 index）：

| 错误 | 正确 | 全名长度 |
|---|---|---|
| `FWD_MIN` | `FWDMIN` | 16 ✓ |
| `REV_MIN` | `REVMIN` | 16 ✓ |

### 开发检查清单

- [ ] 新增每个参数：计算 `父前缀 + 子组名 + 参数名` ≤ 16
- [ ] 常见父前缀：`SERVO`(5) + `_THR_`(5) = 10，留给参数名最多 **6 字符**
- [ ] 烧录前 SITL 启动一次（会执行 `check_var_info()`）
- [ ] 或运行校验脚本：

```bash
python3 Cursor_texts/validate_thr_params.py   # 示例子组；新功能仿照编写
python3 Tools/autotest/param_metadata/param_parse.py --vehicle Sub --format json
```

---

## 2. 类成员未初始化 → ENABLE=1 时硬故障

### 现象

`SERVO_THR_ENABLE=1` 后偶发或必现崩溃（取决于未初始化指针是否为非空垃圾值）。

### 根因

`AP_ThrusterRS485` 构造函数未初始化 `_uart`、`_initialised`、`_last_send_ms`、`_servo_ch_mask`。`init()` 中 `if (_uart == nullptr)` 可能跳过查找，随后 `update()` 解引用野指针。

### 修复

构造函数初始化列表：

```cpp
AP_ThrusterRS485::AP_ThrusterRS485() :
    _uart(nullptr),
    _servo_ch_mask(0),
    _last_send_ms(0),
    _initialised(false)
```

### 开发检查清单

- [ ] 所有指针成员 → `nullptr`
- [ ] 所有 `bool _initialised` → `false`
- [ ] 仿照 `AP_FETtecOneWire` 等同模式库

---

## 3. 烧录了未含修复的旧固件

### 现象

本地已改源码，但板子行为不变；`githash` 仍为旧提交（如 `b6a8de83ee`）。

### 根因

- 修复**未 commit**，`githash` 嵌入值不变（正常）
- 未重新 `./waf sub` 或烧录了旧的 `ardusub.apj`
- WSL 缺 `arm-none-eabi-gcc` 导致 Pixhawk6C 编译失败，误烧旧产物

### 修复

```bash
./waf configure --board Pixhawk6C
./waf sub
# 确认二进制含修复：
strings build/Pixhawk6C/bin/ardusub | grep -E 'FWDMIN|FWD_MIN'
# 应有 FWDMIN，不应有 FWD_MIN
```

### 开发检查清单

- [ ] 改代码后必须重新编译目标板（不是只编 SITL）
- [ ] 烧录 `build/Pixhawk6C/bin/ardusub.apj`
- [ ] QGC 勾选 **Reset all parameters to defaults**

---

## 4. `@Values` 不会让 QGC 下拉显示自定义协议

### 现象

`SERIALn_PROTOCOL` 手动输入 `51`，QGC 显示「未知: 51」，下拉无 ThrusterRS485。

### 根因

固件里 `@Values: 51:ThrusterRS485` 仅用于：

- `param_parse.py` 生成 `apm.pdef.xml/json` 文档
- 固件内部参数表校验

QGC 的 ArduPilot 协议枚举来自**安装包内置 Parameter Repository**，不读自定义固件注释。`AppData\Roaming\QGroundControl` 下只有 `QGroundControl.ini` 和 `ParamCache/`，**没有可改的协议 json**。

### 可行方案

| 方案 | 说明 |
|---|---|
| QGC 手动填 `51` | 最简单，功能正常 |
| Mission Planner | 替换 `文档\Mission Planner\ParameterMetaData.xml` 中 Values |
| 等上游合并 | 协议进官方 ArduPilot + 新版 QGC 后自动显示 |

### 开发检查清单

- [ ] 文档勿写「`@Values` 追加后 QGC 下拉自动显示」
- [ ] 告知用户手动输入枚举值即可
- [ ] 勿误导用户去 AppData 找 json 修改

---

## 5. 串口协议与 MAVLink 端口冲突

### 现象

改 `SERIAL1_PROTOCOL=51` 后 QGC 数传连不上。

### 根因

Pixhawk6C 默认：`SERIAL0`=USB MAVLink2，`SERIAL1`=Telem1 MAVLink2。把数传口改成 ThrusterRS485 会失去 MAVLink。

### 正确做法

| 串口 | 默认 | RS485 推荐 |
|---|---|---|
| SERIAL0 | USB MAVLink | **勿改** |
| SERIAL1 | Telem1 MAVLink | **勿改**（若 QGC 走数传） |
| SERIAL4 | GPS2 | 仅当硬件接在此口 |
| SERIAL5 | Telem3 | **推荐** RS485 |

---

## 6. 其他备忘

| 项 | 说明 |
|---|---|
| `No APP_DESCRIPTOR found` | 构建日志常见，可忽略 |
| `grep SERVO_THR` 无输出 | 正常；参数名分组存储，用 `grep FWDMIN` 验证 |
| `set_digital_outputs(mask, mask)` | 第二参数须为 `mask`（非 0），保证双向 trim=1500 |
| `AP_SUBGROUPINFO` index | 勿与已有 index 冲突；本项用 45 |
| 官方固件能启动、自定义不能 | 优先查参数全名长度和是否烧对新 apj |

---

## 7. 新功能开发前速查（30 秒）

1. 读本文 + `Cursor_texts/RS485_Thruster_Firmware_Plan.md`（若做 RS485 相关）
2. 所有新参数全名 ≤ 16 字符
3. 新类指针/bool 成员初始化
4. 编目标板固件并 `strings` 验证关键字符串
5. 不承诺 QGC 下拉显示自定义枚举
6. 串口改协议前核对 hwdef `SERIAL_ORDER`
7. SITL 启动验证无 panic

---

## 相关文件

- `libraries/AP_ThrusterRS485/` — RS485 驱动实现
- `Cursor_texts/RS485_Thruster_Firmware_Plan.md` — 实施计划
- `Cursor_texts/validate_thr_params.py` — 参数名长度校验示例
- `AGENTS.md` §11 — AI 开发须参考本目录


## 2026-10-17 YAW 松手制动：目标对齐和积分交接

零角速度请求不等于零力矩，也不能保证立即停稳。首轮 SITL 显示，转向留下的积分可能抵消反向 P 制动；仅延长捕捉航向时间不足以解决。当前处理是在进入制动状态时清一次 YAW 积分，制动期间对齐当前航向目标但不反复清积分，实际角速度连续达标后再锁向。仿真已通过，实机效果未验证。

外部姿态指令期间不要每周期调用会重置内部航向/角速度目标的辅助函数，否则会覆盖外部目标；只标记状态重新初始化，在外部指令过期、返回手柄控制时再执行目标重置。停稳计时使用无符号时间差，超时只告警，不把“经过很久”当作“已经停稳”。
