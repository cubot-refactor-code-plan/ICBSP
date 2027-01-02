# device/ — 设备层

[← 代码层索引](README.md) · [bsp](bsp.md) · [service](service.md) · [algorithm](algorithm.md) · [tasks](tasks.md)

**职责**：把某个具体设备「绑定到哪个 BSP、注册到哪个节点、什么时候 init、怎么给指令」封成一个类。
**不负责**：底层时序（→ `bsp/`）、帧字节布局（→ `device/motor/emmv5_protocol`）、PID 数学（→ `algorithm/`）。

---

## 1. 文件清单

目录按设备种类分：`motor/`、`sensor/`、`remote/`、`input/`、`actuator/`、`screen/`。只有头文件的是模板（按总线实例类型实例化）。

| 文件 | 设备 | 依赖 | 关键类型 |
| --- | --- | --- | --- |
| `motor/dji_motor.hpp` | DJI M3508 / M2006 / GM6020 | `BspCanT`、`CanRxNodeT`、`CanTxNodeT` | `DjiMotor<DjiMotorType, CanT>` |
| `motor/dm_motor.hpp` | 达妙 J4310 / J4340P / J8009P（MIT / 位置速度 / 速度） | `BspCanT`、`CanRxNodeT` | `DmMotor<CanT>`、`DmModel`、`DmMotorFeedback` |
| `motor/device_motor.hpp/.cpp` | 直流减速电机 + 编码器 + PID | `BspPwm`、`BspEncoder`、`PID` | `DeviceMotor` |
| `motor/device_emmv5_group.hpp` | Emm_V5 步进闭环（UART / CAN 多地址，Emm 固件） | `BspUartT` / `BspCanT`、`CanRxNodeT`、`emmv5_protocol` | `DeviceEmmv5GroupT<Bus>` |
| `motor/emmv5_protocol.hpp` | Emm_V5 帧编解码 + CAN 分包（header-only inline，纯函数，不碰 HAL / bsp） | — | `emmv5::Frame`、`CanPacket`、`*Scanner`、`ParamScanner` |
| `sensor/device_bmi088.hpp/.cpp` | BMI088 IMU + VQF 姿态 | `BspSpiDevice`、`VQF` | `DeviceBmi088`、`Bmi088RawData` |
| `sensor/device_wt102.hpp` | WT102 单轴陀螺仪（Z 轴加速度 / 角速度 / 航向角） | `BspUartT` | `DeviceWt102T<Uart>` |
| `remote/device_r9ds.hpp` | R9DS 遥控接收机（SBUS） | `BspUartT` | `DeviceR9dsT<Uart>` |
| `remote/device_et08.hpp` | 天地飞 ET08 遥控器（RF206S 接收机 W.BUS 口，兼容 SBUS） | `BspUartT` | `DeviceEt08T<Uart>` |
| `input/device_key.hpp` | 按键：轮询 GPIO / EXTI，毫秒制消抖与长短按 | `BspGpio` 或 `BspGpioExti` | `DeviceKeyT<Input>` |
| `actuator/device_servo.hpp/.cpp` | 舵机（脉宽控制） | `BspPwm` | `DeviceServo` |
| `actuator/device_buzzer.hpp/.cpp` | 无源蜂鸣器 | `BspPwm` | `DeviceBuzzer` |
| `screen/iic_oled.hpp/.cpp` | I²C OLED 显示屏（SSD1306，常见 0.96 寸 128×64） | 宿主 CubeMX 的 `I2C_HandleTypeDef` | `IicOled` |
| `screen/dm_lcd.hpp/.cpp` | DM-MC02 板载 ST7789 240×280 SPI LCD（四方向）+ 五向键 ADC（PA5/ADC1_INP19） | `BspSpi`（TX-only + DMA）、`BspGpio`、宿主 CubeMX 的 `ADC_HandleTypeDef`（H7） | `DmLcd`、`DmLcd::Rotation`、`DmLcd::Key`、`DmLcd::KeyState` |

设备类的构造都不是 constexpr（构造时就要绑外设、查参数）：实例推荐定义在宿主 `board_cfg.cpp`、头文件里 `extern`；下面示例里写成 `inline` 的也能用（动态初始化，只初始化一次）。`init()` 在 `board_init()` 里逐个 `ICBSP_CHECK`。

---

## 2. motor/ — 电机

### DjiMotor（DJI 电机）

```cpp
enum class DjiMotorType : uint8_t { M3508 = 0x00, GM6020 = 0x01, M2006 = 0x02 };

inline DjiMotor<DjiMotorType::M3508, decltype(bsp_can1)> chassis_lf(bsp_can1, 1U);  // 1 = 电调 ID
```

- 模板参数 `type` 决定：**合法 ID 范围**、反馈解析、控制帧映射、限幅、默认减速比
- 构造后必须 `init()`：内部会 `CanRxNodeT::regist()` 注册反馈帧、`CanTxNodeT` 申请发送槽位
- `DjiMotorControlMode::VOLTAGE` / `CURRENT` 只对 GM6020 有效（M3508/C620、M2006/C610 固定电流协议）
- 跨任务读反馈用 `snapshot(MotorData &, DjiMotorRawData *)`（临界区内拷贝同一帧）；`get_data()` 是实时引用，can_rx_task 随时在改。
  原来的互斥锁去掉了（读者拿不到锁，try-lock 失败时反而把帧当成没人认领，评审 F5）
- 构造函数最后一个参数 `online_timeout_ms`（默认 30）：多久收不到有效反馈判离线（评审 I4）
- 多圈角度 `angle_multi_round` 是 double，直接存双精度结果（评审 F11）
- 对象**不可复制/移动**：在线检查节点与控制帧槽位靠对象地址标识
- `unpack(rx)` 由接收节点回调调用，`fill_data(output)` 往发送槽位填值，一般业务只用 `get_status()` 和设置输出

### DmMotor（达妙电机）

协议来自 J4310 / J4340P / J8009P 说明书的 CAN 通信一章，三个系列逐项相同，所以**不按型号做模板**：
型号经 `Config::model`（`DmModel::J4310_V11` / `J4310_V12` / `J4340P` / `J4340P_V11` / `J8009P`）查 `dm_model_info()`（减速比、额定 / 峰值扭矩、空载转速），
MIT 前馈扭矩按峰值扭矩限幅。映射范围是驱动器里可改的寄存器，不能从型号推出：实测 J4340P 是 12.5 / 10 / 28，不是说明书的预设 12.5 / 30 / 10。

实板（阶段 3，2026-11-06）：J4340P（MIT）读寄存器、`sync_ranges()`、使能 / 失能、零力矩 / 阻尼速度 / 位置控制都通过（宿主 M05 / M09）；J4310P 只做了读寄存器与状态反馈（它的 CAN_ID 与同总线 GM6020 冲突，没有使能）；J8009P 没有实物，只按说明书核对。

```cpp
inline DmMotor<decltype(bsp_can2)> yaw_motor(bsp_can2, {.model = DmModel::J4340P, .can_id = 0x02, .master_id = 0x12,
                                                      .mode = DmMode::MIT});   // 映射范围留 0
ICBSP_CHECK(yaw_motor.init() == Status::OK);   // board_init()
yaw_motor.sync_ranges();                        // 任务里、system_start() 之后：从驱动器读 PMAX / VMAX / TMAX / 模式
yaw_motor.enable();                             // 上电是失能态
yaw_motor.set_mit(p, v, kp, kd, t);             // 控制任务每周期调用
```

- `p_max` / `v_max` / `t_max`：填和驱动器一致的值，或留 0、启动后 `sync_ranges()` 从驱动器读（未知时 `set_*()` 返回 `NOT_INIT`）。填了但和驱动器不一致时 `sync_ranges()` 计入 `Diag::range_mismatch`、在默认树节点记 `BAD_ARG`，之后以驱动器为准；模式同理；Kp ∈ [0, 500]、Kd ∈ [0, 5]，超范围限幅，非有限值返回 `BAD_ARG` 不发。
- 控制帧**不经过 `CanTxNodeT`**：发送槽位过期清零后，MIT 帧全 0 映射成 p = −P_MAX、t = −T_MAX（满负扭矩）。控制帧由 `send_latest()` 直接发，调用方按控制周期持续调用；停发后靠电机自己的通讯丢失保护失能。使能 / 失能 / 清错误 / 设零点用 `send()` 排队发，不会被同 ID 的控制帧挤掉。
- 反馈是问询式的（电机收到发给自己的帧才回），不发控制帧时会判离线。每台电机的 `master_id` 要不同；反馈里的 ID 只有低 4 位，本类只认 `can_id & 0x0F` 对得上的帧。
- `switch_mode()` 写 CTRL_MODE 寄存器（不存 flash）；写寄存器的回复也走 `master_id`，本类按挂起的那次写识别并吃掉，不当反馈解。
- **ID 冲突**：驱动器只核对帧 ID 的低 8 位。和 DJI 电机同总线时 `can_id` 的低 8 位要避开 0x01~0x0B（DJI 反馈 0x201~0x20B）和 0xFE / 0xFF / 0x00（DJI 控制帧）。实测 CAN_ID 0x05（速度模式，控制帧 0x205）会把 GM6020 ID 1 的反馈 0x205 当成速度给定。
- 只需要 `ICBSP_CAN_RX_ENABLE`（控制帧不走发送节点），关了接收路径时包含 `dm_motor.hpp` 会 `#error`。
- 默认树：节点挂在 CAN 总线节点下，掉线记 `TIMEOUT`，反馈进入故障态（ERR 不是 0 失能 / 1 使能：校准 / 传感器异常、超压 / 欠压 / 过流 / 过温 / 通讯丢失 / 过载）记 `IO_ERROR`；`read_register()` 读寄存器（不用使能，可用来核对 PMAX / VMAX / TMAX / 控制模式）。

### DeviceMotor（直流电机）

```cpp
inline DeviceMotor motor(
    {.pwm_a = &bsp_pwm1, .pwm_b = &bsp_pwm2, .encoder = &bsp_encoder1,
     .encoder_lines = 500.0f, .encoder_multiplier = 4.0f,
     .gear_ratio = 32.0f, .wheel_diameter_cm = 7.0f,
     .out_max = 100.0f, .deadband_cm_s = 0.4f,
     .pid = {/* 速度环参数，默认全 0，靠实机标定 */}});
```

| 方法 | 说明 |
| --- | --- |
| `Status init()` | 校验三个绑定指针，计算 `counts_per_cm` |
| `void set_speed(float cm_s)` | 设目标线速度 |
| `void set_speed_time(float cm_s, uint32_t ms)` | 带时长的目标（到期自动停） |
| `bool update(float dt_s)` | 每周期调用：算编码器速度 → PID → 写 PWM |
| `size_t get_pid_frame(uint8_t *buf, uint8_t fields = PID_ALL) const` | **只组 JustFloat 帧**，发不发、发到哪由 App 决定 |
| `void stop()` / `Mode::STOP` | 两路 PWM 给满占空比（绕组短路刹车） |

`get_pid_frame()` 的字段位：

```cpp
DeviceMotor::PID_TARGET | DeviceMotor::PID_FEEDBACK | DeviceMotor::PID_OUTPUT | DeviceMotor::PID_ALL
```

帧尾固定 `00 00 80 7F`（JustFloat 结束符），返回值是实际写入的字节数。

**为什么设备不持有串口**：波形发给上位机是调试需求，不是电机的一部分。App 拿 `get_pid_frame()` 组好的缓冲
用哪个串口发都行，换传输方式也不用改设备。

### DeviceEmmv5GroupT&lt;Bus&gt;

一条总线（UART / CAN）上挂多个地址的 Emm_V5（仅 Emm 固件）。`Bus` 可传 `BspUartT` 或 `BspCanT` 实例类型，`Config::bus` 传对应总线实例，公开接口完全共用：

```cpp
// UART（RS485 / TTL）
inline DeviceEmmv5GroupT<decltype(bsp_uart8)> steppers_uart({.bus = bsp_uart8, .addr = {1, 2}, .checksum = emmv5::Checksum::FIXED_6B});
// CAN（经典 CAN 扩展帧，Emm 固件）
inline DeviceEmmv5GroupT<decltype(bsp_can1)> steppers_can({.bus = bsp_can1, .addr = {1, 2}, .checksum = emmv5::Checksum::FIXED_6B});
// board_init()：ICBSP_CHECK(steppers_can.init() == Status::OK);
```

```cpp
Status enable(uint8_t addr, bool on);
Status set_velocity(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel); // rpm 0~3000
Status set_position(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel,
                    uint32_t pulses, emmv5::PositionMode mode); // pulses=幅值，方向由 dir 给出；mode: 0=相对上一目标 1=绝对 2=相对当前位置
Status stop(uint8_t addr);
Status stop_all();

// 触发动作 / 回零（snF 固定 0，不做多电机同步触发；多机命令走 MMCL）
Status reset_motor(uint8_t addr);
Status origin_set_zero(uint8_t addr, bool store); // 单圈零点：先 enable(addr,false)，人工转到零点后再发
Status origin_trigger_return(uint8_t addr, emmv5::OriginMode mode); // mode 00~04
Status origin_interrupt(uint8_t addr);
Status origin_modify_params(uint8_t addr, bool store, emmv5::OriginMode mode, emmv5::Direction dir,
                            uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm,
                            uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger); // mode 00~05
Status origin_read_collision_angle(uint8_t addr);
Status origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg);

// 原始应答 / MMCL（queue_*：使能、速度/位置/快速位置、停止、清零、清堵转、重启、read、回零命令）
Status receive_raw(uint8_t *buffer, size_t size, size_t *received = nullptr, uint32_t timeout_ms = 100U);

// 4 字节状态应答与回零事件（ACK / E2 / EE / 9E / 9F 等）
bool take_reply(uint8_t addr, emmv5::Reply &out);          // 先进先出，队列深度 8
bool take_homing_result(uint8_t addr, bool &succeeded);    // 9A 9F=true / 9A 9E=false
```

`lock_bus()` / `unlock_bus()` 用于多条指令的原子性（UART 多任务共用一条 485、CAN 多包命令/多步事务都要包起来）。
每一帧的字节由 `device/motor/emmv5_protocol.hpp` 负责，设备层只管「发给谁、发什么参数、走哪条总线、等不等回复」。

- 回复的读取：`take_position()` / `take_status()` / `take_data()` / `take_reply()` / `take_homing_result()` / `take_in_position()` **读完就清**（`take_`，N33）；`is_in_position(i)` / `is_online(addr)` 只查不清。
- `EmmV5Data`（系统参数快照）：`ParamScanner` 按应答功能码自动解析（电压/电流/编码器/脉冲/位置/速度/温度/状态/回零/碰撞返回角度/引脚等），`take_data()` 取走最近快照；`0x3F` 碰撞返回角度解析到 `collision_angle_0p1deg`（单位 0.1°），不再需要 `receive_raw()`。
- `ReplyScanner` 识别 4 字节状态应答 `addr code status checksum`（02/12/22/E2/EE/9E/9F），`take_reply()` 按顺序取走；`9A 9F`（回零完成）/`9A 9E`（回零失败）同时通过 `take_homing_result()` 提供事件。0x3A/0x3B/0x3D 的 4 字节数据帧不进入应答队列；系统参数读取功能码只把 E2/EE 当错误应答。
- **驱动器 `Response` 默认是 `Receive`**：只返回 ACK(02)，**不会主动发送到位/回零完成的 `9F`**（要收 `FD/FC/FB 9F` 或 `9A 9F/9E` 需把驱动器 `控制命令应答` 改为 `Reached/Both/Other`）。库没有 42/48 配置命令，需面板/上位机修改。默认设置下：
  - 位置判断用 `read(CurrentPosition)` + `take_data()`/`take_position()`；
  - 回零判断用 `read(OriginFlag)` + `take_data()` + `emmv5::origin_state()`；
  - `take_in_position()` / `take_homing_result()` 不会触发；`take_reply()` 仍能收到 ACK 02 或 E2/EE。
- `InPositionScanner` 识别 `FD 9F`（位置模式）、`FC 9F`（快速位置模式，部分固件）和 `FB 9F`（X 固件兼容）三种到位帧。
- 回零状态标志（0x3B/0x3C）用 `emmv5::origin_state(flag)`、`emmv5::origin_ready(flag)`、`emmv5::origin_has_protection_fault(flag)` 解析；`flag` 初始值 0 会解析为 Success，必须先确认收到新的 0x3B 应答且 `origin_ready()` 为 true。
- 参数校验：`origin_modify_params()` 校验 timeout > 0、stall_current_ma 1~5000 mA、stall_time_ms > 0、mode/dir/rpm/stall_rpm；`origin_modify_collision_angle()` 只允许 0（按电流回落返回）或 20~500（2.0°~50.0°，单位 0.1°）；超范围返回 `BAD_ARG`。0x22 回读整块回零参数仍不支持。
- **独立命令间隔/防粘包（应用层负责）**：说明书 3.5 要求每条命令后延时几毫秒，官方快速位置例程在 `Set_QPos_Params` 与 `QPos_Control` 之间延时 10 ms；本类只把每条命令放进 UART 流缓冲/CAN 发送队列，**不自动插入命令间隔、不等待 ACK**，`lock_bus()` 只保证发送顺序。应用层应在 `set_quick_position_params()` → `set_quick_position()`、`origin_modify_params()`/`origin_modify_collision_angle()` → `enable()` → `origin_trigger_return()` 等独立命令之间加 5~10 ms 延时，或用 `take_reply()` 等到 ACK(02)（非 E2/EE）再发下一条；批量多条命令请用 MMCL（`queue_*` + `multi_send()`），总帧内不要插延时。多电机同步标志 snF 固定为 0，不提供同步触发。
- 回零前置条件：
  - **单圈 Nearest/Directional**：先 `enable(addr,false)` 关闭使能，人工把轴转到零点位置，再 `origin_set_zero(addr,true)`（93 88 01）写零点；之后 9A 触发才按该零点回零。库不自动禁用或转动电机。
  - **多圈 Collision**：无需限位开关；`origin_modify_params(..., OriginMode::Collision, dir, ...)` 设方向/速度/超时/检测转速电流时间，`origin_modify_collision_angle()` 设返回角度（竖直轴建议 ≥20=2.0°），再 `origin_trigger_return(addr, OriginMode::Collision)`；检测阈值按说明书 3.2.3 用实测相电流（0x27）调整。
  - **多圈 LimitSwitch**：先在驱动器菜单/上位机把 `P_Pul` 设为 `pLR_ESI`（En/Stp 限位）或 `P_Serial` 设为 `uLR_ESI`（R/A/H、T/B/L 限位）并接好限位开关，再 `9A` 模式 3 触发；当前库没有 42/48 命令，无法在 MCU 侧配置限位复用。
  - 9A 触发时已在零点/限位会返回 `12/22`（`take_reply` 可见），不会产生 9F。
- **UART**：`update(timeout_ms)` 从串口流读字节并分发给扫描器；`receive_raw()` 直接读串口原始字节。两者通过接收互斥量串行。
- **CAN**（H7 FDCAN，经典 CAN 扩展帧）：
  - 前置条件：`ICBSP_CAN_RX_ENABLE = 1`，`init()` 必须在 `system_start()` 之前调用（CanRxNode 运行态冻结注册）。
  - 应答方向：当前命令范围所有应答去地址后都不超过 8 字节，全部是单包（Packet 恒为 0）；`init()` 为每台电机注册 1 个 `CanRxNodeT` 精确匹配扩展 ID `(addr << 8) | 0`（`CAN_DLC_MASK_ANY`），回调在 `can_rx_task` 中补回地址字节后复用同一套扫描器，`update()` 只取走到位位图、不再读总线。
  - 发送方向：长命令自动分包（见下方“CAN 分包”）；`position` 2 包、`origin_modify_params` 3 包、MMCL 按长度分包；短命令单包。`_bus_lock` 保证组内多包不交错，队列满/忙在 20 ms 内有限重试。
  - `receive_raw()`：进入原始捕获模式，回调把单包应答还原成逻辑帧 `[addr, code, payload..., checksum]` 写入内部流缓冲，期间不喂扫描器；读自定义原始帧时缓冲至少能放下一帧（当前最长 9 字节）。已知参数（含 0x3F）优先用 `read()` + `take_data()`，避免与 `update()`/回调竞争。
  - CAN 使用 `Config::checksum` 同一套逻辑帧校验（默认 `0x6B`，XOR 地址参与计算，**CAN XOR 未实测**）。
- `PositionMode::RelativeCurrent(2)` 部分 Y42 固件支持，旧固件可能当绝对模式，确认驱动器版本后使用；`FD` 位置模式的 `pulses` 与官方 `Emm_V5_Pos_Control` 一致是 32 位无符号幅值，方向由 `dir` 给出（反向用 `dir=CCW + 正幅值`，不要传负数）；`FC` 快速位置才是有符号 `int32_t` 脉冲数。
- `set_control_mode()` 的 mode 按说明书 5.6.7 只允许 `0=开环 / 1=闭环 FOC`；RPM 范围按说明书为 0~3000。
- 校验方式：`Config::checksum` 必须和驱动器菜单 Checksum 一致，支持 `emmv5::Checksum::FIXED_6B`（默认，官方例程一致）和 `XOR`（**未实测**；回复帧两种都接受，因为说明书没写回复用哪种）。CRC-8 没有实现（说明书没给参数）。
- MMCL 容量：UART 跟随 `BspUartT::TX_CAPACITY`（子命令最多 `TX_SIZE − 5` 字节）；CAN 固定 512 字节总帧缓冲（子命令最多 `512 − 5` 字节）。
- 调试：`get_last_multi_frame()` 返回内部逻辑总帧缓冲指针（不并发时用；CAN 下为分包前的总帧）；`copy_last_multi_frame()` 加锁拷贝。
- 结构：Emm_V5 只有两个 header-only 文件：`device_emmv5_group.hpp`（设备 + 模板实现）与 `emmv5_protocol.hpp`（协议 inline 实现），没有 `.cpp` 和 `detail/`；扫描器共用 `emmv5::SlidingWindow<N>`。
- 已修复：`PositionScanner`/`StatusScanner` 同块粘连多帧丢帧；`multi_send()` 组帧/发送竞态；重复 `init()` 未复位扫描器/MMCL 缓冲；直接命令拒绝广播地址；`PositionMode` 非法枚举未校验；短错误帧卡住 `ParamScanner`；`set_control_mode` 取值范围、RPM 上限与 `OriginMode` 取值按说明书校正；`0x3F` 碰撞角度解析、`9A 9F/9E` 与 ACK/E2/EE 状态应答回传、回零状态位辅助函数与回零参数范围校验；`FD` 位置模式 `clk` 改为 uint32 幅值 + dir（不再支持负数补码）；到位扫描器识别 `FD/FC/FB 9F`；移除 `9A` 同步标志参数（snF 固定 0，多机只走 MMCL）。
- 板级示例：`user/app/test/emmv5_test.{hpp,cpp}` 提供碰撞回零测试任务（默认 CAN1、地址 1，轮询 0x3B，默认不自动触发运动；`k_trigger_homing` 改为 true 后走 4C/5C/使能/9A 流程）。

**帧编解码（`motor/emmv5_protocol`）**

纯函数式：没有状态机以外的成员，不 include HAL / bsp；改协议只动它，改收发方式只动设备类。

帧布局（说明书第 4~5 章，Emm 固件）：

```text
普通命令：  地址(1) + 功能码(1) + 参数(...) + 校验(1)
MMCL 总帧：地址(1) + 0xAA(1) + 总长度(2, 大端，含头尾) + 子命令串(N) + 校验(1)
            子命令 = 一条完整的普通命令（各自带校验字节）
CAN 扩展帧：ID = (地址 << 8) | 包号 Packet（从 0 开始）
            数据 = 功能码(1, 每包重复) + 最多 7 字节参数/校验分片
```

- 地址 0x00 是广播（`emmv5::BROADCAST`）。
- 校验默认是固定字节 `0x6B`（`Checksum::FIXED_6B`）；驱动器菜单选 XOR 时用 `Checksum::XOR`（前面全部逻辑帧字节的异或，含地址）。回复帧两种都接受。
- CAN 分包：逻辑帧 `[addr, code, tail...]` 把功能码之后的 `tail`（参数 + 校验）按每 7 字节切块；第 p 包数据为 `code + tail[p*7 ..]`，最多 8 字节。单包条件 `tail <= 7`。`can_packet_count(frame_size)` / `can_packet_at(frame, frame_size, index, CanPacket&)` 实现该规则，对 `Frame` 和 MMCL 缓冲都适用。
  - 例：位置命令 `01 FD 01 0F A0 00 00 01 FA 00 00 00 6B` → ID `0x0100` 数据 `FD 01 0F A0 00 00 01 FA`，ID `0x0101` 数据 `FD 00 00 00 6B`。
  - 当前命令范围的应答都为单包（去地址后不超过 8 字节），不需要 CAN 应答重组。

组帧用现成的函数，每个返回一帧封好口的 `emmv5::Frame`（`data[]` / `size` 是成员，`is_valid()` 检查有没有溢出）：

```cpp
emmv5::Frame f = emmv5::enable(addr, true);               // 也有 velocity / position / stop / zero_position /
                                                           // clear_protection / reset_motor / set_control_mode /
                                                           // quick_position* / origin_* / read
f.apply_checksum(emmv5::Checksum::XOR);                    // 驱动器菜单选了 XOR 时
if (f.is_valid()) { uart.send(f.data, f.size); }
size_t n = emmv5::build_multi_frame(emmv5::BROADCAST, sub, sub_len, out, sizeof(out));  // MMCL 总帧；0 = 放不下
```

解析回复（流式）：回复是「到位」「位置」「状态」之类的通知帧，字节流可能粘连 / 截断，所以用扫描器、不一次性解析：

```cpp
struct InPositionScanner { void reset(); void set_checksum(Checksum); bool feed(uint8_t addr, const uint8_t *data, size_t size); };
struct PositionScanner   { void reset(); void set_checksum(Checksum); bool feed(uint8_t addr, const uint8_t *data, size_t size, int32_t &position); };
struct StatusScanner     { void reset(); void set_checksum(Checksum); bool feed(uint8_t addr, const uint8_t *data, size_t size, uint8_t &status); };
struct ParamScanner      { void reset(); void set_checksum(Checksum); bool feed(uint8_t addr, const uint8_t *data, size_t size, EmmV5Data &out); };

emmv5::PositionScanner scanner;
if (scanner.feed(addr, buf, len, position)) { /* 凑满一帧：更新该地址的当前位置 */ }
```

扫描器内部保存半帧状态，**同一路总线的扫描器只能在一个任务里用**。

---

## 3. sensor/ — 传感器

### DeviceBmi088

```cpp
// board_cfg.cpp（BspSpiDevice / DeviceBmi088 的构造不是 constexpr，不能写成 inline）
BspSpiDevice bmi088_acc_spi(bsp_spi2, {ACC_CS_GPIO_Port, ACC_CS_Pin, 0x80U, 1U});    // 读标志 0x80，加速度计多一个空字节
BspSpiDevice bmi088_gyro_spi(bsp_spi2, {GYRO_CS_GPIO_Port, GYRO_CS_Pin, 0x80U, 0U});
DeviceBmi088 imu(bmi088_acc_spi, bmi088_gyro_spi, {DeviceBmi088::AccRange::G24, DeviceBmi088::GyroRange::DPS2000});
```

- `init()` 做自检与量程配置（加速度计和陀螺仪是两条独立片选）
- `update(timeout_ms)` 读原始数据并跑 VQF，`snapshot(ImuData&, Bmi088RawData*)` 取一致的一份快照
- 诊断计数：`get_acc_saturation_count()`、`get_gyro_saturation_count()`、`get_update_fail_count()`、`get_attitude_skip_count()`
- `is_attitude_ready()`：姿态解算过至少一帧才为真；之前 `ImuData` 的四元数是单位四元数（不是全 0），姿态控制要先等它（评审 F1）
- 运行中重新 `init()` 与内部刷新任务互斥（刷新锁），不会和正在解算的那一帧并发改 VQF / 芯片（评审 F8）
- 调度器启动前的等待用 DWT 忙等，不依赖 HAL 时基中断的优先级（评审 A3）
- 自动模式的刷新与姿态解算频率：有陀螺仪 INT3 中断时 = 陀螺仪 ODR（默认 1000 Hz）；没接中断时自动改为按 tick 轮询，
  = min(ODR, `configTICK_RATE_HZ`)，姿态照常解算。`is_polling()` 看当前是哪种，`get_update_count()` 的增速就是实际频率
- 自动模式只按陀螺仪节奏刷新，加速度计 INT1 只计数：不需要时宿主可以不转调、或者不开对应 EXTI
- `attach_task(handle)` 可绑定任务句柄，让中断/错误能唤醒该任务

### DeviceWt102T&lt;Uart&gt;

```cpp
DeviceWt102T<decltype(bsp_uart7)> gyro_z(bsp_uart7);   // board_cfg.cpp；串口在 CubeMX 里配 230400 8N1
```

- `init()` 挂进默认树并兜底校验串口帧格式（不是 230400 8N1 返回 `BAD_ARG`）；可重复调用，会清掉数据和诊断计数
- `update(timeout_ms)` 把串口里攒的字节全部解完；设备 500 Hz 发帧，**要在某个任务里周期调用**（不建任务；在线判定交给 `Online` 节点，见 §6）
- `get_z_newest()` / `get_z_previous()` 取最近两帧的 Z 轴原始 int16（`acc_z` / `gyro_z` / `yaw`），单位换算：
  `wz = gyro_z / 32768 × 2000 °/s`、`yaw = yaw / 32768 × 180 °`、`az = acc_z / 32768 × 16 g`
- `is_online()` 直接读 `Online` 节点（50 ms 没有校验通过的帧就离线；节点由 sys_task 每 10 ms 推进）；`get_diag()` 区分“没字节 / 切不出帧 / 校验错”
- 不是线程安全的：`update()` 和读数据要在同一个任务里

---

## 4. remote/ — 遥控接收机

### DeviceR9dsT&lt;Uart&gt;

```cpp
inline DeviceR9dsT<decltype(bsp_uart3)> rc(bsp_uart3);
```

- `init()` 挂进默认树，并兜底校验串口帧格式（SBUS：100000 bit/s、8E2，不对返回 `BAD_ARG`）；SBUS 是反相电平，要么在 CubeMX 里开 RX 引脚反相（Advanced Features），要么板上有硬件反相器
- `update(timeout_ms)` 把串口里攒的字节解成通道值，要在某个任务里周期调用（本类不建任务）；控制逻辑读 `get_rc()`（摇杆 / 旋钮 −100 ~ +100，开关给挡位）
- `is_online()` 同时看三条：帧超时、失控保护位、连续丢帧，失控保护时怎么处置由上层决定；单看 `is_frame_lost()` / `is_failsafe()` 也可以
- `update()` 在别的任务里跑时用 `snapshot(Rc &, uint16_t *raw)` 读（评审 F5）；诊断计数 `byte_cnt` / `frame_cnt` 是 `uint32_t`（N34）

### DeviceEt08T&lt;Uart&gt;

```cpp
inline DeviceEt08T<decltype(bsp_uart3)> rc(bsp_uart3);
```

接口与 `DeviceR9dsT` 完全相同（`init()` / `update()` / `is_online()` / `get_rc()` / `get_raw_channels()` / `snapshot()` / `get_diag()` / `get_state()`），区别只在数值和通道：

- 接收机 RF206S 的**最后一个端口**要切到 W.BUS 模式（发射机【通信设置】→【PPM/W.BUS】，接收机 LED 绿色常亮）；串口 100000 bit/s、8E1 或 8E2 都放行（旧工程用 8E1），反相要求同 R9DS
- 原始值：一端满 353、中位 1024、另一端满 1694；`get_rc()` 的连续通道 `ch1` ~ `ch4` 按 `(raw − 1024) × 100 / 671` 换算（与旧工程 `ch − 1024` 同号），中位 ±30 内为 0
- 通道分配沿用旧工程（Sentry2026）的发射机设置：CH1 ~ CH4 摇杆、CH5 = SD（两挡，旧工程没用；说明书固定翼默认设置里 CH5 = 起落架 = SD）、CH6 = SA（两挡）、CH7 = SB（三挡）、CH8 = SC（三挡）；挡位 `UP` = 353 一端，对应旧工程的 `s = 1`（`MID` ↔ 3、`DOWN` ↔ 2），SA 的 `UP` = 旧工程 `sA = 1`（解锁）
- **只编译验证**：RF206S 是否置 flags 的失控 / 丢帧位没实测；不置的话 `is_online()` 只剩帧超时一条，遥控器关机仍判在线，需要在发射机【失控保护】给某通道设 F/S 预设值、由上层判（旧工程判 SA 解锁）

---

## 4.5 input/ — 按键

### DeviceKeyT&lt;Input&gt;

一个模板类，传 `BspGpio` 就是轮询，传 `BspGpioExti` 就是中断输入，状态机是同一套：

```cpp
// EXTI（.ioc 里带标签的 EXTI 引脚，选进 gpio_exti 后由 integrate.py 生成 bsp_exti_KEY）
inline DeviceKeyT<decltype(bsp_exti_KEY)> key(bsp_exti_KEY,
    {.active_low = true, .debounce_ms = 15U, .long_press_ms = 1000U});

// 轮询纯 GPIO
inline DeviceKeyT<BspGpio> key2({.port = GPIOA, .pin = GPIO_PIN_0},
    {.active_low = true, .debounce_ms = 20U, .long_press_ms = 800U});
```

- 时间参数都是**毫秒**，`update()` 每 10~20 ms 调一次，周期就是判定分辨率
- 事件：`PRESS`（去抖确认按下）、`SHORT`（阈值内松开）、`LONG`（按住满阈值，每次按下只触发一次），一次 `update()` 只返回一个，优先级 `PRESS > LONG > SHORT`
- 两种输入都不产生“松开”事件；EXTI 模式下松手靠 `update()` 采样电平发现，所以 EXTI 只配上升沿也能用，配双边沿会让按下判定更快
- EXTI 模式下若两次 `update()` 之间完成了按下 + 松开，边沿计数 +2，按一次点击上报 `PRESS`（SHORT 丢弃）
- `init()` 以当前电平作为初始稳定态：上电就按住不会产生 `PRESS`

---

## 5. actuator/ — 执行器

### DeviceServo

```cpp
inline DeviceServo servo({.pwm = &bsp_pwm_servo,
                          .pulse_min_us = 500.0f,   // 角度 0 端的脉宽
                          .pulse_max_us = 2500.0f,  // range_deg 端的脉宽
                          .range_deg = 270.0f,      // 180° 舵机填 180
                          .max_speed_dps = 300.0f,  // 0 = 不限速
                          .max_accel_dps2 = 1500.0f,// 0 = 不限加速度
                          .reversed = false,
                          .trim_us = 0.0f});
```

`init()` 后 `set_angle(deg)` 设目标，`update()` 周期调用做缓动，`off()` 关输出。
角度按 `range_deg` 限幅，`set_pulse_us(us)` 可直接给脉宽。PWM 通道必须已配成 50 Hz / 20 ms。

### DeviceBuzzer

```cpp
inline DeviceBuzzer buzzer(bsp_pwm_buzzer);
buzzer.beep(2000, 100);   // 2 kHz 响 100 ms
buzzer.tone(1000, 50);    // 持续音，音量 50%
```

---

## 5.5 screen/ — 显示屏（`screen/iic_oled`）

**I²C OLED，SSD1306 控制器；只支持 128×64（0.96 寸单色模块，地址 0x3C，部分模块 0x3D）。**
128×32 / 64×48 等变体不支持：初始化序列里 `0xA8/0x3F`（1/64 duty）、`0xD3/0x00`、
8 页刷新、16 列 × 4 行字符网格都是写死的。

```cpp
// 实例定义在 board_cfg.cpp（含 1152 B 显存），board_init() 里已尝试 init，失败静默继续
IicOled oled;                                   // board_cfg.hpp 里 extern
extern IicOled oled;

// 使用（建议 5 Hz，单帧阻塞约 24~26 ms）
if (oled.is_ready()) {
  oled.set_font_flip(IicOled::FontFlip::V);     // 字形与面板方向不一致时修这里
  oled.clear();                                 // 只清显存
  oled.show_string(0, 0, "M1  12.3");           // 16 列 × 4 行，8×16 字模
  (void)oled.refresh();                         // 整屏上屏，返回是否全部成功
}
```

- 依赖：`HAL_I2C_MODULE_ENABLED`；本类**不经 BspI2c**，直接调 `HAL_I2C_Master_Transmit`，
  使用前宿主必须已 `MX_I2Cx_Init()`。
- 刷新是**阻塞**的：一帧约 1080 B，400 kHz 下 24~26 ms → 建议 ≤ 5 Hz，放在最低优先级任务里。
- 命令/数据发送失败会 `HAL_I2C_DeInit + HAL_I2C_Init` 后重试一次（总线错误可自恢复；
  从机一直拉低 SDA 时无效，那需要 GPIO 手动打时钟）。
- `init()` 失败时内部解绑（`is_ready() == false`），宿主可据此低频重试。
- 显存 `_gram[144][8]`（列寻址，实际只用 0~127 列 / 0~7 页），`set_pixel()` 越界会自动丢弃。
- 方向不对用 `init(..., Rotation::ROT_180/MIRROR_X/MIRROR_Y)`；单个字形反了用 `set_font_flip()`。
- 字模 `font_8x16[95][16]` 在 `fort.h`（ASCII 32~126）。

---

## 5.6 screen/ — DM-MC02 LCD（`screen/dm_lcd`）

**DM-MC02 板载 ST7789 240×280 SPI LCD + LCD 扩展口五向按键 ADC 的设备驱动（仅 STM32H7）。**
只提供显示绘图接口和按键状态（`update_key()` / `key_state()`），不包含箭头页面、测试或性能统计等上层逻辑。
显示方向在**实例化时由 `Config::rotation` 传入**（不在宏里写死），也支持运行时 `set_rotation()` 切换。

### 硬件资源与引脚（必须按此配置）

| 资源 | 配置 / 引脚 | 说明 |
| --- | --- | --- |
| LCD SPI | **SPI1**，Master，Mode 3，34.375 MHz，**`2LINES_TXONLY`** | 只发不收；`Master Keep IO State = Enable` |
| LCD 引脚 | SCK=PB3、MOSI=PD7、CS=PE15、DC=PD10、RES=PB11、BLK=PB10 | MISO=PB4 未使用；CS/DC/RES/BLK 由 `Config` 传入 `BspGpio::Config` |
| LCD DMA | **必须 DMA**：SPI1_TX → **DMA1_Stream0**（Normal、Byte、MemInc） | 开 `DMA1_Stream0_IRQn` 与 `SPI1_IRQn`，优先级 ≥ 5；`init()` 会拒绝未开 DMA 或非 `tx_only` 的 `BspSpi` |
| DMA 内存 | `bsp_spi1` 与 `DmLcd` 实例都放 **`.dma_buffer`** | `DmLcd::_buf[1024]` 作为刷屏缓冲，AXI SRAM 零拷贝 DMA |
| 五向键 ADC | **PA5 = ADC1_INP19**（12-bit、单端、软件触发、单次转换） | CubeMX 开 ADC1 Channel 19、PA5 Analog；`init()` 检查 12-bit 并运行时覆盖采样时间 **810.5 cycles** + 偏移校准；ADC2 不需要 |
| 按键参数 | 16 次平均、连续 2 次一致去抖 | 实测码值：无 4090 / 右 3280 / 左 2465 / 上 1640 / 上右 1492 / 上左 1300 / 下 820 / 下右 782 / 下左 721 / 中 0，阈值可在 `KeyConfig` 调 |

**显示方向（横竖 × 2）**：

| `DmLcd::Rotation` | 分辨率 | MADCTL | GRAM 偏移 |
| --- | --- | --- | --- |
| `PORTRAIT` | 240×280 | `0xC0` | y+20 |
| `LANDSCAPE_CCW` | 280×240 | `0x60` | x+20（画面逆时针 90°） |
| `PORTRAIT_180` | 240×280 | `0x00` | y+20 |
| `LANDSCAPE_CW` | 280×240 | `0xA0` | x+20（画面顺时针 90°） |

```cpp
// board_cfg.cpp：方向在实例化时填，不在宏里定死；DmLcd 与 bsp_spi1 都要放 .dma_buffer
inline ICBSP_DMA_BUFFER(bsp_spi1) BspSpi bsp_spi1({.hspi = &hspi1, .use_dma = true, .dma_threshold = 16U, .tx_only = true});

ICBSP_DMA_BUFFER(lcd) DmLcd lcd(bsp_spi1, {
  .cs       = {LCD_CS_GPIO_Port, LCD_CS_Pin},   // PE15
  .dc       = {LCD_DC_GPIO_Port, LCD_DC_Pin},   // PD10
  .res      = {LCD_RES_GPIO_Port, LCD_RES_Pin}, // PB11
  .blk      = {LCD_BLK_GPIO_Port, LCD_BLK_Pin}, // PB10
  .rotation = DmLcd::Rotation::LANDSCAPE_CCW,   // 初始方向：实例化时由用户填
  .hadc     = &hadc1,                           // 五向键 ADC：PA5/ADC1_INP19
});

// 任务里（调度器启动后；init 会等 ~260 ms 复位/Sleep Out，不能用 board_init 里的 BASEPRI 场景）
ICBSP_CHECK(lcd.init() == Status::OK);
for (;;) {
  (void)lcd.update_key();     // 采 16 次平均 + 分类 + 2 次去抖，更新 key_state()
  const DmLcd::KeyState &ks = lcd.key_state();
  // 页面由上层（如宿主测试任务）用显示接口自行绘制：
  // lcd.show_string(x, y, DmLcd::key_name(ks.key), ...); lcd.show_int_num(..., ks.raw, 5, ...);
  vTaskDelay(pdMS_TO_TICKS(100));
}
// 运行时切方向（切完调用方按新 width()/height() 重绘）：
// (void)lcd.set_rotation(DmLcd::Rotation::PORTRAIT);
// 绘图接口全部返回 Status：fill / draw_point / draw_line / draw_rectangle / draw_circle /
// show_char / show_string / show_int_num / show_float_num(1) / show_hex_num / show_picture
```

- 依赖：`HAL_SPI_MODULE_ENABLED && HAL_ADC_MODULE_ENABLED && HAL_GPIO_MODULE_ENABLED && ICBSP_SERIES_H7`；非 H7 不编译本类。
- `init()` 可重复调用；失败时 `is_initialized()` 为 false，错误码区分 `NOT_INIT / BAD_ARG / TIMEOUT / IO_ERROR / BUSY`。
- 按键接口：`update_key()` 采样 + 阈值分类 + 去抖；`key_state()` 返回 `{key, raw, min, max, ok}`；
  `key()` 取当前方向/组合键；`key_name()` 给 ASCII 名称；`reset_key_state()` 清空统计。
- 非线程安全；绘图与按键接口只能在任务上下文由一个任务调用。方向切换、引脚和阈值都在 `Config` 里配置，不需要改源码宏。

---

## 6. 默认树里的设备节点（Q6）

挂在总线上的设备各有一个 EventState 节点，在自己的 `init()` 里挂到所用总线的节点下（`get_state()` 读取）：

| 设备 | 挂在 | 记什么 |
| --- | --- | --- |
| `DjiMotor` | CAN 总线节点 | 初始化失败；掉线（Online 由在线变离线）→ `TIMEOUT` |
| `DmMotor` | CAN 总线节点 | 初始化失败；掉线 → `TIMEOUT`；反馈进入故障态 → `IO_ERROR` |
| `DeviceEmmv5GroupT` | UART / CAN 总线节点（按 `Bus` 类型） | 初始化失败；任一台电机掉线 → `TIMEOUT` |
| `DeviceR9dsT` | 串口总线节点 | 初始化失败；掉线 → `TIMEOUT`（判据在设备层：帧超时 + 失联位 + 连续丢帧，见下方约定） |
| `DeviceEt08T` | 串口总线节点 | 同 `DeviceR9dsT` |
| `DeviceWt102T` | 串口总线节点 | 初始化失败；掉线 → `TIMEOUT`（判据 = `Online` 节点） |
| `DeviceBmi088` | SPI 总线节点 | 初始化失败；读帧失败 → 读帧返回的错误码 |

`DeviceMotor`、`DeviceServo`、`DeviceBuzzer` 不在总线上（PWM / 编码器），没有节点。

### 在线判定约定

**`Online` 只负责“计时 + 记账”，判据归设备**。收到一帧有效数据就 `refresh_task()`，由 sys_task 每 10 ms 调 `Online::update()` 推进超时；`is_online()` 只是把结论读出来。

| 判据来源 | 用在哪 | 为什么 |
| --- | --- | --- |
| **只用 `Online` 节点**（默认） | `DeviceWt102T`、`DjiMotor`、`DmMotor`、`DeviceEmmv5GroupT` | 链路一断就不再发字节，“静默超时”就是全部信息 |
| **`Online` + 协议语义位**（例外） | `DeviceR9dsT`、`DeviceEt08T` | 遥控器关机后**接收机仍持续发帧**，只把 flags 的失联 / 丢帧位置 1；只看静默永远判不出离线 |

两条推论：

- 默认只喂 `Online`，**不要把 tick 判定再写一遍**（会得到两份可能不一致的结论）；
- 只能用第二种时，`is_online()` 的语义写清楚（哪几条同时成立），并在头文件里注明为什么不能只用 `Online`。

> 依赖：`Online::update()` 由 sys_task 驱动，`ICBSP_SYS_TASK_ENABLE = 0` 时 `is_online()` 不再变化（构建期已量化提示）。

---

## 7. 常见坑

| 现象 | 原因 |
| --- | --- |
| `DjiMotor::init()` 返回 `BAD_ARG` | 电调 ID 超范围：M3508 / M2006 是 1~8，GM6020 是 1~7（构造时检查） |
| GM6020 橙灯常亮、不转 | 电调在电流模式，却发了电压指令（0x1FF / 0x2FF）；构造时传 `DjiMotorControlMode::CURRENT`（发 0x1FE / 0x2FE） |
| 达妙电机被“别人的帧”带动 | 驱动器只看帧 ID 低 8 位，和 DJI 电机同总线时 `can_id` 撞上了 0x01~0x0B 等（见上） |
| 电机抖动不动 | `DeviceMotor` 的 `encoder_multiplier` 与 CubeMX 编码器模式不匹配（TI12 = 4，TI1 = 2） |
| 电机低速嗡嗡响 | `deadband_cm_s` 太小，静止时的 ±1 计数被 P 放大成占空比抖动 |
| 多电机只动一个 | 同总线两台同 ID（DJI 电调拨码 / 达妙 can_id、master_id） |
| Emm_V5 偶发丢指令 | 多任务共用 485 却没 `lock_bus()` |
| BMI088 读数乱 / 芯片 ID 不对 | `BspSpiDevice` 的 `read_dummy` 配反（加速度计读寄存器多一个空字节 = 1，陀螺仪 = 0），或 CubeMX 没开 `MasterKeepIOState` |
| 波形发不出去 | `get_pid_frame()` 只组帧；要在 App 里调 `bsp_uart1.send()` |
| Emm_V5 不响应 | 地址与驱动器设置不一致，或校验方式和驱动器菜单（Checksum）不一致 |
| Emm_V5 偶发丢回复 | 用「读一次就解析」而不是扫描器，遇到半帧就丢 |
| Emm_V5 位置值跳变 | `PositionScanner` 的 `addr` 传错，把别的电机回复当成自己的 |
| Emm_V5 多任务抢 485 | 扫描器状态被两个任务共享；应在 `DeviceEmmv5GroupT` 上 `lock_bus()` |
| Emm_V5 CAN 收不到应答 | 确认 `ICBSP_CAN_RX_ENABLE = 1`、`init()` 在 `system_start()` 前、驱动器通讯端口切到 CAN 且速率/地址/校验方式与 `Config` 一致；CAN 帧必须是扩展帧 |
