/**
 * @file device_emmv5_group.hpp
 * @author Rh
 * @brief EmmV5 多电机组（UART / CAN 共用接口 + MMCL 多机命令）
 * @version 1.3
 * @date 2027-01-02
 *
 * @copyright Copyright (c) 2026
 *
 * @note 一个实例 = 一路总线（`BspUartT<...>` 或 `BspCanT<...>`）+ 若干个电机地址：
 *       按地址分发应答、把多条子命令攒成 MMCL 总帧一次发出、汇总到位位图 / 位置 / 状态、
 *       维护每台电机的在线节点。用法、扫描器与总线锁约束见 docs/code/device.md 的
 *       DeviceEmmv5GroupT 一节；MMCL 容量见下面 MULTI_BUFFER_SIZE / 子命令上限的注释。
 *
 * @note **UART 模式**：外部任务周期调用 update() 从串口流取字节并分发给扫描器；
 *       **CAN 模式**：init() 在系统启动前为每个电机地址向 CanRxNodeT 注册 1 个扩展帧节点
 *       `(addr << 8) | 0`；应答在 can_rx_task 回调中按单包解析，update() 不再读总线，
 *       只返回累计的到位位图。当前命令范围所有应答都是单包，不需要多包重组。
 *
 * @note **本类不创建任务**：UART 字节搬运靠外部任务周期调 `update()`（建议 10 ms），
 *       与 `bsp_can` / `device_r9ds` / `dji_motor` 保持一致。
 *
 * @warning UART：同一路串口只允许一个任务调 `update()`（接收缓冲区只有一个消费者）；
 *          CAN：init() 必须在 system_start() 之前调用（CanRxNode 在运行态冻结注册），
 *          且需要 `ICBSP_CAN_RX_ENABLE = 1`，CAN 使用经典 CAN 扩展帧（ID=(addr<<8)|packet）。
 *          发送接口自带总线锁，多步 MMCL 事务用 `lock_bus()` / `unlock_bus()` 包住。
 *
 * @warning **独立命令之间的间隔/粘包由应用层负责（本类不自动延时、不等待 ACK）**：
 *          - 说明书 3.5 明确要求每条命令发送完后延时几毫秒，防止命令粘包失效；官方快速位置
 *            例程在 `Set_QPos_Params` 与 `QPos_Control` 之间也使用 10 ms 延时（CAN 1 MHz 下同样）。
 *          - 本类每个发送接口只把“这一条命令”的字节/包放进 UART 流缓冲或 CAN 发送队列，
 *            `send()`/各控制接口返回 `Status::OK` 只代表已入队，不代表驱动器已经处理完；
 *            `lock_bus()` 只保证多条命令之间的发送顺序，不会自动插入命令间隔。
 *          - 容易粘包的关键顺序（应用层必须处理）：
 *            1) `set_quick_position_params()` → `set_quick_position()`（先设参数再发位置）；
 *            2) `origin_modify_params()` / `origin_modify_collision_angle()` → `enable()` →
 *               `origin_trigger_return()`（配置回零参数/角度后触发）；
 *            3) 其他连续两条独立控制命令或“发命令后立刻读参数”的组合。
 *          - 推荐做法（二选一）：
 *            a) 两条独立命令之间 `vTaskDelay(pdMS_TO_TICKS(5~10))`（官方例程用 10 ms，最稳妥）；
 *            b) 需要确认时，在发送下一条前用 `take_reply()` 等到对应的 ACK(0x02) 且不是
 *               E2/EE，并给等待设置超时（默认 Response=Receive 会返回 ACK）。
 *          - 多条子命令需要一次性下发时请使用 MMCL：`queue_*()` 攒子命令 → `multi_send()`
 *            整帧发出；MMCL 总帧内部不能再插延时，应一次发完。多电机同步标志 snF 固定为 0，
 *            本工程不做多电机同步触发（只用 MMCL）。
 */

#ifndef __DEVICE_EMMV5_GROUP_HPP__
#define __DEVICE_EMMV5_GROUP_HPP__

#include "bsp/bsp_series.hpp" // IWYU pragma: keep（HAL 模块开关 / 系列桥接）
#include "FreeRTOS.h"         // IWYU pragma: keep
#include "service/system/config_check.hpp" // 宿主配置（经检查，提供 ICBSP_CAN_RX_ENABLE）

// 依赖：UART 需要 HAL_UART_MODULE_ENABLED；CAN 需要 H7 FDCAN + ICBSP_CAN_RX_ENABLE（CanRxNodeT 分发）
#if defined(HAL_UART_MODULE_ENABLED) || (defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE)

#  include "device/motor/emmv5_protocol.hpp"
#  include "service/monitor/online_check.hpp"
#  include "service/system/state_tree.hpp" // bus_state()：默认树的总线节点
#  include "service/system/status.hpp"
#  include "service/system/system.hpp" // sys_state

#  include "semphr.h"         // IWYU pragma: keep（总线互斥锁）
#  include "stream_buffer.h"  // CAN receive_raw 捕获流缓冲
#  include "task.h"           // xTaskGetTickCount / vTaskDelay

#  include <stddef.h>
#  include <stdint.h>
#  include <string.h> // memcpy

#  ifdef HAL_UART_MODULE_ENABLED
#    include "bsp/bsp_uart.hpp"
#  endif

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
#    include "bsp/bsp_can.hpp"
#    include "service/comm/can_rx_node.hpp"
#  endif


namespace emmv5
{
/* ==================== 总线类型识别 ==================== */

/**
 * @brief 判断模板参数 Bus 是否为 BspUartT 实例类型
 * @note 默认 false；只有在 HAL_UART_MODULE_ENABLED 时才特化，UART 未开启时不会误判。
 */
template <typename T>
struct IsUartBus
{
  static constexpr bool value = false; ///< 不是串口实例
};

/**
 * @brief 判断模板参数 Bus 是否为 BspCanT 实例类型
 * @note 默认 false；只有在 H7 FDCAN 且 ICBSP_CAN_RX_ENABLE 时才特化（CanRxNodeT 仅此时可用）。
 */
template <typename T>
struct IsCanBus
{
  static constexpr bool value = false; ///< 不是 CAN 实例
};

#  ifdef HAL_UART_MODULE_ENABLED
template <typename Transport, size_t RX_SIZE, size_t TX_SIZE>
struct IsUartBus<BspUartT<Transport, RX_SIZE, TX_SIZE>>
{
  static constexpr bool value = true; ///< BspUartT 实例
};
#  endif

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
template <size_t RX_DEPTH, size_t TX_DEPTH>
struct IsCanBus<BspCanT<RX_DEPTH, TX_DEPTH>>
{
  static constexpr bool value = true; ///< BspCanT 实例
};
#  endif

///< CAN MMCL 子命令缓冲上限（字节）：对照官方 Emm_V5 例程 MMCL_LEN = 512
constexpr size_t CAN_MMCL_BUFFER_SIZE = 512U;

///< 每台电机的 4 字节状态应答队列深度（ACK/错误/动作完成，先进先出）
constexpr size_t REPLY_QUEUE_DEPTH = 8U;

///< feed_rx 单块解析状态应答的临时数组容量（UART 16 字节最多 4 条，留余量）
constexpr size_t REPLY_BATCH_MAX = 8U;

/**
 * @brief 按总线类型取 MMCL 总帧缓冲大小
 * @tparam B 总线类型（BspUartT 或 BspCanT）
 * @return UART 跟随 BspUartT::TX_CAPACITY（保持旧行为）；CAN 固定 512 字节
 */
template <typename B>
constexpr size_t multi_buffer_size()
{
  if constexpr (IsCanBus<B>::value)
  {
    return CAN_MMCL_BUFFER_SIZE;
  }
  else
  {
    return B::TX_CAPACITY;
  }
}

/**
 * @brief 毫秒转 FreeRTOS tick（portMAX_DELAY 原样保留，避免 pdMS_TO_TICKS 溢出）
 * @param ms 毫秒数或 portMAX_DELAY
 * @return 对应 tick 数
 */
inline TickType_t ms_to_ticks(uint32_t ms)
{
  return (ms == portMAX_DELAY) ? portMAX_DELAY : pdMS_TO_TICKS(ms);
}
} // namespace emmv5

/* ==================== */


/**
 * @brief 单总线（UART / CAN）多电机组
 *
 * @tparam Bus `BspUartT<...>` 或 `BspCanT<...>` 的实例类型（如 `decltype(bsp_uart2)` / `decltype(bsp_can1)`）
 * @note 地址表在构造时一次定完，运行期不增删；地址重复或为 0 时 init() 返回 BAD_ARG。
 * @note 未 init() 时所有发送接口返回 NOT_INIT，update() 返回 0。
 * @note CAN 模式每台电机注册 1 个精确匹配 `(addr<<8)|0` 的扩展帧节点，DLC 掩码接受 0~8 任意长度；
 *       所有当前命令应答均为单包（Packet 恒为 0）。CAN 发送方向的长命令由协议层自动拆成多包。
 */
template <typename Bus>
class DeviceEmmv5GroupT
{
private:
  /* ==================== 内部常量 ==================== */

  ///< 是否启用 CAN（编译期按 Bus 类型分派）
  static constexpr bool IS_CAN = emmv5::IsCanBus<Bus>::value;

  ///< 是否启用 UART（编译期按 Bus 类型分派）
  static constexpr bool IS_UART = emmv5::IsUartBus<Bus>::value;

  ///< MMCL 总帧缓冲大小：UART 跟随 BspUartT::TX_CAPACITY，CAN 固定 512 字节
  static constexpr size_t   MULTI_BUFFER_SIZE = emmv5::multi_buffer_size<Bus>();
  static constexpr size_t   MAX_MOTORS        = 8U;   ///< 组内最大电机数
  static constexpr uint16_t ONLINE_TIMEOUT_MS = 100U; ///< 超过 100 ms 无有效应答判离线

  ///< 单帧入队等待上限：921600 下 13 B ≈ 0.14 ms，20 ms 足够；缓冲卡死时返回 TIMEOUT，不无限挂住调用任务
  static constexpr uint32_t TX_TIMEOUT_MS = 20U;

  ///< CAN receive_raw() 捕获流缓冲大小（字节）：至少能放下若干条 9 字节以内的逻辑应答帧
  static constexpr size_t CAN_RAW_STREAM_SIZE = 64U;

  static_assert(IS_CAN || IS_UART, "DeviceEmmv5GroupT：Bus 必须是 BspUartT 或 BspCanT 实例类型");
  static_assert(MULTI_BUFFER_SIZE > emmv5::MULTI_OVERHEAD + 13U, "DeviceEmmv5GroupT：总线发送缓冲太小，放不下一条 MMCL 总帧");

  ///< MMCL 子命令总字节上限：整帧不能超过总帧缓冲大小
  static constexpr size_t MULTI_PAYLOAD_MAX = MULTI_BUFFER_SIZE - emmv5::MULTI_OVERHEAD;

  /* ==================== */
public:
  /* ==================== 类型与配置 ==================== */

  /**
   * @brief 组配置
   *
   * @note 聚合体：推荐用指定初始化器写字，例如
   *       UART：`{.bus = bsp_uart2, .addr = {1, 2, 3}}`
   *       CAN ：`{.bus = bsp_can1, .addr = {1, 2, 3}}`
   *       也兼容位置写法 `{bsp_uart2, {1, 2}}`。
   * @note 地址表以 **0 结尾**（0 不是合法地址，合法范围 1~255）：前导非 0 项就是组内电机，
   *       遇到第一个 0 即结束，因此**不能把 0 夹在中间**（`{1, 0, 3}` 只会识别出 1 台）。
   */
  struct Config
  {
    Bus             &bus;                                         ///< 总线实例引用（BspUartT 或 BspCanT，不拥有）
    uint8_t         addr[MAX_MOTORS] = {};                        ///< 地址表（1~255，0 = 结尾）
    emmv5::Checksum checksum         = emmv5::Checksum::FIXED_6B; ///< 校验方式，必须和驱动器菜单 Checksum 一致（CAN/串口共用逻辑帧校验；XOR 未实测，见 emmv5_protocol.hpp）
  };

  /* ==================== */
  /* ==================== 构造与析构 ==================== */

  /**
   * @brief 构造函数
   * @param cfg 组配置
   * @note 只做赋值；地址校验在 init() 里做。
   */
  explicit DeviceEmmv5GroupT(const Config &cfg);

  /** @brief 释放总线锁；各电机的 Online 节点随成员析构自动注销 */
  ~DeviceEmmv5GroupT();

  // 内部有接收窗口与 MMCL 缓冲，复制会让两份状态互相打架
  DeviceEmmv5GroupT(const DeviceEmmv5GroupT &)            = delete;
  DeviceEmmv5GroupT &operator=(const DeviceEmmv5GroupT &) = delete;
  DeviceEmmv5GroupT(DeviceEmmv5GroupT &&)                 = delete;
  DeviceEmmv5GroupT &operator=(DeviceEmmv5GroupT &&)      = delete;

  /* ==================== */
  /* ==================== 生命周期与查询 ==================== */

  /**
   * @brief 校验地址表、复位接收状态，创建总线锁（CAN 模式还会注册接收节点与原始捕获流缓冲）
   * @return OK=可用；BAD_ARG=地址表为空、超过 MAX_MOTORS、地址为 0 或地址重复；
   *         FULL=锁/流缓冲创建失败或 CAN 接收节点名额不足（CanRxNodeT 已记录初始化错误）
   * @note 幂等：重复 init 不会重复创建任务；CAN 模式下已注册的节点会复用。
   * @warning 应在调度器启动前调用；运行期重复 init() 会复位扫描器，可能丢掉正在接收的半帧；
   *          CAN 模式运行态之后注册节点会被 CanRxNode 拒绝（冻结）。
   */
  Status init();

  ///< 是否已成功 init
  bool is_ready() const
  {
    return _ready;
  }

  ///< 组内电机数（未 init 时返回 0）
  size_t get_count() const
  {
    return _ready ? _count : 0U;
  }

  /* ==================== */
  /* ==================== 总线锁 ==================== */

  /**
   * @brief 占用总线（递归锁）
   * @param timeout_ms 最长等待时间
   * @return OK=已持有；NOT_INIT=未 init；TIMEOUT=超时
   *
   * @note UART：RS485 是半双工，同一时刻只允许一个“会发字节的操作”在总线上。
   *       CAN：多包命令逐包发送、MMCL 组帧/发送也需要组内串行，避免两个任务交错同一台电机的包序号。
   *       所有发送接口内部都会自己取这把锁，所以单帧命令不需要手动加锁；
   *       只有“多条子命令拼一帧”“发完命令再等应答”这类**多步事务**需要手动包。
   * @note 递归锁：同一任务可以重复 lock_bus 而不自锁，但必须 unlock 同样次数。
   */
  Status lock_bus(uint32_t timeout_ms = 200U);

  ///< 释放总线（与 lock_bus 成对，必须同任务）
  void unlock_bus();

  /* ==================== */
  /* ==================== 直接命令 ==================== */

  ///< 使能/关闭某个电机
  Status enable(uint8_t addr, bool on);

  ///< 速度模式（rpm 0~3000，accel 0~255）
  Status set_velocity(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel);

  ///< 位置模式（pulses 为 0~0xFFFFFFFF 脉冲幅值，方向由 dir 给出；不要传负数；mode 支持 0/1/2）
  Status set_position(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel, uint32_t pulses, emmv5::PositionMode mode);

  ///< 取最近一次 MMCL 总帧的字节（调试用；返回内部缓冲指针，调用方自行保证不并发修改）
  const uint8_t *get_last_multi_frame(size_t &len) const;

  ///< 加锁拷贝最近一次 MMCL 总帧到 out（返回拷贝字节数；调试/对账用）
  size_t copy_last_multi_frame(uint8_t *out, size_t capacity) const;

  ///< 设置快速位置模式的运动参数
  Status set_quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, emmv5::PositionMode mode);

  ///< 快速位置控制（FC：有符号 int32_t 脉冲数，没有方向字节，正负号决定方向）
  Status set_quick_position(uint8_t addr, int32_t pulses);

  ///< 立即停止某个电机
  Status stop(uint8_t addr);

  ///< 广播立即停止（地址 0）
  Status stop_all();

  ///< 将某个电机当前位置清零
  Status zero_position(uint8_t addr);

  ///< 解除某个电机的堵转保护
  Status clear_protection(uint8_t addr);

  ///< 重启电机（Y42，08 97）
  Status reset_motor(uint8_t addr);

  ///< 修改开环/闭环控制模式（0=开环 1=闭环 FOC；说明书 5.6.7 只允许 0/1）
  Status set_control_mode(uint8_t addr, bool store, uint8_t mode);

  /* ==================== */
  /* ==================== 原点回零 ==================== */

  /**
   * @brief 设置单圈回零的零点位置（93 88 svF 6B；仅用于 Nearest / Directional 单圈模式）
   * @param addr  电机地址
   * @param store true=写入 flash 掉电保存
   * @note 按说明书 3.2.2：先 enable(addr,false) 关闭使能，人工把电机轴转到目标零点位置，
   *       再发本命令；库不会自动关闭使能或转动电机。
   */
  Status origin_set_zero(uint8_t addr, bool store);

  /**
   * @brief 触发回零（9A o_mode 00 6B）
   * @param addr 电机地址
   * @param mode 回零模式（00~04，见说明书 5.4.2；05 只允许用于修改参数）
   * @return OK=已发送；BAD_ARG=模式非法；其余为总线发送错误
   *
   * @note 同步标志 snF 固定写 0，不支持多电机同步触发；多机命令走 MMCL（queue_* + multi_send）。
   * @note 模式 LimitSwitch（3）需要先在驱动器菜单/上位机配置限位引脚复用并接好限位开关：
   *       P_Pul=pLR_ESI（En/Stp）或 P_Serial=uLR_ESI（R/A/H、T/B/L）；库当前没有 42/48 配置命令。
   */
  Status origin_trigger_return(uint8_t addr, emmv5::OriginMode mode);

  ///< 强制中断并退出回零
  Status origin_interrupt(uint8_t addr);

  /**
   * @brief 修改回零参数（4C AE；整块覆盖写，未提供的字段也会被本次参数覆盖）
   * @param addr             电机地址
   * @param store            是否存 flash（调参时可先 false，确认成功后 true）
   * @param mode             回零模式（00~05，见说明书 5.4.6）
   * @param dir              回零方向
   * @param rpm              回零速度（0~3000 RPM）
   * @param timeout_ms       回零超时（ms，必须 > 0；需大于实际行程时间）
   * @param stall_rpm        碰撞检测转速（0~3000 RPM）
   * @param stall_current_ma 碰撞检测电流（1~5000 mA，说明书范围 0x1388；按实测相电流设定）
   * @param stall_time_ms    碰撞检测时间（ms，必须 > 0）
   * @param power_on_trigger 上电自动触发回零
   * @return OK=已发送；BAD_ARG=参数超出范围（mode/dir/rpm/stall_rpm/timeout/stall_current/stall_time）；
   *         其余为总线发送错误。注意：驱动器是否接受看 take_reply() 里的 02/E2/EE。
   */
  Status origin_modify_params(uint8_t addr, bool store, emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger);

  ///< 读取碰撞回零返回角度（X42S/Y42，3F；应答由 ParamScanner 解析到 EmmV5Data::collision_angle_0p1deg，用 take_data() 取走）
  Status origin_read_collision_angle(uint8_t addr);

  ///< 修改碰撞回零返回角度（X42S/Y42，5C AC；angle 单位 0.1°：0=按电流回落返回，非 0 需在 20~500（2.0°~50.0°））
  Status origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg);

  /**
   * @brief 读取一次系统参数（18 项参数码都可发）
   * @note 应答由 update()/CAN 回调喂给扫描器：ParamScanner 会按功能码自动解析进
   *       EmmV5Data（take_data() 取走）；0x36 位置与 0x3A 状态另有 take_position()/take_status()；
   *       0x3F 碰撞返回角度解析到 collision_angle_0p1deg。0x22 已删除，不再支持回读整块回零参数。
   */
  Status read(uint8_t addr, emmv5::SystemParam param);

  ///< 请求一次 0x36 实时位置
  Status request_position(uint8_t addr);

  ///< 请求一次 0x3A 状态标志
  Status request_status(uint8_t addr);

  /* ==================== */
  /* ==================== MMCL 多机命令 ==================== */

  ///< 清空 MMCL 缓冲
  void multi_clear();

  /**
   * @brief 把 MMCL 缓冲封成一帧并发送
   * @param target 总帧地址，默认广播 0
   * @return OK=已发送并清空缓冲；NOT_INIT=未 init；BAD_ARG=组帧失败；
   *         TIMEOUT/IO_ERROR=发送失败（缓冲同样清空，避免重发“半帧 + 完整帧”）
   *
   * @note 缓冲为空时直接返回 OK，不占用总线。
   * @note CAN 模式按长命令分包规则逐包发送（总帧地址 0 时扩展帧 ID 为 0x0000、0x0001…）。
   */
  Status multi_send(uint8_t target = emmv5::BROADCAST);

  ///< 追加「使能」子命令
  Status queue_enable(uint8_t addr, bool on);

  ///< 追加「速度模式」子命令
  Status queue_velocity(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel);

  ///< 追加「位置模式」子命令（pulses 为脉冲幅值，方向由 dir 给出）
  Status queue_position(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel, uint32_t pulses, emmv5::PositionMode mode);

  ///< 追加「快速位置参数」子命令
  Status queue_quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, emmv5::PositionMode mode);

  ///< 追加「快速位置」子命令
  Status queue_quick_position(uint8_t addr, int32_t pulses);

  ///< 追加「立即停止」子命令
  Status queue_stop(uint8_t addr);

  ///< 追加「当前位置清零」子命令
  Status queue_zero_position(uint8_t addr);

  ///< 追加「解除堵转保护」子命令
  Status queue_clear_protection(uint8_t addr);

  ///< 追加「重启电机（Y42）」子命令
  Status queue_reset_motor(uint8_t addr);

  ///< 追加「读取系统参数」子命令
  Status queue_read(uint8_t addr, emmv5::SystemParam param);

  ///< 追加「设置单圈零点」子命令
  Status queue_origin_set_zero(uint8_t addr, bool store);

  ///< 追加「触发回零」子命令（snF 固定 0；MMCL 总帧用 multi_send() 发）
  Status queue_origin_trigger_return(uint8_t addr, emmv5::OriginMode mode);

  ///< 追加「中断回零」子命令
  Status queue_origin_interrupt(uint8_t addr);

  ///< 追加「修改回零参数」子命令
  Status queue_origin_modify_params(uint8_t addr, bool store, emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger);

  ///< 追加「读取碰撞回零返回角度」子命令
  Status queue_origin_read_collision_angle(uint8_t addr);

  ///< 追加「修改碰撞回零返回角度」子命令
  Status queue_origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg);

  /* ==================== */
  /* ==================== 接收 ==================== */

  /**
   * @brief 取走累计的到位位图并清零
   * @return bit i = 下标 i 的电机自上次取走后至少到位过一次
   *
   * @note 到位通知（`addr FD/FC/FB 9F 6B`）仅在驱动器“控制命令应答”设为
   *       Reached/Both/Other 时主动返回；默认 Receive 只回 ACK 02，此时本函数/update()
   *       不会置位。默认设置下请用 read(CurrentPosition) + take_data()/take_position()
   *       判断位置，或先用面板/上位机把 Response 改成 Reached/Both/Other（库无 42/48 配置命令）。
   */
  uint32_t take_in_position();

  /**
   * @brief 查询某个电机是否累计到位（不清零）
   * @param index 下标（0 ~ count()-1，顺序与 Config 里的地址表一致）
   * @return true=自上次 take_in_position() 后至少到位过一次
   * @note 默认 Response=Receive 时不产生到位通知，详见 take_in_position() 说明。
   */
  bool is_in_position(size_t index) const;

  /**
   * @brief 取走某台电机最近一次 0x36 位置
   * @param addr 电机地址
   * @param out  位置，单位 counts（编码器一圈的计数，带符号）
   * @return true=有新数据；false=没有新数据或地址不在组内
   *
   * @note 读后清有效标志；数值与标志在短临界区内一起拷贝，允许在其他任务调用。
   */
  bool take_position(uint8_t addr, int32_t &out);

  /**
   * @brief 取走某台电机最近一次 0x3A 状态字节
   * @param addr 电机地址
   * @param out  状态字节（位定义见说明书 6.3.4）
   * @return true=有新数据；false=没有新数据或地址不在组内
   */
  bool take_status(uint8_t addr, uint8_t &out);

  /**
   * @brief 取走某台电机最近解析出的系统参数快照（读后清标志）
   * @param addr 电机地址
   * @param out  解析结果（EmmV5Data：位置/速度/电压/电流/温度/状态/回零/碰撞角度/引脚等）
   * @return true=自上次 take_data() 后有新的参数应答；false=无新数据或地址不在组内
   *
   * @note 自动解析由 ParamScanner 完成，支持的应答格式见 emmv5_protocol.hpp；
   *       0x3F 碰撞返回角度也会解析到 collision_angle_0p1deg。
   * @note origin_flag 初始为 0，不能只看 (flag & 0x0C)==0 判成功；需确认收到过新的
   *       0x3B 应答且 emmv5::origin_ready(flag) 为 true。
   */
  bool take_data(uint8_t addr, EmmV5Data &out);

  /**
   * @brief 取走某台电机的一条 4 字节状态应答（ACK / 错误 / 动作完成，先进先出）
   * @param addr 电机地址
   * @param out  应答（emmv5::Reply{code, status}，status 取值见 emmv5::ReplyStatus）
   * @return true=取到一条；false=队列为空或地址不在组内
   *
   * @note 识别 02(ACK)/12(已在零点)/22(已在限位)/E2(参数或条件错误)/EE(格式错误)/
   *       9E(回零失败)/9F(动作完成)，包括 `9A 9F` 与 `9A 9E`；
   *       0x3A/0x3B/0x3D 的 4 字节正常数据帧不进入此队列。
   * @note 每台电机队列深度 emmv5::REPLY_QUEUE_DEPTH（8 条）；满了会丢弃新应答。
   */
  bool take_reply(uint8_t addr, emmv5::Reply &out);

  /**
   * @brief 取走某台电机最近一次碰撞回零完成/失败事件
   * @param addr      电机地址
   * @param succeeded true=收到 `9A 9F`（回零完成）；false=收到 `9A 9E`（回零失败）
   * @return true=有新事件；false=无事件或地址不在组内
   *
   * @note 驱动器默认“控制命令应答”= Receive，只返回 ACK(02)，不会主动发 9A 9F/9E；
   *       需要面板/上位机把 Response 改为 Reached/Both/Other（库无 42/48 配置命令）。
   *       未改 Response 时请轮询 0x3B 回零状态标志（read(OriginFlag) + take_data +
   *       emmv5::origin_state）；触发时已在零点/限位会返回 12/22，可用 take_reply() 查看。
   * @note 事件读后清；若中间来了多个事件只保留最新一个。
   */
  bool take_homing_result(uint8_t addr, bool &succeeded);

  /**
   * @brief 某台电机最近 100 ms 内是否收到过有效应答
   * @param addr 电机地址
   * @return true=在线；false=超时或地址不在组内
   *
   * @note 计时由 sys_task 里的 Online::update() 推进；查询周期应小于 100 ms。
   */
  bool is_online(uint8_t addr) const;

  /**
   * @brief 本组在 EventState 默认树里的节点（第三层，挂在所用总线的总线节点下）
   * @return `is_running()` = init() 成功；`get_error_bits()` 里的 TIMEOUT = 有电机掉过线（粘滞）
   */
  const EventState &get_state() const { return _state; }

  /**
   * @brief 读取并分发总线应答（UART 从串口流读字节；CAN 取走回调累计的到位位图）
   * @param timeout_ms UART：首块等待时间（0 = 非阻塞，N = 最多等 N ms）；CAN 不使用该参数
   * @return 本次命中的电机位图：bit i = 下标 i 的电机收到到位帧
   *
   * @note UART：**必须由外部任务周期调用**，且整个组只允许一个任务调（接收缓冲区只能有一个消费者）；
   *       只有**第一块**用 timeout_ms 等，后续块一律 0，把已到的字节一次排空。
   * @note CAN：应答在 can_rx_task 的接收回调里实时解析，不需要靠 update() 搬字节；
   *       外部仍可按相同周期调用 update() 取走到位位图，避免位图无限累计；不调用 update()
   *       时 take_in_position() 等接口仍能正常取数。
   * @note 与 receive_raw() 通过内部接收互斥量串行：若另一任务正在 receive_raw()，
   *       本次 update() 直接返回 0（不阻塞/不抢字节）。
   */
  uint32_t update(uint32_t timeout_ms = 0U);

  /**
   * @brief 读取原始应答字节（不喂扫描器；用于读取碰撞角度 0x3F 或自定义应答）
   * @param buffer     接收缓冲
   * @param size       缓冲大小（> 0）
   * @param received   实际读到字节数（可 nullptr）
   * @param timeout_ms 等待超时（ms）
   * @return OK=读到数据；NOT_INIT=未 init；BAD_ARG=buffer 为空或 size 为 0；TIMEOUT=超时
   *
   * @note UART：直接从串口接收流缓冲区读原始字节。
   *       CAN：进入原始捕获模式，回调把每个单包应答还原成逻辑帧 `[addr, code, payload..., checksum]`
   *       写入内部流缓冲，再按字节读出（与 UART 的协议字节含义一致；读 0x3F 等整帧时
   *       buffer 要至少能放下一帧，当前最长 9 字节）。捕获期间 CAN 回调不喂扫描器。
   * @warning 与 update() 共用接收互斥量：同一时刻只允许一个消费者，读到的数据不会交给扫描器，
   *          需要上层自行解析；读完后捕获模式自动退出。
   * @warning 与普通参数读取一样是低层逃生口：非必要优先用 take_data()。
   */
  Status receive_raw(uint8_t *buffer, size_t size, size_t *received = nullptr, uint32_t timeout_ms = 100U);

  /* ==================== */
private:
  /* ==================== 内部实现 ==================== */

  /**
   * @brief 单个电机的接收状态
   *
   * @note 每个 Motor 自带五个扫描器（到位/位置/状态/系统参数/4 字节状态应答）和一个 Online 节点；
   *       节点在静态构造时自动挂到 Online 链表，在线计时由 sys_task 的 Online::update() 统一推进。
   */
  struct Motor
  {
    Motor() : online(ONLINE_TIMEOUT_MS)
    {
    }

    uint8_t                  addr = 0;               ///< 电机地址
    emmv5::InPositionScanner inpos_scanner;          ///< 到位帧识别
    emmv5::PositionScanner   position_scanner;       ///< 0x36 位置应答
    emmv5::StatusScanner     status_scanner;         ///< 0x3A 状态应答
    emmv5::ParamScanner      param_scanner;          ///< 系统参数应答 -> data
    emmv5::ReplyScanner      reply_scanner;          ///< 4 字节 ACK/错误/动作完成扫描
    Online                   online;                 ///< 在线判定节点
    EmmV5Data                data;                   ///< 最近系统参数解析结果
    bool                     data_valid     = false; ///< data 是否有未被取走的新数据
    bool                     in_position    = false; ///< 累计到位标志
    int32_t                  position       = 0;     ///< 最近一次位置
    uint8_t                  status         = 0;     ///< 最近一次状态
    bool                     position_valid = false; ///< 位置是否未被取走
    bool                     status_valid   = false; ///< 状态是否未被取走
    emmv5::Reply             reply_queue[emmv5::REPLY_QUEUE_DEPTH]; ///< 4 字节状态应答环形队列
    uint8_t                  reply_head      = 0;    ///< 队列头下标（最旧一条）
    uint8_t                  reply_count     = 0;    ///< 队列内有效条数
    bool                     homing_result_valid = false; ///< 是否有未取走的 9A 9F/9E 事件
    bool                     homing_result_ok    = false; ///< 该事件是否成功（9F）
  };

  static constexpr size_t RX_CHUNK_SIZE = 16U; ///< UART：单次从流缓冲区读多少字节
  static constexpr size_t RX_MAX_CHUNKS = 8U;  ///< UART：update() 每次最多读几块

  ///< rpm 合法范围（说明书 5.3.7/5.3.12/5.3.13：0~3000）
  static bool _valid_rpm(uint16_t rpm);

  ///< 方向枚举合法性
  static bool _valid_direction(emmv5::Direction dir);

  ///< 位置模式合法性（Relative / Absolute / RelativeCurrent）
  static bool _valid_position_mode(emmv5::PositionMode mode);

  ///< 回零模式合法性（Nearest / Directional / Collision / LimitSwitch / AbsoluteZero / LastPowerOff）
  static bool _valid_origin_mode(emmv5::OriginMode mode);

  ///< 组合校验：运动参数（方向 + 速度）
  static bool _valid_motion_params(emmv5::Direction dir, uint16_t rpm);

  ///< 组合校验：位置模式参数（方向 + 速度 + 位置模式）
  static bool _valid_position_params(emmv5::Direction dir, uint16_t rpm, emmv5::PositionMode mode);

  ///< 组合校验：快速位置参数（速度 + 位置模式）
  static bool _valid_quick_params(uint16_t rpm, emmv5::PositionMode mode);

  ///< 组合校验：回零修改参数（含 timeout / stall_current / stall_time 范围）
  static bool _valid_origin_modify_params(emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms);

  ///< 碰撞回零返回角度校验（0 或 20~500，单位 0.1°）
  static bool _valid_collision_angle(uint16_t angle_0p1deg);

  ///< 统一发送/入队分派（queue=false 直接发，queue=true 追加到 MMCL 缓冲）
  Status _dispatch(uint8_t addr, const emmv5::Frame &frame, bool queue);

  ///< 发布位置（短临界区）
  void _publish_position(size_t index, int32_t position);

  ///< 发布状态（短临界区）
  void _publish_status(size_t index, uint8_t status);

  ///< 设置累计到位标志（短临界区；CAN 模式同时在同一次临界区里累计 _pending_hits）
  void _publish_in_position(size_t index);

  ///< 地址 → 下标；不在组内返回 _count
  size_t index_of(uint8_t addr) const;

  ///< 地址是否在组内
  bool _is_member(uint8_t addr) const;

  ///< 直接发送一帧（校验未初始化、地址、帧有效性）
  Status _send_for(uint8_t addr, const emmv5::Frame &frame);

  ///< 追加一帧到 MMCL 缓冲（校验未初始化、地址、帧有效性、空间）
  Status _queue_for(uint8_t addr, const emmv5::Frame &frame);

  /**
   * @brief 按当前总线发送一个完整逻辑帧（调用方负责持有 _bus_lock）
   * @param frame 已封口的逻辑帧字节（含地址与校验）
   * @param size  逻辑帧字节数
   * @return OK=已入队/发送；其余为总线返回的错误；CAN 分包超时返回 TIMEOUT
   *
   * @note UART 直接调用 BspUartT::send()；CAN 用 emmv5::can_packet_at() 拆包，
   *       逐包以扩展帧 `(addr<<8)|packet` 调用 BspCanT::send()，队列满/忙时在 TX_TIMEOUT_MS 内重试。
   */
  Status _send_raw(const uint8_t *frame, size_t size);

  ///< 把一块字节分发给组内所有电机（UART 收到的字节块 / CAN 还原后的单帧逻辑字节）
  uint32_t feed_rx(const uint8_t *data, size_t size);

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  /**
   * @brief CanRxNode 回调：解析一台电机的一条 CAN 单包应答
   * @param context 所属 DeviceEmmv5GroupT 实例指针
   * @param rx      接收到的 CAN 帧（扩展帧，ID 低字节为 0）
   * @return 固定返回 OK：属于本节点地址范围的帧都算已认领，避免进入回退缓冲
   *
   * @note 在 can_rx_task 任务上下文执行。原始捕获模式下直接把还原后的逻辑帧写入流缓冲；
   *       否则补回地址字节后喂给组内扫描器，并累计到位位图、刷新 Online。
   */
  static Status _can_rx_callback(void *context, const CanRxMsg &rx);

  ///< 为组内每台电机注册 CAN 接收节点（只在 CAN 模式且系统启动前有效；失败回滚本次注册的节点）
  Status _register_can_nodes();

  ///< 注销组内所有已注册的 CAN 接收节点（运行态冻结后 unregist 会失败，属预期）
  void _unregister_can_nodes();
#  endif

  /* ==================== */
  /* ==================== 成员变量 ==================== */

  Bus   &_bus;               ///< 被驱动的总线实例（BspUartT 或 BspCanT，不拥有）
  Motor  _motor[MAX_MOTORS]; ///< 组内电机状态
  size_t _count = 0;         ///< 组内电机数
  bool   _ready = false;     ///< init() 是否成功

  uint8_t _multi[MULTI_PAYLOAD_MAX + emmv5::MULTI_OVERHEAD] = {}; ///< MMCL 总帧缓冲
  size_t  _multi_payload                                    = 0;  ///< 已装载的子命令字节数

  uint8_t _last_frame[40] = {}; ///< 最近一次发出的 MMCL 逻辑帧（调试；CAN 下为分包前的总帧字节）
  size_t  _last_frame_len = 0;  ///< 其长度

  SemaphoreHandle_t _bus_lock = nullptr; ///< 总线递归锁；init() 创建
  SemaphoreHandle_t _rx_lock  = nullptr; ///< 接收互斥量：update() 与 receive_raw() 互斥

  emmv5::Checksum _checksum = emmv5::Checksum::FIXED_6B; ///< 校验方式（Config::checksum）
  EventState      _state;                                ///< 本组在默认树里的节点（挂在所用总线的总线节点下，Q6）

  uint32_t _pending_hits = 0; ///< CAN 回调累计的到位位图（update() 取走；UART 不使用）
  bool     _raw_active   = false; ///< CAN receive_raw() 捕获模式标志（临界区保护）

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  CanRxNodeT<Bus>     *_rx_node[MAX_MOTORS] = {}; ///< 每台电机 1 个 CAN 接收节点（ID = addr<<8）
  StreamBufferHandle_t _raw_stream         = nullptr; ///< CAN receive_raw() 逻辑帧字节流缓冲
#  endif

  /* ==================== */
};

/* ==================== 成员函数定义（只有头文件：任意 CAN / UART 类型都能实例化，评审 N23） ==================== */


/* ==================== */
/* ==================== 模板实例化 ==================== */


/* ==================== */
/* ==================== 构造与生命周期 ==================== */

/** @brief 只保存总线引用与地址表，地址个数由地址表的 0 结尾推导 */
template <typename Bus>
DeviceEmmv5GroupT<Bus>::DeviceEmmv5GroupT(const Config &cfg) : _bus(cfg.bus), _checksum(cfg.checksum)
{
  // 只把地址表拷进来；重复 / 为 0 的地址交给 init() 拒绝，
  // 总线锁/接收节点也放到 init() 里建（构造函数里不碰 FreeRTOS API）。
  for (size_t i = 0; i < MAX_MOTORS; i++)
  {
    _motor[i].addr = cfg.addr[i];
  }

  // 地址 0 不是合法地址，所以「前导非 0」就是组内电机数；MAX_MOTORS 天然封顶
  _count = 0;
  while (_count < MAX_MOTORS && cfg.addr[_count] != 0U)
  {
    ++_count;
  }
}

/** @brief 校验地址表、复位接收状态与 MMCL 缓冲，创建总线锁与 CAN 接收资源 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::init()
{
  // 默认树第三层（Q6）：节点挂在所用总线的总线节点下（实例不在清单里时挂 sys_state）；重复调用无害
  if (_state.init() == Status::OK)
  {
    EventState *bus = bus_state(&_bus);
    (void)_state.set_parent((bus != nullptr) ? *bus : sys_state);
  }

  if (_count == 0)
  {
    (void)_state.init_error(Status::BAD_ARG);
    return Status::BAD_ARG;
  }

  // 地址必须 1~255 且不能重复，否则分发和到位判断都会串台
  for (size_t i = 0; i < _count; i++)
  {
    if (_motor[i].addr == 0)
    {
      (void)_state.init_error(Status::BAD_ARG);
      return Status::BAD_ARG;
    }

    for (size_t j = 0; j < i; j++)
    {
      if (_motor[j].addr == _motor[i].addr)
      {
        (void)_state.init_error(Status::BAD_ARG);
        return Status::BAD_ARG;
      }
    }
  }

  // 复位接收状态与 MMCL 缓冲（重复 init 与首次 init 行为一致；见 init() 的 warning）
  _multi_payload  = 0;
  _last_frame_len = 0;
  _pending_hits   = 0;
  _raw_active     = false;
  for (size_t i = 0; i < _count; i++)
  {
    _motor[i].inpos_scanner.reset();
    _motor[i].position_scanner.reset();
    _motor[i].status_scanner.reset();
    _motor[i].param_scanner.reset();
    _motor[i].reply_scanner.reset();
    _motor[i].data                = EmmV5Data {};
    _motor[i].data_valid          = false;
    _motor[i].in_position         = false;
    _motor[i].position            = 0;
    _motor[i].status              = 0;
    _motor[i].position_valid      = false;
    _motor[i].status_valid        = false;
    _motor[i].reply_head          = 0;
    _motor[i].reply_count         = 0;
    _motor[i].homing_result_valid = false;
    _motor[i].homing_result_ok    = false;
  }

  // 总线锁 + 接收互斥量：必须在 _ready 置位、第一次发送之前就存在。
  // 递归锁允许同一任务在“组装 MMCL 事务”里再调单帧发送接口而不自锁。
  if (_bus_lock == nullptr)
  {
    _bus_lock = xSemaphoreCreateRecursiveMutex();
  }
  if (_rx_lock == nullptr)
  {
    _rx_lock = xSemaphoreCreateMutex();
  }
  if (_bus_lock == nullptr || _rx_lock == nullptr)
  {
    // 任一个创建失败都回滚，避免留下半初始化资源；下次 init() 可重试
    if (_bus_lock != nullptr)
    {
      vSemaphoreDelete(_bus_lock);
      _bus_lock = nullptr;
    }
    if (_rx_lock != nullptr)
    {
      vSemaphoreDelete(_rx_lock);
      _rx_lock = nullptr;
    }
    (void)_state.init_error(Status::FULL);
    return Status::FULL; // 堆不够
  }

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    // CAN 原始捕获流缓冲（receive_raw 用）+ 每个地址 1 个接收节点（精确 ID=(addr<<8)|0）。
    // 节点必须在 system_start() 前注册；重复 init 时复用已创建的资源。
    if (_raw_stream == nullptr)
    {
      _raw_stream = xStreamBufferCreate(CAN_RAW_STREAM_SIZE, 1U);
    }
    if (_raw_stream == nullptr)
    {
      if (_bus_lock != nullptr)
      {
        vSemaphoreDelete(_bus_lock);
        _bus_lock = nullptr;
      }
      if (_rx_lock != nullptr)
      {
        vSemaphoreDelete(_rx_lock);
        _rx_lock = nullptr;
      }
      (void)_state.init_error(Status::FULL);
      return Status::FULL;
    }

    const Status rs = _register_can_nodes();
    if (rs != Status::OK)
    {
      // 本次注册的节点已在 _register_can_nodes() 里回滚；这里释放本次新建的流缓冲与锁
      if (_raw_stream != nullptr)
      {
        vStreamBufferDelete(_raw_stream);
        _raw_stream = nullptr;
      }
      if (_bus_lock != nullptr)
      {
        vSemaphoreDelete(_bus_lock);
        _bus_lock = nullptr;
      }
      if (_rx_lock != nullptr)
      {
        vSemaphoreDelete(_rx_lock);
        _rx_lock = nullptr;
      }
      (void)_state.init_error(rs);
      return rs;
    }
  }
#  endif

  for (size_t i = 0; i < _count; i++)
  {
    _motor[i].inpos_scanner.set_checksum(_checksum);
    _motor[i].position_scanner.set_checksum(_checksum);
    _motor[i].status_scanner.set_checksum(_checksum);
    _motor[i].param_scanner.set_checksum(_checksum);
    _motor[i].reply_scanner.set_checksum(_checksum);
    _motor[i].online.set_state(&_state); // 任意一台由在线变离线：本组节点记 TIMEOUT
  }
  (void)_state.complete_init();

  _ready = true;

  return Status::OK;
}

/** @brief 注销 CAN 节点、释放流缓冲与总线锁（全局实例不会走到这里，只为测试 / 局部对象不泄漏） */
template <typename Bus>
DeviceEmmv5GroupT<Bus>::~DeviceEmmv5GroupT()
{
#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    _unregister_can_nodes();
  }
  if (_raw_stream != nullptr)
  {
    vStreamBufferDelete(_raw_stream);
    _raw_stream = nullptr;
  }
#  endif
  if (_bus_lock != nullptr)
  {
    vSemaphoreDelete(_bus_lock);
    _bus_lock = nullptr;
  }
  if (_rx_lock != nullptr)
  {
    vSemaphoreDelete(_rx_lock);
    _rx_lock = nullptr;
  }
}

/* ==================== */
/* ==================== 私有查找与发送 ==================== */

/** @brief 地址 → 下标；不在组内返回 _count */
template <typename Bus>
size_t DeviceEmmv5GroupT<Bus>::index_of(uint8_t addr) const
{
  // 约定：找不到返回 _count，调用方一律用 `index >= _count` 判非法。
  for (size_t i = 0; i < _count; i++)
  {
    if (_motor[i].addr == addr)
    {
      return i;
    }
  }

  return _count;
}

/** @brief 地址是否在组内 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_is_member(uint8_t addr) const
{
  return index_of(addr) < _count;
}


/* ==================== */
/* ==================== 总线互斥 ==================== */

/** @brief 取总线锁（递归；timeout_ms = 0 相当于 try-lock） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::lock_bus(uint32_t timeout_ms)
{
  if (!_ready || (_bus_lock == nullptr))
  {
    return Status::NOT_INIT;
  }

  // timeout_ms = 0 相当于 try-lock；递归锁让同一任务可以层层嵌套而不会自锁
  if (xSemaphoreTakeRecursive(_bus_lock, emmv5::ms_to_ticks(timeout_ms)) != pdTRUE) // portMAX_DELAY 原样保留（N33 / N9）
  {
    return Status::TIMEOUT;
  }

  return Status::OK;
}

/** @brief 释放总线锁，必须与 lock_bus() 成对 */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::unlock_bus()
{
  // 与 lock_bus() 成对，必须同任务调用；多给/少给会让递归计数错位
  if (_bus_lock != nullptr)
  {
    (void)xSemaphoreGiveRecursive(_bus_lock);
  }
}

/**
 * @brief 按当前总线发送完整逻辑帧（调用方已持有 _bus_lock）
 * @param frame 已封口的逻辑帧字节（含地址与校验）
 * @param size  逻辑帧字节数
 * @return OK=已入队/发出；BAD_ARG=帧非法；TIMEOUT=CAN 分包重试超时；其余为总线返回错误
 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_send_raw(const uint8_t *frame, size_t size)
{
  if (frame == nullptr || size < 3U)
  {
    return Status::BAD_ARG;
  }

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    // CAN：逻辑帧按协议拆包，每包扩展帧 ID = (addr << 8) | packet，数据首字节为功能码。
    const size_t count = emmv5::can_packet_count(size);
    if (count == 0U)
    {
      return Status::BAD_ARG;
    }

    const bool     can_wait = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    const TickType_t start  = xTaskGetTickCount();
    TickType_t     limit    = pdMS_TO_TICKS(TX_TIMEOUT_MS);
    if (limit == 0U)
    {
      limit = 1U; // tick 频率低于 1 kHz 时也至少给一个 tick 的重试窗口
    }

    for (size_t p = 0; p < count; ++p)
    {
      emmv5::CanPacket pkt;
      if (!emmv5::can_packet_at(frame, size, p, pkt))
      {
        return Status::BAD_ARG;
      }

      // 发送队列满/忙（例如 CAN 处于恢复流程）时在 TX_TIMEOUT_MS 内有限重试
      for (;;)
      {
        const Status st = _bus.send(pkt.id, pkt.data, pkt.size, FDCAN_EXTENDED_ID);
        if (st == Status::OK)
        {
          break;
        }
        if (st != Status::BUSY && st != Status::FULL)
        {
          return st;
        }
        if (!can_wait)
        {
          return st; // 调度器未启动时不等待
        }
        if ((xTaskGetTickCount() - start) >= limit)
        {
          return Status::TIMEOUT;
        }
        vTaskDelay(1U);
      }
    }
    return Status::OK;
  }
  else
  {
    return _bus.send(frame, size, TX_TIMEOUT_MS, nullptr);
  }
#  else
  return _bus.send(frame, size, TX_TIMEOUT_MS, nullptr);
#  endif
}

/** @brief 直接发一帧：校验地址与帧有效性 → 加锁 → 入队 → 解锁 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_send_for(uint8_t addr, const emmv5::Frame &frame)
{
  if (!_ready)
  {
    return Status::NOT_INIT;
  }

  // 直接命令允许 0x00 广播（如 enable(0,true) / stop(0)）；队列子命令仍要求是组内地址
  if (!((addr == emmv5::BROADCAST) || _is_member(addr)) || !frame.is_valid())
  {
    // frame 有效性由协议层保证：未封口 / 已溢出 / 空帧一律不发，避免把截断帧送上总线
    return Status::BAD_ARG;
  }

  // 整帧发送期间独占总线（UART 半双工 / CAN 多包不交错），其他任务不得插入
  const Status ls = lock_bus();
  if (ls != Status::OK)
  {
    return ls;
  }

  // 按配置的校验方式封口，再按总线类型发送
  emmv5::Frame out = frame;
  out.apply_checksum(_checksum);
  const Status status = _send_raw(out.data, out.size);

  unlock_bus();
  return status;
}

/** @brief 把一帧追加到 MMCL 缓冲；放不下返回 FULL，不留半条子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_queue_for(uint8_t addr, const emmv5::Frame &frame)
{
  if (!_ready)
  {
    return Status::NOT_INIT;
  }

  if (!_is_member(addr) || !frame.is_valid())
  {
    // 截断帧不能攒进总帧：否则整帧 MMCL 会带着半条子命令发出去
    return Status::BAD_ARG;
  }

  // 先保证整帧放得下，再拷贝；绝不留下半条子命令
  if (_multi_payload + frame.size > MULTI_PAYLOAD_MAX)
  {
    return Status::FULL;
  }

  // 拼帧也是总线事务的一部分：跟多任务下其他子命令串行
  const Status ls = lock_bus();
  if (ls != Status::OK)
  {
    return ls;
  }

  // 子命令各自带校验字节（按配置的方式）
  memcpy(_multi + emmv5::MULTI_PREFIX_SIZE + _multi_payload, frame.data, frame.size);
  _multi[emmv5::MULTI_PREFIX_SIZE + _multi_payload + frame.size - 1U] =
    emmv5::checksum_of(_multi + emmv5::MULTI_PREFIX_SIZE + _multi_payload, frame.size - 1U, _checksum);
  _multi_payload += frame.size;

  unlock_bus();
  return Status::OK;
}


/** @brief 统一发送/入队分派：直接命令走 _send_for，MMCL 子命令走 _queue_for */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_dispatch(uint8_t addr, const emmv5::Frame &frame, bool queue)
{
  return queue ? _queue_for(addr, frame) : _send_for(addr, frame);
}


/* ==================== */
/* ==================== 直接命令 ==================== */

/** @brief 使能 / 关闭一台电机（无应答命令） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::enable(uint8_t addr, bool on)
{
  return _dispatch(addr, emmv5::enable(addr, on), false);
}

/** @brief 速度模式 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::set_velocity(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel)
{
  if (!_valid_motion_params(dir, rpm))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::velocity(addr, dir, rpm, accel), false);
}

/** @brief 位置模式（pulses 为脉冲幅值，方向由 dir 给出；相对/绝对由 mode 决定） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::set_position(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel, uint32_t pulses, emmv5::PositionMode mode)
{
  if (!_valid_position_params(dir, rpm, mode))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::position(addr, dir, rpm, accel, pulses, mode), false);
}

/** @brief 只设快速位置参数，不产生运动 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::set_quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, emmv5::PositionMode mode)
{
  if (!_valid_quick_params(rpm, mode))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::quick_position_params(addr, rpm, accel, mode), false);
}

/** @brief 快速位置（没有方向字节，方向靠脉冲符号） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::set_quick_position(uint8_t addr, int32_t pulses)
{
  return _dispatch(addr, emmv5::quick_position(addr, pulses), false);
}

/** @brief 立即停止一台电机 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::stop(uint8_t addr)
{
  return _dispatch(addr, emmv5::stop(addr), false);
}

/** @brief 广播立即停止（地址 0） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::stop_all()
{
  if (!_ready)
  {
    return Status::NOT_INIT;
  }

  emmv5::Frame frame = emmv5::stop(emmv5::BROADCAST);
  frame.apply_checksum(_checksum);
  if (!frame.is_valid())
  {
    return Status::BAD_ARG;
  }

  const Status ls = lock_bus();
  if (ls != Status::OK)
  {
    return ls;
  }

  const Status status = _send_raw(frame.data, frame.size);

  unlock_bus();
  return status;
}

/** @brief 当前位置清零（编码器零位 = 上电位置） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::zero_position(uint8_t addr)
{
  return _dispatch(addr, emmv5::zero_position(addr), false);
}

/** @brief 解除堵转保护 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::clear_protection(uint8_t addr)
{
  return _dispatch(addr, emmv5::clear_protection(addr), false);
}

/** @brief 重启电机（Y42） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::reset_motor(uint8_t addr)
{
  return _dispatch(addr, emmv5::reset_motor(addr), false);
}

/** @brief 设置单圈回零零点 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_set_zero(uint8_t addr, bool store)
{
  return _dispatch(addr, emmv5::origin_set_zero(addr, store), false);
}

/** @brief 触发回零（说明书 5.4.2：模式 00~04，05 仅用于修改回零参数；snF 固定 0） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_trigger_return(uint8_t addr, emmv5::OriginMode mode)
{
  if (!_valid_origin_mode(mode) || (mode == emmv5::OriginMode::LastPowerOff))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_trigger_return(addr, mode), false);
}

/** @brief 强制中断回零 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_interrupt(uint8_t addr)
{
  return _dispatch(addr, emmv5::origin_interrupt(addr), false);
}

/** @brief 修改回零参数（整块覆盖写；范围校验不通过返回 BAD_ARG） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_modify_params(uint8_t addr, bool store, emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger)
{
  if (!_valid_origin_modify_params(mode, dir, rpm, timeout_ms, stall_rpm, stall_current_ma, stall_time_ms))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_modify_params(addr, store, mode, dir, rpm, timeout_ms, stall_rpm, stall_current_ma, stall_time_ms, power_on_trigger), false);
}

/** @brief 读取碰撞回零返回角度（应答经 ParamScanner 解析到 EmmV5Data::collision_angle_0p1deg） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_read_collision_angle(uint8_t addr)
{
  return _dispatch(addr, emmv5::origin_read_collision_angle(addr), false);
}

/** @brief 修改碰撞回零返回角度（0 或 20~500，单位 0.1°；越界返回 BAD_ARG） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg)
{
  if (!_valid_collision_angle(angle_0p1deg))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_modify_collision_angle(addr, store, angle_0p1deg), false);
}

/** @brief 改开环/闭环控制模式（说明书 5.6.7：0=开环，1=闭环 FOC） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::set_control_mode(uint8_t addr, bool store, uint8_t mode)
{
  if (mode > 1U)
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::set_control_mode(addr, store, mode), false);
}

/** @brief 读一次系统参数（有应答，由 update()/CAN 回调解析） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::read(uint8_t addr, emmv5::SystemParam param)
{
  return _dispatch(addr, emmv5::read(addr, param), false);
}

/** @brief 请求一次 0x36 实时位置 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::request_position(uint8_t addr)
{
  return read(addr, emmv5::SystemParam::CurrentPosition);
}

/** @brief 请求一次 0x3A 状态标志 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::request_status(uint8_t addr)
{
  return read(addr, emmv5::SystemParam::StatusFlag);
}


/* ==================== */
/* ==================== MMCL 多机命令 ==================== */

/** @brief 取最近一次发出的 MMCL 字节（诊断用，长度写入 len） */
template <typename Bus>
const uint8_t *DeviceEmmv5GroupT<Bus>::get_last_multi_frame(size_t &len) const
{
  len = _last_frame_len;
  return _last_frame;
}

/** @brief 加锁拷贝最近一次 MMCL 总帧（调试/对账用） */
template <typename Bus>
size_t DeviceEmmv5GroupT<Bus>::copy_last_multi_frame(uint8_t *out, size_t capacity) const
{
  if (!_ready || out == nullptr || capacity == 0U || _bus_lock == nullptr)
  {
    return 0;
  }
  if (xSemaphoreTakeRecursive(_bus_lock, 0U) != pdTRUE)
  {
    return 0; // 正在发送/组帧，本次不阻塞
  }
  const size_t n = (_last_frame_len < capacity) ? _last_frame_len : capacity;
  memcpy(out, _last_frame, n);
  (void)xSemaphoreGiveRecursive(_bus_lock);
  return n;
}

/** @brief 清空 MMCL 缓冲 */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::multi_clear()
{
  // 清缓冲同样要排队：否则可能清掉别的任务刚攒进去的子命令
  if (lock_bus() == Status::OK)
  {
    _multi_payload = 0;
    unlock_bus();
  }
}

/** @brief 把缓冲封成 MMCL 总帧并发送；无论成败都清空缓冲 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::multi_send(uint8_t target)
{
  if (!_ready)
  {
    return Status::NOT_INIT;
  }

  // 组帧 + 发送 + 清缓冲必须是一个不可分割的总线事务：
  // 先取锁再读 _multi_payload/写 _multi，避免并发 queue_* 在组帧期间修改缓冲
  const Status ls = lock_bus();
  if (ls != Status::OK)
  {
    return ls;
  }

  if (_multi_payload == 0)
  {
    unlock_bus();
    return Status::OK;
  }

  const size_t total = emmv5::build_multi_frame(target, _multi + emmv5::MULTI_PREFIX_SIZE, _multi_payload, _multi, sizeof(_multi), _checksum);
  if (total == 0)
  {
    unlock_bus();
    return Status::BAD_ARG; // 理论上不会发生：_queue_for 已经保证整帧放得下
  }

  const Status status = _send_raw(_multi, total);

  // 记下实际发出的逻辑总帧字节，供控制台 dump 对账（CAN 下这里记录的是分包前的总帧）
  _last_frame_len = (total < sizeof(_last_frame)) ? total : sizeof(_last_frame);
  memcpy(_last_frame, _multi, _last_frame_len);

  // 成功就清空；超时/失败可能已经有一部分字节或包发到总线上，不能把整帧再发一遍，
  // 否则总线上会出现“半帧 + 完整帧”。这里统一清空，由上层决定是否重建命令。
  _multi_payload = 0;

  unlock_bus();
  return status;
}

/** @brief 向 MMCL 缓冲追加「使能」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_enable(uint8_t addr, bool on)
{
  return _dispatch(addr, emmv5::enable(addr, on), true);
}

/** @brief 追加「速度模式」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_velocity(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel)
{
  if (!_valid_motion_params(dir, rpm))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::velocity(addr, dir, rpm, accel), true);
}

/** @brief 追加「位置模式」子命令（pulses 为脉冲幅值，方向由 dir 给出） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_position(uint8_t addr, emmv5::Direction dir, uint16_t rpm, uint8_t accel, uint32_t pulses, emmv5::PositionMode mode)
{
  if (!_valid_position_params(dir, rpm, mode))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::position(addr, dir, rpm, accel, pulses, mode), true);
}

/** @brief 追加「快速位置参数」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, emmv5::PositionMode mode)
{
  if (!_valid_quick_params(rpm, mode))
  {
    return Status::BAD_ARG;
  }

  return _dispatch(addr, emmv5::quick_position_params(addr, rpm, accel, mode), true);
}

/** @brief 追加「快速位置」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_quick_position(uint8_t addr, int32_t pulses)
{
  return _dispatch(addr, emmv5::quick_position(addr, pulses), true);
}

/** @brief 追加「立即停止」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_stop(uint8_t addr)
{
  return _dispatch(addr, emmv5::stop(addr), true);
}

/** @brief 追加「当前位置清零」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_zero_position(uint8_t addr)
{
  return _dispatch(addr, emmv5::zero_position(addr), true);
}

/** @brief 追加「解除堵转保护」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_clear_protection(uint8_t addr)
{
  return _dispatch(addr, emmv5::clear_protection(addr), true);
}

/** @brief 追加「重启电机（Y42）」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_reset_motor(uint8_t addr)
{
  return _dispatch(addr, emmv5::reset_motor(addr), true);
}

/** @brief 追加「读取系统参数」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_read(uint8_t addr, emmv5::SystemParam param)
{
  return _dispatch(addr, emmv5::read(addr, param), true);
}

/** @brief 追加「设置单圈零点」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_set_zero(uint8_t addr, bool store)
{
  return _dispatch(addr, emmv5::origin_set_zero(addr, store), true);
}

/** @brief 追加「触发回零」子命令（模式 00~04；snF 固定 0） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_trigger_return(uint8_t addr, emmv5::OriginMode mode)
{
  if (!_valid_origin_mode(mode) || (mode == emmv5::OriginMode::LastPowerOff))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_trigger_return(addr, mode), true);
}

/** @brief 追加「中断回零」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_interrupt(uint8_t addr)
{
  return _dispatch(addr, emmv5::origin_interrupt(addr), true);
}

/** @brief 追加「修改回零参数」子命令（范围校验同直接命令） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_modify_params(uint8_t addr, bool store, emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger)
{
  if (!_valid_origin_modify_params(mode, dir, rpm, timeout_ms, stall_rpm, stall_current_ma, stall_time_ms))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_modify_params(addr, store, mode, dir, rpm, timeout_ms, stall_rpm, stall_current_ma, stall_time_ms, power_on_trigger), true);
}

/** @brief 追加「读取碰撞回零返回角度」子命令 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_read_collision_angle(uint8_t addr)
{
  return _dispatch(addr, emmv5::origin_read_collision_angle(addr), true);
}

/** @brief 追加「修改碰撞回零返回角度」子命令（范围校验同直接命令） */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::queue_origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg)
{
  if (!_valid_collision_angle(angle_0p1deg))
  {
    return Status::BAD_ARG;
  }
  return _dispatch(addr, emmv5::origin_modify_collision_angle(addr, store, angle_0p1deg), true);
}


/* ==================== */
/* ==================== 接收 ==================== */

/**
 * @brief 读取并分发应答（UART 读串口字节；CAN 取走回调累计的到位位图）
 * @param timeout_ms UART 首块等待时间；CAN 不使用
 * @return 本次命中的到位电机位图
 */
template <typename Bus>
uint32_t DeviceEmmv5GroupT<Bus>::update(uint32_t timeout_ms)
{
  if (!_ready || _rx_lock == nullptr)
  {
    return 0;
  }

  // 与 receive_raw() 互斥：另一消费者正在读时本次直接返回 0，不抢字节
  if (xSemaphoreTake(_rx_lock, 0U) != pdTRUE)
  {
    return 0;
  }

  uint32_t hits = 0;

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    // CAN 应答已在 can_rx_task 的回调里解析并写入各电机，这里只取走累计到位位图
    (void)timeout_ms;
    taskENTER_CRITICAL();
    hits          = _pending_hits;
    _pending_hits = 0;
    taskEXIT_CRITICAL();
  }
  else
  {
#  endif
    uint8_t buf[RX_CHUNK_SIZE];

    // 最多读 RX_MAX_CHUNKS 块：数据持续到达时也要把控制权还给调用任务
    // （一问一答的场景下每拍最多两块：0x36 应答 8 B + 可能的 0x3A 应答 4 B）
    for (size_t chunk = 0; chunk < RX_MAX_CHUNKS; chunk++)
    {
      size_t n = 0;

      // 只有第一块按调用方给的超时等；后续块一律 0，把已到的字节一次排空
      const uint32_t wait_ms = (chunk == 0U) ? timeout_ms : 0U;

      if (_bus.receive(buf, sizeof(buf), wait_ms, &n) != Status::OK || n == 0)
      {
        break; // 超时或暂时没有数据
      }

      hits |= feed_rx(buf, n);
    }
#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  }
#  endif

  (void)xSemaphoreGive(_rx_lock);
  return hits;
}

/**
 * @brief 从总线直接读取原始应答（不喂扫描器；与 update() 共用接收互斥量）
 * @param buffer     接收缓冲
 * @param size       缓冲大小（> 0）
 * @param received   实际读到字节数（可 nullptr）
 * @param timeout_ms 等待超时（ms）
 * @return OK=读到数据；NOT_INIT=未 init/资源未就绪；BAD_ARG=参数非法；TIMEOUT=超时
 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::receive_raw(uint8_t *buffer, size_t size, size_t *received, uint32_t timeout_ms)
{
  if (!_ready)
  {
    return Status::NOT_INIT;
  }
  if (buffer == nullptr || size == 0U)
  {
    return Status::BAD_ARG;
  }
  if (_rx_lock == nullptr)
  {
    return Status::NOT_INIT;
  }

  // 接收互斥量：与 update() 串行，避免两个消费者同时抢同一个接收流/捕获缓冲
  if (xSemaphoreTake(_rx_lock, emmv5::ms_to_ticks(timeout_ms)) != pdTRUE)
  {
    return Status::TIMEOUT;
  }

  Status st = Status::OK;

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    if (_raw_stream == nullptr)
    {
      (void)xSemaphoreGive(_rx_lock);
      return Status::NOT_INIT;
    }

    // 进入原始捕获模式：回调把后续单包应答还原成逻辑帧字节写入流缓冲，期间不喂扫描器
    taskENTER_CRITICAL();
    _raw_active = true;
    taskEXIT_CRITICAL();

    const size_t n = xStreamBufferReceive(_raw_stream, buffer, size, emmv5::ms_to_ticks(timeout_ms));

    taskENTER_CRITICAL();
    _raw_active = false;
    taskEXIT_CRITICAL();

    if (received != nullptr)
    {
      *received = n;
    }
    st = (n > 0U) ? Status::OK : Status::TIMEOUT;
  }
  else
  {
#  endif
    // 不在这里取总线锁：接收应答时通常由调用方用 lock_bus() 包住“发命令 + 收应答”整个事务
    st = _bus.receive(buffer, size, timeout_ms, received);
#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  }
#  endif

  (void)xSemaphoreGive(_rx_lock);
  return st;
}

/**
 * @brief 一块字节（UART）或一条还原后的单包逻辑帧（CAN）喂给组内每台电机的扫描器
 * @param data 字节块/逻辑帧起始
 * @param size 字节数
 * @return 本次命中到位帧的电机位图；同时刷新命中电机的 Online 计时
 *
 * @note 每台电机有五个扫描器（到位/位置/状态/系统参数/4 字节状态应答）；同一块字节交给全组扫一遍，
 *       由扫描器内部的“地址 + 功能码”条件决定归属，避免在设备层手写协议解析。
 */
template <typename Bus>
uint32_t DeviceEmmv5GroupT<Bus>::feed_rx(const uint8_t *data, size_t size)
{
  if (!_ready || data == nullptr || size == 0U)
  {
    return 0;
  }

  uint32_t hits = 0;

  // 每台电机都有自己的扫描器；同一块字节交给全组扫一遍，
  // 由扫描器内部的“地址 + 功能码”条件决定归属，避免在设备层手写协议解析。
  for (size_t i = 0; i < _count; i++)
  {
    bool alive = false;

    if (_motor[i].inpos_scanner.feed(_motor[i].addr, data, size))
    {
      _publish_in_position(i);
      hits |= (1UL << i);
      alive = true;
    }

    int32_t position = 0;
    if (_motor[i].position_scanner.feed(_motor[i].addr, data, size, position))
    {
      _publish_position(i, position);
      alive = true;
    }

    uint8_t status = 0;
    if (_motor[i].status_scanner.feed(_motor[i].addr, data, size, status))
    {
      _publish_status(i, status);
      alive = true;
    }

    // 系统参数应答解析到 Motor::data（位置/状态也可能由这里重复解析，结果一致）
    // 先复制一份快照给解析器，命中后在短临界区内整体发布，避免 take_data() 读到半更新字段
    EmmV5Data parsed = _motor[i].data;
    if (_motor[i].param_scanner.feed(_motor[i].addr, data, size, parsed))
    {
      taskENTER_CRITICAL();
      _motor[i].data       = parsed;
      _motor[i].data_valid = true;
      taskEXIT_CRITICAL();
      alive = true;
    }

    // 4 字节状态应答（ACK / E2 / EE / 9E / 9F 等，含 9A 9F/9E）：先解析到临时数组，
    // 再在短临界区内入队并更新回零完成/失败事件，避免和 take_reply() 读到半更新状态。
    emmv5::Reply replies[emmv5::REPLY_BATCH_MAX] = {};
    const size_t reply_count = _motor[i].reply_scanner.feed(_motor[i].addr, data, size, replies, emmv5::REPLY_BATCH_MAX);
    if (reply_count > 0U)
    {
      taskENTER_CRITICAL();
      for (size_t k = 0U; k < reply_count; ++k)
      {
        const emmv5::Reply &reply = replies[k];
        if (_motor[i].reply_count < emmv5::REPLY_QUEUE_DEPTH)
        {
          const uint8_t tail = static_cast<uint8_t>((_motor[i].reply_head + _motor[i].reply_count) % emmv5::REPLY_QUEUE_DEPTH);
          _motor[i].reply_queue[tail] = reply;
          _motor[i].reply_count       = static_cast<uint8_t>(_motor[i].reply_count + 1U);
        }
        if ((reply.code == 0x9AU) && ((reply.status == static_cast<uint8_t>(emmv5::ReplyStatus::ActionDone))
                                      || (reply.status == static_cast<uint8_t>(emmv5::ReplyStatus::HomingFailed))))
        {
          _motor[i].homing_result_valid = true;
          _motor[i].homing_result_ok    = (reply.status == static_cast<uint8_t>(emmv5::ReplyStatus::ActionDone));
        }
      }
      taskEXIT_CRITICAL();
      alive = true;
    }

    if (alive)
    {
      // 任何一类有效应答都算在线：只看 0x36 会在只查状态的阶段把电机误判成离线
      (void)_motor[i].online.refresh_task();
    }
  }

  return hits;
}

#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
/**
 * @brief CanRxNode 回调：把一条 CAN 单包应答还原成逻辑帧并分发
 * @param context 所属 DeviceEmmv5GroupT 实例（注册时传入的 this）
 * @param rx      接收到的扩展帧（ID=(addr<<8)|0，数据=功能码+参数+校验）
 * @return 固定返回 OK，表示该地址范围的帧已被本组认领，避免进入 BSP 未认领回退缓冲
 *
 * @note 在 can_rx_task 任务上下文执行。原始捕获模式（receive_raw 正在等待）下把
 *       `[addr, code, payload..., checksum]` 写入 _raw_stream，不喂扫描器；
 *       否则补回地址字节后交给 feed_rx()，并把到位位图累计到 _pending_hits。
 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_can_rx_callback(void *context, const CanRxMsg &rx)
{
  DeviceEmmv5GroupT<Bus> *self = static_cast<DeviceEmmv5GroupT<Bus> *>(context);
  if (self == nullptr)
  {
    return Status::OK;
  }

  // 节点按精确扩展 ID (addr<<8)|0 注册；再校验一次帧类型与包号（低 8 位必须为 0）
  if (rx.header.IdType != FDCAN_EXTENDED_ID || (rx.header.Identifier & 0xFFU) != 0U)
  {
    return Status::OK;
  }

  const uint8_t addr = static_cast<uint8_t>((rx.header.Identifier >> 8) & 0xFFU);
  const size_t  len  = rx.header.DataLength;
  if (len == 0U || len > 8U)
  {
    return Status::OK;
  }

  // CAN 单包数据（功能码+参数+校验）最多 8 字节，补回地址后最多 9 字节
  uint8_t logical[9] = {};
  logical[0] = addr;
  memcpy(&logical[1], rx.data, len);
  const size_t logical_len = 1U + len;

  bool raw_capture = false;
  taskENTER_CRITICAL();
  raw_capture = self->_raw_active;
  taskEXIT_CRITICAL();

  if (raw_capture)
  {
    // 只整帧写入，空间不够就整帧丢弃，避免流缓冲里出现半帧错位
    if ((self->_raw_stream != nullptr) && (xStreamBufferSpacesAvailable(self->_raw_stream) >= logical_len))
    {
      (void)xStreamBufferSend(self->_raw_stream, logical, logical_len, 0U);
    }
    return Status::OK;
  }

  // 扫描器命中时由 _publish_in_position() 在同一次临界区里累计 _pending_hits
  (void)self->feed_rx(logical, logical_len);
  return Status::OK;
}

/**
 * @brief 为组内每台电机注册 CAN 接收节点
 * @return OK=全部就绪；FULL=注册失败（本次注册的节点已回滚）
 *
 * @note 节点精确匹配扩展帧 `(addr << 8) | 0`，DLC 掩码接受 0~8 任意长度：
 *       当前命令范围所有应答都是单包（Packet 恒为 0）。必须在 system_start() 前调用。
 */
template <typename Bus>
Status DeviceEmmv5GroupT<Bus>::_register_can_nodes()
{
  if constexpr (!IS_CAN)
  {
    return Status::OK;
  }
  else
  {
    bool added[MAX_MOTORS] = {};

    for (size_t i = 0; i < _count; ++i)
    {
      if (_rx_node[i] != nullptr)
      {
        continue; // 重复 init()：复用已注册节点
      }

      const uint32_t id = static_cast<uint32_t>(_motor[i].addr) << 8;
      CanRxNodeT<Bus> *node = CanRxNodeT<Bus>::regist(_bus, id, &DeviceEmmv5GroupT<Bus>::_can_rx_callback, this, FDCAN_EXTENDED_ID, CAN_DLC_MASK_ANY);
      if (node == nullptr)
      {
        // 回滚本次新注册的节点，保留之前 init() 已注册的节点
        for (size_t j = 0; j < MAX_MOTORS; ++j)
        {
          if (added[j] && (_rx_node[j] != nullptr))
          {
            (void)CanRxNodeT<Bus>::unregist(_bus, _rx_node[j]);
            _rx_node[j] = nullptr;
          }
        }
        return Status::FULL; // 具体原因（名额满 / ID 冲突）已由 CanRxNodeT 记入 sys_state
      }

      _rx_node[i] = node;
      added[i]    = true;
    }
    return Status::OK;
  }
}

/** @brief 注销所有已注册的 CAN 接收节点（运行态冻结后 unregist 会返回 NOT_SUPPORTED，属预期） */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::_unregister_can_nodes()
{
  if constexpr (IS_CAN)
  {
    for (size_t i = 0; i < MAX_MOTORS; ++i)
    {
      if (_rx_node[i] != nullptr)
      {
        (void)CanRxNodeT<Bus>::unregist(_bus, _rx_node[i]);
        _rx_node[i] = nullptr;
      }
    }
  }
}
#  endif

/** @brief 取走一台最近一次的 0x36 位置（读后清标志） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::take_position(uint8_t addr, int32_t &out)
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();

  // 读后清标志：同一条位置应答只能被取走一次，否则调用方会把同一个旧值当新数据
  const bool valid = _motor[index].position_valid;
  if (valid)
  {
    out                          = _motor[index].position;
    _motor[index].position_valid = false;
  }

  taskEXIT_CRITICAL();
  return valid;
}

/** @brief 取走一台最近一次的 0x3A 状态（读后清标志） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::take_status(uint8_t addr, uint8_t &out)
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();

  // 同理：状态字节也只交付一次
  const bool valid = _motor[index].status_valid;
  if (valid)
  {
    out                        = _motor[index].status;
    _motor[index].status_valid = false;
  }

  taskEXIT_CRITICAL();
  return valid;
}

/** @brief 取走一台最近解析出的系统参数快照（读后清标志） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::take_data(uint8_t addr, EmmV5Data &out)
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();
  const bool valid = _motor[index].data_valid;
  if (valid)
  {
    out                      = _motor[index].data;
    _motor[index].data_valid = false;
  }
  taskEXIT_CRITICAL();
  return valid;
}

/** @brief 取走一台的一条 4 字节状态应答（先进先出；队列空返回 false） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::take_reply(uint8_t addr, emmv5::Reply &out)
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();
  const bool valid = (_motor[index].reply_count > 0U);
  if (valid)
  {
    out                       = _motor[index].reply_queue[_motor[index].reply_head];
    _motor[index].reply_head  = static_cast<uint8_t>((_motor[index].reply_head + 1U) % emmv5::REPLY_QUEUE_DEPTH);
    _motor[index].reply_count = static_cast<uint8_t>(_motor[index].reply_count - 1U);
  }
  taskEXIT_CRITICAL();
  return valid;
}

/** @brief 取走一台最近的 9A 9F/9E 回零完成/失败事件（读后清） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::take_homing_result(uint8_t addr, bool &succeeded)
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();
  const bool valid = _motor[index].homing_result_valid;
  if (valid)
  {
    succeeded                       = _motor[index].homing_result_ok;
    _motor[index].homing_result_valid = false;
  }
  taskEXIT_CRITICAL();
  return valid;
}

/** @brief 最近 ONLINE_TIMEOUT_MS 内是否收到过有效应答 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::is_online(uint8_t addr) const
{
  if (!_ready)
  {
    return false;
  }

  const size_t index = index_of(addr);
  if (index >= _count)
  {
    return false;
  }

  // 计时由 sys_task 里的 Online::update() 推进，这里只查锁存结果；
  // 所以本类不建任务，但要求调用方的刷新周期小于 ONLINE_TIMEOUT_MS。
  return _motor[index].online.is_online();
}

/** @brief 锁存位置并置有效标志（短临界区） */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::_publish_position(size_t index, int32_t position)
{
  // 解析在调用 update() 的任务，取数可能在另一个任务。用短临界区保证“值 + 有效标志”成对可见
  taskENTER_CRITICAL();
  _motor[index].position       = position;
  _motor[index].position_valid = true;
  taskEXIT_CRITICAL();
}

/** @brief 锁存状态并置有效标志（短临界区） */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::_publish_status(size_t index, uint8_t status)
{
  taskENTER_CRITICAL();
  _motor[index].status       = status;
  _motor[index].status_valid = true;
  taskEXIT_CRITICAL();
}

/** @brief 置累计到位标志（短临界区） */
template <typename Bus>
void DeviceEmmv5GroupT<Bus>::_publish_in_position(size_t index)
{
  taskENTER_CRITICAL();
  _motor[index].in_position = true;
#  if defined(HAL_FDCAN_MODULE_ENABLED) && ICBSP_CAN_RX_ENABLE
  if constexpr (IS_CAN)
  {
    // 与到位标志同一临界区累计：take_in_position() 清零时不会和回调产生竞态
    _pending_hits |= (1UL << index);
  }
#  endif
  taskEXIT_CRITICAL();
}

/** @brief rpm 是否在说明书范围内（0~3000） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_rpm(uint16_t rpm)
{
  // 说明书 5.3.7/5.3.12/5.3.13/5.4.6：Emm 速度范围 0~0BB8（0~3000 RPM）；0 合法（按 0 速处理）
  return rpm <= 3000U;
}

/** @brief 方向枚举是否合法 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_direction(emmv5::Direction dir)
{
  return (dir == emmv5::Direction::CW) || (dir == emmv5::Direction::CCW);
}

/** @brief 位置模式是否合法 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_position_mode(emmv5::PositionMode mode)
{
  return (mode == emmv5::PositionMode::Relative) || (mode == emmv5::PositionMode::Absolute) || (mode == emmv5::PositionMode::RelativeCurrent);
}

/** @brief 回零模式是否合法（说明书支持 00~05；9A 只允许 00~04，由调用处另行排除 05） */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_origin_mode(emmv5::OriginMode mode)
{
  return (mode == emmv5::OriginMode::Nearest) || (mode == emmv5::OriginMode::Directional) || (mode == emmv5::OriginMode::Collision)
         || (mode == emmv5::OriginMode::LimitSwitch) || (mode == emmv5::OriginMode::AbsoluteZero) || (mode == emmv5::OriginMode::LastPowerOff);
}

/** @brief 运动参数组合校验 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_motion_params(emmv5::Direction dir, uint16_t rpm)
{
  return _valid_direction(dir) && _valid_rpm(rpm);
}

/** @brief 位置模式参数组合校验 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_position_params(emmv5::Direction dir, uint16_t rpm, emmv5::PositionMode mode)
{
  return _valid_direction(dir) && _valid_rpm(rpm) && _valid_position_mode(mode);
}

/** @brief 快速位置参数组合校验 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_quick_params(uint16_t rpm, emmv5::PositionMode mode)
{
  return _valid_rpm(rpm) && _valid_position_mode(mode);
}

/**
 * @brief 回零修改参数组合校验
 * @note timeout_ms 必须 > 0；stall_current_ma 必须在 1~5000 mA（说明书 4C 范围 0x1388）；
 *       stall_time_ms 必须 > 0；rpm/stall_rpm 沿用 0~3000 RPM。
 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_origin_modify_params(emmv5::OriginMode mode, emmv5::Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms)
{
  return _valid_origin_mode(mode) && _valid_direction(dir) && _valid_rpm(rpm) && _valid_rpm(stall_rpm) && (timeout_ms > 0U)
         && (stall_current_ma > 0U) && (stall_current_ma <= emmv5::ORIGIN_STALL_CURRENT_MAX_MA) && (stall_time_ms > 0U);
}

/**
 * @brief 碰撞回零返回角度校验
 * @param angle_0p1deg 返回角度（0.1°）
 * @return true=0（按电流回落返回）或 20~500（2.0°~50.0°）
 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::_valid_collision_angle(uint16_t angle_0p1deg)
{
  if (angle_0p1deg == 0U)
  {
    return true; // 说明书 5.6.29：0 = 基于电流回落返回
  }
  return (angle_0p1deg >= emmv5::ORIGIN_COLLISION_ANGLE_MIN_0P1DEG) && (angle_0p1deg <= emmv5::ORIGIN_COLLISION_ANGLE_MAX_0P1DEG);
}

/** @brief 只查该台的累计到位标志，不清零 */
template <typename Bus>
bool DeviceEmmv5GroupT<Bus>::is_in_position(size_t index) const
{
  // 只查询不清零：给“看看这台到没到”用，不影响 take_in_position() 的位图
  if (!_ready || index >= _count)
  {
    return false;
  }

  taskENTER_CRITICAL();
  const bool value = _motor[index].in_position;
  taskEXIT_CRITICAL();
  return value;
}

/** @brief 取走累计到位位图并清零 */
template <typename Bus>
uint32_t DeviceEmmv5GroupT<Bus>::take_in_position()
{
  if (!_ready)
  {
    return 0;
  }

  uint32_t mask = 0;

  // 接收任务写、控制任务读并清零：必须和 _publish_in_position() 用同一把短临界区
  taskENTER_CRITICAL();
  for (size_t i = 0; i < _count; i++)
  {
    if (_motor[i].in_position)
    {
      mask |= (1UL << i);
      _motor[i].in_position = false;
      _pending_hits &= ~(1UL << i); // 已在这里交付的到位事件，update() 不再重复返回
    }
  }
  taskEXIT_CRITICAL();

  return mask;
}

/* ==================== */


#endif // HAL_UART_MODULE_ENABLED || (HAL_FDCAN_MODULE_ENABLED && ICBSP_CAN_RX_ENABLE)

#endif // __DEVICE_EMMV5_GROUP_HPP__
