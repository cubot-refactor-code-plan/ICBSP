/**
 * @file emmv5_protocol.hpp
 * @author Rh
 * @brief EmmV5 串口协议编码层（只拼帧，不碰串口）
 * @version 1.1
 * @date 2026-10-23
 *
 * @copyright Copyright (c) 2026
 *
 * @note 只把语义参数编码成字节序列：不持有串口、不建任务、不读接收缓冲。
 *       帧格式、MMCL 布局与扫描器见 docs/code/device.md 的“帧编解码”一段；功能码表在本文件末尾的 inline 实现。
 */

#ifndef __EMMV5_PROTOCOL_HPP__
#define __EMMV5_PROTOCOL_HPP__

#include <stddef.h>
#include <stdint.h>
#include <string.h>


/**
 * @brief Emm_V5 系统参数快照（字段含义见说明书 6.3.4 / 5.5、5.4.4）
 *
 * @note 协议层 ParamScanner 会按应答功能码填充对应字段；未收到过的字段保持 0。
 *       position 类数值为驱动器上报的原始计数（Emm 固件一圈 65536，角度 = 值 × 360 / 65536）。
 *       temperature 为有符号：Y42 温度应答带符号字节（00=负、01=正）。
 */
struct EmmV5Data
{
  int32_t  encoder_raw   = 0; ///< 编码器原始值（0x29，旧固件/推断格式）
  int32_t  encoder_cal   = 0; ///< 线性化校准后的编码器值（0x31，0~65535）
  int32_t  pulse_count   = 0; ///< 实时脉冲数（0x30，旧固件/推断格式）
  int32_t  input_pulse   = 0; ///< 输入脉冲数（0x32，带符号）
  int32_t  target_pos    = 0; ///< 电机目标位置（0x33，带符号）
  int32_t  set_pos       = 0; ///< 电机实时设定的目标位置（0x34，带符号）
  int32_t  cur_pos       = 0; ///< 电机实时位置（0x36，带符号）
  int32_t  pos_error     = 0; ///< 电机实时位置误差（0x37，带符号）
  int16_t  speed         = 0; ///< 电机实时转速（0x35，带符号，RPM / X 固件需 /10）
  uint16_t bus_voltage   = 0; ///< 总线电压（0x24，mV）
  uint16_t bus_current   = 0; ///< 总线电流（0x26，mA，Y42）
  uint16_t phase_current = 0; ///< 相电流（0x27，mA）
  uint16_t battery_volt  = 0; ///< 多圈编码器电池电压（0x38，mV，Y42）
  int16_t  temperature   = 0; ///< 电机实时温度（0x39，℃，带符号，Y42）
  uint8_t  status_flag   = 0; ///< 电机状态标志位（0x3A）
  uint8_t  origin_flag   = 0; ///< 回零状态标志位（0x3B）
  uint8_t  pin_status    = 0; ///< 引脚状态（0x3D，Y42）
};


namespace emmv5
{
/* ==================== 协议常量 ==================== */

constexpr uint8_t CHECKSUM = 0x6B; ///< 默认的固定校验字节

/**
 * @brief 校验方式（驱动器菜单 Checksum，必须和驱动器上的设置一致；N33）
 *
 * @note 说明书（Emm_V5.0 Rev1.3 6.2.1）：0x6B = 最后一个字节固定为 0x6B（默认）；XOR = 最后一个字节是前面全部字节异或
 *       （含地址字节，说明书例：01 06 45 → 42）。说明书没写回复帧在 XOR 模式下用哪种校验，所以 XOR 模式下解析回复时
 *       0x6B 与 XOR 都接受。**XOR 模式未实测。**
 * @note CRC-8 没有实现：说明书没给多项式 / 初值 / 示例帧，不靠猜参数实现。
 */
enum class Checksum : uint8_t
{
  FIXED_6B = 0, ///< 固定 0x6B（驱动器出厂默认）
  XOR      = 1, ///< 前面全部字节异或
};

/** @brief 按校验方式算出 data[0..n) 后面应跟的校验字节 */
inline uint8_t checksum_of(const uint8_t *data, size_t n, Checksum mode)
{
  if (mode != Checksum::XOR)
  {
    return CHECKSUM;
  }
  uint8_t x = 0U;
  for (size_t i = 0U; i < n; ++i)
  {
    x = static_cast<uint8_t>(x ^ data[i]);
  }
  return x;
}

/** @brief 回复帧的校验字节是否可接受（frame 共 size 字节，最后一个是校验）；XOR 模式下 0x6B 也接受，见 Checksum */
inline bool reply_checksum_ok(const uint8_t *frame, size_t size, Checksum mode)
{
  const uint8_t last = frame[size - 1U];
  return (last == CHECKSUM) || (mode == Checksum::XOR && last == checksum_of(frame, size - 1U, Checksum::XOR));
}
constexpr uint8_t BROADCAST      = 0x00; ///< 广播地址
constexpr size_t  FRAME_MAX_SIZE = 32U;  ///< 单条命令的最大字节数（最长约 20 字节）

constexpr uint8_t IN_POSITION_MARK1 = 0xFD; ///< 到位返回帧第 2 字节
constexpr uint8_t IN_POSITION_MARK2 = 0x9F; ///< 到位返回帧第 3 字节
constexpr uint8_t IN_POSITION_MARK3 = 0x6B; ///< 到位返回帧第 4 字节


/* ==================== */
/* ==================== 枚举 ==================== */

/**
 * @brief 运动方向
 *
 * @note 协议规定 0 = CW，其余值 = CCW；这里只保留两个合法值。
 */
enum class Direction : uint8_t
{
  CW  = 0, ///< 顺时针
  CCW = 1, ///< 逆时针
};

/**
 * @brief 位置运动模式（position / quick_position_params 的 raF 参数）
 *
 * @note 0=相对上一输入目标位置，1=绝对位置，2=相对当前实时位置（部分 Y42 固件支持）。
 *       注意：旧 Emm_V5.0 固件按布尔值解释 raF，只保证 0/1；在不支持 2 的驱动器上
 *       2 可能被当成“绝对运动”，使用 RelativeCurrent 前请确认驱动器固件/版本。
 */
enum class PositionMode : uint8_t
{
  Relative        = 0, ///< 相对运动（相对上一输入目标位置）
  Absolute        = 1, ///< 绝对运动
  RelativeCurrent = 2, ///< 相对当前实时位置（Y42/较新固件支持，旧固件可能当绝对处理）
};

/**
 * @brief 原点回零模式（origin_trigger_return / origin_modify_params 的 o_mode）
 */
enum class OriginMode : uint8_t
{
  Nearest     = 0, ///< 单圈就近回零
  Directional = 1, ///< 单圈方向回零
  Collision   = 2, ///< 多圈无限位碰撞回零
  LimitSwitch = 3, ///< 多圈有限位开关回零
};

/**
 * @brief 系统参数类型（read 的参数）
 *
 * @note 枚举值只是代码内的顺序，真正发到线上的功能码由 .cpp 里的查表决定。
 */
enum class SystemParam : uint8_t
{
  BusVoltage,          ///< 总线电压
  BusCurrent,          ///< 总线电流
  PhaseCurrent,        ///< 相电流
  EncoderRaw,          ///< 编码器原始值
  PulseCount,          ///< 实时脉冲数
  EncoderLinear,       ///< 线性化校准后的编码器值
  InputPulse,          ///< 输入脉冲数
  TargetPosition,      ///< 电机目标位置
  SetPosition,         ///< 电机实时设定的目标位置
  Velocity,            ///< 电机实时转速
  CurrentPosition,     ///< 电机实时位置
  PositionError,       ///< 电机位置误差
  BatteryVoltage,      ///< 多圈编码器电池电压（Y42）
  Temperature,         ///< 电机实时温度（Y42）
  StatusFlag,          ///< 电机状态标志位
  OriginFlag,          ///< 回零状态标志位
  StatusAndOriginFlag, ///< 状态标志位 + 回零状态标志位（Y42）
  PinStatus,           ///< 引脚状态（Y42）
};


/* ==================== */
/* ==================== 帧 ==================== */

/**
 * @brief 协议帧（值类型，可直接返回、拷贝）
 *
 * @note 只提供顺序追加接口，多字节字段按协议要求写大端。
 *       越界写入或封口后继续写入会置 `overflow`，`is_valid()` 随即为 false；
 *       设备层发送前会统一检查 `is_valid()`，不会把截断帧发上总线。
 */
struct Frame
{
  uint8_t data[FRAME_MAX_SIZE] = {};    ///< 帧内容
  uint8_t size                 = 0;     ///< 有效字节数
  bool    overflow             = false; ///< 写入超长或封口后继续写入
  bool    sealed               = false; ///< 是否已追加校验字节

  ///< 追加 1 字节；超出容量或已封口时置 overflow，不再写入
  void append_u8(uint8_t value)
  {
    if (sealed || size >= FRAME_MAX_SIZE)
    {
      overflow = true;
      return;
    }

    data[size++] = value;
  }

  ///< 追加 2 字节（大端）
  void append_u16(uint16_t value)
  {
    append_u8(static_cast<uint8_t>(value >> 8));
    append_u8(static_cast<uint8_t>(value));
  }

  ///< 追加 4 字节（大端）
  void append_u32(uint32_t value)
  {
    append_u8(static_cast<uint8_t>(value >> 24));
    append_u8(static_cast<uint8_t>(value >> 16));
    append_u8(static_cast<uint8_t>(value >> 8));
    append_u8(static_cast<uint8_t>(value));
  }

  ///< 追加固定校验字节；已封口或已溢出时保持原状态
  void seal()
  {
    if (sealed || overflow)
    {
      return;
    }

    append_u8(CHECKSUM);
    sealed = true;
  }

  ///< 按校验方式改写已封口帧的最后一个字节（命令构造函数一律先按 0x6B 封口，设备层发送前再换）
  void apply_checksum(Checksum mode)
  {
    if (is_valid())
    {
      data[size - 1U] = checksum_of(data, size - 1U, mode);
    }
  }

  ///< 是否是可直接发送的完整帧
  bool is_valid() const
  {
    return sealed && !overflow && (size > 0U);
  }
};


/* ==================== */
/* ==================== 到位/参数帧识别 ==================== */

/**
 * @brief N 字节滑动窗口（三个应答扫描器共用）
 * @note 窗口满时左移 1 字节再压入，命中后 clear()；同一块里可继续扫描后续帧。
 */
template <size_t N>
struct SlidingWindow
{
  uint8_t  data[N]  = {};                 ///< 窗口内容
  uint8_t  length   = 0;                  ///< 当前有效字节数
  Checksum checksum = Checksum::FIXED_6B; ///< 回复帧校验方式

  ///< 清空窗口
  void reset()
  {
    length = 0;
  }

  ///< 命中后清空窗口
  void clear()
  {
    length = 0;
  }

  ///< 设置校验方式
  void set_checksum(Checksum mode)
  {
    checksum = mode;
  }

  /**
   * @brief 压入一个字节；窗口满时返回 true
   * @param b 新字节
   * @return true=窗口已满（data[0..N) 可检查）
   */
  bool push(uint8_t b)
  {
    if (length == N)
    {
      for (uint8_t i = 1U; i < N; ++i)
      {
        data[i - 1U] = data[i];
      }
      length = static_cast<uint8_t>(N - 1U);
    }
    data[length++] = b;
    return length == N;
  }
};
/**
 * @brief 到位帧识别器（每个电机地址一个）
 *
 * @details 到位返回帧是「地址 + 0xFB/FD 0x9F 6B」四字节，可能被串口分块切开，
 *          所以用 4 字节滑动窗口跨块装配。识别逻辑属于协议层，单机/多机共用。
 */
struct InPositionScanner
{
  SlidingWindow<4> win; ///< 4 字节滑动窗口

  ///< 清空窗口
  void reset()
  {
    win.reset();
  }

  ///< 设置回复帧校验方式
  void set_checksum(Checksum mode)
  {
    win.set_checksum(mode);
  }

  /**
   * @brief 喂一块字节
   * @param addr 本电机的地址
   * @param data 数据
   * @param size 字节数
   * @return true=本块中至少凑齐一个完整到位帧
   */
  bool feed(uint8_t addr, const uint8_t *data, size_t size);
};

/**
 * @brief 0x36 实时位置应答扫描器
 *
 * @details 帧格式：`addr 36 sign v3 v2 v1 v0 6B`，共 8 字节。
 *          sign = 0 表示正，其余表示负；数值为大端。
 *          串口可能把一帧拆成多块，窗口跨块拼帧；同一块多帧时取最后一帧。
 */
struct PositionScanner
{
  SlidingWindow<8> win; ///< 8 字节滑动窗口

  ///< 清空窗口
  void reset()
  {
    win.reset();
  }

  ///< 设置回复帧校验方式
  void set_checksum(Checksum mode)
  {
    win.set_checksum(mode);
  }

  /**
   * @brief 喂一块字节
   * @param addr     本电机的地址
   * @param data     数据
   * @param size     字节数
   * @param position 命中时写入带符号位置（驱动器上报的编码器计数）；同一块有多帧时取最后一帧
   * @return true=本块中至少命中一帧位置应答
   */
  bool feed(uint8_t addr, const uint8_t *data, size_t size, int32_t &position);
};

/**
 * @brief 0x3A 状态标志应答扫描器
 *
 * @details 帧格式：`addr 3A status 6B`，共 4 字节。
 *          状态位定义以《Emm_V5.0 说明书》6.3.4 为准（使能/到位/堵转等）。
 */
struct StatusScanner
{
  SlidingWindow<4> win; ///< 4 字节滑动窗口

  ///< 清空窗口
  void reset()
  {
    win.reset();
  }

  ///< 设置回复帧校验方式
  void set_checksum(Checksum mode)
  {
    win.set_checksum(mode);
  }

  /**
   * @brief 喂一块字节
   * @param addr   本电机的地址
   * @param data   数据
   * @param size   字节数
   * @param status 命中时写入状态字节；同一块有多帧时取最后一帧
   * @return true=本块中至少命中一帧状态应答
   */
  bool feed(uint8_t addr, const uint8_t *data, size_t size, uint8_t &status);
};

/**
 * @brief 系统参数应答扫描器（把 read()/定时返回的应答解析进 EmmV5Data）
 *
 * @details 支持说明书已确认的格式：
 *   0x24/0x26/0x27/0x31/0x38：5 字节，u16 大端；
 *   0x35：6 字节，符号字节(00正/01负)+u16；
 *   0x30/0x32/0x33/0x34/0x36/0x37：8 字节，符号字节+u32；
 *   0x39：5 字节，符号(00负/01正)+u8 温度；0x3A/0x3B/0x3D：4 字节；0x3C：5 字节（回零标志+状态标志）。
 *   0x29 编码器原始值 / 0x30 实时脉冲数为旧固件/推断格式（0x29 按 5 字节 u16，0x30 按 8 字节符号+u32），
 *   0x22 回零参数 / 0x3F 碰撞返回角度不在这里解析，用 receive_raw() 读取原始字节。
 *   同一块里粘连多帧会全部解析，非法帧从头丢弃 1 字节重新同步。
 */
struct ParamScanner
{
  uint8_t  buffer[16] = {};                 ///< 可变长度帧的接收缓存
  uint8_t  length     = 0;                  ///< 当前有效字节数
  Checksum checksum   = Checksum::FIXED_6B; ///< 回复帧校验方式

  ///< 清空缓存
  void reset()
  {
    length = 0;
  }

  ///< 设置回复帧校验方式
  void set_checksum(Checksum mode)
  {
    checksum = mode;
  }

  /**
   * @brief 喂一块字节，解析其中所有能识别的系统参数应答
   * @param addr 本电机地址
   * @param data 数据
   * @param size 字节数
   * @param out  解析结果写入对应字段（未命中的字段保持不变）
   * @return true=本块中至少解析出一帧参数应答
   */
  bool feed(uint8_t addr, const uint8_t *data, size_t size, EmmV5Data &out);
};


/* ==================== */
/* ==================== MMCL 总帧编码 ==================== */

constexpr uint8_t MULTI_MARK        = 0xAA;                   ///< MMCL 总帧的功能码
constexpr size_t  MULTI_PREFIX_SIZE = 4U;                     ///< 地址(1) + 功能码(1) + 长度(2)
constexpr size_t  MULTI_OVERHEAD    = MULTI_PREFIX_SIZE + 1U; ///< 再加校验字节

/**
 * @brief 把 MMCL 子命令打包成一帧总帧
 * @param target       总帧地址（通常用 BROADCAST）
 * @param payload      子命令串（各条子命令原样拼接）
 * @param payload_size 子命令字节数
 * @param out          输出缓冲
 * @param out_capacity 输出缓冲容量
 * @return 总帧长度；0=参数非法或输出缓冲放不下整帧
 *
 * @note 长度字段是**总帧**字节数（含头尾），大端。
 */
size_t build_multi_frame(uint8_t target, const uint8_t *payload, size_t payload_size, uint8_t *out, size_t out_capacity,
                         Checksum checksum = Checksum::FIXED_6B); ///< checksum：总帧末尾的校验方式（子命令的校验字节由调用方入队前写好）


/* ==================== */
/* ==================== 触发动作命令 ==================== */

///< 将当前位置清零
Frame zero_position(uint8_t addr);

///< 解除堵转保护（0E 52）
Frame clear_protection(uint8_t addr);

///< 重启电机（Y42，08 97）
Frame reset_motor(uint8_t addr);

///< 修改控制模式（46 69 svF mode；mode: 0=关闭 1=开环 2=闭环 3=脉冲/方向）
Frame set_control_mode(uint8_t addr, bool store, uint8_t mode);


/* ==================== */
/* ==================== 原点回零命令 ==================== */

///< 设置单圈回零的零点位置（93 88 svF）
Frame origin_set_zero(uint8_t addr, bool store);

///< 触发回零（9A o_mode snF；snF=多机同步标志，默认 false）
Frame origin_trigger_return(uint8_t addr, OriginMode mode, bool sync = false);

///< 强制中断并退出回零（9C 48）
Frame origin_interrupt(uint8_t addr);

///< 读取回零参数（22；应答原样返回，可用 receive_raw 读取）
Frame origin_read_params(uint8_t addr);

/**
 * @brief 修改回零参数（4C AE svF o_mode o_dir o_vel16 o_tm32 sl_vel16 sl_ma16 sl_ms16 potF）
 * @param addr             电机地址
 * @param store            是否存 flash
 * @param mode             回零模式
 * @param dir              回零方向
 * @param rpm              回零速度（0~5000 RPM）
 * @param timeout_ms       回零超时（ms）
 * @param stall_rpm        碰撞检测转速（RPM）
 * @param stall_current_ma 碰撞检测电流（mA）
 * @param stall_time_ms    碰撞检测时间（ms）
 * @param power_on_trigger 上电自动触发回零
 */
Frame origin_modify_params(uint8_t addr, bool store, OriginMode mode, Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger);

///< 读取碰撞回零返回角度（X42S/Y42，3F；应答用 receive_raw 读取）
Frame origin_read_collision_angle(uint8_t addr);

///< 修改碰撞回零返回角度（X42S/Y42，5C AC svF angle16；angle 单位 0.1°）
Frame origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg);


/* ==================== */
/* ==================== 运动控制命令 ==================== */

///< 使能/关闭电机（sync 字节固定写 0，本工程不使用多机同步）
Frame enable(uint8_t addr, bool on);

/**
 * @brief 速度模式
 * @param addr  电机地址
 * @param dir   方向
 * @param rpm   速度（0~5000 RPM）
 * @param accel 加速度（0~255，0=直接启动）
 */
Frame velocity(uint8_t addr, Direction dir, uint16_t rpm, uint8_t accel);

/**
 * @brief 位置模式
 * @param addr   电机地址
 * @param dir    方向
 * @param rpm    速度（0~5000 RPM）
 * @param accel  加速度（0~255）
 * @param pulses 带符号脉冲数；绝对模式按 32 位补码写入
 * @param mode   位置模式
 */
Frame position(uint8_t addr, Direction dir, uint16_t rpm, uint8_t accel, int32_t pulses, PositionMode mode);

/**
 * @brief 设置快速位置模式的运动参数
 * @param addr  电机地址
 * @param rpm   速度（0~5000 RPM）
 * @param accel 加速度（0~255）
 * @param mode  位置模式
 */
Frame quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, PositionMode mode);

/**
 * @brief 快速位置控制（带符号脉冲数）
 * @param addr   电机地址
 * @param pulses 带符号脉冲数（相对模式取绝对值 + 方向字节）
 */
Frame quick_position(uint8_t addr, int32_t pulses);

/**
 * @brief 立即停止
 * @param addr 电机地址
 */
Frame stop(uint8_t addr);

/* ==================== */
/* ==================== 读取系统参数命令 ==================== */

/**
 * @brief 读取一次系统参数
 * @param addr  电机地址
 * @param param 要读取的参数
 */
Frame read(uint8_t addr, SystemParam param);

/* ==================== */


// ==================== 协议实现（header-only inline） ====================

///< bool → 协议里的 0/1 字节
inline uint8_t to_u8(bool value)
{
  return value ? 1U : 0U;
}

/**
 * @brief 系统参数枚举 → 协议功能码
 *
 * @note 功能码来源：EmmV5.0 说明书 6.3.4「读取参数命令列表」。
 *       返回数据的格式随参数不同而不同：电压/电流为无符号多字节，
 *       位置/速度为“符号字节 + 数值”，角度类数值一圈为 65536。
 */
inline uint8_t sys_param_code(emmv5::SystemParam param)
{
  switch (param)
  {
    case emmv5::SystemParam::BusVoltage:
      return 0x24; // mV
    case emmv5::SystemParam::BusCurrent:
      return 0x26; // mA
    case emmv5::SystemParam::PhaseCurrent:
      return 0x27; // mA
    case emmv5::SystemParam::EncoderRaw:
      return 0x29; // 编码器原始值
    case emmv5::SystemParam::PulseCount:
      return 0x30; // 实时脉冲数
    case emmv5::SystemParam::EncoderLinear:
      return 0x31; // 校准后编码器值，0~65535/圈
    case emmv5::SystemParam::InputPulse:
      return 0x32; // 符号 + 32 位输入脉冲
    case emmv5::SystemParam::TargetPosition:
      return 0x33; // 符号 + 32 位目标位置，65536/圈
    case emmv5::SystemParam::SetPosition:
      return 0x34; // 符号 + 32 位实时设定位置
    case emmv5::SystemParam::Velocity:
      return 0x35; // 符号 + 16 位转速，RPM
    case emmv5::SystemParam::CurrentPosition:
      return 0x36; // 符号 + 32 位实时位置
    case emmv5::SystemParam::PositionError:
      return 0x37; // 符号 + 32 位位置误差
    case emmv5::SystemParam::BatteryVoltage:
      return 0x38; // Y42：多圈编码器电池 mV
    case emmv5::SystemParam::Temperature:
      return 0x39; // Y42：温度 ℃
    case emmv5::SystemParam::StatusFlag:
      return 0x3A; // 状态标志位
    case emmv5::SystemParam::OriginFlag:
      return 0x3B; // 回零状态标志位
    case emmv5::SystemParam::StatusAndOriginFlag:
      return 0x3C; // Y42：状态 + 回零标志
    case emmv5::SystemParam::PinStatus:
      return 0x3D; // Y42：引脚状态
  }
  return 0;
}

/**
 * @brief 大端 16 位读取
 */
inline uint16_t be16(const uint8_t *p)
{
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

/**
 * @brief 大端 32 位读取
 */
inline uint32_t be32(const uint8_t *p)
{
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) | (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

/**
 * @brief 符号字节(00=正,其余=负) + 无符号幅值 -> 有符号值（int64 避免 INT32_MIN 溢出）
 */
inline int32_t signed_mag(uint8_t sign, uint32_t mag)
{
  const int64_t v = (sign == 0U) ? static_cast<int64_t>(mag) : -static_cast<int64_t>(mag);
  return static_cast<int32_t>(v);
}

/**
 * @brief 系统参数应答整帧长度（含地址/功能码/校验）；0=不自动解析
 * @note 0x22 回零参数（18B）、0x3F 碰撞角度（5B，无对应 EmmV5Data 字段）留给 receive_raw；
 *       0x29/0x30 为旧固件/推断格式（说明书 Rev1.3 / Y42 未列），按 5B u16 / 8B 符号+u32 尝试解析。
 */
inline uint8_t param_frame_len(uint8_t code)
{
  switch (code)
  {
    case 0x24: // 总线电压 u16 mV
    case 0x26: // 总线电流 u16 mA（Y42）
    case 0x27: // 相电流 u16 mA
    case 0x29: // 编码器原始值（推断 u16）
    case 0x31: // 线性化编码器值 u16
    case 0x38: // 电池电压 u16 mV（Y42）
      return 5U;
    case 0x39: // 温度：符号 + u8（Y42）
      return 5U;
    case 0x30: // 实时脉冲数（推断 符号 + u32）
    case 0x32: // 输入脉冲数 符号 + u32
    case 0x33: // 目标位置 符号 + u32
    case 0x34: // 设定目标位置 符号 + u32
    case 0x36: // 实时位置 符号 + u32
    case 0x37: // 位置误差 符号 + u32
      return 8U;
    case 0x35: // 实时转速 符号 + u16
      return 6U;
    case 0x3A: // 状态标志
    case 0x3B: // 回零标志
    case 0x3D: // 引脚状态（Y42）
      return 4U;
    case 0x3C: // 回零标志 + 状态标志（Y42）
      return 5U;
    default:
      return 0U;
  }
}

/* ==================== 到位/参数帧识别 ==================== */

/**
 * @brief 喂入一块串口字节，识别“地址 + FD 9F 6B”
 * @param addr 本电机地址（1~255）
 * @param data 数据
 * @param size 字节数
 * @return true=本块中至少出现一个完整到位帧
 */
inline bool InPositionScanner::feed(uint8_t addr, const uint8_t *data, size_t size)
{
  if (data == nullptr || size == 0U)
  {
    return false;
  }

  bool hit = false;
  for (size_t i = 0U; i < size; ++i)
  {
    if (!win.push(data[i]))
    {
      continue;
    }

    if (win.data[0] == addr && win.data[1] == IN_POSITION_MARK1 && win.data[2] == IN_POSITION_MARK2
        && reply_checksum_ok(win.data, sizeof(win.data), win.checksum))
    {
      win.clear();
      hit = true;
      // 不 return：同一块里可能还有第二帧，继续扫完
    }
  }
  return hit;
}

/**
 * @brief 喂入串口字节并尝试拼出 `addr 36 sign v3 v2 v1 v0 6B`
 * @note 同一块中粘连多帧时全部解析，返回最后一帧位置。
 */
inline bool PositionScanner::feed(uint8_t addr, const uint8_t *data, size_t size, int32_t &position)
{
  if (data == nullptr || size == 0U)
  {
    return false;
  }

  bool hit = false;
  for (size_t i = 0U; i < size; ++i)
  {
    if (!win.push(data[i]))
    {
      continue;
    }

    if (win.data[0] == addr && win.data[1] == 0x36 && reply_checksum_ok(win.data, sizeof(win.data), win.checksum))
    {
      const uint32_t magnitude = be32(&win.data[3]);
      position                 = signed_mag(win.data[2], magnitude);
      win.clear();
      hit = true;
      // 不 return：同一块里可能还粘着后续帧，取最后一帧并继续扫描
    }
  }
  return hit;
}

/**
 * @brief 喂入串口字节并尝试拼出 `addr 3A status 6B`
 * @note 同一块中粘连多帧时全部解析，返回最后一帧状态。
 */
inline bool StatusScanner::feed(uint8_t addr, const uint8_t *data, size_t size, uint8_t &status)
{
  if (data == nullptr || size == 0U)
  {
    return false;
  }

  bool hit = false;
  for (size_t i = 0U; i < size; ++i)
  {
    if (!win.push(data[i]))
    {
      continue;
    }

    if (win.data[0] == addr && win.data[1] == 0x3A && reply_checksum_ok(win.data, sizeof(win.data), win.checksum))
    {
      status = win.data[2];
      win.clear();
      hit = true;
      // 不 return：同一块里的后续状态帧继续解析，最后命中的状态生效
    }
  }
  return hit;
}

/**
 * @brief 系统参数应答解析（可变长度帧；按功能码查长度，校验失败丢 1 字节重同步）
 */
inline bool ParamScanner::feed(uint8_t addr, const uint8_t *data, size_t size, EmmV5Data &out)
{
  if (data == nullptr || size == 0U)
  {
    return false;
  }

  bool hit = false;
  for (size_t i = 0U; i < size; ++i)
  {
    // 缓存满（理论上不会：最长 8 字节 + 重同步），丢最旧字节
    if (length >= sizeof(buffer))
    {
      for (uint8_t k = 1U; k < length; ++k)
      {
        buffer[k - 1U] = buffer[k];
      }
      --length;
    }
    buffer[length++] = data[i];

    // 反复尝试从缓存头解析完整帧；不匹配就丢 1 字节继续
    for (;;)
    {
      if (length < 2U)
      {
        break;
      }
      if (buffer[0] != addr)
      {
        for (uint8_t k = 1U; k < length; ++k)
        {
          buffer[k - 1U] = buffer[k];
        }
        --length;
        continue;
      }

      const uint8_t flen = param_frame_len(buffer[1]);
      if (flen == 0U)
      {
        for (uint8_t k = 1U; k < length; ++k)
        {
          buffer[k - 1U] = buffer[k];
        }
        --length;
        continue;
      }
      if (length < flen)
      {
        break; // 等后续字节
      }
      if (!reply_checksum_ok(buffer, flen, checksum))
      {
        for (uint8_t k = 1U; k < length; ++k)
        {
          buffer[k - 1U] = buffer[k];
        }
        --length;
        continue;
      }

      switch (buffer[1])
      {
        case 0x24:
          out.bus_voltage = be16(&buffer[2]);
          break;
        case 0x26:
          out.bus_current = be16(&buffer[2]);
          break;
        case 0x27:
          out.phase_current = be16(&buffer[2]);
          break;
        case 0x29:
          out.encoder_raw = static_cast<int32_t>(be16(&buffer[2]));
          break;
        case 0x30:
          out.pulse_count = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x31:
          out.encoder_cal = static_cast<int32_t>(be16(&buffer[2]));
          break;
        case 0x32:
          out.input_pulse = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x33:
          out.target_pos = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x34:
          out.set_pos = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x35:
          out.speed = static_cast<int16_t>(signed_mag(buffer[2], static_cast<uint32_t>(be16(&buffer[3]))));
          break;
        case 0x36:
          out.cur_pos = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x37:
          out.pos_error = signed_mag(buffer[2], be32(&buffer[3]));
          break;
        case 0x38:
          out.battery_volt = be16(&buffer[2]);
          break;
        case 0x39:
        {
          // Y42 温度：符号 00=负、01=正
          const int16_t mag = static_cast<int16_t>(buffer[3]);
          out.temperature   = (buffer[2] == 0U) ? static_cast<int16_t>(-mag) : mag;
          break;
        }
        case 0x3A:
          out.status_flag = buffer[2];
          break;
        case 0x3B:
          out.origin_flag = buffer[2];
          break;
        case 0x3C:
          out.origin_flag = buffer[2];
          out.status_flag = buffer[3];
          break;
        case 0x3D:
          out.pin_status = buffer[2];
          break;
        default:
          break;
      }

      const uint8_t rem = static_cast<uint8_t>(length - flen);
      for (uint8_t k = 0U; k < rem; ++k)
      {
        buffer[k] = buffer[flen + k];
      }
      length = rem;
      hit    = true;
    }
  }
  return hit;
}


/* ==================== */
/* ==================== MMCL 总帧编码 ==================== */

/**
 * @brief 把 MMCL 子命令打包成一帧总帧
 * @param target       总帧地址（通常 0 广播）
 * @param payload      子命令串（每条都是独立命令帧）
 * @param payload_size 子命令字节数
 * @param out          输出缓冲
 * @param out_capacity 输出缓冲容量
 * @return 总帧长度；0=参数非法或容量不足
 *
 * @note 总帧布局：地址(1) + 0xAA(1) + 总长度(2, 大端) + 子命令(N) + 0x6B(1)
 *       总长度包含头尾 5 字节；子命令里的地址仍是各电机自己的地址。
 *       说明书要求总帧一次发完；子命令最多 = 串口发送缓冲 − 5 字节（设备层按 BspUartT::TX_CAPACITY 算）。
 */
inline size_t build_multi_frame(uint8_t target, const uint8_t *payload, size_t payload_size, uint8_t *out, size_t out_capacity, Checksum checksum)
{
  if (payload == nullptr || payload_size == 0 || out == nullptr)
  {
    return 0;
  }

  const size_t total = payload_size + MULTI_OVERHEAD;

  // 总帧长度字段只有 2 字节；哪怕调用方给了大缓冲，也不能越过协议上限
  if (total > 0xFFFFU || total > out_capacity)
  {
    return 0;
  }

  out[0] = target;
  out[1] = MULTI_MARK;
  out[2] = static_cast<uint8_t>(total >> 8);
  out[3] = static_cast<uint8_t>(total);

  // payload 可能就在 out+4（调用方把子命令直接攒在总帧缓冲里），必须用 memmove
  memmove(out + 4U, payload, payload_size);
  out[4U + payload_size] = checksum_of(out, 4U + payload_size, checksum);

  return total;
}


/* ==================== */
/* ==================== 触发动作命令 ==================== */

/**
 * @brief 将当前位置清零
 * @param addr 电机地址
 * @return 帧：addr 0A 6D 6B
 *
 * @note 会同时清零位置角度、位置误差、脉冲数等。
 */
inline Frame zero_position(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x0A);
  f.append_u8(0x6D);
  f.seal();
  return f;
}

/**
 * @brief 修改控制模式
 * @param addr  电机地址
 * @param store true=存 flash，false=只本次生效
 * @param mode  0=关闭，1=开环，2=闭环(FOC)，3=脉冲/方向
 * @return 帧：addr 46 69 svF mode 6B
 */
inline Frame set_control_mode(uint8_t addr, bool store, uint8_t mode)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x46);
  f.append_u8(0x69);
  f.append_u8(store ? 0x01U : 0x00U);
  f.append_u8(mode);
  f.seal();
  return f;
}

/**
 * @brief 解除堵转保护
 * @param addr 电机地址
 * @return 帧：addr 0E 52 6B
 */
inline Frame clear_protection(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x0E);
  f.append_u8(0x52);
  f.seal();
  return f;
}


/**
 * @brief 重启电机（Y42）
 * @param addr 电机地址
 * @return 帧：addr 08 97 6B
 */
inline Frame reset_motor(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x08);
  f.append_u8(0x97);
  f.seal();
  return f;
}


/* ==================== */
/* ==================== 原点回零命令 ==================== */

/**
 * @brief 设置单圈回零的零点位置
 * @param addr  电机地址
 * @param store true=存储到 flash
 * @return 帧：addr 93 88 svF 6B
 */
inline Frame origin_set_zero(uint8_t addr, bool store)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x93);
  f.append_u8(0x88);
  f.append_u8(store ? 0x01U : 0x00U);
  f.seal();
  return f;
}

/**
 * @brief 触发回零
 * @param addr 电机地址
 * @param mode 回零模式
 * @param sync 多机同步标志（默认 false）
 * @return 帧：addr 9A o_mode snF 6B
 */
inline Frame origin_trigger_return(uint8_t addr, OriginMode mode, bool sync)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x9A);
  f.append_u8(static_cast<uint8_t>(mode));
  f.append_u8(sync ? 0x01U : 0x00U);
  f.seal();
  return f;
}

/**
 * @brief 强制中断并退出回零
 * @param addr 电机地址
 * @return 帧：addr 9C 48 6B
 */
inline Frame origin_interrupt(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x9C);
  f.append_u8(0x48);
  f.seal();
  return f;
}

/**
 * @brief 读取回零参数
 * @param addr 电机地址
 * @return 帧：addr 22 6B（应答为参数帧，可用 DeviceEmmv5GroupT::receive_raw 读取）
 */
inline Frame origin_read_params(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x22);
  f.seal();
  return f;
}

/**
 * @brief 修改回零参数
 * @return 帧：addr 4C AE svF o_mode o_dir o_vel16 o_tm32 sl_vel16 sl_ma16 sl_ms16 potF 6B
 */
inline Frame origin_modify_params(uint8_t addr, bool store, OriginMode mode, Direction dir, uint16_t rpm, uint32_t timeout_ms, uint16_t stall_rpm, uint16_t stall_current_ma, uint16_t stall_time_ms, bool power_on_trigger)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x4C);
  f.append_u8(0xAE);
  f.append_u8(store ? 0x01U : 0x00U);
  f.append_u8(static_cast<uint8_t>(mode));
  f.append_u8(static_cast<uint8_t>(dir));
  f.append_u16(rpm);
  f.append_u32(timeout_ms);
  f.append_u16(stall_rpm);
  f.append_u16(stall_current_ma);
  f.append_u16(stall_time_ms);
  f.append_u8(power_on_trigger ? 0x01U : 0x00U);
  f.seal();
  return f;
}

/**
 * @brief 读取碰撞回零返回角度（X42S/Y42）
 * @param addr 电机地址
 * @return 帧：addr 3F 6B（应答可用 receive_raw 读取）
 */
inline Frame origin_read_collision_angle(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x3F);
  f.seal();
  return f;
}

/**
 * @brief 修改碰撞回零返回角度（X42S/Y42）
 * @param addr         电机地址
 * @param store        是否存 flash
 * @param angle_0p1deg 返回角度（单位 0.1°）
 * @return 帧：addr 5C AC svF angle16 6B
 */
inline Frame origin_modify_collision_angle(uint8_t addr, bool store, uint16_t angle_0p1deg)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0x5C);
  f.append_u8(0xAC);
  f.append_u8(store ? 0x01U : 0x00U);
  f.append_u16(angle_0p1deg);
  f.seal();
  return f;
}


/* ==================== */
/* ==================== 运动控制命令 ==================== */

/**
 * @brief 电机使能/关闭
 * @param addr 电机地址
 * @param on   true=使能，false=关闭
 * @return 帧：addr F3 AB on 00 6B
 *
 * @note sync 字节固定写 0；本工程不使用多机同步模式。
 * @note 速度/位置命令在未使能时会返回“条件不满足”状态码（E2）。
 */
inline Frame enable(uint8_t addr, bool on)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xF3);
  f.append_u8(0xAB);
  f.append_u8(to_u8(on));
  f.append_u8(0U); // sync：固定 0
  f.seal();
  return f;
}

/**
 * @brief 速度模式
 * @param addr  电机地址
 * @param dir   0=CW，1=CCW
 * @param rpm   速度，0~5000 RPM
 * @param accel 加速度档位 0~255；0=直接启动
 * @return 帧：addr F6 dir rpm_H rpm_L accel 00 6B
 *
 * @note acc>0 时每提升 1 RPM 用时 (256-acc)*50us；
 *       acc=50 时 0→300 RPM 约 3.09s，移动时间要按这个公式估。
 * @note sync 字节固定写 0；本工程不使用多机同步模式。
 */
inline Frame velocity(uint8_t addr, Direction dir, uint16_t rpm, uint8_t accel)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xF6);
  f.append_u8(static_cast<uint8_t>(dir));
  f.append_u16(rpm);
  f.append_u8(accel);
  f.append_u8(0U); // sync：固定 0
  f.seal();
  return f;
}

/**
 * @brief 位置模式
 * @param addr   电机地址
 * @param dir    0=CW，1=CCW
 * @param rpm    速度，0~5000 RPM
 * @param accel  加速度档位 0~255
 * @param pulses 脉冲数，按 32 位原样写入；相对模式请用非负幅值 + dir，绝对模式可传带符号目标（补码）
 * @param mode   0=相对上一目标，1=绝对，2=相对当前位置（部分 Y42 固件支持）
 * @return 帧：addr FD dir rpm_H rpm_L accel clk3 clk2 clk1 clk0 mode 00 6B
 *
 * @note 相对模式参考“上一输入目标位置”，不是当前实时位置；
 *       绝对模式目标为 0 时表示回位置零点，方向字节通常被忽略。
 * @note 同步标志字节（snF）固定写 0：本工程不使用多机同步。
 */
inline Frame position(uint8_t addr, Direction dir, uint16_t rpm, uint8_t accel, int32_t pulses, PositionMode mode)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xFD);
  f.append_u8(static_cast<uint8_t>(dir));
  f.append_u16(rpm);
  f.append_u8(accel);
  f.append_u32(static_cast<uint32_t>(pulses));
  f.append_u8(static_cast<uint8_t>(mode));
  f.append_u8(0x00U); // snF：固定 0（不使用多机同步）
  f.seal();
  return f;
}

/**
 * @brief 设置快速位置模式参数
 * @param addr  电机地址
 * @param rpm   速度，0~5000 RPM
 * @param accel 加速度档位 0~255
 * @param mode  0=相对，1=绝对
 * @return 帧：addr F1 rpm_H rpm_L accel mode 00 6B
 *
 * @note 只设置参数，不产生运动；后续 quick_position() 使用这组参数。
 * @note sync 字节固定写 0；本工程不使用多机同步模式。
 */
inline Frame quick_position_params(uint8_t addr, uint16_t rpm, uint8_t accel, PositionMode mode)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xF1);
  f.append_u16(rpm);
  f.append_u8(accel);
  f.append_u8(static_cast<uint8_t>(mode));
  f.append_u8(0U); // sync：固定 0
  f.seal();
  return f;
}

/**
 * @brief 快速位置控制
 * @param addr   电机地址
 * @param pulses 带符号脉冲数；16 细分下 ±3200 = ±1 圈
 * @return 帧：addr FC clk3 clk2 clk1 clk0 6B
 *
 * @note 使用 quick_position_params() 设置的转速/加速度/相对绝对模式。
 */
inline Frame quick_position(uint8_t addr, int32_t pulses)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xFC);
  f.append_u32(static_cast<uint32_t>(pulses));
  f.seal();
  return f;
}

/**
 * @brief 立即停止
 * @param addr 电机地址
 * @return 帧：addr FE 98 00 6B
 *
 * @note 速度模式和位置模式都可用，属于紧急刹车。
 * @note sync 字节固定写 0；本工程不使用多机同步模式。
 */
inline Frame stop(uint8_t addr)
{
  Frame f;
  f.append_u8(addr);
  f.append_u8(0xFE);
  f.append_u8(0x98);
  f.append_u8(0U); // sync：固定 0
  f.seal();
  return f;
}

/* ==================== */
/* ==================== 读取系统参数命令 ==================== */

/**
 * @brief 读取一次系统参数
 * @param addr  电机地址
 * @param param 参数类型（功能码见 sys_param_code）
 * @return 帧：addr code 6B
 *
 * @note 回复格式随参数不同：
 *       电压/电流/编码器：无符号多字节；
 *       位置/速度：符号字节(0=正,1=负) + 数值；
 *       位置类一圈对应 65536，角度 = value * 360 / 65536。
 */
inline Frame read(uint8_t addr, SystemParam param)
{
  const uint8_t code = sys_param_code(param);

  // 非法枚举不拼帧：返回空 Frame，由设备层 _send() 转为 BAD_ARG
  if (code == 0U)
  {
    return Frame {};
  }

  Frame f;
  f.append_u8(addr);
  f.append_u8(code);
  f.seal();
  return f;
}


/* ==================== */

} // namespace emmv5

#endif // __EMMV5_PROTOCOL_HPP__
