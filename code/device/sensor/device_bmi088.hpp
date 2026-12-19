/**
 * @file device_bmi088.hpp
 * @author ChoseB
 * @brief BMI088 六轴 IMU 设备驱动（加速度计 + 陀螺仪，SPI）
 * @version 0.1
 * @date 2026-10-20
 *
 * @copyright Copyright (c) 2026
 *
 * @details BMI088 是两颗独立的芯片：加速度计与陀螺仪各有片选、各有寄存器表，挂在同一条 SPI 总线上。
 *          本类绑定两个 BspSpiDevice（不拥有），负责上电配置、读数换算、姿态解算与数据就绪中断计数。
 *          与 DjiMotor 一样，读数存在对象内部并由库自动刷新：Config::auto_update = true（默认）时，init() 建一个内部任务，
 *          每次陀螺仪数据就绪就刷新一帧（没接数据就绪中断时自动改为按 tick 轮询，见下面“刷新节奏”）；用户直接读 snapshot() / get_data()（IMU 通用数据 ImuData，imu_definition.hpp；两者都是同一帧的拷贝）、
 *          get_raw_data()（寄存器原始值）、get_temperature()（芯片温度）。
 *          Config::attitude = true（默认）时，内部任务每帧再用 VQF（algorithm/observer/vqf.hpp，六轴：陀螺仪 + 加速度计，带陀螺仪零偏估计）
 *          解算姿态，和 gyro / acc 一起写进 ImuData 的 quaternion / euler_angle / euler_radian。
 *          安装方向旋转、温控不在这里（属于上层）。
 *
 * @note 用法（自动刷新，默认）：
 *
 *   // 1) 两个片选设备（见 bsp_spi.hpp）；加速度计读寄存器时地址后有 1 个无效字节
 *   BspSpiDevice bmi088_acc_spi(bsp_spi2, {GYRO_ACC_CS_GPIO_Port, GYRO_ACC_CS_Pin, 0x80U, 1U});
 *   BspSpiDevice bmi088_gyro_spi(bsp_spi2, {GYRO_GYRO_CS_GPIO_Port, GYRO_GYRO_CS_Pin, 0x80U, 0U});
 *
 *   // 2) 设备实例：{加速度计量程, 陀螺仪量程, 加速度计 ODR, 陀螺仪 ODR / 带宽, 是否开数据就绪中断, 是否自动刷新, 是否解算姿态}
 *   DeviceBmi088 imu_bmi088(bmi088_acc_spi, bmi088_gyro_spi, {DeviceBmi088::AccRange::G24, DeviceBmi088::GyroRange::DPS2000});
 *
 *   // 3) 初始化阶段，SPI 总线与两个片选设备之后（自动刷新任务在这里创建，调度器启动、system_start() 之后开始刷新）
 *   ICBSP_CHECK(imu_bmi088.init() == Status::OK);
 *
 *   // 4) 数据就绪中断（可选）：库不占用 HAL_GPIO_EXTI_Callback（宿主的按键等也用 EXTI），由宿主转调。
 *   //    没接 / 没转调时自动刷新任务按 tick 轮询（默认配置同样是 1000 Hz，姿态照常解算）
 *   extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin)
 *   {
 *     BaseType_t woken = pdFALSE;
 *     if (pin == GYRO_ACC_INT_Pin)  imu_bmi088.on_acc_drdy_isr(&woken);
 *     if (pin == GYRO_GYRO_INT_Pin) imu_bmi088.on_gyro_drdy_isr(&woken);
 *     portYIELD_FROM_ISR(woken);
 *   }
 *
 *   // 5) 取数据（任意任务）：snapshot() 拷一份同一帧的数据
 *   ImuData d;
 *   imu_bmi088.snapshot(d);  // d.gyro.x / y / z rad/s（本体系），d.acc.x / y / z m/s²，d.euler_angle 度，d.quaternion w/x/y/z
 *   float t = imu_bmi088.get_temperature(); // °C
 *
 *   // 6) 想跟着数据节奏走（例如姿态解算）：attach_task() 后，每刷新一次就收到 UPDATED_BIT
 *   imu_bmi088.attach_task(xTaskGetCurrentTaskHandle());
 *   xTaskNotifyWait(0U, DeviceBmi088::UPDATED_BIT, nullptr, portMAX_DELAY);
 *
 * @note 手动刷新：Config::auto_update = false 时不建任务，attach_task() 的任务在数据就绪中断里收到 ACC_DRDY_BIT / GYRO_DRDY_BIT，
 *       由调用方自己 update()。临时对象（测试里切量程等）必须用手动模式。手动模式不解算姿态（update() 只刷新读数）。
 * @note 刷新节奏（自动模式，读数与姿态同一节奏）：
 *       - 有陀螺仪数据就绪中断：每个样本一帧，频率 = 陀螺仪 ODR。
 *       - 没有中断（drdy_int = false、INT3 没接、宿主没转调 EXTI，或运行中断了）：等 10 ms（低 ODR 时 3 个 ODR 周期）没等到就转为轮询，
 *         频率 = min(陀螺仪 ODR, configTICK_RATE_HZ)，即默认 1000 Hz；中断一来自动切回。当前方式看 is_polling()。
 *       - 轮询与芯片采样不同步：读数最多旧一个 ODR 周期，偶尔重复或漏掉一个样本；ODR 2000 Hz 时每 tick 只能读到两个样本里的一个。
 * @note 自动刷新的负载：每次 update() 约 75 µs（-O2）~ 140 µs（-O0）；默认陀螺仪 1000 Hz（HZ1000_BW116）时约占 CPU 7.5%~14%，
 *       改成 2000 Hz（HZ2000_BW230 / HZ2000_BW532）翻倍，嫌高可以再调低。任务优先级 / 栈深见 ICBSP_BMI088_TASK_PRIORITY / ICBSP_BMI088_TASK_STACK。
 *       姿态解算另加每帧一次 VQF 双精度更新（H7 有双精度 FPU）。
 * @warning 自动刷新的对象 init() 成功后必须存活到系统停止（内部任务持有它的指针），和 DjiMotor 一样。
 *
 * @note 姿态（Config::attitude）：
 *       - 坐标系：VQF 的六轴姿态，参考系 z 轴竖直向上、航向（yaw 零点）为上电时任意值；没有磁力计，yaw 会随零偏估计残差慢慢漂。
 *         quaternion 为“芯片本体 → 参考系”的旋转（w / x / y / z），欧拉角按 Z-Y-X（yaw → pitch → roll）分解，与 gyro.z / y / x 同轴。
 *         注意 pitch 是绕芯片 Y 轴的右手转角：芯片 X 轴朝上抬时为负。pitch = ±90° 处 yaw / roll 万向节锁，控制请用四元数（algorithm/math/quaternion.hpp）。
 *       - 节奏：VQF 每步固定积分一个陀螺仪 ODR 周期。有中断时步数 = 数据就绪次数；轮询时步数按经过的 tick 数折算，积分总时长跟 MCU 时钟一致。
 *         两次刷新之间漏掉的样本按最新一帧补积分，漏帧数见 get_attitude_skip_count()。
 *       - 收敛：上电后倾角约在 tauAcc（3 s）量级内收敛；陀螺仪零偏在静止约 1.5 s 后开始快速估计，静止上电最稳。
 *       - get_data().gyro 仍是未去零偏的原始换算值；姿态内部用的是去零偏后的角速度。
 *
 * @note 坐标轴为芯片本体坐标（数据手册 X / Y / Z），安装方向的旋转由上层处理：
 *       acc.x / y / z = 芯片 X / Y / Z；gyro.x / y / z = 绕芯片 X / Y / Z 的角速度。
 * @note init() 需要等待芯片复位 / 上电（共约 100 ms）：调度器启动前用 DWT 忙等（bsp_dwt，不依赖 HAL 时基中断的优先级，评审 A3），之后用 vTaskDelay()。
 * @warning 读写接口内部要取 SPI 总线锁、阻塞等传输完成，只能在任务上下文调用（init() 也可在调度器启动前调用）。
 */

#ifndef __DEVICE_BMI088_HPP__
#define __DEVICE_BMI088_HPP__

#include "bsp/bsp_series.hpp" // IWYU pragma: keep（HAL 模块开关 / 系列桥接）

// 宿主工程没在 CubeMX 里开 SPI（HAL_SPI_MODULE_ENABLED 未定义）时，本模块整体不参与编译
#ifdef HAL_SPI_MODULE_ENABLED

#include <stdint.h>

#include "FreeRTOS.h" // IWYU pragma: keep
#include "semphr.h"   // IWYU pragma: keep（_run_lock）
#include "task.h"     // IWYU pragma: keep（TaskHandle_t）

#include "bsp/bsp_spi.hpp"        // 两个片选设备
#include "service/definition/imu_definition.hpp" // IMU 通用数据
#include "service/system/status.hpp"         // 统一状态码、EventState

class VQF; // algorithm/observer/vqf.hpp：姿态解算，只在 .cpp 里用


/**
 * @brief BMI088 寄存器原始值（补码），BMI088 特有；换算后的物理量见 ImuData
 */
struct Bmi088RawData
{
  int16_t acc[3];    ///< ACC_X/Y/Z
  int16_t gyro[3];   ///< RATE_X/Y/Z
  int16_t temp;      ///< 11 位温度值（已符号扩展）
  uint8_t saturated; ///< 本帧顶到满量程（32767 / -32768）的轴：bit0~2 = 加速度 X/Y/Z，bit3~5 = 角速度 X/Y/Z；非 0 时该轴读数被截断
};


/** @brief BMI088 设备类（不拥有 SPI 设备；自动刷新模式下 init() 创建一个内部任务） */
class DeviceBmi088
{
public:
  /* ==================== 配置 ==================== */

  /** @brief 加速度计量程（枚举值 = ACC_RANGE 寄存器值） */
  enum class AccRange : uint8_t
  {
    G3  = 0x00U, ///< ±3 g
    G6  = 0x01U, ///< ±6 g
    G12 = 0x02U, ///< ±12 g
    G24 = 0x03U, ///< ±24 g
  };

  /** @brief 陀螺仪量程（枚举值 = GYRO_RANGE 寄存器值） */
  enum class GyroRange : uint8_t
  {
    DPS2000 = 0x00U, ///< ±2000 °/s
    DPS1000 = 0x01U, ///< ±1000 °/s
    DPS500  = 0x02U, ///< ±500 °/s
    DPS250  = 0x03U, ///< ±250 °/s
    DPS125  = 0x04U, ///< ±125 °/s
  };

  /** @brief 加速度计输出数据率（枚举值 = ACC_CONF 的 ODR 位；滤波固定为 normal） */
  enum class AccOdr : uint8_t
  {
    HZ12_5 = 0x05U, ///< 12.5 Hz
    HZ25   = 0x06U, ///< 25 Hz
    HZ50   = 0x07U, ///< 50 Hz
    HZ100  = 0x08U, ///< 100 Hz
    HZ200  = 0x09U, ///< 200 Hz
    HZ400  = 0x0AU, ///< 400 Hz
    HZ800  = 0x0BU, ///< 800 Hz
    HZ1600 = 0x0CU, ///< 1600 Hz
  };

  /** @brief 陀螺仪输出数据率 / 滤波带宽（枚举值 = GYRO_BANDWIDTH 寄存器值） */
  enum class GyroOdr : uint8_t
  {
    HZ2000_BW532 = 0x00U, ///< 2000 Hz，带宽 532 Hz
    HZ2000_BW230 = 0x01U, ///< 2000 Hz，带宽 230 Hz
    HZ1000_BW116 = 0x02U, ///< 1000 Hz，带宽 116 Hz
    HZ400_BW47   = 0x03U, ///< 400 Hz，带宽 47 Hz
    HZ200_BW23   = 0x04U, ///< 200 Hz，带宽 23 Hz
    HZ100_BW12   = 0x05U, ///< 100 Hz，带宽 12 Hz
    HZ200_BW64   = 0x06U, ///< 200 Hz，带宽 64 Hz
    HZ100_BW32   = 0x07U, ///< 100 Hz，带宽 32 Hz
  };

  /** @brief 设备配置（聚合，可用指定初始化） */
  struct Config
  {
    AccRange  acc_range   = AccRange::G24;        ///< 加速度计量程
    GyroRange gyro_range  = GyroRange::DPS2000;   ///< 陀螺仪量程
    AccOdr    acc_odr     = AccOdr::HZ1600;       ///< 加速度计输出数据率
    GyroOdr   gyro_odr    = GyroOdr::HZ1000_BW116;///< 陀螺仪输出数据率 / 带宽
    bool      drdy_int    = true;                 ///< true = 加速度计 INT1、陀螺仪 INT3 输出数据就绪（推挽、高有效、对应 EXTI 上升沿）
    bool      auto_update = true;                 ///< true = init() 建内部任务，每次陀螺仪数据就绪自动 update()（没有中断时按 tick 轮询）；false = 调用方自己 update()
    bool      attitude    = true;                 ///< true = 内部任务每帧用 VQF 解算姿态，写 ImuData 的四元数 / 欧拉角；只在 auto_update 下生效
  };

  static constexpr uint32_t ACC_DRDY_BIT  = 1UL << 0; ///< 手动模式下 attach_task() 的任务通知位：加速度计数据就绪
  static constexpr uint32_t GYRO_DRDY_BIT = 1UL << 1; ///< 手动模式下 attach_task() 的任务通知位：陀螺仪数据就绪
  static constexpr uint32_t UPDATED_BIT   = 1UL << 2; ///< 自动模式下 attach_task() 的任务通知位：内部任务刚刷新完一帧

  /* ==================== */
  /* ==================== 构造与初始化 ==================== */

  /** @brief 必须绑定两个 SPI 设备，禁用默认构造 */
  DeviceBmi088() = delete;

  /**
   * @brief 构造函数（只做赋值）
   * @param acc  加速度计片选设备（read_dummy 必须为 1）
   * @param gyro 陀螺仪片选设备（read_dummy 必须为 0）
   * @param cfg  量程、数据率、中断
   */
  DeviceBmi088(BspSpiDevice &acc, BspSpiDevice &gyro, const Config &cfg);

  /**
   * @brief 上电配置：加速度计切到 SPI 模式（一次假读）→ 两颗软复位 → 校验芯片 ID
   *        → 加速度计上电 → 量程 / 数据率 → 数据就绪中断 → 回读校验
   *
   * @note 在初始化阶段调用（SPI 总线与两个片选设备 init() 之后）；可以重复调用（重新复位、重新配置），
   *       期间自动刷新任务跳过刷新。自动模式下第一次成功时创建内部任务与姿态解算器（之后不再重复创建，重复 init() 时姿态从头解算）。
   *
   * @return OK=成功；NOT_INIT=SPI 设备未 init；IO_ERROR=芯片 ID 不对（没焊 / 接错 / 片选接反）、配置回读不一致、
   *         刷新任务创建失败或姿态解算器分配失败；TIMEOUT=SPI 传输超时
   */
  Status init();

  /* ==================== */
  /* ==================== 读数 ==================== */

  /**
   * @brief 经 SPI 读一组加速度、角速度、温度，刷新原始值并按当前量程换算到内部数据
   *
   * @param timeout_ms 每次寄存器读取等总线锁、等传输完成的上限；与别的高优先级任务共用总线的低优先级任务应传更长的值（见 bsp_spi.hpp）
   * @return OK=已刷新；NOT_INIT=init() 没成功过；其余同 BspSpiDevice::read_reg()（失败时内部数据保持上一次的值）
   *
   * @note 只写 ImuData 的 gyro / acc，四元数与欧拉角保持原值（手动模式下一直是 0，不代表实际姿态）；
   *       姿态只由自动刷新任务解算（见文件头“姿态”）。
   * @note 自动模式下由内部任务调用，用户一般不用调；手动调用也安全（总线锁 + 临界区），但那一帧不进姿态解算。
   */
  Status update(uint32_t timeout_ms = ICBSP_SPI_TRANSFER_TIMEOUT_MS);

  /**
   * @brief 拷贝一份同一帧的数据（临界区内拷贝，跨任务读用它）
   * @param data 换算后的 IMU 通用数据
   * @param raw  可选：同一帧的寄存器原始值；nullptr = 不要
   * @note “同一帧”指同一次刷新：加速度、角速度、温度是同一次刷新里分三次片选读的，不是同一采样时刻
   *       （两颗芯片本来也不同步，相差最多约一个 ODR 周期）（F8）。
   */
  void snapshot(ImuData &data, Bmi088RawData *raw = nullptr) const;

  /**
   * @brief 获取 IMU 通用数据（同一帧的拷贝，同 snapshot()）
   * @return ImuData 的值拷贝，在临界区内取得，各字段来自同一帧。
   * @note 原来返回内部数据的实时引用，自动刷新时多个字段可能来自相邻两帧（调用方容易漏掉 @warning），现在改为值拷贝。
   *       拷贝一百多字节、在临界区内完成；高频读取多个字段时仍建议先 snapshot() 到局部变量再用。
   */
  ImuData get_data() const
  {
    ImuData data;
    snapshot(data);
    return data;
  }

  /**
   * @brief 获取 BMI088 寄存器原始值（同一帧的拷贝，同 snapshot() 的 raw）
   * @return Bmi088RawData 的值拷贝，在临界区内取得。
   */
  Bmi088RawData get_raw_data() const
  {
    ImuData       data;
    Bmi088RawData raw;
    snapshot(data, &raw);
    return raw;
  }

  /** @brief 芯片温度，单位：°C（芯片约每 1.28 s 更新一次；update() 成功过之前为 0） */
  float get_temperature() const
  {
    return _temperature;
  }

  /**
   * @brief 加速度计饱和帧数：update() 读到任一轴为 32767 / -32768 的累计次数（只增不减）
   * @note 剧烈冲击下持续增加说明量程不够（默认 ±24 g 已是最大档）。
   */
  uint32_t get_acc_saturation_count() const
  {
    return _acc_sat_cnt;
  }

  /** @brief 陀螺仪饱和帧数（同上；±2000 °/s 是最大档） */
  uint32_t get_gyro_saturation_count() const
  {
    return _gyro_sat_cnt;
  }

  /** @brief update() 成功次数（自动 + 手动，只增不减）；自动模式下的增速就是刷新 / 姿态解算频率（默认约 1000 次/秒） */
  uint32_t get_update_count() const
  {
    return _update_cnt;
  }

  /** @brief update() 失败次数（只增不减；重新 init 期间的 NOT_INIT 也算） */
  uint32_t get_update_fail_count() const
  {
    return _update_fail_cnt;
  }

  /** @brief 最近一次 update() 的返回值 */
  /**
   * @brief 本 IMU 在 EventState 默认树里的节点（第三层，挂在所用 SPI 的总线节点下）
   * @return `is_running()` = init() 成功；`get_error_bits()` 记着出过的读帧错误（粘滞）
   */
  const EventState &get_state() const
  {
    return _state;
  }

  /**
   * @brief init() 失败的诊断：失败次数与最近一次失败处的源码行号（device_bmi088.cpp），定位是哪一步出错（阶段 3）
   */
  uint32_t get_init_fail_count() const
  {
    return _init_fail_cnt;
  }
  uint32_t get_init_fail_line() const
  {
    return _init_fail_line;
  }

  Status get_last_status() const
  {
    return _last_status;
  }

  /**
   * @brief 姿态漏帧数（只增不减）：有中断时 = 两次刷新之间多出来的数据就绪次数；轮询时 = 错过的轮询周期数
   * @note 漏掉的样本按最新一帧补积分，偶尔几次无妨（上电后由等中断转为轮询时会固定记几次）；
   *       持续增加说明内部任务跟不上（优先级太低、ODR 太高或单帧耗时超过一个周期）。
   */
  uint32_t get_attitude_skip_count() const
  {
    return _attitude_skip_cnt;
  }

  /**
   * @brief 姿态是否已经解算过（自 init() 起至少一帧）
   * @note 没解算过时 ImuData 的四元数是单位四元数、欧拉角是 0，不代表实际姿态；姿态控制要先等它为 true（F1）。
   *       手动模式或 Config::attitude = false 时恒为 false。
   */
  bool is_attitude_ready() const
  {
    return _attitude_ready;
  }

  /** @brief 自动刷新现在是否按 tick 轮询（没收到陀螺仪数据就绪中断）；false = 由中断驱动，或还没开始刷新 */
  bool is_polling() const
  {
    return _polling;
  }

  /* ==================== */
  /* ==================== 数据就绪中断 ==================== */

  /**
   * @brief 绑定一个任务接收通知（eSetBits）
   * @note 自动模式：内部任务每成功刷新一帧给它置 UPDATED_BIT；手动模式：数据就绪中断里给它置 ACC_DRDY_BIT / GYRO_DRDY_BIT。
   * @param task 任务句柄；nullptr = 解绑
   */
  void attach_task(TaskHandle_t task);

  /**
   * @brief 加速度计数据就绪（INT1 上升沿，宿主 EXTI 回调里转调）：计数；手动模式下通知绑定的任务
   * @note 自动模式只按陀螺仪节奏刷新，这个中断只计数（get_acc_drdy_count()）：不需要计数时宿主可以不转调，
   *       或者在 CubeMX 里不开 INT1 对应的 EXTI，省掉每秒约 1600 次中断（F8）。
   */
  void on_acc_drdy_isr(BaseType_t *pxHigherPriorityTaskWoken);

  /** @brief 陀螺仪数据就绪（INT3 上升沿，宿主 EXTI 回调里转调）：计数；自动模式下唤醒内部任务，手动模式下通知绑定的任务 */
  void on_gyro_drdy_isr(BaseType_t *pxHigherPriorityTaskWoken);

  /** @brief 加速度计数据就绪中断累计次数 */
  uint32_t get_acc_drdy_count() const
  {
    return _acc_drdy_cnt;
  }

  /** @brief 陀螺仪数据就绪中断累计次数 */
  uint32_t get_gyro_drdy_count() const
  {
    return _gyro_drdy_cnt;
  }

  /* ==================== */

private:
  /** @brief 至少等 ms 毫秒：调度器启动前 DWT 忙等（bsp_dwt 没起来时退回 HAL_Delay()），之后 vTaskDelay(ticks + 1)（vTaskDelay(n) 可能只等 n − 1 ms 多一点） */
  static void delay_ms(uint32_t ms);

  /**
   * @brief 写一个寄存器后读回比对（只比 mask 里的位）；不一致返回 IO_ERROR
   * @note 写后等 1 ms：加速度计在挂起模式下两次写之间至少要隔 450 µs。
   */
  static Status write_verify(BspSpiDevice &dev, uint8_t reg, uint8_t value, uint8_t mask = 0xFFU);

  /** @brief 原始值按当前量程换算（纯计算） */
  void convert(const Bmi088RawData &raw, ImuData &data, float &temperature) const;

  /**
   * @brief 读一帧、换算，可选解算姿态，最后一次性写回内部数据；并计数
   * @param gyro_steps 姿态解算要积分的陀螺仪样本数；0 = 不解算（手动 update()、这一帧还不满一个 ODR 周期）
   */
  Status refresh(uint32_t timeout_ms, uint32_t gyro_steps);

  /** @brief refresh() 的读取、换算与写回部分（计数在 refresh() 里） */
  Status read_frame(uint32_t timeout_ms, uint32_t gyro_steps);

  /** @brief 用本帧 gyro / acc 推进 VQF（陀螺仪积分 gyro_steps 次），把四元数与欧拉角填进 data */
  void solve_attitude(ImuData &data, uint32_t gyro_steps);

  /** @brief 自动刷新任务入口（参数为 this） */
  static void task_entry(void *argument);

  /** @brief 自动刷新任务主循环：等陀螺仪数据就绪（没有中断时按 tick 轮询）→ 刷新（+ 姿态）→ 通知绑定的任务 */
  void run();

  BspSpiDevice &_acc;  ///< 加速度计片选设备
  BspSpiDevice &_gyro; ///< 陀螺仪片选设备
  Config        _cfg;  ///< 配置

  ImuData       _data        = ImuData();       ///< IMU 通用数据（只填 gyro / acc）
  Bmi088RawData _raw_data    = Bmi088RawData(); ///< 寄存器原始值
  float         _temperature = 0.0f;            ///< 芯片温度 (°C)

  uint32_t _acc_sat_cnt  = 0U; ///< 加速度计饱和帧数
  uint32_t _gyro_sat_cnt = 0U; ///< 陀螺仪饱和帧数

  float _acc_scale  = 0.0f; ///< 原始值 → m/s²（init() 按量程算好）
  float _gyro_scale = 0.0f; ///< 原始值 → rad/s
  bool  _init       = false; ///< init() 是否成功过

  volatile uint32_t _update_cnt        = 0U;         ///< update() 成功次数
  volatile uint32_t _update_fail_cnt   = 0U;         ///< update() 失败次数
  EventState        _state;                         ///< 默认树节点（Q6）
  volatile uint32_t _init_fail_cnt  = 0U; ///< init() 失败次数
  volatile uint32_t _init_fail_line = 0U; ///< 最近一次失败处的源码行号

  /** @brief 记下失败位置后原样返回状态码 */
  Status init_fail(Status st, uint32_t line)
  {
    _init_fail_cnt  = _init_fail_cnt + 1U;
    _init_fail_line = line;
    return st;
  }
  volatile Status   _last_status       = Status::OK; ///< 最近一次 update() 的结果
  volatile uint32_t _attitude_skip_cnt = 0U;         ///< 姿态漏帧数
  volatile bool     _attitude_ready    = false;      ///< 自 init() 起是否解算过姿态
  volatile bool     _polling           = false;      ///< 自动刷新是否在轮询（没有数据就绪中断）

  SemaphoreHandle_t _run_lock = nullptr; ///< 自动刷新任务的一次刷新与 init() 互斥（F8：重新 init 时不和正在解算的那一帧并发改 VQF / 芯片）

  /** @brief init() 的实际步骤（init() 持 _run_lock 调用它） */
  Status init_locked();

  VQF *_vqf = nullptr; ///< 姿态解算器（auto_update 且 attitude 时 init() 分配，之后不释放）

  TaskHandle_t volatile _worker        = nullptr; ///< 自动刷新任务（auto_update 且 init() 成功后才有）
  TaskHandle_t volatile _notify_task   = nullptr; ///< attach_task() 绑定的任务
  volatile uint32_t     _acc_drdy_cnt  = 0;       ///< INT1 次数
  volatile uint32_t     _gyro_drdy_cnt = 0;       ///< INT3 次数
};

#endif // HAL_SPI_MODULE_ENABLED

#endif // __DEVICE_BMI088_HPP__
