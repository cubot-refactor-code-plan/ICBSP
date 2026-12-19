/**
 * @file bsp_gpio_exti.hpp
 * @author Rh
 * @brief GPIO 外部中断输入：引脚绑定、边沿计数、可挂一个 ISR 处理函数
 * @version 0.1
 * @date 2026-12-01
 *
 * @copyright Copyright (c) 2026
 *
 * @details
 * 本层只做三件事：绑引脚、记边沿、把中断转给注册的处理函数。
 * 消抖、长短按、有效电平这些语义都不在这里，由 `device/input/device_key.hpp`
 * 的 `DeviceKeyT<INPUT>` 在任务上下文里做（`INPUT = BspGpioExti` 时读边沿计数）。
 *
 * @note 触发的计数方式：**中断触发一次计一次**（`get_edges()` 单调递增），
 *       同时记下最近一次边沿的系统 tick（`get_last_tick()`），方便上层按时间判定。
 *
 * @note 处理函数是可选的两个弱绑定（函数指针 + ctx），默认不注册：
 *       - `DeviceKeyT` 不注册，它只读 `get_edges()`；
 *       - BMI088 这类要在中断里唤醒任务的设备，用 `set_isr_handler()`
 *         把 `on_acc_drdy_isr` / `on_gyro_drdy_isr` 挂上来。
 *       处理函数里不得阻塞，`woken` 交给 `HAL_GPIO_EXTI_Callback` 末尾的
 *       `portYIELD_FROM_ISR`。
 *
 * @note `init()` 会核对本实例在 `ICBSP_EXTI_INSTANCES` 清单里、且清单里只有自己
 *       绑这个引脚；不满足返回 `BAD_ARG`。两个实例绑同一引脚时，中断只会交给
 *       前一个，直接按配置错误拒绝更省事。
 *
 * @warning `HAL_GPIO_EXTI_Callback` 由本层的 `bsp_gpio_exti.cpp` 强定义，
 *          宿主不能重复定义；清单外引脚的 EXTI 转到弱函数
 *          `icbsp_unhandled_exti()`，宿主按需实现。
 */

#ifndef __BSP_GPIO_EXTI_HPP__
#define __BSP_GPIO_EXTI_HPP__

#include "bsp/bsp_series.hpp" // IWYU pragma: keep（HAL 模块开关 / GPIO_TypeDef）

// 宿主工程没在 CubeMX 里开 GPIO（HAL_GPIO_MODULE_ENABLED 未定义）时，本模块整体不参与编译
#ifdef HAL_GPIO_MODULE_ENABLED


#  include <stdint.h>

#  include "FreeRTOS.h" // IWYU pragma: keep（BaseType_t）

#  include "service/system/status_code.hpp" // 统一状态码


/**
 * @brief GPIO 外部中断输入
 *
 * @note 构造是 constexpr，板级实例在宿主 `board_cfg.hpp` 写成 `inline` 全局变量，
 *       由 `tools/integrate.py` 按 `.ioc` 里带标签的 EXTI 引脚生成。
 */
class BspGpioExti
{
public:
  /* ==================== 公有接口 ==================== */

  /**
   * @brief 引脚配置
   *
   * @note 聚合体：可用指定初始化器 `{.port = GPIOx, .pin = GPIO_PIN_y}`。
   */
  struct Config
  {
    GPIO_TypeDef *port = nullptr; ///< GPIO 端口 (GPIOA / GPIOB / ...)
    uint16_t      pin  = 0U;      ///< 引脚掩码 (GPIO_PIN_x)
  };

  /** @brief 构造：只保存端口 / 引脚，硬件由 CubeMX 的 MX_GPIO_Init() 配置 */
  constexpr explicit BspGpioExti(const Config &cfg) :
    _port(cfg.port), _pin(cfg.pin)
  {
  }

  /**
   * @brief 校验引脚并确认自己在清单里
   *
   * @return Status OK=绑定成功；BAD_ARG=端口 / 引脚非法，或清单里没有 / 重复绑同一引脚
   */
  Status init() const;

  /**
   * @brief 注册中断处理函数（可选，默认不注册）
   *
   * @tparam T 设备类型，由 handler 与 ctx 推导；两者类型对不上时编译报错
   * @param handler 处理函数，签名 `void handler(T *ctx, BaseType_t *woken)`
   * @param ctx     回调时原样传回的上下文（设备对象指针）
   *
   * @note 处理函数在中断上下文执行：不得阻塞，`woken` 交给 `portYIELD_FROM_ISR`。
   * @note 注册后本实例按“唤醒型”处理：不再更新 `get_last_tick()`（见该接口说明）。
   *       要退回只计数模式用 `clear_isr_handler()`。
   */
  template <typename T>
  void set_isr_handler(void (*handler)(T *ctx, BaseType_t *woken), T *ctx)
  {
    // 调用约定完全相同（ARM AAPCS），这里的转换只用于存储；调用前已经按真实类型还原
    _handler = reinterpret_cast<IsrHandler>(handler);
    _ctx     = static_cast<void *>(ctx);
  }

  /** @brief 取消注册，回到只计数模式（按键等自己取边沿的消费者） */
  void clear_isr_handler()
  {
    _handler = nullptr;
    _ctx     = nullptr;
  }

  /* ==================== */

  /* ==================== 查询 ==================== */

  /** @brief GPIO 端口 */
  GPIO_TypeDef *get_port() const { return _port; }

  /** @brief 引脚掩码 */
  uint16_t get_pin() const { return _pin; }

  /** @brief 当前电平（原始电平，true = 高；有效电平语义由上层处理） */
  bool get_level() const { return (HAL_GPIO_ReadPin(_port, _pin) != GPIO_PIN_RESET); }

  /** @brief 累计触发次数（每进一次中断加一） */
  uint32_t get_edges() const { return _edges; }

  /**
   * @brief 最近一次边沿的系统 tick
   *
   * @note 只在**未注册**处理函数时更新（计数型消费者需要时间戳）；
   *       注册了处理函数的唤醒型设备不付这次 tick 读取。
   */
  uint32_t get_last_tick() const { return _last_tick; }

  /* ==================== */

  /* ==================== 中断 ==================== */

  /**
   * @brief 中断入口：计数；注册了处理函数就转调，否则记 tick
   *
   * @param woken 交给 `portYIELD_FROM_ISR` 的唤醒标志
   *
   * @note 由上层的 `HAL_GPIO_EXTI_Callback()` 按清单调用，业务代码不要直接调。
   * @note 两条路径只走一条：唤醒型（有处理函数）不读 tick，计数型（无处理函数）读。
   */
  void on_exti_isr(BaseType_t *woken);

  /* ==================== */
private:
  /* ==================== 私有数据 ==================== */
  /** @brief 存储用的函数指针类型：`set_isr_handler()` 按具体设备类型转换后存入 */
  using IsrHandler = void (*)(void *ctx, BaseType_t *woken);
  GPIO_TypeDef     *_port      = nullptr; ///< GPIO 端口
  uint16_t          _pin       = 0U;      ///< 引脚掩码
  IsrHandler        _handler   = nullptr; ///< 注册的中断处理函数（可为空）
  void             *_ctx       = nullptr; ///< 处理函数的上下文
  volatile uint32_t _edges     = 0U;      ///< 累计触发次数
  volatile uint32_t _last_tick = 0U;      ///< 最近一次边沿的 tick

  /* ==================== */
};

/**
 * @brief 清单核对：实例在 `ICBSP_EXTI_INSTANCES` 里，且只有它绑这个引脚
 * @param self 实例地址
 * @param port 端口
 * @param pin  引脚掩码
 */
bool bsp_exti_is_listed(const void *self, GPIO_TypeDef *port, uint16_t pin);

/**
 * @brief 清单外 EXTI 的转调（弱函数，默认什么也不做；实现在 bsp_gpio_exti.cpp）
 * @note 库占用了 `HAL_GPIO_EXTI_Callback`，宿主不能再定义它；宿主自己管的中断
 *       引脚会走到这里，按需实现同名强函数即可。
 */
extern "C"
{
  void icbsp_unhandled_exti(uint16_t pin);
}


#endif // HAL_GPIO_MODULE_ENABLED

#endif // __BSP_GPIO_EXTI_HPP__
