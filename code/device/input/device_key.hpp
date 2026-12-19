/**
 * @file device_key.hpp
 * @author Rh
 * @brief 按键设备：一个模板类，支持轮询 GPIO 与 EXTI 中断两种输入
 * @version 1.0
 * @date 2026-12-01
 *
 * @copyright Copyright (c) 2026
 *
 * @details
 * `DeviceKeyT<INPUT>` 用同一套时间去抖状态机，两种输入只换“电平从哪来、按下
 * 时刻从哪来”：
 *
 *   | INPUT            | 电平来源                  | 按下时刻                  |
 *   | ---------------- | ------------------------- | ------------------------- |
 *   | `BspGpio`        | 每次 `update()` 采样      | 采样 tick                 |
 *   | `BspGpioExti`    | 每次 `update()` 采样      | 边沿 tick（`get_last_tick()`） |
 *
 * 所有时间参数都是**毫秒**，内部换算 FreeRTOS tick。`update()` 必须在同一个
 * 任务里周期调用，周期 ≤ 20 ms；周期就是消抖与长短按的判定分辨率，周期越慢
 * 事件越晚，但状态不会错乱。
 *
 * @note 事件只有四种，两种输入都一样：
 *       - `NONE`：无事件
 *       - `PRESS`：去抖确认按下（EXTI 模式下时间戳是引脚边沿那一刻）
 *       - `SHORT`：按住时长 < `long_press_ms` 就松开
 *       - `LONG` ：按住满 `long_press_ms`（每次按下只触发一次，之后松开不再出 SHORT）
 *       一次 `update()` 只返回一个事件，优先级 `PRESS > LONG > SHORT`；
 *       同一周期内被压掉的事件直接丢弃（例如极短按的 SHORT）。
 *
 * @note EXTI 模式下，如果两次 `update()` 之间完成了一次“按下 + 松开”，
 *       边沿计数会加 2，本类按“一次点击”处理，只上报 `PRESS`（SHORT 丢弃）。
 *
 * @note 松开在两种模式下都靠 `update()` 采样电平发现，所以 EXTI 只配上升沿
 *       也能工作；配成双边沿可以让按下判定更快，但短按 / 松开的时刻仍然
 *       受 `update()` 周期限制。
 *
 * @warning 非线程安全：`update()` 只允许由一个任务调用。
 */

#ifndef __DEVICE_KEY_HPP__
#define __DEVICE_KEY_HPP__

#include "bsp/bsp_series.hpp" // IWYU pragma: keep（GPIO 读取 / HAL 模块开关）

// 宿主工程没在 CubeMX 里开 GPIO（HAL_GPIO_MODULE_ENABLED 未定义）时，本模块整体不参与编译
#ifdef HAL_GPIO_MODULE_ENABLED


#  include <stdint.h>

#  include "FreeRTOS.h" // IWYU pragma: keep（tick / pdMS_TO_TICKS）
#  include "task.h"     // xTaskGetTickCount

#  include "service/system/status_code.hpp" // 统一状态码


/**
 * @brief 按键设备
 *
 * @tparam INPUT `BspGpio`（轮询）或 `BspGpioExti`（EXTI）
 *
 * @note 有 `get_edges()` / `get_last_tick()` 的输入按 EXTI 处理，其余按轮询处理，
 *       靠编译期 `requires` 区分，不需要传模式参数。
 */
template <typename INPUT>
class DeviceKeyT
{
public:
  /* ==================== 公有接口 ==================== */

  /** @brief 按键事件 */
  enum class Event
  {
    NONE  = 0, ///< 无事件
    PRESS = 1, ///< 去抖确认按下
    SHORT = 2, ///< 短按（按住时长 < 长按阈值就松开）
    LONG  = 3, ///< 长按（按住满阈值，每次按下只触发一次）
  };

  /**
   * @brief 按键配置
   *
   * @note 时间单位是毫秒，实际判定精度取决于 `update()` 的调用周期。
   */
  struct Config
  {
    bool     active_low    = true;  ///< 有效电平：true = 低电平按下
    uint16_t debounce_ms   = 15U;   ///< 电平需要稳定的时间
    uint16_t long_press_ms = 1000U; ///< 长按阈值
  };

  /** @brief 构造：只保存引用与配置，不碰硬件 */
  constexpr explicit DeviceKeyT(const INPUT &input, const Config &cfg) :
    _input(input), _cfg(cfg)
  {
  }

  /**
   * @brief 以当前电平作为初始稳定状态
   *
   * @note 上电时若已按住，不会产生 PRESS（防误触发）。
   *
   * @return Status OK=就绪；BAD_ARG=消抖 / 长按时间为 0
   */
  Status init()
  {
    if (_cfg.debounce_ms == 0U || _cfg.long_press_ms == 0U)
    {
      return Status::BAD_ARG; // 时间为 0 会让消抖 / 长按行为未定义
    }

    const uint32_t now = static_cast<uint32_t>(xTaskGetTickCount());

    _stable     = read_level();
    _cand       = _stable;
    _cand_tick  = now;
    _press_tick = now;
    _long_fired = false;
    if constexpr (kHasEdges)
    {
      _last_edges = _input.get_edges();
    }
    _initialized = true;

    return Status::OK;
  }

  /**
   * @brief 周期调用：采样 / 取边沿、去抖、产生事件
   *
   * @return 本次产生的事件（多数情况是 NONE）
   */
  Event update()
  {
    if (!_initialized)
    {
      return Event::NONE; // 未 init()：安全返回
    }

    const uint32_t now   = static_cast<uint32_t>(xTaskGetTickCount());
    const bool     level = read_level();

    if constexpr (kHasEdges)
    {
      const uint32_t edges = _input.get_edges();
      const uint32_t delta = edges - _last_edges;
      if (delta != 0U)
      {
        _last_edges = edges;
        if (delta >= 2U && !_stable)
        {
          // 一个 update 周期内完成了按下 + 松开：按一次点击处理，只上报 PRESS
          _stable     = level;
          _cand       = level;
          _cand_tick  = now;
          _press_tick = _input.get_last_tick();
          _long_fired = false;
          return Event::PRESS;
        }
        // 单边沿：候选起点取边沿时刻，按下判定更准
        _cand      = level;
        _cand_tick = _input.get_last_tick();
      }
      else if (level != _cand)
      {
        // 没有新边沿但电平变了（松开靠这里发现）
        _cand      = level;
        _cand_tick = now;
      }
    }
    else if (level != _cand)
    {
      _cand      = level;
      _cand_tick = now;
    }

    // 候选电平稳定够久 → 确认为新的稳定电平
    bool changed = false;
    if (_cand != _stable && (now - _cand_tick) >= pdMS_TO_TICKS(_cfg.debounce_ms))
    {
      _stable = _cand;
      changed = true;
      if (_stable)
      {
        _press_tick = _cand_tick;
        _long_fired = false;
      }
    }

    if (changed && _stable)
    {
      return Event::PRESS;
    }

    if (_stable)
    {
      if (!_long_fired && (now - _press_tick) >= pdMS_TO_TICKS(_cfg.long_press_ms))
      {
        _long_fired = true;
        return Event::LONG;
      }
      return Event::NONE;
    }

    if (changed)
    {
      if (!_long_fired)
      {
        return Event::SHORT; // 阈值内松开
      }
      _long_fired = false; // 长按已触发过：松开不再产生 SHORT
    }

    return Event::NONE;
  }

  /** @brief 当前稳定电平是否为按下 */
  bool is_pressed() const { return _stable; }

  /* ==================== */
private:
  /* ==================== 私有工具 ==================== */

  /** @brief 输入有没有边沿计数（有 = EXTI 模式） */
  static constexpr bool kHasEdges = requires(const INPUT &i) {
    i.get_edges();
    i.get_last_tick();
  };

  /** @brief 读电平并按 active_low 归一化（true = 按下） */
  bool read_level() const
  {
    const bool raw = _input.get_level();
    return _cfg.active_low ? !raw : raw;
  }

  /* ==================== */

  /* ==================== 私有数据 ==================== */

  const INPUT &_input; ///< 输入引脚（BspGpio / BspGpioExti）
  Config       _cfg;   ///< 消抖与长按配置

  bool     _initialized = false; ///< init() 是否成功
  bool     _stable      = false; ///< 当前稳定电平（true = 按下）
  bool     _cand        = false; ///< 候选电平
  uint32_t _cand_tick   = 0U;    ///< 候选电平的起点 tick
  uint32_t _press_tick  = 0U;    ///< 本次按下的起点 tick
  bool     _long_fired  = false; ///< 本次按下是否已触发 LONG
  uint32_t _last_edges  = 0U;    ///< EXTI 模式：上次看到的边沿计数

  /* ==================== */
};


#endif // HAL_GPIO_MODULE_ENABLED

#endif // __DEVICE_KEY_HPP__
