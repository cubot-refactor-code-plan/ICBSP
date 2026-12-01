#include "bsp/bsp_series.hpp" // IWYU pragma: keep（HAL 模块开关 / GPIO 读取）

// 宿主工程没在 CubeMX 里开 GPIO（HAL_GPIO_MODULE_ENABLED 未定义）时，本文件不参与编译
#ifdef HAL_GPIO_MODULE_ENABLED

#  include "board_instances.hpp"
#  include "bsp/bsp_gpio_exti.hpp"

#  include "FreeRTOS.h" // IWYU pragma: keep
#  include "task.h"


/* ==================== 实例清单核对 ==================== */

bool bsp_exti_is_listed(const void *self, GPIO_TypeDef *port, uint16_t pin)
{
  // 实例清单为空时 X-macro 展开成空，参数用不到
  (void)self;
  (void)port;
  (void)pin;

  bool     listed = false;
  uint32_t same   = 0U; // 清单里绑这个引脚的实例数
#  define X(name)                                         \
    if (static_cast<const void *>(&name) == self)         \
    {                                                     \
      listed = true;                                      \
    }                                                     \
    if (name.get_port() == port && name.get_pin() == pin) \
    {                                                     \
      same = same + 1U;                                   \
    }
  ICBSP_EXTI_INSTANCES(X)
#  undef X

  // 不在清单里收不到中断；同一引脚两个实例只会交给前一个：都按配置错误拒绝
  return listed && same == 1U;
}

/* ==================== */

/* ==================== 初始化 ==================== */

/**
 * @brief 校验引脚与清单后进入可用状态
 *
 * @return Status OK=绑定成功；BAD_ARG=端口 / 引脚非法或在清单里找不到自己
 */
Status BspGpioExti::init() const
{
  if (_port == nullptr || _pin == 0U)
  {
    return Status::BAD_ARG; // 端口 / 引脚非法
  }
  if (!bsp_exti_is_listed(this, _port, _pin))
  {
    return Status::BAD_ARG; // 清单里没有，或两个实例绑同一引脚
  }

  return Status::OK;
}

/* ==================== */

/* ==================== 中断 ==================== */

void BspGpioExti::on_exti_isr(BaseType_t *woken)
{
  // C++20 下 volatile 变量不能用 ++ / +=，只能整值写回
  _edges = _edges + 1U;

  if (_handler != nullptr)
  {
    _handler(_ctx, woken); // 唤醒型设备：不读 tick，省一次中断里的临界区
    return;
  }

  // 计数型消费者（按键）靠边沿时刻算长短按，只有它需要 tick
  _last_tick = static_cast<uint32_t>(xTaskGetTickCountFromISR());
}

/* ==================== */

/* ==================== HAL 回调分发 ==================== */

// BspGpioExti 的 HAL 回调没有实例参数，按引脚和 ICBSP_EXTI_INSTANCES 清单逐个比对。
// 清单外的 EXTI 引脚（宿主自己用 HAL 管的）转到弱函数。
extern "C"
{
  /** @brief EXTI 回调：按清单交给对应实例 */
  void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
  {
    BaseType_t woken = pdFALSE;
    if (false)
    {
    }
#  define X(name)                        \
    else if (GPIO_Pin == name.get_pin()) \
    {                                    \
      name.on_exti_isr(&woken);          \
    }
    ICBSP_EXTI_INSTANCES(X)
#  undef X
    else
    {
      icbsp_unhandled_exti(GPIO_Pin);
    }
    portYIELD_FROM_ISR(woken);
  }

  __attribute__((weak)) void icbsp_unhandled_exti(uint16_t pin)
  {
    (void)pin;
  }
}

/* ==================== */

#endif // HAL_GPIO_MODULE_ENABLED
