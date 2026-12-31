/**
 * @file dm_lcd.cpp
 * @author Rh
 * @brief DM-MC02 板载 ST7789 240×280 SPI LCD + 五向键 ADC（PA5/ADC1_INP19）设备驱动实现
 * @date 2026-12-31
 *
 * @details
 *   纯设备实现：只提供 LCD 显示（四方向旋转 + 绘图/文字）与五向键 ADC 状态，不含页面/测试/测速/性能统计。
 *
 *   **LCD 硬件（DM-MC02）**：
 *     - SPI1：PB3 SCK、PD7 MOSI、PE15 CS、PD10 DC、PB11 RES、PB10 BLK（PB4 MISO 未用）
 *     - CubeMX：SPI1 Master、Mode 3、34.375 MHz、**2LINES_TXONLY**、NSS Software、MasterKeepIOState Enable；
 *       SPI1_TX -> DMA1_Stream0（Normal/Byte/MemInc），打开 SPI1 与 DMA1_Stream0 中断（优先级 ≥ 5）
 *     - **必须 DMA**：BspSpi 配置 use_dma=true、tx_only=true；DmLcd 与 bsp_spi1 都放 `.dma_buffer`，
 *       本对象的 `_buf[1024]` 作为刷屏缓冲供 DMA 零拷贝读取
 *
 *   **五向键 ADC**：
 *     - 引脚 PA5 = ADC1_INP19；ADC1 12-bit 单端、软件触发、单次转换、Clock Async DIV2
 *     - init() 会用 810.5 cycles 采样时间重新配置通道并做 H7 偏移校准
 *     - 默认阈值按 12-bit 实测标定：无 4090 / 右 3280 / 左 2465 / 上 1640 / 上右 1492 / 上左 1300 /
 *       下 820 / 下右 782 / 下左 721 / 中 0；默认 16 次平均、连续 2 次一致去抖
 *
 *   **显示方向**（实例化时由 Config::rotation 传入，不靠宏；set_rotation() 可运行时切换）：
 *     PORTRAIT 240×280 MADCTL=0xC0(y+20)；LANDSCAPE_CCW 280×240 0x60(x+20)；
 *     PORTRAIT_180 240×280 0x00(y+20)；LANDSCAPE_CW 280×240 0xA0(x+20)
 *
 * @note 非线程安全：绘图与按键接口只能在任务上下文由一个任务调用；init() 建议在调度器启动后调用。
 */

#include "device/screen/dm_lcd.hpp"

#if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_ADC_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED) && ICBSP_SERIES_H7

#  include "bsp/bsp_dwt.hpp"               // 调度器未启动时的延时
#  include "device/screen/dm_lcd_font.hpp" // 字库数据（namespace dm_lcd_font）

#  include "FreeRTOS.h" // IWYU pragma: keep（xTaskGetSchedulerState）
#  include "task.h"     // IWYU pragma: keep（vTaskDelay）


/* ==================== 内部常量与辅助 ==================== */

namespace
{
/** @brief 毫秒延时：调度器已运行时让出 CPU，未启动时用 DWT 忙等 */
void delay_ms(uint32_t ms)
{
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    vTaskDelay(pdMS_TO_TICKS(ms));
  }
  else
  {
    bsp_dwt.delay_ms(static_cast<double>(ms));
  }
}

/** @brief 整数裁剪的最小值 */
uint16_t min_u16(uint16_t a, uint16_t b)
{
  return (a < b) ? a : b;
}

/**
 * @brief Cohen-Sutherland 直线裁剪（坐标范围 [0, w-1] × [0, h-1]）
 * @return true=有可见部分；false=完全在屏幕外
 */
bool clip_line(int32_t &x0, int32_t &y0, int32_t &x1, int32_t &y1, int32_t w, int32_t h)
{
  const int32_t xmax = w - 1;
  const int32_t ymax = h - 1;
  auto          code = [xmax, ymax](int32_t x, int32_t y)
  {
    int32_t c = 0;
    if (x < 0)
    {
      c |= 1;
    }
    else if (x > xmax)
    {
      c |= 2;
    }
    if (y < 0)
    {
      c |= 4;
    }
    else if (y > ymax)
    {
      c |= 8;
    }
    return c;
  };

  for (;;)
  {
    const int32_t c0 = code(x0, y0);
    const int32_t c1 = code(x1, y1);
    if ((c0 | c1) == 0)
    {
      return true;
    }
    if ((c0 & c1) != 0)
    {
      return false;
    }
    const int32_t c  = (c0 != 0) ? c0 : c1;
    int64_t       nx = x0;
    int64_t       ny = y0;
    if ((c & 1) != 0)
    {
      nx = 0;
      ny = y0 + static_cast<int64_t>(y1 - y0) * (0 - x0) / (x1 - x0);
    }
    else if ((c & 2) != 0)
    {
      nx = xmax;
      ny = y0 + static_cast<int64_t>(y1 - y0) * (xmax - x0) / (x1 - x0);
    }
    else if ((c & 4) != 0)
    {
      ny = 0;
      nx = x0 + static_cast<int64_t>(x1 - x0) * (0 - y0) / (y1 - y0);
    }
    else
    {
      ny = ymax;
      nx = x0 + static_cast<int64_t>(x1 - x0) * (ymax - y0) / (y1 - y0);
    }
    if (c0 != 0)
    {
      x0 = static_cast<int32_t>(nx);
      y0 = static_cast<int32_t>(ny);
    }
    else
    {
      x1 = static_cast<int32_t>(nx);
      y1 = static_cast<int32_t>(ny);
    }
  }
}

} // namespace

/* ==================== */


/* ==================== 构造与初始化 ==================== */

/**
 * @brief 构造：保存总线引用、配置与四个 BspGpio 引脚；不访问硬件、不创建 RTOS 资源
 * @note 根据 Config::rotation 预计算横竖屏和 width()/height()，真正初始化在 init()
 */
DmLcd::DmLcd(BspSpi &spi, const Config &cfg) :
  _spi(spi), _cfg(cfg), _cs(cfg.cs), _dc(cfg.dc), _res(cfg.res), _blk(cfg.blk), _rotation(cfg.rotation), _landscape(rotation_is_landscape(cfg.rotation)), _width(rotation_width(cfg.rotation)), _height(rotation_height(cfg.rotation))
{
}

/** @brief 方向枚举是否合法 */
bool DmLcd::rotation_is_valid(Rotation rotation)
{
  switch (rotation)
  {
    case Rotation::PORTRAIT:
    case Rotation::LANDSCAPE_CCW:
    case Rotation::PORTRAIT_180:
    case Rotation::LANDSCAPE_CW:
      return true;
    default:
      return false;
  }
}

/** @brief 该方向是否横屏（MV=1，280×240） */
bool DmLcd::rotation_is_landscape(Rotation rotation)
{
  return (rotation == Rotation::LANDSCAPE_CCW) || (rotation == Rotation::LANDSCAPE_CW);
}

/** @brief 该方向逻辑宽度（横屏 280，竖屏 240） */
uint16_t DmLcd::rotation_width(Rotation rotation)
{
  return rotation_is_landscape(rotation) ? PANEL_HEIGHT : PANEL_WIDTH;
}

/** @brief 该方向逻辑高度（横屏 240，竖屏 280） */
uint16_t DmLcd::rotation_height(Rotation rotation)
{
  return rotation_is_landscape(rotation) ? PANEL_WIDTH : PANEL_HEIGHT;
}

/**
 * @brief 方向 -> ST7789 MADCTL（0x36）值
 * @note 0xC0/0x60/0x00/0xA0 分别对应 PORTRAIT/LANDSCAPE_CCW/PORTRAIT_180/LANDSCAPE_CW；
 *       面板 GRAM 偏移在 address_set() 里按横竖屏分别加 x+20 / y+20
 */
uint8_t DmLcd::rotation_madctl(Rotation rotation)
{
  switch (rotation)
  {
    case Rotation::PORTRAIT:
      return 0xC0U; // MY|MX
    case Rotation::LANDSCAPE_CCW:
      return 0x60U; // MX|MV
    case Rotation::PORTRAIT_180:
      return 0x00U;
    case Rotation::LANDSCAPE_CW:
      return 0xA0U; // MY|MV
    default:
      return 0xC0U;
  }
}

/** @brief HAL 状态码转 ICBSP Status */
Status DmLcd::hal_status(HAL_StatusTypeDef hs)
{
  switch (hs)
  {
    case HAL_OK:
      return Status::OK;
    case HAL_BUSY:
      return Status::BUSY;
    case HAL_TIMEOUT:
      return Status::TIMEOUT;
    default:
      return Status::IO_ERROR;
  }
}

/**
 * @brief 初始化 LCD 与五向键 ADC
 *
 * 流程：校验参数 → 复位/背光 → ST7789 初始化序列（含初始方向 MADCTL、RGB565、电源/伽马）→
 *       配置 ADC1 通道（覆盖采样时间 810.5 cycles）并做 H7 偏移校准。
 * 校验项：BspSpi 已 init 且 tx_only + DMA；四个 GPIO 引脚有效；方向合法；平均/去抖次数非 0；
 *         阈值严格递减；ADC 句柄有效且分辨率 12-bit。
 * @return OK=成功；NOT_INIT=BspSpi 未初始化；BAD_ARG=配置非法；其他=SPI/ADC 失败
 * @note 可重复调用；失败时 _inited 保持 false
 */
Status DmLcd::init()
{
  if (!_spi.is_initialized() || _spi.get_handle() == nullptr || _spi.get_handle()->Instance == nullptr)
  {
    return Status::NOT_INIT;
  }

  // LCD 的 BspSpi 必须按 TX-only + DMA 配置（硬件要求见文件头）
  if (!_spi.is_tx_only() || !_spi.is_dma_enabled())
  {
    return Status::BAD_ARG;
  }

  if (_cfg.cs.port == nullptr || _cfg.cs.pin == 0U || _cfg.dc.port == nullptr || _cfg.dc.pin == 0U || _cfg.res.port == nullptr || _cfg.res.pin == 0U || _cfg.blk.port == nullptr || _cfg.blk.pin == 0U)
  {
    return Status::BAD_ARG;
  }
  if (!rotation_is_valid(_cfg.rotation))
  {
    return Status::BAD_ARG;
  }
  if (_cfg.key.avg_samples == 0U || _cfg.key.debounce_samples == 0U)
  {
    return Status::BAD_ARG;
  }
  if (!(_cfg.key.th_none_right > _cfg.key.th_right_left && _cfg.key.th_right_left > _cfg.key.th_left_up && _cfg.key.th_left_up > _cfg.key.th_up_upright && _cfg.key.th_up_upright > _cfg.key.th_upright_upleft && _cfg.key.th_upright_upleft > _cfg.key.th_upleft_down && _cfg.key.th_upleft_down > _cfg.key.th_down_downright && _cfg.key.th_down_downright > _cfg.key.th_downright_downleft && _cfg.key.th_downright_downleft > _cfg.key.th_downleft_center))
  {
    return Status::BAD_ARG;
  }
  if (_cfg.hadc == nullptr || _cfg.hadc->Instance == nullptr)
  {
    return Status::BAD_ARG;
  }
  if (_cfg.hadc->Init.Resolution != ADC_RESOLUTION_12B)
  {
    return Status::BAD_ARG;
  }

  _inited    = false;
  _adc_ready = false;
  _rotation  = _cfg.rotation;
  _landscape = rotation_is_landscape(_rotation);
  _width     = rotation_width(_rotation);
  _height    = rotation_height(_rotation);
  reset_key_state();

  _cs.set();
  _dc.set();

  // 复位：低 10 ms → 高后等 120 ms；打开背光
  _res.reset();
  delay_ms(10U);
  _res.set();
  delay_ms(120U);
  _blk.set();
  delay_ms(10U);

  Status st   = Status::OK;
  auto   send = [&](uint8_t cmd, const uint8_t *params, size_t len)
  {
    if (st == Status::OK)
    {
      st = write_command_params(cmd, params, len);
    }
  };

  send(0x11U, nullptr, 0U); // Sleep out
  delay_ms(120U);

  const uint8_t madctl = rotation_madctl(_rotation);
  send(0x36U, &madctl, 1U);

  const uint8_t pixfmt = 0x05U; // 16 bit/pixel（RGB565）
  send(0x3AU, &pixfmt, 1U);

  const uint8_t b2[] = {0x0CU, 0x0CU, 0x00U, 0x33U, 0x33U};
  send(0xB2U, b2, sizeof(b2));

  const uint8_t b7 = 0x35U;
  send(0xB7U, &b7, 1U);

  const uint8_t bb = 0x32U; // Vcom=1.35V
  send(0xBBU, &bb, 1U);

  const uint8_t c2 = 0x01U;
  send(0xC2U, &c2, 1U);

  const uint8_t c3 = 0x15U; // GVDD=4.8V
  send(0xC3U, &c3, 1U);

  const uint8_t c4 = 0x20U; // VDV, 0x20:0v
  send(0xC4U, &c4, 1U);

  const uint8_t c6 = 0x0FU; // 0x0F:60Hz
  send(0xC6U, &c6, 1U);

  const uint8_t d0[] = {0xA4U, 0xA1U};
  send(0xD0U, d0, sizeof(d0));

  const uint8_t e0[] = {0xD0U, 0x08U, 0x0EU, 0x09U, 0x09U, 0x05U, 0x31U, 0x33U, 0x48U, 0x17U, 0x14U, 0x15U, 0x31U, 0x34U};
  send(0xE0U, e0, sizeof(e0));

  const uint8_t e1[] = {0xD0U, 0x08U, 0x0EU, 0x09U, 0x09U, 0x15U, 0x31U, 0x33U, 0x48U, 0x17U, 0x14U, 0x15U, 0x31U, 0x34U};
  send(0xE1U, e1, sizeof(e1));

  send(0x21U, nullptr, 0U); // 反显打开
  send(0x29U, nullptr, 0U); // Display on
  delay_ms(20U);

  if (st != Status::OK)
  {
    return st;
  }

  const Status adc_st = init_adc();
  if (adc_st != Status::OK)
  {
    return adc_st;
  }

  _inited = true;
  return Status::OK;
}

/**
 * @brief 运行时切换显示方向：发送 MADCTL 0x36，成功后更新方向/横竖/宽高
 * @note 只改显示映射与逻辑尺寸，不清屏；调用方按新 width()/height() 自行重绘
 */
Status DmLcd::set_rotation(Rotation rotation)
{
  if (!_inited)
  {
    return Status::NOT_INIT;
  }
  if (!rotation_is_valid(rotation))
  {
    return Status::BAD_ARG;
  }

  const uint8_t madctl = rotation_madctl(rotation);
  const Status  st     = write_command_params(0x36U, &madctl, 1U);
  if (st != Status::OK)
  {
    return st;
  }

  _rotation  = rotation;
  _landscape = rotation_is_landscape(rotation);
  _width     = rotation_width(rotation);
  _height    = rotation_height(rotation);
  return Status::OK;
}

/** @brief 背光开关（BLK 高有效：true=亮，false=灭） */
Status DmLcd::set_backlight(bool on)
{
  if (!_inited)
  {
    return Status::NOT_INIT;
  }
  _blk.set_level(on);
  return Status::OK;
}

/* ==================== */


/* ==================== 底层读写与地址 ==================== */

/**
 * @brief 一次片选内发送命令（DC=0）及可选参数（DC=1）
 * @note 全程持有 BspSpi 总线锁；无论成功失败都恢复 DC 高、CS 高并放锁
 */
Status DmLcd::write_command_params(uint8_t cmd, const uint8_t *params, size_t len)
{
  Status st = _spi.lock(_cfg.spi_timeout_ms);
  if (st != Status::OK)
  {
    return st;
  }

  _cs.reset();
  _dc.reset();
  st = _spi.transmit_locked(&cmd, 1U, _cfg.spi_timeout_ms);
  if (st == Status::OK && params != nullptr && len > 0U)
  {
    _dc.set();
    st = _spi.transmit_locked(params, len, _cfg.spi_timeout_ms);
  }
  _dc.set();
  _cs.set();
  _spi.unlock();
  return st;
}

/**
 * @brief 一次片选内发送数据/像素（DC=1）
 * @note 全程持有 BspSpi 总线锁；长度 >= dma_threshold 时由 BspSpi 自动走 TX DMA
 */
Status DmLcd::write_data(const uint8_t *data, size_t len)
{
  if (data == nullptr || len == 0U)
  {
    return Status::BAD_ARG;
  }

  Status st = _spi.lock(_cfg.spi_timeout_ms);
  if (st != Status::OK)
  {
    return st;
  }

  _cs.reset();
  _dc.set();
  st = _spi.transmit_locked(data, len, _cfg.spi_timeout_ms);
  _cs.set();
  _spi.unlock();
  return st;
}

/**
 * @brief 设置显示窗口（0x2A 列地址、0x2B 行地址）并发送 RAMWR 0x2C
 * @note 竖屏：列地址直接用 x，行地址加 panel_offset；横屏（MV=1）：列地址加 panel_offset，行地址直接用 y。
 *       面板 240×280 占 240×320 GRAM 的中间 280 行，偏移 20 由 Config::panel_offset 配置。
 */
Status DmLcd::address_set(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
  uint8_t params[4];
  if (!_landscape)
  {
    params[0] = static_cast<uint8_t>(x1 >> 8);
    params[1] = static_cast<uint8_t>(x1 & 0xFFU);
    params[2] = static_cast<uint8_t>(x2 >> 8);
    params[3] = static_cast<uint8_t>(x2 & 0xFFU);
    Status st = write_command_params(0x2AU, params, 4U);
    if (st != Status::OK)
    {
      return st;
    }

    const uint16_t ya = static_cast<uint16_t>(y1 + _cfg.panel_offset);
    const uint16_t yb = static_cast<uint16_t>(y2 + _cfg.panel_offset);
    params[0]         = static_cast<uint8_t>(ya >> 8);
    params[1]         = static_cast<uint8_t>(ya & 0xFFU);
    params[2]         = static_cast<uint8_t>(yb >> 8);
    params[3]         = static_cast<uint8_t>(yb & 0xFFU);
    st                = write_command_params(0x2BU, params, 4U);
    if (st != Status::OK)
    {
      return st;
    }
  }
  else
  {
    const uint16_t xa = static_cast<uint16_t>(x1 + _cfg.panel_offset);
    const uint16_t xb = static_cast<uint16_t>(x2 + _cfg.panel_offset);
    params[0]         = static_cast<uint8_t>(xa >> 8);
    params[1]         = static_cast<uint8_t>(xa & 0xFFU);
    params[2]         = static_cast<uint8_t>(xb >> 8);
    params[3]         = static_cast<uint8_t>(xb & 0xFFU);
    Status st         = write_command_params(0x2AU, params, 4U);
    if (st != Status::OK)
    {
      return st;
    }

    params[0] = static_cast<uint8_t>(y1 >> 8);
    params[1] = static_cast<uint8_t>(y1 & 0xFFU);
    params[2] = static_cast<uint8_t>(y2 >> 8);
    params[3] = static_cast<uint8_t>(y2 & 0xFFU);
    st        = write_command_params(0x2BU, params, 4U);
    if (st != Status::OK)
    {
      return st;
    }
  }
  return write_command_params(0x2CU, nullptr, 0U);
}

/* ==================== */


/* ==================== 绘图 ==================== */

/**
 * @brief 矩形区域填充（半开区间 [x0,x1) × [y0,y1)）
 * @note 坐标越界自动裁剪；像素经 _buf 批量打包，单次 write_data 最多 512 个 RGB565 像素
 */
Status DmLcd::fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, Color color)
{
  if (x0 >= _width || y0 >= _height)
  {
    return Status::OK;
  }
  if (x1 > _width)
  {
    x1 = _width;
  }
  if (y1 > _height)
  {
    y1 = _height;
  }
  if (x0 >= x1 || y0 >= y1)
  {
    return Status::OK;
  }

  Status st = address_set(x0, y0, static_cast<uint16_t>(x1 - 1U), static_cast<uint16_t>(y1 - 1U));
  if (st != Status::OK)
  {
    return st;
  }

  const uint16_t c    = static_cast<uint16_t>(color);
  const uint8_t  hi   = static_cast<uint8_t>(c >> 8);
  const uint8_t  lo   = static_cast<uint8_t>(c & 0xFFU);
  size_t         used = 0U;
  for (uint16_t y = y0; y < y1; ++y)
  {
    for (uint16_t x = x0; x < x1; ++x)
    {
      _buf[used++] = hi;
      _buf[used++] = lo;
      if (used >= BUF_SIZE)
      {
        st   = write_data(_buf, used);
        used = 0U;
        if (st != Status::OK)
        {
          return st;
        }
      }
    }
  }
  if (used > 0U)
  {
    return write_data(_buf, used);
  }
  return Status::OK;
}

/** @brief 画单个像素（越界忽略；一次地址窗口 + 2 字节数据） */
Status DmLcd::draw_point(uint16_t x, uint16_t y, Color color)
{
  if (x >= _width || y >= _height)
  {
    return Status::OK;
  }
  Status st = address_set(x, y, x, y);
  if (st != Status::OK)
  {
    return st;
  }
  const uint16_t c     = static_cast<uint16_t>(color);
  const uint8_t  px[2] = {static_cast<uint8_t>(c >> 8), static_cast<uint8_t>(c & 0xFFU)};
  return write_data(px, 2U);
}

/**
 * @brief Bresenham 画线
 * @note 先 Cohen-Sutherland 裁剪到屏幕内；水平/垂直线改走 fill 块传输，其他斜率逐点画
 */
Status DmLcd::draw_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, Color color)
{
  int32_t ax0 = x1;
  int32_t ay0 = y1;
  int32_t ax1 = x2;
  int32_t ay1 = y2;
  if (!clip_line(ax0, ay0, ax1, ay1, _width, _height))
  {
    return Status::OK;
  }

  if (ay0 == ay1)
  {
    const uint16_t xa = static_cast<uint16_t>((ax0 < ax1) ? ax0 : ax1);
    const uint16_t xb = static_cast<uint16_t>((ax0 < ax1) ? ax1 : ax0);
    return fill(xa, static_cast<uint16_t>(ay0), static_cast<uint16_t>(xb + 1), static_cast<uint16_t>(ay0 + 1), color);
  }
  if (ax0 == ax1)
  {
    const uint16_t ya = static_cast<uint16_t>((ay0 < ay1) ? ay0 : ay1);
    const uint16_t yb = static_cast<uint16_t>((ay0 < ay1) ? ay1 : ay0);
    return fill(static_cast<uint16_t>(ax0), ya, static_cast<uint16_t>(ax0 + 1), static_cast<uint16_t>(yb + 1), color);
  }

  int32_t dx = ax1 - ax0;
  int32_t dy = ay1 - ay0;
  int32_t sx = (dx > 0) ? 1 : -1;
  int32_t sy = (dy > 0) ? 1 : -1;
  if (dx < 0)
  {
    dx = -dx;
  }
  if (dy < 0)
  {
    dy = -dy;
  }
  int32_t err = dx - dy;
  for (;;)
  {
    const Status st = draw_point(static_cast<uint16_t>(ax0), static_cast<uint16_t>(ay0), color);
    if (st != Status::OK)
    {
      return st;
    }
    if (ax0 == ax1 && ay0 == ay1)
    {
      break;
    }
    const int32_t e2 = 2 * err;
    if (e2 > -dy)
    {
      err -= dy;
      ax0 += sx;
    }
    if (e2 < dx)
    {
      err += dx;
      ay0 += sy;
    }
  }
  return Status::OK;
}

/** @brief 画矩形边框（四条 draw_line，自动裁剪；不填充） */
Status DmLcd::draw_rectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, Color color)
{
  Status st = draw_line(x1, y1, x2, y1, color);
  if (st == Status::OK)
  {
    st = draw_line(x1, y1, x1, y2, color);
  }
  if (st == Status::OK)
  {
    st = draw_line(x1, y2, x2, y2, color);
  }
  if (st == Status::OK)
  {
    st = draw_line(x2, y1, x2, y2, color);
  }
  return st;
}

/**
 * @brief 中点画圆法画圆（仅描边）
 * @note 用 int32 计算八分圆点，越界点自动丢弃，避免 uint16 下溢回绕
 */
Status DmLcd::draw_circle(uint16_t x0, uint16_t y0, uint8_t r, Color color)
{
  auto point = [this, color](int32_t x, int32_t y) -> Status
  {
    if (x < 0 || y < 0 || x >= static_cast<int32_t>(_width) || y >= static_cast<int32_t>(_height))
    {
      return Status::OK;
    }
    return draw_point(static_cast<uint16_t>(x), static_cast<uint16_t>(y), color);
  };

  int32_t a = 0;
  int32_t b = r;
  while (a <= b)
  {
    Status st = point(static_cast<int32_t>(x0) - b, static_cast<int32_t>(y0) - a);
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) + b, static_cast<int32_t>(y0) - a);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) - a, static_cast<int32_t>(y0) + b);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) - a, static_cast<int32_t>(y0) - b);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) + b, static_cast<int32_t>(y0) + a);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) + a, static_cast<int32_t>(y0) - b);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) + a, static_cast<int32_t>(y0) + b);
    }
    if (st == Status::OK)
    {
      st = point(static_cast<int32_t>(x0) - b, static_cast<int32_t>(y0) + a);
    }
    if (st != Status::OK)
    {
      return st;
    }
    ++a;
    if ((a * a + b * b) > (r * r))
    {
      --b;
    }
  }
  return Status::OK;
}

/* ==================== */


/* ==================== 字符与字符串 ==================== */

/**
 * @brief 显示单个 ASCII 字符（32~126），字高 12/16/24/32（字宽 = 高/2）
 * @note 越界裁剪到屏幕内；mode=0 整块写入（前景+背景），mode=1 叠加模式按每行连续前景像素段写入，
 *       保留原背景；字模来自 dm_lcd_font.hpp
 */
Status DmLcd::show_char(uint16_t x, uint16_t y, uint8_t num, Color fc, Color bc, uint8_t sizey, uint8_t mode)
{
  if (sizey != 12U && sizey != 16U && sizey != 24U && sizey != 32U)
  {
    return Status::BAD_ARG;
  }
  if (num < ' ' || num > '~')
  {
    return Status::BAD_ARG;
  }
  if (mode > 1U)
  {
    return Status::BAD_ARG;
  }
  if (x >= _width || y >= _height)
  {
    return Status::OK;
  }

  const uint8_t  sizex         = static_cast<uint8_t>(sizey / 2U);
  const uint8_t  bytes_per_row = static_cast<uint8_t>((sizex + 7U) / 8U);
  const uint8_t  idx           = static_cast<uint8_t>(num - ' ');
  const uint8_t *font          = nullptr;
  if (sizey == 12U)
  {
    font = &dm_lcd_font::ascii_1206[idx][0];
  }
  else if (sizey == 16U)
  {
    font = &dm_lcd_font::ascii_1608[idx][0];
  }
  else if (sizey == 24U)
  {
    font = &dm_lcd_font::ascii_2412[idx][0];
  }
  else
  {
    font = &dm_lcd_font::ascii_3216[idx][0];
  }

  const uint16_t vis_w = min_u16(sizex, static_cast<uint16_t>(_width - x));
  const uint16_t vis_h = min_u16(sizey, static_cast<uint16_t>(_height - y));
  Status         st    = address_set(x, y, static_cast<uint16_t>(x + vis_w - 1U), static_cast<uint16_t>(y + vis_h - 1U));
  if (st != Status::OK)
  {
    return st;
  }

  if (mode == 0U)
  {
    size_t used = 0U;
    for (uint16_t r = 0U; r < vis_h; ++r)
    {
      for (uint16_t c = 0U; c < vis_w; ++c)
      {
        const bool     on    = ((font[r * bytes_per_row + (c / 8U)] >> (c % 8U)) & 0x01U) != 0U;
        const uint16_t color = static_cast<uint16_t>(on ? fc : bc);
        _buf[used++]         = static_cast<uint8_t>(color >> 8);
        _buf[used++]         = static_cast<uint8_t>(color & 0xFFU);
      }
    }
    return write_data(_buf, used);
  }

  // 叠加模式：逐行把连续前景像素作为一段写入，避免每个像素一条 SPI 命令
  const uint16_t color = static_cast<uint16_t>(fc);
  for (uint16_t r = 0U; r < vis_h; ++r)
  {
    uint16_t c = 0U;
    while (c < vis_w)
    {
      while (c < vis_w && (((font[r * bytes_per_row + (c / 8U)] >> (c % 8U)) & 0x01U) == 0U))
      {
        ++c;
      }
      if (c >= vis_w)
      {
        break;
      }
      const uint16_t c0 = c;
      while (c < vis_w && (((font[r * bytes_per_row + (c / 8U)] >> (c % 8U)) & 0x01U) != 0U))
      {
        ++c;
      }
      st = address_set(static_cast<uint16_t>(x + c0), static_cast<uint16_t>(y + r), static_cast<uint16_t>(x + c - 1U), static_cast<uint16_t>(y + r));
      if (st != Status::OK)
      {
        return st;
      }
      size_t used = 0U;
      for (uint16_t j = 0U; j < static_cast<uint16_t>(c - c0); ++j)
      {
        _buf[used++] = static_cast<uint8_t>(color >> 8);
        _buf[used++] = static_cast<uint8_t>(color & 0xFFU);
      }
      st = write_data(_buf, used);
      if (st != Status::OK)
      {
        return st;
      }
    }
  }
  return Status::OK;
}

/** @brief 逐字符显示字符串（自动横向排列；x 超过右边界停止） */
Status DmLcd::show_string(uint16_t x, uint16_t y, const char *s, Color fc, Color bc, uint8_t sizey, uint8_t mode)
{
  if (s == nullptr)
  {
    return Status::BAD_ARG;
  }
  if (sizey != 12U && sizey != 16U && sizey != 24U && sizey != 32U)
  {
    return Status::BAD_ARG;
  }
  while (*s != '\0' && x < _width)
  {
    const Status st = show_char(x, y, static_cast<uint8_t>(*s), fc, bc, sizey, mode);
    if (st != Status::OK)
    {
      return st;
    }
    x = static_cast<uint16_t>(x + sizey / 2U);
    ++s;
  }
  return Status::OK;
}

/** @brief 整数幂（调用方已保证指数范围不溢出） */
uint32_t DmLcd::mypow(uint8_t m, uint8_t n)
{
  uint32_t result = 1U;
  while (n--)
  {
    result *= m;
  }
  return result;
}

/**
 * @brief 显示无符号十进制整数（len 位，前导补空格；len 限制 1~10 防 mypow 溢出）
 */
Status DmLcd::show_int_num(uint16_t x, uint16_t y, uint16_t num, uint8_t len, Color fc, Color bc, uint8_t sizey)
{
  if (len < 1U || len > 10U)
  {
    return Status::BAD_ARG;
  }
  if (sizey != 12U && sizey != 16U && sizey != 24U && sizey != 32U)
  {
    return Status::BAD_ARG;
  }

  const uint8_t sizex   = static_cast<uint8_t>(sizey / 2U);
  bool          started = false;
  for (uint8_t t = 0U; t < len; ++t)
  {
    const uint8_t digit = static_cast<uint8_t>((num / mypow(10U, static_cast<uint8_t>(len - t - 1U))) % 10U);
    uint8_t       ch    = static_cast<uint8_t>('0' + digit);
    if (!started && t < static_cast<uint8_t>(len - 1U))
    {
      if (digit == 0U)
      {
        ch = ' ';
      }
      else
      {
        started = true;
      }
    }
    const uint32_t cx  = static_cast<uint32_t>(x) + static_cast<uint32_t>(t) * sizex;
    const uint32_t cy  = y;
    const uint16_t cxp = (cx > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cx);
    const uint16_t cyp = (cy > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cy);
    const Status   st  = show_char(cxp, cyp, ch, fc, bc, sizey, 0U);
    if (st != Status::OK)
    {
      return st;
    }
  }
  return Status::OK;
}

/** @brief 显示大写十六进制数（len 位，前导补空格；len 限制 1~8） */
Status DmLcd::show_hex_num(uint16_t x, uint16_t y, uint16_t num, uint8_t len, Color fc, Color bc, uint8_t sizey)
{
  if (len < 1U || len > 8U)
  {
    return Status::BAD_ARG;
  }
  if (sizey != 12U && sizey != 16U && sizey != 24U && sizey != 32U)
  {
    return Status::BAD_ARG;
  }

  const uint8_t sizex       = static_cast<uint8_t>(sizey / 2U);
  const char    hex_chars[] = "0123456789ABCDEF";
  bool          started     = false;
  for (uint8_t t = 0U; t < len; ++t)
  {
    const uint8_t digit = static_cast<uint8_t>((num / mypow(16U, static_cast<uint8_t>(len - t - 1U))) % 16U);
    uint8_t       ch    = static_cast<uint8_t>(hex_chars[digit]);
    if (!started && t < static_cast<uint8_t>(len - 1U))
    {
      if (digit == 0U)
      {
        ch = ' ';
      }
      else
      {
        started = true;
      }
    }
    const uint32_t cx  = static_cast<uint32_t>(x) + static_cast<uint32_t>(t) * sizex;
    const uint16_t cxp = (cx > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cx);
    const Status   st  = show_char(cxp, y, ch, fc, bc, sizey, 0U);
    if (st != Status::OK)
    {
      return st;
    }
  }
  return Status::OK;
}

/** @brief 显示带符号浮点数（转调 show_fixed，保留符号列） */
Status DmLcd::show_float_num(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey)
{
  return show_fixed(x, y, num, len, decimal, fc, bc, sizey, true);
}

/** @brief 显示非负浮点数（保留符号列空白，与 show_float_num 对齐） */
Status DmLcd::show_float_num1(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey)
{
  return show_fixed(x, y, num, len, decimal, fc, bc, sizey, false);
}

/**
 * @brief show_float_num/show_float_num1 公共实现
 * @note 用 double 缩放 + int64 四舍五入避免 int16 溢出；先 fill 整个字段清旧值再逐字符画；
 *       整数部分超出 len 位时只显示低 len 位；NaN/inf/超出范围返回 BAD_ARG 不绘制
 */
Status DmLcd::show_fixed(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey, bool show_sign)
{
  if (sizey != 12U && sizey != 16U && sizey != 24U && sizey != 32U)
  {
    return Status::BAD_ARG;
  }
  if (len < 1U || len > 9U || decimal > 9U)
  {
    return Status::BAD_ARG;
  }

  const double scale  = static_cast<double>(mypow(10U, decimal));
  const double scaled = static_cast<double>(num) * scale;
  if (!(scaled > -2147483648.0 && scaled < 2147483648.0))
  {
    return Status::BAD_ARG;
  }
  const int64_t  value     = static_cast<int64_t>((scaled >= 0.0) ? (scaled + 0.5) : (scaled - 0.5));
  const bool     negative  = value < 0;
  const uint64_t abs_val   = negative ? static_cast<uint64_t>(-value) : static_cast<uint64_t>(value);
  const uint32_t scale_u   = mypow(10U, decimal);
  uint32_t       int_part  = static_cast<uint32_t>(abs_val / scale_u);
  const uint32_t frac_part = static_cast<uint32_t>(abs_val % scale_u);
  if (int_part >= mypow(10U, len))
  {
    int_part %= mypow(10U, len);
  }

  const uint8_t  sizex      = static_cast<uint8_t>(sizey / 2U);
  const uint8_t  total_cols = static_cast<uint8_t>(len + decimal + 2U);
  const uint32_t xend       = static_cast<uint32_t>(x) + static_cast<uint32_t>(total_cols) * sizex + 1U;
  const uint32_t yend       = static_cast<uint32_t>(y) + sizey + 1U;
  const Status   st         = fill(x, y, (xend > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(xend), (yend > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(yend), bc);
  if (st != Status::OK)
  {
    return st;
  }

  if (show_sign)
  {
    const Status s = show_char(x, y, negative ? '-' : ' ', fc, bc, sizey, 0U);
    if (s != Status::OK)
    {
      return s;
    }
  }

  bool started = false;
  for (uint8_t i = 0U; i < len; ++i)
  {
    const uint32_t div   = mypow(10U, static_cast<uint8_t>(len - 1U - i));
    const uint8_t  digit = static_cast<uint8_t>((int_part / div) % 10U);
    uint8_t        ch    = static_cast<uint8_t>('0' + digit);
    if (digit == 0U && !started && i != static_cast<uint8_t>(len - 1U))
    {
      ch = ' ';
    }
    else
    {
      started = true;
    }
    const uint32_t cx  = static_cast<uint32_t>(x) + static_cast<uint32_t>(1U + i) * sizex;
    const uint16_t cxp = (cx > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cx);
    const Status   s   = show_char(cxp, y, ch, fc, bc, sizey, 0U);
    if (s != Status::OK)
    {
      return s;
    }
  }

  {
    const uint32_t cx  = static_cast<uint32_t>(x) + static_cast<uint32_t>(1U + len) * sizex;
    const uint16_t cxp = (cx > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cx);
    const Status   s   = show_char(cxp, y, '.', fc, bc, sizey, 0U);
    if (s != Status::OK)
    {
      return s;
    }
  }
  for (uint8_t j = 0U; j < decimal; ++j)
  {
    const uint32_t div   = mypow(10U, static_cast<uint8_t>(decimal - 1U - j));
    const uint8_t  digit = static_cast<uint8_t>((frac_part / div) % 10U);
    const uint32_t cx    = static_cast<uint32_t>(x) + static_cast<uint32_t>(2U + len + j) * sizex;
    const uint16_t cxp   = (cx > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cx);
    const Status   s     = show_char(cxp, y, static_cast<uint8_t>('0' + digit), fc, bc, sizey, 0U);
    if (s != Status::OK)
    {
      return s;
    }
  }
  return Status::OK;
}

/**
 * @brief 显示 RGB565 大端图片（行优先：外层行 y，内层列 x）
 * @note 超出屏幕右侧/底部时裁剪，源数据仍按原 width 行跨度取像素；经 _buf 分块发送
 */
Status DmLcd::show_picture(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t pic[])
{
  if (pic == nullptr || width == 0U || height == 0U)
  {
    return Status::BAD_ARG;
  }
  if (x >= _width || y >= _height)
  {
    return Status::OK;
  }

  const uint16_t vis_w = min_u16(width, static_cast<uint16_t>(_width - x));
  const uint16_t vis_h = min_u16(height, static_cast<uint16_t>(_height - y));
  Status         st    = address_set(x, y, static_cast<uint16_t>(x + vis_w - 1U), static_cast<uint16_t>(y + vis_h - 1U));
  if (st != Status::OK)
  {
    return st;
  }

  size_t used = 0U;
  for (uint16_t row = 0U; row < vis_h; ++row)
  {
    for (uint16_t col = 0U; col < vis_w; ++col)
    {
      const size_t idx = (static_cast<size_t>(row) * width + col) * 2U;
      _buf[used++]     = pic[idx];
      _buf[used++]     = pic[idx + 1U];
      if (used >= BUF_SIZE)
      {
        st   = write_data(_buf, used);
        used = 0U;
        if (st != Status::OK)
        {
          return st;
        }
      }
    }
  }
  if (used > 0U)
  {
    return write_data(_buf, used);
  }
  return Status::OK;
}

/* ==================== */


/* ==================== 五向键 ADC ==================== */

/**
 * @brief 配置 ADC1 通道（覆盖采样时间为 Config::KeyConfig::sampling_time）并做 H7 偏移校准
 * @note 通道配置为单端、Rank1、无偏移；校准失败按 HAL 状态返回错误
 */
Status DmLcd::init_adc()
{
  ADC_ChannelConfTypeDef adc_ch = {};
  adc_ch.Channel                = _cfg.key.adc_channel;
  adc_ch.Rank                   = ADC_REGULAR_RANK_1;
  adc_ch.SamplingTime           = _cfg.key.sampling_time;
  adc_ch.SingleDiff             = ADC_SINGLE_ENDED;
  adc_ch.OffsetNumber           = ADC_OFFSET_NONE;
  adc_ch.Offset                 = 0U;
  adc_ch.OffsetSignedSaturation = DISABLE;

  HAL_StatusTypeDef hs = HAL_ADC_ConfigChannel(_cfg.hadc, &adc_ch);
  if (hs != HAL_OK)
  {
    return hal_status(hs);
  }
  hs = HAL_ADCEx_Calibration_Start(_cfg.hadc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
  if (hs != HAL_OK)
  {
    return hal_status(hs);
  }
  _adc_ready = true;
  return Status::OK;
}

/**
 * @brief 连续启动/轮询/停止 ADC avg_samples 次并取平均
 * @note 单次转换超时 conv_timeout_ms；失败路径会 HAL_ADC_Stop 清理状态
 */
Status DmLcd::read_adc_avg(uint16_t &out)
{
  uint32_t sum = 0U;
  for (uint8_t i = 0U; i < _cfg.key.avg_samples; ++i)
  {
    HAL_StatusTypeDef hs = HAL_ADC_Start(_cfg.hadc);
    if (hs != HAL_OK)
    {
      return hal_status(hs);
    }
    hs = HAL_ADC_PollForConversion(_cfg.hadc, _cfg.key.conv_timeout_ms);
    if (hs != HAL_OK)
    {
      (void)HAL_ADC_Stop(_cfg.hadc);
      return hal_status(hs);
    }
    sum += HAL_ADC_GetValue(_cfg.hadc);
    (void)HAL_ADC_Stop(_cfg.hadc);
  }
  out = static_cast<uint16_t>((sum + (_cfg.key.avg_samples / 2U)) / _cfg.key.avg_samples);
  return Status::OK;
}

/**
 * @brief 按 12-bit 阈值把原始码值分到 无/单键/双键组合 10 档
 * @note 从高码值到低码值依次比较；阈值要求严格递减（init() 已校验）
 */
DmLcd::Key DmLcd::classify_key(uint16_t raw) const
{
  const KeyConfig &k = _cfg.key;
  if (raw >= k.th_none_right)
  {
    return Key::None;
  }
  if (raw >= k.th_right_left)
  {
    return Key::Right;
  }
  if (raw >= k.th_left_up)
  {
    return Key::Left;
  }
  if (raw > k.th_up_upright)
  {
    return Key::Up;
  }
  if (raw > k.th_upright_upleft)
  {
    return Key::UpRight;
  }
  if (raw > k.th_upleft_down)
  {
    return Key::UpLeft;
  }
  if (raw > k.th_down_downright)
  {
    return Key::Down;
  }
  if (raw > k.th_downright_downleft)
  {
    return Key::DownRight;
  }
  if (raw > k.th_downleft_center)
  {
    return Key::DownLeft;
  }
  return Key::Center;
}

/**
 * @brief 采集一次五向键：平均采样 → 更新 raw/min/max → 阈值分类 → 连续一致去抖
 * @note 失败时置 key_state().ok=false 并清空去抖计数，key 保持上次值；
 *       成功后连续 debounce_samples 次同类才更新 key，单键/组合键均为独立 Key 枚举值
 */
Status DmLcd::update_key()
{
  if (!_inited || !_adc_ready)
  {
    return Status::NOT_INIT;
  }

  uint16_t raw = 0U;
  Status   st  = read_adc_avg(raw);
  if (st != Status::OK)
  {
    _key_state.ok = false;
    _key_cand_cnt = 0U;
    return st;
  }

  if (!_key_have_stats)
  {
    _key_state.min  = raw;
    _key_state.max  = raw;
    _key_have_stats = true;
  }
  else
  {
    if (raw < _key_state.min)
    {
      _key_state.min = raw;
    }
    if (raw > _key_state.max)
    {
      _key_state.max = raw;
    }
  }
  _key_state.raw = raw;
  _key_state.ok  = true;

  const Key now = classify_key(raw);
  if (now == _key_candidate)
  {
    if (_key_cand_cnt < 255U)
    {
      ++_key_cand_cnt;
    }
  }
  else
  {
    _key_candidate = now;
    _key_cand_cnt  = 1U;
  }
  if (_key_cand_cnt >= _cfg.key.debounce_samples)
  {
    _key_state.key = _key_candidate;
  }
  return Status::OK;
}

/** @brief 清空按键状态、min/max 与去抖候选 */
void DmLcd::reset_key_state()
{
  _key_state      = KeyState {};
  _key_have_stats = false;
  _key_candidate  = Key::None;
  _key_cand_cnt   = 0U;
}

/** @brief Key 枚举转 ASCII 名称（NONE/UP/DOWN/LEFT/RIGHT/CENTER/UP+RIGHT/...） */
const char *DmLcd::key_name(Key key)
{
  switch (key)
  {
    case Key::Up:
      return "UP";
    case Key::Down:
      return "DOWN";
    case Key::Left:
      return "LEFT";
    case Key::Right:
      return "RIGHT";
    case Key::Center:
      return "CENTER";
    case Key::UpRight:
      return "UP+RIGHT";
    case Key::UpLeft:
      return "UP+LEFT";
    case Key::DownRight:
      return "DOWN+RIGHT";
    case Key::DownLeft:
      return "DOWN+LEFT";
    case Key::None:
    default:
      return "NONE";
  }
}

/* ==================== */

#endif // HAL_SPI + HAL_ADC + HAL_GPIO + H7
