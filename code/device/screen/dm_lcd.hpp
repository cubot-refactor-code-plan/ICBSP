/**
 * @file dm_lcd.hpp
 * @author Rh
 * @brief DM-MC02 板载 ST7789 240×280 SPI LCD + 五向键 ADC（PA5/ADC1_INP19）
 * @version 1.0
 * @date 2026-12-31
 *
 * @copyright Copyright (c) 2026
 *
 * @details
 *   **DM-MC02 LCD 扩展口的设备驱动**：显示（四方向旋转 + 绘图/文字）+ 五向按键 ADC 采集与按键状态。
 *   不包含页面/测试/性能统计等上层逻辑，只提供设备能力与按钮状态。
 *   支持直连 DM_MC02（ADC 配置/校准使用 H7 HAL 接口）。
 *
 *   **一、LCD 硬件与引脚（DM-MC02）**
 *
 *   | 信号 | 引脚 | 说明 |
 *   | --- | --- | --- |
 *   | SCK  | PB3  | SPI1_SCK，34.375 MHz，Mode 3（CPOL=1, CPHA=2Edge） |
 *   | MOSI | PD7  | SPI1_MOSI |
 *   | MISO | PB4  | 未使用（SPI1 为 TX-only） |
 *   | CS   | PE15 | LCD_CS，低有效，由 DmLcd 控制 |
 *   | DC   | PD10 | LCD_DC，高=数据、低=命令 |
 *   | RES  | PB11 | LCD_RES，低有效复位 |
 *   | BLK  | PB10 | LCD_BLK，高=背光开 |
 *
 *   **SPI1 必须是 TX-only + DMA，且 DMA 是必须项**（`DmLcd::init()` 会拒绝未开 DMA 或非 tx_only 的总线）：
 *     - CubeMX：SPI1 Mode = Master，Direction = **`2LINES_TXONLY`**，Data Size = 8 Bits，
 *       NSS = Software，`Master Keep IO State = Enable`；SPI1 时钟（H7 PLL 配置）使 SCK = 34.375 MHz；
 *     - CubeMX：SPI1_TX → **DMA1_Stream0**（Memory→Peripheral、MemInc、Byte、Normal、FIFO Disable），
 *       打开 **DMA1_Stream0_IRQn** 与 **SPI1_IRQn**，两者优先级 ≥ 5（与 FreeRTOS 可调用 ISR 约束一致）；
 *     - `BspSpi` 实例：`ICBSP_DMA_BUFFER(bsp_spi1) BspSpi bsp_spi1({.hspi = &hspi1, .use_dma = true, .dma_threshold = 16U, .tx_only = true});`
 *     - **`DmLcd` 实例也必须放在 `.dma_buffer`**（`_buf` 是刷屏缓冲，放 AXI SRAM 后 BspSpi 可零拷贝直接 DMA）；
 *     - 引脚由宿主的 `Config` 传入（`BspGpio::Config`），驱动内不直接引用 `LCD_*` 宏。
 *
 *   **二、五向按键 ADC（DM-MC02 LCD 扩展口 KEY）**
 *
 *   - 引脚：**PA5 = ADC1_INP19**（单端；同脚也可接 ADC2_INP19，本驱动只用传入的 ADC 句柄，默认 ADC1）。
 *   - CubeMX：开启 **ADC1**，Rank 1 选 Channel 19，PA5 配置为 Analog；12-bit 分辨率；单端；软件触发；
 *     单次转换（Continuous/Scan 关闭）；Clock Async DIV2（48 MHz）；`Overrun = Preserved`。
 *     **ADC1 必须为 12-bit**（init() 会检查；阈值按 12-bit 实测值标定）。
 *   - 采样时间：CubeMX 默认 1.5 cycles 对电阻分压源太短，`init()` 会在运行时用
 *     `HAL_ADC_ConfigChannel()` 覆盖为 **810.5 cycles**（最长档，不需要改 CubeMX 的采样时间），并做 H7 偏移校准。
 *   - 电阻分压按键实测平均码值（12-bit，16 次平均；空闲 ~4090）：
 *     | 状态 | 无 | 上 | 下 | 左 | 右 | 中 | 上右 | 上左 | 下右 | 下左 |
 *     | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
 *     | 码值 | 4090 | 1640 | 820 | 2465 | 3280 | 0 | 1492 | 1300 | 782 | 721 |
 *     相邻档取中点作阈值；默认 16 次平均、连续 2 次分类一致（约 200 ms）才切换方向。
 *     组合键与单键一样作为独立的 Key 状态返回（UpRight / UpLeft / DownRight / DownLeft）。
 *   - ADC 句柄在 `Config::hadc` 传入（例如 `&hadc1`）；没传入 / 未初始化 / 非 12-bit 时 `init()` 返回 `BAD_ARG`。
 *
 *   **三、显示方向（横竖 × 2 = 四种）**
 *
 *   | Rotation | 分辨率 | MADCTL | 面板 GRAM 偏移 |
 *   | --- | --- | --- | --- |
 *   | `PORTRAIT` | 240×280 | `0xC0`（MY\|MX） | y + 20 |
 *   | `LANDSCAPE_CCW` | 280×240 | `0x60`（MX\|MV） | x + 20 |
 *   | `PORTRAIT_180` | 240×280 | `0x00` | y + 20 |
 *   | `LANDSCAPE_CW` | 280×240 | `0xA0`（MY\|MV） | x + 20 |
 *
 *   `Config::rotation` 为初始方向，`set_rotation()` 可在运行时切换（发 0x36、更新 width()/height()）；
 *   切换后屏幕内容需由调用方按新 width()/height() 重绘。
 *
 *   **四、初始化与使用（实例放 `.dma_buffer`，在调度器启动后的任务里 init）**
 *
 *   ```cpp
 *   // board_cfg.cpp
 *   ICBSP_DMA_BUFFER(lcd) DmLcd lcd(bsp_spi1, {
 *       .cs = {LCD_CS_GPIO_Port, LCD_CS_Pin},
 *       .dc = {LCD_DC_GPIO_Port, LCD_DC_Pin},
 *       .res = {LCD_RES_GPIO_Port, LCD_RES_Pin},
 *       .blk = {LCD_BLK_GPIO_Port, LCD_BLK_Pin},
 *       .hadc = &hadc1,
 *   });
 *
 *   // 任务里（调度器启动后；init() 需要 HAL_GetTick 超时与 vTaskDelay）
 *   ICBSP_CHECK(lcd.init() == Status::OK);
 *   for (;;) {
 *     (void)lcd.update_key();     // 16 次 ADC 平均 + 分类 + 2 次去抖，更新 key_state()
 *     // 上层按需用绘图接口显示 key_state() / key_name()：
 *     //   lcd.fill(...); lcd.show_string(..., DmLcd::key_name(lcd.key()), ...);
 *     vTaskDelay(pdMS_TO_TICKS(100));
 *   }
 *   // 显示接口：
 *   (void)lcd.fill(0, 0, lcd.width(), lcd.height(), DmLcd::BLACK);
 *   (void)lcd.show_string(8, 8, "HELLO", DmLcd::WHITE, DmLcd::BLACK, 24, 0);
 *   ```
 *
 * @note `init()` 会阻塞 ~260 ms（复位 10 ms + 释放后 120 ms + Sleep Out 120 ms + 10 ms）；
 *       调度器已运行时用 `vTaskDelay` 让出 CPU，调度器未启动时用 `bsp_dwt` 忙等。
 *       由于 `BspSpi` 超时依赖 `HAL_GetTick()`，建议在调度器启动后的任务里 init（不要在 `board_init()` 里）。
 * @note 本类非线程安全：同一时刻只能由一个任务调用绘图 / 按键接口；不能在中断里调用。
 * @note 绘图接口返回 `Status`：SPI 锁超时、DMA 超时或 HAL 错误会向上返回，不再吞掉错误；
 *       屏幕坐标越界按裁剪处理（裁剪后为空返回 OK）。
 * @note 本类不创建任务、不申请堆内存；对象内的 `_buf[1024]` 必须能被 DMA 访问（放 `.dma_buffer`）。
 */

#ifndef __DM_LCD_HPP__
#define __DM_LCD_HPP__

#include "bsp/bsp_series.hpp" // IWYU pragma: keep（系列选择 / HAL 模块开关）

#if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_ADC_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED) && ICBSP_SERIES_H7

#  include <stddef.h>
#  include <stdint.h>

#  include "bsp/bsp_gpio.hpp" // BspGpio::Config（CS / DC / RES / BLK）
#  include "bsp/bsp_spi.hpp"  // BspSpi（TX-only + DMA）
#  include "service/system/status_code.hpp"


/**
 * @brief DM-MC02 ST7789 240×280 LCD + 五向键 ADC 设备
 */
class DmLcd
{
public:
  /* ==================== 枚举与配置 ==================== */

  ///< 显示方向（相对 ST7789 竖屏基准；MADCTL/偏移见文件头）
  enum class Rotation : uint8_t
  {
    PORTRAIT      = 0, ///< 竖屏 240×280，MADCTL=0xC0，y 偏移 20
    LANDSCAPE_CCW = 1, ///< 横屏 280×240，MADCTL=0x60，x 偏移 20（画面逆时针 90°）
    PORTRAIT_180  = 2, ///< 竖屏倒置 240×280，MADCTL=0x00，y 偏移 20
    LANDSCAPE_CW  = 3, ///< 横屏 280×240，MADCTL=0xA0，x 偏移 20（画面顺时针 90°）
  };

  ///< 常用颜色（RGB565）
  enum class Color : uint16_t
  {
    WHITE      = 0xFFFF,
    BLACK      = 0x0000,
    BLUE       = 0x001F,
    BRED       = 0xF81F,
    GRED       = 0xFFE0,
    GBLUE      = 0x07FF,
    RED        = 0xF800,
    MAGENTA    = 0xF81F,
    GREEN      = 0x07E0,
    CYAN       = 0x7FFF,
    YELLOW     = 0xFFE0,
    BROWN      = 0xBC40,
    BRRED      = 0xFC07,
    GRAY       = 0x8430,
    DARKBLUE   = 0x01CF,
    LIGHTBLUE  = 0x7D7C,
    GRAYBLUE   = 0x5458,
    LIGHTGREEN = 0x841F,
    LGRAY      = 0xC618,
    LGRAYBLUE  = 0xA651,
    LBBLUE     = 0x2B12,
  };

  ///< 颜色便捷常量（等价于 Color::XXX）
  static constexpr Color WHITE      = Color::WHITE;
  static constexpr Color BLACK      = Color::BLACK;
  static constexpr Color BLUE       = Color::BLUE;
  static constexpr Color BRED       = Color::BRED;
  static constexpr Color GRED       = Color::GRED;
  static constexpr Color GBLUE      = Color::GBLUE;
  static constexpr Color RED        = Color::RED;
  static constexpr Color MAGENTA    = Color::MAGENTA;
  static constexpr Color GREEN      = Color::GREEN;
  static constexpr Color CYAN       = Color::CYAN;
  static constexpr Color YELLOW     = Color::YELLOW;
  static constexpr Color BROWN      = Color::BROWN;
  static constexpr Color BRRED      = Color::BRRED;
  static constexpr Color GRAY       = Color::GRAY;
  static constexpr Color DARKBLUE   = Color::DARKBLUE;
  static constexpr Color LIGHTBLUE  = Color::LIGHTBLUE;
  static constexpr Color GRAYBLUE   = Color::GRAYBLUE;
  static constexpr Color LIGHTGREEN = Color::LIGHTGREEN;
  static constexpr Color LGRAY      = Color::LGRAY;
  static constexpr Color LGRAYBLUE  = Color::LGRAYBLUE;
  static constexpr Color LBBLUE     = Color::LBBLUE;

  ///< 五向键识别结果（单键 + 双键组合）
  enum class Key : uint8_t
  {
    None = 0U, ///< 无按键（空闲）
    Up,        ///< 上
    Down,      ///< 下
    Left,      ///< 左
    Right,     ///< 右
    Center,    ///< 按下（中键）
    UpRight,   ///< 上 + 右
    UpLeft,    ///< 上 + 左
    DownRight, ///< 下 + 右
    DownLeft,  ///< 下 + 左
  };

  /** @brief 五向键 ADC 配置（默认值按 DM-MC02 实测标定；12-bit） */
  struct KeyConfig
  {
    uint32_t adc_channel           = ADC_CHANNEL_19;             ///< PA5 = ADC1_INP19
    uint32_t sampling_time         = ADC_SAMPLETIME_810CYCLES_5; ///< 采样时间（init 时覆盖 CubeMX）
    uint32_t conv_timeout_ms       = 10U;                        ///< 单次转换轮询超时（ms）
    uint8_t  avg_samples           = 16U;                        ///< 每次平均次数
    uint8_t  debounce_samples      = 2U;                         ///< 连续一致次数才切换方向
    uint16_t th_none_right         = 3685U;                      ///< 无键 / 右 分界：(4090+3280)/2
    uint16_t th_right_left         = 2873U;                      ///< 右 / 左 分界：(3280+2465)/2
    uint16_t th_left_up            = 2053U;                      ///< 左 / 上 分界：(2465+1640)/2
    uint16_t th_up_upright         = 1566U;                      ///< 上 / 上右 分界：(1640+1492)/2
    uint16_t th_upright_upleft     = 1396U;                      ///< 上右 / 上左 分界：(1492+1300)/2
    uint16_t th_upleft_down        = 1060U;                      ///< 上左 / 下 分界：(1300+820)/2
    uint16_t th_down_downright     = 801U;                       ///< 下 / 下右 分界：(820+782)/2
    uint16_t th_downright_downleft = 752U;                       ///< 下右 / 下左 分界：(782+721)/2
    uint16_t th_downleft_center    = 360U;                       ///< 下左 / 中 分界：(721+0)/2
  };

  /** @brief 设备配置（聚合体，指定初始化器按字段顺序写） */
  struct Config
  {
    BspGpio::Config    cs;                                       ///< LCD 片选（本板 PE15，低有效）
    BspGpio::Config    dc;                                       ///< LCD 数据/命令（本板 PD10）
    BspGpio::Config    res;                                      ///< LCD 复位（本板 PB11，低有效）
    BspGpio::Config    blk;                                      ///< LCD 背光（本板 PB10，高有效）
    Rotation           rotation       = Rotation::LANDSCAPE_CCW; ///< 初始显示方向
    uint16_t           panel_offset   = 20U;                     ///< 240×280 面板在 240×320 GRAM 中的偏移（行数）
    uint32_t           spi_timeout_ms = 100U;                    ///< BspSpi 取锁 / 每段传输超时（ms）
    ADC_HandleTypeDef *hadc           = nullptr;                 ///< 五向键 ADC 句柄（本板 &hadc1，12-bit）
    KeyConfig          key;                                      ///< 五向键 ADC 参数
  };

  /** @brief 五向键状态快照（调用 update_key() 后更新） */
  struct KeyState
  {
    Key      key = Key::None; ///< 去抖后的方向/组合键
    uint16_t raw = 0U;        ///< 最近一次平均原始码值（12-bit）
    uint16_t min = 0U;        ///< 初始化以来最小原始码值
    uint16_t max = 0U;        ///< 初始化以来最大原始码值
    bool     ok  = false;     ///< 最近一次 ADC 采集是否成功
  };

  static constexpr uint16_t PANEL_WIDTH  = 240U; ///< 面板列数（ST7789 240×320 GRAM 的可见列）
  static constexpr uint16_t PANEL_HEIGHT = 280U; ///< 面板可见行数（240×280 面板）

  /* ==================== */

  /* ==================== 构造与初始化 ==================== */

  /**
   * @brief 构造：绑定 SPI 总线并保存配置，不访问硬件
   * @param spi 已配置为 TX-only + DMA 的 BspSpi（本板 bsp_spi1）
   * @param cfg 引脚、初始方向、ADC 句柄等配置
   */
  DmLcd(BspSpi &spi, const Config &cfg);

  DmLcd(const DmLcd &)            = delete;
  DmLcd &operator=(const DmLcd &) = delete;

  /**
   * @brief 初始化 LCD（复位、背光、寄存器、MADCTL）并配置/校准五向键 ADC
   * @return OK=成功；NOT_INIT=BspSpi 未初始化或 SPI 句柄无效；
   *         BAD_ARG=引脚/方向/参数非法、BspSpi 未开 tx_only 或未开 DMA、ADC 句柄无效或非 12-bit；
   *         TIMEOUT/IO_ERROR/BUSY=SPI 或 ADC 操作失败
   * @note 可重复调用（重新初始化硬件并清空按键统计/页面缓存）；建议在调度器启动后的任务里调用。
   */
  Status init();

  /** @brief init() 是否成功 */
  bool is_initialized() const
  {
    return _inited;
  }

  /* ==================== */

  /* ==================== 显示控制 ==================== */

  /**
   * @brief 运行时切换显示方向（发送 MADCTL 0x36 并更新 width()/height()）
   * @return OK=成功；NOT_INIT=未 init；BAD_ARG=方向非法；其他=SPI 传输失败
   * @note 切换后屏幕内容不会自动重绘，调用方按新的 width()/height() 重绘。
   */
  Status set_rotation(Rotation rotation);

  /** @brief 当前显示方向 */
  Rotation rotation() const
  {
    return _rotation;
  }

  /** @brief 当前方向是否横屏（280×240） */
  bool is_landscape() const
  {
    return _landscape;
  }

  /** @brief 当前方向下逻辑宽度（横屏 280 / 竖屏 240） */
  uint16_t width() const
  {
    return _width;
  }

  /** @brief 当前方向下逻辑高度（横屏 240 / 竖屏 280） */
  uint16_t height() const
  {
    return _height;
  }

  /** @brief 背光开关（true=亮，false=灭） */
  Status set_backlight(bool on);

  /* ==================== */

  /* ==================== 绘图接口（返回传输状态） ==================== */

  /**
   * @brief 指定区域填充颜色（[x0, x1) × [y0, y1)，越界自动裁剪）
   * @return OK=完成；BAD_ARG 不会返回（越界裁剪为空视为成功）；其他=SPI 传输失败
   */
  Status fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, Color color);

  /** @brief 画点（越界忽略） */
  Status draw_point(uint16_t x, uint16_t y, Color color);

  /** @brief 画线（Bresenham；自动裁剪到屏幕内，水平/垂直线走块填充） */
  Status draw_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, Color color);

  /** @brief 画矩形边框（自动裁剪） */
  Status draw_rectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, Color color);

  /** @brief 画圆（中点画圆法，仅描边；越界点自动丢弃） */
  Status draw_circle(uint16_t x0, uint16_t y0, uint8_t r, Color color);

  /**
   * @brief 显示单个 ASCII 字符（32~126）
   * @param sizey 字高，仅支持 12 / 16 / 24 / 32（字宽 = 字高 / 2）
   * @param mode 0=非叠加（前景+背景），1=叠加（仅前景点，保留原背景；按连续像素段写入）
   * @return OK=完成；BAD_ARG=参数非法；其他=SPI 传输失败
   */
  Status show_char(uint16_t x, uint16_t y, uint8_t num, Color fc, Color bc, uint8_t sizey, uint8_t mode);

  /** @brief 显示字符串（自动横向排列，越界裁剪；遇到 '\0' 停止） */
  Status show_string(uint16_t x, uint16_t y, const char *s, Color fc, Color bc, uint8_t sizey, uint8_t mode);

  /** @brief 显示无符号整数（高位补空格；len 1~10） */
  Status show_int_num(uint16_t x, uint16_t y, uint16_t num, uint8_t len, Color fc, Color bc, uint8_t sizey);

  /**
   * @brief 显示带符号浮点数（先按字段宽度清背景再绘制）
   * @param len 整数部分显示位数（1~9；超出只显示低 len 位）
   * @param decimal 小数位数（0~9）
   * @return OK=完成；BAD_ARG=参数非法/NaN/超出范围；其他=SPI 传输失败
   */
  Status show_float_num(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey);

  /** @brief 显示非负浮点数（保留符号列空白，与 show_float_num 对齐） */
  Status show_float_num1(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey);

  /** @brief 显示十六进制数（大写，高位补空格；len 1~8） */
  Status show_hex_num(uint16_t x, uint16_t y, uint16_t num, uint8_t len, Color fc, Color bc, uint8_t sizey);

  /**
   * @brief 显示图片（RGB565 大端，按行优先：先第一行从左到右，再第二行…）
   * @param width  图片宽度（x 方向像素数）
   * @param height 图片高度（y 方向像素数）
   * @param pic    图片数据（每像素 2 字节，大端 RGB565）
   * @return OK=完成；BAD_ARG=参数非法；其他=SPI 传输失败
   */
  Status show_picture(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t pic[]);

  /* ==================== */

  /* ==================== 五向键 ADC ==================== */

  /**
   * @brief 采集一次五向键：平均 avg_samples 次 ADC 转换、更新 raw/min/max、分类并去抖
   * @return OK=成功；NOT_INIT=未 init 或 ADC 未就绪；TIMEOUT/BUSY/IO_ERROR=ADC 操作失败
   * @note 失败时 key_state().ok 置 false，key 保持上一次值；成功后按 debounce_samples 去抖。
   *       建议每 100 ms 调用一次（连续 2 次一致约 200 ms 切方向）。
   */
  Status update_key();

  /** @brief 最近一次五向键状态快照（只读引用；非线程安全） */
  const KeyState &key_state() const
  {
    return _key_state;
  }

  /** @brief 当前去抖后的方向/组合键 */
  Key key() const
  {
    return _key_state.key;
  }

  /** @brief 清空按键统计（min/max、去抖候选、当前方向） */
  void reset_key_state();

  /** @brief 按键/方向名称（ASCII，供上层显示用） */
  static const char *key_name(Key key);

  /* ==================== */

private:
  /* ==================== 私有实现 ==================== */

  static constexpr size_t BUF_SIZE = 1024U; ///< 像素发送缓冲（512 个 RGB565 像素）

  bool     _inited    = false; ///< init() 是否成功
  bool     _adc_ready = false; ///< ADC 是否已配置/校准
  BspSpi  &_spi;               ///< 绑定的 SPI 总线（tx_only + DMA）
  Config   _cfg;               ///< 配置副本
  BspGpio  _cs;                ///< 片选
  BspGpio  _dc;                ///< 数据/命令
  BspGpio  _res;               ///< 复位
  BspGpio  _blk;               ///< 背光
  Rotation _rotation;          ///< 当前方向
  bool     _landscape = false; ///< 当前是否横屏
  uint16_t _width     = 280U;  ///< 当前逻辑宽度
  uint16_t _height    = 240U;  ///< 当前逻辑高度

  KeyState _key_state;                  ///< 最近一次按键状态
  bool     _key_have_stats = false;     ///< min/max 是否已初始化
  Key      _key_candidate  = Key::None; ///< 去抖候选
  uint8_t  _key_cand_cnt   = 0U;        ///< 候选连续出现次数

  uint8_t _buf[BUF_SIZE] = {}; ///< 批量发送缓冲（DmLcd 实例应放 .dma_buffer）

  /** @brief 发送命令+参数（CS/DC 控制，经 _spi） */
  Status write_command_params(uint8_t cmd, const uint8_t *params, size_t len);

  /** @brief 发送像素/数据（DC=1，经 _spi） */
  Status write_data(const uint8_t *data, size_t len);

  /** @brief 设置地址窗口并发送 RAMWR（0x2C），按当前方向加面板偏移 */
  Status address_set(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2);

  /** @brief show_float_num/show_float_num1 的公共实现 */
  Status show_fixed(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, Color fc, Color bc, uint8_t sizey, bool show_sign);

  /** @brief 求幂 */
  static uint32_t mypow(uint8_t m, uint8_t n);

  /** @brief 方向合法性 / 分辨率 / MADCTL 辅助 */
  static bool     rotation_is_valid(Rotation rotation);
  static bool     rotation_is_landscape(Rotation rotation);
  static uint16_t rotation_width(Rotation rotation);
  static uint16_t rotation_height(Rotation rotation);
  static uint8_t  rotation_madctl(Rotation rotation);
  static Status   hal_status(HAL_StatusTypeDef hs);

  /** @brief 五向键：配置/校准 ADC，单次平均采样与阈值分类 */
  Status init_adc();
  Status read_adc_avg(uint16_t &out);
  Key    classify_key(uint16_t raw) const;

  /* ==================== */
};

#endif // HAL_SPI + HAL_ADC + HAL_GPIO + H7

#endif // __DM_LCD_HPP__
