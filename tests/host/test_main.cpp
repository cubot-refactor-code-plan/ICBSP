/**
 * @file test_main.cpp
 * @brief algorithm/ 的主机侧单元测试（阶段 3）：PID（F4、NaN）、四元数（F1、零模长）、Matrix、RLS、EKF
 *
 * @details 不依赖硬件、RTOS 和第三方测试框架：每条判据失败时打印文件 / 行号，进程返回失败条数。
 *          构建与运行见同目录 CMakeLists.txt（`cmake -S tests/host -B build/host && cmake --build build/host && ctest --test-dir build/host`）。
 */

#include "algorithm/math/matrix.hpp"
#include "algorithm/math/quaternion.hpp"
#include "algorithm/observer/filter_ekf.hpp"
#include "algorithm/observer/rls.hpp"
#include "algorithm/pid.hpp"
#include "device/motor/emmv5_protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
int g_fail  = 0;
int g_check = 0;

#define CHECK(cond)                                               \
  do                                                              \
  {                                                               \
    ++g_check;                                                    \
    if (!(cond))                                                  \
    {                                                             \
      ++g_fail;                                                   \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
    }                                                             \
  } while (0)

bool near(double a, double b, double tol)
{
  return std::fabs(a - b) <= tol;
}

const float NaN = std::numeric_limits<float>::quiet_NaN();

/* ==================== PID ==================== */

void test_pid_basic()
{
  PID p(PID::Config(2.0f, 0.0f, 0.0f, 100.0f));
  CHECK(near(p.calc(10.0f, 4.0f), 12.0f, 1e-6));   // 纯 P：2 × (10 − 4)
  CHECK(near(p.calc(100.0f, 0.0f), 100.0f, 1e-6)); // 输出限幅
  CHECK(near(p.calc(-100.0f, 0.0f), -100.0f, 1e-6));
  const PID::Data d = p.get();
  CHECK(d.target == -100.0f && d.feedback == 0.0f && d.output == -100.0f);
}

/** @brief F4：i_max = 0 时积分上限跟随 out_max，链式配置与 Config 配置一致 */
void test_pid_f4()
{
  PID a(PID::Config(0.0f, 1.0f, 0.0f, 50.0f)); // Config 配置，i_max = 0
  PID b {PID::Config()};
  b.ki(1.0f).limit_output(50.0f); // 链式配置
  float oa = 0.0f;
  float ob = 0.0f;
  for (int i = 0; i < 1000; ++i)
  {
    oa = a.calc(10.0f, 0.0f);
    ob = b.calc(10.0f, 0.0f);
  }
  CHECK(near(oa, 50.0f, 1e-4));
  CHECK(near(ob, 50.0f, 1e-4));
  // 反向：积分不会因为前面累积过头而迟迟退不下来（已钳位在 out_max）
  float back = 0.0f;
  for (int i = 0; i < 60; ++i)
  {
    back = a.calc(-10.0f, 0.0f);
  }
  CHECK(back < 0.0f);
  // 显式 i_max 生效
  PID   c(PID::Config(0.0f, 1.0f, 0.0f, 50.0f, 0.0f, 20.0f));
  float oc = 0.0f;
  for (int i = 0; i < 1000; ++i)
  {
    oc = c.calc(10.0f, 0.0f);
  }
  CHECK(near(oc, 20.0f, 1e-4));
}

/** @brief 非有限输入丢弃并计数，输出保持上一次 */
void test_pid_nan()
{
  PID         p(PID::Config(1.0f, 0.1f, 0.0f, 100.0f));
  const float o1 = p.calc(5.0f, 0.0f);
  const float o2 = p.calc(NaN, 0.0f);
  const float o3 = p.calc(5.0f, NaN);
  CHECK(std::isfinite(o2) && std::isfinite(o3));
  CHECK(o2 == o1 && o3 == o1);
  CHECK(p.get_nonfinite_count() == 2U);
  const float o4 = p.feed_forward(NaN);
  CHECK(std::isfinite(o4));
  CHECK(p.get_nonfinite_count() == 3U);
  const float o5 = p.calc(5.0f, 0.0f); // 恢复正常输入后继续工作
  CHECK(std::isfinite(o5) && o5 > o1);
}

/** @brief 积分暂停：暂停期间积分项不变（也不被积分分离清零），恢复后继续累加 */
void test_pid_integral_hold()
{
  PID         p(PID::Config(0.0f, 1.0f, 0.0f, 100.0f, 0.0f, 0.0f, 0.0f, 0.0f, 5.0f)); // 纯 I，积分分离阈值 5
  const float o1 = p.calc(2.0f, 0.0f);                                                // 积分 2
  CHECK(near(o1, 2.0f, 1e-6) && !p.is_integral_held());
  p.set_integral_hold(true);
  CHECK(p.is_integral_held());
  CHECK(near(p.calc(2.0f, 0.0f), 2.0f, 1e-6));  // 不累加
  CHECK(near(p.calc(10.0f, 0.0f), 2.0f, 1e-6)); // 误差超过分离阈值也不清零
  p.reset();
  CHECK(p.is_integral_held()); // reset() 不改变暂停状态
  p.set_integral_hold(false);
  p.calc(2.0f, 0.0f);
  CHECK(near(p.calc(2.0f, 0.0f), 4.0f, 1e-6)); // 恢复累加
}

/* ==================== */


/* ==================== 四元数 ==================== */

/** @brief F1：默认 / 零模长 / NaN 都退回单位四元数，不产生 NaN */
void test_quat_f1()
{
  const Quaternion id = Quaternion::identity();
  CHECK(id.w == 1.0 && id.x == 0.0 && id.y == 0.0 && id.z == 0.0);
  const Quaternion z = Quaternion::from_array((const double[4]) {0.0, 0.0, 0.0, 0.0}).normalized();
  CHECK(z.w == 1.0 && z.x == 0.0);
  const Quaternion n = Quaternion::from_array((const double[4]) {std::nan(""), 0.0, 0.0, 0.0}).normalized();
  CHECK(n.w == 1.0 && std::isfinite(n.x));
  const Vector3 rv = Quaternion::identity().rotation_vector();
  CHECK(rv.x == 0.0 && rv.y == 0.0 && rv.z == 0.0);
  const Quaternion tiny = Quaternion::from_rotation_vector({1e-12, 0.0, 0.0}); // 小角度一阶近似，不除零
  CHECK(std::isfinite(tiny.w) && near(tiny.norm(), 1.0, 1e-9));
}

void test_quat_rotation()
{
  // 绕 z 转 90°：x 轴 → y 轴
  const Quaternion q = Quaternion::from_axis_angle({0.0, 0.0, 1.0}, ICBSP_PI / 2.0);
  double           r[3][3];
  q.to_matrix(r);
  CHECK(near(r[0][0], 0.0, 1e-12) && near(r[1][0], 1.0, 1e-12));
  double yaw = 0.0, pitch = 0.0, roll = 0.0;
  q.to_euler_zyx(yaw, pitch, roll);
  CHECK(near(yaw, ICBSP_PI / 2.0, 1e-9) && near(pitch, 0.0, 1e-9) && near(roll, 0.0, 1e-9));
  // 旋转向量往返
  const Quaternion q2 = Quaternion::from_rotation_vector({0.3, -0.2, 0.5});
  const Vector3    v2 = q2.rotation_vector();
  CHECK(near(v2.x, 0.3, 1e-9) && near(v2.y, -0.2, 1e-9) && near(v2.z, 0.5, 1e-9));
  // q · conj(q) = 单位
  const Quaternion e = q2 * q2.conj();
  CHECK(near(e.w, 1.0, 1e-12) && near(e.x, 0.0, 1e-12));
  // 积分：绕 x 以 1 rad/s 积分 1 s（1000 步）≈ 转 1 rad
  Quaternion s = Quaternion::identity();
  for (int i = 0; i < 1000; ++i)
  {
    s = s.integrate({1.0, 0.0, 0.0}, 0.001);
  }
  CHECK(near(s.rotation_vector().x, 1.0, 1e-6) && near(s.norm(), 1.0, 1e-12));
  // slerp 端点与中点
  const Quaternion a = Quaternion::identity();
  const Quaternion b = Quaternion::from_axis_angle({0.0, 1.0, 0.0}, 1.0);
  CHECK(near(Quaternion::slerp(a, b, 0.0).dot(a), 1.0, 1e-9));
  CHECK(near(Quaternion::slerp(a, b, 1.0).dot(b), 1.0, 1e-9));
  CHECK(near(Quaternion::slerp(a, b, 0.5).rotation_vector().y, 0.5, 1e-9));
}

/* ==================== */


/* ==================== Matrix ==================== */

void test_matrix()
{
  const float ad[6] = {1, 2, 3, 4, 5, 6};
  const float bd[6] = {7, 8, 9, 10, 11, 12};
  const auto  a     = MatrixF32<2, 3>::from_array(ad);
  const auto  b     = MatrixF32<3, 2>::from_array(bd);
  const auto  c     = a * b; // [[58, 64], [139, 154]]
  CHECK(c[0][0] == 58.0f && c[0][1] == 64.0f && c[1][0] == 139.0f && c[1][1] == 154.0f);
  const auto at = a.transpose();
  CHECK(at[2][0] == 3.0f && at[0][1] == 4.0f);
  const float     md[9] = {4, 7, 2, 3, 6, 1, 2, 5, 3};
  const auto      m     = MatrixF32<3, 3>::from_array(md);
  MatrixF32<3, 3> inv;
  CHECK(m.inverse(inv));
  CHECK((m * inv).approx_equal(MatrixF32<3, 3>::identity(), 1e-4f));
  CHECK(near(m.trace(), 13.0, 1e-6));
  const float     sd[9] = {1, 2, 3, 2, 4, 6, 1, 1, 1}; // 奇异
  MatrixF32<3, 3> sinv;
  CHECK((!MatrixF32<3, 3>::from_array(sd).inverse(sinv)));
  const float vd[3] = {3, 4, 0};
  CHECK(near(MatrixF32<3, 1>::from_array(vd).norm(), 5.0, 1e-6));
}

/* ==================== */


/* ==================== RLS ==================== */

void test_rls()
{
  // 辨识 y = 2.5·u − 1.0
  Rls<2, 1> rls(Rls<2, 1>::Config(1.0f, 1000.0f));
  CHECK(rls.init() == Status::OK);
  uint32_t seed = 12345U;
  for (int i = 0; i < 200; ++i)
  {
    seed              = seed * 1664525U + 1013904223U;
    const float u     = static_cast<float>(seed >> 8) / 16777216.0f * 4.0f - 2.0f;
    const float xd[2] = {u, 1.0f};
    const float yd[1] = {2.5f * u - 1.0f};
    (void)rls.update(MatrixF32<2, 1>::from_array(xd), MatrixF32<1, 1>::from_array(yd));
  }
  CHECK(near(rls.omega()[0][0], 2.5, 1e-3));
  CHECK(near(rls.omega()[1][0], -1.0, 1e-3));
  CHECK(rls.get_update_count() == 200U);
  // 非有限样本：丢弃、计数、参数不变
  const float a0    = rls.omega()[0][0];
  const float xd[2] = {NaN, 1.0f};
  const float yd[1] = {0.0f};
  CHECK(rls.update(MatrixF32<2, 1>::from_array(xd), MatrixF32<1, 1>::from_array(yd)) == Status::BAD_ARG);
  CHECK(rls.get_reject_count() == 1U);
  CHECK(rls.omega()[0][0] == a0);
  // set_omega()：只改 Ω，P 不变；非有限值不写入
  const float cov00 = rls.covariance()[0][0];
  const float om[2] = {1.0f, 0.5f};
  CHECK(rls.set_omega(MatrixF32<2, 1>::from_array(om)) == Status::OK);
  CHECK(rls.omega()[0][0] == 1.0f && rls.omega()[1][0] == 0.5f);
  CHECK(rls.covariance()[0][0] == cov00);
  const float om_nan[2] = {NAN, 0.0f};
  CHECK(rls.set_omega(MatrixF32<2, 1>::from_array(om_nan)) == Status::BAD_ARG);
  CHECK(rls.omega()[0][0] == 1.0f);
  Rls<2, 1> not_init;
  CHECK(not_init.set_omega(MatrixF32<2, 1>::from_array(om)) == Status::NOT_INIT);
  // 参数非法
  Rls<2, 1> bad(Rls<2, 1>::Config(1.5f, 1000.0f));
  CHECK(bad.init() == Status::BAD_ARG);
  // 遗忘因子 < 1 且激励不足：tr(P) 被限住，不会溢出
  Rls<2, 1> forget(Rls<2, 1>::Config(0.9f, 10.0f));
  CHECK(forget.init() == Status::OK);
  const float zx[2] = {0.0f, 0.0f};
  for (int i = 0; i < 2000; ++i)
  {
    (void)forget.update(MatrixF32<2, 1>::from_array(zx), MatrixF32<1, 1>::from_array(yd));
  }
  CHECK(forget.get_trace_limit_count() > 0U);
  CHECK(std::isfinite(forget.omega()[0][0]));
}

/* ==================== */

/* ==================== EKF ==================== */

// 二维常值模型 x_k = x_{k-1}，测量 z = x0（与线性化接口的结果对比）
MatrixF32<2, 1> ekf_f(const MatrixF32<2, 1> &x, const MatrixF32<2, 1> &, float)
{
  return x;
}
MatrixF32<2, 2> ekf_df_dx(const MatrixF32<2, 1> &, const MatrixF32<2, 1> &, float)
{
  return MatrixF32<2, 2>::identity();
}
MatrixF32<2, 2> ekf_df_dw(const MatrixF32<2, 1> &, const MatrixF32<2, 1> &, float)
{
  return MatrixF32<2, 2>::identity();
}
MatrixF32<1, 1> ekf_h(const MatrixF32<2, 1> &x, float)
{
  return MatrixF32<1, 1>::constant(x[0][0]);
}
MatrixF32<1, 2> ekf_dh_dx(const MatrixF32<2, 1> &, float)
{
  const float d[2] = {1.0f, 0.0f};
  return MatrixF32<1, 2>::from_array(d);
}
MatrixF32<1, 1> ekf_dh_dv(const MatrixF32<2, 1> &, float)
{
  return MatrixF32<1, 1>::identity();
}

void test_ekf_linearized()
{
  // P0 带相关项，测量 x0 时 x1 也会被修正
  const float                      p0d[4] = {1.0f, 0.5f, 0.5f, 1.0f};
  const FilterEkf<2, 2, 1>::Config cfg {.f     = ekf_f,
                                        .df_dx = ekf_df_dx,
                                        .df_dw = ekf_df_dw,
                                        .h     = ekf_h,
                                        .dh_dx = ekf_dh_dx,
                                        .dh_dv = ekf_dh_dv,
                                        .q     = MatrixF32<2, 2>(),
                                        .r     = MatrixF32<1, 1>::constant(1.0f),
                                        .p0    = MatrixF32<2, 2>::from_array(p0d),
                                        .dt    = 0.001f};
  FilterEkf<2, 2, 1>               native(cfg);
  FilterEkf<2, 2, 1>               lin(cfg);
  CHECK(native.init() == Status::OK);
  CHECK(lin.init() == Status::OK);

  const MatrixF32<1, 1> z = MatrixF32<1, 1>::constant(2.0f);
  // ν = 2，S = 1 + 1 = 2，ε = 4 / 2 = 2
  CHECK(near(lin.calc_nis(z, ekf_h(lin.get_state(), 0.0f), ekf_dh_dx(lin.get_state(), 0.0f), MatrixF32<1, 1>::constant(1.0f)), 2.0, 1e-6));

  CHECK(native.update(z) == Status::OK);
  CHECK(lin.update(z, ekf_h(lin.get_state(), 0.0f), ekf_dh_dx(lin.get_state(), 0.0f), MatrixF32<1, 1>::constant(1.0f)) == Status::OK);
  CHECK(near(lin.get_state()[0][0], native.get_state()[0][0], 1e-6)); // K = [0.5; 0.25]
  CHECK(near(lin.get_state()[1][0], native.get_state()[1][0], 1e-6));
  CHECK(near(lin.get_state()[1][0], 0.5, 1e-6));
  CHECK(near(lin.get_covariance()[1][1], native.get_covariance()[1][1], 1e-6));

  // 冻结 x1：x1 不变，P 仍对称且 x1 的方差不减小
  FilterEkf<2, 2, 1> frz(cfg);
  CHECK(frz.init() == Status::OK);
  const bool freeze[2] = {false, true};
  CHECK(frz.update(z, ekf_h(frz.get_state(), 0.0f), ekf_dh_dx(frz.get_state(), 0.0f), MatrixF32<1, 1>::constant(1.0f), freeze) == Status::OK);
  CHECK(frz.get_state()[1][0] == 0.0f);
  CHECK(near(frz.get_state()[0][0], 1.0, 1e-6));
  CHECK(frz.get_covariance()[0][1] == frz.get_covariance()[1][0]);
  CHECK(frz.get_covariance()[1][1] >= 1.0f - 1e-6f);

  // 不同维度：一次 2 维测量（两个分量各测一次）
  const float h2d[4] = {1.0f, 0.0f, 0.0f, 1.0f};
  const float z2d[2] = {1.0f, -1.0f};
  CHECK(lin.update(MatrixF32<2, 1>::from_array(z2d), lin.get_state(), MatrixF32<2, 2>::from_array(h2d), MatrixF32<2, 2>::identity()) == Status::OK);
  // 非有限输入：丢弃、状态不变
  const MatrixF32<2, 1> before  = lin.get_state();
  const float           nan2[2] = {NaN, 0.0f};
  CHECK(lin.update(MatrixF32<2, 1>::from_array(nan2), lin.get_state(), MatrixF32<2, 2>::from_array(h2d), MatrixF32<2, 2>::identity()) == Status::BAD_ARG);
  CHECK(lin.get_state() == before);
  CHECK(lin.calc_nis(MatrixF32<2, 1>::from_array(nan2), lin.get_state(), MatrixF32<2, 2>::from_array(h2d), MatrixF32<2, 2>::identity()) < 0.0f);

  // 不给测量模型：init() 可以成功，只能用线性化接口；只给一部分则 init() 失败
  FilterEkf<2, 2, 1> no_h({.f = ekf_f, .df_dx = ekf_df_dx, .df_dw = ekf_df_dw});
  CHECK(no_h.init() == Status::OK);
  CHECK(no_h.update(z) == Status::NOT_SUPPORTED);
  CHECK(no_h.update(z, ekf_h(no_h.get_state(), 0.0f), ekf_dh_dx(no_h.get_state(), 0.0f), MatrixF32<1, 1>::constant(1.0f)) == Status::OK);
  FilterEkf<2, 2, 1> part_h({.f = ekf_f, .df_dx = ekf_df_dx, .df_dw = ekf_df_dw, .h = ekf_h});
  CHECK(part_h.init() == Status::BAD_ARG);

  // init(x0, p0)：用给定的协方差重新开始；p0 非有限时拒绝
  const float x0d[2] = {3.0f, -1.0f};
  const float p1d[4] = {0.2f, 0.0f, 0.0f, 0.05f};
  CHECK(lin.init(MatrixF32<2, 1>::from_array(x0d), MatrixF32<2, 2>::from_array(p1d)) == Status::OK);
  CHECK((lin.get_state() == MatrixF32<2, 1>::from_array(x0d)));
  CHECK((lin.get_covariance() == MatrixF32<2, 2>::from_array(p1d)));
  const float pnan[4] = {NaN, 0.0f, 0.0f, 1.0f};
  CHECK(lin.init(MatrixF32<2, 1>::from_array(x0d), MatrixF32<2, 2>::from_array(pnan)) == Status::BAD_ARG);
  CHECK(!lin.is_initialized());
}

/* ==================== */

/* ==================== emmv5_protocol ==================== */

std::vector<uint8_t> bytes(const emmv5::Frame &f)
{
  CHECK(f.is_valid());
  return std::vector<uint8_t>(f.data, f.data + f.size);
}

void test_emmv5_frames()
{
  CHECK(bytes(emmv5::zero_position(1)) == std::vector<uint8_t>({1, 0x0A, 0x6D, 0x6B}));
  CHECK(bytes(emmv5::clear_protection(1)) == std::vector<uint8_t>({1, 0x0E, 0x52, 0x6B}));
  CHECK(bytes(emmv5::reset_motor(1)) == std::vector<uint8_t>({1, 0x08, 0x97, 0x6B}));
  CHECK(bytes(emmv5::set_control_mode(1, true, 1)) == std::vector<uint8_t>({1, 0x46, 0x69, 1, 1, 0x6B}));
  CHECK(bytes(emmv5::enable(1, true)) == std::vector<uint8_t>({1, 0xF3, 0xAB, 1, 0, 0x6B}));
  CHECK(bytes(emmv5::velocity(1, emmv5::Direction::CW, 0x05DC, 10)) == std::vector<uint8_t>({1, 0xF6, 0, 0x05, 0xDC, 10, 0, 0x6B}));
  // 位置模式：clk 是无符号幅值，反向由 dir 给出（说明书 3.5 相对 -3600° 示例：dir=CCW、clk=32000）
  CHECK(bytes(emmv5::position(1, emmv5::Direction::CCW, 1500, 8, 32000U, emmv5::PositionMode::Relative)) == std::vector<uint8_t>({1, 0xFD, 1, 0x05, 0xDC, 8, 0, 0, 0x7D, 0, 0, 0, 0x6B}));
  CHECK(bytes(emmv5::position(1, emmv5::Direction::CW, 100, 50, 3200U, emmv5::PositionMode::Absolute)) == std::vector<uint8_t>({1, 0xFD, 0, 0, 100, 50, 0, 0, 0x0C, 0x80, 1, 0, 0x6B}));
  CHECK(bytes(emmv5::position(1, emmv5::Direction::CW, 100, 50, 100, emmv5::PositionMode::RelativeCurrent)) == std::vector<uint8_t>({1, 0xFD, 0, 0, 100, 50, 0, 0, 0, 100, 2, 0, 0x6B}));
  CHECK(bytes(emmv5::quick_position_params(1, 100, 50, emmv5::PositionMode::RelativeCurrent)) == std::vector<uint8_t>({1, 0xF1, 0, 100, 50, 2, 0, 0x6B}));
  CHECK(bytes(emmv5::quick_position(1, -3200)) == std::vector<uint8_t>({1, 0xFC, 0xFF, 0xFF, 0xF3, 0x80, 0x6B}));
  CHECK(bytes(emmv5::stop(1)) == std::vector<uint8_t>({1, 0xFE, 0x98, 0, 0x6B}));

  CHECK(bytes(emmv5::origin_set_zero(1, true)) == std::vector<uint8_t>({1, 0x93, 0x88, 1, 0x6B}));
  CHECK(bytes(emmv5::origin_trigger_return(1, emmv5::OriginMode::LimitSwitch)) == std::vector<uint8_t>({1, 0x9A, 3, 0, 0x6B}));
  CHECK(bytes(emmv5::origin_interrupt(1)) == std::vector<uint8_t>({1, 0x9C, 0x48, 0x6B}));
  CHECK(bytes(emmv5::origin_trigger_return(1, emmv5::OriginMode::AbsoluteZero)) == std::vector<uint8_t>({1, 0x9A, 4, 0, 0x6B}));
  CHECK(bytes(emmv5::origin_modify_params(1, true, emmv5::OriginMode::Directional, emmv5::Direction::CCW, 100, 5000, 20, 500, 100, true)) == std::vector<uint8_t>({1, 0x4C, 0xAE, 1, 1, 1, 0, 100, 0, 0, 0x13, 0x88, 0, 20, 0x01, 0xF4, 0, 100, 1, 0x6B}));
  CHECK(bytes(emmv5::origin_read_collision_angle(1)) == std::vector<uint8_t>({1, 0x3F, 0x6B}));
  CHECK(bytes(emmv5::origin_modify_collision_angle(1, true, 100)) == std::vector<uint8_t>({1, 0x5C, 0xAC, 1, 0, 100, 0x6B}));

  CHECK(bytes(emmv5::read(1, emmv5::SystemParam::CurrentPosition)) == std::vector<uint8_t>({1, 0x36, 0x6B}));
  CHECK(bytes(emmv5::read(1, emmv5::SystemParam::BusVoltage)) == std::vector<uint8_t>({1, 0x24, 0x6B}));
  CHECK(!emmv5::read(1, static_cast<emmv5::SystemParam>(0xFE)).is_valid());
}

void test_emmv5_scanners()
{
  {
    emmv5::InPositionScanner s;
    const uint8_t            chunk[] = {0x01, 0xFD, 0x9F, 0x6B, 0x01, 0xFD, 0x9F, 0x6B};
    CHECK(s.feed(1, chunk, sizeof(chunk)));
    CHECK(!s.feed(2, chunk, sizeof(chunk)));
    CHECK(!s.feed(1, chunk, 2));    // 前 2 字节还不够一帧
    CHECK(s.feed(1, chunk + 2, 2)); // 后 2 字节补齐
    // 快速位置(FC)与 X 固件(FB)的到位帧也识别；其他功能码不误认
    const uint8_t quick[] = {0x01, 0xFC, 0x9F, 0x6B};
    const uint8_t xfb[]   = {0x01, 0xFB, 0x9F, 0x6B};
    const uint8_t other[] = {0x01, 0xF3, 0x9F, 0x6B};
    CHECK(s.feed(1, quick, sizeof(quick)));
    CHECK(s.feed(1, xfb, sizeof(xfb)));
    CHECK(!s.feed(1, other, sizeof(other)));
  }
  {
    emmv5::PositionScanner ps;
    const uint8_t          one[] = {1, 0x36, 0, 0, 0, 0, 10, 0x6B, 1, 0x36, 1, 0, 0, 0, 5, 0x6B};
    int32_t                pos   = 0;
    CHECK(ps.feed(1, one, sizeof(one), pos));
    CHECK(pos == -5);
    // split across chunks
    int32_t p2 = 0;
    CHECK(!ps.feed(1, one, 4, p2));
    CHECK(ps.feed(1, one + 4, 4, p2));
    CHECK(p2 == 10);
  }
  {
    emmv5::StatusScanner ss;
    const uint8_t        two[] = {1, 0x3A, 0x01, 0x6B, 1, 0x3A, 0x07, 0x6B};
    uint8_t              st    = 0;
    CHECK(ss.feed(1, two, sizeof(two), st));
    CHECK(st == 7);
  }
}

void test_emmv5_param_scanner()
{
  EmmV5Data           d;
  emmv5::ParamScanner ps;

  // 0x24 总线电压 23658 mV（示例）
  const uint8_t vol[] = {1, 0x24, 0x5C, 0x6A, 0x6B};
  CHECK(ps.feed(1, vol, sizeof(vol), d));
  CHECK(d.bus_voltage == 23658);

  // 0x27 相电流 627 mA
  const uint8_t cur[] = {1, 0x27, 0x02, 0x73, 0x6B};
  CHECK(ps.feed(1, cur, sizeof(cur), d));
  CHECK(d.phase_current == 627);

  // 0x35 转速 -1500 RPM（符号 01=负）
  const uint8_t spd[] = {1, 0x35, 0x01, 0x05, 0xDC, 0x6B};
  CHECK(ps.feed(1, spd, sizeof(spd), d));
  CHECK(d.speed == -1500);

  // 0x36 位置 -360°（-0x00010000）
  const uint8_t pos[] = {1, 0x36, 0x01, 0x00, 0x01, 0x00, 0x00, 0x6B};
  CHECK(ps.feed(1, pos, sizeof(pos), d));
  CHECK(d.cur_pos == -65536);

  // 0x39 温度：符号 00=负、01=正
  const uint8_t temp_neg[] = {1, 0x39, 0x00, 0x1E, 0x6B};
  const uint8_t temp_pos[] = {1, 0x39, 0x01, 0x1E, 0x6B};
  CHECK(ps.feed(1, temp_neg, sizeof(temp_neg), d));
  CHECK(d.temperature == -30);
  CHECK(ps.feed(1, temp_pos, sizeof(temp_pos), d));
  CHECK(d.temperature == 30);

  // 0x3C 回零标志 + 状态标志
  const uint8_t flags[] = {1, 0x3C, 0x03, 0x83, 0x6B};
  CHECK(ps.feed(1, flags, sizeof(flags), d));
  CHECK(d.origin_flag == 0x03);
  CHECK(d.status_flag == 0x83);

  // 0x32 输入脉冲 -3200（符号 01）、0x33 目标位置 -65536、0x37 位置误差 -8、0x38 电池 12000mV
  const uint8_t input[] = {1, 0x32, 0x01, 0x00, 0x00, 0x0C, 0x80, 0x6B};
  CHECK(ps.feed(1, input, sizeof(input), d));
  CHECK(d.input_pulse == -3200);
  const uint8_t target[] = {1, 0x33, 0x01, 0x00, 0x01, 0x00, 0x00, 0x6B};
  CHECK(ps.feed(1, target, sizeof(target), d));
  CHECK(d.target_pos == -65536);
  const uint8_t err[] = {1, 0x37, 0x01, 0x00, 0x00, 0x00, 0x08, 0x6B};
  CHECK(ps.feed(1, err, sizeof(err), d));
  CHECK(d.pos_error == -8);
  const uint8_t batt[] = {1, 0x38, 0x2E, 0xE0, 0x6B};
  CHECK(ps.feed(1, batt, sizeof(batt), d));
  CHECK(d.battery_volt == 12000);
  const uint8_t lin[] = {1, 0x31, 0x8D, 0x9E, 0x6B};
  CHECK(ps.feed(1, lin, sizeof(lin), d));
  CHECK(d.encoder_cal == 36254);

  // 跨块拆帧
  CHECK(!ps.feed(1, vol, 2, d));
  CHECK(ps.feed(1, vol + 2, sizeof(vol) - 2, d));

  // 粘连多帧 + 前导噪声；非法帧应重同步
  const uint8_t glue[] = {0xFF, 0x00, 1, 0x3A, 0x02, 0x6B, 1, 0x3B, 0x05, 0x6B, 1, 0x3D, 0x11, 0x6B};
  CHECK(ps.feed(1, glue, sizeof(glue), d));
  CHECK(d.status_flag == 0x02);
  CHECK(d.origin_flag == 0x05);
  CHECK(d.pin_status == 0x11);

  // XOR 校验
  emmv5::ParamScanner px;
  px.set_checksum(emmv5::Checksum::XOR);
  const uint8_t xor_frame[] = {1, 0x3A, 0x07, static_cast<uint8_t>(1U ^ 0x3AU ^ 0x07U)};
  CHECK(px.feed(1, xor_frame, sizeof(xor_frame), d));
  CHECK(d.status_flag == 0x07);

  // 短 ACK/错误帧（4 字节）不能卡住后续参数帧
  emmv5::ParamScanner pe;
  const uint8_t bad_pos[] = {1, 0x36, 0xE2, 0x6B};
  const uint8_t ack_en[]  = {1, 0xF3, 0x02, 0x6B};
  const uint8_t vol2[]    = {1, 0x24, 0x5C, 0x6B, 0x6B};
  CHECK(!pe.feed(1, bad_pos, sizeof(bad_pos), d)); // 错误帧消费掉但不解析成数据
  CHECK(!pe.feed(1, ack_en, sizeof(ack_en), d));
  CHECK(pe.feed(1, vol2, sizeof(vol2), d));
  CHECK(d.bus_voltage == 23659);
  // 0x3A 的 4 字节数据帧（数据恰好为 0x02）仍按数据解析，不能误当 ACK 跳过
  const uint8_t st02[] = {1, 0x3A, 0x02, 0x6B};
  CHECK(pe.feed(1, st02, sizeof(st02), d));
  CHECK(d.status_flag == 0x02);

  // 0x3F 碰撞回零返回角度：普通值、首字节恰为 0x02 的值都不能误判成短状态帧
  emmv5::ParamScanner pa;
  const uint8_t angle20[] = {1, 0x3F, 0x00, 0x14, 0x6B};
  CHECK(pa.feed(1, angle20, sizeof(angle20), d));
  CHECK(d.collision_angle_0p1deg == 20);
  const uint8_t angle_02[] = {1, 0x3F, 0x02, 0x6B, 0x6B};
  CHECK(pa.feed(1, angle_02, sizeof(angle_02), d));
  CHECK(d.collision_angle_0p1deg == 0x026B);
  // 0x3F 错误帧（E2）跳过且不覆盖已解析值
  const uint8_t angle_err[] = {1, 0x3F, 0xE2, 0x6B};
  CHECK(!pa.feed(1, angle_err, sizeof(angle_err), d));
  CHECK(d.collision_angle_0p1deg == 0x026B);
}

void test_emmv5_replies_and_origin()
{
  // 回零状态位解析
  CHECK(emmv5::origin_ready(0x03));
  CHECK(emmv5::origin_state(0x03) == emmv5::OriginState::Success);
  CHECK(emmv5::origin_state(0x07) == emmv5::OriginState::Homing);
  CHECK(emmv5::origin_state(0x0B) == emmv5::OriginState::Failed);
  CHECK(emmv5::origin_state(0x0F) == emmv5::OriginState::Invalid);
  CHECK(!emmv5::origin_ready(0x01));
  CHECK(emmv5::origin_has_protection_fault(0x10));
  CHECK(emmv5::origin_has_protection_fault(0x20));
  CHECK(!emmv5::origin_has_protection_fault(0x03));

  // 4 字节状态应答：ACK、E2、9A 9F、9A 9E；0x3A/0x3B 数据帧不进入应答扫描
  emmv5::ReplyScanner rs;
  emmv5::Reply       rep[4] = {};
  const uint8_t stream[] = {1, 0xF3, 0x02, 0x6B, 1, 0x4C, 0xE2, 0x6B, 1, 0x9A, 0x9F, 0x6B, 1, 0x9A, 0x9E, 0x6B,
                            1, 0x3A, 0x02, 0x6B, 1, 0x3B, 0x03, 0x6B};
  size_t n = rs.feed(1, stream, sizeof(stream), rep, 4);
  CHECK(n == 4);
  CHECK(rep[0].code == 0xF3 && rep[0].status == static_cast<uint8_t>(emmv5::ReplyStatus::Ack));
  CHECK(rep[1].code == 0x4C && rep[1].status == static_cast<uint8_t>(emmv5::ReplyStatus::ParamError));
  CHECK(rep[2].code == 0x9A && rep[2].status == static_cast<uint8_t>(emmv5::ReplyStatus::ActionDone));
  CHECK(rep[3].code == 0x9A && rep[3].status == static_cast<uint8_t>(emmv5::ReplyStatus::HomingFailed));
  CHECK(emmv5::reply_is_error(rep[1].status));
  CHECK(emmv5::reply_is_error(rep[3].status));
  CHECK(!emmv5::reply_is_error(rep[0].status));
  CHECK(!emmv5::reply_is_error(rep[2].status));

  // 跨块拼帧
  emmv5::ReplyScanner rs2;
  emmv5::Reply       r2[2] = {};
  CHECK(rs2.feed(1, stream, 2, r2, 2) == 0);
  CHECK(rs2.feed(1, stream + 2, 2, r2, 2) == 1);
  CHECK(r2[0].code == 0xF3 && r2[0].status == 0x02);
}

void test_emmv5_multi_frame()
{
  const uint8_t sub[]   = {1, 0xF3, 0xAB, 1, 0, 0x6B, 2, 0xF3, 0xAB, 1, 0, 0x6B};
  uint8_t       out[32] = {};
  const size_t  n       = emmv5::build_multi_frame(emmv5::BROADCAST, sub, sizeof(sub), out, sizeof(out));
  CHECK(n == sizeof(sub) + 5U);
  CHECK(out[0] == 0x00 && out[1] == 0xAA && out[2] == 0x00 && out[3] == n && out[n - 1] == 0x6B);
  CHECK(std::memcmp(&out[4], sub, sizeof(sub)) == 0);

  emmv5::Frame f = emmv5::enable(1, true);
  f.apply_checksum(emmv5::Checksum::XOR);
  CHECK(f.data[f.size - 1] == static_cast<uint8_t>(1U ^ 0xF3U ^ 0xABU ^ 1U ^ 0U));
}

void test_emmv5_can_packets()
{
  // 说明书 4.2.1 位置命令示例：01 FD 01 0F A0 00 00 01 FA 00 00 00 6B 拆成 2 包
  emmv5::Frame pos = emmv5::position(1, emmv5::Direction::CCW, 0x0FA0, 0, 0x0001FA00, emmv5::PositionMode::Relative);
  CHECK(pos.is_valid() && pos.size == 13);
  CHECK(emmv5::can_packet_count(pos.size) == 2);
  emmv5::CanPacket pkt;
  CHECK(emmv5::can_packet_at(pos.data, pos.size, 0, pkt));
  const uint8_t p0[] = {0xFD, 0x01, 0x0F, 0xA0, 0x00, 0x00, 0x01, 0xFA};
  CHECK(pkt.id == 0x0100 && pkt.size == 8 && std::memcmp(pkt.data, p0, 8) == 0);
  CHECK(emmv5::can_packet_at(pos.data, pos.size, 1, pkt));
  const uint8_t p1[] = {0xFD, 0x00, 0x00, 0x00, 0x6B};
  CHECK(pkt.id == 0x0101 && pkt.size == 5 && std::memcmp(pkt.data, p1, 5) == 0);
  CHECK(!emmv5::can_packet_at(pos.data, pos.size, 2, pkt));

  // 短命令：单包；data[0] 为功能码，DLC 正确
  emmv5::Frame rd = emmv5::read(1, emmv5::SystemParam::CurrentPosition);
  CHECK(emmv5::can_packet_count(rd.size) == 1);
  CHECK(emmv5::can_packet_at(rd.data, rd.size, 0, pkt));
  CHECK(pkt.id == 0x0100 && pkt.size == 2 && pkt.data[0] == 0x36 && pkt.data[1] == 0x6B);

  emmv5::Frame en = emmv5::enable(1, true);
  CHECK(emmv5::can_packet_count(en.size) == 1);
  CHECK(emmv5::can_packet_at(en.data, en.size, 0, pkt));
  const uint8_t ep[] = {0xF3, 0xAB, 0x01, 0x00, 0x6B};
  CHECK(pkt.id == 0x0100 && pkt.size == 5 && std::memcmp(pkt.data, ep, 5) == 0);

  // 20 字节回零参数命令拆 3 包（tail 18 = 7+7+4）
  emmv5::Frame om = emmv5::origin_modify_params(1, true, emmv5::OriginMode::Directional, emmv5::Direction::CCW, 100, 5000, 20, 500, 100, true);
  CHECK(om.is_valid() && om.size == 20);
  CHECK(emmv5::can_packet_count(om.size) == 3);
  CHECK(emmv5::can_packet_at(om.data, om.size, 0, pkt));
  const uint8_t o0[] = {0x4C, 0xAE, 0x01, 0x01, 0x01, 0x00, 0x64, 0x00};
  CHECK(pkt.id == 0x0100 && pkt.size == 8 && std::memcmp(pkt.data, o0, 8) == 0);
  CHECK(emmv5::can_packet_at(om.data, om.size, 1, pkt));
  const uint8_t o1[] = {0x4C, 0x00, 0x13, 0x88, 0x00, 0x14, 0x01, 0xF4};
  CHECK(pkt.id == 0x0101 && pkt.size == 8 && std::memcmp(pkt.data, o1, 8) == 0);
  CHECK(emmv5::can_packet_at(om.data, om.size, 2, pkt));
  const uint8_t o2[] = {0x4C, 0x00, 0x64, 0x01, 0x6B};
  CHECK(pkt.id == 0x0102 && pkt.size == 5 && std::memcmp(pkt.data, o2, 5) == 0);

  // 说明书 5.3.1 MMCL 广播 5 包示例
  const uint8_t sub[] = {0x02, 0xFD, 0x01, 0x05, 0xDC, 0x08, 0x00, 0x00, 0x7D, 0x00, 0x00, 0x00, 0x6B,
                         0x03, 0xFD, 0x00, 0x03, 0xE8, 0x0A, 0x00, 0x00, 0xFA, 0x00, 0x01, 0x01, 0x6B,
                         0x04, 0x36, 0x6B};
  uint8_t mf[40] = {};
  const size_t mn = emmv5::build_multi_frame(emmv5::BROADCAST, sub, sizeof(sub), mf, sizeof(mf));
  CHECK(mn == 34U);
  CHECK(emmv5::can_packet_count(mn) == 5);
  const uint8_t m0[] = {0xAA, 0x00, 0x22, 0x02, 0xFD, 0x01, 0x05, 0xDC};
  const uint8_t m1[] = {0xAA, 0x08, 0x00, 0x00, 0x7D, 0x00, 0x00, 0x00};
  const uint8_t m2[] = {0xAA, 0x6B, 0x03, 0xFD, 0x00, 0x03, 0xE8, 0x0A};
  const uint8_t m3[] = {0xAA, 0x00, 0x00, 0xFA, 0x00, 0x01, 0x01, 0x6B};
  const uint8_t m4[] = {0xAA, 0x04, 0x36, 0x6B, 0x6B};
  CHECK(emmv5::can_packet_at(mf, mn, 0, pkt) && pkt.id == 0x0000 && pkt.size == 8 && std::memcmp(pkt.data, m0, 8) == 0);
  CHECK(emmv5::can_packet_at(mf, mn, 1, pkt) && pkt.id == 0x0001 && pkt.size == 8 && std::memcmp(pkt.data, m1, 8) == 0);
  CHECK(emmv5::can_packet_at(mf, mn, 2, pkt) && pkt.id == 0x0002 && pkt.size == 8 && std::memcmp(pkt.data, m2, 8) == 0);
  CHECK(emmv5::can_packet_at(mf, mn, 3, pkt) && pkt.id == 0x0003 && pkt.size == 8 && std::memcmp(pkt.data, m3, 8) == 0);
  CHECK(emmv5::can_packet_at(mf, mn, 4, pkt) && pkt.id == 0x0004 && pkt.size == 5 && std::memcmp(pkt.data, m4, 5) == 0);

  // 广播地址 0、最大地址 255、非法参数
  emmv5::Frame st = emmv5::stop(emmv5::BROADCAST);
  CHECK(emmv5::can_packet_at(st.data, st.size, 0, pkt) && pkt.id == 0x0000);
  emmv5::Frame rd255 = emmv5::read(255, emmv5::SystemParam::StatusFlag);
  CHECK(emmv5::can_packet_at(rd255.data, rd255.size, 0, pkt) && pkt.id == 0xFF00);
  CHECK(emmv5::can_packet_count(2) == 0);
  CHECK(!emmv5::can_packet_at(nullptr, 3, 0, pkt));
  CHECK(!emmv5::can_packet_at(rd.data, rd.size, 1, pkt)); // 单包命令没有第 2 包
}

/* ==================== */
} // namespace


int main()
{
  test_pid_basic();
  test_pid_f4();
  test_pid_nan();
  test_pid_integral_hold();
  test_quat_f1();
  test_quat_rotation();
  test_matrix();
  test_rls();
  test_ekf_linearized();
  test_emmv5_frames();
  test_emmv5_scanners();
  test_emmv5_param_scanner();
  test_emmv5_replies_and_origin();
  test_emmv5_multi_frame();
  test_emmv5_can_packets();
  std::printf("%d checks, %d failed\n", g_check, g_fail);
  return g_fail == 0 ? 0 : 1;
}
