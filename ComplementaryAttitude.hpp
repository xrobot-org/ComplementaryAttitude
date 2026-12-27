#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 六轴互补滤波姿态解算模块，发布四元数、欧拉角与可选滤波角速度 / 6-axis complementary-filter attitude estimator publishing quaternion, Euler angles, and optional filtered gyro rate
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>

#include "complementary_filter.hpp"
#include "libxr.hpp"
#include "message.hpp"
#include "transform.hpp"

/**
 * @brief 六轴互补滤波姿态解算模块（无磁力计，横滚/俯仰由重力修正，航向为纯陀螺积分）。
 *        6-axis complementary-filter attitude estimator (no magnetometer: roll/pitch
 *        are gravity-referenced, yaw is pure gyro integration).
 *
 * 输出 Topic 类型与 `xrobot-org/MadgwickAHRS`、`xrobot-org/TiltAHRS` 保持一致：
 * - `quaternion_topic_name`: `LibXR::Quaternion<float>`
 * - `euler_topic_name`: `LibXR::EulerAngle<float>` (roll, pitch, yaw in rad)
 * - `gyro_filtered_topic_name`（可选）: `Eigen::Matrix<float, 3, 1>` (rad/s)
 */
class ComplementaryAttitude
{
 public:
  /**
   * @brief 构造参数 / Construction parameters.
   */
  struct Param
  {
    const char* gyro_topic_name = "imu_gyro";              ///< 陀螺仪输入 Topic / Input gyro Topic
    const char* accl_topic_name = "imu_accl";              ///< 加速度计输入 Topic / Input accel Topic
    const char* quaternion_topic_name = "attitude_quaternion";  ///< 四元数输出 Topic / Output quaternion Topic
    const char* euler_topic_name = "attitude_euler";       ///< 欧拉角输出 Topic / Output Euler Topic
    const char* gyro_filtered_topic_name = nullptr;        ///< 可选滤波角速度输出 Topic / Optional filtered gyro Topic
    float comp_gain = 0.5f;                                ///< 加速度计重力修正增益 / Accel correction gain
    float comp_bias_gain = 0.05f;                          ///< 陀螺零偏积分增益 / Gyro bias integration gain
    float accel_g_tol = 0.25f;                             ///< |a| 相对 1g 的门控容差，<=0 关闭 / |a| gating tolerance around 1g
    float gyro_lpf_tc = 0.005f;                            ///< 陀螺一阶低通时间常数 (s)，<=0 关闭 / Gyro LPF time constant (s)
    float accl_lpf_tc = 0.02f;                             ///< 加速度一阶低通时间常数 (s)，<=0 关闭 / Accel LPF time constant (s)
  };

  /**
   * @brief 构造 ComplementaryAttitude 并订阅陀螺仪与加速度计 Topic。
   *        Construct ComplementaryAttitude and subscribe to gyro and accel Topics.
   *
   * @param param 构造参数 / Construction parameters.
   */
  explicit ComplementaryAttitude(
      const Param& param = {.gyro_topic_name = "imu_gyro",
                            .accl_topic_name = "imu_accl",
                            .quaternion_topic_name = "attitude_quaternion",
                            .euler_topic_name = "attitude_euler",
                            .gyro_filtered_topic_name = nullptr,
                            .comp_gain = 0.5f,
                            .comp_bias_gain = 0.05f,
                            .accel_g_tol = 0.25f,
                            .gyro_lpf_tc = 0.005f,
                            .accl_lpf_tc = 0.02f})
      : param_(param),
        att_filter_({.gain = param.comp_gain,
                     .bias_gain = param.comp_bias_gain,
                     .accel_g_tol = param.accel_g_tol}),
        gyro_lpf_(param.gyro_lpf_tc),
        accl_lpf_(param.accl_lpf_tc)
  {
    if (param_.quaternion_topic_name != nullptr)
    {
      quaternion_topic_ = LibXR::Topic::CreateTopic<LibXR::Quaternion<float>>(
          param_.quaternion_topic_name);
      publish_quat_ = true;
    }
    if (param_.euler_topic_name != nullptr)
    {
      euler_topic_ = LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(
          param_.euler_topic_name);
      publish_euler_ = true;
    }
    if (param_.gyro_filtered_topic_name != nullptr)
    {
      gyro_filtered_topic_ = LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(
          param_.gyro_filtered_topic_name);
      publish_gyro_ = true;
    }

    const char* gyro_name =
        param_.gyro_topic_name != nullptr ? param_.gyro_topic_name : "imu_gyro";
    auto gyro_h = LibXR::Topic::FindOrCreate<Eigen::Matrix<float, 3, 1>>(gyro_name);
    if (gyro_h != nullptr)
    {
      LibXR::Topic gyro_v(gyro_h);
      gyro_cb_ = LibXR::Topic::Callback::Create(OnGyro, this);
      gyro_v.RegisterCallback(gyro_cb_);
    }

    const char* accl_name =
        param_.accl_topic_name != nullptr ? param_.accl_topic_name : "imu_accl";
    auto accl_h = LibXR::Topic::FindOrCreate<Eigen::Matrix<float, 3, 1>>(accl_name);
    if (accl_h != nullptr)
    {
      LibXR::Topic accl_v(accl_h);
      accl_cb_ = LibXR::Topic::Callback::Create(OnAccl, this);
      accl_v.RegisterCallback(accl_cb_);
    }

    XR_LOG_PASS("ComplementaryAttitude: initialized (quat=%s, euler=%s).",
                param_.quaternion_topic_name ? param_.quaternion_topic_name : "off",
                param_.euler_topic_name ? param_.euler_topic_name : "off");
  }

  /**
   * @brief 监控回调：四元数含有 NaN 或 Inf 时输出告警。
   *        Monitor callback: warn if the quaternion contains NaN or Inf.
   */
  void OnMonitor()
  {
    if (!std::isfinite(quaternion_.w()) || !std::isfinite(quaternion_.x()) ||
        !std::isfinite(quaternion_.y()) || !std::isfinite(quaternion_.z()))
    {
      XR_LOG_WARN("ComplementaryAttitude: NaN/Inf quaternion detected\r\n");
    }
  }

 private:
  static void OnGyro(bool in_isr, ComplementaryAttitude* self,
                     const LibXR::Topic::MessageView<Eigen::Matrix<float, 3, 1>>& m)
  {
    if (m.data == nullptr)
    {
      return;
    }

    float dt = 0.0f;
    if (self->gyro_seen_)
    {
      dt = std::clamp(
          static_cast<float>((m.timestamp - self->last_gyro_t_).ToMicrosecond()) * 1e-6f,
          0.0f, 0.05f);
    }
    self->last_gyro_t_ = m.timestamp;
    self->gyro_seen_ = true;

    Eigen::Matrix<float, 3, 1> gyro_clean = self->gyro_lpf_.Update(*m.data, dt);
    const Eigen::Matrix<float, 3, 1> accel_for_filter =
        self->accl_trust_ready_ ? self->accl_latest_ : Eigen::Matrix<float, 3, 1>::Zero();
    self->att_filter_.Update(gyro_clean, accel_for_filter, dt);

    const Eigen::Quaternion<float> q = self->att_filter_.GetQuaternion();
    const Eigen::Matrix<float, 3, 1> e = self->att_filter_.GetEuler();

    self->quaternion_ = LibXR::Quaternion<float>(q.w(), q.x(), q.y(), q.z());
    self->euler_ = LibXR::EulerAngle<float>(
        std::isfinite(e(0)) ? e(0) : 0.0f, std::isfinite(e(1)) ? e(1) : 0.0f,
        std::isfinite(e(2)) ? e(2) : 0.0f);

    if (self->publish_quat_)
    {
      self->quaternion_topic_.PublishFromCallback(self->quaternion_, m.timestamp, in_isr);
    }
    if (self->publish_euler_)
    {
      self->euler_topic_.PublishFromCallback(self->euler_, m.timestamp, in_isr);
    }
    if (self->publish_gyro_)
    {
      self->gyro_filtered_topic_.PublishFromCallback(gyro_clean, m.timestamp, in_isr);
    }
  }

  static void OnAccl(bool in_isr, ComplementaryAttitude* self,
                     const LibXR::Topic::MessageView<Eigen::Matrix<float, 3, 1>>& m)
  {
    (void)in_isr;
    if (m.data == nullptr)
    {
      return;
    }

    float dt = 0.0f;
    if (self->accl_seen_)
    {
      dt = std::clamp(
          static_cast<float>((m.timestamp - self->last_accl_t_).ToMicrosecond()) * 1e-6f,
          0.0f, 0.05f);
    }
    self->last_accl_t_ = m.timestamp;
    self->accl_seen_ = true;

    const float raw_norm = m.data->norm();
    const bool raw_near_1g =
        std::isfinite(raw_norm) && raw_norm > 0.0f &&
        (self->param_.accel_g_tol <= 0.0f ||
         std::fabs(raw_norm - 1.0f) < self->param_.accel_g_tol);
    if (raw_near_1g)
    {
      self->accl_stable_s_ = std::min(self->accl_stable_s_ + dt, 1.0f);
    }
    else
    {
      self->accl_stable_s_ = 0.0f;
    }
    // Require raw |a| to stay near 1g for 80 ms so high-g launch/impact LPF tails
    // cannot sneak through the 1g gate and corrupt flight attitude or gyro bias.
    self->accl_trust_ready_ =
        (self->param_.accel_g_tol <= 0.0f) || (self->accl_stable_s_ >= 0.08f);
    self->accl_latest_ = self->accl_lpf_.Update(*m.data, dt);
  }

  class FirstOrderLpf
  {
   public:
    explicit FirstOrderLpf(float tc) : tc_(tc) {}

    Eigen::Matrix<float, 3, 1> Update(const Eigen::Matrix<float, 3, 1>& x, float dt)
    {
      if (!initialized_ || tc_ <= 0.0f || dt <= 0.0f)
      {
        state_ = x;
        initialized_ = true;
        return state_;
      }
      const float alpha = dt / (tc_ + dt);
      state_ += alpha * (x - state_);
      return state_;
    }

   private:
    float tc_ = 0.0f;
    bool initialized_ = false;
    Eigen::Matrix<float, 3, 1> state_ = Eigen::Matrix<float, 3, 1>::Zero();
  };

  Param param_;
  LibXR::ComplementaryFilter<float> att_filter_;
  FirstOrderLpf gyro_lpf_;
  FirstOrderLpf accl_lpf_;
  Eigen::Matrix<float, 3, 1> accl_latest_ = Eigen::Matrix<float, 3, 1>::Zero();
  float accl_stable_s_ = 0.0f;
  bool accl_trust_ready_ = false;
  LibXR::Quaternion<float> quaternion_{1.0f, 0.0f, 0.0f, 0.0f};
  LibXR::EulerAngle<float> euler_{0.0f, 0.0f, 0.0f};
  LibXR::MicrosecondTimestamp last_gyro_t_{};
  LibXR::MicrosecondTimestamp last_accl_t_{};
  bool gyro_seen_ = false;
  bool accl_seen_ = false;
  bool publish_quat_ = false;
  bool publish_euler_ = false;
  bool publish_gyro_ = false;
  LibXR::Topic quaternion_topic_;
  LibXR::Topic euler_topic_;
  LibXR::Topic gyro_filtered_topic_;
  LibXR::Topic::Callback gyro_cb_{};
  LibXR::Topic::Callback accl_cb_{};
};
