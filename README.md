# ComplementaryAttitude

## 1. 模块简介 / Overview

`ComplementaryAttitude` 是基于六轴 IMU（陀螺仪 + 加速度计）的互补滤波姿态解算模块，无磁力计依赖：横滚（Roll）和俯仰（Pitch）由重力向量慢修正并在线估计陀螺零偏，航向（Yaw）为纯陀螺积分。

`ComplementaryAttitude` is a 6-axis IMU (gyroscope + accelerometer) complementary-filter attitude estimator without a magnetometer: roll and pitch are corrected by gravity with online gyro-bias estimation, while yaw is pure gyroscope integration.

- 输出 Topic 类型与 `xrobot-org/MadgwickAHRS`、`xrobot-org/TiltAHRS` 兼容（`LibXR::Quaternion<float>`、`LibXR::EulerAngle<float>`），并可选发布滤波后角速度（`Eigen::Matrix<float, 3, 1>`）。
- 内置加速度幅值门控（`accel_g_tol`）：当 $|a|$ 偏离 $1\text{ g}$ 超过容差（高过载或自由落体）时自动停用重力修正，退化为纯陀螺积分。
- 纯回调驱动，无需额外 RTOS 线程。

## 2. 依赖 / Dependencies

- LibXR (`depends: []`)

## 3. 配置示例 / Configuration Example

```yaml
modules:
  - module: xrobot-org/ComplementaryAttitude
    id: attitude_estimator
    args:
      - param:
          gyro_topic_name: "bmi088_gyro"
          accl_topic_name: "bmi088_accl"
          quaternion_topic_name: "attitude_quaternion"
          euler_topic_name: "attitude_euler"
          gyro_filtered_topic_name: "attitude_gyro"
          comp_gain: 0.5
          comp_bias_gain: 0.05
          accel_g_tol: 0.25
          gyro_lpf: '{0.005f}'
          accl_lpf: '{0.02f}'
```

## 4. 开源协议 / License

Apache-2.0
