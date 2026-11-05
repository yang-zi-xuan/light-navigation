// 力与力矩前馈的标量滤波器。
// AdaptiveForceFilter 对单个通道做预处理、自适应二阶 Butterworth 低通和后处理；
// ForceFilterGroup 把 f_x、f_y、tau_z 三个通道组合在一起，由 MpcTrackingNode 在每个控制周期调用。
#pragma once

#include <cmath>
#include <algorithm>
#include <limits>

/**
 * @brief 自适应二阶Butterworth低通滤波器
 *
 * 特性:
 * - 三级处理: 预处理 → 二阶滤波 → 后处理
 * - 自适应截止频率: 变化率大时提高截止频率以加快响应
 * - 速率限幅: 防止输出过快变化
 *
 * 使用顺序: 先 init() 传入配置，之后每个采样周期调用一次 filter()。
 * 未调用 init() 时 filter() 原样返回输入。
 */
class AdaptiveForceFilter
{
  public:
    // 滤波参数。数值单位与被滤波的物理量一致，力通道为 N，力矩通道为 N·m。
    struct Config
    {
        // 预处理参数
        double spike_threshold = 30.0; // 尖峰检测阈值: 相邻两次输入之差超过该值时限制本次跳变
        double ramp_rate = 300.0;      // 尖峰时输入的最大变化率 (单位/s)

        // 二阶滤波参数
        double fc_base = 10.0;      // 基础截止频率 (Hz)，同时是自适应公式的起点
        double fc_min = 6.0;        // 最小截止频率 (Hz)
        double fc_max = 20.0;       // 最大截止频率 (Hz)，须小于采样频率的一半
        double adapt_gain = 0.1;    // 自适应增益: 输入变化率每增加 1 单位/s，截止频率提高的 Hz 数
        double sample_freq = 100.0; // 采样频率 (Hz)，用于计算滤波器系数，应等于调用 filter() 的频率

        // 后处理参数
        double rate_limit = 150.0; // 输出的最大变化率 (单位/s)
        double value_max = 50.0;   // 输出幅值上限，输出被限制在 [-value_max, value_max]
        double deadzone = 0.5;     // 死区阈值: 输出幅值小于该值时置 0
    };

  private:
    Config config_;

    // 二阶滤波器状态
    double x1_ = 0, x2_ = 0; // 输入历史
    double y1_ = 0, y2_ = 0; // 输出历史

    // 当前使用的滤波器系数，init() 时按基础截止频率计算，自适应时按当前截止频率重算
    double b0_ = 0, b1_ = 0, b2_ = 0;
    double a1_ = 0, a2_ = 0;

    // 状态变量: 上一次的输入 (已做尖峰限制)、上一次的输出、当前截止频率 (Hz)、是否已初始化
    double prev_input_ = 0;
    double prev_output_ = 0;
    double current_fc_ = 10.0;
    bool initialized_ = false;

    /**
     * @brief 计算Butterworth滤波器系数
     * @param fc 截止频率 (Hz)
     * @param fs 采样频率 (Hz)
     * 采用双线性变换，K = tan(pi * fc / fs)，传递函数分母为 1 + sqrt(2) K + K^2。
     * 输出的 b0 到 b2 为差分方程前向系数，a1、a2 为反馈系数 (a0 已归一化为 1)。
     */
    void calculateCoefficients(double fc, double fs, double &b0, double &b1, double &b2, double &a1,
                               double &a2)
    {
        double K = std::tan(M_PI * fc / fs);
        double K2 = K * K;
        double sqrt2 = std::sqrt(2.0);
        double D = 1.0 + sqrt2 * K + K2;

        b0 = K2 / D;
        b1 = 2.0 * K2 / D;
        b2 = K2 / D;
        a1 = 2.0 * (K2 - 1.0) / D;
        a2 = (1.0 - sqrt2 * K + K2) / D;
    }

  public:
    AdaptiveForceFilter() = default;

    /**
     * @brief 初始化滤波器
     * 保存配置，按基础截止频率计算系数，并把全部历史状态清零。
     */
    void init(const Config &config)
    {
        config_ = config;
        current_fc_ = config_.fc_base;

        // 预计算基础截止频率的系数
        calculateCoefficients(config_.fc_base, config_.sample_freq, b0_, b1_, b2_, a1_, a2_);

        reset();
        initialized_ = true;
    }

    /**
     * @brief 重置滤波器状态
     * 输入、输出历史清零，滤波器系数和配置不变。
     */
    void reset()
    {
        x1_ = x2_ = 0;
        y1_ = y2_ = 0;
        prev_input_ = 0;
        prev_output_ = 0;
    }

    /**
     * @brief 用初始值填充状态(避免启动瞬态)
     */
    void setInitialValue(double value)
    {
        x1_ = x2_ = value;
        y1_ = y2_ = value;
        prev_input_ = value;
        prev_output_ = value;
    }

    /**
     * @brief 核心滤波函数
     * @param input 输入值，非有限值时按上一次输入处理
     * @param dt 时间步长 (秒)，须大于 0，用于变化率和速率限幅
     * @return 滤波后的输出
     */
    double filter(double input, double dt)
    {
        if (!initialized_)
        {
            return input;
        }

        // 级1: 预处理

        // 1.1 NaN/Inf检查
        if (!std::isfinite(input))
        {
            input = prev_input_;
        }

        // 1.2 尖峰检测和斜坡化。delta 取限制前的输入变化量，级2 的自适应也使用它
        double delta = input - prev_input_;
        if (std::abs(delta) > config_.spike_threshold)
        {
            // 大跳变: 斜坡化过渡
            double max_delta = config_.ramp_rate * dt;
            input = prev_input_ + std::clamp(delta, -max_delta, max_delta);
        }

        // 级2: 自适应二阶滤波

        // 2.1 计算变化率并调整截止频率
        double change_rate = std::abs(delta) / dt;
        double fc_adapt = config_.fc_base + config_.adapt_gain * change_rate;
        current_fc_ = std::clamp(fc_adapt, config_.fc_min, config_.fc_max);

        // 2.2 截止频率与 fc_base 相差超过 1 Hz 时重算系数，否则沿用当前系数
        if (std::abs(current_fc_ - config_.fc_base) > 1.0)
        {
            calculateCoefficients(current_fc_, config_.sample_freq, b0_, b1_, b2_, a1_, a2_);
        }

        // 2.3 二阶滤波差分方程
        double filtered = b0_ * input + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;

        // 2.4 更新滤波器状态
        x2_ = x1_;
        x1_ = input;
        y2_ = y1_;
        y1_ = filtered;

        // 级3: 后处理

        // 3.1 输出速率限幅
        double output_delta = filtered - prev_output_;
        double max_output_delta = config_.rate_limit * dt;
        double output =
            prev_output_ + std::clamp(output_delta, -max_output_delta, max_output_delta);

        // 3.2 范围钳位
        output = std::clamp(output, -config_.value_max, config_.value_max);

        // 3.3 死区处理
        if (std::abs(output) < config_.deadzone)
        {
            output = 0.0;
        }

        // 更新状态
        prev_input_ = input;
        prev_output_ = output;

        return output;
    }

    /**
     * @brief 获取当前截止频率 (用于诊断)
     * @return 最近一次 filter() 计算的自适应截止频率 (Hz)
     */
    double getCurrentCutoffFreq() const
    {
        return current_fc_;
    }
};

/**
 * @brief 力和力矩滤波器组
 *
 * 包含三个独立的滤波器, 分别用于 f_x, f_y, tau_z
 * 力和力矩使用不同的参数配置
 */
class ForceFilterGroup
{
  private:
    AdaptiveForceFilter filter_fx_;
    AdaptiveForceFilter filter_fy_;
    AdaptiveForceFilter filter_tau_;
    bool initialized_ = false;

  public:
    /**
     * @brief 初始化滤波器组
     * @param force_config 力滤波器配置 (用于 f_x, f_y)
     * @param torque_config 力矩滤波器配置 (用于 tau_z)
     */
    void init(const AdaptiveForceFilter::Config &force_config,
              const AdaptiveForceFilter::Config &torque_config)
    {
        filter_fx_.init(force_config);
        filter_fy_.init(force_config);
        filter_tau_.init(torque_config);
        initialized_ = true;
    }

    /**
     * @brief 同时滤波三个分量
     * @param fx 输入 f_x，原地替换为滤波结果 (N)
     * @param fy 输入 f_y，原地替换为滤波结果 (N)
     * @param tau_z 输入 tau_z，原地替换为滤波结果 (N·m)
     * @param dt 采样周期 (s)
     * 未调用 init() 时三个分量保持不变。
     */
    void filterAll(double &fx, double &fy, double &tau_z, double dt)
    {
        if (!initialized_)
            return;

        fx = filter_fx_.filter(fx, dt);
        fy = filter_fy_.filter(fy, dt);
        tau_z = filter_tau_.filter(tau_z, dt);
    }

    /**
     * @brief 设置初始值 (用于启动时避免瞬态)
     * 当前包内没有调用方。
     */
    void setInitialValues(double fx, double fy, double tau_z)
    {
        filter_fx_.setInitialValue(fx);
        filter_fy_.setInitialValue(fy);
        filter_tau_.setInitialValue(tau_z);
    }

    /**
     * @brief 重置所有滤波器
     */
    void reset()
    {
        filter_fx_.reset();
        filter_fy_.reset();
        filter_tau_.reset();
    }
};
