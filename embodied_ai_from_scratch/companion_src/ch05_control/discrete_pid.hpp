// =============================================================================
// 第 5 章工业级离散 PID 控制器 C++17 纯头文件实现 (discrete_pid.hpp)
// 内置三大工业防翻车机制：
//   1. 积分抗饱和钳位 (Anti-Windup Clamping) —— 防止堵转后解除瞬间剧烈过冲撞机
//   2. 微分先行 (Derivative-on-Measurement) —— 对测量值而非误差求导，彻底消灭目标阶跃时的微分无穷大尖峰
//   3. 微分项一阶低通滤波 —— 抑制编码器量化高频毛刺引发的电机啸叫
// =============================================================================

#pragma once

#include <algorithm>
#include <cmath>

namespace embodied::control {

struct PidGains {
    double kp{25.0};
    double ki{2.0};
    double kd{1.2};
    double integral_limit{1.5}; // 积分项贡献上限 (N*m 或 rad)
    double output_limit{4.5};   // 总输出力矩/指令上限
    double d_filter_alpha{0.25}; // 微分低通滤波系数 in (0, 1]
};

class DiscretePidController {
public:
    explicit constexpr DiscretePidController(const PidGains& gains = PidGains{}) noexcept
        : gains_(gains) {}

    constexpr void reset() noexcept {
        integral_ = 0.0;
        prev_measurement_ = 0.0;
        filtered_deriv_ = 0.0;
        initialized_ = false;
    }

    /// 执行单步离散 PID 控制计算 (dt 单位: 秒, 如 500Hz 对应 0.002s)
    double step(double setpoint, double measurement, double dt) noexcept {
        if (dt <= 1e-9) {
            return 0.0;
        }
        const double error = setpoint - measurement;

        // 1. 比例项 P
        const double p_term = gains_.kp * error;

        // 2. 积分项 I + 抗积分饱和钳位 (Anti-Windup)
        integral_ += gains_.ki * error * dt;
        integral_ = std::clamp(integral_, -gains_.integral_limit, gains_.integral_limit);

        // 3. 微分先行项 D (仅对 -d(measurement)/dt 求导并做指数低通滤波，目标值跳变不产生冲击尖峰!)
        double raw_deriv = 0.0;
        if (initialized_) {
            raw_deriv = -(measurement - prev_measurement_) / dt;
        } else {
            initialized_ = true;
        }
        prev_measurement_ = measurement;
        filtered_deriv_ =
            gains_.d_filter_alpha * raw_deriv + (1.0 - gains_.d_filter_alpha) * filtered_deriv_;
        const double d_term = gains_.kd * filtered_deriv_;

        // 4. 合成输出并严格限幅
        const double out = p_term + integral_ + d_term;
        return std::clamp(out, -gains_.output_limit, gains_.output_limit);
    }

    constexpr double integral_term() const noexcept { return integral_; }

private:
    PidGains gains_{};
    double integral_{0.0};
    double prev_measurement_{0.0};
    double filtered_deriv_{0.0};
    bool initialized_{false};
};

} // namespace embodied::control
