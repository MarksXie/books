// =============================================================================
// 《从零构建具身智能》500Hz 硬实时三重机电安全护栏 (SafetyGuard)
// 文件路径: companion_src/deploy_cpp/include/embodied/safety_guard.hpp
//
// 三重硬安全防线 (严格对齐 CONVENTIONS.md 第五节真机安全红线):
//   1. 关节物理软限位钳位 (Joint Soft-Limit Clamping):
//      严格将 6 轴指令限制在 [q_min, q_max] 安全工作包络内，杜绝机械自碰撞撞击限位挡块。
//   2. 防鞭击单步最大角速度斜率限制器 (Anti-Whiplash Slew-Rate Limiter):
//      哪怕神经网络因反归一化配置错位或视觉噪点突然输出 180 度 (3.14 rad) 阶跃跳变，
//      单步 dt = 0.002s 的最大允许角度变化也被严格死锁在 |delta_q| <= max_vel * dt 内！
//   3. 连续 N 周期过流堵转 / 跟随误差超限熔断 + 上游断流看门狗 (Watchdog & Circuit Breaker):
//      - 若距离最近一次收到有效动作块超过 watchdog_timeout_ms (默认 100ms)，立即触发看门狗超时保护；
//      - 若任意关节电流/力矩超过 max_effort 或位置跟随误差超过 max_tracking_error 连续达到
//        fault_confirm_cycles 个周期，立即锁存致命故障标志，通知主循环执行 disable_torque() 卸力！
// =============================================================================

#ifndef EMBODIED_SAFETY_GUARD_HPP_
#define EMBODIED_SAFETY_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "embodied/config_parser.hpp"
#include "embodied/types.hpp"

namespace embodied {

struct SafetyConfig {
    // 默认采用 models/so100_tabletop.xml 的 SO-100 6 轴精确物理限位
    JointArray q_min = {-2.618, -1.920, -2.356, -2.094, -3.14159, 0.000};
    JointArray q_max = {2.618, 1.920, 2.356, 2.094, 3.14159, 0.026};

    // 单步斜率限速上限 (rad/s; 第 6 轴夹爪若按米计则为 m/s，也可在配置中按需覆盖)
    JointArray max_vel = {1.2, 1.2, 1.2, 1.5, 1.8, 0.15};

    // 堵转过流/过矩阈值 (A 或 N·m)
    JointArray max_effort = {4.5, 5.5, 4.5, 3.5, 3.0, 12.0};

    // 最大允许稳态位置跟随误差阈值 (rad)
    JointArray max_tracking_error = {0.55, 0.55, 0.55, 0.60, 0.75, 0.030};

    // 控制环名义步长 (默认 500Hz -> 0.002 秒)
    double control_dt = 0.002;

    // 上游策略/网络断流看门狗超时阈值 (默认 100 毫秒)
    double watchdog_timeout_ms = 100.0;

    // 连续多少个控制周期超限后判定为真实堵转/碰撞并触发熔断 (防单周期传感器毛刺误触发)
    std::size_t fault_confirm_cycles = 10;

    /// 从 ConfigParser 加载安全参数 (缺失字段保持安全默认值)
    static SafetyConfig from_config(const ConfigParser& cfg) {
        SafetyConfig sc;
        sc.q_min = cfg.get_joint_array_or("q_min", sc.q_min);
        sc.q_max = cfg.get_joint_array_or("q_max", sc.q_max);
        sc.max_vel = cfg.get_joint_array_or("max_vel", sc.max_vel);
        sc.max_effort = cfg.get_joint_array_or("max_effort", sc.max_effort);
        sc.max_tracking_error =
            cfg.get_joint_array_or("max_tracking_error", sc.max_tracking_error);
        sc.control_dt = cfg.get_double("control_dt", sc.control_dt);
        sc.watchdog_timeout_ms =
            cfg.get_double("watchdog_timeout_ms", sc.watchdog_timeout_ms);
        const std::int64_t cycles =
            cfg.get_int("fault_confirm_cycles",
                        static_cast<std::int64_t>(sc.fault_confirm_cycles));
        if (cycles > 0) {
            sc.fault_confirm_cycles = static_cast<std::size_t>(cycles);
        }
        return sc;
    }
};

class SafetyGuard {
public:
    explicit SafetyGuard(const SafetyConfig& config = SafetyConfig{}) noexcept
        : cfg_(config) {}

    /// 在闭环启动前以机械臂当前实测静止姿态初始化内部参考位置与看门狗基准时刻
    void reset(const JointArray& initial_pos, std::int64_t now_ns) noexcept {
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            prev_safe_cmd_[j] =
                std::clamp(initial_pos[j], cfg_.q_min[j], cfg_.q_max[j]);
        }
        last_heartbeat_ns_ = now_ns;
        overcurrent_counter_ = 0;
        tracking_err_counter_ = 0;
        latched_fault_ = ErrorCode::kOk;
        initialized_ = true;
    }

    /// 每当收到上游新推理出的 ActionChunk 时喂狗刷新心跳时间戳
    void feed_watchdog(std::int64_t now_ns) noexcept {
        last_heartbeat_ns_ = now_ns;
    }

    /// 清除已锁存的熔断故障 (仅在人工排查完碰撞/断网并重新对齐初始位置后调用)
    void clear_fault(const JointArray& current_pos, std::int64_t now_ns) noexcept {
        reset(current_pos, now_ns);
    }

    /// 核心 500Hz 安全审查函数：输入期望目标 desired_pos 与当前反馈状态 state，
    /// 输出绝对安全的关节位置指令 out_safe_pos，并返回当拍审查状态码。
    ErrorCode filter_and_check(const JointArray& desired_pos,
                               const JointState& state,
                               std::int64_t now_ns,
                               JointArray& out_safe_pos) noexcept {
        if (!initialized_) {
            reset(state.pos, now_ns);
        }

        // 0. 若之前已触发致命熔断锁存，则死锁在最后一次安全姿态并直接返回故障码
        if (is_fatal_error(latched_fault_)) {
            out_safe_pos = prev_safe_cmd_;
            return latched_fault_;
        }

        // 1. 看门狗超时检测 (Watchdog Timeout Check)
        const std::int64_t timeout_ns = ms_to_ns(cfg_.watchdog_timeout_ms);
        if (timeout_ns > 0 && (now_ns - last_heartbeat_ns_) > timeout_ns) {
            latched_fault_ = ErrorCode::kWatchdogTimeout;
            out_safe_pos = prev_safe_cmd_;
            return latched_fault_;
        }

        // 2. 堵转过流与跟随误差连续 N 周期熔断检测
        if (state.valid) {
            bool any_overcurrent = false;
            bool any_tracking_err = false;
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                if (std::abs(state.effort[j]) > cfg_.max_effort[j]) {
                    any_overcurrent = true;
                }
                if (std::abs(prev_safe_cmd_[j] - state.pos[j]) >
                    cfg_.max_tracking_error[j]) {
                    any_tracking_err = true;
                }
            }

            overcurrent_counter_ = any_overcurrent ? (overcurrent_counter_ + 1) : 0;
            tracking_err_counter_ =
                any_tracking_err ? (tracking_err_counter_ + 1) : 0;

            if (overcurrent_counter_ >= cfg_.fault_confirm_cycles) {
                latched_fault_ = ErrorCode::kOverCurrentFault;
                out_safe_pos = prev_safe_cmd_;
                return latched_fault_;
            }
            if (tracking_err_counter_ >= cfg_.fault_confirm_cycles) {
                latched_fault_ = ErrorCode::kTrackingErrorFault;
                out_safe_pos = prev_safe_cmd_;
                return latched_fault_;
            }
        }

        // 3. 软限位钳位 + 单步最大角速度斜率限制器 (Slew-Rate Limiter)
        ErrorCode step_status = ErrorCode::kOk;
        const double dt = std::max(1e-6, cfg_.control_dt);

        for (std::size_t j = 0; j < kNumJoints; ++j) {
            double target = desired_pos[j];

            // 3a. 先进行物理软限位截断
            if (target < cfg_.q_min[j]) {
                target = cfg_.q_min[j];
                if (step_status == ErrorCode::kOk) {
                    step_status = ErrorCode::kSoftLimitClamped;
                }
            } else if (target > cfg_.q_max[j]) {
                target = cfg_.q_max[j];
                if (step_status == ErrorCode::kOk) {
                    step_status = ErrorCode::kSoftLimitClamped;
                }
            }

            // 3b. 再执行防鞭击单步斜率钳位: |q_next - q_prev| <= max_vel * dt
            const double max_step = std::max(0.0, cfg_.max_vel[j]) * dt;
            const double delta = target - prev_safe_cmd_[j];
            if (std::abs(delta) > max_step + 1e-12) {
                target = prev_safe_cmd_[j] +
                         ((delta > 0.0) ? max_step : -max_step);
                step_status = ErrorCode::kSlewRateClamped;
            }

            // 再次确保浮点舍入不会越过软限位边界
            target = std::clamp(target, cfg_.q_min[j], cfg_.q_max[j]);
            out_safe_pos[j] = target;
            prev_safe_cmd_[j] = target;
        }

        return step_status;
    }

    ErrorCode latched_fault() const noexcept { return latched_fault_; }
    const SafetyConfig& config() const noexcept { return cfg_; }
    const JointArray& last_safe_command() const noexcept { return prev_safe_cmd_; }

private:
    SafetyConfig cfg_;
    JointArray prev_safe_cmd_{};
    std::int64_t last_heartbeat_ns_ = 0;
    std::size_t overcurrent_counter_ = 0;
    std::size_t tracking_err_counter_ = 0;
    ErrorCode latched_fault_ = ErrorCode::kOk;
    bool initialized_ = false;
};

}  // namespace embodied

#endif  // EMBODIED_SAFETY_GUARD_HPP_
