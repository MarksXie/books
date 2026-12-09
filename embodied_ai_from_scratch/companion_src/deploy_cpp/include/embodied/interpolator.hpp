// =============================================================================
// 《从零构建具身智能》动作块时间对齐插值与跨块指数平滑融合器
// 文件路径: companion_src/deploy_cpp/include/embodied/interpolator.hpp
//
// 核心数学机制:
//   1. 块内高频重采样 (Intra-chunk Resampling):
//      将 10~30Hz 的离散动作序列 A_t = {a_0, a_1, a_{H-1}} 按单调时钟相对偏移
//      elapsed = (now_ns - chunk.timestamp_ns) * 1e-9 连续重采样至 500Hz (2ms):
//        - kLinear       : 分段线性插值
//        - kCubicHermite : Catmull-Rom 中心差分切线三次 Hermite 样条插值 (C^1 速度连续)
//   2. 跨块指数平滑融合 (Cross-chunk Exponential Blending):
//      当新动作块 A_{new} 在 t_switch 时刻到达时，记录旧插值器刚输出的平滑位置 q_prev
//      与新动作块在 t_switch 时刻评估值 q_new(t_switch) 的瞬时残差:
//          delta_0 = q_prev - q_new(t_switch)
//      随后在每个 2ms 周期输出:
//          q_out(t) = q_new(t) + delta_0 * exp(-(t - t_switch) / blend_tau_sec)
//      从而保证切换瞬间 (t = t_switch) q_out == q_prev 严格零跳变，并在约 3*tau 内无感收敛
//      至新动作块轨迹，彻底消除神经网络分块推理交界处的电机高频咔哒异响！
// =============================================================================

#ifndef EMBODIED_INTERPOLATOR_HPP_
#define EMBODIED_INTERPOLATOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "embodied/types.hpp"

namespace embodied {

enum class InterpMode {
    kLinear = 0,
    kCubicHermite = 1
};

class ActionChunkInterpolator {
public:
    explicit ActionChunkInterpolator(
        InterpMode mode = InterpMode::kCubicHermite,
        double blend_tau_sec = 0.035) noexcept
        : mode_(mode),
          blend_tau_sec_(std::max(0.0, blend_tau_sec)) {}

    /// 使用机械臂上电初始实测关节角复位插值器
    void reset(const JointArray& initial_pos, std::int64_t now_ns) noexcept {
        last_output_pos_ = initial_pos;
        last_output_vel_.fill(0.0);
        blend_offset_.fill(0.0);
        switch_time_ns_ = now_ns;
        has_chunk_ = false;
        initialized_ = true;
    }

    /// 接收新到达的 ActionChunk；若序号倒退则拒绝陈旧乱序包
    bool update_chunk(const ActionChunk& new_chunk, std::int64_t now_ns) noexcept {
        if (new_chunk.horizon == 0 || new_chunk.horizon > kMaxChunkHorizon ||
            new_chunk.dt <= 1e-6) {
            return false;
        }
        if (has_chunk_ && new_chunk.seq_id < active_chunk_.seq_id) {
            return false;  // 丢弃网络乱序迟到的旧动作块
        }

        JointArray raw_new_at_switch{};
        evaluate_raw_chunk(new_chunk, now_ns, raw_new_at_switch);

        if (initialized_ && blend_tau_sec_ > 1e-6) {
            // 若此刻已经在执行轨迹，计算切换瞬间的零阶位置残差用于指数衰减融合
            JointArray current_blended{};
            if (has_chunk_) {
                JointArray dummy_vel{};
                sample(now_ns, current_blended, &dummy_vel);
            } else {
                current_blended = last_output_pos_;
            }
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                blend_offset_[j] = current_blended[j] - raw_new_at_switch[j];
            }
        } else {
            blend_offset_.fill(0.0);
            if (!initialized_) {
                last_output_pos_ = raw_new_at_switch;
                initialized_ = true;
            }
        }

        active_chunk_ = new_chunk;
        switch_time_ns_ = now_ns;
        has_chunk_ = true;
        return true;
    }

    /// 在 500Hz 控制周期调用：采样当前时刻 now_ns 的平滑目标关节角与前馈角速度
    bool sample(std::int64_t now_ns,
                JointArray& out_pos,
                JointArray* out_vel = nullptr) noexcept {
        if (!has_chunk_) {
            if (initialized_) {
                out_pos = last_output_pos_;
                if (out_vel != nullptr) {
                    out_vel->fill(0.0);
                }
            }
            return false;
        }

        JointArray raw_pos{};
        JointArray raw_vel{};
        evaluate_raw_chunk(active_chunk_, now_ns, raw_pos, &raw_vel);

        double decay = 0.0;
        double decay_deriv = 0.0;
        if (blend_tau_sec_ > 1e-6) {
            const double since_switch_sec =
                std::max(0.0, static_cast<double>(now_ns - switch_time_ns_) * 1e-9);
            decay = std::exp(-since_switch_sec / blend_tau_sec_);
            decay_deriv = -decay / blend_tau_sec_;
        }

        for (std::size_t j = 0; j < kNumJoints; ++j) {
            out_pos[j] = raw_pos[j] + blend_offset_[j] * decay;
            last_output_vel_[j] = raw_vel[j] + blend_offset_[j] * decay_deriv;
        }

        last_output_pos_ = out_pos;
        if (out_vel != nullptr) {
            *out_vel = last_output_vel_;
        }
        return true;
    }

    bool has_active_chunk() const noexcept { return has_chunk_; }
    std::uint64_t active_seq_id() const noexcept { return active_chunk_.seq_id; }

private:
    /// 对单个 ActionChunk 在给定时间戳做块内插值 (不含跨块融合项)
    void evaluate_raw_chunk(const ActionChunk& chunk,
                            std::int64_t query_ns,
                            JointArray& out_pos,
                            JointArray* out_vel = nullptr) const noexcept {
        if (chunk.horizon == 1) {
            out_pos = chunk.actions[0];
            if (out_vel != nullptr) {
                out_vel->fill(0.0);
            }
            return;
        }

        const double elapsed_sec =
            static_cast<double>(query_ns - chunk.timestamp_ns) * 1e-9;
        const double max_sec = static_cast<double>(chunk.horizon - 1) * chunk.dt;

        // 超出时间窗左边界或右边界时自动零速钳位保持在端点 (Zero-Order Hold at boundary)
        if (elapsed_sec <= 0.0) {
            out_pos = chunk.actions[0];
            if (out_vel != nullptr) {
                out_vel->fill(0.0);
            }
            return;
        }
        if (elapsed_sec >= max_sec) {
            out_pos = chunk.actions[chunk.horizon - 1];
            if (out_vel != nullptr) {
                out_vel->fill(0.0);
            }
            return;
        }

        const double scaled = elapsed_sec / chunk.dt;
        std::size_t idx = static_cast<std::size_t>(std::floor(scaled));
        if (idx >= chunk.horizon - 1) {
            idx = chunk.horizon - 2;
        }
        const double u = scaled - static_cast<double>(idx);  // 归一化局部参数 u in [0, 1)

        if (mode_ == InterpMode::kLinear) {
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                const double p0 = chunk.actions[idx][j];
                const double p1 = chunk.actions[idx + 1][j];
                out_pos[j] = p0 + u * (p1 - p0);
                if (out_vel != nullptr) {
                    (*out_vel)[j] = (p1 - p0) / chunk.dt;
                }
            }
            return;
        }

        // 三次 Hermite 样条插值 (端点单边差分，内点中心有限差分)
        const double u2 = u * u;
        const double u3 = u2 * u;
        const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        const double h10 = u3 - 2.0 * u2 + u;
        const double h01 = -2.0 * u3 + 3.0 * u2;
        const double h11 = u3 - u2;

        const double dh00 = 6.0 * u2 - 6.0 * u;
        const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
        const double dh01 = -6.0 * u2 + 6.0 * u;
        const double dh11 = 3.0 * u2 - 2.0 * u;

        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const double p0 = chunk.actions[idx][j];
            const double p1 = chunk.actions[idx + 1][j];

            // 计算归一化步长空间下的离散斜率 m0, m1 (对应 m = v * dt)
            double m0 = 0.0;
            if (idx == 0) {
                m0 = p1 - p0;
            } else {
                m0 = 0.5 * (p1 - chunk.actions[idx - 1][j]);
            }

            double m1 = 0.0;
            if (idx + 2 >= chunk.horizon) {
                m1 = p1 - p0;
            } else {
                m1 = 0.5 * (chunk.actions[idx + 2][j] - p0);
            }

            out_pos[j] = h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1;
            if (out_vel != nullptr) {
                (*out_vel)[j] =
                    (dh00 * p0 + dh10 * m0 + dh01 * p1 + dh11 * m1) / chunk.dt;
            }
        }
    }

    InterpMode mode_;
    double blend_tau_sec_;
    ActionChunk active_chunk_{};
    JointArray last_output_pos_{};
    JointArray last_output_vel_{};
    JointArray blend_offset_{};
    std::int64_t switch_time_ns_ = 0;
    bool has_chunk_ = false;
    bool initialized_ = false;
};

}  // namespace embodied

#endif  // EMBODIED_INTERPOLATOR_HPP_
