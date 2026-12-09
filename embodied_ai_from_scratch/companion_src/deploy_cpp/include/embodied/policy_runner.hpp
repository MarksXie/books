// =============================================================================
// 《从零构建具身智能》端侧策略推理引擎封装 (ONNX Runtime C++ API + 纯 C++17 MLP 回退内核)
// 文件路径: companion_src/deploy_cpp/include/embodied/policy_runner.hpp
//
// 核心职责:
//   1. 严格执行观测归一化 (normalize_obs) 与动作反归一化 (unnormalize_action):
//        obs_norm[j] = (obs[j] - obs_mean[j]) / max(obs_std[j], 1e-6)
//        act_phys[j] = act_norm[j] * action_std[j] + action_mean[j]
//      遵循 CONVENTIONS.md 第五节安全红线，防止归一化[-1, 1]输出与弧度错位引发机械臂猛甩！
//   2. 条件编译双引擎:
//      - 定义 EMBEDDED_USE_ONNXRUNTIME 时: 调用真实的 Ort::Env / Ort::Session (开启 ARM NEON
//        图优化 ORT_ENABLE_ALL 与板端线程绑定) 加载训练导出的 policy.onnx 执行前向推理；
//      - 未定义 EMBEDDED_USE_ONNXRUNTIME 时: 内置完整的纯 C++17 双层全连接神经网络前向矩阵推理器
//        (12 维本体感知 [pos(6), vel(6)] -> Hidden(32, Tanh) -> Output(H * 6))，支持从文本文件
//        加载预训练权重，或在无外部权重时初始化为平滑阻尼回归权重供端侧独立闭环联调测试！
// =============================================================================

#ifndef EMBODIED_POLICY_RUNNER_HPP_
#define EMBODIED_POLICY_RUNNER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "embodied/config_parser.hpp"
#include "embodied/types.hpp"

#if defined(EMBEDDED_USE_ONNXRUNTIME)
#include <onnxruntime_cxx_api.h>
#endif

namespace embodied {

struct PolicyRunnerConfig {
    std::string model_path = "";
    std::size_t chunk_horizon = 16;          // 单次推理预测未来 H = 16 步
    double action_dt = 1.0 / 30.0;           // 30Hz 策略动作步长 (~33.33 ms)
    int intra_op_threads = 2;                // RK3568 四核 A55 分配 2 核给推理，留隔离核给 500Hz 环
    JointArray obs_pos_mean = {0.0, 0.0, 0.0, 0.0, 0.0, 0.013};
    JointArray obs_pos_std = {1.5, 1.2, 1.5, 1.2, 1.8, 0.013};
    JointArray action_mean = {0.0, 0.0, 0.0, 0.0, 0.0, 0.013};
    JointArray action_std = {0.6, 0.5, 0.6, 0.5, 0.8, 0.010};
    JointArray goal_pos = {0.25, -0.35, 0.45, -0.20, 0.0, 0.018};

    static PolicyRunnerConfig from_config(const ConfigParser& cfg) {
        PolicyRunnerConfig pc;
        pc.model_path = cfg.get_string("onnx_model_path", pc.model_path);
        const std::int64_t h =
            cfg.get_int("chunk_horizon", static_cast<std::int64_t>(pc.chunk_horizon));
        if (h >= 1 && h <= static_cast<std::int64_t>(kMaxChunkHorizon)) {
            pc.chunk_horizon = static_cast<std::size_t>(h);
        }
        pc.action_dt = cfg.get_double("action_dt", pc.action_dt);
        pc.intra_op_threads =
            static_cast<int>(cfg.get_int("ort_intra_threads", pc.intra_op_threads));
        pc.obs_pos_mean = cfg.get_joint_array_or("obs_pos_mean", pc.obs_pos_mean);
        pc.obs_pos_std = cfg.get_joint_array_or("obs_pos_std", pc.obs_pos_std);
        pc.action_mean = cfg.get_joint_array_or("action_mean", pc.action_mean);
        pc.action_std = cfg.get_joint_array_or("action_std", pc.action_std);
        pc.goal_pos = cfg.get_joint_array_or("default_goal_pos", pc.goal_pos);
        return pc;
    }
};

class PolicyRunner {
public:
    static constexpr std::size_t kObsDim = kNumJoints * 2;  // [pos(6), vel(6)] = 12
    static constexpr std::size_t kHiddenDim = 32;

    explicit PolicyRunner(const PolicyRunnerConfig& cfg = PolicyRunnerConfig{})
        : cfg_(cfg) {
        cfg_.chunk_horizon =
            std::clamp<std::size_t>(cfg_.chunk_horizon, 1, kMaxChunkHorizon);
        init_builtin_mlp_weights();
    }

    /// 动作反归一化: 将策略网络输出的零均值单位方差张量还原为物理关节角 (rad / m)
    JointArray unnormalize_action(const JointArray& normalized_act) const noexcept {
        JointArray phys{};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            phys[j] = normalized_act[j] * cfg_.action_std[j] + cfg_.action_mean[j];
        }
        return phys;
    }

    /// 本体状态归一化: 将物理关节位置与速度标准化至神经网络输入分布
    std::array<float, kObsDim> normalize_observation(const JointState& state) const noexcept {
        std::array<float, kObsDim> obs{};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const double std_safe = std::max(1e-6, std::abs(cfg_.obs_pos_std[j]));
            obs[j] = static_cast<float>((state.pos[j] - cfg_.obs_pos_mean[j]) / std_safe);
            obs[kNumJoints + j] = static_cast<float>(std::clamp(state.vel[j] / 2.0, -3.0, 3.0));
        }
        return obs;
    }

    /// 初始化推理会话 (加载 .onnx 模型或可选的纯文本 MLP 权重文件)
    bool init() {
#if defined(EMBEDDED_USE_ONNXRUNTIME)
        if (!cfg_.model_path.empty()) {
            ort_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "EmbodiedEdgePolicy");
            Ort::SessionOptions opts;
            opts.SetIntraOpNumThreads(std::max(1, cfg_.intra_op_threads));
            opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
            ort_session_ = std::make_unique<Ort::Session>(*ort_env_, cfg_.model_path.c_str(), opts);
            using_ort_ = true;
            return true;
        }
#endif
        // 若提供了纯文本 MLP 权重文件 (.mlp_weights) 则加载，否则使用确定性内置双层 MLP 权重
        if (!cfg_.model_path.empty()) {
            (void)try_load_text_mlp_weights(cfg_.model_path);
        }
        using_ort_ = false;
        return true;
    }

    /// 执行一次策略前向推理，生成带单调序号与时间戳的未来 H 步 ActionChunk
    bool infer(const JointState& current_state, ActionChunk& out_chunk) {
        const std::array<float, kObsDim> obs_norm = normalize_observation(current_state);
        const std::size_t H = cfg_.chunk_horizon;
        std::vector<float> raw_norm_output(H * kNumJoints, 0.0f);

#if defined(EMBEDDED_USE_ONNXRUNTIME)
        if (using_ort_ && ort_session_ != nullptr) {
            const std::array<std::int64_t, 2> input_shape = {
                1, static_cast<std::int64_t>(kObsDim)};
            Ort::MemoryInfo mem_info =
                Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
            std::array<float, kObsDim> mutable_obs = obs_norm;
            Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
                mem_info, mutable_obs.data(), mutable_obs.size(),
                input_shape.data(), input_shape.size());

            const char* input_names[] = {"obs"};
            const char* output_names[] = {"action_chunk"};
            auto output_tensors = ort_session_->Run(
                Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);

            const float* tensor_data = output_tensors[0].GetTensorData<float>();
            const std::size_t count =
                output_tensors[0].GetTensorTypeAndShapeInfo().GetElementCount();
            const std::size_t copy_n = std::min(count, raw_norm_output.size());
            std::copy(tensor_data, tensor_data + copy_n, raw_norm_output.begin());
        } else {
            run_builtin_mlp_forward(obs_norm, raw_norm_output);
        }
#else
        run_builtin_mlp_forward(obs_norm, raw_norm_output);
#endif

        ++seq_counter_;
        out_chunk.horizon = H;
        out_chunk.dt = cfg_.action_dt;
        out_chunk.seq_id = seq_counter_;
        out_chunk.timestamp_ns = monotonic_time_ns();

        for (std::size_t step = 0; step < H; ++step) {
            JointArray norm_step{};
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                norm_step[j] = static_cast<double>(raw_norm_output[step * kNumJoints + j]);
            }
            out_chunk.actions[step] = unnormalize_action(norm_step);
        }
        return true;
    }

    const char* engine_name() const noexcept {
        return using_ort_ ? "ONNXRuntime-C++-CPU/NEON" : "Builtin-C++17-2Layer-MLP";
    }

private:
    /// 初始化纯 C++17 双层 MLP [12 -> 32 -> H*6] 的确定性权重矩阵
    /// 使网络能根据当前归一化关节观测平滑生成朝向目标姿态收敛的多步前瞻轨迹
    void init_builtin_mlp_weights() {
        const std::size_t out_dim = cfg_.chunk_horizon * kNumJoints;
        w1_.assign(kHiddenDim * kObsDim, 0.0f);
        b1_.assign(kHiddenDim, 0.0f);
        w2_.assign(out_dim * kHiddenDim, 0.0f);
        b2_.assign(out_dim, 0.0f);

        // 第一层: 将 6 轴归一化位置与 6 轴速度编码至 32 维隐藏特征空间
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            w1_[j * kObsDim + j] = 0.85f;                      // 位置主通道
            w1_[(kNumJoints + j) * kObsDim + (kNumJoints + j)] = 0.25f;  // 速度阻尼通道
            // 交叉耦合微扰基函数特征，检验完整矩阵乘加流水线
            const std::size_t aux_h = 2 * kNumJoints + j;
            w1_[aux_h * kObsDim + j] = 0.30f;
            w1_[aux_h * kObsDim + ((j + 1) % kNumJoints)] = -0.15f;
        }

        // 计算目标姿态在动作归一化空间下的偏置锚点
        JointArray goal_norm{};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const double std_safe = std::max(1e-6, std::abs(cfg_.action_std[j]));
            goal_norm[j] =
                std::clamp((cfg_.goal_pos[j] - cfg_.action_mean[j]) / std_safe, -1.5, 1.5);
        }

        // 第二层: 按预测步 step = 0..H-1 构造平滑指数逼近权重
        for (std::size_t step = 0; step < cfg_.chunk_horizon; ++step) {
            const float alpha =
                static_cast<float>(step + 1) /
                static_cast<float>(cfg_.chunk_horizon + 4);  // 平滑插值比例 in (0, 1)
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                const std::size_t row = step * kNumJoints + j;
                // 当前位置保持分量 + 阻尼修正 + 目标吸引偏置
                const float obs_to_act_ratio = static_cast<float>(
                    cfg_.obs_pos_std[j] / std::max(1e-6, cfg_.action_std[j]));
                w2_[row * kHiddenDim + j] = (1.0f - 0.35f * alpha) * obs_to_act_ratio;
                w2_[row * kHiddenDim + (kNumJoints + j)] = -0.04f * alpha;
                w2_[row * kHiddenDim + (2 * kNumJoints + j)] = 0.02f * alpha;
                b2_[row] = static_cast<float>(0.35 * static_cast<double>(alpha) * goal_norm[j]);
            }
        }
    }

    /// 可选从磁盘加载纯文本 MLP 权重 (格式: W1, B1, W2, B2 顺序浮点数)
    bool try_load_text_mlp_weights(const std::string& path) {
        std::ifstream ifs(path);
        if (!ifs.is_open()) {
            return false;
        }
        std::string header;
        if (!(ifs >> header) || header != "EMBODIED_MLP_V1") {
            return false;
        }
        for (float& v : w1_) {
            if (!(ifs >> v)) return false;
        }
        for (float& v : b1_) {
            if (!(ifs >> v)) return false;
        }
        for (float& v : w2_) {
            if (!(ifs >> v)) return false;
        }
        for (float& v : b2_) {
            if (!(ifs >> v)) return false;
        }
        return true;
    }

    /// 纯 C++17 双层 MLP 密集矩阵前向推理: out = W2 * tanh(W1 * x + b1) + b2
    void run_builtin_mlp_forward(const std::array<float, kObsDim>& obs,
                                 std::vector<float>& out_flat) const noexcept {
        std::array<float, kHiddenDim> hidden{};
        for (std::size_t h = 0; h < kHiddenDim; ++h) {
            float acc = b1_[h];
            const std::size_t row_offset = h * kObsDim;
            for (std::size_t i = 0; i < kObsDim; ++i) {
                acc += w1_[row_offset + i] * obs[i];
            }
            hidden[h] = std::tanh(acc);
        }

        const std::size_t out_dim = out_flat.size();
        for (std::size_t r = 0; r < out_dim; ++r) {
            float acc = b2_[r];
            const std::size_t row_offset = r * kHiddenDim;
            for (std::size_t h = 0; h < kHiddenDim; ++h) {
                acc += w2_[row_offset + h] * hidden[h];
            }
            out_flat[r] = std::clamp(acc, -2.0f, 2.0f);
        }
    }

    PolicyRunnerConfig cfg_;
    std::uint64_t seq_counter_ = 0;
    bool using_ort_ = false;

    std::vector<float> w1_;
    std::vector<float> b1_;
    std::vector<float> w2_;
    std::vector<float> b2_;

#if defined(EMBEDDED_USE_ONNXRUNTIME)
    std::unique_ptr<Ort::Env> ort_env_;
    std::unique_ptr<Ort::Session> ort_session_;
#endif
};

}  // namespace embodied

#endif  // EMBODIED_POLICY_RUNNER_HPP_
