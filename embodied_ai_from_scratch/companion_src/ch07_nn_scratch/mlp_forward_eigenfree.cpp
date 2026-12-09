/**
 * 第 7 章：零第三方依赖的纯现代 C++17 多层感知机前向推理引擎 (mlp_forward_eigenfree.cpp)
 *
 * 设计目标：
 *   1. 不依赖 Eigen / PyTorch / ONNX Runtime 等任何外部库，仅用 C++17 标准库实现确定性低延迟推理；
 *   2. 包含 DenseLayer、ReLU 以及 MLP 组合推理类；
 *   3. 支持从 `mlp_ik_approximator.py` 导出的紧凑文本权重文件加载网络，或使用内置解析黄金测试权重自检；
 *   4. 使用 std::chrono::steady_clock 精确测算 10,000 次前向推理的单次微秒 (us) 延迟，为边缘端 500Hz/1kHz
 *      硬实时控制环提供算力基准认知。
 *
 * 编译命令：
 *   g++ -std=c++17 -O2 -Wall -Wextra mlp_forward_eigenfree.cpp -o mlp_forward_eigenfree
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ch07 {

/**
 * 轻量级激活函数算子：纯原地 (in-place) ReLU 避免任何动态堆内存重分配。
 */
class ReLU {
public:
    static void apply_inplace(std::vector<double>& x) noexcept {
        for (double& val : x) {
            if (val < 0.0) {
                val = 0.0;
            }
        }
    }
};

/**
 * 全连接层 DenseLayer: 计算 y = x * W + b
 * 权重矩阵 W 采用与 Python NumPy 一致的行优先展平存储 (in_dim x out_dim)：
 *   W(i, j) 对应 weights_[i * out_dim_ + j]
 */
class DenseLayer {
public:
    DenseLayer(std::size_t in_dim,
               std::size_t out_dim,
               std::vector<double> weights,
               std::vector<double> bias,
               bool use_relu)
        : in_dim_(in_dim),
          out_dim_(out_dim),
          weights_(std::move(weights)),
          bias_(std::move(bias)),
          use_relu_(use_relu) {
        if (weights_.size() != in_dim_ * out_dim_) {
            throw std::invalid_argument("DenseLayer: 权重元素数量与 in_dim * out_dim 不匹配！");
        }
        if (bias_.size() != out_dim_) {
            throw std::invalid_argument("DenseLayer: 偏置元素数量与 out_dim 不匹配！");
        }
    }

    std::size_t in_dim() const noexcept { return in_dim_; }
    std::size_t out_dim() const noexcept { return out_dim_; }

    void forward(const std::vector<double>& input, std::vector<double>& output) const {
        if (input.size() != in_dim_) {
            throw std::invalid_argument("DenseLayer::forward 输入向量维度不匹配！");
        }
        output.assign(bias_.begin(), bias_.end());

        // 缓存友好的内层连续访存循环：外层遍历输入 i，内层连续累加第 i 行权重到 output[j]
        for (std::size_t i = 0; i < in_dim_; ++i) {
            const double x_i = input[i];
            const std::size_t row_offset = i * out_dim_;
            for (std::size_t j = 0; j < out_dim_; ++j) {
                output[j] += x_i * weights_[row_offset + j];
            }
        }

        if (use_relu_) {
            ReLU::apply_inplace(output);
        }
    }

private:
    std::size_t in_dim_;
    std::size_t out_dim_;
    std::vector<double> weights_;
    std::vector<double> bias_;
    bool use_relu_;
};

/**
 * 多层感知机 (MLP)：预分配双乒乓缓冲区 (ping-pong buffers)，前向推理全程零动态内存分配！
 */
class MLP {
public:
    void add_layer(DenseLayer layer) {
        if (!layers_.empty() && layers_.back().out_dim() != layer.in_dim()) {
            throw std::invalid_argument("MLP::add_layer 相邻层输入输出维度不衔接！");
        }
        max_width_ = std::max({max_width_, layer.in_dim(), layer.out_dim()});
        layers_.push_back(std::move(layer));
        buf_a_.reserve(max_width_);
        buf_b_.reserve(max_width_);
    }

    bool empty() const noexcept { return layers_.empty(); }
    std::size_t num_layers() const noexcept { return layers_.size(); }
    std::size_t input_dim() const { return layers_.front().in_dim(); }
    std::size_t output_dim() const { return layers_.back().out_dim(); }

    const std::vector<double>& forward(const std::vector<double>& x) const {
        if (layers_.empty()) {
            throw std::runtime_error("MLP 尚未添加任何网络层！");
        }
        layers_[0].forward(x, buf_a_);
        for (std::size_t idx = 1; idx < layers_.size(); ++idx) {
            if (idx % 2 == 1) {
                layers_[idx].forward(buf_a_, buf_b_);
            } else {
                layers_[idx].forward(buf_b_, buf_a_);
            }
        }
        return (layers_.size() % 2 == 1) ? buf_a_ : buf_b_;
    }

    static MLP load_from_file(const std::string& filepath) {
        std::ifstream fin(filepath);
        if (!fin.is_open()) {
            throw std::runtime_error("无法打开权重文件: " + filepath);
        }

        std::string magic;
        std::size_t n_layers = 0;
        if (!(fin >> magic >> n_layers) || magic != "MLP_V1" || n_layers == 0) {
            throw std::runtime_error("权重文件头格式非法，期望 'MLP_V1 <num_layers>'");
        }

        MLP mlp;
        for (std::size_t l = 0; l < n_layers; ++l) {
            std::string tag, act;
            std::size_t in_d = 0, out_d = 0;
            if (!(fin >> tag >> in_d >> out_d >> act) || tag != "LAYER") {
                throw std::runtime_error("解析 LAYER 元信息失败！");
            }
            std::vector<double> w(in_d * out_d, 0.0);
            std::vector<double> b(out_d, 0.0);
            for (double& val : w) {
                if (!(fin >> val)) {
                    throw std::runtime_error("读取权重矩阵元素提前结束！");
                }
            }
            for (double& val : b) {
                if (!(fin >> val)) {
                    throw std::runtime_error("读取偏置向量元素提前结束！");
                }
            }
            const bool use_relu = (act == "relu");
            mlp.add_layer(DenseLayer(in_d, out_d, std::move(w), std::move(b), use_relu));
        }
        return mlp;
    }

    /**
     * 构建与导出规模一致的 3 -> 64 -> 64 -> 3 确定性基准 MLP，同时用于微秒级延迟基准测试。
     */
    static MLP build_builtin_benchmark_mlp() {
        MLP mlp;
        const std::vector<std::size_t> dims = {3, 64, 64, 3};
        for (std::size_t l = 0; l + 1 < dims.size(); ++l) {
            const std::size_t in_d = dims[l];
            const std::size_t out_d = dims[l + 1];
            std::vector<double> w(in_d * out_d);
            std::vector<double> b(out_d);
            for (std::size_t i = 0; i < w.size(); ++i) {
                w[i] = 0.05 * std::sin(0.37 * static_cast<double>(i + l * 13 + 1));
            }
            for (std::size_t j = 0; j < b.size(); ++j) {
                b[j] = 0.01 * std::cos(0.53 * static_cast<double>(j + l * 7));
            }
            const bool is_hidden = (l + 2 < dims.size());
            mlp.add_layer(DenseLayer(in_d, out_d, std::move(w), std::move(b), is_hidden));
        }
        return mlp;
    }

private:
    std::vector<DenseLayer> layers_;
    std::size_t max_width_ = 0;
    mutable std::vector<double> buf_a_;
    mutable std::vector<double> buf_b_;
};

/**
 * 黄金真值数学自检：手工构造 2 -> 3 (ReLU) -> 2 (Linear) 小网络，严格验证矩阵乘与 ReLU 截断精度。
 */
void run_golden_math_test() {
    MLP small_mlp;
    // Layer 1: in=2, out=3, ReLU
    // x = [1.0, -2.0]
    // W1 = [[ 1.0, -0.5,  2.0],
    //       [ 0.5, -1.0,  1.5]]
    // b1 = [0.2, -2.0, -0.5]
    // x * W1 + b1 = [1.0 - 1.0 + 0.2, -0.5 + 2.0 - 2.0, 2.0 - 3.0 - 0.5] = [0.2, -0.5, -1.5]
    // ReLU -> h1 = [0.2, 0.0, 0.0]
    small_mlp.add_layer(DenseLayer(
        2, 3,
        {1.0, -0.5, 2.0,
         0.5, -1.0, 1.5},
        {0.2, -2.0, -0.5},
        true));

    // Layer 2: in=3, out=2, Linear
    // W2 = [[ 3.0, -2.0],
    //       [ 9.0,  8.0],
    //       [-4.0,  5.0]]
    // b2 = [0.1, 0.4]
    // y = h1 * W2 + b2 = [0.2 * 3.0 + 0.1, 0.2 * (-2.0) + 0.4] = [0.7, 0.0]
    small_mlp.add_layer(DenseLayer(
        3, 2,
        {3.0, -2.0,
         9.0,  8.0,
        -4.0,  5.0},
        {0.1, 0.4},
        false));

    const std::vector<double> out = small_mlp.forward({1.0, -2.0});
    if (std::abs(out[0] - 0.7) > 1e-12 || std::abs(out[1] - 0.0) > 1e-12) {
        throw std::runtime_error("黄金真值前向数学对拍失败！");
    }
}

}  // namespace ch07

int main(int argc, char* argv[]) {
    try {
        ch07::run_golden_math_test();

        ch07::MLP mlp;
        std::string source_desc;
        if (argc > 1) {
            mlp = ch07::MLP::load_from_file(argv[1]);
            source_desc = std::string("外部导出权重文件: ") + argv[1];
        } else {
            std::ifstream probe("exported_ik_mlp_weights.txt");
            if (probe.good()) {
                probe.close();
                mlp = ch07::MLP::load_from_file("exported_ik_mlp_weights.txt");
                source_desc = "同目录 Python 导出权重: exported_ik_mlp_weights.txt";
            } else {
                mlp = ch07::MLP::build_builtin_benchmark_mlp();
                source_desc = "内置确定性 3-64-64-3 测试权重";
            }
        }

        const std::vector<double> tcp_target = {0.215, 0.045, 0.165};
        const auto& pred_q = mlp.forward(tcp_target);

        constexpr int kWarmupIters = 500;
        constexpr int kBenchIters = 20000;
        double checksum = 0.0;
        std::vector<double> query = tcp_target;

        for (int i = 0; i < kWarmupIters; ++i) {
            checksum += mlp.forward(query)[0];
        }

        const auto t_start = std::chrono::steady_clock::now();
        for (int i = 0; i < kBenchIters; ++i) {
            query[0] = 0.20 + 0.000001 * static_cast<double>(i & 63);
            const auto& y = mlp.forward(query);
            checksum += y[0] + y[1] + y[2];
        }
        const auto t_end = std::chrono::steady_clock::now();

        const double total_us =
            std::chrono::duration_cast<std::chrono::nanoseconds>(t_end - t_start).count() / 1000.0;
        const double avg_latency_us = total_us / static_cast<double>(kBenchIters);

        std::cout << std::fixed << std::setprecision(5);
        std::cout << "=== [CH07 C++17 Eigen-Free MLP 实时前向推理报告] ===\n";
        std::cout << "  权重来源      : " << source_desc << "\n";
        std::cout << "  输入目标 TCP  : [" << tcp_target[0] << ", " << tcp_target[1] << ", " << tcp_target[2] << "] m\n";
        std::cout << "  预测关节角 q  : [" << pred_q[0] << ", " << pred_q[1] << ", " << pred_q[2] << "] rad\n";
        std::cout << std::setprecision(3);
        std::cout << "  单次推理延迟  : " << avg_latency_us << " us (" << kBenchIters
                  << " 次均值, 防优化校验和=" << checksum << ")\n";
        std::cout << "[CH07 C++17 EIGEN-FREE MLP FORWARD PASSED]\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[CH07 C++17 MLP ERROR] " << ex.what() << "\n";
        return 1;
    }
}
