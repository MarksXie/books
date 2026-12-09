// =============================================================================
// 第 3 章 C++17 对照实战：高速零依赖 SO-100 旋量正运动学 (PoE) 与阻尼最小二乘 (DLS) 逆运动学解算器
// 编译命令: g++ -std=c++17 -O2 -Wall -Wextra kinematics_cpp.cpp -o kinematics_cpp
// =============================================================================

#include "../ch02_transforms/se3_math.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace embodied::kinematics {

using se3::Mat3;
using se3::SE3;
using se3::Vec3;
using se3::Vec6;

constexpr std::size_t kArmDof = 5;
using ArmJoints = std::array<double, kArmDof>;

// 严格对齐 models/so100_tabletop.xml 与 common/kinematics.py 的 5 根空间螺旋轴 S_i = [w_i, -w_i x p_i]
inline const std::array<Vec6, kArmDof> kSo100Screws = {{
    {{0.0, 0.0, 1.0,  0.000, 0.0, 0.0}}, // J1: w=(0,0,1), p=(0,0,0.060)
    {{0.0, 1.0, 0.0, -0.105, 0.0, 0.0}}, // J2: w=(0,1,0), p=(0,0,0.105)
    {{0.0, 1.0, 0.0, -0.225, 0.0, 0.0}}, // J3: w=(0,1,0), p=(0,0,0.225)
    {{0.0, 1.0, 0.0, -0.345, 0.0, 0.0}}, // J4: w=(0,1,0), p=(0,0,0.345)
    {{0.0, 0.0, 1.0,  0.000, 0.0, 0.0}}  // J5: w=(0,0,1), p=(0,0,0.390)
}};

inline const std::array<double, kArmDof> kJointMin = {-2.618, -1.920, -2.356, -2.094, -3.142};
inline const std::array<double, kArmDof> kJointMax = { 2.618,  1.920,  2.356,  2.094,  3.142};

/// 空间指数积正运动学 T(q) = exp([S_1]q_1)...exp([S_5]q_5) * M_home
inline SE3 forward_kinematics_poe(const ArmJoints& q) noexcept {
    SE3 T = SE3::identity();
    for (std::size_t i = 0; i < kArmDof; ++i) {
        T = T * se3::se3_exp(kSo100Screws[i], q[i]);
    }
    const SE3 M_home{Mat3::identity(), Vec3{0.0, 0.0, 0.450}};
    return T * M_home;
}

/// 求解 3x3 对称正定线性方程组 A * x = b (用于 DLS 核心步 (J*J^T + lambda^2 I)^{-1} * e)
inline Vec3 solve_3x3_spd(Mat3 A, Vec3 b) noexcept {
    double aug[3][4] = {
        {A.m[0][0], A.m[0][1], A.m[0][2], b.x},
        {A.m[1][0], A.m[1][1], A.m[1][2], b.y},
        {A.m[2][0], A.m[2][1], A.m[2][2], b.z}
    };
    for (int col = 0; col < 3; ++col) {
        int pivot = col;
        for (int row = col + 1; row < 3; ++row) {
            if (std::abs(aug[row][col]) > std::abs(aug[pivot][col])) {
                pivot = row;
            }
        }
        for (int k = 0; k < 4; ++k) {
            std::swap(aug[col][k], aug[pivot][k]);
        }
        const double inv_diag = 1.0 / aug[col][col];
        for (int k = col; k < 4; ++k) {
            aug[col][k] *= inv_diag;
        }
        for (int row = 0; row < 3; ++row) {
            if (row != col) {
                const double factor = aug[row][col];
                for (int k = col; k < 4; ++k) {
                    aug[row][k] -= factor * aug[col][k];
                }
            }
        }
    }
    return Vec3{aug[0][3], aug[1][3], aug[2][3]};
}

/// 解析位置雅可比 J_v(q) (3x5) 与阻尼最小二乘 (DLS) 三维位置逆运动学求解器
inline bool solve_position_ik_dls(
    const Vec3& target_pos,
    ArmJoints& q_inout,
    double damping = 0.025,
    double tol = 1e-5,
    int max_iters = 80
) noexcept {
    for (std::size_t i = 0; i < kArmDof; ++i) {
        q_inout[i] = std::clamp(q_inout[i], kJointMin[i], kJointMax[i]);
    }

    for (int iter = 0; iter < max_iters; ++iter) {
        const SE3 T_curr = forward_kinematics_poe(q_inout);
        const Vec3 err = target_pos - T_curr.p;
        if (err.norm() < tol) {
            return true;
        }

        // 逐关节递推累积变换计算空间螺旋轴并转换至 TCP 线速度雅可比 J_v (3 x 5)
        double Jv[3][kArmDof]{};
        SE3 T_accum = SE3::identity();
        for (std::size_t i = 0; i < kArmDof; ++i) {
            // Ad_{T_accum} * S_i
            const Vec6 S_s = se3::se3_adjoint_apply(T_accum, kSo100Screws[i]);
            const Vec3 w_s{S_s[0], S_s[1], S_s[2]};
            const Vec3 v_s{S_s[3], S_s[4], S_s[5]};
            // TCP 线速度列: v_tcp = v_s + w_s x p_tcp
            const Vec3 col_v = v_s + w_s.cross(T_curr.p);

            Jv[0][i] = col_v.x;
            Jv[1][i] = col_v.y;
            Jv[2][i] = col_v.z;

            T_accum = T_accum * se3::se3_exp(kSo100Screws[i], q_inout[i]);
        }

        // 构造 A = J_v * J_v^T + lambda^2 * I_3
        Mat3 A = Mat3::zero();
        const double lam2 = damping * damping;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                double sum = (r == c) ? lam2 : 0.0;
                for (std::size_t k = 0; k < kArmDof; ++k) {
                    sum += Jv[r][k] * Jv[c][k];
                }
                A.m[r][c] = sum;
            }
        }

        const Vec3 y = solve_3x3_spd(A, err);

        // dq = J_v^T * y 并做单步安全限幅
        ArmJoints dq{};
        double dq_norm2 = 0.0;
        for (std::size_t k = 0; k < kArmDof; ++k) {
            dq[k] = Jv[0][k] * y.x + Jv[1][k] * y.y + Jv[2][k] * y.z;
            dq_norm2 += dq[k] * dq[k];
        }
        const double dq_norm = std::sqrt(dq_norm2);
        const double scale = (dq_norm > 0.25) ? (0.25 / dq_norm) : 1.0;

        for (std::size_t k = 0; k < kArmDof; ++k) {
            q_inout[k] = std::clamp(q_inout[k] + scale * dq[k], kJointMin[k], kJointMax[k]);
        }
    }
    return (target_pos - forward_kinematics_poe(q_inout).p).norm() < tol;
}

} // namespace embodied::kinematics

int main() {
    using namespace embodied::kinematics;
    using se3::Vec3;

    // 1. 验证零位 FK == (0, 0, 0.450)
    const ArmJoints q_zero = {0.0, 0.0, 0.0, 0.0, 0.0};
    const auto T_zero = forward_kinematics_poe(q_zero);
    if ((T_zero.p - Vec3{0.0, 0.0, 0.450}).norm() > 1e-12) {
        std::printf("[FAILED] Home FK mismatch!\n");
        return 1;
    }

    // 2. 基准测速: 连续求解 1,000 个桌面抓取工作空间三维点的 DLS-IK
    constexpr int kBenchCount = 1000;
    double max_err = 0.0;
    int converged_cnt = 0;

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kBenchCount; ++i) {
        const double angle = 6.2831853 * (static_cast<double>(i) / kBenchCount);
        const Vec3 target{
            0.20 + 0.04 * std::cos(angle),
            0.05 * std::sin(angle),
            0.12 + 0.03 * std::sin(2.0 * angle)
        };
        ArmJoints q_sol = {0.0, 0.45, 0.75, 0.35, 0.0};
        if (solve_position_ik_dls(target, q_sol, 0.025, 1e-6, 80)) {
            ++converged_cnt;
        }
        const double err = (forward_kinematics_poe(q_sol).p - target).norm();
        if (err > max_err) max_err = err;
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double avg_us =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / kBenchCount;

    std::printf("=== [CH03 C++17 SO-100 PoE & DLS-IK 性能基准报告] ===\n");
    std::printf("  测试目标点数   : %d (收敛成功率: %d/%d)\n", kBenchCount, converged_cnt, kBenchCount);
    std::printf("  最大定位残差   : %.3e m\n", max_err);
    std::printf("  单次 IK 平均耗时: %.2f us (微秒)\n", avg_us);

    if (converged_cnt != kBenchCount || max_err > 1e-4) {
        std::printf("[FAILED] IK convergence below threshold!\n");
        return 1;
    }
    std::printf("[CH03 C++17 KINEMATICS BENCHMARK PASSED]\n");
    return 0;
}
