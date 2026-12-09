/**
 * @file test_se3_math.cpp
 * @brief 第 2 章 C++17 刚体变换头文件 `se3_math.hpp` 完整单元测试程序
 *
 * 编译与运行：
 *   g++ -std=c++17 -O2 -Wall -Wextra test_se3_math.cpp -o test_se3_math
 */

#include "se3_math.hpp"

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {

void require_true(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "[TEST FAILED] " << msg << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

double se3_diff_norm(const se3::SE3& A, const se3::SE3& B) {
    const double r_err = (A.R - B.R).frobenius_norm();
    const double p_err = (A.p - B.p).norm();
    return std::sqrt(r_err * r_err + p_err * p_err);
}

}  // namespace

int main() {
    using namespace se3;

    // 1. 检验旋转矩阵正交性、罗德里格斯公式与对数映射往返误差 < 1e-9 (覆盖微角、常规角与接近 pi 奇异区)
    const std::vector<Vec3> test_rotvecs = {
        {0.0, 0.0, 0.0},
        {1e-8, -2e-8, 1.5e-8},
        {0.45, -0.82, 1.13},
        {-1.20, 0.35, -0.95},
        {0.0, 0.0, 3.1415920},
        {Vec3{0.57735026919, -0.57735026919, 0.57735026919} * 3.141585}
    };

    double max_ortho_err = 0.0;
    double max_det_err = 0.0;
    double max_exp_log_err = 0.0;
    double max_quat_roundtrip_err = 0.0;

    for (const auto& rv : test_rotvecs) {
        const Mat3 R = so3_exp(rv);
        const double ortho_err = (R.transpose() * R - Mat3::identity()).frobenius_norm();
        const double det_err = std::abs(R.det() - 1.0);
        max_ortho_err = std::max(max_ortho_err, ortho_err);
        max_det_err = std::max(max_det_err, det_err);

        const Vec3 rv_recovered = so3_log(R);
        const Mat3 R_recovered = so3_exp(rv_recovered);
        const double exp_log_err = (R_recovered - R).frobenius_norm();
        max_exp_log_err = std::max(max_exp_log_err, exp_log_err);

        // 四元数往返与双倍覆盖检验
        const Quat q = rot_to_quat(R);
        const Mat3 R_q_pos = quat_to_rot(q);
        const Mat3 R_q_neg = quat_to_rot(-q);
        max_quat_roundtrip_err = std::max(max_quat_roundtrip_err, (R_q_pos - R).frobenius_norm());
        require_true((R_q_pos - R_q_neg).frobenius_norm() < 1e-14, "Quaternion double cover R(q) == R(-q) failed");
    }

    std::cout << std::scientific << std::setprecision(3);
    std::cout << "  Max ||R^T R - I||_F           = " << max_ortho_err << "\n";
    std::cout << "  Max |det(R) - 1|              = " << max_det_err << "\n";
    std::cout << "  Max ||exp(log(R)) - R||_F     = " << max_exp_log_err << "\n";
    std::cout << "  Max ||quat_to_rot(q) - R||_F  = " << max_quat_roundtrip_err << "\n";

    require_true(max_ortho_err < 1e-12, "SO(3) orthogonality check failed");
    require_true(max_det_err < 1e-12, "SO(3) determinant == +1 check failed");
    require_true(max_exp_log_err < 1e-9, "SO(3) exp/log roundtrip error >= 1e-9");
    require_true(max_quat_roundtrip_err < 1e-9, "Quaternion <-> Rotation Matrix roundtrip error >= 1e-9");

    // 2. 四元数 Slerp 最短球面大圆弧插值与匀速性检验
    const Quat q_start = Quat::identity();
    const double target_rad = 2.0 * kPi / 3.0;  // 120 deg
    const Quat q_end_antipodal = -rot_to_quat(so3_exp(Vec3{0.0, 1.0, 0.0} * target_rad));

    Mat3 prev_R = quat_to_rot(q_start);
    for (int step = 1; step <= 4; ++step) {
        const double t = static_cast<double>(step) / 4.0;
        const Quat qt = quat_slerp(q_start, q_end_antipodal, t);
        require_true(std::abs(qt.norm() - 1.0) < 1e-12, "Slerp unit quaternion norm violated");

        const Mat3 curr_R = quat_to_rot(qt);
        const double delta_ang = so3_log(curr_R * prev_R.transpose()).norm();
        require_true(std::abs(delta_ang - target_rad / 4.0) < 1e-9, "Slerp constant angular velocity failed");
        prev_R = curr_R;
    }

    // 3. SE(3) 旋量指数映射与解析求逆检验
    const Vec6 screw_rot{0.0, 1.0, 0.0, -0.225, 0.0, 0.0};  // 模拟 SO-100 肘关节螺旋轴
    const Vec6 screw_pris{0.0, 0.0, 0.0, 0.0, 1.0, 0.0};     // 模拟夹爪平移滑块螺旋轴
    const SE3 T1 = se3_exp(screw_rot, 0.85);
    const SE3 T2 = se3_exp(screw_pris, 0.020);
    const SE3 T12 = T1 * T2;
    const SE3 T12_inv = se3_inv(T12);

    const double se3_inv_err_left = se3_diff_norm(T12 * T12_inv, SE3::identity());
    const double se3_inv_err_right = se3_diff_norm(T12_inv * T12, SE3::identity());
    std::cout << "  Max ||T * T^{-1} - I_4||      = " << std::max(se3_inv_err_left, se3_inv_err_right) << "\n";

    require_true(se3_inv_err_left < 1e-12 && se3_inv_err_right < 1e-12, "SE(3) inverse check failed");

    std::cout << "[CH02 C++17 SE3 MATH TESTS PASSED]" << std::endl;
    return 0;
}
