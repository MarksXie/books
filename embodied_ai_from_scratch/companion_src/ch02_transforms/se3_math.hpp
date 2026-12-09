#ifndef EMBODIED_CH02_SE3_MATH_HPP_
#define EMBODIED_CH02_SE3_MATH_HPP_

/**
 * @file se3_math.hpp
 * @brief 零第三方依赖的现代 C++17 纯头文件三维刚体变换库 (SO(3), Scalar-First 四元数与 SE(3) 旋量映射)
 *
 * 严格遵循 CONVENTIONS.md:
 *   - 长度单位: 米 (m), 角度单位: 弧度 (rad)
 *   - 四元数顺序: Quat(w, x, y, z) 标量在前 (Scalar-First, 恒等四元数为 (1, 0, 0, 0))
 *   - 旋量顺序: Vec6 = [omega_x, omega_y, omega_z, v_x, v_y, v_z] (角速度在前, 线速度在后)
 */

#include <algorithm>
#include <array>
#include <cmath>

namespace se3 {

inline constexpr double kEps = 1e-9;
inline constexpr double kPi = 3.14159265358979323846264338327950288;

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    double& operator[](std::size_t i) noexcept {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }
    constexpr double operator[](std::size_t i) const noexcept {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }

    constexpr Vec3 operator+(const Vec3& rhs) const noexcept {
        return {x + rhs.x, y + rhs.y, z + rhs.z};
    }
    constexpr Vec3 operator-(const Vec3& rhs) const noexcept {
        return {x - rhs.x, y - rhs.y, z - rhs.z};
    }
    constexpr Vec3 operator-() const noexcept {
        return {-x, -y, -z};
    }
    constexpr Vec3 operator*(double s) const noexcept {
        return {x * s, y * s, z * s};
    }
    constexpr Vec3 operator/(double s) const noexcept {
        return {x / s, y / s, z / s};
    }

    constexpr double dot(const Vec3& rhs) const noexcept {
        return x * rhs.x + y * rhs.y + z * rhs.z;
    }
    constexpr Vec3 cross(const Vec3& rhs) const noexcept {
        return {
            y * rhs.z - z * rhs.y,
            z * rhs.x - x * rhs.z,
            x * rhs.y - y * rhs.x
        };
    }
    double norm() const noexcept {
        return std::sqrt(dot(*this));
    }
    Vec3 normalized() const noexcept {
        const double n = norm();
        return (n < kEps) ? Vec3{0.0, 0.0, 0.0} : (*this / n);
    }
};

inline constexpr Vec3 operator*(double s, const Vec3& v) noexcept {
    return v * s;
}

using Vec6 = std::array<double, 6>;

struct Mat3 {
    double m[3][3]{
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };

    static constexpr Mat3 identity() noexcept {
        return Mat3{};
    }

    static constexpr Mat3 zero() noexcept {
        Mat3 r{};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                r.m[i][j] = 0.0;
            }
        }
        return r;
    }

    constexpr double operator()(std::size_t r, std::size_t c) const noexcept {
        return m[r][c];
    }
    double& operator()(std::size_t r, std::size_t c) noexcept {
        return m[r][c];
    }

    constexpr Mat3 transpose() const noexcept {
        Mat3 t = zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                t.m[i][j] = m[j][i];
            }
        }
        return t;
    }

    constexpr double trace() const noexcept {
        return m[0][0] + m[1][1] + m[2][2];
    }

    constexpr double det() const noexcept {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
             - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }

    double frobenius_norm() const noexcept {
        double sum = 0.0;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                sum += m[i][j] * m[i][j];
            }
        }
        return std::sqrt(sum);
    }

    constexpr Mat3 operator+(const Mat3& rhs) const noexcept {
        Mat3 res = zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                res.m[i][j] = m[i][j] + rhs.m[i][j];
            }
        }
        return res;
    }

    constexpr Mat3 operator-(const Mat3& rhs) const noexcept {
        Mat3 res = zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                res.m[i][j] = m[i][j] - rhs.m[i][j];
            }
        }
        return res;
    }

    constexpr Mat3 operator*(double s) const noexcept {
        Mat3 res = zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                res.m[i][j] = m[i][j] * s;
            }
        }
        return res;
    }

    constexpr Vec3 operator*(const Vec3& v) const noexcept {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    constexpr Mat3 operator*(const Mat3& rhs) const noexcept {
        Mat3 res = zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                res.m[i][j] = m[i][0] * rhs.m[0][j]
                            + m[i][1] * rhs.m[1][j]
                            + m[i][2] * rhs.m[2][j];
            }
        }
        return res;
    }
};

inline constexpr Mat3 operator*(double s, const Mat3& A) noexcept {
    return A * s;
}

/**
 * @brief 单位四元数 Quat (严格遵循标量在前 Scalar-First: w, x, y, z)
 */
struct Quat {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_)
        : w(w_), x(x_), y(y_), z(z_) {}

    static constexpr Quat identity() noexcept {
        return Quat{1.0, 0.0, 0.0, 0.0};
    }

    constexpr Quat operator-() const noexcept {
        return {-w, -x, -y, -z};
    }
    constexpr Quat operator+(const Quat& rhs) const noexcept {
        return {w + rhs.w, x + rhs.x, y + rhs.y, z + rhs.z};
    }
    constexpr Quat operator*(double s) const noexcept {
        return {w * s, x * s, y * s, z * s};
    }
    constexpr Quat conjugate() const noexcept {
        return {w, -x, -y, -z};
    }
    constexpr double dot(const Quat& rhs) const noexcept {
        return w * rhs.w + x * rhs.x + y * rhs.y + z * rhs.z;
    }
    double norm() const noexcept {
        return std::sqrt(dot(*this));
    }
    Quat normalized() const noexcept {
        const double n = norm();
        return (n < kEps) ? identity() : Quat{w / n, x / n, y / n, z / n};
    }

    /// 哈密顿四元数乘法 q1 * q2
    constexpr Quat operator*(const Quat& q2) const noexcept {
        return {
            w * q2.w - x * q2.x - y * q2.y - z * q2.z,
            w * q2.x + x * q2.w + y * q2.z - z * q2.y,
            w * q2.y - x * q2.z + y * q2.w + z * q2.x,
            w * q2.z + x * q2.y - y * q2.x + z * q2.w
        };
    }
};

struct SE3 {
    Mat3 R{Mat3::identity()};
    Vec3 p{0.0, 0.0, 0.0};

    constexpr SE3() = default;
    constexpr SE3(const Mat3& R_, const Vec3& p_) : R(R_), p(p_) {}

    static constexpr SE3 identity() noexcept {
        return SE3{};
    }

    constexpr SE3 operator*(const SE3& rhs) const noexcept {
        return SE3{R * rhs.R, R * rhs.p + p};
    }

    constexpr Vec3 transform_point(const Vec3& pt) const noexcept {
        return R * pt + p;
    }
};

/// 将三维向量映射为 3x3 反对称叉乘矩阵 [w]_x
inline constexpr Mat3 hat(const Vec3& w) noexcept {
    Mat3 K = Mat3::zero();
    K.m[0][1] = -w.z;
    K.m[0][2] =  w.y;
    K.m[1][0] =  w.z;
    K.m[1][2] = -w.x;
    K.m[2][0] = -w.y;
    K.m[2][1] =  w.x;
    return K;
}

/// hat 的逆映射：从 3x3 反对称矩阵提取三维向量
inline constexpr Vec3 vee(const Mat3& S) noexcept {
    return Vec3{S.m[2][1], S.m[0][2], S.m[1][0]};
}

/// 罗德里格斯公式 (Rodrigues' Formula): exp([omega * theta]_x) -> Mat3 in SO(3)
inline Mat3 so3_exp(const Vec3& omega_theta) noexcept {
    const double theta = omega_theta.norm();
    if (theta < kEps) {
        return Mat3::identity() + hat(omega_theta);
    }
    const Vec3 axis = omega_theta / theta;
    const Mat3 K = hat(axis);
    return Mat3::identity() + (std::sin(theta) * K) + ((1.0 - std::cos(theta)) * (K * K));
}

/// Shepperd 四分支数值稳定算法: 3x3 旋转矩阵 -> 单位四元数 (w, x, y, z), 规范化为 w >= 0
inline Quat rot_to_quat(const Mat3& R) noexcept;

/// SO(3) 对数映射: 借由 Shepperd 四元数与 atan2 实现 [0, pi] 全域 1e-15 机器精度无奇异求解
inline Vec3 so3_log(const Mat3& R) noexcept {
    const Quat q = rot_to_quat(R);
    const Vec3 v{q.x, q.y, q.z};
    const double v_norm = v.norm();
    if (v_norm < 1e-12) {
        return v * 2.0;
    }
    const double theta = 2.0 * std::atan2(v_norm, q.w);
    return v * (theta / v_norm);
}

/// Shepperd 四分支数值稳定算法: 3x3 旋转矩阵 -> 单位四元数 (w, x, y, z), 规范化为 w >= 0
inline Quat rot_to_quat(const Mat3& R) noexcept {
    const double tr = R.trace();
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;

    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        w = 0.25 * s;
        x = (R.m[2][1] - R.m[1][2]) / s;
        y = (R.m[0][2] - R.m[2][0]) / s;
        z = (R.m[1][0] - R.m[0][1]) / s;
    } else if (R.m[0][0] > R.m[1][1] && R.m[0][0] > R.m[2][2]) {
        const double s = std::sqrt(1.0 + R.m[0][0] - R.m[1][1] - R.m[2][2]) * 2.0;
        w = (R.m[2][1] - R.m[1][2]) / s;
        x = 0.25 * s;
        y = (R.m[0][1] + R.m[1][0]) / s;
        z = (R.m[0][2] + R.m[2][0]) / s;
    } else if (R.m[1][1] > R.m[2][2]) {
        const double s = std::sqrt(1.0 + R.m[1][1] - R.m[0][0] - R.m[2][2]) * 2.0;
        w = (R.m[0][2] - R.m[2][0]) / s;
        x = (R.m[0][1] + R.m[1][0]) / s;
        y = 0.25 * s;
        z = (R.m[1][2] + R.m[2][1]) / s;
    } else {
        const double s = std::sqrt(1.0 + R.m[2][2] - R.m[0][0] - R.m[1][1]) * 2.0;
        w = (R.m[1][0] - R.m[0][1]) / s;
        x = (R.m[0][2] + R.m[2][0]) / s;
        y = (R.m[1][2] + R.m[2][1]) / s;
        z = 0.25 * s;
    }

    Quat q = Quat{w, x, y, z}.normalized();
    if (q.w < 0.0) {
        q = -q;
    }
    return q;
}

/// 单位四元数 (w, x, y, z) -> 3x3 旋转矩阵
inline Mat3 quat_to_rot(const Quat& q_in) noexcept {
    const Quat q = q_in.normalized();
    const double w = q.w, x = q.x, y = q.y, z = q.z;

    Mat3 R{};
    R.m[0][0] = 1.0 - 2.0 * (y * y + z * z);
    R.m[0][1] = 2.0 * (x * y - w * z);
    R.m[0][2] = 2.0 * (x * z + w * y);

    R.m[1][0] = 2.0 * (x * y + w * z);
    R.m[1][1] = 1.0 - 2.0 * (x * x + z * z);
    R.m[1][2] = 2.0 * (y * z - w * x);

    R.m[2][0] = 2.0 * (x * z - w * y);
    R.m[2][1] = 2.0 * (y * z + w * x);
    R.m[2][2] = 1.0 - 2.0 * (x * x + y * y);
    return R;
}

/// 球面线性插值 (Slerp): 自动处理双倍覆盖点积符号，严格沿最短大圆弧插值
inline Quat quat_slerp(Quat q0, Quat q1, double t) noexcept {
    q0 = q0.normalized();
    q1 = q1.normalized();

    double d = q0.dot(q1);
    if (d < 0.0) {
        q1 = -q1;
        d = -d;
    }
    if (d > 0.9995) {
        return (q0 * (1.0 - t) + q1 * t).normalized();
    }

    const double omega = std::acos(std::min(d, 1.0));
    const double sin_omega = std::sin(omega);
    const double s0 = std::sin((1.0 - t) * omega) / sin_omega;
    const double s1 = std::sin(t * omega) / sin_omega;
    return q0 * s0 + q1 * s1;
}

/// O(1) 解析分块求逆: T^{-1} = [R^T, -R^T p; 0, 1]
inline constexpr SE3 se3_inv(const SE3& T) noexcept {
    const Mat3 RT = T.R.transpose();
    return SE3{RT, -(RT * T.p)};
}

/// 旋量矩阵指数映射 exp([S] * theta) -> SE3, 其中 screw = [wx, wy, wz, vx, vy, vz]
inline SE3 se3_exp(const Vec6& screw, double theta) noexcept {
    const Vec3 omega{screw[0], screw[1], screw[2]};
    const Vec3 v{screw[3], screw[4], screw[5]};
    const double omega_norm = omega.norm();

    if (omega_norm < kEps) {
        return SE3{Mat3::identity(), v * theta};
    }

    const Vec3 omega_unit = omega / omega_norm;
    const Vec3 v_scaled = v / omega_norm;
    const double ang = theta * omega_norm;

    const Mat3 K = hat(omega_unit);
    const Mat3 K2 = K * K;
    const Mat3 R = Mat3::identity() + (std::sin(ang) * K) + ((1.0 - std::cos(ang)) * K2);
    const Mat3 G = (Mat3::identity() * ang) + ((1.0 - std::cos(ang)) * K) + ((ang - std::sin(ang)) * K2);
    return SE3{R, G * v_scaled};
}

/// 将空间旋量 S 通过刚体变换 T 的伴随矩阵 Ad_T 映射到新空间旋量: Ad_T * S
inline Vec6 se3_adjoint_apply(const SE3& T, const Vec6& S) noexcept {
    const Vec3 w{S[0], S[1], S[2]};
    const Vec3 v{S[3], S[4], S[5]};
    const Vec3 w_new = T.R * w;
    const Vec3 v_new = T.p.cross(w_new) + (T.R * v);
    return Vec6{w_new.x, w_new.y, w_new.z, v_new.x, v_new.y, v_new.z};
}

}  // namespace se3

#endif  // EMBODIED_CH02_SE3_MATH_HPP_
