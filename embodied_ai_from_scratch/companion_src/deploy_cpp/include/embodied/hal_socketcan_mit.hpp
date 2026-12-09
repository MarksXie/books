// =============================================================================
// 《从零构建具身智能》工业关节电机 CAN 总线 MIT 五参数力控编解码器与 SocketCAN 后端
// 文件路径: companion_src/deploy_cpp/include/embodied/hal_socketcan_mit.hpp
//
// MIT Mini-Cheetah 准直驱执行器混控律 (电机驱动板内部 20~40kHz FOC 电流环执行):
//   tau = Kp * (p_des - p) + Kd * (v_des - v) + t_ff
//
// 8 字节紧凑 CAN 数据帧位域布局 (共 16 + 12 + 12 + 12 + 12 = 64 bits):
//   - DATA[0] : p_des[15:8]
//   - DATA[1] : p_des[7:0]
//   - DATA[2] : v_des[11:4]
//   - DATA[3] : (v_des[3:0] << 4) | kp[11:8]
//   - DATA[4] : kp[7:0]
//   - DATA[5] : kd[11:4]
//   - DATA[6] : (kd[3:0] << 4) | t_ff[11:8]
//   - DATA[7] : t_ff[7:0]
//
// 6 字节电机反馈帧位域布局 (共 8 + 16 + 12 + 12 = 48 bits):
//   - DATA[0] : motor_id[7:0]
//   - DATA[1] : pos[15:8]
//   - DATA[2] : pos[7:0]
//   - DATA[3] : vel[11:4]
//   - DATA[4] : (vel[3:0] << 4) | torque[11:8]
//   - DATA[5] : torque[7:0]
// =============================================================================

#ifndef EMBODIED_HAL_SOCKETCAN_MIT_HPP_
#define EMBODIED_HAL_SOCKETCAN_MIT_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

#include "embodied/hal_interface.hpp"
#include "embodied/types.hpp"

#if defined(__linux__)
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace embodied {

struct MitMotorLimits {
    double p_min = -12.5;
    double p_max = 12.5;
    double v_min = -45.0;
    double v_max = 45.0;
    double kp_min = 0.0;
    double kp_max = 500.0;
    double kd_min = 0.0;
    double kd_max = 5.0;
    double t_min = -18.0;
    double t_max = 18.0;
};

struct MitCommandValues {
    double p_des = 0.0;
    double v_des = 0.0;
    double kp = 35.0;
    double kd = 1.2;
    double t_ff = 0.0;
};

struct MitFeedbackValues {
    std::uint8_t motor_id = 0;
    double pos = 0.0;
    double vel = 0.0;
    double torque = 0.0;
};

struct MitCanCodec {
    /// 将连续物理浮点数线性量化映射为 bits 位无符号整数 [0, (1<<bits)-1]
    static std::uint32_t float_to_uint(double x,
                                       double x_min,
                                       double x_max,
                                       int bits) noexcept {
        const double clamped = std::clamp(x, x_min, x_max);
        const double span = x_max - x_min;
        const std::uint32_t max_int = (1u << bits) - 1u;
        const double normalized = (clamped - x_min) / span;
        return static_cast<std::uint32_t>(
            std::lround(normalized * static_cast<double>(max_int)));
    }

    /// 将 bits 位无符号整数线性反量化还原为物理浮点数
    static double uint_to_float(std::uint32_t x_int,
                                double x_min,
                                double x_max,
                                int bits) noexcept {
        const std::uint32_t max_int = (1u << bits) - 1u;
        const std::uint32_t clamped_int = std::min(x_int, max_int);
        const double span = x_max - x_min;
        return (static_cast<double>(clamped_int) * span) /
                   static_cast<double>(max_int) +
               x_min;
    }

    /// 紧凑打包五参数控制指令为 8 字节 CAN 数据载荷
    static std::array<std::uint8_t, 8> pack_command(
        const MitCommandValues& cmd,
        const MitMotorLimits& lim = MitMotorLimits{}) noexcept {
        const std::uint32_t p_int = float_to_uint(cmd.p_des, lim.p_min, lim.p_max, 16);
        const std::uint32_t v_int = float_to_uint(cmd.v_des, lim.v_min, lim.v_max, 12);
        const std::uint32_t kp_int = float_to_uint(cmd.kp, lim.kp_min, lim.kp_max, 12);
        const std::uint32_t kd_int = float_to_uint(cmd.kd, lim.kd_min, lim.kd_max, 12);
        const std::uint32_t t_int = float_to_uint(cmd.t_ff, lim.t_min, lim.t_max, 12);

        std::array<std::uint8_t, 8> data{};
        data[0] = static_cast<std::uint8_t>((p_int >> 8) & 0xFFu);
        data[1] = static_cast<std::uint8_t>(p_int & 0xFFu);
        data[2] = static_cast<std::uint8_t>((v_int >> 4) & 0xFFu);
        data[3] = static_cast<std::uint8_t>(((v_int & 0x0Fu) << 4) |
                                            ((kp_int >> 8) & 0x0Fu));
        data[4] = static_cast<std::uint8_t>(kp_int & 0xFFu);
        data[5] = static_cast<std::uint8_t>((kd_int >> 4) & 0xFFu);
        data[6] = static_cast<std::uint8_t>(((kd_int & 0x0Fu) << 4) |
                                            ((t_int >> 8) & 0x0Fu));
        data[7] = static_cast<std::uint8_t>(t_int & 0xFFu);
        return data;
    }

    /// 从 8 字节 CAN 指令载荷解包还原五参数 (用于总线抓包诊断与单元测试往返精度验证)
    static MitCommandValues unpack_command(
        const std::array<std::uint8_t, 8>& data,
        const MitMotorLimits& lim = MitMotorLimits{}) noexcept {
        const std::uint32_t p_int =
            (static_cast<std::uint32_t>(data[0]) << 8) |
            static_cast<std::uint32_t>(data[1]);
        const std::uint32_t v_int =
            (static_cast<std::uint32_t>(data[2]) << 4) |
            (static_cast<std::uint32_t>(data[3]) >> 4);
        const std::uint32_t kp_int =
            ((static_cast<std::uint32_t>(data[3]) & 0x0Fu) << 8) |
            static_cast<std::uint32_t>(data[4]);
        const std::uint32_t kd_int =
            (static_cast<std::uint32_t>(data[5]) << 4) |
            (static_cast<std::uint32_t>(data[6]) >> 4);
        const std::uint32_t t_int =
            ((static_cast<std::uint32_t>(data[6]) & 0x0Fu) << 8) |
            static_cast<std::uint32_t>(data[7]);

        MitCommandValues out{};
        out.p_des = uint_to_float(p_int, lim.p_min, lim.p_max, 16);
        out.v_des = uint_to_float(v_int, lim.v_min, lim.v_max, 12);
        out.kp = uint_to_float(kp_int, lim.kp_min, lim.kp_max, 12);
        out.kd = uint_to_float(kd_int, lim.kd_min, lim.kd_max, 12);
        out.t_ff = uint_to_float(t_int, lim.t_min, lim.t_max, 12);
        return out;
    }

    /// 打包 6 字节电机反馈帧 (供虚拟电机回环测试使用)
    static std::array<std::uint8_t, 6> pack_feedback(
        const MitFeedbackValues& fb,
        const MitMotorLimits& lim = MitMotorLimits{}) noexcept {
        const std::uint32_t p_int = float_to_uint(fb.pos, lim.p_min, lim.p_max, 16);
        const std::uint32_t v_int = float_to_uint(fb.vel, lim.v_min, lim.v_max, 12);
        const std::uint32_t t_int = float_to_uint(fb.torque, lim.t_min, lim.t_max, 12);

        std::array<std::uint8_t, 6> data{};
        data[0] = fb.motor_id;
        data[1] = static_cast<std::uint8_t>((p_int >> 8) & 0xFFu);
        data[2] = static_cast<std::uint8_t>(p_int & 0xFFu);
        data[3] = static_cast<std::uint8_t>((v_int >> 4) & 0xFFu);
        data[4] = static_cast<std::uint8_t>(((v_int & 0x0Fu) << 4) |
                                            ((t_int >> 8) & 0x0Fu));
        data[5] = static_cast<std::uint8_t>(t_int & 0xFFu);
        return data;
    }

    /// 解包电机返回的 6 字节状态反馈帧
    static MitFeedbackValues unpack_feedback(
        const std::uint8_t* data,
        const MitMotorLimits& lim = MitMotorLimits{}) noexcept {
        const std::uint32_t p_int =
            (static_cast<std::uint32_t>(data[1]) << 8) |
            static_cast<std::uint32_t>(data[2]);
        const std::uint32_t v_int =
            (static_cast<std::uint32_t>(data[3]) << 4) |
            (static_cast<std::uint32_t>(data[4]) >> 4);
        const std::uint32_t t_int =
            ((static_cast<std::uint32_t>(data[4]) & 0x0Fu) << 8) |
            static_cast<std::uint32_t>(data[5]);

        MitFeedbackValues fb{};
        fb.motor_id = data[0];
        fb.pos = uint_to_float(p_int, lim.p_min, lim.p_max, 16);
        fb.vel = uint_to_float(v_int, lim.v_min, lim.v_max, 12);
        fb.torque = uint_to_float(t_int, lim.t_min, lim.t_max, 12);
        return fb;
    }
};

struct SocketCanMitConfig {
    std::string ifname = "can0";  // 传入 "loopback" 时使用内存动力学回环
    std::array<std::uint32_t, kNumJoints> can_ids = {1, 2, 3, 4, 5, 6};
    JointArray default_kp = {45.0, 55.0, 45.0, 32.0, 25.0, 60.0};
    JointArray default_kd = {1.5, 1.8, 1.5, 1.0, 0.8, 1.5};
    MitMotorLimits limits{};
};

class SocketCanMitBackend final : public IHardwareBackend {
public:
    explicit SocketCanMitBackend(const SocketCanMitConfig& cfg = SocketCanMitConfig{})
        : cfg_(cfg) {}

    ~SocketCanMitBackend() override {
        close();
    }

    const char* backend_name() const noexcept override {
        return loopback_mode_ ? "SocketCAN-MIT-Loopback" : "SocketCAN-MIT-1Mbps";
    }

    bool open() override {
        close();
        if (cfg_.ifname == "loopback" || cfg_.ifname.empty()) {
            loopback_mode_ = true;
            is_open_ = true;
            enabled_ = true;
            return true;
        }

#if defined(__linux__)
        sock_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (sock_fd_ < 0) {
            return false;
        }

        struct ifreq ifr {};
        std::strncpy(ifr.ifr_name, cfg_.ifname.c_str(), IFNAMSIZ - 1);
        if (::ioctl(sock_fd_, SIOCGIFINDEX, &ifr) < 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            return false;
        }

        const int flags = ::fcntl(sock_fd_, F_GETFL, 0);
        if (flags >= 0) {
            (void)::fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK);
        }

        struct sockaddr_can addr {};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(sock_fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            return false;
        }

        loopback_mode_ = false;
        is_open_ = true;
        enabled_ = true;

        // 发送标准 MIT 电机进入力控使能帧: FF FF FF FF FF FF FF FC
        const std::array<std::uint8_t, 8> enter_cmd = {
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            (void)send_can_frame(cfg_.can_ids[j], enter_cmd);
        }
        return true;
#else
        loopback_mode_ = true;
        is_open_ = true;
        enabled_ = true;
        return true;
#endif
    }

    bool read_state(JointState& out_state) override {
        if (!is_open_) {
            return false;
        }
        const std::int64_t now = monotonic_time_ns();

        if (loopback_mode_) {
            out_state = latest_state_;
            out_state.timestamp_ns = now;
            out_state.valid = true;
            return true;
        }

#if defined(__linux__)
        struct can_frame rx {};
        while (::read(sock_fd_, &rx, sizeof(rx)) == static_cast<ssize_t>(sizeof(rx))) {
            if (rx.can_dlc >= 6) {
                const MitFeedbackValues fb =
                    MitCanCodec::unpack_feedback(rx.data, cfg_.limits);
                for (std::size_t j = 0; j < kNumJoints; ++j) {
                    if (fb.motor_id == static_cast<std::uint8_t>(cfg_.can_ids[j]) ||
                        (rx.can_id & CAN_SFF_MASK) == cfg_.can_ids[j]) {
                        latest_state_.pos[j] = fb.pos;
                        latest_state_.vel[j] = fb.vel;
                        latest_state_.effort[j] = fb.torque;
                        latest_state_.valid = true;
                        break;
                    }
                }
            }
        }
        latest_state_.timestamp_ns = now;
        out_state = latest_state_;
        return true;
#else
        return false;
#endif
    }

    bool write_command(const JointArray& pos_des) override {
        if (!is_open_) {
            return false;
        }

        for (std::size_t j = 0; j < kNumJoints; ++j) {
            MitCommandValues cmd{};
            cmd.p_des = pos_des[j];
            cmd.v_des = 0.0;
            cmd.kp = enabled_ ? cfg_.default_kp[j] : 0.0;
            cmd.kd = enabled_ ? cfg_.default_kd[j] : 0.5;
            cmd.t_ff = 0.0;

            const auto payload = MitCanCodec::pack_command(cmd, cfg_.limits);
            if (loopback_mode_) {
                const MitCommandValues decoded =
                    MitCanCodec::unpack_command(payload, cfg_.limits);
                const double tau = decoded.kp * (decoded.p_des - latest_state_.pos[j]) +
                                   decoded.kd * (decoded.v_des - latest_state_.vel[j]) +
                                   decoded.t_ff;
                latest_state_.effort[j] = std::clamp(tau, cfg_.limits.t_min, cfg_.limits.t_max);
                latest_state_.vel[j] =
                    0.85 * latest_state_.vel[j] + 0.15 * ((decoded.p_des - latest_state_.pos[j]) / 0.002);
                latest_state_.pos[j] += 0.35 * (decoded.p_des - latest_state_.pos[j]);
                latest_state_.valid = true;
            } else {
#if defined(__linux__)
                if (!send_can_frame(cfg_.can_ids[j], payload)) {
                    return false;
                }
#endif
            }
        }
        return true;
    }

    bool disable_torque() override {
        if (!is_open_) {
            return false;
        }
        enabled_ = false;
        if (loopback_mode_) {
            latest_state_.effort.fill(0.0);
            latest_state_.vel.fill(0.0);
            return true;
        }

#if defined(__linux__)
        // 先发送全零增益纯阻尼柔顺帧，再发送 MIT 退出使能帧: FF FF FF FF FF FF FF FD
        MitCommandValues zero_cmd{0.0, 0.0, 0.0, 0.0, 0.0};
        const auto zero_payload = MitCanCodec::pack_command(zero_cmd, cfg_.limits);
        const std::array<std::uint8_t, 8> exit_cmd = {
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
        bool ok = true;
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            ok = send_can_frame(cfg_.can_ids[j], zero_payload) && ok;
            ok = send_can_frame(cfg_.can_ids[j], exit_cmd) && ok;
        }
        return ok;
#else
        return true;
#endif
    }

    void close() override {
        if (is_open_ && enabled_) {
            (void)disable_torque();
        }
#if defined(__linux__)
        if (sock_fd_ >= 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
        }
#endif
        is_open_ = false;
    }

private:
#if defined(__linux__)
    bool send_can_frame(std::uint32_t can_id,
                        const std::array<std::uint8_t, 8>& payload) noexcept {
        if (sock_fd_ < 0) {
            return false;
        }
        struct can_frame frame {};
        frame.can_id = can_id & CAN_SFF_MASK;
        frame.can_dlc = 8;
        std::memcpy(frame.data, payload.data(), 8);
        const ssize_t n = ::write(sock_fd_, &frame, sizeof(frame));
        return n == static_cast<ssize_t>(sizeof(frame));
    }

    int sock_fd_ = -1;
#endif

    SocketCanMitConfig cfg_;
    JointState latest_state_{};
    bool is_open_ = false;
    bool loopback_mode_ = false;
    bool enabled_ = false;
};

}  // namespace embodied

#endif  // EMBODIED_HAL_SOCKETCAN_MIT_HPP_
