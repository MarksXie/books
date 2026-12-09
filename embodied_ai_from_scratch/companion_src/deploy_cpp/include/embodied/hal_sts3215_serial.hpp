// =============================================================================
// 《从零构建具身智能》飞特 STS3215 串口总线舵机字节级协议编解码器与 POSIX 驱动后端
// 文件路径: companion_src/deploy_cpp/include/embodied/hal_sts3215_serial.hpp
//
// 协议帧结构 (Feetech STS Series Binary Protocol, Little-Endian 16-bit words):
//   [0xFF] [0xFF] [ID] [Length] [Instruction] [Param_1 ~ Param_M] [Checksum]
//   - Length   = M + 2 (即 Instruction 1字节 + Params M字节 + Checksum 1字节)
//   - Checksum = ~(ID + Length + Instruction + sum(Param_1..M)) & 0xFF
//   - 弧度 <-> 步进刻度换算:
//       STS3215 磁编码器单圈 12-bit 分辨率 (0 ~ 4095 对应 0 ~ 2*pi rad),
//       中位零点 tick_zero = 2048 对应 q = 0.0 rad, 单步分辨率 = 2*pi / 4096 = 0.001534 rad。
// =============================================================================

#ifndef EMBODIED_HAL_STS3215_SERIAL_HPP_
#define EMBODIED_HAL_STS3215_SERIAL_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "embodied/hal_interface.hpp"
#include "embodied/types.hpp"

#if defined(__linux__)
#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace embodied {

struct Sts3215Protocol {
    static constexpr std::uint8_t kHeader0 = 0xFF;
    static constexpr std::uint8_t kHeader1 = 0xFF;
    static constexpr std::uint8_t kBroadcastId = 0xFE;

    // 指令码
    static constexpr std::uint8_t kInstrPing = 0x01;
    static constexpr std::uint8_t kInstrRead = 0x02;
    static constexpr std::uint8_t kInstrWrite = 0x03;
    static constexpr std::uint8_t kInstrSyncWrite = 0x83;

    // 核心内存表寄存器地址
    static constexpr std::uint8_t kRegTorqueEnable = 0x28;     // 40: 力矩开关 (1B: 0卸力, 1上力)
    static constexpr std::uint8_t kRegGoalPosition = 0x2A;     // 42: 目标位置(2B)+运行时间(2B)+目标速度(2B)
    static constexpr std::uint8_t kRegPresentPosition = 0x38;  // 56: 当前位置(2B)+当前速度(2B)+当前负载(2B)

    static constexpr double kPi = 3.14159265358979323846;
    static constexpr int kMaxTick = 4095;
    static constexpr int kDefaultZeroTick = 2048;
    static constexpr double kTicksPerRad = 4096.0 / (2.0 * kPi);
    static constexpr double kRadPerTick = (2.0 * kPi) / 4096.0;

    /// 计算飞特协议字节流校验和: ~(sum(bytes from ID to last Param)) & 0xFF
    static std::uint8_t compute_checksum(const std::uint8_t* body_from_id,
                                         std::size_t body_len) noexcept {
        std::uint32_t sum = 0;
        for (std::size_t i = 0; i < body_len; ++i) {
            sum += body_from_id[i];
        }
        return static_cast<std::uint8_t>((~sum) & 0xFFu);
    }

    /// 校验完整数据帧 (包含开头 0xFF 0xFF 与末尾 Checksum) 的合法性
    static bool verify_frame(const std::uint8_t* frame, std::size_t total_len) noexcept {
        if (frame == nullptr || total_len < 6) {
            return false;
        }
        if (frame[0] != kHeader0 || frame[1] != kHeader1) {
            return false;
        }
        const std::size_t declared_len = static_cast<std::size_t>(frame[3]);
        if (declared_len + 4 != total_len) {
            return false;
        }
        const std::uint8_t expected = compute_checksum(&frame[2], total_len - 3);
        return frame[total_len - 1] == expected;
    }

    /// 关节角弧度 -> 0~4095 舵机步进刻度 (支持每轴零点偏移与正反装极性 polarity = +1 / -1)
    static std::uint16_t rad_to_tick(double angle_rad,
                                     int zero_tick = kDefaultZeroTick,
                                     int polarity = 1,
                                     double scale_ticks_per_unit = kTicksPerRad) noexcept {
        const double sign = (polarity >= 0) ? 1.0 : -1.0;
        const double raw =
            static_cast<double>(zero_tick) + sign * angle_rad * scale_ticks_per_unit;
        const int rounded = static_cast<int>(std::lround(raw));
        const int clamped = std::clamp(rounded, 0, kMaxTick);
        return static_cast<std::uint16_t>(clamped);
    }

    /// 0~4095 舵机步进刻度 -> 关节角弧度
    static double tick_to_rad(std::uint16_t tick,
                              int zero_tick = kDefaultZeroTick,
                              int polarity = 1,
                              double scale_ticks_per_unit = kTicksPerRad) noexcept {
        const double sign = (polarity >= 0) ? 1.0 : -1.0;
        const double delta = static_cast<double>(static_cast<int>(tick) - zero_tick);
        return (sign * delta) / scale_ticks_per_unit;
    }

    /// 编码 0x83 SyncWrite 6 轴同步写目标位置与速度帧 (单帧一次性驱动全部 6 个舵机，零总线轮询等待)
    /// 每个舵机写入 6 字节: [Pos_L, Pos_H, Time_L, Time_H, Speed_L, Speed_H]
    /// 整包固定总长度 = 2(Header) + 1(ID=0xFE) + 1(Len=45) + 1(Instr=0x83)
    ///                  + 2(RegAddr=0x2A, DataLen=6) + 6*(1+6) + 1(Checksum) = 50 字节
    static std::array<std::uint8_t, 50> encode_sync_write_pos(
        const std::array<std::uint8_t, kNumJoints>& servo_ids,
        const std::array<std::uint16_t, kNumJoints>& goal_ticks,
        std::uint16_t goal_speed_ticks = 2400,
        std::uint16_t goal_time_ms = 0) noexcept {
        constexpr std::uint8_t kPerServoDataLen = 6;
        constexpr std::uint8_t kPacketLengthField =
            static_cast<std::uint8_t>(2 + 2 + kNumJoints * (1 + kPerServoDataLen));  // 46

        std::array<std::uint8_t, 50> buf{};
        buf[0] = kHeader0;
        buf[1] = kHeader1;
        buf[2] = kBroadcastId;
        buf[3] = kPacketLengthField;  // 46 bytes (Instr + 2 + 42 + Checksum)
        buf[4] = kInstrSyncWrite;
        buf[5] = kRegGoalPosition;
        buf[6] = kPerServoDataLen;

        std::size_t offset = 7;
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            buf[offset + 0] = servo_ids[j];
            buf[offset + 1] = static_cast<std::uint8_t>(goal_ticks[j] & 0xFFu);
            buf[offset + 2] = static_cast<std::uint8_t>((goal_ticks[j] >> 8) & 0xFFu);
            buf[offset + 3] = static_cast<std::uint8_t>(goal_time_ms & 0xFFu);
            buf[offset + 4] = static_cast<std::uint8_t>((goal_time_ms >> 8) & 0xFFu);
            buf[offset + 5] = static_cast<std::uint8_t>(goal_speed_ticks & 0xFFu);
            buf[offset + 6] = static_cast<std::uint8_t>((goal_speed_ticks >> 8) & 0xFFu);
            offset += 7;
        }

        buf[49] = compute_checksum(&buf[2], 47);
        return buf;
    }

    /// 编码 0x02 Read 读取单轴反馈帧 (从 0x38 连续读取 6 字节: 当前位置 2B + 当前速度 2B + 当前负载 2B)
    static std::array<std::uint8_t, 8> encode_read_pos(std::uint8_t servo_id,
                                                       std::uint8_t read_bytes = 6) noexcept {
        std::array<std::uint8_t, 8> buf{};
        buf[0] = kHeader0;
        buf[1] = kHeader1;
        buf[2] = servo_id;
        buf[3] = 0x04;  // Instr(1) + RegAddr(1) + ReadLen(1) + Checksum(1)
        buf[4] = kInstrRead;
        buf[5] = kRegPresentPosition;
        buf[6] = read_bytes;
        buf[7] = compute_checksum(&buf[2], 5);
        return buf;
    }

    /// 编码 0x03 Write 力矩使能/卸力指令帧 (servo_id = 0xFE 时为全臂广播瞬间卸力)
    static std::array<std::uint8_t, 8> encode_torque_enable(std::uint8_t servo_id,
                                                            bool enable) noexcept {
        std::array<std::uint8_t, 8> buf{};
        buf[0] = kHeader0;
        buf[1] = kHeader1;
        buf[2] = servo_id;
        buf[3] = 0x04;  // Instr(1) + RegAddr(1) + Value(1) + Checksum(1)
        buf[4] = kInstrWrite;
        buf[5] = kRegTorqueEnable;
        buf[6] = enable ? 0x01 : 0x00;
        buf[7] = compute_checksum(&buf[2], 5);
        return buf;
    }

    /// 解码舵机返回的 12 字节状态响应帧: [FF, FF, ID, 08, Err, PosL, PosH, SpdL, SpdH, LoadL, LoadH, Cksum]
    /// 注意飞特速度与负载采用最高位 Bit15 (或负载 Bit10) 作为方向符号位 (Sign-Magnitude 格式)
    static bool decode_feedback_response(const std::uint8_t* frame,
                                         std::size_t len,
                                         std::uint8_t expected_id,
                                         std::uint16_t& out_pos_tick,
                                         int& out_speed_ticks_per_sec,
                                         double& out_load_ratio) noexcept {
        if (len < 12 || !verify_frame(frame, 12)) {
            return false;
        }
        if (frame[2] != expected_id) {
            return false;
        }

        out_pos_tick = static_cast<std::uint16_t>(
            static_cast<std::uint16_t>(frame[5]) |
            (static_cast<std::uint16_t>(frame[6]) << 8));

        const std::uint16_t raw_spd = static_cast<std::uint16_t>(
            static_cast<std::uint16_t>(frame[7]) |
            (static_cast<std::uint16_t>(frame[8]) << 8));
        const int spd_mag = static_cast<int>(raw_spd & 0x7FFFu);
        out_speed_ticks_per_sec = ((raw_spd & 0x8000u) != 0) ? -spd_mag : spd_mag;

        const std::uint16_t raw_load = static_cast<std::uint16_t>(
            static_cast<std::uint16_t>(frame[9]) |
            (static_cast<std::uint16_t>(frame[10]) << 8));
        const int load_mag = static_cast<int>(raw_load & 0x03FFu);
        const int signed_load = ((raw_load & 0x0400u) != 0) ? -load_mag : load_mag;
        out_load_ratio = static_cast<double>(signed_load) / 1000.0;
        return true;
    }
};

struct Sts3215SerialConfig {
    std::string port_path = "/dev/so100_follower";  // 传入 "loopback" 时强制启用内存仿真回环
    int baudrate = 1000000;
    std::array<std::uint8_t, kNumJoints> servo_ids = {1, 2, 3, 4, 5, 6};
    std::array<int, kNumJoints> zero_ticks = {2048, 2048, 2048, 2048, 2048, 2048};
    std::array<int, kNumJoints> polarities = {1, 1, 1, 1, 1, 1};
    // 第 6 轴夹爪若上层以米 (0 ~ 0.026m) 表示行程，可配置独立比例尺；默认前 5 轴为 rad，第 6 轴支持配置覆盖
    std::array<double, kNumJoints> ticks_per_unit = {
        Sts3215Protocol::kTicksPerRad,
        Sts3215Protocol::kTicksPerRad,
        Sts3215Protocol::kTicksPerRad,
        Sts3215Protocol::kTicksPerRad,
        Sts3215Protocol::kTicksPerRad,
        40000.0  // 0.026m 张开对应约 1040 ticks 行程
    };
};

class Sts3215SerialBackend final : public IHardwareBackend {
public:
    explicit Sts3215SerialBackend(const Sts3215SerialConfig& cfg = Sts3215SerialConfig{})
        : cfg_(cfg) {}

    ~Sts3215SerialBackend() override {
        close();
    }

    const char* backend_name() const noexcept override {
        return loopback_mode_ ? "STS3215-Serial-Loopback" : "STS3215-POSIX-1Mbps";
    }

    bool open() override {
        close();
        if (cfg_.port_path == "loopback" || cfg_.port_path.empty()) {
            loopback_mode_ = true;
            is_open_ = true;
            torque_enabled_ = true;
            return true;
        }

#if defined(__linux__)
        fd_ = ::open(cfg_.port_path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            return false;
        }

        struct termios tty {};
        if (tcgetattr(fd_, &tty) != 0) {
            ::close(fd_);
            fd_ = -1;
            return false;
        }

        // 配置原始无回显 8N1 模式 (Raw Mode)
        cfmakeraw(&tty);
        tty.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | CRTSCTS | PARENB);
        tty.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;

        speed_t speed = B1000000;
        if (cfg_.baudrate == 115200) {
            speed = B115200;
        } else if (cfg_.baudrate == 500000) {
            speed = B500000;
        }
        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        tcflush(fd_, TCIOFLUSH);

        loopback_mode_ = false;
        is_open_ = true;
        torque_enabled_ = true;
        const auto enable_pkt =
            Sts3215Protocol::encode_torque_enable(Sts3215Protocol::kBroadcastId, true);
        (void)write_bytes(enable_pkt.data(), enable_pkt.size());
        return true;
#else
        // 非 Linux 宿主机自动切换为内存物理舵机回环仿真，保证跨平台联调编译一致
        loopback_mode_ = true;
        is_open_ = true;
        torque_enabled_ = true;
        return true;
#endif
    }

    bool read_state(JointState& out_state) override {
        if (!is_open_) {
            return false;
        }
        const std::int64_t now = monotonic_time_ns();

        if (loopback_mode_) {
            out_state.pos = sim_pos_;
            out_state.vel = sim_vel_;
            out_state.effort.fill(torque_enabled_ ? 0.15 : 0.0);
            out_state.timestamp_ns = now;
            out_state.valid = true;
            return true;
        }

#if defined(__linux__)
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const auto req = Sts3215Protocol::encode_read_pos(cfg_.servo_ids[j], 6);
            if (!write_bytes(req.data(), req.size())) {
                return false;
            }
            std::array<std::uint8_t, 12> resp{};
            if (!read_exact_with_timeout(resp.data(), resp.size(), 1200)) {
                return false;
            }
            std::uint16_t pos_tick = 0;
            int spd_ticks = 0;
            double load_ratio = 0.0;
            if (!Sts3215Protocol::decode_feedback_response(
                    resp.data(), resp.size(), cfg_.servo_ids[j],
                    pos_tick, spd_ticks, load_ratio)) {
                return false;
            }
            out_state.pos[j] = Sts3215Protocol::tick_to_rad(
                pos_tick, cfg_.zero_ticks[j], cfg_.polarities[j], cfg_.ticks_per_unit[j]);
            out_state.vel[j] =
                (static_cast<double>(cfg_.polarities[j] * spd_ticks)) / cfg_.ticks_per_unit[j];
            out_state.effort[j] = load_ratio * 3.5;  // 换算为等效负载力矩估计
        }
        out_state.timestamp_ns = now;
        out_state.valid = true;
        return true;
#else
        return false;
#endif
    }

    bool write_command(const JointArray& pos_des) override {
        if (!is_open_) {
            return false;
        }

        std::array<std::uint16_t, kNumJoints> ticks{};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            ticks[j] = Sts3215Protocol::rad_to_tick(
                pos_des[j], cfg_.zero_ticks[j], cfg_.polarities[j], cfg_.ticks_per_unit[j]);
        }
        last_tx_frame_ =
            Sts3215Protocol::encode_sync_write_pos(cfg_.servo_ids, ticks, 2400, 0);

        if (loopback_mode_) {
            if (torque_enabled_) {
                for (std::size_t j = 0; j < kNumJoints; ++j) {
                    const double target_quantized = Sts3215Protocol::tick_to_rad(
                        ticks[j], cfg_.zero_ticks[j], cfg_.polarities[j], cfg_.ticks_per_unit[j]);
                    // 模拟一阶闭环伺服响应
                    const double prev = sim_pos_[j];
                    sim_pos_[j] = prev + 0.35 * (target_quantized - prev);
                    sim_vel_[j] = (sim_pos_[j] - prev) / 0.002;
                }
            }
            return true;
        }

#if defined(__linux__)
        return write_bytes(last_tx_frame_.data(), last_tx_frame_.size());
#else
        return true;
#endif
    }

    bool disable_torque() override {
        if (!is_open_) {
            return false;
        }
        torque_enabled_ = false;
        const auto pkt =
            Sts3215Protocol::encode_torque_enable(Sts3215Protocol::kBroadcastId, false);
        if (loopback_mode_) {
            sim_vel_.fill(0.0);
            return true;
        }
#if defined(__linux__)
        return write_bytes(pkt.data(), pkt.size());
#else
        (void)pkt;
        return true;
#endif
    }

    void close() override {
        if (is_open_ && torque_enabled_) {
            (void)disable_torque();
        }
#if defined(__linux__)
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
#endif
        is_open_ = false;
    }

    const std::array<std::uint8_t, 50>& last_sync_write_frame() const noexcept {
        return last_tx_frame_;
    }

private:
#if defined(__linux__)
    bool write_bytes(const std::uint8_t* data, std::size_t len) noexcept {
        if (fd_ < 0) {
            return false;
        }
        std::size_t written = 0;
        while (written < len) {
            const ssize_t n = ::write(fd_, data + written, len - written);
            if (n > 0) {
                written += static_cast<std::size_t>(n);
            } else if (n < 0 && (errno == EINTR || errno == EAGAIN)) {
                continue;
            } else {
                return false;
            }
        }
        return true;
    }

    bool read_exact_with_timeout(std::uint8_t* buf,
                                 std::size_t expected_len,
                                 std::int64_t timeout_us) noexcept {
        const std::int64_t deadline_ns = monotonic_time_ns() + timeout_us * 1000LL;
        std::size_t got = 0;
        while (got < expected_len && monotonic_time_ns() < deadline_ns) {
            const ssize_t n = ::read(fd_, buf + got, expected_len - got);
            if (n > 0) {
                got += static_cast<std::size_t>(n);
            }
        }
        return got == expected_len;
    }

    int fd_ = -1;
#endif

    Sts3215SerialConfig cfg_;
    bool is_open_ = false;
    bool loopback_mode_ = false;
    bool torque_enabled_ = false;
    JointArray sim_pos_{};
    JointArray sim_vel_{};
    std::array<std::uint8_t, 50> last_tx_frame_{};
};

}  // namespace embodied

#endif  // EMBODIED_HAL_STS3215_SERIAL_HPP_
