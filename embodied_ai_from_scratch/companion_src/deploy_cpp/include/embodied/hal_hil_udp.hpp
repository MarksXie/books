// =============================================================================
// 《从零构建具身智能》千兆网 UDP 硬件在环 (HIL) 通信后端 (Linux POSIX & Windows 双平台)
// 文件路径: companion_src/deploy_cpp/include/embodied/hal_hil_udp.hpp
//
// 网络拓扑 (严格对齐 CONVENTIONS.md 第二节):
//   - Y7000 (MuJoCo 物理仿真服务端): 192.168.10.1
//   - RK3568 (500Hz C++17 控制小脑): 192.168.10.100
//   - 状态回传端口 (MuJoCo -> RK3568): UDP 19090
//   - 电机指令端口 (RK3568 -> MuJoCo): UDP 19091
//
// 双模报文自适应协议:
//   - 默认发送紧凑二进制指令包 HilUdpCommandPacket (72 字节定长, 小端 IEEE-754 double, 零序列化开销)
//   - 可选 json_mode = true 发送轻量 JSON 帧: {"cmd":"pos","seq":1,"q":[q0~q5]}
//   - 接收端自动识别紧凑二进制状态包 HilUdpStatePacket (168 字节, 魔数 0x48494C53 "HILS")
//     或以 '{' 开头的 JSON 文本状态包 {"pos":[q0~q5],"vel":[v0~v5],"effort":[e0~e5]}
// =============================================================================

#ifndef EMBODIED_HAL_HIL_UDP_HPP_
#define EMBODIED_HAL_HIL_UDP_HPP_

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "embodied/hal_interface.hpp"
#include "embodied/types.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace embodied {

#pragma pack(push, 1)
struct HilUdpCommandPacket {
    static constexpr std::uint32_t kMagic = 0x48494C43u;  // "HILC"
    std::uint32_t magic = kMagic;
    std::uint32_t command_type = 1;  // 1 = 位置伺服指令, 0 = 紧急卸力 (disable_torque)
    std::uint64_t seq_id = 0;
    std::int64_t timestamp_ns = 0;
    double pos_des[kNumJoints]{};
};

struct HilUdpStatePacket {
    static constexpr std::uint32_t kMagic = 0x48494C53u;  // "HILS"
    std::uint32_t magic = kMagic;
    std::uint32_t reserved = 0;
    std::uint64_t seq_id = 0;
    std::int64_t timestamp_ns = 0;
    double pos[kNumJoints]{};
    double vel[kNumJoints]{};
    double effort[kNumJoints]{};
};

struct ActionChunkUdpPacket {
    static constexpr std::uint32_t kMagic = 0x4143484Bu;  // "ACHK"
    std::uint32_t magic = kMagic;
    std::uint32_t horizon = 0;
    std::uint64_t seq_id = 0;
    std::int64_t timestamp_ns = 0;
    double dt = 1.0 / 30.0;
    double actions[kMaxChunkHorizon][kNumJoints]{};
};
#pragma pack(pop)

struct HilUdpConfig {
    std::string remote_ip = "192.168.10.1";    // Y7000 MuJoCo 宿主机 IP
    std::uint16_t remote_cmd_port = 19091;     // RK3568 -> MuJoCo 电机控制端口
    std::string local_bind_ip = "0.0.0.0";     // 本地监听地址
    std::uint16_t local_state_port = 19090;    // MuJoCo -> RK3568 状态回传端口
    bool send_json = false;                    // 是否采用 JSON 文本下发指令
};

class HilUdpBackend final : public IHardwareBackend {
public:
    explicit HilUdpBackend(const HilUdpConfig& cfg = HilUdpConfig{})
        : cfg_(cfg) {}

    ~HilUdpBackend() override {
        close();
    }

    const char* backend_name() const noexcept override {
        return "HIL-GigE-UDP(19090/19091)";
    }

    bool open() override {
        close();
#if defined(_WIN32)
        WSADATA wsa_data{};
        if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
            return false;
        }
        wsa_initialized_ = true;
#endif

        rx_sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        tx_sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (!is_valid_socket(rx_sock_) || !is_valid_socket(tx_sock_)) {
            close();
            return false;
        }

        // 允许端口快速重用，避免守护进程重启时遇到 TIME_WAIT / EADDRINUSE
        int reuse = 1;
#if defined(_WIN32)
        (void)::setsockopt(rx_sock_, SOL_SOCKET, SO_REUSEADDR,
                           reinterpret_cast<const char*>(&reuse), sizeof(reuse));
#else
        (void)::setsockopt(rx_sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif

        if (!set_nonblocking(rx_sock_) || !set_nonblocking(tx_sock_)) {
            close();
            return false;
        }

        struct sockaddr_in local_addr {};
        local_addr.sin_family = AF_INET;
        local_addr.sin_port = htons(cfg_.local_state_port);
        if (::inet_pton(AF_INET, cfg_.local_bind_ip.c_str(), &local_addr.sin_addr) != 1) {
            local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        }

        if (::bind(rx_sock_, reinterpret_cast<struct sockaddr*>(&local_addr),
                   sizeof(local_addr)) != 0) {
            close();
            return false;
        }

        std::memset(&remote_addr_, 0, sizeof(remote_addr_));
        remote_addr_.sin_family = AF_INET;
        remote_addr_.sin_port = htons(cfg_.remote_cmd_port);
        if (::inet_pton(AF_INET, cfg_.remote_ip.c_str(), &remote_addr_.sin_addr) != 1) {
            close();
            return false;
        }

        is_open_ = true;
        return true;
    }

    bool read_state(JointState& out_state) override {
        if (!is_open_) {
            return false;
        }

        // 非阻塞抽干内核 UDP 接收缓冲区，始终只保留最新一帧物理仿真状态
        std::array<char, 1024> buf{};
        for (;;) {
#if defined(_WIN32)
            const int n = ::recvfrom(rx_sock_, buf.data(),
                                     static_cast<int>(buf.size() - 1), 0, nullptr, nullptr);
#else
            const ssize_t n = ::recvfrom(rx_sock_, buf.data(),
                                         buf.size() - 1, 0, nullptr, nullptr);
#endif
            if (n <= 0) {
                break;
            }

            if (static_cast<std::size_t>(n) >= sizeof(HilUdpStatePacket)) {
                HilUdpStatePacket pkt{};
                std::memcpy(&pkt, buf.data(), sizeof(HilUdpStatePacket));
                if (pkt.magic == HilUdpStatePacket::kMagic) {
                    for (std::size_t j = 0; j < kNumJoints; ++j) {
                        cached_state_.pos[j] = pkt.pos[j];
                        cached_state_.vel[j] = pkt.vel[j];
                        cached_state_.effort[j] = pkt.effort[j];
                    }
                    cached_state_.timestamp_ns = monotonic_time_ns();
                    cached_state_.valid = true;
                    continue;
                }
            }

            // 兼容解析 JSON 文本状态包: {"pos":[q0..q5],"vel":[v0..v5],"effort":[e0..e5]}
            buf[static_cast<std::size_t>(n)] = '\0';
            if (buf[0] == '{') {
                if (parse_json_array6(buf.data(), "\"pos\"", cached_state_.pos)) {
                    (void)parse_json_array6(buf.data(), "\"vel\"", cached_state_.vel);
                    (void)parse_json_array6(buf.data(), "\"effort\"", cached_state_.effort);
                    cached_state_.timestamp_ns = monotonic_time_ns();
                    cached_state_.valid = true;
                }
            }
        }

        // 若尚未收到远端仿真器首帧回包，仍返回零位初始缓存以便本地独立冒烟运行
        if (!cached_state_.valid) {
            cached_state_.timestamp_ns = monotonic_time_ns();
        }
        out_state = cached_state_;
        return true;
    }

    bool write_command(const JointArray& pos_des) override {
        if (!is_open_) {
            return false;
        }
        ++tx_seq_;
        const std::int64_t now = monotonic_time_ns();

        // 若远端仿真器尚未启动回传，同步更新内部影子姿态以便单机冒烟闭环测试可顺畅推进
        if (!cached_state_.valid) {
            for (std::size_t j = 0; j < kNumJoints; ++j) {
                cached_state_.vel[j] = (pos_des[j] - cached_state_.pos[j]) / 0.002;
                cached_state_.pos[j] = pos_des[j];
            }
            cached_state_.timestamp_ns = now;
        }

        if (cfg_.send_json) {
            char json_buf[384];
            const int len = std::snprintf(
                json_buf, sizeof(json_buf),
                "{\"cmd\":\"pos\",\"seq\":%llu,\"q\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f]}",
                static_cast<unsigned long long>(tx_seq_),
                pos_des[0], pos_des[1], pos_des[2], pos_des[3], pos_des[4], pos_des[5]);
            if (len <= 0) {
                return false;
            }
            return send_datagram(json_buf, static_cast<std::size_t>(len));
        }

        HilUdpCommandPacket pkt{};
        pkt.magic = HilUdpCommandPacket::kMagic;
        pkt.command_type = 1;
        pkt.seq_id = tx_seq_;
        pkt.timestamp_ns = now;
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            pkt.pos_des[j] = pos_des[j];
        }
        return send_datagram(&pkt, sizeof(pkt));
    }

    bool disable_torque() override {
        if (!is_open_) {
            return false;
        }
        ++tx_seq_;
        if (cfg_.send_json) {
            char json_buf[128];
            const int len = std::snprintf(
                json_buf, sizeof(json_buf),
                "{\"cmd\":\"disable_torque\",\"seq\":%llu}",
                static_cast<unsigned long long>(tx_seq_));
            return (len > 0) && send_datagram(json_buf, static_cast<std::size_t>(len));
        }

        HilUdpCommandPacket pkt{};
        pkt.magic = HilUdpCommandPacket::kMagic;
        pkt.command_type = 0;  // 0 = disable_torque
        pkt.seq_id = tx_seq_;
        pkt.timestamp_ns = monotonic_time_ns();
        return send_datagram(&pkt, sizeof(pkt));
    }

    void close() override {
        if (is_valid_socket(rx_sock_)) {
            close_socket(rx_sock_);
            rx_sock_ = kInvalidSock;
        }
        if (is_valid_socket(tx_sock_)) {
            close_socket(tx_sock_);
            tx_sock_ = kInvalidSock;
        }
#if defined(_WIN32)
        if (wsa_initialized_) {
            WSACleanup();
            wsa_initialized_ = false;
        }
#endif
        is_open_ = false;
    }

    /// 静态工具: 解析轻量 JSON 中的 6 维浮点数组 (供 HIL 与大小脑 UDP 19095 共用)
    static bool parse_json_array6(const char* json_str,
                                  const char* key_token,
                                  JointArray& out_arr) noexcept {
        const char* key_pos = std::strstr(json_str, key_token);
        if (key_pos == nullptr) {
            return false;
        }
        const char* bracket = std::strchr(key_pos, '[');
        if (bracket == nullptr) {
            return false;
        }
        const char* cursor = bracket + 1;
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            char* end_ptr = nullptr;
            const double val = std::strtod(cursor, &end_ptr);
            if (end_ptr == cursor) {
                return false;
            }
            out_arr[j] = val;
            cursor = end_ptr;
            while (*cursor == ' ' || *cursor == '\t' || *cursor == ',') {
                ++cursor;
            }
        }
        return true;
    }

private:
#if defined(_WIN32)
    using SocketHandle = SOCKET;
    static constexpr SocketHandle kInvalidSock = INVALID_SOCKET;
    static bool is_valid_socket(SocketHandle s) noexcept { return s != INVALID_SOCKET; }
    static void close_socket(SocketHandle s) noexcept { ::closesocket(s); }
    static bool set_nonblocking(SocketHandle s) noexcept {
        u_long mode = 1;
        return ::ioctlsocket(s, FIONBIO, &mode) == 0;
    }
    bool wsa_initialized_ = false;
#else
    using SocketHandle = int;
    static constexpr SocketHandle kInvalidSock = -1;
    static bool is_valid_socket(SocketHandle s) noexcept { return s >= 0; }
    static void close_socket(SocketHandle s) noexcept { ::close(s); }
    static bool set_nonblocking(SocketHandle s) noexcept {
        const int flags = ::fcntl(s, F_GETFL, 0);
        return (flags >= 0) && (::fcntl(s, F_SETFL, flags | O_NONBLOCK) == 0);
    }
#endif

    bool send_datagram(const void* data, std::size_t len) noexcept {
#if defined(_WIN32)
        const int sent = ::sendto(
            tx_sock_, static_cast<const char*>(data), static_cast<int>(len), 0,
            reinterpret_cast<const struct sockaddr*>(&remote_addr_),
            static_cast<int>(sizeof(remote_addr_)));
        return sent == static_cast<int>(len);
#else
        const ssize_t sent = ::sendto(
            tx_sock_, data, len, 0,
            reinterpret_cast<const struct sockaddr*>(&remote_addr_),
            sizeof(remote_addr_));
        return sent == static_cast<ssize_t>(len);
#endif
    }

    HilUdpConfig cfg_;
    SocketHandle rx_sock_ = kInvalidSock;
    SocketHandle tx_sock_ = kInvalidSock;
    struct sockaddr_in remote_addr_ {};
    JointState cached_state_{};
    std::uint64_t tx_seq_ = 0;
    bool is_open_ = false;
};

}  // namespace embodied

#endif  // EMBODIED_HAL_HIL_UDP_HPP_
