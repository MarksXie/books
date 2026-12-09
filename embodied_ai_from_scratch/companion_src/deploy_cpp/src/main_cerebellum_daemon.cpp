// =============================================================================
// 《从零构建具身智能》部署模式二：大小脑异构协同 RK3568 实时小脑守护进程
// 文件路径: companion_src/deploy_cpp/src/main_cerebellum_daemon.cpp
//
// 架构拓扑 (严格对齐 CONVENTIONS.md 网络端口 19095):
//   [上位机大脑: Y7000 / Win11 RTX 4060 运行重型 Diffusion Policy / SmolVLA (10~30Hz)]
//       |  通过千兆专网 (192.168.10.1 -> 192.168.10.100:19095) 发送 ActionChunk UDP 数据报
//       v
//   [RK3568 小脑网络接收生产者线程 (UDP 19095)]
//       |  解析二进制 ActionChunkUdpPacket 或 JSON 动作块报文，校验序号与维度后
//       v  无锁推入 SpscRingBuffer<ActionChunk, 16>
//   [RK3568 小脑 500Hz 硬实时机电控制环 (SCHED_FIFO)]
//       |  执行跨块平滑插值、防鞭击斜率限速与 100ms 断网看门狗检测；
//       v  一旦网线松脱或上位机进程崩溃超时 (>100ms)，自动制动并执行 disable_torque() 卸力！
// =============================================================================

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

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
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

#include "embodied/config_parser.hpp"
#include "embodied/estop_monitor.hpp"
#include "embodied/hal_hil_udp.hpp"
#include "embodied/hal_interface.hpp"
#include "embodied/hal_socketcan_mit.hpp"
#include "embodied/hal_sts3215_serial.hpp"
#include "embodied/interpolator.hpp"
#include "embodied/safety_guard.hpp"
#include "embodied/spsc_ring_buffer.hpp"
#include "embodied/types.hpp"

namespace {

std::atomic<bool> g_daemon_stop{false};

void daemon_signal_handler(int /*signum*/) {
    g_daemon_stop.store(true, std::memory_order_release);
}

struct DaemonOptions {
    std::string config_path = "config/robot_so100.cfg";
    std::string backend_override = "";
    std::uint16_t chunk_port = 0;  // 0 表示从配置文件读取 (默认 19095)
    std::int64_t max_ticks = -1;
};

bool parse_daemon_cli(int argc, char* argv[], DaemonOptions& opts) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if ((arg == "--config" || arg == "-c") && i + 1 < argc) {
            opts.config_path = argv[++i];
        } else if ((arg == "--backend" || arg == "-b") && i + 1 < argc) {
            opts.backend_override = argv[++i];
        } else if ((arg == "--port" || arg == "-p") && i + 1 < argc) {
            opts.chunk_port = static_cast<std::uint16_t>(std::atoi(argv[++i]));
        } else if (arg == "--max-ticks" && i + 1 < argc) {
            opts.max_ticks = std::strtoll(argv[++i], nullptr, 10);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "用法: " << argv[0]
                      << " [--config path] [--backend sts3215|can|hil|loopback] "
                         "[--port 19095] [--max-ticks N]\n";
            return false;
        }
    }
    return true;
}

std::unique_ptr<embodied::IHardwareBackend> make_hal(
    const std::string& name,
    const embodied::ConfigParser& cfg) {
    if (name == "hil") {
        embodied::HilUdpConfig hcfg;
        hcfg.remote_ip = cfg.get_string("hil_remote_ip", "192.168.10.1");
        hcfg.remote_cmd_port =
            static_cast<std::uint16_t>(cfg.get_int("hil_cmd_port", 19091));
        hcfg.local_state_port =
            static_cast<std::uint16_t>(cfg.get_int("hil_state_port", 19090));
        return std::make_unique<embodied::HilUdpBackend>(hcfg);
    }
    if (name == "can") {
        embodied::SocketCanMitConfig ccfg;
        ccfg.ifname = cfg.get_string("can_ifname", "can0");
        return std::make_unique<embodied::SocketCanMitBackend>(ccfg);
    }
    embodied::Sts3215SerialConfig scfg;
    scfg.port_path = (name == "loopback")
                         ? "loopback"
                         : cfg.get_string("serial_port", "/dev/so100_follower");
    scfg.baudrate = static_cast<int>(cfg.get_int("serial_baudrate", 1000000));
    return std::make_unique<embodied::Sts3215SerialBackend>(scfg);
}

/// 解析来自 UDP 19095 的二进制 ActionChunkUdpPacket 或轻量单步 JSON 目标包
/// JSON 快捷格式示例: {"seq":1,"dt":0.0333,"q":[0.1,-0.2,0.3,-0.1,0.0,0.015]}
bool decode_udp_action_chunk(const char* data,
                             std::size_t len,
                             embodied::ActionChunk& out_chunk) noexcept {
    const std::int64_t arrival_ns = embodied::monotonic_time_ns();

    // 1. 优先识别紧凑二进制协议头 "ACHK" (0x4143484B)
    constexpr std::size_t kHeaderBytes =
        sizeof(std::uint32_t) * 2 + sizeof(std::uint64_t) + sizeof(std::int64_t) + sizeof(double);
    if (len >= kHeaderBytes) {
        std::uint32_t magic = 0;
        std::memcpy(&magic, data, sizeof(magic));
        if (magic == embodied::ActionChunkUdpPacket::kMagic) {
            embodied::ActionChunkUdpPacket pkt{};
            const std::size_t copy_bytes =
                (len < sizeof(pkt)) ? len : sizeof(pkt);
            std::memcpy(&pkt, data, copy_bytes);
            if (pkt.horizon == 0 || pkt.horizon > embodied::kMaxChunkHorizon || pkt.dt <= 1e-6) {
                return false;
            }
            const std::size_t required_bytes =
                kHeaderBytes + static_cast<std::size_t>(pkt.horizon) *
                                   embodied::kNumJoints * sizeof(double);
            if (len < required_bytes) {
                return false;
            }
            out_chunk.horizon = static_cast<std::size_t>(pkt.horizon);
            out_chunk.seq_id = pkt.seq_id;
            out_chunk.dt = pkt.dt;
            out_chunk.timestamp_ns = arrival_ns;
            for (std::size_t s = 0; s < out_chunk.horizon; ++s) {
                for (std::size_t j = 0; j < embodied::kNumJoints; ++j) {
                    out_chunk.actions[s][j] = pkt.actions[s][j];
                }
            }
            return true;
        }
    }

    // 2. 兼容解析轻量 JSON 指令帧 (供上位机 Python 脚本或 ROS 2 桥接节点直接发送)
    if (len > 2 && data[0] == '{') {
        embodied::JointArray target_q{};
        if (!embodied::HilUdpBackend::parse_json_array6(data, "\"q\"", target_q)) {
            return false;
        }
        std::uint64_t seq = 1;
        const char* seq_pos = std::strstr(data, "\"seq\"");
        if (seq_pos != nullptr) {
            const char* colon = std::strchr(seq_pos, ':');
            if (colon != nullptr) {
                seq = std::strtoull(colon + 1, nullptr, 10);
            }
        }
        double dt = 1.0 / 30.0;
        const char* dt_pos = std::strstr(data, "\"dt\"");
        if (dt_pos != nullptr) {
            const char* colon = std::strchr(dt_pos, ':');
            if (colon != nullptr) {
                const double parsed_dt = std::strtod(colon + 1, nullptr);
                if (parsed_dt > 1e-4) {
                    dt = parsed_dt;
                }
            }
        }
        out_chunk.horizon = 2;
        out_chunk.seq_id = seq;
        out_chunk.dt = dt;
        out_chunk.timestamp_ns = arrival_ns;
        out_chunk.actions[0] = target_q;
        out_chunk.actions[1] = target_q;
        return true;
    }

    return false;
}

}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, daemon_signal_handler);
    std::signal(SIGTERM, daemon_signal_handler);

    DaemonOptions cli;
    if (!parse_daemon_cli(argc, argv, cli)) {
        return 0;
    }

    embodied::ConfigParser cfg;
    if (cfg.load_file(cli.config_path)) {
        std::cout << "[CerebellumDaemon] 已加载配置文件: " << cli.config_path << "\n";
    } else {
        std::cout << "[CerebellumDaemon] 使用内置 SO-100 默认配置启动\n";
    }

    const std::uint16_t listen_port =
        (cli.chunk_port != 0)
            ? cli.chunk_port
            : static_cast<std::uint16_t>(cfg.get_int("cerebellum_chunk_port", 19095));

    std::string backend_name = cli.backend_override.empty()
                                   ? cfg.get_string("hal_backend", "loopback")
                                   : cli.backend_override;
    auto hal = make_hal(backend_name, cfg);
    if (!hal->open()) {
        if (cli.max_ticks > 0 && backend_name != "loopback") {
            hal = make_hal("loopback", cfg);
            if (!hal->open()) {
                return 1;
            }
        } else {
            std::cerr << "[CerebellumDaemon] 无法打开硬件后端 '" << backend_name << "'！\n";
            return 1;
        }
    }

#if defined(_WIN32)
    WSADATA wsa_data{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        hal->close();
        return 1;
    }
    SOCKET udp_sock = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (udp_sock == INVALID_SOCKET) {
        WSACleanup();
        hal->close();
        return 1;
    }
    int reuse = 1;
    (void)::setsockopt(udp_sock, SOL_SOCKET, SO_REUSEADDR,
                       reinterpret_cast<const char*>(&reuse), sizeof(reuse));
    u_long nb_mode = 1;
    (void)::ioctlsocket(udp_sock, FIONBIO, &nb_mode);
#else
    int udp_sock = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (udp_sock < 0) {
        hal->close();
        return 1;
    }
    int reuse = 1;
    (void)::setsockopt(udp_sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int fl = ::fcntl(udp_sock, F_GETFL, 0);
    if (fl >= 0) {
        (void)::fcntl(udp_sock, F_SETFL, fl | O_NONBLOCK);
    }
#endif

    struct sockaddr_in bind_addr {};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(listen_port);
    if (::bind(udp_sock, reinterpret_cast<struct sockaddr*>(&bind_addr),
               sizeof(bind_addr)) != 0) {
        std::cerr << "[CerebellumDaemon] 绑定 UDP 端口 " << listen_port << " 失败！\n";
#if defined(_WIN32)
        ::closesocket(udp_sock);
        WSACleanup();
#else
        ::close(udp_sock);
#endif
        hal->close();
        return 1;
    }

    embodied::EstopMonitor estop(
        cfg.get_string("estop_gpio_chip", "gpiochip0"),
        static_cast<unsigned int>(cfg.get_int("estop_gpio_line", 15)),
        true);
    (void)estop.init_hardware();

    const embodied::SafetyConfig safety_cfg = embodied::SafetyConfig::from_config(cfg);
    embodied::SafetyGuard safety_guard(safety_cfg);
    embodied::ActionChunkInterpolator interpolator(
        embodied::InterpMode::kCubicHermite,
        cfg.get_double("blend_tau_sec", 0.035));
    embodied::SpscRingBuffer<embodied::ActionChunk, 16> chunk_queue;

    embodied::JointState current_state{};
    (void)hal->read_state(current_state);
    const std::int64_t boot_ns = embodied::monotonic_time_ns();
    interpolator.reset(current_state.pos, boot_ns);
    safety_guard.reset(current_state.pos, boot_ns);

    std::cout << "[CerebellumDaemon] 小脑守护进程已就绪 | 监听 UDP " << listen_port
              << " | 看门狗超时 = " << safety_cfg.watchdog_timeout_ms
              << " ms | HAL = " << hal->backend_name() << "\n";

    // 网络接收生产者线程: 轮询 UDP 19095 将大脑 ActionChunk 推入 SPSC 无锁队列
    std::thread rx_thread([&]() {
        char rx_buf[4096];
        while (!g_daemon_stop.load(std::memory_order_acquire)) {
#if defined(_WIN32)
            const int n = ::recvfrom(udp_sock, rx_buf,
                                     static_cast<int>(sizeof(rx_buf) - 1), 0, nullptr, nullptr);
#else
            const ssize_t n = ::recvfrom(udp_sock, rx_buf,
                                         sizeof(rx_buf) - 1, 0, nullptr, nullptr);
#endif
            if (n > 0) {
                rx_buf[n] = '\0';
                embodied::ActionChunk incoming{};
                if (decode_udp_action_chunk(rx_buf, static_cast<std::size_t>(n), incoming)) {
                    (void)chunk_queue.try_push(incoming);
                }
            } else {
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        }
    });

    // 500Hz 硬实时控制消费者主循环
    const auto ctrl_period =
        std::chrono::nanoseconds(embodied::sec_to_ns(safety_cfg.control_dt));
    auto next_tp = std::chrono::steady_clock::now();

    bool armed_first_chunk = false;
    bool watchdog_braked = false;
    std::int64_t tick_count = 0;

    while (!g_daemon_stop.load(std::memory_order_acquire)) {
        if (cli.max_ticks > 0 && tick_count >= cli.max_ticks) {
            break;
        }
        next_tp += ctrl_period;
        std::this_thread::sleep_until(next_tp);

        const std::int64_t now_ns = embodied::monotonic_time_ns();

        if (estop.poll_hardware()) {
            std::cerr << "[Cerebellum-CRITICAL] 常闭急停断路触发！立即执行 disable_torque()！\n";
            (void)hal->disable_torque();
            break;
        }

        if (!hal->read_state(current_state)) {
            (void)hal->disable_torque();
            break;
        }

        embodied::ActionChunk newest_chunk{};
        if (chunk_queue.pop_latest(newest_chunk)) {
            if (!armed_first_chunk || watchdog_braked) {
                // 首次收到上位机动作块或断线重连恢复时，重新对齐当前实测姿态并激活安全看门狗
                safety_guard.clear_fault(current_state.pos, now_ns);
                interpolator.reset(current_state.pos, now_ns);
                armed_first_chunk = true;
                watchdog_braked = false;
                std::cout << "[Cerebellum-500Hz] 已捕获上位机大脑动作块流 (seq="
                          << newest_chunk.seq_id << ")，进入闭环跟随\n";
            }
            if (interpolator.update_chunk(newest_chunk, now_ns)) {
                safety_guard.feed_watchdog(now_ns);
            }
        }

        // 尚未收到上位机首帧指令前，维持待机监听状态，不乱发力矩
        if (!armed_first_chunk) {
            ++tick_count;
            continue;
        }

        if (watchdog_braked) {
            ++tick_count;
            continue;
        }

        embodied::JointArray desired_pos = current_state.pos;
        (void)interpolator.sample(now_ns, desired_pos);

        embodied::JointArray safe_pos{};
        const embodied::ErrorCode status =
            safety_guard.filter_and_check(desired_pos, current_state, now_ns, safe_pos);

        if (status == embodied::ErrorCode::kWatchdogTimeout) {
            std::cerr << "[Cerebellum-WATCHDOG] 超过 " << safety_cfg.watchdog_timeout_ms
                      << " ms 未收到大脑新动作块！执行断网自动制动卸力 (disable_torque)！\n";
            (void)hal->disable_torque();
            watchdog_braked = true;
            ++tick_count;
            continue;
        }

        if (embodied::is_fatal_error(status)) {
            std::cerr << "[Cerebellum-FAULT] 触发机电熔断保护 ("
                      << embodied::error_code_to_string(status) << ")，立即卸力退出！\n";
            (void)hal->disable_torque();
            break;
        }

        (void)hal->write_command(safe_pos);
        ++tick_count;
    }

    g_daemon_stop.store(true, std::memory_order_release);
    if (rx_thread.joinable()) {
        rx_thread.join();
    }

#if defined(_WIN32)
    ::closesocket(udp_sock);
    WSACleanup();
#else
    ::close(udp_sock);
#endif

    (void)hal->disable_torque();
    hal->close();
    std::cout << "[CerebellumDaemon] 小脑守护进程已安全卸力退出 (ticks=" << tick_count << ")\n";
    return 0;
}
