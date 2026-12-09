// =============================================================================
// 《从零构建具身智能》部署模式一：RK3568 端侧独立双环无锁实时闭环主程序
// 文件路径: companion_src/deploy_cpp/src/main_edge_closedloop.cpp
//
// 架构拓扑:
//   [生产者线程: 30Hz 策略推理环 (SCHED_OTHER, 核心 0~1)]
//       |  读取最新本体状态快照 (SpscRingBuffer<JointState, 8>)
//       |  执行 PolicyRunner::infer (ONNX Runtime ARM NEON 或内置 C++17 双层 MLP)
//       v  无锁推入未来 H 步动作块 (SpscRingBuffer<ActionChunk, 16>)
//   [消费者线程: 500Hz 硬实时机电控制环 (SCHED_FIFO Prio 85, 隔离核心 3)]
//       |  1. EstopMonitor::poll_hardware() 常闭急停断路检查
//       |  2. HAL::read_state() 读取 6 轴反馈状态并无锁回传推理线程
//       |  3. pop_latest() 获取最新 ActionChunk 并喂狗 SafetyGuard::feed_watchdog()
//       |  4. ActionChunkInterpolator::sample() 三次 Hermite 插值 + 跨块指数平滑融合
//       |  5. SafetyGuard::filter_and_check() 软限位 + 防鞭击斜率限制 + 过流/看门狗熔断
//       v  6. HAL::write_command() 下发安全指令；退出或故障时自动 disable_torque() 卸力！
// =============================================================================

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#if defined(__linux__)
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#endif

#include "embodied/config_parser.hpp"
#include "embodied/estop_monitor.hpp"
#include "embodied/hal_hil_udp.hpp"
#include "embodied/hal_interface.hpp"
#include "embodied/hal_socketcan_mit.hpp"
#include "embodied/hal_sts3215_serial.hpp"
#include "embodied/interpolator.hpp"
#include "embodied/policy_runner.hpp"
#include "embodied/safety_guard.hpp"
#include "embodied/spsc_ring_buffer.hpp"
#include "embodied/types.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int /*signum*/) {
    g_stop_requested.store(true, std::memory_order_release);
}

struct CliOptions {
    std::string config_path = "config/robot_so100.cfg";
    std::string backend_override = "";
    std::int64_t max_ticks = -1;  // > 0 时运行指定 500Hz 周期数后自动优雅卸力退出 (供冒烟测试)
};

bool parse_cli(int argc, char* argv[], CliOptions& opts) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if ((arg == "--config" || arg == "-c") && i + 1 < argc) {
            opts.config_path = argv[++i];
        } else if ((arg == "--backend" || arg == "-b") && i + 1 < argc) {
            opts.backend_override = argv[++i];
        } else if (arg == "--max-ticks" && i + 1 < argc) {
            opts.max_ticks = std::strtoll(argv[++i], nullptr, 10);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "用法: " << argv[0]
                      << " [--config path] [--backend sts3215|can|hil|loopback] [--max-ticks N]\n";
            return false;
        }
    }
    return true;
}

std::unique_ptr<embodied::IHardwareBackend> create_backend(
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
    if (name == "loopback") {
        scfg.port_path = "loopback";
    } else {
        scfg.port_path = cfg.get_string("serial_port", "/dev/so100_follower");
    }
    scfg.baudrate = static_cast<int>(cfg.get_int("serial_baudrate", 1000000));
    return std::make_unique<embodied::Sts3215SerialBackend>(scfg);
}

#if defined(__linux__)
void promote_to_realtime_fifo(int priority) {
    (void)mlockall(MCL_CURRENT | MCL_FUTURE);
    struct sched_param sp {};
    sp.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
        std::cout << "[500Hz-RT] 已启用 Linux SCHED_FIFO 实时优先级 " << priority << "\n";
    }
}

void timespec_add_ns(struct timespec& ts, std::int64_t add_ns) {
    constexpr std::int64_t kNsPerSec = 1000000000LL;
    ts.tv_sec += static_cast<time_t>(add_ns / kNsPerSec);
    ts.tv_nsec += static_cast<long>(add_ns % kNsPerSec);
    if (ts.tv_nsec >= kNsPerSec) {
        ts.tv_sec += 1;
        ts.tv_nsec -= static_cast<long>(kNsPerSec);
    }
}
#endif

}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    CliOptions cli;
    if (!parse_cli(argc, argv, cli)) {
        return 0;
    }

    embodied::ConfigParser cfg;
    if (cfg.load_file(cli.config_path)) {
        std::cout << "[EdgeClosedLoop] 已加载配置文件: " << cli.config_path << "\n";
    } else {
        std::cout << "[EdgeClosedLoop] 未找到外部配置文件 '" << cli.config_path
                  << "'，使用内置 SO-100 安全默认参数运行\n";
    }

    std::string backend_type = cli.backend_override.empty()
                                   ? cfg.get_string("hal_backend", "loopback")
                                   : cli.backend_override;
    // 若配置为真机串口但在无物理设备环境下冒烟运行 (--max-ticks > 0)，允许自动回退至内存回环
    auto hal = create_backend(backend_type, cfg);
    if (!hal->open()) {
        if (cli.max_ticks > 0 && backend_type != "loopback") {
            std::cout << "[EdgeClosedLoop] 物理端口未连接，冒烟模式自动回退至 STS3215 内存回环后端\n";
            hal = create_backend("loopback", cfg);
            if (!hal->open()) {
                std::cerr << "[EdgeClosedLoop] 硬件回环后端初始化失败！\n";
                return 1;
            }
        } else {
            std::cerr << "[EdgeClosedLoop] 无法打开硬件后端 '" << backend_type << "'！\n";
            return 1;
        }
    }

    embodied::EstopMonitor estop(
        cfg.get_string("estop_gpio_chip", "gpiochip0"),
        static_cast<unsigned int>(cfg.get_int("estop_gpio_line", 15)),
        true);
    (void)estop.init_hardware();

    embodied::PolicyRunner policy(embodied::PolicyRunnerConfig::from_config(cfg));
    if (!policy.init()) {
        std::cerr << "[EdgeClosedLoop] 策略推理器初始化失败！\n";
        hal->close();
        return 1;
    }

    embodied::SafetyConfig safety_cfg = embodied::SafetyConfig::from_config(cfg);
    // 冒烟测试环境下适当放宽看门狗容忍度避免通用非实时宿主机线程冷启动抖动误报
    if (cli.max_ticks > 0 && safety_cfg.watchdog_timeout_ms < 250.0) {
        safety_cfg.watchdog_timeout_ms = 250.0;
    }
    embodied::SafetyGuard safety_guard(safety_cfg);
    embodied::ActionChunkInterpolator interpolator(
        embodied::InterpMode::kCubicHermite,
        cfg.get_double("blend_tau_sec", 0.035));

    // 双通道 SPSC 无锁环形队列: 状态反馈上行 + 动作块下行
    embodied::SpscRingBuffer<embodied::JointState, 8> state_queue;
    embodied::SpscRingBuffer<embodied::ActionChunk, 16> chunk_queue;

    embodied::JointState init_state{};
    if (!hal->read_state(init_state)) {
        std::cerr << "[EdgeClosedLoop] 首帧关节状态读取失败！\n";
        hal->close();
        return 1;
    }

    const std::int64_t boot_ns = embodied::monotonic_time_ns();
    interpolator.reset(init_state.pos, boot_ns);
    safety_guard.reset(init_state.pos, boot_ns);
    (void)state_queue.try_push(init_state);

    // 预推理首帧 ActionChunk 放入无锁队列，保证 500Hz 控制环启动即有平滑轨迹可用
    embodied::ActionChunk first_chunk{};
    if (policy.infer(init_state, first_chunk)) {
        (void)chunk_queue.try_push(first_chunk);
    }

    std::cout << "[EdgeClosedLoop] 启动成功 | HAL: " << hal->backend_name()
              << " | 推理引擎: " << policy.engine_name() << "\n";

    // 启动 30Hz 策略推理生产者线程
    const double policy_dt_sec = cfg.get_double("action_dt", 1.0 / 30.0);
    std::thread inference_thread([&]() {
        embodied::JointState latest_obs = init_state;
        const auto infer_period =
            std::chrono::nanoseconds(embodied::sec_to_ns(policy_dt_sec));
        auto next_infer_tp = std::chrono::steady_clock::now();

        while (!g_stop_requested.load(std::memory_order_acquire)) {
            next_infer_tp += infer_period;
            (void)state_queue.pop_latest(latest_obs);

            embodied::ActionChunk pred_chunk{};
            if (policy.infer(latest_obs, pred_chunk)) {
                if (!chunk_queue.try_push(pred_chunk)) {
                    // 队列极罕见满载时由消费者 pop_latest 迅速排空
                }
            }
            std::this_thread::sleep_until(next_infer_tp);
        }
    });

    // 500Hz 硬实时机电控制主循环
#if defined(__linux__)
    promote_to_realtime_fifo(85);
    struct timespec next_ctrl_ts {};
    clock_gettime(CLOCK_MONOTONIC, &next_ctrl_ts);
#else
    auto next_ctrl_tp = std::chrono::steady_clock::now();
#endif
    const std::int64_t ctrl_period_ns =
        embodied::sec_to_ns(safety_cfg.control_dt);

    std::int64_t tick_count = 0;
    std::uint64_t consumed_chunks = 0;
    int exit_code = 0;

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        if (cli.max_ticks > 0 && tick_count >= cli.max_ticks) {
            break;
        }

#if defined(__linux__)
        timespec_add_ns(next_ctrl_ts, ctrl_period_ns);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ctrl_ts, nullptr) == EINTR) {
            if (g_stop_requested.load(std::memory_order_acquire)) {
                break;
            }
        }
#else
        next_ctrl_tp += std::chrono::nanoseconds(ctrl_period_ns);
        std::this_thread::sleep_until(next_ctrl_tp);
#endif

        const std::int64_t now_ns = embodied::monotonic_time_ns();

        // 1. 最高优先级检查物理常闭急停开关
        if (estop.poll_hardware()) {
            std::cerr << "[500Hz-CRITICAL] 检测到常闭急停触发 (EMERGENCY_STOP)！立即切断全臂力矩！\n";
            (void)hal->disable_torque();
            exit_code = 2;
            break;
        }

        // 2. 读取机械臂当前实测关节状态并回传给 30Hz 推理线程
        embodied::JointState current_state{};
        if (!hal->read_state(current_state)) {
            std::cerr << "[500Hz-ERROR] 硬件状态读取失败，触发安全停机卸力！\n";
            (void)hal->disable_torque();
            exit_code = 3;
            break;
        }
        (void)state_queue.try_push(current_state);

        // 3. 无锁拉取最新鲜的 ActionChunk (自动丢弃过期动作块)
        embodied::ActionChunk newest_chunk{};
        if (chunk_queue.pop_latest(newest_chunk)) {
            if (interpolator.update_chunk(newest_chunk, now_ns)) {
                safety_guard.feed_watchdog(now_ns);
                ++consumed_chunks;
            }
        }

        // 4. 时间对齐平滑插值
        embodied::JointArray interp_pos = current_state.pos;
        (void)interpolator.sample(now_ns, interp_pos);

        // 5. 三重硬安全护栏审查
        embodied::JointArray safe_pos{};
        const embodied::ErrorCode guard_status =
            safety_guard.filter_and_check(interp_pos, current_state, now_ns, safe_pos);

        if (embodied::is_fatal_error(guard_status)) {
            std::cerr << "[500Hz-FAULT] 安全护栏触发致命熔断: "
                      << embodied::error_code_to_string(guard_status)
                      << "，立即执行 disable_torque() 卸力保护！\n";
            (void)hal->disable_torque();
            exit_code = 4;
            break;
        }

        // 6. 下发安全关节位置指令
        if (!hal->write_command(safe_pos)) {
            std::cerr << "[500Hz-ERROR] 硬件指令写入失败，立即卸力退出！\n";
            (void)hal->disable_torque();
            exit_code = 5;
            break;
        }

        ++tick_count;
        if (tick_count % 250 == 0 || (cli.max_ticks > 0 && tick_count == cli.max_ticks)) {
            std::cout << "[500Hz-Telemetry] tick=" << tick_count
                      << " | chunks=" << consumed_chunks
                      << " | q0=" << std::fixed << std::setprecision(4) << safe_pos[0]
                      << " rad | status=" << embodied::error_code_to_string(guard_status)
                      << "\n";
        }
    }

    // 通知生产者推理线程退出并汇合
    g_stop_requested.store(true, std::memory_order_release);
    if (inference_thread.joinable()) {
        inference_thread.join();
    }

    // 退出前确保 100% 调用 disable_torque 安全卸力
    (void)hal->disable_torque();
    hal->close();
    std::cout << "[EdgeClosedLoop] 已安全卸力停机 (总运行拍数: " << tick_count << ")\n";
    return exit_code;
}
