// =============================================================================
// 《从零构建具身智能》500Hz (2000us) 硬实时周期唤醒抖动基准测量工具
// 文件路径: companion_src/board/rt_jitter_benchmark.cpp
//
// 功能说明:
//   - 在 Linux (RK3568 PREEMPT_RT) 上自动启用 mlockall 锁定物理内存防止缺页中断、
//     尝试提升当前线程为 SCHED_FIFO 优先级 85，并使用绝对单调时钟
//     clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME) 执行无累积漂移的 500Hz 周期睡眠。
//   - 在 Windows / macOS 宿主机上优雅回退至 std::chrono::steady_clock + sleep_until，
//     支持跨平台零依赖编译与命令行参数自检。
//   - 运行结束后统计并打印最小、平均、P99、最大唤醒抖动（微秒 us）与 ASCII 直方图。
//
// 编译示例:
//   [Board-RK3568]$ g++ -std=c++17 -O2 -Wall -Wextra rt_jitter_benchmark.cpp -lpthread -o rt_jitter_benchmark
//   [Board-RK3568]$ ./rt_jitter_benchmark --iterations 2500 --period-us 2000
// =============================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#endif

namespace {

struct BenchmarkConfig {
    std::size_t iterations = 1000;   // 默认采样 1000 个周期 (500Hz 下为 2 秒)
    std::int64_t period_us = 2000;   // 默认 500Hz 控制周期 = 2000 微秒
    int rt_priority = 85;            // Linux SCHED_FIFO 实时线程优先级
    int pin_cpu = -1;                // 可选绑核编号 (-1 表示不绑核)
};

bool parse_args(int argc, char* argv[], BenchmarkConfig& cfg) {
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "--iterations" || arg == "-n") && i + 1 < argc) {
            cfg.iterations = static_cast<std::size_t>(std::strtoull(argv[++i], nullptr, 10));
        } else if ((arg == "--period-us" || arg == "-p") && i + 1 < argc) {
            cfg.period_us = std::strtoll(argv[++i], nullptr, 10);
        } else if (arg == "--priority" && i + 1 < argc) {
            cfg.rt_priority = std::atoi(argv[++i]);
        } else if (arg == "--cpu" && i + 1 < argc) {
            cfg.pin_cpu = std::atoi(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "用法: " << argv[0]
                      << " [--iterations N] [--period-us US] [--priority PRIO] [--cpu CORE]\n";
            return false;
        }
    }
    if (cfg.iterations == 0) {
        cfg.iterations = 100;
    }
    if (cfg.period_us <= 0) {
        cfg.period_us = 2000;
    }
    return true;
}

#if defined(__linux__)
void timespec_add_ns(struct timespec& ts, std::int64_t add_ns) {
    constexpr std::int64_t kNsPerSec = 1000000000LL;
    ts.tv_sec += static_cast<time_t>(add_ns / kNsPerSec);
    ts.tv_nsec += static_cast<long>(add_ns % kNsPerSec);
    if (ts.tv_nsec >= kNsPerSec) {
        ts.tv_sec += 1;
        ts.tv_nsec -= static_cast<long>(kNsPerSec);
    }
}

std::int64_t timespec_diff_ns(const struct timespec& actual, const struct timespec& expected) {
    constexpr std::int64_t kNsPerSec = 1000000000LL;
    const std::int64_t sec_diff =
        static_cast<std::int64_t>(actual.tv_sec) - static_cast<std::int64_t>(expected.tv_sec);
    const std::int64_t nsec_diff =
        static_cast<std::int64_t>(actual.tv_nsec) - static_cast<std::int64_t>(expected.tv_nsec);
    return sec_diff * kNsPerSec + nsec_diff;
}

void setup_linux_realtime(const BenchmarkConfig& cfg) {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
        std::cout << "[RT-Init] mlockall(MCL_CURRENT | MCL_FUTURE) 物理内存锁定成功\n";
    } else {
        std::cout << "[RT-Init] 提示: mlockall 未生效 (" << std::strerror(errno)
                  << ")，普通用户测试可继续运行\n";
    }

    if (cfg.pin_cpu >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(cfg.pin_cpu, &cpuset);
        if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) == 0) {
            std::cout << "[RT-Init] 线程已绑定至隔离 CPU 核心 #" << cfg.pin_cpu << "\n";
        } else {
            std::cout << "[RT-Init] 提示: CPU 绑核未生效\n";
        }
    }

    struct sched_param sp {};
    sp.sched_priority = cfg.rt_priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
        std::cout << "[RT-Init] SCHED_FIFO 硬实时调度策略已启用 (Priority = "
                  << cfg.rt_priority << ")\n";
    } else {
        std::cout << "[RT-Init] 提示: 当前以普通 SCHED_OTHER 调度运行 ("
                  << std::strerror(errno) << ")，赋予 CAP_SYS_NICE 或 root 后可测极限硬实时表现\n";
    }
}
#endif

void print_ascii_histogram(const std::vector<double>& abs_jitter_us) {
    // 分桶区间 (微秒): [0,10), [10,25), [25,50), [50,100), [100,250), [250,500), [500, +inf)
    constexpr std::size_t kNumBuckets = 7;
    const std::array<double, kNumBuckets - 1> bounds = {10.0, 25.0, 50.0, 100.0, 250.0, 500.0};
    const std::array<const char*, kNumBuckets> labels = {
        "  0 ~  10 us",
        " 10 ~  25 us",
        " 25 ~  50 us",
        " 50 ~ 100 us",
        "100 ~ 250 us",
        "250 ~ 500 us",
        " >=   500 us"
    };

    std::array<std::size_t, kNumBuckets> counts{};
    for (double v : abs_jitter_us) {
        std::size_t idx = kNumBuckets - 1;
        for (std::size_t b = 0; b < bounds.size(); ++b) {
            if (v < bounds[b]) {
                idx = b;
                break;
            }
        }
        counts[idx] += 1;
    }

    const std::size_t max_count = *std::max_element(counts.begin(), counts.end());
    const std::size_t total = abs_jitter_us.size();
    constexpr int kBarWidth = 40;

    std::cout << "\n---------------- 周期唤醒绝对抖动分布 ASCII 直方图 ----------------\n";
    for (std::size_t b = 0; b < kNumBuckets; ++b) {
        const int bar_len = (max_count > 0)
                                ? static_cast<int>((counts[b] * kBarWidth) / max_count)
                                : 0;
        const double pct = (total > 0)
                               ? (100.0 * static_cast<double>(counts[b]) / static_cast<double>(total))
                               : 0.0;
        std::cout << "  " << labels[b] << " | ";
        for (int k = 0; k < bar_len; ++k) {
            std::cout << '#';
        }
        for (int k = bar_len; k < kBarWidth; ++k) {
            std::cout << ' ';
        }
        std::cout << " | " << std::setw(6) << counts[b]
                  << " (" << std::fixed << std::setprecision(2) << std::setw(6) << pct << "%)\n";
    }
    std::cout << "-------------------------------------------------------------------\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    BenchmarkConfig cfg;
    if (!parse_args(argc, argv, cfg)) {
        return 0;
    }

    const double freq_hz = 1000000.0 / static_cast<double>(cfg.period_us);
    std::cout << "===================================================================\n"
              << "  具身智能 500Hz 控制环周期唤醒抖动测量 (RT Jitter Benchmark)\n"
              << "  目标周期: " << cfg.period_us << " us (" << std::fixed << std::setprecision(1)
              << freq_hz << " Hz) | 采样周期数: " << cfg.iterations << "\n"
              << "===================================================================\n";

    // 预先分配采样数组并触碰内存页，避免测量循环内动态扩容触发缺页中断
    std::vector<double> abs_jitter_us(cfg.iterations, 0.0);

#if defined(__linux__)
    setup_linux_realtime(cfg);

    const std::int64_t period_ns = cfg.period_us * 1000LL;
    struct timespec next_wakeup {};
    clock_gettime(CLOCK_MONOTONIC, &next_wakeup);

    for (std::size_t i = 0; i < cfg.iterations; ++i) {
        timespec_add_ns(next_wakeup, period_ns);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, nullptr) == EINTR) {
            // 被信号打断时继续休眠至同一绝对目标时刻
        }
        struct timespec actual_wakeup {};
        clock_gettime(CLOCK_MONOTONIC, &actual_wakeup);
        const std::int64_t jitter_ns = timespec_diff_ns(actual_wakeup, next_wakeup);
        abs_jitter_us[i] = std::abs(static_cast<double>(jitter_ns) / 1000.0);
    }
#else
    std::cout << "[RT-Init] 非 Linux 宿主机兼容模式: 使用 std::chrono::steady_clock 周期测量\n";
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(cfg.period_us);
    auto next_wakeup = Clock::now();

    for (std::size_t i = 0; i < cfg.iterations; ++i) {
        next_wakeup += period;
        std::this_thread::sleep_until(next_wakeup);
        const auto actual_wakeup = Clock::now();
        const auto diff_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(actual_wakeup - next_wakeup).count();
        abs_jitter_us[i] = std::abs(static_cast<double>(diff_ns) / 1000.0);
    }
#endif

    std::vector<double> sorted_us = abs_jitter_us;
    std::sort(sorted_us.begin(), sorted_us.end());

    const double min_us = sorted_us.front();
    const double max_us = sorted_us.back();
    const double sum_us = std::accumulate(sorted_us.begin(), sorted_us.end(), 0.0);
    const double avg_us = sum_us / static_cast<double>(sorted_us.size());
    const std::size_t p99_idx = std::min<std::size_t>(
        sorted_us.size() - 1,
        static_cast<std::size_t>(std::ceil(0.99 * static_cast<double>(sorted_us.size()))) - 1);
    const double p99_us = sorted_us[p99_idx];

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "\n[统计结果] 采样数 N = " << sorted_us.size() << "\n"
              << "  最小抖动 (Min) : " << std::setw(8) << min_us << " us\n"
              << "  平均抖动 (Avg) : " << std::setw(8) << avg_us << " us\n"
              << "  P99 抖动 (P99) : " << std::setw(8) << p99_us << " us\n"
              << "  最大抖动 (Max) : " << std::setw(8) << max_us << " us\n";

    print_ascii_histogram(abs_jitter_us);
    return 0;
}
