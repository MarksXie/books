// =============================================================================
// 《从零构建具身智能》常闭型 (NC) 物理急停与原子软急停监听器
// 文件路径: companion_src/deploy_cpp/include/embodied/estop_monitor.hpp
//
// 工业故障安全设计 (Fail-Safe Normally-Closed Design):
//   物理蘑菇头急停开关必须采用【常闭触点 (NC)】：
//   - 正常运行状态：回路闭合导通，RK3568 GPIO 输入引脚被拉高为高电平 (1)；
//   - 拍下急停 / 急停线缆意外扯断 / 接插件松脱：回路断路，引脚经下拉电阻跌落为低电平 (0)，
//     监听器在当前 2ms 控制周期内立即锁存原子急停标志 estop_latched_ = true！
//   - 一旦锁存，除非人工旋起蘑菇头并显式调用 reset_estop()，否则系统绝不自动恢复力矩。
// =============================================================================

#ifndef EMBODIED_ESTOP_MONITOR_HPP_
#define EMBODIED_ESTOP_MONITOR_HPP_

#include <atomic>
#include <string>

#if defined(EMBEDDED_USE_LIBGPIOD)
#include <gpiod.h>
#endif

namespace embodied {

class EstopMonitor {
public:
    EstopMonitor(std::string gpio_chip_name = "gpiochip0",
                 unsigned int gpio_line_offset = 15,
                 bool active_low_nc = true)
        : chip_name_(std::move(gpio_chip_name)),
          line_offset_(gpio_line_offset),
          active_low_nc_(active_low_nc) {}

    ~EstopMonitor() {
        close_hardware();
    }

    EstopMonitor(const EstopMonitor&) = delete;
    EstopMonitor& operator=(const EstopMonitor&) = delete;

    /// 初始化底层 GPIO 硬件线路 (未开启 libgpiod 编译宏时自动运行于软急停/虚拟引脚模式)
    bool init_hardware() {
#if defined(EMBEDDED_USE_LIBGPIOD)
        close_hardware();
        chip_ = gpiod_chip_open_by_name(chip_name_.c_str());
        if (chip_ == nullptr) {
            return false;
        }
        line_ = gpiod_chip_get_line(chip_, line_offset_);
        if (line_ == nullptr) {
            gpiod_chip_close(chip_);
            chip_ = nullptr;
            return false;
        }
        if (gpiod_line_request_input(line_, "embodied_nc_estop") < 0) {
            line_ = nullptr;
            gpiod_chip_close(chip_);
            chip_ = nullptr;
            return false;
        }
        hw_ready_ = true;
        poll_hardware();
        return true;
#else
        hw_ready_ = true;
        // 常闭型默认闭合高电平 (1)，常开型默认低电平 (0)
        simulated_gpio_level_.store(active_low_nc_ ? 1 : 0,
                                    std::memory_order_relaxed);
        return true;
#endif
    }

    /// 关闭 GPIO 句柄
    void close_hardware() noexcept {
#if defined(EMBEDDED_USE_LIBGPIOD)
        if (line_ != nullptr) {
            gpiod_line_release(line_);
            line_ = nullptr;
        }
        if (chip_ != nullptr) {
            gpiod_chip_close(chip_);
            chip_ = nullptr;
        }
#endif
        hw_ready_ = false;
    }

    /// 在 500Hz 控制环顶部调用：读取物理 GPIO 电平并在断路时立即锁存急停
    bool poll_hardware() noexcept {
        if (estop_latched_.load(std::memory_order_acquire)) {
            return true;
        }
        if (!hw_ready_) {
            return false;
        }

        int level = active_low_nc_ ? 1 : 0;
#if defined(EMBEDDED_USE_LIBGPIOD)
        if (line_ != nullptr) {
            const int val = gpiod_line_get_value(line_);
            if (val < 0) {
                // 读取 GPIO 硬件失败视同断线故障，遵循故障安全原则立即触发急停
                estop_latched_.store(true, std::memory_order_release);
                return true;
            }
            level = val;
        }
#else
        level = simulated_gpio_level_.load(std::memory_order_acquire);
#endif

        const bool triggered = active_low_nc_ ? (level == 0) : (level != 0);
        if (triggered) {
            estop_latched_.store(true, std::memory_order_release);
        }
        return triggered;
    }

    /// 软件主动拍下急停 (线程安全，可从 SIGINT 信号处理或任意监控线程调用)
    void trigger_estop() noexcept {
        estop_latched_.store(true, std::memory_order_release);
    }

    /// 查询当前是否处于急停锁存状态
    bool is_estopped() const noexcept {
        return estop_latched_.load(std::memory_order_acquire);
    }

    /// 供单元测试与无硬件仿真环境注入虚拟 GPIO 引脚电平 (0 = 断路触发常闭急停, 1 = 正常闭合)
    void simulate_gpio_level(int level) noexcept {
        simulated_gpio_level_.store(level, std::memory_order_release);
        poll_hardware();
    }

    /// 人工确认物理蘑菇头已旋起复位后解除锁存；若物理线路仍处于断路状态则拒绝解除
    bool reset_estop() noexcept {
        estop_latched_.store(false, std::memory_order_release);
        if (poll_hardware()) {
            return false;
        }
        return true;
    }

private:
    std::string chip_name_;
    unsigned int line_offset_;
    bool active_low_nc_;
    bool hw_ready_ = false;
    std::atomic<bool> estop_latched_{false};
    std::atomic<int> simulated_gpio_level_{1};

#if defined(EMBEDDED_USE_LIBGPIOD)
    gpiod_chip* chip_ = nullptr;
    gpiod_line* line_ = nullptr;
#endif
};

}  // namespace embodied

#endif  // EMBODIED_ESTOP_MONITOR_HPP_
