// =============================================================================
// 《从零构建具身智能》C++17 硬实时部署引擎 —— 核心数据类型与物理量纲基准
// 文件路径: companion_src/deploy_cpp/include/embodied/types.hpp
//
// 量纲铁律 (严格对齐 CONVENTIONS.md 与 models/so100_tabletop.xml):
//   - 关节角度/位置: 弧度 (rad), 第 6 轴夹爪行程为米 (m, 0.0 ~ 0.026) 或等效弧度
//   - 关节角速度  : 弧度/秒 (rad/s)
//   - 负载/力矩   : 牛·米 (N·m) 或电机相电流安培 (A)
//   - 单调时间戳  : 纳秒 (int64_t, 单调递增无系统校时跳变)
// =============================================================================

#ifndef EMBODIED_TYPES_HPP_
#define EMBODIED_TYPES_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace embodied {

/// SO-100 机械臂总受控自由度数 (5 旋转关节 + 1 夹爪 = 6)
inline constexpr std::size_t kNumJoints = 6;

/// 动作块 (Action Chunk) 单次预测的最大时间步上限 H_max
inline constexpr std::size_t kMaxChunkHorizon = 64;

/// 处理器一级缓存行字节对齐尺寸 (防止多核伪共享 False Sharing)
inline constexpr std::size_t kCacheLineBytes = 64;

/// 6 维关节物理量定长栈数组 (零堆内存分配)
using JointArray = std::array<double, kNumJoints>;

/// 获取当前系统单调时钟纳秒时间戳 (绝不受 NTP 校时回拨影响)
inline std::int64_t monotonic_time_ns() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

/// 将秒转换为纳秒
inline constexpr std::int64_t sec_to_ns(double sec) noexcept {
    return static_cast<std::int64_t>(sec * 1e9);
}

/// 将毫秒转换为纳秒
inline constexpr std::int64_t ms_to_ns(double ms) noexcept {
    return static_cast<std::int64_t>(ms * 1e6);
}

/// 实时控制环与硬件层的错误/状态枚举码
enum class ErrorCode : std::uint32_t {
    kOk = 0,                  // 正常闭环运行
    kSoftLimitClamped = 1,    // 触发软限位钳位 (非致命警告，已安全截断)
    kSlewRateClamped = 2,     // 触发单步最大角速度斜率限制 (非致命警告，已抑制突变)
    kWatchdogTimeout = 3,     // 上游策略/网络动作块超时断流 (致命保护：制动卸力)
    kOverCurrentFault = 4,    // 连续多周期过流堵转熔断 (致命保护：立即卸力)
    kTrackingErrorFault = 5,  // 连续多周期跟随误差超限熔断 (致命保护：碰撞/卡死卸力)
    kEmergencyStop = 6,       // 物理常闭 (NC) 急停开关断路或软急停触发 (最高优先级卸力)
    kHardwareIoError = 7,     // 底层串口 / SocketCAN / UDP 通信故障
    kInvalidConfig = 8        // 配置文件参数非法
};

/// 判断给定状态码是否属于需要立即切断力矩的致命故障
inline constexpr bool is_fatal_error(ErrorCode code) noexcept {
    return code == ErrorCode::kWatchdogTimeout ||
           code == ErrorCode::kOverCurrentFault ||
           code == ErrorCode::kTrackingErrorFault ||
           code == ErrorCode::kEmergencyStop ||
           code == ErrorCode::kHardwareIoError;
}

/// 错误枚举码转可读中文/英文标识字符串
inline const char* error_code_to_string(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::kOk:
            return "OK";
        case ErrorCode::kSoftLimitClamped:
            return "SOFT_LIMIT_CLAMPED";
        case ErrorCode::kSlewRateClamped:
            return "SLEW_RATE_CLAMPED";
        case ErrorCode::kWatchdogTimeout:
            return "WATCHDOG_TIMEOUT";
        case ErrorCode::kOverCurrentFault:
            return "OVER_CURRENT_FAULT";
        case ErrorCode::kTrackingErrorFault:
            return "TRACKING_ERROR_FAULT";
        case ErrorCode::kEmergencyStop:
            return "EMERGENCY_STOP";
        case ErrorCode::kHardwareIoError:
            return "HARDWARE_IO_ERROR";
        case ErrorCode::kInvalidConfig:
            return "INVALID_CONFIG";
        default:
            return "UNKNOWN_ERROR";
    }
}

/// 机械臂本体实时反馈状态帧
struct JointState {
    JointArray pos{};               // 当前 6 轴关节角位置 (rad, 夹爪 m/rad)
    JointArray vel{};               // 当前 6 轴关节角速度 (rad/s)
    JointArray effort{};            // 当前 6 轴负载电流/估计力矩 (A 或 N·m)
    std::int64_t timestamp_ns = 0;  // 状态采样单调时间戳 (ns)
    bool valid = false;             // 首帧状态是否已成功就绪
};

/// 策略推理环 (10~30Hz) 或上位机大脑下发的未来 H 步连续动作块 (Action Chunk)
struct ActionChunk {
    std::size_t horizon = 0;                        // 实际有效步数 H (1 <= H <= 64)
    double dt = 1.0 / 30.0;                         // 动作块相邻步时间间隔 (s)
    std::uint64_t seq_id = 0;                       // 单调递增动作块序号 (防网络乱序/重放)
    std::int64_t timestamp_ns = 0;                  // 动作块生成/接收时的本地单调时间戳 (ns)
    std::array<JointArray, kMaxChunkHorizon> actions{};  // 未来 H 步目标关节位置序列
};

/// 500Hz 硬实时控制环经插值与安全护栏审查后输出至 HAL 的单步控制指令
struct ControlCommand {
    JointArray pos_des{};           // 审查后安全的目标关节位置 (rad)
    JointArray vel_des{};           // 目标前馈角速度 (rad/s)
    JointArray torque_ff{};         // 前馈补偿力矩 (N·m)
    std::int64_t timestamp_ns = 0;  // 指令下发时间戳 (ns)
    std::uint64_t seq_id = 0;       // 所属上游动作块序号
    ErrorCode status = ErrorCode::kOk;
};

}  // namespace embodied

#endif  // EMBODIED_TYPES_HPP_
