// =============================================================================
// 《从零构建具身智能》统一硬件抽象层纯虚接口 (IHardwareBackend)
// 文件路径: companion_src/deploy_cpp/include/embodied/hal_interface.hpp
//
// 架构职责:
//   将上层 500Hz 控制内核 (插值器 + SafetyGuard + EstopMonitor) 与底层机电通信总线彻底解耦。
//   同一套实时控制核心无需修改一行算法代码，即可无缝切换三种物理/仿真后端:
//     1. Sts3215SerialBackend : 飞特 STS3215 1Mbps 半双工 TTL 串口总线舵机 (SO-100 真机)
//     2. SocketCanMitBackend  : 工业准直驱关节电机 1Mbps CAN 总线 MIT 五参数混控驱动
//     3. HilUdpBackend        : 千兆以太网 UDP 硬件在环 (RK3568 <-> Y7000 MuJoCo 物理仿真)
// =============================================================================

#ifndef EMBODIED_HAL_INTERFACE_HPP_
#define EMBODIED_HAL_INTERFACE_HPP_

#include "embodied/types.hpp"

namespace embodied {

class IHardwareBackend {
public:
    virtual ~IHardwareBackend() = default;

    /// 打开通信端口/套接字并完成电机总线初始化
    virtual bool open() = 0;

    /// 读取当前 6 轴关节位置、角速度、电流/力矩与单调采样时间戳
    virtual bool read_state(JointState& out_state) = 0;

    /// 下发经 SafetyGuard 审查后的 6 轴目标关节位置指令 (单位: rad)
    virtual bool write_command(const JointArray& pos_des) = 0;

    /// 紧急卸力：立即向所有关节发送关闭力矩输出指令 (失能电机驱动桥，机械臂进入自由柔顺态)
    virtual bool disable_torque() = 0;

    /// 安全关闭底层文件描述符或网络套接字
    virtual void close() = 0;

    /// 返回当前硬件后端可读名称 (供实时遥测与故障日志打印)
    virtual const char* backend_name() const noexcept = 0;
};

}  // namespace embodied

#endif  // EMBODIED_HAL_INTERFACE_HPP_
