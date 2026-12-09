// =============================================================================
// 《从零构建具身智能》第 16.8 节：ROS 2 Jazzy 进程级旁路可视化与指令桥接节点
// 文件路径: companion_src/deploy_cpp/ros2_wrapper/src/embodied_ros2_bridge.cpp
//
// 核心工程设计原则:
//   1. 硬实时隔离: 500Hz 控制内核绝不直接链接庞大且含动态内存分配/DDS 发现抖动的 rclcpp！
//      本节点作为普通 SCHED_OTHER 独立旁路进程运行，通过本地回环非阻塞 UDP 与 C++17 控制核通信。
//   2. 状态上行发布 (50Hz):
//      - 从本地 UDP 端口 (默认 127.0.0.1:19096) 读取 HilUdpStatePacket 实时关节状态；
//      - 发布 sensor_msgs::msg::JointState (/so100/joint_states) 供 Foxglove Studio / RViz2 渲染；
//      - 计算 SO-100 末端工具中心点 (TCP) 位姿并发布 geometry_msgs::msg::PoseStamped (/so100/tcp_pose)。
//   3. 四元数边界显式转换铁律 (严格遵循 CONVENTIONS.md 第四节第 2 条):
//      全书内部四元数统一锁定为标量在前 q_internal = (w, x, y, z)，而 ROS 2 geometry_msgs::msg::Quaternion
//      采用 (x, y, z, w) 成员布局，仅在本文件边界处通过 to_ros2_quaternion() 显式拆解赋值！
//   4. 高层目标下行转发:
//      订阅 /so100/joint_command (sensor_msgs::msg::JointState) 或 /so100/action_chunk
//      (std_msgs::msg::Float64MultiArray)，封装为 ActionChunkUdpPacket 发送至 UDP 19095 交由小脑平滑执行。
// =============================================================================

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "embodied/hal_hil_udp.hpp"
#include "embodied/types.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace embodied_ros2 {

/// 本书内部标量在前单位四元数 (w, x, y, z)
struct ScalarFirstQuat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/// 显式边界转换: 内部 (w, x, y, z) -> ROS 2 geometry_msgs::msg::Quaternion (x, y, z, w)
inline geometry_msgs::msg::Quaternion to_ros2_quaternion(const ScalarFirstQuat& q_wxyz) {
    geometry_msgs::msg::Quaternion ros_q;
    ros_q.x = q_wxyz.x;
    ros_q.y = q_wxyz.y;
    ros_q.z = q_wxyz.z;
    ros_q.w = q_wxyz.w;
    return ros_q;
}

/// 两个标量在前四元数 Hamilton 乘法: q1 * q2
inline ScalarFirstQuat quat_multiply_wxyz(const ScalarFirstQuat& a,
                                          const ScalarFirstQuat& b) noexcept {
    ScalarFirstQuat out;
    out.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    out.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    out.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    out.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return out;
}

/// 根据 models/so100_tabletop.xml 的精确几何链计算 SO-100 末端 TCP 位姿 (位置 m + 内部四元数 w,x,y,z)
/// 零位几何链: base(0.060) + shoulder_offset(0.045) + L1(0.120) + L2(0.120) + L3(0.045) + L4(0.060) = 0.450 m
inline void compute_so100_tcp_fk(const embodied::JointArray& q,
                                 std::array<double, 3>& out_xyz,
                                 ScalarFirstQuat& out_quat_wxyz) noexcept {
    constexpr double kZShoulder = 0.105;  // 0.060 + 0.045
    constexpr double kL1 = 0.120;
    constexpr double kL2 = 0.120;
    constexpr double kLWristToTcp = 0.105;  // 0.045 + 0.060

    const double q1 = q[0];                  // 绕 +Z 旋转 (shoulder_pan)
    const double pitch2 = q[1];              // 绕 +Y 俯仰 (shoulder_lift)
    const double pitch23 = q[1] + q[2];      // 大臂+小臂累积俯仰
    const double pitch234 = pitch23 + q[3];  // 腕部累积俯仰
    const double q5 = q[4];                  // 末端绕自身 +Z 滚转 (wrist_roll)

    // 在肩部旋转平面内的前向半径 r 与高度 z (零位 pitch=0 时竖直向上: r=0, z=0.450)
    const double planar_r = kL1 * std::sin(pitch2) +
                            kL2 * std::sin(pitch23) +
                            kLWristToTcp * std::sin(pitch234);
    const double height_z = kZShoulder +
                            kL1 * std::cos(pitch2) +
                            kL2 * std::cos(pitch23) +
                            kLWristToTcp * std::cos(pitch234);

    out_xyz[0] = planar_r * std::cos(q1);
    out_xyz[1] = planar_r * std::sin(q1);
    out_xyz[2] = height_z;

    // 组合姿态四元数: Rz(q1) * Ry(pitch234) * Rz(q5)，全程严格按 (w, x, y, z) 运算
    const ScalarFirstQuat q_rz1{std::cos(0.5 * q1), 0.0, 0.0, std::sin(0.5 * q1)};
    const ScalarFirstQuat q_ry{std::cos(0.5 * pitch234), 0.0, std::sin(0.5 * pitch234), 0.0};
    const ScalarFirstQuat q_rz5{std::cos(0.5 * q5), 0.0, 0.0, std::sin(0.5 * q5)};
    out_quat_wxyz = quat_multiply_wxyz(quat_multiply_wxyz(q_rz1, q_ry), q_rz5);
}

class EmbodiedRos2Bridge final : public rclcpp::Node {
public:
    EmbodiedRos2Bridge() : Node("embodied_ros2_bridge") {
        this->declare_parameter<std::string>("cerebellum_ip", "127.0.0.1");
        this->declare_parameter<int>("cerebellum_chunk_port", 19095);
        this->declare_parameter<int>("telemetry_listen_port", 19096);
        this->declare_parameter<double>("publish_rate_hz", 50.0);

        cerebellum_ip_ = this->get_parameter("cerebellum_ip").as_string();
        chunk_port_ = static_cast<std::uint16_t>(
            this->get_parameter("cerebellum_chunk_port").as_int());
        telemetry_port_ = static_cast<std::uint16_t>(
            this->get_parameter("telemetry_listen_port").as_int());
        const double rate_hz =
            std::max(1.0, this->get_parameter("publish_rate_hz").as_double());

        init_udp_sockets();

        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/so100/joint_states", 10);
        tcp_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/so100/tcp_pose", 10);

        joint_cmd_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/so100/joint_command", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                this->on_joint_command(msg);
            });

        chunk_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/so100/action_chunk", 10,
            [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                this->on_action_chunk(msg);
            });

        const auto period_ns = std::chrono::nanoseconds(
            static_cast<std::int64_t>(1e9 / rate_hz));
        timer_ = this->create_wall_timer(period_ns, [this]() { this->on_timer_tick(); });

        RCLCPP_INFO(this->get_logger(),
                    "Embodied ROS 2 Jazzy 旁路节点已启动 | 状态监听 UDP:%u -> 动作块转发 %s:%u",
                    telemetry_port_, cerebellum_ip_.c_str(), chunk_port_);
    }

    ~EmbodiedRos2Bridge() override {
        if (rx_sock_ >= 0) {
            ::close(rx_sock_);
        }
        if (tx_sock_ >= 0) {
            ::close(tx_sock_);
        }
    }

private:
    void init_udp_sockets() {
        rx_sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        tx_sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (rx_sock_ < 0 || tx_sock_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "创建本地旁路 UDP 套接字失败！");
            return;
        }

        int reuse = 1;
        (void)::setsockopt(rx_sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        const int fl = ::fcntl(rx_sock_, F_GETFL, 0);
        if (fl >= 0) {
            (void)::fcntl(rx_sock_, F_SETFL, fl | O_NONBLOCK);
        }

        struct sockaddr_in bind_addr {};
        bind_addr.sin_family = AF_INET;
        bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        bind_addr.sin_port = htons(telemetry_port_);
        if (::bind(rx_sock_, reinterpret_cast<struct sockaddr*>(&bind_addr),
                   sizeof(bind_addr)) != 0) {
            RCLCPP_WARN(this->get_logger(), "绑定遥测端口 %u 失败，将以仅下发模式运行", telemetry_port_);
        }

        std::memset(&cerebellum_addr_, 0, sizeof(cerebellum_addr_));
        cerebellum_addr_.sin_family = AF_INET;
        cerebellum_addr_.sin_port = htons(chunk_port_);
        (void)::inet_pton(AF_INET, cerebellum_ip_.c_str(), &cerebellum_addr_.sin_addr);
    }

    void poll_latest_state() {
        if (rx_sock_ < 0) {
            return;
        }
        embodied::HilUdpStatePacket pkt{};
        for (;;) {
            const ssize_t n = ::recvfrom(rx_sock_, &pkt, sizeof(pkt), 0, nullptr, nullptr);
            if (n < static_cast<ssize_t>(sizeof(pkt))) {
                break;
            }
            if (pkt.magic == embodied::HilUdpStatePacket::kMagic) {
                for (std::size_t j = 0; j < embodied::kNumJoints; ++j) {
                    latest_state_.pos[j] = pkt.pos[j];
                    latest_state_.vel[j] = pkt.vel[j];
                    latest_state_.effort[j] = pkt.effort[j];
                }
                latest_state_.valid = true;
            }
        }
    }

    void on_timer_tick() {
        poll_latest_state();

        const rclcpp::Time stamp = this->get_clock()->now();

        // 1. 发布与 models/so100_tabletop.xml 关节命名 100% 对齐的 JointState
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = stamp;
        js_msg.header.frame_id = "base_link";
        js_msg.name = {
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
            "gripper_left"
        };
        js_msg.position.assign(latest_state_.pos.begin(), latest_state_.pos.end());
        js_msg.velocity.assign(latest_state_.vel.begin(), latest_state_.vel.end());
        js_msg.effort.assign(latest_state_.effort.begin(), latest_state_.effort.end());
        joint_pub_->publish(js_msg);

        // 2. 计算末端 TCP 位姿并显式转换 (w,x,y,z) -> ROS 2 Quaternion (x,y,z,w)
        std::array<double, 3> tcp_xyz{};
        ScalarFirstQuat tcp_quat_wxyz{};
        compute_so100_tcp_fk(latest_state_.pos, tcp_xyz, tcp_quat_wxyz);

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = stamp;
        pose_msg.header.frame_id = "base_link";
        pose_msg.pose.position.x = tcp_xyz[0];
        pose_msg.pose.position.y = tcp_xyz[1];
        pose_msg.pose.position.z = tcp_xyz[2];
        pose_msg.pose.orientation = to_ros2_quaternion(tcp_quat_wxyz);
        tcp_pose_pub_->publish(pose_msg);
    }

    void on_joint_command(const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < embodied::kNumJoints || tx_sock_ < 0) {
            return;
        }
        embodied::ActionChunkUdpPacket pkt{};
        pkt.magic = embodied::ActionChunkUdpPacket::kMagic;
        pkt.horizon = 2;
        pkt.seq_id = ++tx_seq_;
        pkt.timestamp_ns = embodied::monotonic_time_ns();
        pkt.dt = 1.0 / 30.0;
        for (std::size_t j = 0; j < embodied::kNumJoints; ++j) {
            pkt.actions[0][j] = msg->position[j];
            pkt.actions[1][j] = msg->position[j];
        }
        (void)::sendto(tx_sock_, &pkt, sizeof(pkt), 0,
                       reinterpret_cast<const struct sockaddr*>(&cerebellum_addr_),
                       sizeof(cerebellum_addr_));
    }

    void on_action_chunk(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (tx_sock_ < 0 || msg->data.size() < embodied::kNumJoints) {
            return;
        }
        const std::size_t steps = std::min<std::size_t>(
            msg->data.size() / embodied::kNumJoints, embodied::kMaxChunkHorizon);

        embodied::ActionChunkUdpPacket pkt{};
        pkt.magic = embodied::ActionChunkUdpPacket::kMagic;
        pkt.horizon = static_cast<std::uint32_t>(steps);
        pkt.seq_id = ++tx_seq_;
        pkt.timestamp_ns = embodied::monotonic_time_ns();
        pkt.dt = 1.0 / 30.0;
        for (std::size_t s = 0; s < steps; ++s) {
            for (std::size_t j = 0; j < embodied::kNumJoints; ++j) {
                pkt.actions[s][j] = msg->data[s * embodied::kNumJoints + j];
            }
        }
        (void)::sendto(tx_sock_, &pkt, sizeof(pkt), 0,
                       reinterpret_cast<const struct sockaddr*>(&cerebellum_addr_),
                       sizeof(cerebellum_addr_));
    }

    std::string cerebellum_ip_;
    std::uint16_t chunk_port_ = 19095;
    std::uint16_t telemetry_port_ = 19096;
    int rx_sock_ = -1;
    int tx_sock_ = -1;
    struct sockaddr_in cerebellum_addr_ {};
    std::uint64_t tx_seq_ = 0;
    embodied::JointState latest_state_{};

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr chunk_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace embodied_ros2

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<embodied_ros2::EmbodiedRos2Bridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
