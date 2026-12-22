// =============================================================================
// 《从零构建具身智能》C++17 硬实时部署引擎全模块自动化单元测试套件
// 文件路径: companion_src/deploy_cpp/tests/test_core_engine.cpp
//
// 零第三方依赖编译运行 (支持 Linux GCC/Clang、aarch64 交叉编译及 Windows MinGW g++):
//   Linux / RK3568 : g++ -std=c++17 -O2 -Wall -Wextra -Iinclude tests/test_core_engine.cpp -lpthread -o test_core_engine
//   Windows MinGW  : g++ -std=c++17 -O2 -Wall -Wextra -Iinclude tests/test_core_engine.cpp -lpthread -lws2_32 -o test_core_engine.exe
//
// 覆盖测试项:
//   1. SpscRingBuffer 多线程生产者/消费者 10,000 次并发无锁读写零丢包零乱序 + pop_latest 陈旧块丢弃验证
//   2. ConfigParser 解析 config/robot_so100.cfg 的 6 维限位数组、网络端口与反归一化参数准确性
//   3. ActionChunkInterpolator 块内时间插值边界保持、中点精度及跨块切换瞬间零阶连续无台阶跳变
//   4. SafetyGuard 喂入 180度 (3.14 rad) 异常突变时单步 2ms 斜率严格钳位 <= max_vel * 0.002，
//      软限位截断、连续过流熔断、100ms 超时看门狗触发及 EstopMonitor 常闭断路锁存
//   5. STS3215 6 轴 0x83 SyncWrite 字节帧头 0xFF 0xFF、长度、校验和及弧度<->刻度往返误差 < 0.002 rad
//   6. SocketCAN MIT 五参数 8 字节紧凑打包与解包量化往返误差校验 + 6 字节电机反馈帧编解码校验
//   7. PolicyRunner 反归一化与纯 C++17 内置双层 MLP 前向推理闭环确定性校验
// =============================================================================

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "embodied/config_parser.hpp"
#include "embodied/estop_monitor.hpp"
#include "embodied/hal_hil_udp.hpp"
#include "embodied/hal_socketcan_mit.hpp"
#include "embodied/hal_sts3215_serial.hpp"
#include "embodied/interpolator.hpp"
#include "embodied/policy_runner.hpp"
#include "embodied/safety_guard.hpp"
#include "embodied/spsc_ring_buffer.hpp"
#include "embodied/types.hpp"

namespace {

int g_failed_assertions = 0;

void check_true(bool cond, const char* expr, int line) {
    if (!cond) {
        std::cerr << "[ASSERT FAILED] Line " << line << ": " << expr << "\n";
        ++g_failed_assertions;
    }
}

void check_near(double actual, double expected, double tol, const char* msg, int line) {
    if (std::abs(actual - expected) > tol) {
        std::cerr << "[ASSERT_NEAR FAILED] Line " << line << " (" << msg
                  << "): actual=" << actual << ", expected=" << expected
                  << ", diff=" << std::abs(actual - expected) << " > tol=" << tol << "\n";
        ++g_failed_assertions;
    }
}

#define TEST_ASSERT(expr) check_true((expr), #expr, __LINE__)
#define TEST_NEAR(actual, expected, tol, msg) check_near((actual), (expected), (tol), (msg), __LINE__)

// -----------------------------------------------------------------------------
// 测试 1: SpscRingBuffer 多线程 10,000 次并发读写 + pop_latest 跳过陈旧动作块
// -----------------------------------------------------------------------------
void test_spsc_ring_buffer() {
    std::cout << "[Test 1/7] 测试 SpscRingBuffer 多线程 10,000 次并发无锁读写与 pop_latest\n";

    constexpr std::size_t kTotalItems = 10000;
    embodied::SpscRingBuffer<std::uint64_t, 64> ring;
    TEST_ASSERT(ring.empty());
    TEST_ASSERT(ring.capacity() == 64);

    std::thread producer([&]() {
        for (std::uint64_t seq = 1; seq <= kTotalItems; ++seq) {
            while (!ring.try_push(seq)) {
                std::this_thread::yield();
            }
        }
    });

    std::uint64_t expected_seq = 1;
    std::thread consumer([&]() {
        while (expected_seq <= kTotalItems) {
            std::uint64_t val = 0;
            if (ring.try_pop(val)) {
                TEST_ASSERT(val == expected_seq);
                ++expected_seq;
            } else {
                std::this_thread::yield();
            }
        }
    });

    producer.join();
    consumer.join();
    TEST_ASSERT(expected_seq == kTotalItems + 1);
    TEST_ASSERT(ring.empty());

    // 测试 pop_latest 取出最新鲜块并精确报告丢弃的陈旧块数量
    embodied::SpscRingBuffer<embodied::ActionChunk, 8> chunk_ring;
    for (std::uint64_t s = 10; s <= 14; ++s) {
        embodied::ActionChunk c{};
        c.seq_id = s;
        c.horizon = 4;
        c.actions[0][0] = static_cast<double>(s) * 0.1;
        TEST_ASSERT(chunk_ring.try_push(c));
    }
    TEST_ASSERT(chunk_ring.size_approx() == 5);

    embodied::ActionChunk latest{};
    std::size_t dropped = 0;
    TEST_ASSERT(chunk_ring.pop_latest(latest, &dropped));
    TEST_ASSERT(latest.seq_id == 14);
    TEST_ASSERT(dropped == 4);
    TEST_NEAR(latest.actions[0][0], 1.4, 1e-12, "pop_latest payload integrity");
    TEST_ASSERT(chunk_ring.empty());
}

// -----------------------------------------------------------------------------
// 测试 2: ConfigParser 解析 robot_so100.cfg 真实磁盘文件
// -----------------------------------------------------------------------------
void test_config_parser() {
    std::cout << "[Test 2/7] 测试 ConfigParser 解析 robot_so100.cfg 6 维数组与网络拓扑参数\n";

    // 自动在几个常见工作目录层级寻找 config/robot_so100.cfg
    const std::vector<std::string> candidate_paths = {
        "config/robot_so100.cfg",
        "../config/robot_so100.cfg",
        "deploy_cpp/config/robot_so100.cfg",
        "companion_src/deploy_cpp/config/robot_so100.cfg",
        "embodied_ai_from_scratch/companion_src/deploy_cpp/config/robot_so100.cfg"
    };

    embodied::ConfigParser cfg;
    bool loaded = false;
    for (const auto& p : candidate_paths) {
        std::ifstream probe(p);
        if (probe.good()) {
            loaded = cfg.load_file(p);
            break;
        }
    }
    TEST_ASSERT(loaded);

    embodied::JointArray q_min{};
    embodied::JointArray q_max{};
    embodied::JointArray max_vel{};
    TEST_ASSERT(cfg.get_joint_array("q_min", q_min));
    TEST_ASSERT(cfg.get_joint_array("q_max", q_max));
    TEST_ASSERT(cfg.get_joint_array("max_vel", max_vel));

    // 核对与 models/so100_tabletop.xml 100% 一致的 6 轴限位
    TEST_NEAR(q_min[0], -2.618, 1e-6, "q_min[0] shoulder_pan");
    TEST_NEAR(q_max[0], 2.618, 1e-6, "q_max[0] shoulder_pan");
    TEST_NEAR(q_min[1], -1.920, 1e-6, "q_min[1] shoulder_lift");
    TEST_NEAR(q_max[2], 2.356, 1e-6, "q_max[2] elbow_flex");
    TEST_NEAR(q_max[4], 3.14159, 1e-6, "q_max[4] wrist_roll");
    TEST_NEAR(q_min[5], 0.000, 1e-6, "q_min[5] gripper");
    TEST_NEAR(q_max[5], 0.026, 1e-6, "q_max[5] gripper");
    TEST_NEAR(max_vel[0], 1.200, 1e-6, "max_vel[0] = 1.2 rad/s");
    TEST_NEAR(cfg.get_double("watchdog_timeout_ms", 0.0), 100.0, 1e-6, "watchdog 100ms");

    // 核对 CONVENTIONS.md 网络 IP 与端口
    TEST_ASSERT(cfg.get_string("hil_remote_ip") == "192.168.10.1");
    TEST_ASSERT(cfg.get_string("hil_local_ip") == "192.168.10.100");
    TEST_ASSERT(cfg.get_int("hil_state_port") == 19090);
    TEST_ASSERT(cfg.get_int("hil_cmd_port") == 19091);
    TEST_ASSERT(cfg.get_int("cerebellum_chunk_port") == 19095);
}

// -----------------------------------------------------------------------------
// 测试 3: ActionChunkInterpolator 时间对齐插值边界与跨块平滑切换无跳变
// -----------------------------------------------------------------------------
void test_interpolator() {
    std::cout << "[Test 3/7] 测试 ActionChunkInterpolator 时间边界与跨块指数平滑融合零跳变\n";

    embodied::ActionChunkInterpolator interp(embodied::InterpMode::kCubicHermite, 0.040);
    const embodied::JointArray init_q = {0.0, 0.0, 0.0, 0.0, 0.0, 0.010};
    const std::int64_t t0 = 1000000000LL;  // 1.0 s
    interp.reset(init_q, t0);

    // 构造第一块线性递增轨迹: t = [1.00, 1.05, 1.10, 1.15] s, q0 = [0.0, 0.1, 0.2, 0.3]
    embodied::ActionChunk chunk1{};
    chunk1.seq_id = 1;
    chunk1.horizon = 4;
    chunk1.dt = 0.050;
    chunk1.timestamp_ns = t0;
    for (std::size_t s = 0; s < 4; ++s) {
        chunk1.actions[s] = init_q;
        chunk1.actions[s][0] = 0.10 * static_cast<double>(s);
    }
    TEST_ASSERT(interp.update_chunk(chunk1, t0));

    // 左边界之前查询: 保持首点 0.0
    embodied::JointArray sampled{};
    TEST_ASSERT(interp.sample(t0 - embodied::ms_to_ns(10.0), sampled));
    TEST_NEAR(sampled[0], 0.0, 1e-9, "left boundary clamp");

    // 块内中点 t0 + 75ms (位于 s=1(0.1) 与 s=2(0.2) 正中间): 线性/Hermite 均应精确等于 0.15
    const std::int64_t t_switch = t0 + embodied::ms_to_ns(75.0);
    TEST_ASSERT(interp.sample(t_switch, sampled));
    TEST_NEAR(sampled[0], 0.15, 1e-6, "midpoint Hermite accuracy");
    const double pos_before_switch = sampled[0];

    // 在 t_switch 时刻突然注入带有明显预测偏移 (+0.08 rad) 的新动作块 chunk2
    embodied::ActionChunk chunk2{};
    chunk2.seq_id = 2;
    chunk2.horizon = 4;
    chunk2.dt = 0.050;
    chunk2.timestamp_ns = t_switch;
    for (std::size_t s = 0; s < 4; ++s) {
        chunk2.actions[s] = init_q;
        chunk2.actions[s][0] = 0.23 + 0.05 * static_cast<double>(s);
    }
    TEST_ASSERT(interp.update_chunk(chunk2, t_switch));

    // 关键检验: 切换当拍 (t == t_switch) 输出必须与切换前最后一拍严格相等，零台阶跳变！
    embodied::JointArray at_switch{};
    TEST_ASSERT(interp.sample(t_switch, at_switch));
    TEST_NEAR(at_switch[0], pos_before_switch, 1e-9, "zero discontinuity at chunk switch");

    // 经过 2ms (一个 500Hz 周期) 后应平滑向新块过渡，无剧烈跳变
    embodied::JointArray after_2ms{};
    TEST_ASSERT(interp.sample(t_switch + embodied::ms_to_ns(2.0), after_2ms));
    TEST_ASSERT(after_2ms[0] > pos_before_switch);
    TEST_ASSERT((after_2ms[0] - pos_before_switch) < 0.010);

    // 经过 300ms (>> tau=40ms) 且超出 chunk2 右边界后，应精确收敛至 chunk2 终点 0.23 + 0.15 = 0.38
    embodied::JointArray settled{};
    TEST_ASSERT(interp.sample(t_switch + embodied::ms_to_ns(350.0), settled));
    TEST_NEAR(settled[0], 0.38, 1e-3, "cross-chunk blend convergence to new trajectory");
}

// -----------------------------------------------------------------------------
// 测试 4: SafetyGuard 180度异常突变斜率钳位、看门狗超时、过流熔断与 EstopMonitor
// -----------------------------------------------------------------------------
void test_safety_guard_and_estop() {
    std::cout << "[Test 4/7] 测试 SafetyGuard 180度突变防鞭击斜率钳位、看门狗与常闭急停\n";

    embodied::SafetyConfig scfg;
    scfg.control_dt = 0.002;           // 500Hz -> 2ms
    scfg.max_vel.fill(1.2);            // 最大允许单步增量 = 1.2 * 0.002 = 0.0024 rad
    scfg.watchdog_timeout_ms = 100.0;  // 100ms 看门狗
    scfg.fault_confirm_cycles = 5;

    embodied::SafetyGuard guard(scfg);
    embodied::JointState state{};
    state.pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.010};
    state.valid = true;

    const std::int64_t t0 = 5000000000LL;
    guard.reset(state.pos, t0);

    // 故意喂入 180 度 (3.14 rad) 的极端异常神经网络阶跃输出！
    const embodied::JointArray wild_nn_cmd = {3.14, -3.14, 3.14, -3.14, 3.14, 0.025};
    embodied::JointArray safe_cmd{};
    const embodied::ErrorCode code1 =
        guard.filter_and_check(wild_nn_cmd, state, t0 + embodied::ms_to_ns(2.0), safe_cmd);

    TEST_ASSERT(code1 == embodied::ErrorCode::kSlewRateClamped);
    const double max_allowed_step = 1.2 * 0.002;  // 0.0024 rad
    for (std::size_t j = 0; j < 5; ++j) {
        const double step_delta = std::abs(safe_cmd[j] - state.pos[j]);
        TEST_ASSERT(step_delta <= max_allowed_step + 1e-12);
        TEST_NEAR(step_delta, max_allowed_step, 1e-12, "exact slew rate clamp delta");
    }

    // 测试超过 100ms 未调用 feed_watchdog 时准确触发 kWatchdogTimeout
    const embodied::ErrorCode wd_code =
        guard.filter_and_check(state.pos, state, t0 + embodied::ms_to_ns(105.0), safe_cmd);
    TEST_ASSERT(wd_code == embodied::ErrorCode::kWatchdogTimeout);
    TEST_ASSERT(embodied::is_fatal_error(wd_code));

    // 复位故障后测试连续 5 个周期堵转过流触发 kOverCurrentFault 熔断锁存
    guard.clear_fault(state.pos, t0 + embodied::ms_to_ns(200.0));
    state.effort[1] = scfg.max_effort[1] + 2.5;  // 第 2 轴大臂堵转过流
    embodied::ErrorCode oc_code = embodied::ErrorCode::kOk;
    for (std::size_t c = 1; c <= scfg.fault_confirm_cycles; ++c) {
        const std::int64_t tc = t0 + embodied::ms_to_ns(200.0 + 2.0 * static_cast<double>(c));
        guard.feed_watchdog(tc);
        oc_code = guard.filter_and_check(state.pos, state, tc, safe_cmd);
    }
    TEST_ASSERT(oc_code == embodied::ErrorCode::kOverCurrentFault);

    // 测试常闭型 (NC) 物理急停开关低电平断路锁存
    embodied::EstopMonitor estop("gpiochip0", 15, true);
    TEST_ASSERT(estop.init_hardware());
    TEST_ASSERT(!estop.is_estopped());
    estop.simulate_gpio_level(0);  // 模拟常闭急停线缆断路 / 拍下蘑菇头 -> 低电平 0
    TEST_ASSERT(estop.is_estopped());
    // 物理线路仍处于低电平断路时，拒绝复位！
    TEST_ASSERT(!estop.reset_estop());
    TEST_ASSERT(estop.is_estopped());
    // 旋起蘑菇头恢复闭合高电平 1 后，方可成功解除锁存
    estop.simulate_gpio_level(1);
    TEST_ASSERT(estop.reset_estop());
    TEST_ASSERT(!estop.is_estopped());
}

// -----------------------------------------------------------------------------
// 测试 5: STS3215 6 轴 SyncWrite 协议帧编码校验与弧度<->步进刻度往返误差 < 0.002 rad
// -----------------------------------------------------------------------------
void test_sts3215_protocol() {
    std::cout << "[Test 5/7] 测试 STS3215 6 轴 0x83 SyncWrite 字节帧结构与弧度往返精度 (<0.002 rad)\n";

    // 全量程 [-3.10, +3.10] rad 密集扫描弧度 <-> 0~4095 步进刻度往返量化误差
    for (double q = -3.10; q <= 3.10; q += 0.037) {
        const std::uint16_t tick = embodied::Sts3215Protocol::rad_to_tick(q, 2048, 1);
        TEST_ASSERT(tick <= 4095);
        const double q_back = embodied::Sts3215Protocol::tick_to_rad(tick, 2048, 1);
        TEST_ASSERT(std::abs(q_back - q) < 0.002);

        // 反向安装极性 (polarity = -1) 同样精确满足 < 0.002 rad
        const std::uint16_t tick_inv = embodied::Sts3215Protocol::rad_to_tick(q, 2048, -1);
        const double q_inv_back = embodied::Sts3215Protocol::tick_to_rad(tick_inv, 2048, -1);
        TEST_ASSERT(std::abs(q_inv_back - q) < 0.002);
    }

    // 校验 6 轴 SyncWrite (0x83) 50 字节定长报文头、广播 ID、Length 与 Checksum
    const std::array<std::uint8_t, embodied::kNumJoints> ids = {1, 2, 3, 4, 5, 6};
    const std::array<std::uint16_t, embodied::kNumJoints> ticks = {
        2048, 1800, 2400, 2048, 1024, 2600};
    const auto frame = embodied::Sts3215Protocol::encode_sync_write_pos(ids, ticks, 2000, 0);

    TEST_ASSERT(frame.size() == 50);
    TEST_ASSERT(frame[0] == 0xFF);
    TEST_ASSERT(frame[1] == 0xFF);
    TEST_ASSERT(frame[2] == 0xFE);  // 广播 ID
    TEST_ASSERT(frame[3] == 46);    // Length = 50 - 4 = 46
    TEST_ASSERT(frame[4] == 0x83);  // SyncWrite 指令码
    TEST_ASSERT(frame[5] == 0x2A);  // 目标位置起始寄存器 42
    TEST_ASSERT(frame[6] == 6);     // 每轴写入 6 字节
    TEST_ASSERT(embodied::Sts3215Protocol::verify_frame(frame.data(), frame.size()));

    // 故意篡改 1 个比特后校验和必须立刻识别出帧损坏
    auto corrupted = frame;
    corrupted[15] ^= 0x01;
    TEST_ASSERT(!embodied::Sts3215Protocol::verify_frame(corrupted.data(), corrupted.size()));

    // 校验广播卸力帧与单轴读位置帧
    const auto torque_off = embodied::Sts3215Protocol::encode_torque_enable(0xFE, false);
    TEST_ASSERT(embodied::Sts3215Protocol::verify_frame(torque_off.data(), torque_off.size()));
    TEST_ASSERT(torque_off[6] == 0x00);

    const auto read_req = embodied::Sts3215Protocol::encode_read_pos(3, 6);
    TEST_ASSERT(embodied::Sts3215Protocol::verify_frame(read_req.data(), read_req.size()));
}

// -----------------------------------------------------------------------------
// 测试 6: SocketCAN MIT 五参数紧凑 8 字节打包与解包量化往返误差校验
// -----------------------------------------------------------------------------
void test_socketcan_mit_codec() {
    std::cout << "[Test 6/7] 测试 CAN MIT 五参数 8 字节紧凑位域打包与解包量化往返精度\n";

    const embodied::MitMotorLimits lim{};
    embodied::MitCommandValues orig{};
    orig.p_des = -1.356;   // rad (16-bit 量化步长 = 25.0 / 65535 = 0.000381 rad)
    orig.v_des = 3.25;     // rad/s (12-bit 量化步长 = 90.0 / 4095 = 0.02198 rad/s)
    orig.kp = 65.0;        // N·m/rad (12-bit 量化步长 = 500.0 / 4095 = 0.1221)
    orig.kd = 1.85;        // N·m·s/rad (12-bit 量化步长 = 5.0 / 4095 = 0.00122)
    orig.t_ff = -2.40;     // N·m (12-bit 量化步长 = 36.0 / 4095 = 0.00879 N·m)

    const std::array<std::uint8_t, 8> can_bytes = embodied::MitCanCodec::pack_command(orig, lim);
    const embodied::MitCommandValues unpacked =
        embodied::MitCanCodec::unpack_command(can_bytes, lim);

    TEST_NEAR(unpacked.p_des, orig.p_des, 0.0005, "MIT 16-bit p_des roundtrip");
    TEST_NEAR(unpacked.v_des, orig.v_des, 0.025, "MIT 12-bit v_des roundtrip");
    TEST_NEAR(unpacked.kp, orig.kp, 0.15, "MIT 12-bit kp roundtrip");
    TEST_NEAR(unpacked.kd, orig.kd, 0.002, "MIT 12-bit kd roundtrip");
    TEST_NEAR(unpacked.t_ff, orig.t_ff, 0.010, "MIT 12-bit t_ff roundtrip");

    // 校验电机 6 字节状态反馈帧往返编解码
    embodied::MitFeedbackValues fb_in{};
    fb_in.motor_id = 4;
    fb_in.pos = 0.7854;
    fb_in.vel = -1.12;
    fb_in.torque = 1.65;
    const auto fb_bytes = embodied::MitCanCodec::pack_feedback(fb_in, lim);
    const auto fb_out = embodied::MitCanCodec::unpack_feedback(fb_bytes.data(), lim);

    TEST_ASSERT(fb_out.motor_id == 4);
    TEST_NEAR(fb_out.pos, fb_in.pos, 0.0005, "MIT feedback pos");
    TEST_NEAR(fb_out.vel, fb_in.vel, 0.025, "MIT feedback vel");
    TEST_NEAR(fb_out.torque, fb_in.torque, 0.010, "MIT feedback torque");
}

// -----------------------------------------------------------------------------
// 测试 7: PolicyRunner 反归一化与内置双层 MLP 前向闭环推理验证
// -----------------------------------------------------------------------------
void test_policy_runner() {
    std::cout << "[Test 7/7] 测试 PolicyRunner 动作反归一化与内置 C++17 双层 MLP 前向推理\n";

    embodied::PolicyRunnerConfig pcfg;
    pcfg.chunk_horizon = 16;
    pcfg.action_mean = {0.1, -0.2, 0.3, -0.1, 0.0, 0.013};
    pcfg.action_std = {0.5, 0.4, 0.6, 0.5, 1.0, 0.010};

    embodied::PolicyRunner runner(pcfg);
    TEST_ASSERT(runner.init());

    const embodied::JointArray norm_one = {1.0, -1.0, 0.5, 0.0, -0.5, 1.0};
    const embodied::JointArray phys = runner.unnormalize_action(norm_one);
    TEST_NEAR(phys[0], 0.6, 1e-9, "unnormalize j0");
    TEST_NEAR(phys[1], -0.6, 1e-9, "unnormalize j1");
    TEST_NEAR(phys[2], 0.6, 1e-9, "unnormalize j2");
    TEST_NEAR(phys[5], 0.023, 1e-9, "unnormalize gripper");

    embodied::JointState st{};
    st.pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.013};
    st.valid = true;

    embodied::ActionChunk chunk{};
    TEST_ASSERT(runner.infer(st, chunk));
    TEST_ASSERT(chunk.horizon == 16);
    TEST_ASSERT(chunk.seq_id == 1);
    for (std::size_t s = 0; s < chunk.horizon; ++s) {
        for (std::size_t j = 0; j < embodied::kNumJoints; ++j) {
            TEST_ASSERT(std::isfinite(chunk.actions[s][j]));
        }
    }
}

}  // namespace

int main() {
    std::cout << "====================================================================\n"
              << "  《从零构建具身智能》C++17 硬实时部署引擎核心单元测试套件\n"
              << "====================================================================\n";

    test_spsc_ring_buffer();
    test_config_parser();
    test_interpolator();
    test_safety_guard_and_estop();
    test_sts3215_protocol();
    test_socketcan_mit_codec();
    test_policy_runner();

    if (g_failed_assertions != 0) {
        std::cerr << "\n[TESTS FAILED] 共有 " << g_failed_assertions << " 项断言未通过！\n";
        return 1;
    }

    std::cout << "\n[ALL C++17 CORE ENGINE TESTS PASSED]\n";
    return 0;
}
