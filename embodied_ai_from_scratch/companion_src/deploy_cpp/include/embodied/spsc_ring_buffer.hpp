// =============================================================================
// 《从零构建具身智能》C++17 零锁单生产者单消费者环形缓冲区 (SPSC Lock-Free Ring Buffer)
// 文件路径: companion_src/deploy_cpp/include/embodied/spsc_ring_buffer.hpp
//
// 设计要点:
//   1. 彻底消除 std::mutex 在 30Hz 推理线程 (SCHED_OTHER) 与 500Hz 硬实时控制线程
//      (SCHED_FIFO) 之间引起的优先级反转 (Priority Inversion) 与内核态上下文切换。
//   2. 写索引 write_idx_ 与读索引 read_idx_ 各自独占 64 字节缓存行 (alignas(64))，
//      并在两侧保存对端索引的本地影子缓存，避免 ARM64 Cortex-A55 多核缓存一致性风暴
//      (False Sharing 伪共享)。
//   3. 严格配对使用 std::memory_order_release (写入数据后发布索引) 与
//      std::memory_order_acquire (读取索引后消费数据)，确保 ARM64 弱内存序架构下
//      的数据可见性零撕裂。
// =============================================================================

#ifndef EMBODIED_SPSC_RING_BUFFER_HPP_
#define EMBODIED_SPSC_RING_BUFFER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

#include "embodied/types.hpp"

namespace embodied {

template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 1, "SpscRingBuffer Capacity must be at least 1");
    static_assert(std::is_default_constructible_v<T>,
                  "SpscRingBuffer element T must be default constructible");
    static_assert(std::is_copy_assignable_v<T>,
                  "SpscRingBuffer element T must be copy assignable");

public:
    // 内部槽位数比可用容量多 1，以区分空队列 (head == tail) 与满队列 (next(tail) == head)
    static constexpr std::size_t kSlotCount = Capacity + 1;

    SpscRingBuffer() noexcept = default;
    ~SpscRingBuffer() = default;

    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    /// 返回队列最大可容纳元素数量
    static constexpr std::size_t capacity() noexcept {
        return Capacity;
    }

    /// [仅生产者线程调用] 非阻塞推入一个元素；若队列已满则立即返回 false
    bool try_push(const T& item) noexcept(std::is_nothrow_copy_assignable_v<T>) {
        const std::size_t current_write = write_idx_.load(std::memory_order_relaxed);
        const std::size_t next_write = increment(current_write);

        if (next_write == cached_read_idx_) {
            cached_read_idx_ = read_idx_.load(std::memory_order_acquire);
            if (next_write == cached_read_idx_) {
                return false;  // 队列真实已满
            }
        }

        slots_[current_write] = item;
        // release 语义确保对 slots_[current_write] 的写入在索引更新对消费者可见之前全部完成
        write_idx_.store(next_write, std::memory_order_release);
        return true;
    }

    /// [仅消费者线程调用] 非阻塞按 FIFO 顺序弹出最早的一个元素；若队列为空返回 false
    bool try_pop(T& out_item) noexcept(std::is_nothrow_copy_assignable_v<T>) {
        const std::size_t current_read = read_idx_.load(std::memory_order_relaxed);

        if (current_read == cached_write_idx_) {
            cached_write_idx_ = write_idx_.load(std::memory_order_acquire);
            if (current_read == cached_write_idx_) {
                return false;  // 队列真实为空
            }
        }

        out_item = slots_[current_read];
        const std::size_t next_read = increment(current_read);
        // release 语义确保数据拷贝完毕后才向生产者释放槽位
        read_idx_.store(next_read, std::memory_order_release);
        return true;
    }

    /// [仅消费者线程调用] 弹出队列中最新鲜的最后一个元素，自动丢弃所有排在前面的陈旧动作块！
    /// 返回值: 若队列中至少有 1 个新元素则写入 out_latest 并返回 true；若为空则返回 false。
    /// 可选参数 dropped_count: 输出本次因过期而被直接跳过的陈旧元素个数。
    bool pop_latest(T& out_latest, std::size_t* dropped_count = nullptr) noexcept(
        std::is_nothrow_copy_assignable_v<T>) {
        std::size_t current_read = read_idx_.load(std::memory_order_relaxed);
        // 直接使用 acquire 拉取生产者最新发布到的写指针
        const std::size_t latest_write = write_idx_.load(std::memory_order_acquire);
        cached_write_idx_ = latest_write;

        if (current_read == latest_write) {
            if (dropped_count != nullptr) {
                *dropped_count = 0;
            }
            return false;
        }

        // 计算 latest_write 的前一个槽位 (即最新写入的元素所在位置)
        const std::size_t latest_slot =
            (latest_write == 0) ? (kSlotCount - 1) : (latest_write - 1);

        std::size_t skipped = 0;
        while (current_read != latest_slot) {
            current_read = increment(current_read);
            ++skipped;
        }

        out_latest = slots_[latest_slot];
        read_idx_.store(latest_write, std::memory_order_release);

        if (dropped_count != nullptr) {
            *dropped_count = skipped;
        }
        return true;
    }

    /// 返回当前近似可读元素个数 (无锁观察快照)
    std::size_t size_approx() const noexcept {
        const std::size_t w = write_idx_.load(std::memory_order_acquire);
        const std::size_t r = read_idx_.load(std::memory_order_acquire);
        return (w >= r) ? (w - r) : (kSlotCount - r + w);
    }

    /// 判断队列此刻是否为空
    bool empty() const noexcept {
        return write_idx_.load(std::memory_order_acquire) ==
               read_idx_.load(std::memory_order_acquire);
    }

private:
    static constexpr std::size_t increment(std::size_t idx) noexcept {
        return (idx + 1 == kSlotCount) ? 0 : (idx + 1);
    }

    // 生产者独占缓存行: 写指针 + 读指针本地影子缓存
    alignas(kCacheLineBytes) std::atomic<std::size_t> write_idx_{0};
    std::size_t cached_read_idx_{0};

    // 消费者独占缓存行: 读指针 + 写指针本地影子缓存
    alignas(kCacheLineBytes) std::atomic<std::size_t> read_idx_{0};
    std::size_t cached_write_idx_{0};

    // 数据存储区独立缓存行对齐，彻底隔离索引原子变量与载荷数组
    alignas(kCacheLineBytes) std::array<T, kSlotCount> slots_{};
};

}  // namespace embodied

#endif  // EMBODIED_SPSC_RING_BUFFER_HPP_
