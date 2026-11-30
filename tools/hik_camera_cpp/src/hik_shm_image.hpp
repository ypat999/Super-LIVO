#pragma once
// ============================================================================
// 相机图像共享内存通道（POSIX shm，单生产者 / 单消费者）
// ----------------------------------------------------------------------------
// 背景：1280x1024x3 的 bgr8 大图（约 3.9 MB）走 DDS 在 CPU 饱和时会被可靠
// 传输反压，实测只能到 8 fps 左右。这里改用 /dev/shm 的环形槽位传大图，DDS
// 上不再跑任何图像数据；消费端按序号轮询最新帧，慢消费时自然丢弃旧帧。
//
// 布局（全部 4096 对齐，两个进程用同一套纯布局常量重算，无需共享库）：
//   [ Header | pad 至 4096 | Slot0 | Slot1 | ... ]
//   每个 Slot = [ SlotHeader(64B 对齐) | 图像数据(max_image_bytes) ]，整体 4096 对齐。
//
// 并发协议：环形槽 + 每槽 seqlock
//   生产者：seq←写中(奇数); 写数据; seq←稳定(偶数) ; 发布 latest_*。
//   消费者：读 write_seq 判断是否有新帧；读槽 seq，跳过写中/被覆盖的帧。
// 因大图拷贝约 2 ms，而帧间隔 40~100 ms，8 个槽足以避免覆盖；seqlock 兜底。
// ============================================================================

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace hik_shm {

// "SLVC"：Super-LIVO Camera。
constexpr uint32_t kMagic = 0x534C5643u;
constexpr uint32_t kVersion = 1;

// 编码枚举（自描述，不依赖 sensor_msgs）。
enum Encoding : uint32_t {
  kBgr8 = 0,
  kGray8 = 1,
};

// 默认值：按 1280x1024 bgr8 预留；实际尺寸由每帧 SlotHeader 携带。
constexpr uint64_t kDefaultMaxImageBytes = 1280ull * 1024ull * 3ull;
constexpr uint32_t kDefaultSlots = 8;

inline uint64_t alignUp(uint64_t v, uint64_t a) {
  return (v + a - 1u) / a * a;
}

// ---- 全局头（位于 offset 0） ----
struct alignas(64) Header {
  uint32_t magic;              // 必须为 kMagic
  uint32_t version;            // kVersion
  uint32_t slot_count;         // 环形槽数量
  uint32_t encoding;          // 默认编码（每帧可覆写，当前恒为 kBgr8）
  uint64_t slot_region_offset; // 第一个槽的起始偏移（4096 对齐）
  uint64_t slot_stride;        // 每个槽的字节跨度（4096 对齐）
  uint64_t image_offset;       // 槽内图像数据的起始偏移（相对槽起点，64 对齐）
  uint64_t max_image_bytes;    // 每槽预留的最大图像字节数
  std::atomic<uint64_t> write_seq;      // 已写帧数（单调递增）
  std::atomic<uint32_t> latest_slot;    // 最新帧所在槽
  uint32_t pad0;
  std::atomic<uint64_t> latest_frame_seq;  // 最新帧序号 = write_seq - 1
};

// ---- 每槽头（位于每个槽的 offset 0） ----
struct alignas(64) SlotHeader {
  // seqlock：稳定时 = (frame_seq + 1) * 2（偶数），写中时 = 该值 + 1（奇数）。
  std::atomic<uint64_t> seq;
  uint32_t width;
  uint32_t height;
  uint32_t step;       // 一行的字节数
  uint32_t encoding;   // Encoding 枚举
  int64_t stamp_sec;   // header.stamp.sec
  uint32_t stamp_nsec; // header.stamp.nanosec
  uint32_t reserved;
};

inline uint64_t slotRegionOffset() { return alignUp(sizeof(Header), 4096); }
inline uint64_t imageOffset() { return alignUp(sizeof(SlotHeader), 64); }
inline uint64_t slotStride(uint64_t max_image_bytes) {
  return alignUp(imageOffset() + max_image_bytes, 4096);
}
inline uint64_t totalSize(uint32_t slots, uint64_t max_image_bytes) {
  return slotRegionOffset() + static_cast<uint64_t>(slots) * slotStride(max_image_bytes);
}

}  // namespace hik_shm
