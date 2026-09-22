// datatools_cpp — 内部工具：小端字节读取。
//
// 容器（MCAP / ROS1 bag）与 ROS 序列化格式统一为**小端**，与宿主机字节序无关，
// 因此一律按字节显式组装，不用 memcpy 直接映射（避免大端平台读错）。
//
// 本头文件属于实现细节（detail/），不作为公开 API 承诺。

#ifndef DATATOOLS_CPP_DETAIL_BYTES_HPP
#define DATATOOLS_CPP_DETAIL_BYTES_HPP

#include <cstdint>
#include <cstring>
#include <string>

namespace datatools {
namespace detail {

inline uint32_t le_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline uint16_t le_u16(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8));
}

inline uint64_t le_u64(const uint8_t* p) {
    return static_cast<uint64_t>(le_u32(p)) |
           (static_cast<uint64_t>(le_u32(p + 4)) << 32);
}

inline int32_t le_i32(const uint8_t* p) {
    return static_cast<int32_t>(le_u32(p));
}

inline float le_f32(const uint8_t* p) {
    const uint32_t bits = le_u32(p);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline double le_f64(const uint8_t* p) {
    const uint64_t bits = le_u64(p);
    double value = 0.0;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

/// ROS1 bag 的时间字段：uint32 secs + uint32 nsecs → 纳秒。
///
/// 注意：这不是单个 uint64 纳秒（ROS1 bag 规范如此，已与 rosbags 实现对齐验证）。
inline int64_t bag_time_ns(const uint8_t* p) {
    return static_cast<int64_t>(le_u32(p)) * 1000000000LL +
           static_cast<int64_t>(le_u32(p + 4));
}

/// 小段辅助：从偏移处读小端值/字符串（带边界检查，越界返回默认值）。
struct Cursor {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t off = 0;

    Cursor() = default;
    Cursor(const uint8_t* d, size_t n) : data(d), size(n) {}

    bool need(size_t n) const { return off + n <= size; }
    size_t remaining() const { return size > off ? size - off : 0; }

    bool read_u32(uint32_t& out) {
        if (!need(4)) return false;
        out = le_u32(data + off);
        off += 4;
        return true;
    }
    bool read_u16(uint16_t& out) {
        if (!need(2)) return false;
        out = le_u16(data + off);
        off += 2;
        return true;
    }
    bool read_u64(uint64_t& out) {
        if (!need(8)) return false;
        out = le_u64(data + off);
        off += 8;
        return true;
    }
    bool read_f32(float& out) {
        if (!need(4)) return false;
        out = le_f32(data + off);
        off += 4;
        return true;
    }
    bool read_f64(double& out) {
        if (!need(8)) return false;
        out = le_f64(data + off);
        off += 8;
        return true;
    }
    bool read_u8(uint8_t& out) {
        if (!need(1)) return false;
        out = data[off++];
        return true;
    }
    bool skip(size_t n) {
        if (!need(n)) return false;
        off += n;
        return true;
    }
    /// 读 uint32 长度前缀 + 字节串（ROS1 / MCAP 的 string 与 bytes 规则）。
    bool read_prefixed(std::string& out) {
        uint32_t len = 0;
        if (!read_u32(len) || !need(len)) return false;
        out.assign(reinterpret_cast<const char*>(data + off), len);
        off += len;
        return true;
    }
};

}  // namespace detail
}  // namespace datatools

#endif  // DATATOOLS_CPP_DETAIL_BYTES_HPP
