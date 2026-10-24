// Standalone .msg -> .proto converter.
//
// CRC-32 (IEEE 802.3, the same variant as zlib's crc32()) is used to derive
// stable protobuf field numbers from ROS field names.

#pragma once

#include <cstdint>
#include <string>

namespace msg2proto {

inline std::uint32_t crc32(const std::string& data)
{
  std::uint32_t crc = 0xFFFFFFFFu;
  for (unsigned char byte : data) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

}  // namespace msg2proto
