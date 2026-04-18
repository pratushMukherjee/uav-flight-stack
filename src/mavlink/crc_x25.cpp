#include "fcs/mavlink/crc_x25.hpp"

namespace fcs::mavlink {

std::uint16_t crc_x25_accumulate(std::uint16_t crc, std::uint8_t b) {
    // MAVLink CRC-16/X.25 byte-wise accumulate.
    std::uint8_t tmp = b ^ static_cast<std::uint8_t>(crc & 0xFF);
    tmp ^= static_cast<std::uint8_t>(tmp << 4);
    crc = static_cast<std::uint16_t>(
        (crc >> 8) ^ (static_cast<std::uint16_t>(tmp) << 8)
                   ^ (static_cast<std::uint16_t>(tmp) << 3)
                   ^ (static_cast<std::uint16_t>(tmp) >> 4));
    return crc;
}

std::uint16_t crc_x25(const std::uint8_t* data, std::size_t len) {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; ++i) {
        crc = crc_x25_accumulate(crc, data[i]);
    }
    return crc;
}

std::uint16_t crc_x25_with_extra(const std::uint8_t* data, std::size_t len,
                                 std::uint8_t crc_extra) {
    std::uint16_t crc = crc_x25(data, len);
    crc = crc_x25_accumulate(crc, crc_extra);
    return crc;
}

} // namespace fcs::mavlink
