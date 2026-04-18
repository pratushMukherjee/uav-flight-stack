// crc_x25.hpp — CRC-16/X.25.
//
// Spec:
//   poly = 0x1021 (reflected: 0x8408)
//   init = 0xFFFF
//   refin = true, refout = true
//   xorout = 0xFFFF
//
// This is the CRC used by MAVLink (though MAVLink presents the init/final
// differently, the net result is identical: init state after "reset" is 0xFFFF,
// each byte is XOR'd in reflected form with 0x8408 polynomial, final value
// is returned without XOR because MAVLink conventionally xors the init already).
// MAVLink crc: starts at 0xFFFF, feeds bytes as "accumulate" and returns state.
// Our implementation matches.
#pragma once

#include <cstddef>
#include <cstdint>

namespace fcs::mavlink {

// Incrementally accumulate one byte using MAVLink's X.25 CRC.
std::uint16_t crc_x25_accumulate(std::uint16_t crc, std::uint8_t byte);

// Compute CRC over a span.
std::uint16_t crc_x25(const std::uint8_t* data, std::size_t len);

// MAVLink CRC with trailing "CRC extra" byte.
std::uint16_t crc_x25_with_extra(const std::uint8_t* data, std::size_t len,
                                 std::uint8_t crc_extra);

} // namespace fcs::mavlink
