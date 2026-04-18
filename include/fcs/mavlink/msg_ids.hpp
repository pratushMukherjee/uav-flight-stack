// msg_ids.hpp — MAVLink v2 subset identifiers + per-message CRC-extra bytes.
// Values looked up from common.xml.
#pragma once

#include <cstdint>

namespace fcs::mavlink {

constexpr std::uint32_t MSG_HEARTBEAT             = 0;
constexpr std::uint32_t MSG_ATTITUDE              = 30;
constexpr std::uint32_t MSG_GLOBAL_POSITION_INT   = 33;
constexpr std::uint32_t MSG_RC_CHANNELS_OVERRIDE  = 70;
constexpr std::uint32_t MSG_COMMAND_LONG          = 76;
constexpr std::uint32_t MSG_STATUSTEXT            = 253;

// Per-message CRC-extra bytes (appended as the final byte of the CRC input).
// Values are the standard MAVLink common.xml CRC-extras.
constexpr std::uint8_t crc_extra_for(std::uint32_t msgid) {
    switch (msgid) {
        case MSG_HEARTBEAT:              return 50;
        case MSG_ATTITUDE:               return 39;
        case MSG_GLOBAL_POSITION_INT:    return 104;
        case MSG_RC_CHANNELS_OVERRIDE:   return 124;
        case MSG_COMMAND_LONG:           return 152;
        case MSG_STATUSTEXT:             return 83;
        default: return 0;
    }
}

// Expected payload sizes (max, pre-trailing-zero-trim) from common.xml.
// Used by tests; the parser itself uses the LEN byte in the frame.
constexpr std::size_t payload_size_for(std::uint32_t msgid) {
    switch (msgid) {
        case MSG_HEARTBEAT:              return 9;
        case MSG_ATTITUDE:               return 28;
        case MSG_GLOBAL_POSITION_INT:    return 28;
        case MSG_RC_CHANNELS_OVERRIDE:   return 18;
        case MSG_COMMAND_LONG:           return 33;
        case MSG_STATUSTEXT:             return 51;
        default: return 0;
    }
}

// MAVLink v2 stream byte.
constexpr std::uint8_t STX_V2 = 0xFD;

// Incompat flags.
constexpr std::uint8_t INCOMPAT_FLAG_SIGNED = 0x01;

} // namespace fcs::mavlink
