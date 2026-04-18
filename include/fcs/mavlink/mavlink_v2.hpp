// mavlink_v2.hpp — minimal MAVLink v2 encoder + byte-FSM decoder.
//
// Only the messages listed in msg_ids.hpp are understood.
// Signing (INCOMPAT signing bit) is recognized: a signed frame will skip the
// 13 signature bytes and not be rejected, but we do NOT verify the signature.
//
// Public API:
//   - Frame: decoded frame struct with msgid, payload bytes, seq, sysid, compid.
//   - Encoder::encode_heartbeat(...)
//   - Encoder::encode_attitude(...)
//   - Encoder::encode_statustext(...)
//   - Encoder::encode_rc_override(...)
//   - Parser: push bytes via Parser::feed(b); when a complete frame is available
//             it invokes the user callback.
#pragma once

#include "fcs/mavlink/msg_ids.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace fcs::mavlink {

struct Frame {
    std::uint8_t seq{0};
    std::uint8_t sysid{0};
    std::uint8_t compid{0};
    std::uint32_t msgid{0};
    std::uint8_t incompat_flags{0};
    std::uint8_t compat_flags{0};
    std::vector<std::uint8_t> payload;
    bool signed_frame{false};
};

class Parser {
public:
    using Callback = std::function<void(const Frame&)>;

    Parser() = default;
    void set_callback(Callback cb) { cb_ = std::move(cb); }

    // Push one byte. Returns true if a frame was completed and delivered via cb.
    bool feed(std::uint8_t b);

    // Drop internal state and resync.
    void reset();

    // Diagnostic counters.
    unsigned frames_ok() const { return ok_; }
    unsigned frames_bad() const { return bad_; }

private:
    enum class State {
        Idle, Len, IncompatFlags, CompatFlags, Seq, SysId, CompId,
        MsgId0, MsgId1, MsgId2, Payload, CrcLo, CrcHi, Sig
    };

    State st_{State::Idle};
    Frame cur_;
    std::uint8_t len_{0};
    std::uint8_t pay_idx_{0};
    std::uint8_t sig_idx_{0};
    std::uint8_t crc_lo_{0};
    Callback cb_;

    unsigned ok_{0};
    unsigned bad_{0};

    void abort_to_idle();
    void emit();
};

// Small helper to build an encoded frame byte-stream.
class Encoder {
public:
    explicit Encoder(std::uint8_t sysid = 1, std::uint8_t compid = 1)
        : sysid_(sysid), compid_(compid) {}

    std::vector<std::uint8_t> encode(std::uint32_t msgid,
                                     const std::uint8_t* payload, std::size_t len);

    std::vector<std::uint8_t> encode_heartbeat();

    // attitude in float32 radians + rad/s.
    std::vector<std::uint8_t> encode_attitude(std::uint32_t time_boot_ms,
                                              float roll, float pitch, float yaw,
                                              float rollspeed, float pitchspeed, float yawspeed);

    // statustext with severity (0=EMERGENCY..6=INFO).
    std::vector<std::uint8_t> encode_statustext(std::uint8_t severity, const std::string& text);

    // RC channel override: 8 PWM values (uint16_t). 0 means "no change".
    std::vector<std::uint8_t> encode_rc_override(std::uint8_t target_system,
                                                 std::uint8_t target_component,
                                                 const std::array<std::uint16_t, 8>& chans);

    std::uint8_t& sysid_mut() { return sysid_; }
    std::uint8_t& compid_mut() { return compid_; }

private:
    std::uint8_t sysid_;
    std::uint8_t compid_;
    std::uint8_t seq_{0};
};

// Utility: trim trailing zero bytes from payload (as MAVLink v2 does).
std::size_t trim_trailing_zeros(const std::uint8_t* buf, std::size_t len);

} // namespace fcs::mavlink
