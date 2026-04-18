#include "fcs/mavlink/mavlink_v2.hpp"
#include "fcs/mavlink/crc_x25.hpp"

#include <cstring>

namespace fcs::mavlink {

void Parser::reset() {
    st_ = State::Idle;
    cur_ = Frame{};
    len_ = 0;
    pay_idx_ = 0;
    sig_idx_ = 0;
    crc_lo_ = 0;
}

void Parser::abort_to_idle() {
    st_ = State::Idle;
    cur_ = Frame{};
    len_ = 0;
    pay_idx_ = 0;
    sig_idx_ = 0;
    crc_lo_ = 0;
    ++bad_;
}

void Parser::emit() {
    ++ok_;
    if (cb_) cb_(cur_);
}

bool Parser::feed(std::uint8_t b) {
    switch (st_) {
        case State::Idle:
            if (b == STX_V2) {
                cur_ = Frame{};
                st_ = State::Len;
            }
            return false;
        case State::Len:
            len_ = b;
            cur_.payload.clear();
            cur_.payload.reserve(b);
            st_ = State::IncompatFlags;
            return false;
        case State::IncompatFlags:
            cur_.incompat_flags = b;
            cur_.signed_frame = ((b & INCOMPAT_FLAG_SIGNED) != 0);
            st_ = State::CompatFlags;
            return false;
        case State::CompatFlags:
            cur_.compat_flags = b;
            st_ = State::Seq;
            return false;
        case State::Seq:
            cur_.seq = b;
            st_ = State::SysId;
            return false;
        case State::SysId:
            cur_.sysid = b;
            st_ = State::CompId;
            return false;
        case State::CompId:
            cur_.compid = b;
            st_ = State::MsgId0;
            return false;
        case State::MsgId0:
            cur_.msgid = b;
            st_ = State::MsgId1;
            return false;
        case State::MsgId1:
            cur_.msgid |= (static_cast<std::uint32_t>(b) << 8);
            st_ = State::MsgId2;
            return false;
        case State::MsgId2:
            cur_.msgid |= (static_cast<std::uint32_t>(b) << 16);
            if (len_ == 0) {
                st_ = State::CrcLo;
            } else {
                pay_idx_ = 0;
                st_ = State::Payload;
            }
            return false;
        case State::Payload:
            cur_.payload.push_back(b);
            pay_idx_++;
            if (pay_idx_ >= len_) st_ = State::CrcLo;
            return false;
        case State::CrcLo:
            crc_lo_ = b;
            st_ = State::CrcHi;
            return false;
        case State::CrcHi: {
            const std::uint16_t rx_crc = static_cast<std::uint16_t>(crc_lo_)
                                       | (static_cast<std::uint16_t>(b) << 8);
            // Build buffer for CRC: LEN INCOMPAT COMPAT SEQ SYSID COMPID MSGID(3) PAYLOAD
            std::vector<std::uint8_t> buf;
            buf.reserve(10 + cur_.payload.size());
            buf.push_back(len_);
            buf.push_back(cur_.incompat_flags);
            buf.push_back(cur_.compat_flags);
            buf.push_back(cur_.seq);
            buf.push_back(cur_.sysid);
            buf.push_back(cur_.compid);
            buf.push_back(static_cast<std::uint8_t>(cur_.msgid & 0xFF));
            buf.push_back(static_cast<std::uint8_t>((cur_.msgid >> 8) & 0xFF));
            buf.push_back(static_cast<std::uint8_t>((cur_.msgid >> 16) & 0xFF));
            for (auto c : cur_.payload) buf.push_back(c);

            const std::uint8_t crc_extra = crc_extra_for(cur_.msgid);
            const std::uint16_t calc = crc_x25_with_extra(buf.data(), buf.size(), crc_extra);
            if (calc != rx_crc) {
                abort_to_idle();
                return false;
            }
            if (cur_.signed_frame) {
                sig_idx_ = 0;
                st_ = State::Sig;
                return false;
            }
            emit();
            st_ = State::Idle;
            return true;
        }
        case State::Sig:
            sig_idx_++;
            if (sig_idx_ >= 13) {
                emit();
                st_ = State::Idle;
                return true;
            }
            return false;
    }
    return false;
}

std::size_t trim_trailing_zeros(const std::uint8_t* buf, std::size_t len) {
    while (len > 0 && buf[len - 1] == 0) --len;
    return len;
}

std::vector<std::uint8_t> Encoder::encode(std::uint32_t msgid, const std::uint8_t* payload,
                                          std::size_t len_in) {
    // Trim trailing zeros.
    const std::size_t len = trim_trailing_zeros(payload, len_in);

    std::vector<std::uint8_t> out;
    out.reserve(12 + len);
    out.push_back(STX_V2);
    out.push_back(static_cast<std::uint8_t>(len));
    out.push_back(0); // incompat flags
    out.push_back(0); // compat flags
    out.push_back(seq_++);
    out.push_back(sysid_);
    out.push_back(compid_);
    out.push_back(static_cast<std::uint8_t>(msgid & 0xFF));
    out.push_back(static_cast<std::uint8_t>((msgid >> 8) & 0xFF));
    out.push_back(static_cast<std::uint8_t>((msgid >> 16) & 0xFF));
    for (std::size_t i = 0; i < len; ++i) out.push_back(payload[i]);

    // CRC: over LEN..end of payload + crc_extra.
    const std::uint8_t extra = crc_extra_for(msgid);
    const std::uint16_t crc = crc_x25_with_extra(out.data() + 1, out.size() - 1, extra);
    out.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    out.push_back(static_cast<std::uint8_t>((crc >> 8) & 0xFF));
    return out;
}

// ---------- Helpers to pack little-endian primitives ----------------------------
namespace {

template <typename T>
void put_le(std::vector<std::uint8_t>& v, T val) {
    std::uint8_t b[sizeof(T)];
    std::memcpy(b, &val, sizeof(T));
    for (std::size_t i = 0; i < sizeof(T); ++i) v.push_back(b[i]);
}

} // namespace

std::vector<std::uint8_t> Encoder::encode_heartbeat() {
    // Payload layout (total 9 bytes):
    //   uint32_t custom_mode   (4)
    //   uint8_t  type          (1)
    //   uint8_t  autopilot     (1)
    //   uint8_t  base_mode     (1)
    //   uint8_t  system_status (1)
    //   uint8_t  mavlink_version(1)
    std::vector<std::uint8_t> pl;
    pl.reserve(9);
    put_le<std::uint32_t>(pl, 0);      // custom_mode
    pl.push_back(2);                   // type = QUADROTOR
    pl.push_back(3);                   // autopilot = ARDUPILOTMEGA (arbitrary)
    pl.push_back(0);                   // base_mode
    pl.push_back(4);                   // system_status = ACTIVE
    pl.push_back(3);                   // mavlink_version
    return encode(MSG_HEARTBEAT, pl.data(), pl.size());
}

std::vector<std::uint8_t> Encoder::encode_attitude(std::uint32_t time_boot_ms,
                                                   float roll, float pitch, float yaw,
                                                   float rollspeed, float pitchspeed,
                                                   float yawspeed) {
    std::vector<std::uint8_t> pl;
    pl.reserve(28);
    put_le<std::uint32_t>(pl, time_boot_ms);
    put_le<float>(pl, roll);
    put_le<float>(pl, pitch);
    put_le<float>(pl, yaw);
    put_le<float>(pl, rollspeed);
    put_le<float>(pl, pitchspeed);
    put_le<float>(pl, yawspeed);
    return encode(MSG_ATTITUDE, pl.data(), pl.size());
}

std::vector<std::uint8_t> Encoder::encode_statustext(std::uint8_t severity,
                                                     const std::string& text) {
    std::vector<std::uint8_t> pl;
    pl.reserve(51);
    pl.push_back(severity);
    for (std::size_t i = 0; i < 50; ++i) {
        pl.push_back(i < text.size() ? static_cast<std::uint8_t>(text[i]) : 0);
    }
    return encode(MSG_STATUSTEXT, pl.data(), pl.size());
}

std::vector<std::uint8_t> Encoder::encode_rc_override(std::uint8_t target_system,
                                                      std::uint8_t target_component,
                                                      const std::array<std::uint16_t, 8>& chans) {
    std::vector<std::uint8_t> pl;
    pl.reserve(18);
    for (auto v : chans) put_le<std::uint16_t>(pl, v);
    pl.push_back(target_system);
    pl.push_back(target_component);
    return encode(MSG_RC_CHANNELS_OVERRIDE, pl.data(), pl.size());
}

} // namespace fcs::mavlink
