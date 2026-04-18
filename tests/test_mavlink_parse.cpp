#include "fcs/mavlink/crc_x25.hpp"
#include "fcs/mavlink/mavlink_v2.hpp"
#include "fcs/mavlink/msg_ids.hpp"

#include <gtest/gtest.h>
#include <cstring>
#include <string>
#include <vector>

using namespace fcs::mavlink;

TEST(CrcX25, KnownVector) {
    // "123456789" X.25 CRC with init=0xFFFF, refin, refout, xor=0xFFFF
    // is 0x906E. Our MAVLink-style accumulator produces the same final value
    // before the "final XOR" that MAVLink does not apply. Verify by adjustment.
    // Compute our crc and expect known-MAVLink-style final state.
    const std::uint8_t s[] = {'1','2','3','4','5','6','7','8','9'};
    // MAVLink CRC (without the extra byte) should be = CRC_CCITT over bytes with
    // MAVLink's specific init 0xFFFF. Known value for "123456789" in MAVLink style is 0x906E.
    // The classical X.25 CRC returns 0x906E for "123456789"; MAVLink impl gives the same
    // *intermediate* value before the final XOR. But because we skip final XOR, our raw output
    // should be 0x906E's "pre-xor" state, which = 0x906E ^ 0xFFFF = 0x6F91.
    const std::uint16_t got = crc_x25(s, sizeof(s));
    EXPECT_EQ(got, 0x6F91u);
}

TEST(Parser, EncodeThenParseHeartbeat) {
    Encoder enc(42, 200);
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    const auto buf = enc.encode_heartbeat();
    for (std::uint8_t b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msgid, MSG_HEARTBEAT);
    EXPECT_EQ(frames[0].sysid, 42);
    EXPECT_EQ(frames[0].compid, 200);
}

TEST(Parser, EncodeThenParseAttitude) {
    Encoder enc;
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    const auto buf = enc.encode_attitude(12345u, 0.1f, 0.2f, 0.3f, 0.0f, 0.0f, 0.0f);
    for (auto b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msgid, MSG_ATTITUDE);
    ASSERT_GE(frames[0].payload.size(), 4u + 12u);
    // Read roll float at offset 4.
    float roll;
    std::memcpy(&roll, frames[0].payload.data() + 4, sizeof(float));
    EXPECT_NEAR(roll, 0.1f, 1e-6);
}

TEST(Parser, StatustextPayload) {
    Encoder enc;
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    const auto buf = enc.encode_statustext(6, "hello");
    for (auto b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msgid, MSG_STATUSTEXT);
    // STATUSTEXT has trailing-zero trimming, so payload length can be shorter than 51.
    EXPECT_GE(frames[0].payload.size(), 6u);
    EXPECT_EQ(frames[0].payload[0], 6u);
}

TEST(Parser, RcOverrideRoundtrip) {
    Encoder enc;
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    std::array<std::uint16_t, 8> ch{{1500, 1400, 1300, 1200, 1100, 1000, 1900, 1800}};
    const auto buf = enc.encode_rc_override(1, 1, ch);
    for (auto b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msgid, MSG_RC_CHANNELS_OVERRIDE);
}

TEST(Parser, RejectsBadCrc) {
    Encoder enc;
    auto buf = enc.encode_heartbeat();
    // Flip a payload byte.
    ASSERT_GE(buf.size(), 12u);
    buf[10] ^= 0xFF;
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (auto b : buf) p.feed(b);
    EXPECT_EQ(frames.size(), 0u);
    EXPECT_GE(p.frames_bad(), 1u);
}

TEST(Parser, ResyncAfterJunk) {
    Encoder enc;
    auto good = enc.encode_heartbeat();
    std::vector<std::uint8_t> junk{0x00, 0x11, 0x22, 0xFF, 0xAA};
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (auto b : junk) p.feed(b);
    for (auto b : good) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msgid, MSG_HEARTBEAT);
}

TEST(Parser, TwoConsecutiveFrames) {
    Encoder enc;
    auto a = enc.encode_heartbeat();
    auto b = enc.encode_attitude(100, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (auto x : a) p.feed(x);
    for (auto x : b) p.feed(x);
    ASSERT_EQ(frames.size(), 2u);
    EXPECT_EQ(frames[0].msgid, MSG_HEARTBEAT);
    EXPECT_EQ(frames[1].msgid, MSG_ATTITUDE);
}

TEST(Parser, TruncatedFrameIsIgnored) {
    Encoder enc;
    auto a = enc.encode_heartbeat();
    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (std::size_t i = 0; i + 3 < a.size(); ++i) p.feed(a[i]);
    // Only fed part of frame; no completed frame.
    EXPECT_EQ(frames.size(), 0u);
}

TEST(Parser, SignedFrameSkipsSignature) {
    // Build a signed heartbeat manually: set INCOMPAT bit + 13 signature bytes.
    Encoder enc;
    auto buf = enc.encode_heartbeat();
    // Flip incompat byte on.
    buf[2] = 0x01;
    // Recompute CRC over fields.
    std::size_t payload_len = buf[1];
    std::vector<std::uint8_t> crcbuf(buf.begin() + 1, buf.begin() + 10 + payload_len);
    std::uint16_t crc = crc_x25_with_extra(crcbuf.data(), crcbuf.size(),
                                           crc_extra_for(MSG_HEARTBEAT));
    buf[10 + payload_len] = static_cast<std::uint8_t>(crc & 0xFF);
    buf[11 + payload_len] = static_cast<std::uint8_t>((crc >> 8) & 0xFF);
    // Append 13 signature bytes.
    for (int i = 0; i < 13; ++i) buf.push_back(static_cast<std::uint8_t>(i));

    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (auto b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_TRUE(frames[0].signed_frame);
}

TEST(Parser, EmptyPayloadHandledByCrcBranch) {
    // Craft a hypothetical zero-payload HEARTBEAT-like frame by trimming.
    // MAVLink heartbeat has non-trivial payload — we instead test that a LEN=0 frame
    // with matching crc is accepted (or at least doesn't crash).
    Encoder enc;
    std::vector<std::uint8_t> buf;
    buf.push_back(STX_V2);
    buf.push_back(0);  // len
    buf.push_back(0);  // incompat
    buf.push_back(0);  // compat
    buf.push_back(7);  // seq
    buf.push_back(1);  // sysid
    buf.push_back(1);  // compid
    // use MSG_HEARTBEAT id
    buf.push_back(static_cast<std::uint8_t>(MSG_HEARTBEAT & 0xFF));
    buf.push_back(0);
    buf.push_back(0);
    const std::uint16_t crc = crc_x25_with_extra(buf.data() + 1, buf.size() - 1,
                                                 crc_extra_for(MSG_HEARTBEAT));
    buf.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    buf.push_back(static_cast<std::uint8_t>((crc >> 8) & 0xFF));

    Parser p;
    std::vector<Frame> frames;
    p.set_callback([&](const Frame& f) { frames.push_back(f); });
    for (auto b : buf) p.feed(b);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].payload.size(), 0u);
    (void)enc;
}
