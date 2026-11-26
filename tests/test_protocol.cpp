#include <cstring>

#include "protocol/frame.hpp"
#include "test_framework.hpp"
#include "util/ring_buffer.hpp"

using namespace fw::protocol;

TEST(crc16_ccitt_false_check_value) {
    const char* s = "123456789";
    CHECK_EQ(crc16_ccitt(reinterpret_cast<const std::uint8_t*>(s), 9), 0x29B1);
}

TEST(frame_roundtrip) {
    const std::uint8_t payload[] = {0x07, 0x00, 0xFF, 0xA5};  // includes an SOF byte
    std::uint8_t buf[kMaxFrame];
    const std::size_t n = encode(0x03, payload, sizeof payload, buf, sizeof buf);
    CHECK_EQ(n, sizeof payload + 5);

    Parser p;
    int frames = 0;
    for (std::size_t i = 0; i < n; ++i) frames += p.feed(buf[i]) ? 1 : 0;
    CHECK_EQ(frames, 1);
    CHECK_EQ(p.frame().cmd, 0x03);
    CHECK_EQ(p.frame().len, 4);
    CHECK(std::memcmp(p.frame().payload.data(), payload, 4) == 0);
}

TEST(parser_rejects_corruption_and_resyncs) {
    std::uint8_t good[kMaxFrame];
    const std::uint8_t pl[] = {5};
    const std::size_t n = encode(0x03, pl, 1, good, sizeof good);

    std::uint8_t bad[kMaxFrame];
    std::memcpy(bad, good, n);
    bad[3] ^= 0x01;  // flip a payload bit

    Parser p;
    int frames = 0;
    for (std::uint8_t junk : {0x00, 0x13, 0x37}) frames += p.feed(junk);  // line noise
    for (std::size_t i = 0; i < n; ++i) frames += p.feed(bad[i]);
    CHECK_EQ(frames, 0);
    CHECK_EQ(p.crc_errors(), 1u);
    for (std::size_t i = 0; i < n; ++i) frames += p.feed(good[i]);
    CHECK_EQ(frames, 1);
    CHECK_EQ(p.frame().payload[0], 5);
}

TEST(parser_rejects_bad_length) {
    Parser p;
    p.feed(kSof);
    p.feed(0);  // zero-length body is illegal
    p.feed(kSof);
    p.feed(static_cast<std::uint8_t>(kMaxBody + 1));
    CHECK_EQ(p.length_errors(), 2u);
}

TEST(encode_rejects_oversize) {
    std::uint8_t pl[64] = {};
    std::uint8_t buf[128];
    CHECK_EQ(encode(1, pl, kMaxBody, buf, sizeof buf), 0u);   // payload limit is kMaxBody-1
    CHECK_EQ(encode(1, pl, 4, buf, 8), 0u);                   // output too small
}

TEST(ring_buffer_fifo_full_empty) {
    fw::util::RingBuffer<int, 4> rb;
    int v = 0;
    CHECK(rb.empty());
    CHECK(!rb.pop(v));
    for (int i = 0; i < 4; ++i) CHECK(rb.push(i));
    CHECK(rb.full());
    CHECK(!rb.push(99));
    for (int i = 0; i < 4; ++i) { CHECK(rb.pop(v)); CHECK_EQ(v, i); }
    CHECK(rb.empty());
    // wrap-around many times
    for (int i = 0; i < 1000; ++i) { CHECK(rb.push(i)); CHECK(rb.pop(v)); CHECK_EQ(v, i); }
}
