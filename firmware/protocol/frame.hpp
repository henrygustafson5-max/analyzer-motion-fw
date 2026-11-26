// Host <-> instrument serial framing.
//
//   +------+-----+-----+-------------+--------+--------+
//   | 0xA5 | LEN | CMD | PAYLOAD ... | CRC_HI | CRC_LO |
//   +------+-----+-----+-------------+--------+--------+
//
//   LEN  = 1 + payload length (i.e. CMD + PAYLOAD), 1..kMaxBody
//   CRC  = CRC-16/CCITT-FALSE over LEN, CMD, PAYLOAD (big-endian on the wire)
//
// The parser is a byte-at-a-time state machine so it can run directly from
// a UART RX interrupt or a DMA ring buffer drain. A bad length or CRC drops
// the frame and the parser resynchronises on the next 0xA5.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace fw::protocol {

constexpr std::uint8_t kSof = 0xA5;
constexpr std::size_t kMaxBody = 33;  // CMD + up to 32 payload bytes
constexpr std::size_t kMaxFrame = kMaxBody + 4;

std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t len, std::uint16_t crc = 0xFFFF);

struct Frame {
    std::uint8_t cmd = 0;
    std::uint8_t len = 0;  // payload length (excludes CMD)
    std::array<std::uint8_t, kMaxBody - 1> payload{};
};

// Serialise a frame. Returns bytes written (0 if out is too small / payload too long).
std::size_t encode(std::uint8_t cmd, const std::uint8_t* payload, std::size_t payload_len,
                   std::uint8_t* out, std::size_t out_cap);

class Parser {
public:
    // Feed one byte. Returns true when a complete, CRC-valid frame is ready in frame().
    bool feed(std::uint8_t byte);
    const Frame& frame() const { return frame_; }

    std::uint32_t crc_errors() const { return crc_errors_; }
    std::uint32_t length_errors() const { return length_errors_; }

private:
    enum class St : std::uint8_t { WaitSof, Len, Body, CrcHi, CrcLo };
    St st_ = St::WaitSof;
    std::uint8_t body_len_ = 0;
    std::uint8_t idx_ = 0;
    std::array<std::uint8_t, kMaxBody + 1> buf_{};  // [LEN][CMD][PAYLOAD...]
    std::uint16_t rx_crc_ = 0;
    Frame frame_{};
    std::uint32_t crc_errors_ = 0;
    std::uint32_t length_errors_ = 0;
};

}  // namespace fw::protocol
