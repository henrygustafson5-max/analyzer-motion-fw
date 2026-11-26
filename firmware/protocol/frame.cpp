#include "protocol/frame.hpp"

namespace fw::protocol {

std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t len, std::uint16_t crc) {
    // Bitwise implementation: 0 bytes of table, plenty fast for short frames.
    std::uint32_t c = crc;  // work in unsigned 32-bit to avoid int promotion
    for (std::size_t i = 0; i < len; ++i) {
        c ^= static_cast<std::uint32_t>(data[i]) << 8u;
        for (int b = 0; b < 8; ++b) {
            c = (c & 0x8000u) ? ((c << 1u) ^ 0x1021u) : (c << 1u);
            c &= 0xFFFFu;
        }
    }
    return static_cast<std::uint16_t>(c);
}

std::size_t encode(std::uint8_t cmd, const std::uint8_t* payload, std::size_t payload_len,
                   std::uint8_t* out, std::size_t out_cap) {
    if (payload_len > kMaxBody - 1) return 0;
    const std::size_t total = payload_len + 5;  // SOF LEN CMD ... CRC CRC
    if (out_cap < total) return 0;

    out[0] = kSof;
    out[1] = static_cast<std::uint8_t>(payload_len + 1);
    out[2] = cmd;
    for (std::size_t i = 0; i < payload_len; ++i) out[3 + i] = payload[i];
    const std::uint16_t crc = crc16_ccitt(&out[1], payload_len + 2);
    out[3 + payload_len] = static_cast<std::uint8_t>(crc >> 8);
    out[4 + payload_len] = static_cast<std::uint8_t>(crc & 0xFF);
    return total;
}

bool Parser::feed(std::uint8_t byte) {
    switch (st_) {
        case St::WaitSof:
            if (byte == kSof) st_ = St::Len;
            return false;

        case St::Len:
            if (byte == 0 || byte > kMaxBody) {
                ++length_errors_;
                st_ = (byte == kSof) ? St::Len : St::WaitSof;
                return false;
            }
            body_len_ = byte;
            buf_[0] = byte;
            idx_ = 0;
            st_ = St::Body;
            return false;

        case St::Body:
            buf_[1 + idx_] = byte;
            if (++idx_ == body_len_) st_ = St::CrcHi;
            return false;

        case St::CrcHi:
            rx_crc_ = static_cast<std::uint16_t>(byte << 8);
            st_ = St::CrcLo;
            return false;

        case St::CrcLo: {
            st_ = St::WaitSof;
            rx_crc_ = static_cast<std::uint16_t>(rx_crc_ | byte);
            if (crc16_ccitt(buf_.data(), static_cast<std::size_t>(body_len_) + 1) != rx_crc_) {
                ++crc_errors_;
                return false;
            }
            frame_.cmd = buf_[1];
            frame_.len = static_cast<std::uint8_t>(body_len_ - 1);
            for (std::uint8_t i = 0; i < frame_.len; ++i) frame_.payload[i] = buf_[2 + i];
            return true;
        }
    }
    return false;
}

}  // namespace fw::protocol
