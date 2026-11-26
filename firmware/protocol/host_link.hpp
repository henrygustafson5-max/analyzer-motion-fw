// Command dispatcher: decodes host frames, drives the CarouselController,
// and queues response / asynchronous event frames for transmission.
//
// Wiring on target:
//   UART RX ISR      -> rx_isr(byte)        (pushes into an SPSC ring)
//   main loop        -> poll()              (parses, dispatches, drains events)
//   UART TX / DMA    <- pop_tx(byte)
#pragma once

#include <cstdint>

#include "app/carousel_controller.hpp"
#include "protocol/frame.hpp"
#include "util/ring_buffer.hpp"

namespace fw::protocol {

namespace cmd {
// host -> instrument
constexpr std::uint8_t kPing = 0x01;
constexpr std::uint8_t kHome = 0x02;
constexpr std::uint8_t kRunSlot = 0x03;    // [slot]
constexpr std::uint8_t kGetStatus = 0x04;
constexpr std::uint8_t kEStop = 0x05;
constexpr std::uint8_t kReset = 0x06;
// instrument -> host
constexpr std::uint8_t kAck = 0x80;        // [cmd]
constexpr std::uint8_t kPong = 0x81;
constexpr std::uint8_t kStatus = 0x84;     // see HostLink::send_status
constexpr std::uint8_t kNack = 0x8F;       // [cmd, NackCode]
constexpr std::uint8_t kEvent = 0x90;      // [type, slot, fault, duration_u32_be]
}  // namespace cmd

enum class NackCode : std::uint8_t { UnknownCmd = 1, BadLength = 2, Busy = 3, NotReady = 4, BadSlot = 5, QueueFull = 6 };

class HostLink {
public:
    HostLink(app::CarouselController& ctrl, const motion::Axis& carousel, const motion::Axis& z)
        : ctrl_(ctrl), carousel_(carousel), z_(z) {}

    bool rx_isr(std::uint8_t byte) { return rx_.push(byte); }
    void poll();
    bool pop_tx(std::uint8_t& byte) { return tx_.pop(byte); }

    const Parser& parser() const { return parser_; }
    std::uint32_t tx_overflows() const { return tx_overflows_; }

private:
    void dispatch(const Frame& f);
    void send(std::uint8_t c, const std::uint8_t* payload, std::size_t len);
    void ack(std::uint8_t c) { send(cmd::kAck, &c, 1); }
    void nack(std::uint8_t c, NackCode code);
    void send_status();

    app::CarouselController& ctrl_;
    const motion::Axis& carousel_;
    const motion::Axis& z_;
    Parser parser_;
    util::RingBuffer<std::uint8_t, 256> rx_;
    util::RingBuffer<std::uint8_t, 512> tx_;
    std::uint32_t tx_overflows_ = 0;
};

}  // namespace fw::protocol
