#include "protocol/host_link.hpp"

namespace fw::protocol {

namespace {
void put_be32(std::uint8_t* p, std::uint32_t v) {
    p[0] = static_cast<std::uint8_t>(v >> 24);
    p[1] = static_cast<std::uint8_t>(v >> 16);
    p[2] = static_cast<std::uint8_t>(v >> 8);
    p[3] = static_cast<std::uint8_t>(v);
}
}  // namespace

void HostLink::poll() {
    std::uint8_t b = 0;
    while (rx_.pop(b)) {
        if (parser_.feed(b)) dispatch(parser_.frame());
    }

    app::Event e{};
    while (ctrl_.pop_event(e)) {
        std::uint8_t p[7];
        p[0] = static_cast<std::uint8_t>(e.type);
        p[1] = e.slot;
        p[2] = static_cast<std::uint8_t>(e.fault);
        put_be32(&p[3], e.duration_ticks);
        send(cmd::kEvent, p, sizeof p);
    }
}

void HostLink::send(std::uint8_t c, const std::uint8_t* payload, std::size_t len) {
    std::uint8_t buf[kMaxFrame];
    const std::size_t n = encode(c, payload, len, buf, sizeof buf);
    if (tx_.capacity() - tx_.size() < n) {  // never emit a partial frame
        ++tx_overflows_;
        return;
    }
    for (std::size_t i = 0; i < n; ++i) tx_.push(buf[i]);
}

void HostLink::nack(std::uint8_t c, NackCode code) {
    const std::uint8_t p[2] = {c, static_cast<std::uint8_t>(code)};
    send(cmd::kNack, p, 2);
}

void HostLink::send_status() {
    std::uint8_t p[15];
    p[0] = static_cast<std::uint8_t>(ctrl_.state());
    p[1] = static_cast<std::uint8_t>(ctrl_.fault());
    p[2] = static_cast<std::uint8_t>(carousel_.state());
    p[3] = static_cast<std::uint8_t>(carousel_.fault());
    p[4] = static_cast<std::uint8_t>(z_.state());
    p[5] = static_cast<std::uint8_t>(z_.fault());
    p[6] = static_cast<std::uint8_t>(ctrl_.queued());
    put_be32(&p[7], static_cast<std::uint32_t>(carousel_.position()));
    put_be32(&p[11], static_cast<std::uint32_t>(z_.position()));
    send(cmd::kStatus, p, sizeof p);
}

void HostLink::dispatch(const Frame& f) {
    switch (f.cmd) {
        case cmd::kPing:
            send(cmd::kPong, nullptr, 0);
            return;

        case cmd::kHome:
            if (ctrl_.home()) ack(f.cmd);
            else nack(f.cmd, NackCode::Busy);
            return;

        case cmd::kRunSlot: {
            if (f.len != 1) { nack(f.cmd, NackCode::BadLength); return; }
            switch (ctrl_.enqueue_sample(f.payload[0])) {
                case app::EnqueueResult::Ok: ack(f.cmd); break;
                case app::EnqueueResult::NotReady: nack(f.cmd, NackCode::NotReady); break;
                case app::EnqueueResult::BadSlot: nack(f.cmd, NackCode::BadSlot); break;
                case app::EnqueueResult::QueueFull: nack(f.cmd, NackCode::QueueFull); break;
            }
            return;
        }

        case cmd::kGetStatus:
            send_status();
            return;

        case cmd::kEStop:
            ctrl_.emergency_stop();
            ack(f.cmd);
            return;

        case cmd::kReset:
            ctrl_.reset();
            ack(f.cmd);
            return;

        default:
            nack(f.cmd, NackCode::UnknownCmd);
            return;
    }
}

}  // namespace fw::protocol
