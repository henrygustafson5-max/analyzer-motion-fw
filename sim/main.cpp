// Hardware-in-the-loop-style simulator.
//
// Runs the unmodified firmware (axes, controller, host link) against plant
// models, with a scripted "host PC" talking to it over a simulated serial
// link (1 byte per tick each way, ~100 kbit/s at 10 kHz). Writes:
//
//   <out>/telemetry.csv   decimated per-tick axis data
//   <out>/events.csv      host-visible protocol traffic and events
//
// Usage: analyzer_sim [--scenario nominal|jam|overspeed|no-home|estop]
//                     [--slots 3,7,1,11] [--out DIR] [--seed N]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "app/carousel_controller.hpp"
#include "app/instrument_config.hpp"
#include "motion/axis.hpp"
#include "plant.hpp"
#include "protocol/frame.hpp"
#include "protocol/host_link.hpp"

using namespace fw;
namespace pc = fw::protocol::cmd;

namespace {

struct Options {
    std::string scenario = "nominal";
    std::vector<int> slots = {3, 7, 1, 11, 6, 0, 9, 4};
    std::string out = ".";
    unsigned seed = 1;
};

Options parse_args(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        if (a == "--scenario") o.scenario = next();
        else if (a == "--out") o.out = next();
        else if (a == "--seed") o.seed = static_cast<unsigned>(std::stoul(next()));
        else if (a == "--slots") {
            o.slots.clear();
            std::string s = next();
            std::size_t pos = 0;
            while (pos < s.size()) {
                const std::size_t comma = s.find(',', pos);
                o.slots.push_back(std::stoi(s.substr(pos, comma - pos)));
                if (comma == std::string::npos) break;
                pos = comma + 1;
            }
        } else {
            std::fprintf(stderr, "unknown arg %s\n", a.c_str());
            std::exit(2);
        }
    }
    return o;
}

// Minimal host PC: queues outgoing frames, decodes incoming ones.
class Host {
public:
    void send(std::uint8_t cmd, std::initializer_list<std::uint8_t> payload = {}) {
        std::uint8_t p[32];
        std::size_t n = 0;
        for (auto b : payload) p[n++] = b;
        std::uint8_t buf[protocol::kMaxFrame];
        const std::size_t len = protocol::encode(cmd, p, n, buf, sizeof buf);
        for (std::size_t i = 0; i < len; ++i) tx.push_back(buf[i]);
    }
    std::deque<std::uint8_t> tx;
    protocol::Parser rx;
};

std::uint32_t be32(const std::uint8_t* p) {
    return (std::uint32_t{p[0]} << 24) | (std::uint32_t{p[1]} << 16) | (std::uint32_t{p[2]} << 8) | p[3];
}

}  // namespace

int main(int argc, char** argv) {
    const Options opt = parse_args(argc, argv);
    const std::uint32_t hz = config::kTickHz;
    sim::Clock clk{hz};
    std::mt19937 rng(opt.seed);

    // --- plant, with the initial position unknown to the firmware ---
    sim::MotorFaults car_faults{};
    sim::MotorFaults z_faults{};
    z_faults.has_hard_stops = true;
    z_faults.hard_min = -300;                   // mechanical top stop just past the switch
    z_faults.hard_max = config::kZTravel + 300;

    if (opt.scenario == "overspeed") car_faults.pull_out_steps_per_s = 4500;  // < move vmax 6000

    const std::int32_t car0 = std::uniform_int_distribution<std::int32_t>(0, config::kCarouselStepsPerRev - 1)(rng);
    const std::int32_t z0 = std::uniform_int_distribution<std::int32_t>(1000, config::kZTravel - 1000)(rng);
    sim::SimMotor car_motor(clk, car0, car_faults);
    sim::SimMotor z_motor(clk, z0, z_faults);
    sim::RotaryIndexSwitch car_index(car_motor, config::kCarouselStepsPerRev, 50);
    sim::LinearHomeSwitch z_home(z_motor, 0);
    if (opt.scenario == "no-home") z_home.broken = true;

    // --- firmware, exactly as it would be instantiated on target ---
    motion::Axis carousel(config::carousel_axis(), hz, car_motor, car_index, car_motor);
    motion::Axis z(config::z_axis(), hz, z_motor, z_home, z_motor);
    app::CarouselController ctrl(config::carousel_controller(), carousel, z);
    protocol::HostLink link(ctrl, carousel, z);

    std::filesystem::create_directories(opt.out);
    const std::string tpath = opt.out + "/telemetry.csv";
    const std::string epath = opt.out + "/events.csv";
    std::FILE* tf = std::fopen(tpath.c_str(), "w");
    std::FILE* ef = std::fopen(epath.c_str(), "w");
    if (!tf || !ef) { std::fprintf(stderr, "cannot open output files in %s\n", opt.out.c_str()); return 1; }
    std::fprintf(tf, "t_s,ctrl_state,car_cmd,car_enc,car_vel,z_cmd,z_enc,z_vel\n");
    std::fprintf(ef, "t_s,kind,detail,slot,value\n");

    Host host;
    host.send(pc::kPing);
    host.send(pc::kHome);

    std::set<int> pending(opt.slots.begin(), opt.slots.end());
    std::vector<int> order = opt.slots;
    int completed = 0;
    bool estop_sent = false;
    bool faulted = false;
    std::uint64_t reset_at = 0, home_at = 0, end_at = 0;
    const std::uint64_t max_ticks = 120ull * hz;
    std::uint64_t jam_armed_at_sample = 2;  // jam scenario: jam the carousel during the 3rd move

    auto t_s = [&] { return static_cast<double>(clk.tick) / hz; };

    for (; clk.tick < max_ticks; ++clk.tick) {
        // Host -> instrument: one byte per tick.
        if (!host.tx.empty()) {
            link.rx_isr(host.tx.front());
            host.tx.pop_front();
        }

        link.poll();
        ctrl.tick();

        // Instrument -> host: one byte per tick.
        std::uint8_t b = 0;
        if (link.pop_tx(b) && host.rx.feed(b)) {
            const auto& f = host.rx.frame();
            switch (f.cmd) {
                case pc::kPong: std::fprintf(ef, "%.4f,rx,PONG,,\n", t_s()); break;
                case pc::kAck: std::fprintf(ef, "%.4f,rx,ACK,,%u\n", t_s(), f.payload[0]); break;
                case pc::kNack: std::fprintf(ef, "%.4f,rx,NACK,,%u:%u\n", t_s(), f.payload[0], f.payload[1]); break;
                case pc::kStatus:
                    std::fprintf(ef, "%.4f,rx,STATUS,,%s\n", t_s(),
                                 app::to_string(static_cast<app::CtrlState>(f.payload[0])));
                    break;
                case pc::kEvent: {
                    const auto type = static_cast<app::EventType>(f.payload[0]);
                    const int slot = f.payload[1];
                    const auto fault = static_cast<app::CtrlFault>(f.payload[2]);
                    const double dur = static_cast<double>(be32(&f.payload[3])) / hz;
                    if (type == app::EventType::HomeComplete) {
                        std::fprintf(ef, "%.4f,event,HOME_COMPLETE,,\n", t_s());
                        for (int s : order)
                            if (pending.count(s)) host.send(pc::kRunSlot, {static_cast<std::uint8_t>(s)});
                    } else if (type == app::EventType::SampleComplete) {
                        std::fprintf(ef, "%.4f,event,SAMPLE_COMPLETE,%d,%.4f\n", t_s(), slot, dur);
                        pending.erase(slot);
                        ++completed;
                        if (opt.scenario == "estop" && completed == 2 && !estop_sent) {
                            estop_sent = true;
                            host.send(pc::kEStop);
                            reset_at = clk.tick + hz / 2;
                        }
                    } else {
                        std::fprintf(ef, "%.4f,event,FAULT,%d,%s\n", t_s(), slot, app::to_string(fault));
                        if (opt.scenario != "estop") { faulted = true; end_at = clk.tick + hz / 2; }
                    }
                    break;
                }
                default: break;
            }
        }

        // Scenario scripting.
        if (opt.scenario == "jam" && completed == static_cast<int>(jam_armed_at_sample) &&
            ctrl.state() == app::CtrlState::Rotating && car_motor.faults().jam_after_steps < 0) {
            car_motor.faults().jam_after_steps = car_motor.commanded_steps() + 300;
        }
        if (reset_at && clk.tick == reset_at) { host.send(pc::kReset); home_at = clk.tick + hz / 10; }
        if (home_at && clk.tick == home_at) host.send(pc::kHome);
        if (clk.tick % (hz / 2) == 0) host.send(pc::kGetStatus);

        if (clk.tick % 10 == 0) {
            std::fprintf(tf, "%.4f,%s,%d,%d,%d,%d,%d,%d\n", t_s(), app::to_string(ctrl.state()),
                         static_cast<int>(carousel.position()), static_cast<int>(carousel.encoder_position()),
                         static_cast<int>(carousel.velocity()), static_cast<int>(z.position()),
                         static_cast<int>(z.encoder_position()), static_cast<int>(z.velocity()));
        }

        const bool done = pending.empty() && ctrl.state() == app::CtrlState::Ready && host.tx.empty();
        if (done && !end_at) end_at = clk.tick + hz / 4;
        if (end_at && clk.tick >= end_at) break;
    }

    std::fclose(tf);
    std::fclose(ef);

    std::printf("scenario:        %s\n", opt.scenario.c_str());
    std::printf("sim time:        %.3f s\n", t_s());
    std::printf("samples done:    %d / %zu\n", completed, opt.slots.size());
    std::printf("final state:     %s (fault: %s)\n", app::to_string(ctrl.state()), app::to_string(ctrl.fault()));
    std::printf("carousel axis:   %s / %s, lost steps %lld\n", motion::to_string(carousel.state()),
                motion::to_string(carousel.fault()), static_cast<long long>(car_motor.lost_steps()));
    std::printf("z axis:          %s / %s, lost steps %lld\n", motion::to_string(z.state()),
                motion::to_string(z.fault()), static_cast<long long>(z_motor.lost_steps()));
    std::printf("link errors:     crc %u, length %u, tx overflow %u\n", link.parser().crc_errors(),
                link.parser().length_errors(), link.tx_overflows());
    std::printf("wrote:           %s, %s\n", tpath.c_str(), epath.c_str());

    // Exit code encodes whether the scenario behaved as expected (used by CI).
    bool ok = false;
    if (opt.scenario == "nominal" || opt.scenario == "estop")
        ok = pending.empty() && !faulted;
    else if (opt.scenario == "jam" || opt.scenario == "overspeed")
        ok = ctrl.fault() == app::CtrlFault::CarouselAxis && carousel.fault() == motion::AxisFault::Stall;
    else if (opt.scenario == "no-home")
        // A dead switch means Z drives into its mechanical top stop; the encoder
        // catches that as a stall before max homing travel is exhausted.
        ok = ctrl.fault() == app::CtrlFault::ZAxis &&
             (z.fault() == motion::AxisFault::Stall || z.fault() == motion::AxisFault::HomeNotFound);
    std::printf("expected result: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
