// ecu_sim: the UDS ECU simulator on a SocketCAN interface (vcan0, can0, ...). Linux only.
//   sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
//   ecu_sim --bus vcan0 --dtc P0217=09
// Talk to it with uds_cli --bus vcan0, or any other tester.
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <thread>

#include "udssim/ecu.hpp"
#include "udssim/logging_bus.hpp"
#include "udssim/socketcan_bus.hpp"

using namespace udssim;

static std::atomic<bool> g_stop{false};
static void on_signal(int) { g_stop = true; }

static void usage() {
    std::puts(
        "usage: ecu_sim --bus IFACE [options]\n"
        "  --bus IFACE       SocketCAN interface (required)\n"
        "  --req ID --resp ID --func ID   CAN ids in hex (default 7E0, 7E8, 7DF)\n"
        "  --signals FILE    signal definitions (cpp-can-gateway format); default: the built-in three\n"
        "  --period MS       period of the signal frames, 0 = off (default 100)\n"
        "  --dtc CODE=ST     preset a DTC status, e.g. P0217=09 (repeatable)\n"
        "  --set NAME=VAL    pin a signal to a value, e.g. engine_rpm=2500 (repeatable)\n"
        "  --seed HEX        start value of the security seed generator\n"
        "  --nvm-write-ms N  simulated flash write time (default 120); anything over 50 ms answers 'response pending' first\n"
        "  --log FILE        write every frame the ECU sees in candump -L format\n"
        "  --duration SEC    stop after this many seconds (default: until Ctrl-C)\n"
        "  --quiet           do not print requests and responses");
}

static bool hex_u32(const std::string& s, uint32_t& v) {
    char* end = nullptr;
    unsigned long x = std::strtoul(s.c_str(), &end, 16);
    if (s.empty() || *end) return false;
    v = static_cast<uint32_t>(x);
    return true;
}

int main(int argc, char** argv) {
    std::string bus_name, signals_path, log_path;
    std::vector<std::string> dtcs, sets;
    EcuConfig cfg;
    unsigned duration = 0;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        uint32_t v = 0;
        if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (a == "--bus") bus_name = val();
        else if (a == "--signals") signals_path = val();
        else if (a == "--log") log_path = val();
        else if (a == "--dtc") dtcs.push_back(val());
        else if (a == "--set") sets.push_back(val());
        else if (a == "--quiet") quiet = true;
        else if (a == "--req" || a == "--resp" || a == "--func" || a == "--seed") {
            if (!hex_u32(val(), v)) { std::fprintf(stderr, "%s expects a hex number\n", a.c_str()); return 2; }
            if (a == "--req") cfg.request_id = v;
            else if (a == "--resp") cfg.response_id = v;
            else if (a == "--func") cfg.functional_id = v;
            else cfg.seed = v;
        } else if (a == "--period" || a == "--duration" || a == "--nvm-write-ms") {
            unsigned n = static_cast<unsigned>(std::strtoul(val().c_str(), nullptr, 10));
            if (a == "--period") cfg.broadcast_period_ms = n;
            else if (a == "--duration") duration = n;
            else cfg.nvm_write_ms = n;
        } else { std::fprintf(stderr, "unknown option %s (try --help)\n", a.c_str()); return 2; }
    }
    if (bus_name.empty()) { usage(); return 2; }

    std::unique_ptr<CanBus> bus;
    try {
        bus = open_socketcan(bus_name);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "cannot open the bus: %s\n", e.what());
        return 2;
    }
    SteadyClock clock;
    std::ofstream logfile;
    if (!log_path.empty()) {
        logfile.open(log_path);
        if (!logfile) { std::fprintf(stderr, "cannot write %s\n", log_path.c_str()); return 2; }
        bus = std::make_unique<LoggingBus>(std::move(bus), logfile, clock, bus_name);
    }

    Ecu ecu(*bus, clock, cfg);
    if (!signals_path.empty()) {
        std::ifstream in(signals_path);
        std::vector<std::string> errors;
        SignalTable t;
        if (!in || t.load(in, errors) == 0) { std::fprintf(stderr, "no usable signals in %s\n", signals_path.c_str()); return 2; }
        for (auto& e : errors) std::fprintf(stderr, "%s: %s\n", signals_path.c_str(), e.c_str());
        ecu.set_signals(std::move(t));
    }
    for (const std::string& d : dtcs) {
        auto eq = d.find('=');
        uint32_t code = 0, st = 0;
        if (eq == std::string::npos || !uds::parse_dtc(d.substr(0, eq), code) || !hex_u32(d.substr(eq + 1), st)) {
            std::fprintf(stderr, "--dtc expects CODE=STATUS, like P0217=09\n");
            return 2;
        }
        ecu.set_dtc_status(code, static_cast<uint8_t>(st));
    }
    for (const std::string& d : sets) {
        auto eq = d.find('=');
        if (eq == std::string::npos) { std::fprintf(stderr, "--set expects NAME=VALUE\n"); return 2; }
        ecu.override_signal(d.substr(0, eq), std::atof(d.c_str() + eq + 1));
    }
    uint32_t t0 = clock.now_ms();
    if (!quiet) ecu.set_trace([t0, &clock](const std::string& s) { std::printf("%6u ms  %s\n", clock.now_ms() - t0, s.c_str()); std::fflush(stdout); });

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::printf("ecu_sim on %s: requests 0x%X, responses 0x%X, functional 0x%X\n", bus_name.c_str(), cfg.request_id, cfg.response_id, cfg.functional_id);
    std::fflush(stdout);
    while (!g_stop && (duration == 0 || clock.now_ms() - t0 < duration * 1000u)) {
        ecu.poll();
        bus->wait(1);
    }
    std::puts("stopped");
    return 0;
}
