// uds_cli: a UDS diagnostic client for the command line.
//   uds_cli --bus virtual -e "session 03" -e "read F190"      (starts an ECU simulator in the same process)
//   uds_cli --bus vcan0 --script session.txt                   (talks to ecu_sim or a real ECU over SocketCAN)
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "udssim/client.hpp"
#include "udssim/ecu.hpp"
#include "udssim/logging_bus.hpp"
#include "udssim/socketcan_bus.hpp"
#include "udssim/virtual_bus.hpp"

using namespace udssim;

namespace {

std::mutex g_out;
void say(const std::string& s) {
    std::lock_guard<std::mutex> lk(g_out);
    std::fputs((s + "\n").c_str(), stdout);
    std::fflush(stdout);
}

void usage() {
    std::puts(
        "usage: uds_cli [options] [-e COMMAND]... [--script FILE]\n"
        "  --bus NAME      virtual (default: ECU simulator in this process) or a SocketCAN interface such as vcan0\n"
        "  --tx ID --rx ID --func ID   CAN ids in hex (default 7E0, 7E8, 7DF)\n"
        "  --log FILE      write every frame this client sees in candump -L format\n"
        "  --ecu-trace     (virtual bus) also print what the simulated ECU receives and sends\n"
        "  --dtc CODE=ST   (virtual bus) preset a DTC status in the simulated ECU, e.g. P0217=09 (repeatable)\n"
        "  --signals FILE  (virtual bus) signal definitions for the simulated ECU\n"
        "  --set NAME=VAL  (virtual bus) pin a signal to a value, e.g. engine_rpm=2500 (repeatable)\n"
        "  --block-size N --st-min N   flow control to request when the ECU sends long answers\n"
        "  -e COMMAND      run a command (repeatable); without -e or --script, commands are read from stdin\n"
        "commands: session <01|02|03>, tp, read <did>..., write <did> <hex>, dtc [mask], dtc-count [mask],\n"
        "          dtc-supported, clear [group], unlock [level], reset [type], raw <hex>, func <hex>,\n"
        "          sleep <ms>, echo <text>, help, quit\n"
        "numbers are hex. The exit status is 1 if any request got no answer.");
}

bool hex_u32(const std::string& s, uint32_t& v) {
    char* end = nullptr;
    unsigned long x = std::strtoul(s.c_str(), &end, 16);
    if (s.empty() || *end) return false;
    v = static_cast<uint32_t>(x);
    return true;
}

// long answers are cut so that a 600 byte DID does not fill the screen
std::string short_hex(const std::vector<uint8_t>& v, size_t max = 24) {
    if (v.size() <= max) return uds::to_hex(v);
    return uds::to_hex(v.data(), max) + " ... (" + std::to_string(v.size()) + " bytes)";
}

std::string ascii_of(const uint8_t* d, size_t n) {
    std::string s;
    for (size_t i = 0; i < n; ++i) {
        if (d[i] < 0x20 || d[i] > 0x7E) return {};
        s += static_cast<char>(d[i]);
    }
    return s;
}

struct Runner {
    Client& c;
    int failures = 0;

    // prints the request, sends it, prints the answer
    Response ask(const std::vector<uint8_t>& req, bool functional = false) {
        say(std::string("  -> ") + (functional ? "[functional] " : "") + uds::to_hex(req));
        Response r = functional ? c.request_functional(req) : c.request(req);
        show(r);
        return r;
    }

    void show(const Response& r) {
        char t[32];
        std::snprintf(t, sizeof t, "%u ms", r.elapsed_ms);
        std::string extra;
        if (r.pending_count) extra = ", " + std::to_string(r.pending_count) + " x response pending";
        switch (r.status) {
        case Response::Status::Positive:
            say("  <- " + short_hex(r.data) + "   (positive, " + t + extra + ")");
            break;
        case Response::Status::Negative:
            say("  <- " + uds::to_hex(r.data) + "   (negative: " + uds::nrc_name(r.nrc) + ", " + t + extra + ")");
            break;
        default:
            say("  !! " + r.describe() + "   (" + t + extra + ")");
            ++failures;
        }
    }

    void run_raw(const std::vector<uint8_t>& req, bool functional = false) {
        Response r = ask(req, functional);
        if (r.status == Response::Status::Positive) interpret(req, r);
    }

    // a short human readable line under the answer
    void interpret(const std::vector<uint8_t>& req, const Response& r) {
        const auto& d = r.data;
        switch (req[0]) {
        case 0x10:
            if (d.size() >= 6) say("     session " + std::string(uds::session_name(d[1])) + ", P2 " + std::to_string(d[2] << 8 | d[3]) +
                                   " ms, P2* " + std::to_string((d[4] << 8 | d[5]) * 10) + " ms");
            break;
        case 0x22:
            for (size_t i = 1; i + 2 <= d.size();) {   // the answer does not carry lengths: only the single DID case is decoded
                if (req.size() == 3 && d.size() > 3) {
                    std::string a = ascii_of(d.data() + 3, d.size() - 3);
                    char b[32];
                    std::snprintf(b, sizeof b, "     DID %02X%02X: ", d[1], d[2]);
                    size_t n = d.size() - 3;
                    std::string shown = !a.empty() ? "\"" + a + "\"" : n <= 8 ? uds::to_hex(d.data() + 3, n) : std::to_string(n) + " bytes";
                    say(std::string(b) + shown);
                }
                break;
            }
            break;
        case 0x19:
            if (d.size() >= 2 && d[1] == 0x01 && d.size() == 6) say("     " + std::to_string(d[4] << 8 | d[5]) + " DTC(s) match");
            if (d.size() >= 3 && (d[1] == 0x02 || d[1] == 0x0A))
                for (const Dtc& t : Client::parse_dtc_records(r)) {
                    char b[64];
                    std::snprintf(b, sizeof b, "     %s  status 0x%02X", uds::dtc_to_string(t.code).c_str(), t.status);
                    say(b);
                }
            break;
        }
    }

    // returns false for "quit"
    bool command(const std::string& line_in) {
        std::string line = line_in;
        if (auto h = line.find('#'); h != std::string::npos) line.erase(h);
        std::istringstream ss(line);
        std::vector<std::string> w;
        for (std::string t; ss >> t;) w.push_back(t);
        if (w.empty()) return true;
        const std::string& cmd = w[0];
        say("uds> " + line_in);

        auto need = [&](size_t n) {
            if (w.size() < n) { say("  usage error: see 'help'"); ++failures; return false; }
            return true;
        };
        auto num = [&](size_t i, uint32_t& v) {
            if (!hex_u32(w[i], v)) { say("  not a hex number: " + w[i]); ++failures; return false; }
            return true;
        };
        uint32_t v = 0;
        if (cmd == "quit" || cmd == "exit") return false;
        if (cmd == "help") { usage(); return true; }
        if (cmd == "echo") { say("  " + line.substr(line.find("echo") + 4)); return true; }
        if (cmd == "sleep") {
            if (need(2) && num(1, v)) std::this_thread::sleep_for(std::chrono::milliseconds(v));
            return true;
        }
        if (cmd == "session") { if (need(2) && num(1, v)) run_raw({0x10, static_cast<uint8_t>(v)}); }
        else if (cmd == "tp") run_raw({0x3E, 0x00});
        else if (cmd == "read") {
            if (!need(2)) return true;
            std::vector<uint8_t> req{0x22};
            for (size_t i = 1; i < w.size(); ++i) {
                if (!num(i, v)) return true;
                req.push_back(static_cast<uint8_t>(v >> 8));
                req.push_back(static_cast<uint8_t>(v));
            }
            run_raw(req);
        } else if (cmd == "write") {
            if (!need(3) || !num(1, v)) return true;
            std::vector<uint8_t> data;
            std::string rest;
            for (size_t i = 2; i < w.size(); ++i) rest += w[i];
            if (!uds::parse_hex(rest, data)) { say("  bad hex data"); ++failures; return true; }
            std::vector<uint8_t> req{0x2E, static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)};
            req.insert(req.end(), data.begin(), data.end());
            run_raw(req);
        } else if (cmd == "dtc") {
            v = 0xFF;
            if (w.size() > 1 && !num(1, v)) return true;
            run_raw({0x19, 0x02, static_cast<uint8_t>(v)});
        } else if (cmd == "dtc-count") {
            v = 0xFF;
            if (w.size() > 1 && !num(1, v)) return true;
            run_raw({0x19, 0x01, static_cast<uint8_t>(v)});
        } else if (cmd == "dtc-supported") run_raw({0x19, 0x0A});
        else if (cmd == "clear") {
            v = 0xFFFFFF;
            if (w.size() > 1 && !num(1, v)) return true;
            run_raw({0x14, static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)});
        } else if (cmd == "reset") {
            v = 1;
            if (w.size() > 1 && !num(1, v)) return true;
            run_raw({0x11, static_cast<uint8_t>(v)});
        } else if (cmd == "unlock") {
            v = 1;
            if (w.size() > 1 && !num(1, v)) return true;
            Response seed = ask({0x27, static_cast<uint8_t>(v * 2 - 1)});
            if (seed.status != Response::Status::Positive || seed.data.size() != 6) return true;
            uint32_t s = static_cast<uint32_t>(seed.data[2]) << 24 | static_cast<uint32_t>(seed.data[3]) << 16 | static_cast<uint32_t>(seed.data[4]) << 8 | seed.data[5];
            if (s == 0) { say("     seed is zero: already unlocked"); return true; }
            uint32_t k = uds::compute_key(s);
            std::vector<uint8_t> req{0x27, static_cast<uint8_t>(v * 2), static_cast<uint8_t>(k >> 24), static_cast<uint8_t>(k >> 16),
                                     static_cast<uint8_t>(k >> 8), static_cast<uint8_t>(k)};
            ask(req);
        } else if (cmd == "raw" || cmd == "func") {
            std::string rest;
            for (size_t i = 1; i < w.size(); ++i) rest += w[i];
            std::vector<uint8_t> req;
            if (!uds::parse_hex(rest, req) || req.empty()) { say("  bad hex data"); ++failures; return true; }
            run_raw(req, cmd == "func");
        } else {
            say("  unknown command (try 'help')");
            ++failures;
        }
        return true;
    }
};

}  // namespace

int main(int argc, char** argv) {
    std::string bus_name = "virtual", log_path, script, signals_path;
    std::vector<std::string> commands, dtcs, sets;
    ClientConfig cc;
    bool ecu_trace = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        uint32_t v = 0;
        if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (a == "--bus") bus_name = val();
        else if (a == "--tx" || a == "--rx" || a == "--func" || a == "--block-size" || a == "--st-min") {
            if (!hex_u32(val(), v)) { std::fprintf(stderr, "%s expects a hex number\n", a.c_str()); return 2; }
            if (a == "--tx") cc.request_id = v;
            else if (a == "--rx") cc.response_id = v;
            else if (a == "--func") cc.functional_id = v;
            else if (a == "--block-size") cc.block_size = static_cast<uint8_t>(v);
            else cc.st_min = static_cast<uint8_t>(v);
        }
        else if (a == "--log") log_path = val();
        else if (a == "--script") script = val();
        else if (a == "--signals") signals_path = val();
        else if (a == "--dtc") dtcs.push_back(val());
        else if (a == "--set") sets.push_back(val());
        else if (a == "--ecu-trace") ecu_trace = true;
        else if (a == "-e") commands.push_back(val());
        else { std::fprintf(stderr, "unknown option %s (try --help)\n", a.c_str()); return 2; }
    }

    SteadyClock clock;
    std::unique_ptr<VirtualBus> vbus;
    std::unique_ptr<CanBus> tester_bus;
    std::unique_ptr<CanBus> ecu_bus;
    std::unique_ptr<Ecu> ecu;
    std::thread ecu_thread;
    std::atomic<bool> stop{false};

    try {
        if (bus_name == "virtual") {
            vbus = std::make_unique<VirtualBus>(true);
            tester_bus = vbus->connect("tester");
            ecu_bus = vbus->connect("ecu");
        } else {
            tester_bus = open_socketcan(bus_name);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "cannot open the bus: %s\n", e.what());
        return 2;
    }

    std::ofstream logfile;
    if (!log_path.empty()) {
        logfile.open(log_path);
        if (!logfile) { std::fprintf(stderr, "cannot write %s\n", log_path.c_str()); return 2; }
        tester_bus = std::make_unique<LoggingBus>(std::move(tester_bus), logfile, clock, bus_name == "virtual" ? "virtual0" : bus_name);
    }

    if (vbus) {
        EcuConfig ec;
        ec.request_id = cc.request_id;
        ec.response_id = cc.response_id;
        ec.functional_id = cc.functional_id;
        ecu = std::make_unique<Ecu>(*ecu_bus, clock, ec);
        if (!signals_path.empty()) {
            std::ifstream in(signals_path);
            std::vector<std::string> errors;
            SignalTable t;
            if (!in || t.load(in, errors) == 0) { std::fprintf(stderr, "no usable signals in %s\n", signals_path.c_str()); return 2; }
            for (auto& e : errors) std::fprintf(stderr, "%s: %s\n", signals_path.c_str(), e.c_str());
            ecu->set_signals(std::move(t));
        }
        for (const std::string& d : dtcs) {
            auto eq = d.find('=');
            uint32_t code = 0, st = 0;
            if (eq == std::string::npos || !uds::parse_dtc(d.substr(0, eq), code) || !hex_u32(d.substr(eq + 1), st)) {
                std::fprintf(stderr, "--dtc expects CODE=STATUS, like P0217=09\n");
                return 2;
            }
            ecu->set_dtc_status(code, static_cast<uint8_t>(st));
        }
        for (const std::string& d : sets) {
            auto eq = d.find('=');
            if (eq == std::string::npos) { std::fprintf(stderr, "--set expects NAME=VALUE\n"); return 2; }
            ecu->override_signal(d.substr(0, eq), std::atof(d.c_str() + eq + 1));
        }
        if (ecu_trace) {
            uint32_t t0 = clock.now_ms();
            ecu->set_trace([t0, &clock](const std::string& s) {
                char b[24];
                std::snprintf(b, sizeof b, "ecu |%6u ms  ", clock.now_ms() - t0);
                say(std::string(b) + s);
            });
        }
        ecu_thread = std::thread([&] {
            while (!stop) {
                ecu->poll();
                ecu_bus->wait(1);
            }
        });
    }

    Client client(*tester_bus, clock, cc);
    Runner run{client};
    if (!script.empty()) {
        std::ifstream in(script);
        if (!in) { std::fprintf(stderr, "cannot read %s\n", script.c_str()); stop = true; if (ecu_thread.joinable()) ecu_thread.join(); return 2; }
        for (std::string l; std::getline(in, l);) if (!run.command(l)) break;
    }
    for (const std::string& c : commands) if (!run.command(c)) break;
    if (script.empty() && commands.empty()) {
        for (std::string l; std::getline(std::cin, l);) if (!run.command(l)) break;
    }

    stop = true;
    if (ecu_thread.joinable()) ecu_thread.join();
    return run.failures ? 1 : 0;
}
