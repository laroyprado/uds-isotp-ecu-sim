// Test rig: one ECU and one tester on a simulated bus, with fault injectors on both sides.
#pragma once
#include <memory>

#include "udssim/client.hpp"
#include "udssim/ecu.hpp"
#include "udssim/fault_injector.hpp"
#include "udssim/sim_world.hpp"

namespace rig {

using namespace udssim;

struct Rig {
    SimWorld world;
    FaultInjector* ecu_faults = nullptr;     // damages what the ECU sends
    FaultInjector* tester_faults = nullptr;  // damages what the tester sends
    std::unique_ptr<CanBus> ecu_bus_owner, tester_bus_owner;
    std::unique_ptr<Ecu> ecu;
    std::unique_ptr<Client> client;
    std::unique_ptr<CanBus> sniffer;         // sees every frame, never sends

    explicit Rig(EcuConfig ecfg = {}, ClientConfig ccfg = {}) {
        auto e = std::make_unique<FaultInjector>(world.bus.connect("ecu"), world.clock);
        auto t = std::make_unique<FaultInjector>(world.bus.connect("tester"), world.clock);
        ecu_faults = e.get();
        tester_faults = t.get();
        ecu_bus_owner = std::move(e);
        tester_bus_owner = std::move(t);
        sniffer = world.bus.connect("sniffer");
        ecu = std::make_unique<Ecu>(*ecu_bus_owner, world.clock, ecfg);
        world.add_poller([this] { ecu->poll(); });
        client = std::make_unique<Client>(*tester_bus_owner, world.clock, ccfg, world.idle());
    }
};

inline EcuConfig quiet_ecu() {      // no periodic signal frames: easier to count frames in tests
    EcuConfig c;
    c.broadcast_period_ms = 0;
    return c;
}

}  // namespace rig
