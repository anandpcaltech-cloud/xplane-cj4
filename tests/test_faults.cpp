// Every failure in the list must change something outside its own switch.
#include <gtest/gtest.h>

#include <cmath>

#include "cj4/registry.h"
#include "rig.h"

namespace cj4::test {
namespace {

bool startsWith(std::string_view text, std::string_view prefix) {
    return text.substr(0, prefix.size()) == prefix;
}

/// Puts the aircraft where the failed part is in use.
void prepare(Rig& r, std::string_view name) {
    Controls& k = r.ctl();
    const bool start = startsWith(name, "HotStart") || startsWith(name, "Ignition") ||
                       startsWith(name, "StarterStuck");
    const bool ground = start || startsWith(name, "Squat") || startsWith(name, "Antiskid") ||
                        startsWith(name, "BrakePump") || startsWith(name, "GroundSpoiler");
    if (start) {
        k.elec.battery = kBattOn;
        k.elec.gen = {kGenOn, kGenOn};
        k.eng.run = {true, true};
        r.runFrozen(1.0);
        k.eng.start[name.back() == 'L' ? 0 : 1] = true;
        return;
    }
    if (ground) {
        r.taxi();
    } else {
        r.flight(startsWith(name, "Rapid") || startsWith(name, "Cabin") ? 30000.0 : 2000.0, 230.0);
    }
    k.ice.wing_engine = k.ice.tail_deice = {true, true};
    k.fuel.boost_manual = {true, true};
    k.gear.handle_down = true;
    k.flt.flap_handle = 1;
    k.flt.speedbrake_handle = 1.0;
    k.flt.ground_spoiler_detent = true;
    k.flt.elevator_trim_pilot = 1;
    k.air.compressor_on = true;
    r.st().av.xpdr.mode = 2;
    if (startsWith(name, "BatteryOvertemp")) k.elec.battery_type = kNickelCadmium;
    if (startsWith(name, "Tru")) k.elec.gen = {kGenOff, kGenOff};
    if (startsWith(name, "BrakePump")) r.st().gear.accumulator_psi = 700.0;
    if (startsWith(name, "FuelTransfer")) {
        r.st().fuel.tank_lb = {2000.0, 1500.0};
        k.fuel.transfer = kTransferFromLeft;
        r.runFrozen(5.0);
        k.fuel.transfer = kTransferOff;
    }
    if (startsWith(name, "Pma")) {  // the buses back the alternator up
        for (const char* id : {"FADEC_L_A", "FADEC_L_B", "FADEC_R_A", "FADEC_R_B"}) {
            r.ac.breakers().set(id, false);
        }
    }
    if (startsWith(name, "Ejector")) k.fuel.boost_manual = {false, false};
    if (startsWith(name, "EcsPrsov")) k.air.source = kSourceOff;
    if (startsWith(name, "FireBottle")) r.st().fire.bottle_charge = 0.95;
}

std::vector<double> outcome(std::size_t fault, bool active) {
    Rig r;
    prepare(r, kFaultNames[fault]);
    if (active) r.ac.faults().set(static_cast<Fault>(fault));
    r.runFrozen(1.0);
    r.ctl().eng.start = {false, false};
    const bool leak = kFaultNames[fault].find("Leak") != std::string_view::npos;
    const bool slow = leak || startsWith(kFaultNames[fault], "Oil");
    const bool brief = startsWith(kFaultNames[fault], "HotStart");  // over once the engine idles
    r.runFrozen(slow ? 120.0 : brief ? 14.0 : 30.0);
    const Registry registry(r.ac);
    std::vector<double> values;
    for (const Variable& v : registry.all()) {
        if (v.get && startsWith(v.name, "cj4/state/")) values.push_back(v.get());
    }
    values.push_back(static_cast<double>(r.st().alerts.lines.size()));
    return values;
}

class FaultEffect : public testing::TestWithParam<std::size_t> {};

TEST_P(FaultEffect, ChangesTheAircraft) {
    const auto normal = outcome(GetParam(), false);
    const auto failed = outcome(GetParam(), true);
    double largest = 0.0;
    for (std::size_t i = 0; i < normal.size(); ++i) {
        const double scale = std::max({std::abs(normal[i]), std::abs(failed[i]), 0.1});
        largest = std::max(largest, std::abs(normal[i] - failed[i]) / scale);
    }
    EXPECT_GT(largest, 0.04);
}

INSTANTIATE_TEST_SUITE_P(All, FaultEffect, testing::Range(std::size_t{0}, kFaultCount),
                         [](const auto& test) { return std::string(kFaultNames[test.param]); });

}  // namespace
}  // namespace cj4::test
