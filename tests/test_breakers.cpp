// Every breaker has an owner, and pulling any one of them changes something the crew or the
// passengers could notice. Also throws random switch positions at the whole aircraft.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "cj4/registry.h"
#include "rig.h"

namespace cj4::test {
namespace {

std::vector<std::string> breakerIds() {
    std::vector<std::string> ids;
    const auto cb = Breakers::fromFile(CJ4_DATA_DIR "/breakers.csv");
    for (const Breaker& b : cb.all()) ids.push_back(b.id);
    return ids;
}

TEST(BreakerCoverage, EveryBreakerIsClaimedByASystem) {
    Rig r;
    for (const Breaker& b : r.ac.breakers().all()) EXPECT_TRUE(b.claimed) << b.id;
}

/// Turns on everything, so that every circuit has something to lose.
void busyControls(Rig& r) {
    Controls& k = r.ctl();
    k.ice.wing_engine = k.ice.tail_deice = {true, true};
    k.ice.wing_light = k.ice.wing_crossflow = true;
    k.fuel.boost_manual = {true, true};
    k.eng.ignition_manual = {true, true};
    k.lights =
        LightControls{1.0,  1.0,  {1.0, 1.0},  {0.8, 0.8},        {0.8, 0.8},     true, true,
                      true, true, kLdgLanding, kPassLightsSafety, kEmerLightsArm, true, true};
    k.surv.wxr_mode = 1;
    k.cabin.lavatory_light = k.cabin.coffee_maker = k.cabin.galley_outlet_in_use = true;
    k.cabin.lavatory_faucet = true;
    k.cabin.ac_outlets = {true, true};
    k.air.compressor_on = true;
    for (SeatControls& seat : k.cabin.seats) {
        seat.occupied = seat.reading_light = seat.table_light = seat.usb_in_use = true;
        seat.media_channel = 1;
    }
    r.st().av.xpdr.mode = 2;
}

/// Actions that only matter for one circuit, applied after the breaker is pulled.
void exercise(Rig& r, const std::string& id) {
    Controls& k = r.ctl();
    k.cabin.shades = 1.0;
    k.cabin.lavatory_flush = true;
    k.flt.aileron_trim = k.flt.rudder_trim = 1;
    k.flt.elevator_trim_pilot = -1;
    k.flt.flap_handle = 2;
    k.flt.speedbrake_handle = 1.0;
    k.flt.ground_spoiler_detent = true;
    k.fuel.transfer = kTransferFromLeft;
    if (id == "TRIM_PITCH_SEC") {
        k.flt.secondary_trim_enable = true;
        k.flt.elevator_trim_secondary = -1;
    }
    if (id == "FRESH_AIR") k.air.source = kSourceFresh;
    if (id == "TRU_CTL") k.elec.gen = {kGenOff, kGenOff};
    if (id == "START_CTL_L" || id == "START_CTL_R") {
        const std::size_t side = id.back() == 'L' ? 0 : 1;
        k.eng.run[side] = false;
        r.runFrozen(60.0);
        k.eng.run[side] = true;
        k.eng.start[side] = true;
    }
    if (id.rfind("FUEL_FW", 0) == 0 || id.rfind("HYD_FW", 0) == 0) {
        k.fire.engine_fire = {true, true};
    }
    if (id.rfind("FIRE_", 0) == 0) {
        r.ac.faults().set(Fault::FireL);
        r.ac.faults().set(Fault::FireR);
        k.fire.engine_fire = {true, true};
        r.runFrozen(1.0);
        k.fire.bottle = {id != "FIRE_EXT_R", id != "FIRE_EXT_L"};
    }
    if (id == "SMOKE_DET") r.ac.faults().set(Fault::SmokeAft);
    if (id == "STALL_WARN" || id.rfind("SHAKER", 0) == 0) r.env().aoa_deg = 15.8;
    if (id == "CABIN_DUMP") k.air.cabin_dump = true;
    if (id == "CABIN_ALT_MON" || id == "OXY_CTL") r.ac.faults().set(Fault::RapidDecompression);
    if (id == "OXY_IND") r.st().oxy.litres = 200.0;
    if (id == "HYD_IND") r.ac.faults().set(Fault::HydPumpL);
    if (id == "BATT_MON") r.ac.faults().set(Fault::BatteryModules4);
    if (id == "GEAR_CTL" || id == "GEAR_IND") k.gear.handle_down = true;
    if (id == "SQUAT_SW") r.env().wheel_on_ground = {true, true, true};
    if (id == "WS_ICE_LT") r.env().solar = 0.0;
    if (id == "BAGGAGE_LT") k.doors.nose_open = {true, true};
    if (id == "XPDR_2") r.st().av.xpdr.selected = 1;
    if (id == "AP_SERVO") {
        k.fgp.ap = true;
        r.runFrozen(0.1);
        k.fgp.ap = false;
    }
    // These valves are held closed by power, so the breaker only matters with the system off.
    if (id.rfind("ENG_AI", 0) == 0 || id.rfind("WING_AI", 0) == 0)
        k.ice.wing_engine = {false, false};
    if (id.rfind("ECS_VLV", 0) == 0) k.air.source = kSourceOff;
    // The two ignitors of an engine back each other up.
    if (id == "IGN_L_1") r.ac.breakers().set("IGN_L_2", false);
    if (id == "IGN_L_2") r.ac.breakers().set("IGN_L_1", false);
    if (id == "IGN_R_1") r.ac.breakers().set("IGN_R_2", false);
    if (id == "IGN_R_2") r.ac.breakers().set("IGN_R_1", false);
    if (id == "AV_DISPATCH") {
        k.elec = ElectricalControls{};
        k.elec.avionics = kAvionicsDispatch;
        k.eng.run = {false, false};
        r.runFrozen(60.0);
    }
    if (id == "ENTRY_LT") {
        k.cabin.entry_switch = true;
        r.runFrozen(0.2);
        k.cabin.entry_switch = false;
    }
    if (id.rfind("FADEC", 0) == 0) {  // the channel lives on its breaker once the PMA is lost
        r.ac.faults().set(Fault::PmaL);
        r.ac.faults().set(Fault::PmaR);
    }
    if (id == "LOW_FUEL") r.st().fuel.tank_lb = {120.0, 120.0};
    if (id == "FUEL_XFER") k.fuel.transfer = kTransferFromRight;
    if (id == "EMER_LT_CHG") r.st().elec.emer_light_pack = 0.3;
}

/// Seconds that a circuit needs to show its effect.
double settleSeconds(const std::string& id) {
    if (id == "EMER_LT_CHG") return 700.0;  // the packs take hours to charge
    if (id == "LOW_FUEL") return 40.0;      // debounce
    if (id == "DRAIN_HT") return 300.0;     // the drains freeze slowly
    return 12.0;
}

double altitudeFor(const std::string& id) {
    if (id == "CABIN_ALT_MON" || id == "OXY_CTL") return 25000.0;
    return id == "RADALT" ? 1500.0 : 9000.0;
}

bool airborneCircuit(const std::string& id) {
    for (const char* ground_only : {"START_CTL_L", "START_CTL_R", "AV_DISPATCH", "GND_SPOILER",
                                    "BRAKE_PUMP", "ANTISKID", "TRU_CTL", "BAGGAGE_LT"}) {
        if (id == ground_only) return false;
    }
    return true;
}

/// Runs the same scenario and returns every variable except the breaker's own.
std::vector<double> outcome(const std::string& id, bool pulled) {
    Rig r;
    r.model.isa_deviation_c = -10.0;
    if (airborneCircuit(id)) {
        r.flight(altitudeFor(id), 230.0);
        r.env().icing_severity = 0.3;
        r.env().gps_satellites = 9;
        for (auto& nav : r.env().nav) nav.valid = nav.gs_valid = true, nav.dme_nm = 12.0;
    } else {
        r.taxi();
    }
    busyControls(r);
    r.runFrozen(3.0);
    r.ac.breakers().set(id, !pulled);
    if (id == "BRAKE_PUMP") r.st().gear.accumulator_psi = 700.0;
    exercise(r, id);
    r.runFrozen(settleSeconds(id));
    const Registry registry(r.ac);
    std::vector<double> values;
    for (const Variable& v : registry.all()) {
        const bool state = v.name.rfind("cj4/state/", 0) == 0;
        // Bus voltages and generator loads move with any load, which would prove nothing.
        const bool electrical = v.name.rfind("cj4/state/elec/", 0) == 0;
        const bool relevant = id.rfind("GEN_CTL", 0) == 0 || id == "TRU_CTL" ||
                              id == "EMER_LT_CHG" || id == "BATT_MON" || id.rfind("START", 0) == 0;
        if (!state || !v.get || (electrical && !relevant)) continue;
        values.push_back(v.get());
    }
    return values;
}

class BreakerEffect : public testing::TestWithParam<std::string> {};

TEST_P(BreakerEffect, PullingItChangesSomething) {
    const auto normal = outcome(GetParam(), false);
    const auto pulled = outcome(GetParam(), true);
    ASSERT_EQ(normal.size(), pulled.size());
    double largest = 0.0;
    for (std::size_t i = 0; i < normal.size(); ++i) {
        const double scale = std::max({std::abs(normal[i]), std::abs(pulled[i]), 0.1});
        largest = std::max(largest, std::abs(normal[i] - pulled[i]) / scale);
    }
    EXPECT_GT(largest, 0.2);
}

INSTANTIATE_TEST_SUITE_P(All, BreakerEffect, testing::ValuesIn(breakerIds()),
                         [](const auto& test) { return test.param; });

/// Any mix of switches, breakers and failures must leave every number finite.
TEST(Robustness, RandomOperationStaysFinite) {
    for (unsigned seed = 1; seed <= 6; ++seed) {
        std::mt19937 random(seed);
        Rig r;
        if (seed % 2 == 0) {
            r.flight(5000.0 * seed, 300.0);
        } else {
            r.taxi();
        }
        const Registry registry(r.ac);
        std::vector<const Variable*> inputs;
        for (const Variable& v : registry.all()) {
            if (v.writable) inputs.push_back(&v);
        }
        std::uniform_int_distribution<std::size_t> pick(0, inputs.size() - 1);
        std::uniform_int_distribution<int> value(-2, 5);
        for (int i = 0; i < 1500; ++i) {
            inputs[pick(random)]->set(value(random));
            r.run(0.04);
        }
        for (const Variable& v : registry.all()) {
            if (!v.get) continue;
            EXPECT_TRUE(std::isfinite(v.get())) << v.name << " seed " << seed;
        }
    }
}

}  // namespace
}  // namespace cj4::test
