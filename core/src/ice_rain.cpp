#include "cj4/ice_rain.h"

#include <algorithm>

#include "cj4/alerts.h"

namespace cj4 {
namespace {

// PTM chapter 10
constexpr double kColdCheckSeconds = 60.0;
constexpr double kInletFlightSeconds = 150.0;
constexpr double kWingMinC = 20.0;
constexpr double kWingRiseC = 10.0;
constexpr double kWingSkinOvertempC = 65.0;
constexpr double kSupplyOvertempC = 287.0;
constexpr double kSupplyOvertempNowC = 304.0;
constexpr double kXflowOvertempC = 310.0;
constexpr double kXflowOvertempNowC = 343.0;
constexpr double kInletMinC = 22.0;
constexpr double kInletRiseC = 15.0;
constexpr double kWindshieldOvertempC = 68.0;
constexpr double kWindshieldResetC = 46.0;
constexpr double kBootSeconds = 6.0;
constexpr double kBootCycleSeconds = 120.0;
constexpr double kBootMinPsi = 16.0;
constexpr double kTailMinOatC = -30.0;

// Estimates
constexpr double kValveSeconds = 2.0;
constexpr double kWingTau = 14.0;
constexpr double kInletTau = 12.0;
constexpr double kWindshieldSetC = 43.0;
constexpr double kWindshieldTau = 90.0;
constexpr double kDrainFreezeSeconds = 900.0;  // EST
constexpr double kIcePerSecond = 1.0 / 240.0;

bool icing(const Env& env) {
    return env.icing_severity > 0.01 && env.oat_c < 5.0;
}

double bleedFlow(double psi) {
    return clamp01((psi - 10.0) / 45.0);
}

}  // namespace

IceRainSystem::IceRainSystem(Breakers& cb)
    : wing_ctl_{cb.claim("WING_AI_L"), cb.claim("WING_AI_R")},
      engine_ctl_{cb.claim("ENG_AI_L"), cb.claim("ENG_AI_R")},
      crossflow_(cb.claim("WING_XFLOW")),
      pitot_{cb.claim("PITOT_HT_1"), cb.claim("PITOT_HT_2"), cb.claim("PITOT_HT_STBY")},
      static_{cb.claim("STATIC_HT_1"), cb.claim("STATIC_HT_2")},
      aoa_(cb.claim("AOA_HT")),
      t2_{cb.claim("T2_HT_L"), cb.claim("T2_HT_R")},
      tail_{cb.claim("TAIL_DEICE_L"), cb.claim("TAIL_DEICE_R")},
      drain_(cb.claim("DRAIN_HT")),
      ice_light_(cb.claim("WS_ICE_LT")) {}

void IceRainSystem::update(double dt, const Context& c, IceState& s) {
    const bool xflow = c.ctl.ice.wing_crossflow && c.cb.use(crossflow_);
    s.crossflow_valve = approach(s.crossflow_valve, xflow ? 1.0 : 0.0, 1.0 / kValveSeconds, dt);
    for (const int i : kSides) {
        updateWing(dt, c, s, i);
        updateInlet(dt, c, s, i);
        updateWindshield(dt, c, s, i);
    }
    updateSensors(dt, c, s);
    updateTail(dt, c, s);
    updateAccretion(dt, c, s);
    s.ice_light = c.cb.use(ice_light_) && c.env.solar < 0.2;
}

void IceRainSystem::updateWing(double dt, const Context& c, IceState& s, int side) {
    const EngineState& eng = c.st.eng[side];
    const bool on = c.ctl.ice.wing_engine[side];
    if (on && !s.wing_on[side]) {
        wing_on_seconds_[side] = 0.0;
        wing_start_temp_[side] = s.wing_temp_c[side];
    }
    s.wing_on[side] = on;
    wing_on_seconds_[side] += dt;

    // Supply duct overtemperature closes the valve until it cools (PTM 10-6).
    const bool crossed = s.crossflow_valve > 0.5;
    const double slow = crossed ? kXflowOvertempC : kSupplyOvertempC;
    const double fast = crossed ? kXflowOvertempNowC : kSupplyOvertempNowC;
    const double duct = s.wing_supply_temp_c[side];
    if (wing_supply_overtemp_[side].update(duct > slow, 20.0, dt) || duct > fast) {
        wing_supply_trip_[side] = true;
    }
    if (duct < slow - 40.0) wing_supply_trip_[side] = false;
    s.wing_overtemp[side] = wing_supply_trip_[side] || s.wing_temp_c[side] > kWingSkinOvertempC;

    bool open = on && !s.wing_overtemp[side] && !c.st.bleed.wing_leak_shutoff &&
                !c.st.bleed.leak_shutoff[side];
    // Power holds the valve closed, so a pulled breaker opens it.
    if (!c.cb.use(wing_ctl_[side], open ? 0.2 : 1.0)) open = true;
    if (c.flt.side(Fault::WingAiPrsovL, side)) open = false;
    const bool pressure = eng.bleed_psi > 5.0;
    s.wing_valve[side] =
        approach(s.wing_valve[side], open && pressure ? 1.0 : 0.0, 1.0 / kValveSeconds, dt);

    const double own = s.wing_valve[side] * bleedFlow(eng.bleed_psi);
    const double other =
        s.crossflow_valve * s.wing_valve[1 - side] * bleedFlow(c.st.eng[1 - side].bleed_psi);
    const double flow = std::max(own, 0.8 * other);
    const double ambient = c.env.oat_c + ramRiseC(c.env.tas_kt);
    const double cooling = c.st.gear.on_ground ? 1.0 : 1.25;
    s.wing_temp_c[side] = lag(s.wing_temp_c[side], ambient + 75.0 * flow / cooling, kWingTau, dt);
    s.wing_supply_temp_c[side] =
        lag(s.wing_supply_temp_c[side], flow > 0.02 ? 150.0 + 105.0 * flow : ambient, 10.0, dt);

    const bool cold = s.wing_temp_c[side] < kWingMinC;
    const bool rose = s.wing_temp_c[side] - wing_start_temp_[side] > kWingRiseC;
    const bool checked = wing_on_seconds_[side] > kColdCheckSeconds;
    const bool warm = !cold && (rose || !c.st.gear.on_ground || wing_start_temp_[side] > 10.0);
    wing_cold_seconds_[side] = on && cold && checked ? wing_cold_seconds_[side] + dt : 0.0;
    s.wing_cold_cyan[side] = on && !checked && !warm;
    s.wing_cold_amber[side] = on && checked && cold;
}

void IceRainSystem::updateInlet(double dt, const Context& c, IceState& s, int side) {
    const EngineState& eng = c.st.eng[side];
    const bool on = c.ctl.ice.wing_engine[side] || c.ctl.ice.engine_only[side];
    if (on && !s.engine_on[side]) {
        engine_on_seconds_[side] = 0.0;
        engine_start_temp_[side] = s.inlet_temp_c[side];
    }
    s.engine_on[side] = on;
    engine_on_seconds_[side] += dt;

    bool open = on;
    if (!c.cb.use(engine_ctl_[side], open ? 0.2 : 1.0)) open = true;
    if (c.flt.side(Fault::EngAiPrsovL, side)) open = false;
    const bool pressure = eng.bleed_psi > 5.0;
    s.engine_valve[side] =
        approach(s.engine_valve[side], open && pressure ? 1.0 : 0.0, 1.0 / kValveSeconds, dt);
    const double ambient = c.env.oat_c + ramRiseC(c.env.tas_kt);
    const double heat = 45.0 + 70.0 * bleedFlow(eng.bleed_psi);
    s.inlet_temp_c[side] =
        lag(s.inlet_temp_c[side], ambient + s.engine_valve[side] * heat, kInletTau, dt);

    const double limit = c.st.gear.on_ground ? kColdCheckSeconds : kInletFlightSeconds;
    const bool checked = engine_on_seconds_[side] > limit;
    const bool cold = s.inlet_temp_c[side] < kInletMinC;
    const bool rose = s.inlet_temp_c[side] - engine_start_temp_[side] > kInletRiseC;
    s.engine_cold_cyan[side] = on && !checked && (cold || !rose) && c.st.gear.on_ground;
    s.engine_cold_amber[side] = on && checked && cold;
}

void IceRainSystem::updateWindshield(double dt, const Context& c, IceState& s, int side) {
    const bool zone_failed = c.flt.side(Fault::WindshieldZoneL, side);
    const bool power = c.st.elec.windshield_ac[side];
    const bool heating = power && !zone_failed;
    const bool runaway = c.flt.side(Fault::WindshieldOverheatL, side) && power;
    const double ambient = c.env.oat_c + 0.8 * ramRiseC(c.env.tas_kt);
    const double cabin = lerp(ambient, c.st.ecs.cockpit_temp_c, 0.4);
    const double target = runaway ? 90.0 : heating ? std::max(kWindshieldSetC, cabin) : cabin;
    s.windshield_temp_c[side] = lag(s.windshield_temp_c[side], target, kWindshieldTau, dt);

    const bool test = c.ctl.alerts.system_test == kTestWindshield;
    s.windshield_heat_fail[side] = !heating || test;
    if (s.windshield_temp_c[side] > kWindshieldOvertempC || test)
        s.windshield_overtemp[side] = true;
    if (s.windshield_temp_c[side] < kWindshieldResetC && !test) s.windshield_overtemp[side] = false;
}

void IceRainSystem::updateSensors(double dt, const Context& c, IceState& s) {
    const bool heat_1 = c.ctl.ice.pitot_static[0];
    const bool heat_2 = c.ctl.ice.pitot_static[1];
    const std::array<bool, 3> selected{heat_1, heat_2, heat_1};
    const std::array<Fault, 3> faults{Fault::PitotHeatL, Fault::PitotHeatR, Fault::PitotHeatStby};
    for (std::size_t i = 0; i < selected.size(); ++i) {
        const bool drawing = selected[i] && c.cb.use(pitot_[i]) && !c.flt[faults[i]];
        s.pitot_cold[i] = !drawing;
        const bool building = icing(c.env) && !drawing;
        const double rate = building ? 2.5 * kIcePerSecond * c.env.icing_severity : -1.0 / 20.0;
        s.pitot_ice[i] = clamp01(s.pitot_ice[i] + rate * dt);
    }
    // The static ports are heated with their pitot tube; ice there is not modelled separately.
    if (heat_1 && !c.cb.use(static_[0])) s.pitot_cold[0] = true;
    if (heat_2 && !c.cb.use(static_[1])) s.pitot_cold[1] = true;
    s.aoa_heat_fail = heat_2 && (!c.cb.use(aoa_) || c.flt[Fault::AoaHeat]);
    const bool drains_heated = (heat_1 || heat_2) && c.cb.use(drain_);
    const bool freezing = !drains_heated && c.env.oat_c + ramRiseC(c.env.tas_kt) < 0.0;
    s.drain_ice = clamp01(s.drain_ice + (freezing ? 1.0 / kDrainFreezeSeconds : -1.0 / 120.0) * dt);
    for (const int i : kSides) {
        const bool powered = !s.engine_on[i] || c.cb.use(t2_[i]);
        s.t2_heat_fail[i] = !powered || c.flt.side(Fault::T2HeatL, i);
    }
}

void IceRainSystem::updateTail(double dt, const Context& c, IceState& s) {
    const Pair<bool>& selected = c.ctl.ice.tail_deice;
    const bool any = selected[kLeft] || selected[kRight];
    tail_cycle_seconds_ = any ? tail_cycle_seconds_ + dt : 0.0;
    if (tail_cycle_seconds_ >= kBootCycleSeconds) tail_cycle_seconds_ -= kBootCycleSeconds;
    s.tail_deice_on = selected[kLeft] && selected[kRight];
    const bool test = c.ctl.alerts.system_test == kTestTailDeice;

    for (const int i : kSides) {
        const double start = i == kLeft ? 0.0 : kBootSeconds;
        const bool window = selected[i] && tail_cycle_seconds_ > start &&
                            tail_cycle_seconds_ <= start + kBootSeconds;
        const bool powered = selected[i] && c.cb.use(tail_[i], window ? 1.0 : 0.2);
        const bool inflate = window && powered && !c.flt.side(Fault::TailBootL, i);
        const double target = inflate ? std::max(0.0, c.st.bleed.service_air_psi - 3.0) : 0.0;
        s.boot_psi[i] = lag(s.boot_psi[i], target, 0.7, dt);
        // The pressure switch is read near the end of the inflation window.
        const bool sampled = window && tail_cycle_seconds_ > start + kBootSeconds - 0.5;
        if (sampled) tail_fault_seconds_[i] = s.boot_psi[i] < kBootMinPsi ? 1.0 : 0.0;
        if (!selected[i]) tail_fault_seconds_[i] = 0.0;
        const bool unpowered = selected[i] && !powered;
        s.tail_deice_fail[i] = test || unpowered || tail_fault_seconds_[i] > 0.0 ||
                               (selected[i] && c.env.oat_c < kTailMinOatC);
        if (s.boot_psi[i] > 12.0) {
            s.tail_ice[i] = std::max(0.02 * (icing(c.env) ? 1.0 : 0.0), s.tail_ice[i] - 0.6 * dt);
        }
    }
}

void IceRainSystem::updateAccretion(double dt, const Context& c, IceState& s) {
    const bool building = icing(c.env) && !c.st.gear.on_ground;
    const double growth = building ? kIcePerSecond * c.env.icing_severity * dt : 0.0;
    const double melt = c.env.oat_c + ramRiseC(c.env.tas_kt) > 2.0 ? dt / 120.0 : 0.0;
    const auto accrete = [&](double& ice, double heat_c) {
        const bool heated = heat_c > 5.0;
        ice = clamp01(ice + (heated ? -dt / 25.0 : growth - melt));
    };
    for (const int i : kSides) {
        accrete(s.wing_ice[i], s.wing_temp_c[i]);
        accrete(s.inlet_ice[i], s.inlet_temp_c[i]);
        accrete(s.windshield_ice[i], s.windshield_temp_c[i]);
        s.tail_ice[i] = clamp01(s.tail_ice[i] + growth - melt);
    }
}

}  // namespace cj4
