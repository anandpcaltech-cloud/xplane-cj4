#include "cj4/hydraulics.h"

#include <algorithm>

namespace cj4 {
namespace {
constexpr double kLowPsi = 2200.0;             // PTM table 13-1
constexpr double kHighPsi = 3400.0;            // PTM table 13-1
constexpr double kReservoirRunningPsi = 50.0;  // PTM 13-1
constexpr double kReservoirRestPsi = 4.0;      // PTM 13-1
constexpr double kReservoirCapacity = 335.0;   // PTM 13-1

constexpr double kPumpPsi = 3000.0;          // EST
constexpr double kOverPressurePsi = 3700.0;  // EST
constexpr double kPumpMinN2 = 8.0;           // EST
constexpr double kVolumeLowCuin = 110.0;     // EST
constexpr double kPumpStarvedCuin = 25.0;    // EST
constexpr double kLeakCuinPerSec = 1.5;      // EST
constexpr double kDemandDropPsi = 700.0;     // EST, one pump at full demand
constexpr double kValveSeconds = 1.5;        // EST
}  // namespace

HydraulicSystem::HydraulicSystem(Breakers& cb)
    : firewall_{cb.claim("HYD_FW_L"), cb.claim("HYD_FW_R")}, indication_(cb.claim("HYD_IND")) {}

void HydraulicSystem::update(double dt, const Context& c, HydraulicState& s) {
    // Consumers: moving gear, flaps, speed brakes and spoilers all take flow.
    const auto& gear = c.st.gear;
    const auto& flt = c.st.flt;
    const bool flaps_moving = std::abs(flt.flap_deg - flt.flap_target_deg) > 0.5;
    s.flow_demand = clamp01((gear.valve != 0 ? 0.7 : 0.0) + (flaps_moving ? 0.35 : 0.0) +
                            (flt.speedbrakes_extended ? 0.05 : 0.0));

    const bool indicated = c.cb.use(indication_);
    for (const int i : kSides) {
        const bool shut = c.ctl.hyd.shutoff[i] || c.st.fire.shutoff_commanded[i];
        const double target = shut ? 0.0 : 1.0;
        if (s.firewall_valve[i] != target && c.cb.use(firewall_[i])) {
            s.firewall_valve[i] = approach(s.firewall_valve[i], target, 1.0 / kValveSeconds, dt);
        }
        const double speed = clamp01((c.st.eng[i].acc_n2 - kPumpMinN2) / 25.0);
        const bool wet = s.fluid_cuin > kPumpStarvedCuin && s.firewall_valve[i] > 0.1;
        const bool healthy = !c.flt.side(Fault::HydPumpL, i);
        const double rated = c.flt[Fault::HydOverpressure] ? kOverPressurePsi : kPumpPsi;
        const int pumps = (c.st.eng[0].acc_n2 > 40.0 ? 1 : 0) + (c.st.eng[1].acc_n2 > 40.0 ? 1 : 0);
        const double drop = s.flow_demand * kDemandDropPsi / std::max(1, pumps);
        const double psi = wet && healthy ? std::max(0.0, rated * speed - drop) : 0.0;
        s.pump_psi[i] = lag(s.pump_psi[i], psi, psi > s.pump_psi[i] ? 0.6 : 1.5, dt);
        // The transducers need power; without it there is nothing to compare against the limits.
        s.low_pressure[i] = indicated && s.pump_psi[i] < kLowPsi;
        s.high_pressure[i] = indicated && s.pump_psi[i] > kHighPsi;
    }
    const double supply = std::max(s.pump_psi[kLeft], s.pump_psi[kRight]);
    s.system_psi = lag(s.system_psi, supply, supply > s.system_psi ? 0.3 : 4.0, dt);
    s.reservoir_psi = lag(
        s.reservoir_psi, s.system_psi > 1000.0 ? kReservoirRunningPsi : kReservoirRestPsi, 1.0, dt);
    if (c.flt[Fault::HydLeak] && s.system_psi > 200.0) {
        s.fluid_cuin = std::max(0.0, s.fluid_cuin - kLeakCuinPerSec * dt);
    }
    if (c.st.gear.on_ground) {
        s.fluid_cuin =
            std::clamp(s.fluid_cuin + c.ctl.hyd.service_fluid * dt, 0.0, kReservoirCapacity);
    }
    s.volume_low = s.fluid_cuin < kVolumeLowCuin;
}

}  // namespace cj4
