#include "cj4/pneumatics.h"

#include <algorithm>

#include "cj4/alerts.h"

namespace cj4 {
namespace {
constexpr double kServiceAirPsi = 23.0;    // PTM 9-4
constexpr double kEcsRegulatedPsi = 30.0;  // EST
constexpr double kValveSeconds = 2.0;      // EST
constexpr double kGroundTempErrorC = 5.0;  // PTM 9-4
constexpr double kMinPneumaticPsi = 5.0;   // EST, needed to move a pneumatic valve
}  // namespace

PneumaticSystem::PneumaticSystem(Breakers& cb)
    : valve_{cb.claim("ECS_VLV_L"), cb.claim("ECS_VLV_R")},
      leak_(cb.claim("LEAK_DET")),
      blower_(cb.claim("FRESH_AIR")) {}

void PneumaticSystem::update(double dt, const Context& c, BleedState& s) {
    updateLeaks(c, s);
    updateCabinValves(dt, c, s);
    s.source_not_norm = c.ctl.air.source != kSourceNorm;
    s.fresh_air_blower = c.ctl.air.source == kSourceFresh && c.cb.use(blower_);
    const double best = std::max(c.st.eng[kLeft].bleed_psi, c.st.eng[kRight].bleed_psi);
    s.service_air_psi = lag(s.service_air_psi, std::min(best, kServiceAirPsi), 0.5, dt);
}

void PneumaticSystem::updateLeaks(const Context& c, BleedState& s) {
    const bool powered = c.cb.use(leak_);
    const bool test = powered && c.ctl.alerts.system_test == kTestBleedLeak;
    bool wing_hot = false;
    for (const int i : kSides) {
        // A leak is only hot while its duct is pressurized, so the loop cools after shutoff.
        const bool duct = s.ecs_valve[i] > 0.1 || c.st.ice.wing_valve[i] > 0.1;
        const bool pylon = c.flt.side(Fault::PylonLeakL, i) && c.st.eng[i].bleed_psi > 5.0 && duct;
        const bool wing = c.flt.side(Fault::WingLeakL, i) && c.st.ice.wing_valve[i] > 0.1;
        s.pylon_leak[i] = powered && (pylon || test);
        s.wing_leak[i] = powered && (wing || test);
        wing_hot = wing_hot || s.wing_leak[i];
        s.monitor_fail[i] = !powered && c.st.eng[i].running;
        // Automatic closure only happens with SOURCE at NORM (PTM 9-5) and stays latched until
        // the crew cycles the knob, otherwise the valve would hunt as the duct cools.
        if (s.pylon_leak[i] && !test && c.ctl.air.source == kSourceNorm) s.leak_shutoff[i] = true;
        if (c.ctl.air.source == kSourceOff) s.leak_shutoff[i] = false;
    }
    if (wing_hot && !test) s.wing_leak_shutoff = true;
    if (!c.ctl.ice.wing_engine[kLeft] && !c.ctl.ice.wing_engine[kRight]) {
        s.wing_leak_shutoff = false;
    }
    s.tailcone_leak = powered && c.flt[Fault::TailconeLeak] && s.service_air_psi > 5.0;
}

void PneumaticSystem::updateCabinValves(double dt, const Context& c, BleedState& s) {
    const int source = c.ctl.air.source;
    const bool pitot = c.ctl.ice.pitot_static[0] || c.ctl.ice.pitot_static[1];
    const double error = c.st.ecs.cabin_target_c - c.st.ecs.cabin_temp_c;
    const bool ground_ok = pitot || error > kGroundTempErrorC;
    for (const int i : kSides) {
        const int own = i == kLeft ? kSourceL : kSourceR;
        bool open = source == own || source == kSourceNorm;
        if (source == kSourceNorm && c.st.gear.on_ground && !ground_ok) open = false;
        if (s.leak_shutoff[i]) open = false;
        // Closing takes electrical power; without it upstream pressure drives the valve open.
        const bool powered = c.cb.use(valve_[i], open ? 0.2 : 1.0);
        if (!powered || c.flt.side(Fault::EcsPrsovL, i)) open = true;
        const bool pressure = c.st.eng[i].bleed_psi > kMinPneumaticPsi;
        s.ecs_valve[i] =
            approach(s.ecs_valve[i], open && pressure ? 1.0 : 0.0, 1.0 / kValveSeconds, dt);
        s.ecs_psi[i] = std::min(c.st.eng[i].bleed_psi, kEcsRegulatedPsi) * s.ecs_valve[i];
    }
}

}  // namespace cj4
