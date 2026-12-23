#include "cj4/fire.h"

#include "cj4/alerts.h"

namespace cj4 {
namespace {
constexpr double kBottleLowCharge = 0.9;    // PTM table 8-1: below 90% of normal pressure
constexpr double kAgentHoldSeconds = 20.0;  // EST
constexpr double kAgentNeeded = 0.5;        // EST
constexpr double kLeakPerSecond = 1.0 / 600.0;
}  // namespace

FireSystem::FireSystem(Breakers& cb)
    : detect_{cb.claim("FIRE_DET_L"), cb.claim("FIRE_DET_R")},
      squib_{cb.claim("FIRE_EXT_L"), cb.claim("FIRE_EXT_R")},
      smoke_(cb.claim("SMOKE_DET")) {}

void FireSystem::update(double dt, const Context& c, FireState& s) {
    for (const int i : kSides) updateEngine(dt, c, s, i);

    if (c.flt[Fault::FireBottleLeak]) {
        s.bottle_charge = clamp01(s.bottle_charge - kLeakPerSecond * dt);
    }
    s.bottle_low = s.bottle_charge < kBottleLowCharge;

    const bool test = c.ctl.alerts.system_test == kTestFireWarn;
    const bool smoke_power = c.cb.use(smoke_);
    s.smoke[0] = smoke_power && (c.flt[Fault::SmokeFwd] || test);
    s.smoke[1] = smoke_power && (c.flt[Fault::SmokeAft] || test);
}

void FireSystem::updateEngine(double dt, const Context& c, FireState& s, int side) {
    const bool fault = c.flt.side(Fault::FireL, side);
    if (fire_button_[side].update(c.ctl.fire.engine_fire[side])) {
        s.shutoff_commanded[side] = !s.shutoff_commanded[side];
    }
    const bool squib_power = c.cb.use(squib_[side]);
    s.bottle_armed[side] = s.shutoff_commanded[side] && s.bottle_charge > 0.05 && squib_power;

    const bool fired = bottle_button_[side].update(c.ctl.fire.bottle[side]);
    if (fired && s.bottle_armed[side]) {
        nacelle_agent_[side] = s.bottle_charge;
        s.bottle_charge = 0.0;
        s.bottle_used_by_pilot = true;
    }
    nacelle_agent_[side] = lag(nacelle_agent_[side], 0.0, kAgentHoldSeconds, dt);

    // The agent only wins once the fuel supply is cut.
    if (!fault) extinguished_[side] = false;
    if (nacelle_agent_[side] > kAgentNeeded && c.st.fuel.firewall_valve[side] < 0.05) {
        extinguished_[side] = true;
    }
    s.fire_active[side] = fault && !extinguished_[side];

    const bool leak = c.flt.side(Fault::PylonLeakL, side) && c.st.bleed.ecs_valve[side] > 0.5 &&
                      c.st.eng[side].n2 > 90.0;  // hot air reaching the loop, PTM 8-4
    s.detector_ok[side] = c.cb.use(detect_[side]);
    const bool test = c.ctl.alerts.system_test == kTestFireWarn;
    s.warning[side] = s.detector_ok[side] && (s.fire_active[side] || leak || test);
}

}  // namespace cj4
