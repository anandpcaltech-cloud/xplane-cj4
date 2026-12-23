#include <algorithm>
#include <cmath>

#include "cj4/alerts.h"
#include "cj4/cabin_systems.h"

namespace cj4 {
namespace {
constexpr double kEntryLightSeconds = 600.0;  // PTM 3-1
constexpr double kDecelerationG = 2.0;        // PTM 3-4
constexpr double kPackSeconds = 900.0;        // EST, battery pack endurance
constexpr double kPulseHz = 0.75;             // EST
constexpr double kTaxiLevel = 0.45;           // EST
}  // namespace

LightingSystem::LightingSystem(Breakers& cb)
    : nav_(cb.claim("NAV_LT")),
      strobe_(cb.claim("STROBE_LT")),
      beacon_(cb.claim("BEACON_LT")),
      logo_(cb.claim("LOGO_LT")),
      landing_{cb.claim("LDG_LT_L"), cb.claim("LDG_LT_R")},
      wing_(cb.claim("WING_INSP_LT")),
      panel_{cb.claim("PANEL_LT_L"), cb.claim("PANEL_LT_CTR"), cb.claim("PANEL_LT_R")},
      flood_(cb.claim("FLOOD_LT")),
      map_(cb.claim("MAP_LT")),
      pass_(cb.claim("PASS_LT")),
      entry_(cb.claim("ENTRY_LT")),
      baggage_(cb.claim("BAGGAGE_LT")) {}

void LightingSystem::update(double dt, const Context& c, LightState& s) {
    updateExterior(dt, c, s);
    updateCockpit(c, s);
    updateEntryAndBaggage(dt, c, s);
    updateEmergency(dt, c, s);
}

void LightingSystem::updateExterior(double dt, const Context& c, LightState& s) {
    const LightControls& l = c.ctl.lights;
    s.nav = l.nav && c.cb.use(nav_);
    s.strobe = l.strobe && c.cb.use(strobe_);
    s.beacon = l.beacon && c.cb.use(beacon_);
    s.logo = l.logo && c.cb.use(logo_);
    s.wing_inspection = c.ctl.ice.wing_light && c.cb.use(wing_);

    flash_seconds_ = std::fmod(flash_seconds_ + dt, 1.0 / kPulseHz);
    const bool alternate = flash_seconds_ < 0.5 / kPulseHz;
    const bool pulsing =
        l.landing == kLdgPulse || (l.landing == kLdgTcas && c.st.surv.tcas_level > 0);
    for (const int i : kSides) {
        double level = 0.0;
        if (l.landing == kLdgTaxi) level = kTaxiLevel;
        if (l.landing == kLdgLanding) level = 1.0;
        if (pulsing) level = alternate == (i == kLeft) ? 1.0 : 0.0;
        const bool powered = level > 0.0 && c.cb.use(landing_[i], level);
        s.landing[i] = powered ? level : 0.0;
    }
}

void LightingSystem::updateCockpit(const Context& c, LightState& s) {
    const LightControls& l = c.ctl.lights;
    double lit = 0.0;
    for (const BreakerId id : panel_) lit += c.cb.use(id, l.panel) ? 1.0 : 0.0;
    s.panel = l.panel * lit / static_cast<double>(panel_.size());
    s.flood = c.cb.use(flood_, l.flood) ? l.flood : 0.0;
    const double map_demand = 0.5 * (l.map[kLeft] + l.map[kRight]);
    const bool map_power = c.cb.use(map_, map_demand);
    for (const int i : kSides) s.map[i] = map_power ? l.map[i] : 0.0;

    const bool signs = c.cb.use(pass_, l.passenger != kPassLightsOff ? 1.0 : 0.0);
    s.belt_sign = signs && l.passenger != kPassLightsOff;
    s.no_smoking_sign = signs && l.passenger == kPassLightsSafety;
    s.exit_signs = s.no_smoking_sign;
}

void LightingSystem::updateEntryAndBaggage(double dt, const Context& c, LightState& s) {
    if (entry_button_.update(c.ctl.cabin.entry_switch)) {
        entry_seconds_ = entry_seconds_ > 0.0 ? 0.0 : kEntryLightSeconds;
    }
    entry_seconds_ = std::max(0.0, entry_seconds_ - dt);
    s.entry = entry_seconds_ > 0.0 && c.cb.use(entry_);
    s.exit_signs = s.exit_signs || s.entry;
    s.overwing_exit = s.entry;

    const bool nose_open = c.st.cabin.nose_door_open[0] || c.st.cabin.nose_door_open[1];
    s.nose_baggage = c.ctl.lights.nose_baggage && nose_open && c.cb.use(baggage_, 0.5);
    s.tail_baggage =
        c.ctl.lights.tail_baggage && c.st.cabin.tail_door_open && c.cb.use(baggage_, 0.5);
}

void LightingSystem::updateEmergency(double dt, const Context& c, LightState& s) {
    const int knob = c.ctl.lights.emergency;
    if (c.env.long_accel_g < -kDecelerationG) g_switch_ = true;
    if (knob == kEmerLightsOff) g_switch_ = false;
    s.emergency_armed = knob == kEmerLightsArm;

    const double normal = c.st.elec.volts[static_cast<std::size_t>(Bus::kConvL)];
    const bool lost_power = s.emergency_armed && normal < kMinEquipmentVolts;
    const bool wanted = knob == kEmerLightsOn || lost_power || (s.emergency_armed && g_switch_);
    pack_seconds_ = wanted ? pack_seconds_ + dt : std::max(0.0, pack_seconds_ - dt * 0.2);
    s.emergency_on = wanted && pack_seconds_ < kPackSeconds * c.st.elec.emer_light_pack;
    if (s.emergency_on) {
        s.exit_signs = true;
        s.entry = true;
        s.overwing_exit = true;
    }
}

}  // namespace cj4
