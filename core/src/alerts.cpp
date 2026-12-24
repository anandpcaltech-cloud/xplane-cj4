#include "cj4/alerts.h"

#include <algorithm>

namespace cj4 {
namespace {

// PTM appendix B, engine rules
constexpr double kPhaseAirspeedKt = 80.0;
constexpr double kPhaseN1 = 70.0;
constexpr double kPhaseRadAltFt = 400.0;
constexpr double kPhaseSeconds = 30.0;

constexpr double kChimeSeconds = 1.0;         // EST
constexpr double kAltitudeToneSeconds = 1.0;  // EST

/// Spoken messages in the manual's order of priority. "" marks an unspoken entry.
constexpr std::array<std::string_view, 12> kSpokenPriority{
    "CABIN ALTITUDE",   "NO TAKEOFF",    "ENGINE FAILED",    "ENGINE FIRE",
    "BATTERY FAULT",    "BATTERY FAIL",  "BATTERY OVERTEMP", "OIL PRESSURE",
    "DC GENERATOR OFF", "AC ALTERNATOR", "AC DC CONVERTER",  "BAGGAGE SMOKE"};

constexpr std::array<std::string_view, 3> kSideNames{"L", "R", "STBY"};

std::string sideSuffix(CasSides sides, std::size_t i) {
    switch (sides) {
        case CasSides::kForwardAft:
            return i == 0 ? "FWD" : "AFT";
        case CasSides::kChannelAB:
            return i == 0 ? "A" : "B";
        default:
            return std::string(kSideNames[i]);
    }
}

}  // namespace

AlertSystem::AlertSystem(Breakers& cb)
    : aural_(cb.claim("AURAL_WARN")),
      master_(cb.claim("MASTER_WARN")),
      tracks_(casDefinitions().size()) {}

void AlertSystem::update(double dt, const Context& c, AlertState& s) {
    const AvionicsState& av = c.st.av;
    bool display = false;
    for (const DisplaySide& d : av.side) display = display || d.mfd_on || d.pfd_on_mfd;
    s.powered = display && (av.dcu_ok[0] || av.dcu_ok[1]);
    s.annunciator_test = c.ctl.alerts.system_test == kTestAnnunciator;
    updateInhibits(dt, c, s);
    if (av.dcu_ok[0] || av.dcu_ok[1]) updateMessages(dt, c, s);
    acknowledge(c);
    buildLines(s);
    updateMasters(c, s);
    updateAural(dt, c, s);
}

void AlertSystem::updateInhibits(double dt, const Context& c, AlertState& s) {
    const AirData& air = c.st.av.side[0].air;
    const double ias = air.valid ? air.ias_kt : c.env.ias_kt;
    const double radalt = c.st.av.radalt_valid ? c.st.av.radalt_ft : 9999.0;
    const bool ground = c.st.gear.on_ground;
    const double n1 = std::max(c.st.eng[0].n1, c.st.eng[1].n1);

    const bool lifted = !ground && airborne_seconds_ <= 0.0;
    airborne_seconds_ = ground ? 0.0 : airborne_seconds_ + dt;
    const bool through_80 = previous_ias_ < kPhaseAirspeedKt && ias >= kPhaseAirspeedKt;
    if (ground && (through_80 || (n1 > kPhaseN1 && ias > 0.5 * kPhaseAirspeedKt))) s.topi = true;
    if (lifted) s.topi = true;
    const bool slow = ias < kPhaseAirspeedKt && n1 < kPhaseN1;
    if (airborne_seconds_ > kPhaseSeconds || (!ground && radalt > kPhaseRadAltFt) || slow) {
        s.topi = false;
    }

    // Landing: descending through 400 ft with the gear down, until the aircraft slows down.
    const bool descending = previous_radalt_ft_ >= kPhaseRadAltFt && radalt < kPhaseRadAltFt;
    if (!ground && descending && c.ctl.gear.handle_down) s.lopi = true;
    if (radalt > kPhaseRadAltFt || ias < kPhaseAirspeedKt) s.lopi = false;
    previous_ias_ = ias;
    previous_radalt_ft_ = radalt;

    for (const int i : kSides) s.esdi[i] = c.st.eng[i].secured;
    s.efi = c.st.fire.warning[0] || c.st.fire.warning[1];
    s.engine_start = c.st.elec.start_relay[0] || c.st.elec.start_relay[1];
    s.emer = c.ctl.elec.battery == kBattEmer;
}

bool AlertSystem::hiddenBy(const CasDefinition& d, std::size_t side, const AlertState& s) const {
    const bool shut_down =
        d.sides == CasSides::kLeftRight ? s.esdi[side] : s.esdi[kLeft] && s.esdi[kRight];
    return ((d.inhibits & kEsdi) != 0U && shut_down) || ((d.inhibits & kEfi) != 0U && s.efi) ||
           ((d.inhibits & kEngineStart) != 0U && s.engine_start) ||
           ((d.inhibits & kEmer) != 0U && s.emer);
}

void AlertSystem::updateMessages(double dt, const Context& c, const AlertState& s) {
    const auto& definitions = casDefinitions();
    for (std::size_t n = 0; n < definitions.size(); ++n) {
        const CasDefinition& d = definitions[n];
        const bool phase =
            ((d.inhibits & kTopi) != 0U && s.topi) || ((d.inhibits & kLopi) != 0U && s.lopi);
        for (std::size_t i = 0; i < casSideCount(d.sides); ++i) {
            SideTrack& t = tracks_[n].sides[i];
            const bool present = t.delay.update(d.condition(c, i), d.debounce_s, dt);
            const bool show = present && !hiddenBy(d, i, s) && (t.shown || !phase);
            if (show && !t.shown) {
                t.acknowledged = d.color == AlertColor::kCyan;
                tracks_[n].order = ++sequence_;
                if (d.color == AlertColor::kAmber) chime_pending_ = true;
            }
            t.shown = show;
        }
    }
}

void AlertSystem::acknowledge(const Context& c) {
    const bool red = warning_reset_.update(c.ctl.alerts.warning_reset);
    const bool amber = caution_reset_.update(c.ctl.alerts.caution_reset);
    if (!red && !amber) return;
    const auto& definitions = casDefinitions();
    for (std::size_t n = 0; n < definitions.size(); ++n) {
        const bool mine = definitions[n].color == AlertColor::kRed ? red : amber;
        const bool brakes = c.st.gear.on_ground && definitions[n].title == "BRAKE PRESSURE LOW";
        if (!mine || brakes) continue;  // brake pressure cannot be reset on the ground
        for (SideTrack& t : tracks_[n].sides) t.acknowledged = t.acknowledged || t.shown;
    }
}

void AlertSystem::buildLines(AlertState& s) const {
    s.lines.clear();
    if (!s.powered) return;
    const auto& definitions = casDefinitions();
    std::vector<std::size_t> shown;
    for (std::size_t n = 0; n < definitions.size(); ++n) {
        const auto& sides = tracks_[n].sides;
        if (std::any_of(sides.begin(), sides.end(), [](const auto& t) { return t.shown; })) {
            shown.push_back(n);
        }
    }
    std::sort(shown.begin(), shown.end(), [&](std::size_t a, std::size_t b) {
        if (definitions[a].color != definitions[b].color) {
            return definitions[a].color < definitions[b].color;
        }
        return tracks_[a].order > tracks_[b].order;  // newest first
    });
    for (const std::size_t n : shown) {
        const CasDefinition& d = definitions[n];
        CasLine line{std::string(d.title), d.color, false};
        std::string separator = " ";
        for (std::size_t i = 0; i < casSideCount(d.sides); ++i) {
            const SideTrack& t = tracks_[n].sides[i];
            if (!t.shown) continue;
            line.flashing = line.flashing || !t.acknowledged;
            if (d.sides == CasSides::kNone) continue;
            line.text += separator;
            line.text += sideSuffix(d.sides, i);
            separator = "-";
        }
        s.lines.push_back(std::move(line));
    }
}

void AlertSystem::updateMasters(const Context& c, AlertState& s) const {
    const bool power = c.cb.use(master_);
    bool red = false;
    bool amber = false;
    const auto& definitions = casDefinitions();
    for (std::size_t n = 0; n < definitions.size(); ++n) {
        for (const SideTrack& t : tracks_[n].sides) {
            const bool fresh = t.shown && !t.acknowledged;
            red = red || (fresh && definitions[n].color == AlertColor::kRed);
            amber = amber || (fresh && definitions[n].color == AlertColor::kAmber);
        }
    }
    s.master_warning = power && (red || s.annunciator_test);
    s.master_caution = power && (amber || s.annunciator_test);
}

std::string AlertSystem::messageAural() const {
    const auto& definitions = casDefinitions();
    for (const std::string_view phrase : kSpokenPriority) {
        for (std::size_t n = 0; n < definitions.size(); ++n) {
            const CasDefinition& d = definitions[n];
            if (d.aural != phrase) continue;
            for (std::size_t i = 0; i < casSideCount(d.sides); ++i) {
                const SideTrack& t = tracks_[n].sides[i];
                if (!t.shown || t.acknowledged) continue;
                std::string text(phrase);
                if (d.sides == CasSides::kLeftRight) text += i == 0 ? " LEFT" : " RIGHT";
                if (d.sides == CasSides::kForwardAft) {
                    text = (i == 0 ? "FORWARD " : "AFT ") + text;
                }
                return text;
            }
        }
    }
    return {};
}

void AlertSystem::updateAural(double dt, const Context& c, AlertState& s) {
    s.aural.clear();
    chime_seconds_ = chime_pending_ ? kChimeSeconds : std::max(0.0, chime_seconds_ - dt);
    chime_pending_ = false;
    altitude_seconds_ =
        c.st.af.altitude_alert ? kAltitudeToneSeconds : std::max(0.0, altitude_seconds_ - dt);
    const bool power = c.cb.use(aural_);
    s.aural_inhibited = !power || !(c.st.av.audio_ok[0] || c.st.av.audio_ok[1]);
    if (s.aural_inhibited) return;

    const std::string spoken = messageAural();
    if (!c.st.surv.taws_aural.empty()) {
        s.aural = c.st.surv.taws_aural;
    } else if (!c.st.surv.tcas_aural.empty()) {
        s.aural = c.st.surv.tcas_aural;
    } else if (spoken == "CABIN ALTITUDE") {
        s.aural = spoken;
    } else if (c.st.av.overspeed) {
        s.aural = "OVERSPEED TONE";
    } else if (c.st.gear.horn) {
        s.aural = "LANDING GEAR";
    } else if (c.st.af.ap_aural) {
        s.aural = "AUTOPILOT";
    } else if (altitude_seconds_ > 0.0) {
        s.aural = "ALTITUDE TONE";
    } else if (!spoken.empty()) {
        s.aural = spoken;
    } else if (chime_seconds_ > 0.0) {
        s.aural = "CAUTION CHIME";
    }
}

}  // namespace cj4
