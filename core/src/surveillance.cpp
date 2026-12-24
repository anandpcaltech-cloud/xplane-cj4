#include "cj4/surveillance.h"

#include "cj4/alerts.h"

namespace cj4 {
namespace {

constexpr double kGlideslopeAlertDots = 1.3;    // PTM 16-46
constexpr double kDotsPerDegree = 1.0 / 0.35;   // standard ILS sensitivity, 0.7 deg for two dots
constexpr double kCancelResetFt = 2000.0;       // PTM 16-46
constexpr double kTaRangeNm = 6.0;              // PTM 16-48, proximate traffic
constexpr double kTaSeconds = 45.0;             // PTM 16-48, traffic within 20 to 45 s
constexpr double kRaSeconds = 25.0;             // EST, TCAS II sensitivity levels average
constexpr double kTaAltitudeFt = 1200.0;        // PTM 16-48
constexpr double kRaAltitudeFt = 600.0;         // EST
constexpr double kRaFloorClimbFt = 1100.0;      // PTM 16-48
constexpr double kRaFloorDescentFt = 900.0;     // PTM 16-48
constexpr double kRaVerticalSpeedFpm = 1500.0;  // standard initial advisory
constexpr double kClearSeconds = 2.0;           // EST
constexpr double kMaxTiltDeg = 15.0;            // PTM 16-41

// Envelopes below are generic class A TAWS figures, simplified (EST).
constexpr double kModeCeilingFt = 2450.0;
constexpr double kBankAngleDeg = 40.0;
constexpr double kTooLowGearFt = 500.0;
constexpr double kTooLowFlapsFt = 245.0;
constexpr double kTooLowGearKt = 190.0;
constexpr double kTooLowFlapsKt = 159.0;
constexpr double kDontSinkCeilingFt = 1500.0;
constexpr double kCalloutSeconds = 1.0;

}  // namespace

SurveillanceSystem::SurveillanceSystem(Breakers& cb)
    : taws_(cb.claim("TAWS")),
      tcas_(cb.claim("TCAS")),
      radar_(cb.claim("WXR")),
      datalink_(cb.claim("XM_WX")),
      lightning_(cb.claim("LIGHTNING")) {}

double SurveillanceSystem::sinkRateLimitFpm(double radalt_ft) {
    static const Table<4> kLimit{{10.0, 100.0, 1000.0, 2450.0}, {964.0, 1200.0, 2700.0, 5000.0}};
    return kLimit(radalt_ft);
}

double SurveillanceSystem::pullUpLimitFpm(double radalt_ft) {
    static const Table<4> kLimit{{10.0, 100.0, 1000.0, 2450.0}, {1482.0, 1700.0, 3700.0, 7000.0}};
    return kLimit(radalt_ft);
}

void SurveillanceSystem::update(double dt, const Context& c, SurveillanceState& s) {
    updateTaws(dt, c, s);
    updateTcas(dt, c, s);
    updateWeather(c, s);
}

void SurveillanceSystem::updateTaws(double dt, const Context& c, SurveillanceState& s) {
    const AvionicsState& av = c.st.av;
    const bool on = c.ctl.elec.avionics == kAvionicsOn;
    s.taws_ok = on && c.cb.use(taws_) && !c.flt[Fault::Taws];
    s.taws_terrain_ok = s.taws_ok && av.file_server_ok;
    s.taws_position_ok =
        s.taws_terrain_ok && c.st.fms.position_valid && (av.gps_ok[0] || av.gps_ok[1]);
    s.flap_override = s.taws_ok && c.ctl.surv.flap_override;
    s.terrain_inhibit = s.taws_ok && c.ctl.surv.terrain_inhibit;
    s.steep_approach = s.taws_ok && c.ctl.surv.steep_approach;
    if (gs_cancel_.update(c.ctl.surv.glideslope_cancel)) s.glideslope_cancel = !s.glideslope_cancel;
    if (!s.taws_ok || c.env.agl_ft > kCancelResetFt || c.st.gear.on_ground) {
        s.glideslope_cancel = false;
    }

    s.taws_mode = 0;
    s.taws_level = 0;
    s.taws_aural.clear();
    if (!s.taws_ok) return;
    if (c.ctl.alerts.system_test == kTestTaws && c.st.gear.on_ground) {
        s.taws_level = 1;
        s.taws_aural = "TAWS TEST";
        return;
    }

    const double radalt = av.radalt_ft;
    const double raw = dt > 0.0 ? (previous_radalt_ft_ - radalt) / dt * 60.0 : 0.0;
    closure_fpm_ = av.radalt_valid && !c.st.gear.on_ground
                       ? lag(closure_fpm_, std::clamp(raw, -12000.0, 12000.0), 1.5, dt)
                       : 0.0;
    previous_radalt_ft_ = radalt;

    // Height lost after takeoff or go-around.
    if (c.st.gear.on_ground) {
        after_takeoff_ = true;
        peak_climb_ft_ = c.env.msl_alt_ft;
    }
    if (radalt > kDontSinkCeilingFt) after_takeoff_ = false;
    peak_climb_ft_ = std::max(peak_climb_ft_, c.env.msl_alt_ft);
    lost_ft_ = after_takeoff_ ? peak_climb_ft_ - c.env.msl_alt_ft : 0.0;

    if (!c.st.gear.on_ground) {
        const TawsAlert alert = selectAlert(c, s);
        s.taws_mode = alert.mode;
        s.taws_level = alert.level;
        s.taws_aural = alert.aural;
    }
    updateCallout(dt, c, s);
}

SurveillanceSystem::TawsAlert SurveillanceSystem::selectAlert(const Context& c,
                                                              const SurveillanceState& s) const {
    const TawsAlert warning = warningAlert(c, s);
    return warning.level > 0 ? warning : cautionAlert(c, s);
}

SurveillanceSystem::TawsAlert SurveillanceSystem::warningAlert(const Context& c,
                                                               const SurveillanceState& s) const {
    const AvionicsState& av = c.st.av;
    const double radalt = av.radalt_ft;
    const bool low = av.radalt_valid && radalt < kModeCeilingFt && radalt > 10.0;
    const double descent = -c.env.vs_fpm;
    const bool landing = c.st.gear.green[0] && c.st.gear.green[1] && c.st.gear.green[2] &&
                         (c.st.flt.flap_deg > 14.0 || s.flap_override);
    if (low && descent > pullUpLimitFpm(radalt)) return {1, 2, "PULL UP"};
    if (low && !landing && radalt < 1600.0 && closure_fpm_ > 3000.0 + radalt * 2.0) {
        return {2, 2, "TERRAIN PULL UP"};
    }
    const bool ahead = s.taws_position_ok && !s.terrain_inhibit && c.env.groundspeed_kt > 60.0;
    // The look-ahead stops near the runway in the landing configuration.
    const bool approach = landing && radalt < 1000.0 && descent < 1500.0;
    if (ahead && !approach && c.env.terrain_ahead_clearance_ft < 100.0) {
        return {7, 2, "TERRAIN AHEAD PULL UP"};
    }
    if (ahead && !approach && c.env.obstacle_ahead_clearance_ft < 0.0) {
        return {7, 2, "OBSTACLE AHEAD PULL UP"};
    }
    return {};
}

SurveillanceSystem::TawsAlert SurveillanceSystem::cautionAlert(const Context& c,
                                                               const SurveillanceState& s) const {
    const AvionicsState& av = c.st.av;
    const double radalt = av.radalt_ft;
    const bool low = av.radalt_valid && radalt < kModeCeilingFt && radalt > 10.0;
    const bool gear = c.st.gear.green[0] && c.st.gear.green[1] && c.st.gear.green[2];
    const bool flaps = c.st.flt.flap_deg > 14.0 || s.flap_override;
    const double descent = -c.env.vs_fpm;
    const double ias = av.side[0].air.valid ? av.side[0].air.ias_kt : c.env.ias_kt;

    if (low && !s.steep_approach && descent > sinkRateLimitFpm(radalt)) {
        return {1, 1, "SINK RATE"};
    }
    const bool ahead = s.taws_position_ok && !s.terrain_inhibit && c.env.groundspeed_kt > 60.0;
    const bool approach = gear && flaps && radalt < 1000.0 && descent < 1500.0;
    if (ahead && !approach && c.env.terrain_ahead_clearance_ft < 500.0 && descent > -1000.0) {
        return {7, 1, "TERRAIN AHEAD"};
    }
    if (ahead && !approach && c.env.obstacle_ahead_clearance_ft < 200.0 && descent > -1000.0) {
        return {7, 1, "OBSTACLE AHEAD"};
    }
    if (low && !(gear && flaps) && radalt < 1600.0 && closure_fpm_ > 2000.0 + radalt * 1.5) {
        return {2, 1, "TERRAIN TERRAIN"};
    }
    if (low && !after_takeoff_ && !gear && radalt < kTooLowGearFt) {
        return ias < kTooLowGearKt ? TawsAlert{4, 1, "TOO LOW GEAR"}
                                   : TawsAlert{4, 1, "TOO LOW TERRAIN"};
    }
    if (low && !after_takeoff_ && gear && !flaps && radalt < kTooLowFlapsFt) {
        return ias < kTooLowFlapsKt ? TawsAlert{4, 1, "TOO LOW FLAPS"}
                                    : TawsAlert{4, 1, "TOO LOW TERRAIN"};
    }
    if (low && after_takeoff_ && radalt > 30.0 && lost_ft_ > 10.0 + 0.1 * radalt) {
        return {3, 1, "DON'T SINK"};
    }
    for (const auto& nav : c.env.nav) {
        const bool below = nav.gs_dev_deg * kDotsPerDegree > kGlideslopeAlertDots;
        if (low && gear && nav.is_localizer && nav.gs_valid && below && radalt < 1000.0 &&
            radalt > 50.0 && !s.glideslope_cancel) {
            return {5, 1, "GLIDESLOPE"};
        }
    }
    if (std::abs(c.env.roll_deg) > kBankAngleDeg) return {6, 1, "BANK ANGLE"};
    return {};
}

void SurveillanceSystem::updateCallout(double dt, const Context& c, SurveillanceState& s) {
    const double radalt = c.st.av.radalt_ft;
    callout_seconds_ = std::max(0.0, callout_seconds_ - dt);
    if (radalt > 700.0) called_500_ = false;
    if (c.st.gear.on_ground || after_takeoff_) called_500_ = true;
    if (c.st.av.radalt_valid && !called_500_ && radalt < 500.0) {
        called_500_ = true;
        callout_seconds_ = kCalloutSeconds;
    }
    if (callout_seconds_ > 0.0 && s.taws_aural.empty()) {
        s.taws_mode = 6;
        s.taws_aural = "FIVE HUNDRED";
    }
}

void SurveillanceSystem::updateTcas(double dt, const Context& c, SurveillanceState& s) {
    const AvionicsState& av = c.st.av;
    const bool on = c.ctl.elec.avionics == kAvionicsOn;
    s.tcas_ok =
        on && c.cb.use(tcas_) && !c.flt[Fault::Tcas] && av.xpdr.transmitting && av.xpdr.mode == 2;
    s.tcas_mode = s.tcas_ok ? std::clamp(c.ctl.surv.tcas_mode, 0, 2) : 0;
    s.tcas_aural.clear();
    const int previous = s.tcas_level;
    int level = 0;
    double relative = 0.0;
    if (s.tcas_mode > 0 && !c.st.gear.on_ground) {
        const double floor = c.env.vs_fpm > 0.0 ? kRaFloorClimbFt : kRaFloorDescentFt;
        const bool ra_allowed = s.tcas_mode == 2 && av.radalt_ft > floor;
        for (const auto& t : c.env.traffic) {
            if (!t.present) continue;
            const double seconds =
                t.closure_kt > 10.0 ? t.range_nm / t.closure_kt * 3600.0 : t.range_nm * 100.0;
            const double altitude = std::abs(t.rel_alt_ft);
            const bool threat = seconds < kRaSeconds && altitude < kRaAltitudeFt;
            const bool traffic =
                seconds < kTaSeconds && altitude < kTaAltitudeFt && t.range_nm < kTaRangeNm;
            const int mine = threat && ra_allowed ? 2 : traffic || threat ? 1 : 0;
            if (mine > level) {
                level = mine;
                relative = t.rel_alt_ft;
            }
        }
    }
    s.tcas_level = level;
    if (level == 2) {
        // Move away from the intruder, but never descend toward the ground when low.
        const bool climb = relative <= 0.0 || av.radalt_ft < 2000.0;
        if (previous != 2)
            s.tcas_vs_command_fpm = climb ? kRaVerticalSpeedFpm : -kRaVerticalSpeedFpm;
        s.tcas_aural = s.tcas_vs_command_fpm > 0.0 ? "CLIMB CLIMB" : "DESCEND DESCEND";
        ra_active_ = true;
        clear_seconds_ = kClearSeconds;
    } else if (level == 1 && !ra_active_) {
        if (previous == 0) traffic_seconds_ = kCalloutSeconds;
        traffic_seconds_ -= dt;
        if (traffic_seconds_ > 0.0) s.tcas_aural = "TRAFFIC TRAFFIC";
    } else if (ra_active_) {
        s.tcas_aural = "CLEAR OF CONFLICT";
        clear_seconds_ -= dt;
        ra_active_ = clear_seconds_ > 0.0;
        s.tcas_vs_command_fpm = 0.0;
    }
}

void SurveillanceSystem::updateWeather(const Context& c, SurveillanceState& s) {
    const bool on = c.ctl.elec.avionics == kAvionicsOn;
    const int mode = std::clamp(c.ctl.surv.wxr_mode, 0, 4);
    const bool radar = on && c.cb.use(radar_, mode == 0 ? 0.3 : 1.0);
    s.wxr_mode = radar ? mode : 0;
    s.wxr_transmitting = radar && mode >= 1 && mode <= 3;
    s.wxr_tilt_deg = std::clamp(c.ctl.surv.wxr_tilt_deg, -kMaxTiltDeg, kMaxTiltDeg);
    s.datalink_wx_ok = on && c.cb.use(datalink_) && c.st.av.file_server_ok;
    s.lightning_ok = on && c.cb.use(lightning_);
}

}  // namespace cj4
