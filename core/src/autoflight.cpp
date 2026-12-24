#include "cj4/autoflight.h"

#include <algorithm>
#include <cmath>

namespace cj4 {
namespace {

// PTM 16-13 to 16-19
constexpr double kHalfBankAltitudeFt = 26515.0;
constexpr double kHalfBankDeg = 15.0;
constexpr double kTakeoffPitchDeg = 10.0;
constexpr double kGoAroundPitchDeg = 7.0;
// Elevator servo effort and timing of automatic trim, EST
constexpr double kTrimStartLoad = 0.03;
constexpr double kTrimHeavyLoad = 0.18;
constexpr double kTrimPeriodSeconds = 1.5;
constexpr double kTrimPulseSeconds = 0.4;
constexpr double kEmergencyDescentMinFt = 30000.0;
constexpr double kEmergencyDescentTargetFt = 15000.0;
constexpr double kFlcMachAboveFt = 27800.0;
constexpr double kAlertWindowFt = 1000.0;
constexpr double kDeviationFt = 200.0;
constexpr double kPitchHighLimit = 25.0;
constexpr double kPitchLowLimit = -15.0;
constexpr double kRollLimit = 65.0;
constexpr double kOverspeedMarginKt = 5.0;

// Estimates
constexpr double kFullBankDeg = 27.0;
constexpr double kMaxGammaDeg = 15.0;
constexpr double kFpmPerKtRad = 101.27;
constexpr double kMaxServo = 0.6;

double gammaFromVs(double vs_fpm, double tas_kt) {
    return std::asin(std::clamp(vs_fpm / (std::max(tas_kt, 60.0) * kFpmPerKtRad), -0.5, 0.5)) *
           kRadToDeg;
}

bool isGlidepath(VerticalMode m) {
    return m == VerticalMode::kGlideslope;
}

bool followsNavSource(LateralMode m) {
    return m == LateralMode::kNav || m == LateralMode::kApproach || m == LateralMode::kBackCourse;
}

}  // namespace

Autoflight::Autoflight(Breakers& cb) : servo_(cb.claim("AP_SERVO")) {}

const DisplaySide& Autoflight::side(const Context& c, const AutoflightState& s) const {
    return c.st.av.side[static_cast<std::size_t>(s.fgc)];
}

void Autoflight::update(double dt, const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    if (dt > 0.0) {
        ias_rate_ = lag(ias_rate_, (d.air.ias_kt - previous_ias_) / dt, 1.0, dt);
        pitch_rate_ = lag(pitch_rate_, (d.att.pitch_deg - previous_att_[0]) / dt, 0.1, dt);
        roll_rate_ = lag(roll_rate_, wrap180(d.att.roll_deg - previous_att_[1]) / dt, 0.1, dt);
    }
    previous_ias_ = d.air.ias_kt;
    previous_att_ = {d.att.pitch_deg, d.att.roll_deg};

    const Buttons b = readButtons(c, s);
    updateHealth(c, s);
    updateEngagement(c, b, s);
    updateSelections(c, b, s);
    if (s.fd_on || s.ap) {
        if (!s.sync) {
            updateLateralCapture(c, s);
            updateVerticalCapture(c, s);
        }
        updateAutomaticModes(c, s);
        const double limit =
            s.half_bank && (s.lateral == LateralMode::kHeading || s.lateral == LateralMode::kRoll ||
                            (s.lateral == LateralMode::kNav && d.nav_source == 0))
                ? kHalfBankDeg
                : kFullBankDeg;
        s.cmd_roll_deg =
            lag(s.cmd_roll_deg, std::clamp(lateralCommand(c, s), -limit, limit), 0.6, dt);
        s.cmd_pitch_deg = lag(s.cmd_pitch_deg, verticalCommand(dt, c, s), 0.5, dt);
    } else {
        s.cmd_pitch_deg = d.att.pitch_deg;
        s.cmd_roll_deg = d.att.roll_deg;
    }
    updateAltitudeAlert(c, s);
    updateServos(dt, c, s);
    updateTrim(dt, c, s);
    was_on_ground_ = c.st.gear.on_ground;
}

Autoflight::Buttons Autoflight::readButtons(const Context& c, const AutoflightState& s) {
    const GuidanceControls& g = c.ctl.fgp;
    const FlightControls& f = c.ctl.flt;
    const auto edge = [&](Edge e, bool input) { return edges_[e].update(input); };
    Buttons b{};
    b.fd_l = edge(kFdL, g.fd[0]);
    b.fd_r = edge(kFdR, g.fd[1]);
    b.ap = edge(kAp, g.ap);
    b.yd = edge(kYd, g.yd);
    b.disc = edge(kDisc, g.ap_disc[0] || g.ap_disc[1]);
    b.xfr = edge(kXfr, g.xfr);
    b.hdg = edge(kHdg, g.hdg);
    b.nav = edge(kNav, g.nav);
    b.appr = edge(kAppr, g.appr);
    b.bc = edge(kBc, g.bc);
    b.alt = edge(kAlt, g.alt);
    b.vs = edge(kVs, g.vs);
    b.vnav = edge(kVnav, g.vnav);
    b.flc = edge(kFlc, g.flc);
    b.half_bank = edge(kHalf, g.half_bank);
    b.toga = edge(kToga, c.ctl.eng.toga[0] || c.ctl.eng.toga[1]);
    b.heading_push = edge(kHdgPush, g.heading_push);
    b.altitude_push = edge(kAltPush, g.altitude_push);
    b.speed_push = edge(kSpeedPush, g.speed_push);
    b.sync = g.sync[0] || g.sync[1];
    b.sync_released = last_sync_ && !b.sync;
    b.trim_moved = f.elevator_trim_pilot != 0 || f.elevator_trim_copilot != 0;
    b.heading = g.heading_knob - last_heading_knob_;
    b.altitude = g.altitude_knob - last_altitude_knob_;
    b.speed = g.speed_knob - last_speed_knob_;
    b.wheel = g.pitch_wheel - last_pitch_wheel_;
    last_sync_ = b.sync;
    last_heading_knob_ = g.heading_knob;
    last_altitude_knob_ = g.altitude_knob;
    last_speed_knob_ = g.speed_knob;
    last_pitch_wheel_ = g.pitch_wheel;
    if (!c.st.av.fgp_ok) {  // a dead panel leaves only the yoke and throttle buttons
        Buttons yoke{};
        yoke.disc = b.disc;
        yoke.sync = b.sync;
        yoke.sync_released = b.sync_released;
        yoke.toga = b.toga;
        yoke.trim_moved = b.trim_moved;
        return yoke;
    }
    static_cast<void>(s);
    return b;
}

void Autoflight::updateHealth(const Context& c, AutoflightState& s) {
    s.fgc_ok_left = c.st.av.iaps_ok[kLeft] && !c.flt[Fault::Fgc1];
    s.fgc_ok_right = c.st.av.iaps_ok[kRight] && !c.flt[Fault::Fgc2];
}

void Autoflight::disengage(AutoflightState& s, bool abnormal, bool keep_yaw_damper) {
    if (s.ap) s.ap_aural = true;
    s.ap_abnormal = abnormal && s.ap;
    s.ap = false;
    if (!keep_yaw_damper) s.yd = false;
    pitch_integral_ = 0.0;
}

void Autoflight::updateEngagement(const Context& c, const Buttons& b, AutoflightState& s) {
    const auto& av = c.st.av;
    const DisplaySide& d = side(c, s);
    const bool both_ahrs = av.ahrs[0].attitude_valid && av.ahrs[1].attitude_valid;
    const bool both_adc = av.adc[0].valid && av.adc[1].valid;
    const bool shaker = av.shaker[0] || av.shaker[1];
    const bool upset = d.att.pitch_deg > kPitchHighLimit || d.att.pitch_deg < kPitchLowLimit ||
                       std::abs(d.att.roll_deg) > kRollLimit;
    const bool servo_power = c.cb.use(servo_, s.ap ? 1.0 : 0.2) && av.iaps_ok[0];
    const bool available = both_ahrs && both_adc && !av.cmp_att && s.fgc_ok_left &&
                           s.fgc_ok_right && servo_power && !shaker && !upset;
    const bool yaw_available = both_ahrs && servo_power;

    if (s.ap && !available) disengage(s, true, !shaker && yaw_available);
    if (s.yd && !yaw_available) s.yd = false;

    const bool silence = b.disc || b.trim_moved || b.toga || b.ap || c.ctl.fgp.disc_bar;
    if (silence && !s.ap) {
        s.ap_aural = false;
        s.ap_abnormal = false;
    }
    if (b.disc || c.ctl.fgp.disc_bar) {
        disengage(s, false, false);
    } else if (s.ap && (b.trim_moved || b.toga)) {
        disengage(s, false, true);
    } else if (b.ap && s.ap) {
        disengage(s, false, true);
    } else if (b.ap && available && !c.st.flt.secondary_trim && !c.st.gear.on_ground) {
        s.ap = true;
        s.yd = true;
        s.ap_aural = false;
        s.ap_abnormal = false;
        if (!s.fd_on) {
            s.fd_on = true;
            if (s.lateral == LateralMode::kNone) basicModes(c, s);
        }
    }
    if (b.yd) {
        if (s.ap) {
            disengage(s, false, false);
        } else {
            s.yd = !s.yd && yaw_available;
        }
    }
}

void Autoflight::basicModes(const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    s.lateral = LateralMode::kRoll;
    s.lateral_armed = LateralMode::kNone;
    s.vertical = VerticalMode::kPitch;
    s.gs_armed = false;
    s.pitch_target_deg = std::clamp(d.att.pitch_deg, -15.0, 20.0);
    hold_heading_ = std::abs(d.att.roll_deg) <= 5.0;
    roll_hold_deg_ = hold_heading_ ? 0.0 : d.att.roll_deg;
    heading_hold_deg_ = d.att.heading_deg;
}

void Autoflight::updateSelections(const Context& c, const Buttons& b, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    s.heading_bug_deg = b.heading_push ? d.att.heading_deg : wrap360(s.heading_bug_deg + b.heading);
    s.altitude_preselect_ft =
        std::clamp(s.altitude_preselect_ft + b.altitude * 100.0, 0.0, 45000.0);
    if (b.altitude_push) s.altitude_alert_flash = false;

    const bool emergency = s.vertical == VerticalMode::kEmergencyDescent;
    const bool overspeed = s.vertical == VerticalMode::kOverspeed;
    if ((b.fd_l || b.fd_r) && !emergency && !overspeed && !s.ap) {
        s.fd_on = !s.fd_on;
        if (s.fd_on && s.lateral == LateralMode::kNone) basicModes(c, s);
        if (!s.fd_on) {
            s.lateral = LateralMode::kNone;
            s.lateral_armed = LateralMode::kNone;
            s.vertical = VerticalMode::kNone;
            s.gs_armed = s.vnav = false;
        }
    }
    if (b.xfr) {
        s.fgc = 1 - s.fgc;
        s.vnav = false;
        s.fd_on = true;
        basicModes(c, s);
        last_nav_source_ = side(c, s).nav_source;
    }
    if (b.toga) {
        s.fd_on = true;
        const bool ground = c.st.gear.on_ground;
        basicModes(c, s);
        s.lateral = ground ? LateralMode::kTakeoff : LateralMode::kGoAround;
        s.vertical = ground ? VerticalMode::kTakeoff : VerticalMode::kGoAround;
        s.pitch_target_deg = ground ? kTakeoffPitchDeg : kGoAroundPitchDeg;
        s.vnav = false;
        hold_heading_ = true;
    }
    const bool lifted_off = was_on_ground_ && !c.st.gear.on_ground;
    if (lifted_off && s.lateral == LateralMode::kTakeoff) heading_hold_deg_ = d.att.heading_deg;

    s.sync = b.sync;
    if (b.sync_released && s.fd_on) {
        s.pitch_target_deg = d.att.pitch_deg;
        s.vs_target_fpm = std::round(d.air.vs_fpm / 100.0) * 100.0;
        s.flc_ias_kt = d.air.ias_kt;
        s.flc_mach_target = d.air.mach;
        if (s.vertical == VerticalMode::kAlt) s.alt_target_ft = d.air.baro_alt_ft;
        if (s.lateral == LateralMode::kRoll || s.lateral == LateralMode::kTakeoff ||
            s.lateral == LateralMode::kGoAround) {
            hold_heading_ = std::abs(d.att.roll_deg) <= 5.0;
            roll_hold_deg_ = d.att.roll_deg;
            heading_hold_deg_ = d.att.heading_deg;
        }
    }
    if (emergency) return;
    selectLateral(c, b, s);
    if (!overspeed) selectVertical(c, b, s);
}

void Autoflight::selectLateral(const Context& c, const Buttons& b, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    // Changing the navigation source drops an active navigation mode to ROLL (PTM 16-17).
    if (d.nav_source != last_nav_source_) {
        if (followsNavSource(s.lateral)) {
            basicModes(c, s);
        }
        s.lateral_armed = LateralMode::kNone;
        s.gs_armed = false;
    }
    last_nav_source_ = d.nav_source;

    const auto select = [&](LateralMode mode) {
        if (s.lateral == mode || s.lateral_armed == mode) {
            if (s.lateral == mode) {
                s.lateral = LateralMode::kRoll;
                heading_hold_deg_ = d.att.heading_deg;
                hold_heading_ = true;
            }
            s.lateral_armed = LateralMode::kNone;
            s.gs_armed = false;
            return;
        }
        s.fd_on = true;
        if (s.lateral == LateralMode::kNone || followsNavSource(s.lateral)) basicModes(c, s);
        s.lateral_armed = mode;
        s.gs_armed = mode == LateralMode::kApproach;
    };
    if (b.hdg) {
        s.fd_on = true;
        if (s.lateral == LateralMode::kHeading) {
            s.lateral = LateralMode::kRoll;
            heading_hold_deg_ = d.att.heading_deg;
            hold_heading_ = true;
        } else {
            if (s.vertical == VerticalMode::kNone) basicModes(c, s);
            if (isGlidepath(s.vertical)) setVertical(c, s, VerticalMode::kPitch);
            s.lateral = LateralMode::kHeading;
        }
    }
    if (b.nav) select(LateralMode::kNav);
    if (b.appr) select(LateralMode::kApproach);
    if (b.bc && d.nav_source != 0) select(LateralMode::kBackCourse);
    if (b.half_bank && !followsNavSource(s.lateral)) s.half_bank = !s.half_bank;
}

void Autoflight::setVertical(const Context& c, AutoflightState& s, VerticalMode mode) {
    const DisplaySide& d = side(c, s);
    if (s.lateral == LateralMode::kNone) basicModes(c, s);
    s.vertical = mode;
    s.fd_on = true;
    switch (mode) {
        case VerticalMode::kPitch:
            s.pitch_target_deg = std::clamp(d.att.pitch_deg, -15.0, 20.0);
            break;
        case VerticalMode::kAlt:
            s.alt_target_ft = d.air.baro_alt_ft;
            break;
        case VerticalMode::kVs:
            s.vs_target_fpm = std::round(d.air.vs_fpm / 100.0) * 100.0;
            break;
        case VerticalMode::kFlc:
            s.flc_ias_kt = std::round(d.air.ias_kt);
            s.flc_mach_target = d.air.mach;
            s.flc_mach = d.air.pressure_alt_ft > kFlcMachAboveFt;
            flc_gamma_ = gammaFromVs(d.air.vs_fpm, d.air.tas_kt);
            break;
        default:
            break;
    }
}

void Autoflight::selectVertical(const Context& c, const Buttons& b, AutoflightState& s) {
    if (b.vnav) {
        const bool allowed = !isGlidepath(s.vertical);
        s.vnav = !s.vnav && allowed;
        if (!s.vnav && s.vertical == VerticalMode::kPath) setVertical(c, s, VerticalMode::kPitch);
    }
    const auto toggle = [&](VerticalMode mode) {
        setVertical(c, s, s.vertical == mode ? VerticalMode::kPitch : mode);
    };
    if (b.alt) toggle(VerticalMode::kAlt);
    if (b.vs) toggle(VerticalMode::kVs);
    if (b.flc) toggle(VerticalMode::kFlc);
    if (b.speed_push && s.vertical == VerticalMode::kFlc) s.flc_mach = !s.flc_mach;
    if (s.vertical == VerticalMode::kFlc) {
        s.flc_ias_kt = std::clamp(s.flc_ias_kt + b.speed, 80.0, 305.0);
        s.flc_mach_target = std::clamp(s.flc_mach_target + 0.01 * b.speed, 0.2, 0.77);
    }
    if (b.wheel != 0) {
        if (s.vertical == VerticalMode::kVs) {
            s.vs_target_fpm = std::clamp(s.vs_target_fpm + 100.0 * b.wheel, -8000.0, 6000.0);
        } else if (s.vertical == VerticalMode::kPitch || s.vertical == VerticalMode::kGoAround ||
                   s.vertical == VerticalMode::kTakeoff) {
            s.pitch_target_deg = std::clamp(s.pitch_target_deg + 0.5 * b.wheel, -15.0, 20.0);
        }
    }
    // Moving the preselector during capture cancels it (PTM 16-17).
    if (s.altitude_preselect_ft != last_preselect_ft_ && s.vertical == VerticalMode::kAltCapture &&
        !s.vnav) {
        setVertical(c, s, VerticalMode::kPitch);
    }
    last_preselect_ft_ = s.altitude_preselect_ft;
}

void Autoflight::updateLateralCapture(const Context& c, AutoflightState& s) {
    if (s.lateral_armed == LateralMode::kNone) return;
    const DisplaySide& d = side(c, s);
    bool capture = false;
    if (d.nav_source == static_cast<int>(NavSource::kFms)) {
        capture = c.st.fms.steering_valid && std::abs(c.st.fms.xtk_nm) < 2.5;
    } else {
        const auto& nav = c.env.nav[static_cast<std::size_t>(d.nav_source - 1)];
        const bool powered = c.st.av.nav[static_cast<std::size_t>(d.nav_source - 1)].powered;
        const double window = nav.is_localizer ? 2.3 : 6.0;
        capture = powered && nav.valid && std::abs(nav.loc_dev_deg) < window;
        if (s.lateral_armed == LateralMode::kBackCourse && !nav.is_localizer) capture = false;
    }
    if (!capture) return;
    s.lateral = s.lateral_armed;
    s.lateral_armed = LateralMode::kNone;
}

void Autoflight::updateVerticalCapture(const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    const double alt = d.air.baro_alt_ft;
    const double vs = d.air.vs_fpm;

    // Glideslope or FMS glidepath: only after the lateral approach mode has captured.
    if (s.gs_armed && s.lateral == LateralMode::kApproach) {
        const bool fms = d.nav_source == 0;
        if (fms && s.vnav && c.st.fms.gp_valid && std::abs(c.st.fms.gp_error_ft) < 80.0) {
            s.vertical = VerticalMode::kGlideslope;
            s.gs_armed = false;
        } else if (!fms) {
            const auto& nav = c.env.nav[static_cast<std::size_t>(d.nav_source - 1)];
            if (nav.gs_valid && std::abs(nav.gs_dev_deg) < 0.12) {
                s.vertical = VerticalMode::kGlideslope;
                s.gs_armed = false;
                s.vnav = false;
            }
        }
    }
    const bool lifted = !c.st.gear.on_ground;
    const bool holding =
        s.vertical == VerticalMode::kAlt || s.vertical == VerticalMode::kAltCapture;
    if (isGlidepath(s.vertical) || !lifted) {
        s.alt_armed = false;
        return;
    }

    // VNAV honours whichever comes first: the FMS constraint or the preselector.
    double target = s.altitude_preselect_ft;
    const bool constraint = s.vnav && c.st.fms.vnav_valid && d.nav_source == 0;
    if (constraint) {
        const double fms_alt = c.st.fms.vnav_target_alt_ft;
        const bool climbing = target > alt;
        target = climbing ? std::min(target, std::max(fms_alt, alt)) : std::max(target, fms_alt);
    }
    const double error = target - alt;
    s.alt_armed = !holding && error * vs > 0.0 && std::abs(error) > 1.0;
    if (s.alt_armed && std::abs(error) < std::max(60.0, std::abs(vs) * 0.12)) {
        s.vertical = VerticalMode::kAltCapture;
        s.alt_target_ft = target;
        s.alt_armed = false;
    }
    if (s.vertical == VerticalMode::kAltCapture && std::abs(s.alt_target_ft - alt) < 25.0 &&
        std::abs(vs) < 300.0) {
        s.vertical = VerticalMode::kAlt;
    }
    // Path descent begins at the top of descent once a lower altitude is selected.
    const bool may_descend = s.altitude_preselect_ft < alt - 100.0;
    const bool path = constraint && c.st.fms.vnav_vs_required_fpm < -50.0 &&
                      std::abs(c.st.fms.vnav_path_error_ft) < 100.0;
    if (path && may_descend && s.vertical != VerticalMode::kPath &&
        s.vertical != VerticalMode::kAltCapture) {
        s.vertical = VerticalMode::kPath;
    }
    if (s.vertical == VerticalMode::kPath && !constraint) setVertical(c, s, VerticalMode::kPitch);
}

void Autoflight::updateAutomaticModes(const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    if (d.air.pressure_alt_ft > kHalfBankAltitudeFt && !s.half_bank &&
        previous_half_bank_alt_ <= kHalfBankAltitudeFt) {
        s.half_bank = true;
    }
    if (d.air.pressure_alt_ft < kHalfBankAltitudeFt &&
        previous_half_bank_alt_ >= kHalfBankAltitudeFt) {
        s.half_bank = false;
    }
    previous_half_bank_alt_ = d.air.pressure_alt_ft;

    const bool approach = s.lateral == LateralMode::kApproach;
    const bool emergency = s.ap && !approach && d.air.pressure_alt_ft > kEmergencyDescentMinFt &&
                           c.st.press.cabin_altitude_warning;
    if (emergency && s.vertical != VerticalMode::kEmergencyDescent) {
        s.vertical = VerticalMode::kEmergencyDescent;
        s.lateral = LateralMode::kRoll;
        s.lateral_armed = LateralMode::kNone;
        s.gs_armed = s.vnav = false;
        hold_heading_ = true;
        heading_hold_deg_ = d.att.heading_deg;
        s.altitude_preselect_ft = kEmergencyDescentTargetFt;
        last_preselect_ft_ = s.altitude_preselect_ft;
        flc_gamma_ = gammaFromVs(d.air.vs_fpm, d.air.tas_kt);
    }
    if (s.vertical == VerticalMode::kEmergencyDescent && !s.ap) {
        setVertical(c, s, VerticalMode::kPitch);
    }

    const bool holding =
        s.vertical == VerticalMode::kAlt || s.vertical == VerticalMode::kAltCapture;
    const bool fast = d.air.valid && d.air.ias_kt > d.overspeed_limit_kt + kOverspeedMarginKt;
    if (fast && !holding && s.vertical != VerticalMode::kEmergencyDescent &&
        s.vertical != VerticalMode::kOverspeed) {
        flc_gamma_ = gammaFromVs(d.air.vs_fpm, d.air.tas_kt);
        s.vertical = VerticalMode::kOverspeed;
    }
    if (s.vertical == VerticalMode::kOverspeed && d.air.ias_kt < d.overspeed_limit_kt - 3.0) {
        setVertical(c, s, VerticalMode::kFlc);
    }
}

double Autoflight::lateralCommand(const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    const double heading = d.att.heading_deg;
    const auto steer = [&](double wanted) { return wrap180(wanted - heading) * 1.3; };
    switch (s.lateral) {
        case LateralMode::kHeading: {
            return steer(s.heading_bug_deg);
        }
        case LateralMode::kRoll:
        case LateralMode::kTakeoff:
        case LateralMode::kGoAround:
            return hold_heading_ ? steer(heading_hold_deg_) : roll_hold_deg_;
        case LateralMode::kNav:
        case LateralMode::kApproach:
        case LateralMode::kBackCourse:
            break;
        case LateralMode::kNone:
            return 0.0;
    }
    if (d.nav_source == 0) {
        return c.st.fms.steering_valid ? c.st.fms.bank_command_deg : 0.0;
    }
    const auto& nav = c.env.nav[static_cast<std::size_t>(d.nav_source - 1)];
    if (!nav.valid) return 0.0;
    const bool back = s.lateral == LateralMode::kBackCourse;
    const double course = back ? wrap360(nav.course_deg + 180.0)
                               : (nav.is_localizer ? nav.course_deg : d.selected_course_deg);
    // On a back course the needle senses are reversed relative to the direction of flight.
    const double deviation = back ? -nav.loc_dev_deg : nav.loc_dev_deg;
    const double gain = nav.is_localizer ? 14.0 : 7.0;
    const double intercept = std::clamp(deviation * gain, -35.0, 35.0);
    const double drift = wrap180(c.env.track_mag_deg - c.env.heading_mag_deg);
    return wrap180(course + intercept - drift - heading) * 1.4;
}

double Autoflight::verticalCommand(double dt, const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    const double tas = d.air.tas_kt;
    const double gamma = gammaFromVs(c.env.vs_fpm, tas);
    alpha_ = lag(alpha_, d.att.pitch_deg - gamma, 6.0, dt);
    const auto climb = [&](double vs) {
        return std::clamp(gammaFromVs(vs, tas), -kMaxGammaDeg, kMaxGammaDeg) + alpha_;
    };
    const auto speed = [&](double target_ias, double low, double high) {
        const double error = d.air.ias_kt - target_ias;
        const double wanted = 0.06 * error + 0.45 * ias_rate_;
        flc_gamma_ = std::clamp(flc_gamma_ + std::clamp(wanted, -1.2, 1.2) * dt, low, high);
        return flc_gamma_ + alpha_;
    };
    switch (s.vertical) {
        case VerticalMode::kTakeoff:
        case VerticalMode::kGoAround:
        case VerticalMode::kPitch:
            return s.pitch_target_deg;
        case VerticalMode::kAlt:
        case VerticalMode::kAltCapture: {
            const double error = s.alt_target_ft - d.air.baro_alt_ft;
            return climb(std::clamp(error * 5.0, -std::max(500.0, std::abs(d.air.vs_fpm)),
                                    std::max(500.0, std::abs(d.air.vs_fpm))));
        }
        case VerticalMode::kVs:
            return climb(s.vs_target_fpm);
        case VerticalMode::kPath:
            return climb(c.st.fms.vnav_vs_required_fpm - 6.0 * c.st.fms.vnav_path_error_ft);
        case VerticalMode::kGlideslope: {
            if (d.nav_source == 0) {
                const double base =
                    -std::tan(3.0 * kDegToRad) * c.env.groundspeed_kt * kFpmPerKtRad;
                return climb(base - 8.0 * c.st.fms.gp_error_ft);
            }
            const auto& nav = c.env.nav[static_cast<std::size_t>(d.nav_source - 1)];
            const double base = -std::tan(3.0 * kDegToRad) * c.env.groundspeed_kt * kFpmPerKtRad;
            return climb(base + 1500.0 * std::clamp(nav.gs_dev_deg, -0.7, 0.7));
        }
        case VerticalMode::kFlc: {
            const bool up = s.altitude_preselect_ft >= d.air.baro_alt_ft;
            const double ratio = d.air.mach > 0.1 ? d.air.ias_kt / d.air.mach : 600.0;
            const double target = s.flc_mach ? s.flc_mach_target * ratio : s.flc_ias_kt;
            return speed(target, up ? 0.0 : -kMaxGammaDeg, up ? kMaxGammaDeg : 0.0);
        }
        case VerticalMode::kOverspeed:
            return speed(d.overspeed_limit_kt - 10.0, -3.0, kMaxGammaDeg);
        case VerticalMode::kEmergencyDescent: {
            if (d.air.baro_alt_ft < s.altitude_preselect_ft + 1000.0) {
                return climb((s.altitude_preselect_ft - d.air.baro_alt_ft) * 6.0);
            }
            return speed(d.overspeed_limit_kt - 10.0, -kMaxGammaDeg, 0.0);
        }
        case VerticalMode::kNone:
            break;
    }
    return d.att.pitch_deg;
}

void Autoflight::updateAltitudeAlert(const Context& c, AutoflightState& s) {
    s.altitude_alert = false;
    const DisplaySide& d = side(c, s);
    if (!d.air.valid || c.st.gear.on_ground) {
        tracked_altitude_ = false;
        return;
    }
    const double error = std::abs(s.altitude_preselect_ft - d.air.baro_alt_ft);
    const bool glidepath = isGlidepath(s.vertical);
    const bool crossed = (error < kAlertWindowFt) != (last_alert_error_ft_ < kAlertWindowFt);
    if (crossed && last_alert_error_ft_ > 0.0 && !glidepath) s.altitude_alert = true;
    if (error < 50.0) tracked_altitude_ = true;
    if (error > kAlertWindowFt) tracked_altitude_ = false;
    if (tracked_altitude_ && error > kDeviationFt && last_alert_error_ft_ <= kDeviationFt &&
        !glidepath) {
        s.altitude_alert = true;
        s.altitude_alert_flash = true;
    }
    if (error < kDeviationFt) s.altitude_alert_flash = false;
    last_alert_error_ft_ = std::max(error, 1e-3);
}

void Autoflight::updateServos(double dt, const Context& c, AutoflightState& s) {
    const DisplaySide& d = side(c, s);
    if (s.ap && !s.sync) {
        const double pitch_error = s.cmd_pitch_deg - d.att.pitch_deg;
        const double q_scale =
            std::clamp(40000.0 / std::max(d.air.ias_kt * d.air.ias_kt, 8000.0), 0.4, 3.0);
        pitch_integral_ =
            std::clamp(pitch_integral_ + 0.06 * pitch_error * dt * q_scale, -0.4, 0.4);
        const double pitch = (0.06 * pitch_error - 0.05 * pitch_rate_) * q_scale + pitch_integral_;
        const double roll_error = wrap180(s.cmd_roll_deg - d.att.roll_deg);
        const double roll = (0.03 * roll_error - 0.025 * roll_rate_) * q_scale;
        s.servo_pitch = std::clamp(pitch, -kMaxServo, kMaxServo);
        s.servo_roll = std::clamp(roll, -kMaxServo, kMaxServo);
    } else {
        s.servo_pitch = 0.0;
        s.servo_roll = 0.0;
        pitch_integral_ = 0.0;
    }
    s.servo_yaw =
        s.yd && !c.st.gear.on_ground
            ? std::clamp(-0.06 * c.env.yaw_rate_dps * 0.2 + 0.05 * c.env.sideslip_deg, -0.3, 0.3)
            : 0.0;
}

void Autoflight::updateTrim(double dt, const Context& c, AutoflightState& s) {
    // The autopilot runs the primary trim to unload the elevator servo.
    const bool primary = !c.st.flt.elevator_trim_fail && !c.st.flt.secondary_trim;
    // Trimming runs in short pulses so that it stays slower than the elevator loop; a heavy load
    // is trimmed continuously.
    const double load = std::abs(s.servo_pitch);
    trim_clock_ = load > kTrimStartLoad ? std::fmod(trim_clock_ + dt, kTrimPeriodSeconds) : 0.0;
    const bool pulse = trim_clock_ > kTrimPeriodSeconds - kTrimPulseSeconds;
    const bool run = s.ap && primary && (pulse || load > kTrimHeavyLoad);
    s.trim_command = !run ? 0 : s.servo_pitch > 0.0 ? 1 : -1;
    s.pitch_trim_fail = s.ap && c.st.flt.elevator_trim_fail;
    const bool heavy_pitch = s.ap && std::abs(s.servo_pitch) > 0.2;
    s.retrim_pitch =
        retrim_pitch_.update(heavy_pitch, 5.0, dt) ? (s.servo_pitch > 0.0 ? 1 : -1) : 0;
    const bool level = std::abs(s.cmd_roll_deg) < 3.0;
    const bool heavy_roll = s.ap && level && std::abs(s.servo_roll) > 0.12;
    s.retrim_roll = retrim_roll_.update(heavy_roll, 5.0, dt) ? (s.servo_roll > 0.0 ? 1 : -1) : 0;
}

}  // namespace cj4
