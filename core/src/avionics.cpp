#include "cj4/avionics.h"

#include <algorithm>
#include <cmath>

#include "cj4/alerts.h"

namespace cj4 {
namespace {

// PTM chapter 16
constexpr double kAhrsAlignSeconds = 40.0;
constexpr double kStandbyAlignSeconds = 180.0;
constexpr double kStandbyAirDataSeconds = 160.0;  // valid about 20 s after power up
constexpr double kStandbyBatterySeconds = 55.0 * 60.0;
constexpr double kVmoLowKt = 260.0;
constexpr double kVmoLowCeilingFt = 8000.0;
constexpr double kShakerAoa = 0.8;

// Published type limits
constexpr double kVmoHighKt = 305.0;
constexpr double kMmo = 0.77;

// Estimates
constexpr double kRadAltMaxFt = 2500.0;
constexpr double kPitotBlocked = 0.8;
constexpr double kFeetPerInHg = 925.0;
constexpr double kCompareIasKt = 10.0;
constexpr double kCompareAltFt = 100.0;
constexpr double kCompareAttDeg = 4.0;
constexpr double kCompareHdgDeg = 6.0;
constexpr double kKnotsSqPerPsi = 42480.0;  // incompressible: q = V^2 / 295 psf

double stallAoa(double flap_deg) {
    return 16.0 - 0.06 * flap_deg;
}
double zeroLiftAoa(double flap_deg) {
    return -1.5 - 0.12 * flap_deg;
}

}  // namespace

double maxOperatingSpeedKt(double pressure_alt_ft) {
    if (pressure_alt_ft < kVmoLowCeilingFt) return kVmoLowKt;
    // Convert MMO to calibrated airspeed with the compressible pitot equation.
    const double delta = pressurePsiAtAltitude(pressure_alt_ft) / pressurePsiAtAltitude(0.0);
    const double qc = delta * (std::pow(1.0 + 0.2 * kMmo * kMmo, 3.5) - 1.0);
    const double cas = 661.47 * std::sqrt(5.0 * (std::pow(qc + 1.0, 2.0 / 7.0) - 1.0));
    return std::min(kVmoHighKt, cas);
}

Avionics::Avionics(Breakers& cb)
    : adc_{cb.claim("ADC_1"), cb.claim("ADC_2")},
      ahrs_{cb.claim("AHRS_1"), cb.claim("AHRS_2")},
      pfd_{cb.claim("PFD_1"), cb.claim("PFD_2")},
      mfd_{cb.claim("MFD_1"), cb.claim("MFD_2")},
      dcp_{cb.claim("DCP_1"), cb.claim("DCP_2")},
      ccp_{cb.claim("CCP_1"), cb.claim("CCP_2")},
      dcu_{cb.claim("DCU_A"), cb.claim("DCU_B")},
      iaps_{cb.claim("IAPS_L"), cb.claim("IAPS_R")},
      cdu_{cb.claim("CDU_1"), cb.claim("CDU_2")},
      gps_{cb.claim("GPS_1"), cb.claim("GPS_2")},
      audio_{cb.claim("AUDIO_1"), cb.claim("AUDIO_2")},
      com_{cb.claim("COM_1"), cb.claim("COM_2"), cb.claim("COM_3")},
      nav_{cb.claim("NAV_1"), cb.claim("NAV_2")},
      dme_{cb.claim("DME_1"), cb.claim("DME_2")},
      xpdr_{cb.claim("XPDR_1"), cb.claim("XPDR_2")},
      adf_(cb.claim("ADF")),
      hf_(cb.claim("HF")),
      satphone_(cb.claim("SATPHONE")),
      radalt_(cb.claim("RADALT")),
      standby_(cb.claim("STBY_DISPLAY")),
      fgp_(cb.claim("FGP")),
      fsu_(cb.claim("FSU")),
      dbu_(cb.claim("DBU")),
      dispatch_(cb.claim("AV_DISPATCH")),
      stall_(cb.claim("STALL_WARN")),
      shaker_{cb.claim("SHAKER_L"), cb.claim("SHAKER_R")},
      cvr_(cb.claim("CVR")),
      fdr_(cb.claim("FDR")) {}

bool Avionics::avionicsUse(Breakers& cb, BreakerId id, bool dispatch) const {
    if (dispatch && dispatch_power_) return true;
    if (on_ || (dispatch && dispatch_battery_)) return cb.use(id);
    return false;
}

void Avionics::update(double dt, const Context& c, AvionicsState& s) {
    updatePower(c);
    updateProcessors(c, s);
    updateAirData(dt, c, s);
    updateAttitude(dt, c, s);
    updateStandby(dt, c, s);
    updateRadios(c, s);
    updateStallWarning(c, s);
    updateDisplays(dt, c, s);
    updateComparators(c, s);
}

void Avionics::updatePower(const Context& c) {
    on_ = c.ctl.elec.avionics == kAvionicsOn;
    const bool dispatch = c.ctl.elec.avionics == kAvionicsDispatch;
    dispatch_power_ = dispatch && c.ctl.elec.battery == kBattOff && c.cb.use(dispatch_);
    dispatch_battery_ = dispatch && c.ctl.elec.battery == kBattOn;
}

double Avionics::pitotAirspeed(const Context& c, std::size_t tube) {
    PitotTube& pitot = pitot_[tube];
    const double ambient = pressurePsiAtAltitude(c.env.pressure_alt_ft);
    const double live = ambient + c.env.ias_kt * c.env.ias_kt / kKnotsSqPerPsi;
    const bool blocked = c.st.ice.pitot_ice[tube] > kPitotBlocked;
    if (!blocked || !pitot.blocked) pitot.trapped_psi = live;
    pitot.blocked = blocked;
    // With trapped total pressure the airspeed indicator behaves like an altimeter.
    return std::sqrt(std::max(0.0, pitot.trapped_psi - ambient) * kKnotsSqPerPsi);
}

void Avionics::updateAirData(double dt, const Context& c, AvionicsState& s) {
    const Pair<Fault> faults{Fault::Adc1, Fault::Adc2};
    for (const int i : kSides) {
        AirData& air = s.adc[i];
        // ADC 2 also runs in DISPATCH so that it is ready for engine start (PTM 16-1).
        const bool extra = i == kRight && dispatch_battery_;
        air.valid = (on_ || extra) && c.cb.use(adc_[i]) && !c.flt[faults[i]];
        if (!air.valid) continue;
        air.ias_kt = lag(air.ias_kt, pitotAirspeed(c, static_cast<std::size_t>(i)), 0.15, dt);
        air.pressure_alt_ft = c.env.pressure_alt_ft;
        air.baro_alt_ft =
            air.pressure_alt_ft + (s.side[i].baro_setting_inhg - 29.92) * kFeetPerInHg;
        air.vs_fpm = lag(air.vs_fpm, c.env.vs_fpm, 0.8, dt);
        const double factor = c.env.ias_kt > 20.0 ? air.ias_kt / c.env.ias_kt : 1.0;
        air.mach = c.env.mach * factor;
        air.tas_kt = c.env.tas_kt * factor;
        air.sat_c = c.env.oat_c;
        // The temperature probe sits in the engine inlet and reads high if its heater fails cold.
        air.tat_c = c.env.oat_c + ramRiseC(c.env.tas_kt);
    }
}

void Avionics::updateAttitude(double dt, const Context& c, AvionicsState& s) {
    const Pair<Fault> faults{Fault::Ahrs1, Fault::Ahrs2};
    for (const int i : kSides) {
        Attitude& att = s.ahrs[i];
        const bool powered = avionicsUse(c.cb, ahrs_[i]) && !c.flt[faults[i]];
        if (!powered) {
            att = Attitude{};
            att.align_seconds_left = kAhrsAlignSeconds;
            continue;
        }
        // Moving on the ground stops the alignment; it can complete in smooth flight.
        const bool still = c.env.groundspeed_kt < 1.0;
        const bool steady_flight = !c.st.gear.on_ground && std::abs(c.env.roll_deg) < 10.0;
        if (att.align_seconds_left > 0.0 && (still || steady_flight)) att.align_seconds_left -= dt;
        att.attitude_valid = att.align_seconds_left <= 0.0;
        att.heading_valid = att.attitude_valid;
        att.pitch_deg = c.env.pitch_deg;
        att.roll_deg = c.env.roll_deg;
        // MAN disconnects the flux valve: the gyro drifts slowly and follows the slew buttons.
        if (c.ctl.rev.ahrs_manual[i]) {
            heading_offset_[i] += (c.ctl.rev.ahrs_slew[i] * 3.0 + 0.003) * dt;
        } else {
            heading_offset_[i] = lag(heading_offset_[i], 0.0, 5.0, dt);
        }
        att.heading_deg = wrap360(c.env.heading_mag_deg + heading_offset_[i]);
    }
}

void Avionics::updateStandby(double dt, const Context& c, AvionicsState& s) {
    const int knob = c.ctl.elec.standby_display;
    const bool aircraft_power = c.cb.use(standby_, knob == kStandbyOn ? 1.0 : 0.2);
    if (aircraft_power) {
        s.standby_battery = std::min(1.0, s.standby_battery + dt / 7200.0);
    }
    const bool on_battery = knob == kStandbyOn && !aircraft_power && s.standby_battery > 0.0;
    if (on_battery)
        s.standby_battery = std::max(0.0, s.standby_battery - dt / kStandbyBatterySeconds);

    s.standby_on =
        knob == kStandbyOn && (aircraft_power || on_battery) && !c.flt[Fault::StandbyDisplay];
    s.standby_light = 0;
    if (knob == kStandbyTest && s.standby_battery > 0.85) s.standby_light = 1;
    if (on_battery) s.standby_light = 2;

    standby_seconds_left_ =
        s.standby_on ? std::max(0.0, standby_seconds_left_ - dt) : kStandbyAlignSeconds;
    s.standby_valid = s.standby_on && standby_seconds_left_ <= 0.0;
    s.standby_att.attitude_valid = s.standby_valid;
    s.standby_att.heading_valid = s.standby_valid;
    s.standby_att.align_seconds_left = standby_seconds_left_;
    s.standby_att.pitch_deg = c.env.pitch_deg;
    s.standby_att.roll_deg = c.env.roll_deg;
    s.standby_att.heading_deg = c.env.heading_mag_deg;

    AirData& air = s.standby_air;
    air.valid = s.standby_on && standby_seconds_left_ <= kStandbyAirDataSeconds;
    air.ias_kt = lag(air.ias_kt, pitotAirspeed(c, 2), 0.15, dt);
    air.mach = c.env.mach;
    air.pressure_alt_ft = c.env.pressure_alt_ft;
    air.baro_alt_ft = c.env.pressure_alt_ft + (c.env.altimeter_inhg - 29.92) * kFeetPerInHg;
    air.vs_fpm = c.env.vs_fpm;
}

void Avionics::updateProcessors(const Context& c, AvionicsState& s) {
    // The data concentrators run whenever their bus is powered, because MFD 1 shows engine data
    // and messages with the AVIONICS switch off.
    s.dcu_ok[0] = c.cb.use(dcu_[0]) && !c.flt[Fault::DcuA];
    s.dcu_ok[1] = c.cb.use(dcu_[1]) && !c.flt[Fault::DcuB];
    for (const int i : kSides) {
        s.iaps_ok[i] = avionicsUse(c.cb, iaps_[i]);
        s.cdu_ok[i] = avionicsUse(c.cb, cdu_[i], i == kLeft);
    }
    s.fgp_ok = avionicsUse(c.cb, fgp_);
    s.gps_ok[0] = avionicsUse(c.cb, gps_[0]) && !c.flt[Fault::Gps1] && c.env.gps_satellites >= 4;
    s.gps_ok[1] = avionicsUse(c.cb, gps_[1]) && !c.flt[Fault::Gps2] && c.env.gps_satellites >= 4;
    // The file server and database unit are unpowered in DISPATCH with the battery on.
    const bool servers = on_ || dispatch_power_;
    s.file_server_ok = servers && (dispatch_power_ || c.cb.use(fsu_));
    s.database_unit_ok = servers && (dispatch_power_ || c.cb.use(dbu_));
    s.cvr_ok = c.cb.use(cvr_);
    s.fdr_ok = c.cb.use(fdr_);
}

void Avionics::updateRadios(const Context& c, AvionicsState& s) {
    s.com[0].powered = avionicsUse(c.cb, com_[0], true);
    s.com[1].powered = avionicsUse(c.cb, com_[1]);
    s.com[2].powered = avionicsUse(c.cb, com_[2]);
    for (const int i : kSides) {
        s.nav[i].powered = avionicsUse(c.cb, nav_[i]);
        s.dme_ok[i] = avionicsUse(c.cb, dme_[i]);
        s.audio_ok[i] = avionicsUse(c.cb, audio_[i], true);
    }
    s.adf.powered = avionicsUse(c.cb, adf_);
    s.hf_ok = avionicsUse(c.cb, hf_);
    s.satphone_ok = avionicsUse(c.cb, satphone_);

    TransponderState& x = s.xpdr;
    Pair<bool> transponder{avionicsUse(c.cb, xpdr_[0]), avionicsUse(c.cb, xpdr_[1])};
    x.selected = std::clamp(x.selected, 0, 1);
    x.transmitting = transponder[static_cast<std::size_t>(x.selected)] && x.mode > 0;
    x.altitude_source = s.adc[0].valid ? 0 : 1;

    const bool radalt = avionicsUse(c.cb, radalt_) && !c.flt[Fault::RadAlt];
    const bool test = c.ctl.alerts.system_test == kTestAnnunciator;
    s.radalt_valid = radalt && (c.env.agl_ft < kRadAltMaxFt || test);
    s.radalt_ft = test ? 50.0 : c.env.agl_ft;
}

void Avionics::updateStallWarning(const Context& c, AvionicsState& s) {
    const double flap = c.st.flt.flap_deg;
    const double zero = zeroLiftAoa(flap);
    const bool computer = c.cb.use(stall_);
    const bool frozen = c.st.ice.aoa_heat_fail && c.env.icing_severity > 0.3 && c.env.oat_c < 0.0;
    s.aoa_valid = computer && !frozen;
    const bool test = c.ctl.alerts.system_test == kTestAoa;
    if (s.aoa_valid) {
        s.aoa_norm = clamp01((c.env.aoa_deg - zero) / (stallAoa(flap) - zero));
        if (c.st.gear.on_ground || c.env.ias_kt < 40.0) s.aoa_norm = 0.0;
        if (test) s.aoa_norm = 0.95;
    }
    for (const int i : kSides) {
        const bool fire = s.aoa_valid && s.aoa_norm >= kShakerAoa;
        s.shaker[i] = fire && c.cb.use(shaker_[i]);
    }
}

void Avionics::updateDisplays(double dt, const Context& c, AvionicsState& s) {
    const Pair<Fault> pfd_fault{Fault::Pfd1, Fault::Pfd2};
    const Pair<Fault> mfd_fault{Fault::Mfd1, Fault::Mfd2};
    for (const int i : kSides) {
        DisplaySide& d = s.side[i];
        d.pfd_on = avionicsUse(c.cb, pfd_[i]) && !c.flt[pfd_fault[i]];
        // MFD 1 stays on for engine start with the AVIONICS switch off (PTM 2-6).
        const bool mfd_enabled = on_ || i == kLeft;
        d.mfd_on = mfd_enabled && c.cb.use(mfd_[i]) && !c.flt[mfd_fault[i]];
        d.pfd_on_mfd = c.ctl.rev.pfd[i] && d.mfd_on;
        d.control_ok = avionicsUse(c.cb, dcp_[i]);
        d.cursor_ok = avionicsUse(c.cb, ccp_[i], i == kLeft) && !d.pfd_on_mfd;

        d.adc_source = c.ctl.rev.adc[i] ? 1 - i : i;
        d.ahrs_source = c.ctl.rev.ahrs[i] ? 1 - i : i;
        d.air = s.adc[static_cast<std::size_t>(d.adc_source)];
        d.att = s.ahrs[static_cast<std::size_t>(d.ahrs_source)];
        d.air.baro_alt_ft = d.air.pressure_alt_ft + (d.baro_setting_inhg - 29.92) * kFeetPerInHg;
        d.flag_ias = !d.air.valid;
        d.flag_alt = !d.air.valid;
        d.flag_att = !d.att.attitude_valid;
        d.flag_hdg = !d.att.heading_valid;
        d.overspeed_limit_kt = maxOperatingSpeedKt(d.air.pressure_alt_ft);
        const double rate = (d.air.ias_kt - previous_ias_[i]) / std::max(dt, 1e-3);
        previous_ias_[i] = d.air.ias_kt;
        d.speed_trend_kt = c.st.gear.on_ground ? 0.0 : lag(d.speed_trend_kt, rate * 10.0, 1.5, dt);
        d.low_speed_cue_kt = s.aoa_valid && !c.st.gear.on_ground
                                 ? d.air.ias_kt * std::sqrt(s.aoa_norm / kShakerAoa)
                                 : 0.0;
    }
    const bool test = c.ctl.alerts.system_test == kTestOverspeed;
    bool fast = false;
    for (const DisplaySide& d : s.side) {
        fast = fast || (d.air.valid && d.air.ias_kt > d.overspeed_limit_kt + 2.0);
    }
    s.overspeed = fast || test;
}

void Avionics::updateComparators(const Context& c, AvionicsState& s) const {
    const DisplaySide& l = s.side[kLeft];
    const DisplaySide& r = s.side[kRight];
    const bool shown = (l.pfd_on || l.pfd_on_mfd) && (r.pfd_on || r.pfd_on_mfd);
    const bool air = l.air.valid && r.air.valid;
    const bool att = l.att.attitude_valid && r.att.attitude_valid;
    s.cmp_available = shown && s.iaps_ok[kLeft] && s.iaps_ok[kRight];
    s.cmp_ias = shown && air && l.air.ias_kt > 60.0 &&
                std::abs(l.air.ias_kt - r.air.ias_kt) > kCompareIasKt;
    s.cmp_alt = shown && air && std::abs(l.air.baro_alt_ft - r.air.baro_alt_ft) > kCompareAltFt;
    s.cmp_att = shown && att &&
                (std::abs(l.att.pitch_deg - r.att.pitch_deg) > kCompareAttDeg ||
                 std::abs(wrap180(l.att.roll_deg - r.att.roll_deg)) > kCompareAttDeg);
    s.cmp_hdg =
        shown && att && std::abs(wrap180(l.att.heading_deg - r.att.heading_deg)) > kCompareHdgDeg;
    s.efis_miscompare = s.cmp_ias || s.cmp_alt || s.cmp_att || s.cmp_hdg;
    static_cast<void>(c);
}

}  // namespace cj4
