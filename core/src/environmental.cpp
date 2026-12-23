#include "cj4/environmental.h"

#include <algorithm>
#include <cmath>

#include "cj4/alerts.h"

namespace cj4 {
namespace {

// PTM chapter 11
constexpr double kDuctLimitC = 149.0;
constexpr double kVortexCoolingC = 22.0;
constexpr double kPrecoolerOverAmbientC = 16.0;
constexpr double kCompressorCeilingFt = 28000.0;
constexpr double kFlowCooledPpm = 5.0;
constexpr double kFlowUncooledPpm = 7.5;
constexpr double kSupplementalPpm = 4.0;

// Estimates
constexpr double kMinSelectC = 16.0;
constexpr double kMaxSelectC = 30.0;
constexpr double kZoneTau = 420.0;
constexpr double kDuctTau = 6.0;
constexpr double kFreshAirPpm = 4.0;

// PTM chapter 12
constexpr double kMaxAltLimiterFt = 14800.0;
constexpr double kDumpAltFt = 14300.0;
constexpr double kCeilingCabinFt = 7800.0;
constexpr double kWarningFt = 9800.0;
constexpr double kWarningClearFt = 7800.0;
constexpr double kHighWarningFt = 14800.0;
constexpr double kHighWarningClearFt = 12600.0;
constexpr double kHighFieldFt = 8000.0;
constexpr double kHighDescentFt = 24500.0;
constexpr double kSupplementalOnFt = 14800.0;
constexpr double kSupplementalOffFt = 13150.0;
constexpr double kPrepressFt = 200.0;
constexpr double kGroundModeN2 = 85.0;

constexpr double kMaxDiffPsi = 9.0;        // EST, close to the 45,000 ft / 7,800 ft point
constexpr double kReliefPsi = 9.1;         // EST
constexpr double kClimbRateFpm = 600.0;    // PTM figure 12-4
constexpr double kDescentRateFpm = 500.0;  // EST

double select(double knob) {
    return lerp(kMinSelectC, kMaxSelectC, clamp01(knob));
}

}  // namespace

AirConditioning::AirConditioning(Breakers& cb)
    : cockpit_ctl_(cb.claim("ECS_CTL_COCKPIT")),
      cabin_ctl_(cb.claim("ECS_CTL_CABIN")),
      vortex_(cb.claim("VORTEX_SOV")),
      compressor_(cb.claim("VCS_COMP")),
      climate_ctl_(cb.claim("VCS_CTL")),
      fans_{cb.claim("EVAP_FAN_PILOT"), cb.claim("EVAP_FAN_COPILOT"), cb.claim("EVAP_FAN_CABIN")} {}

void AirConditioning::update(double dt, const Context& c, EcsState& s) {
    s.cockpit_target_c = select(c.ctl.air.cockpit_temp);
    s.cabin_target_c =
        select(c.ctl.air.cabin_temp_remote ? c.ctl.cabin.temperature : c.ctl.air.cabin_temp);
    updateFlow(dt, c, s);
    updateCompressor(dt, c, s);
    updateDucts(dt, c, s);
    updateZones(dt, c, s);
}

void AirConditioning::updateFlow(double dt, const Context& c, EcsState& s) {
    const bool vortex = c.ctl.air.source == kSourceNorm && c.cb.use(vortex_);
    const double rated = vortex ? kFlowCooledPpm : kFlowUncooledPpm;
    for (const int i : kSides) {
        const double pressure = clamp01(c.st.bleed.ecs_psi[i] / 18.0);
        s.airflow_ppm[i] = lag(s.airflow_ppm[i], rated * pressure, 2.0, dt);
    }
    const bool extra = c.st.press.supplemental_open && c.st.eng[kLeft].bleed_psi > 10.0;
    s.supplemental_ppm = lag(s.supplemental_ppm, extra ? kSupplementalPpm : 0.0, 1.0, dt);
}

void AirConditioning::updateCompressor(double dt, const Context& c, EcsState& s) {
    const auto& elec = c.st.elec;
    const int gens = (elec.gen_online[0] ? 1 : 0) + (elec.gen_online[1] ? 1 : 0);
    const bool control = c.cb.use(climate_ctl_);
    const bool too_warm =
        s.cabin_temp_c > s.cabin_target_c + 0.5 || s.cockpit_temp_c > s.cockpit_target_c + 0.5;
    const bool starting = elec.start_relay[0] || elec.start_relay[1];
    const bool wanted = control && (c.ctl.air.compressor_on || too_warm) && !starting &&
                        c.env.pressure_alt_ft < kCompressorCeilingFt &&
                        (gens > 0 || elec.ext_power_online);
    // Reduced output on a single generator (PTM 11-9).
    const double output = gens == 1 && !elec.ext_power_online ? 0.55 : 1.0;
    const bool running = wanted && c.cb.use(compressor_, output) && !c.flt[Fault::Compressor];
    s.compressor_on = running;
    s.compressor_output = lag(s.compressor_output, running ? output : 0.0, 5.0, dt);

    const std::array<double, 3> knobs{c.ctl.air.pilot_fan, c.ctl.air.copilot_fan,
                                      c.ctl.air.cabin_fan};
    for (std::size_t i = 0; i < knobs.size(); ++i) {
        const double speed = 0.2 + 0.8 * clamp01(knobs[i]);
        const bool on = control && c.cb.use(fans_[i], speed);
        s.evap_fan[i] = lag(s.evap_fan[i], on ? speed : 0.0, 1.5, dt);
    }
}

void AirConditioning::updateDucts(double dt, const Context& c, EcsState& s) {
    const double ambient = c.env.oat_c + ramRiseC(c.env.tas_kt);
    const bool vortex = c.ctl.air.source == kSourceNorm;
    const double coldest = ambient + kPrecoolerOverAmbientC - (vortex ? kVortexCoolingC : 0.0);
    const auto duct = [&](double current, double zone, double target, bool powered, bool fault,
                          double flow) {
        if (flow < 0.3) return lag(current, zone, 60.0, dt);
        // The ram air valve fails to a warm fixed position without control power.
        const double wanted = powered ? target + 14.0 * (target - zone) : 95.0;
        const double supply = fault ? 180.0 : std::clamp(wanted, std::max(2.0, coldest), 110.0);
        return lag(current, supply, kDuctTau, dt);
    };
    const double right = s.airflow_ppm[kRight];
    const double left = s.airflow_ppm[kLeft] > 0.3 ? s.airflow_ppm[kLeft] : 0.5 * right;
    s.cockpit_duct_c = duct(s.cockpit_duct_c, s.cockpit_temp_c, s.cockpit_target_c,
                            c.cb.use(cockpit_ctl_), c.flt[Fault::DuctOverheatCockpit], left);
    s.cabin_duct_c = duct(s.cabin_duct_c, s.cabin_temp_c, s.cabin_target_c, c.cb.use(cabin_ctl_),
                          c.flt[Fault::DuctOverheatCabin], right);
    s.cockpit_duct_overtemp = s.cockpit_duct_c > kDuctLimitC;
    s.cabin_duct_overtemp = s.cabin_duct_c > kDuctLimitC;
}

void AirConditioning::updateZones(double dt, const Context& c, EcsState& s) {
    const double outside = c.env.oat_c + 0.6 * ramRiseC(c.env.tas_kt);
    const double fresh = c.st.bleed.fresh_air_blower ? kFreshAirPpm : 0.0;
    const double cooling = 26.0 * s.compressor_output;
    // Each zone settles between outside heat leak, supply air, sun, people and the evaporators.
    const auto zone = [&](double temp, double duct, double flow, double sun, double fan) {
        constexpr double kLeak = 2.2;
        const double total = kLeak + flow + fresh;
        double target = (outside * kLeak + duct * flow + outside * fresh) / total;
        target += (6.0 * c.env.solar * sun + 2.0) * kLeak / total - cooling * fan;
        return lag(temp, std::max(target, 5.0 < temp ? 2.0 : -60.0), kZoneTau / (1.0 + 0.3 * total),
                   dt);
    };
    const double left = s.airflow_ppm[kLeft] + s.supplemental_ppm;
    const double right = s.airflow_ppm[kRight];
    const double cockpit_flow = left > 0.3 ? left : 0.5 * right;
    const double forward_fan = 0.5 * (s.evap_fan[0] + s.evap_fan[1]);
    s.cockpit_temp_c = zone(s.cockpit_temp_c, s.cockpit_duct_c, cockpit_flow, 1.6, forward_fan);
    s.cabin_temp_c = zone(s.cabin_temp_c, s.cabin_duct_c, right, 0.7, s.evap_fan[2]);
    const double dry = clamp01((left + right) / 12.0) * 0.35 + 0.2 * s.compressor_output;
    s.humidity = lag(s.humidity, std::max(0.05, 0.5 - dry), 600.0, dt);
}

// ---------------------------------------------------------------------------------------------

Pressurization::Pressurization(Breakers& cb)
    : controller_(cb.claim("PRESS_CTL")),
      dump_(cb.claim("CABIN_DUMP")),
      monitor_(cb.claim("CABIN_ALT_MON")) {}

double Pressurization::scheduleFt(double aircraft_alt_ft) {
    // Lowest cabin altitude that keeps the differential within its nominal value.
    const double ambient = pressurePsiAtAltitude(aircraft_alt_ft);
    const double cabin = altitudeAtPressurePsi(ambient + kMaxDiffPsi - 0.12);
    return std::clamp(cabin, -1000.0, kCeilingCabinFt);
}

void Pressurization::update(double dt, const Context& c, PressurizationState& s) {
    updateController(dt, c, s);
    updateCabin(dt, c, s);
    updateWarnings(dt, c, s);
}

void Pressurization::updateController(double dt, const Context& c, PressurizationState& s) {
    const bool avionics = c.ctl.elec.avionics == kAvionicsOn;
    const bool powered = c.cb.use(controller_);
    s.destination_valid = c.ctl.air.destination_elev_set || c.st.fms.destination_elev_valid;
    s.destination_ft = c.ctl.air.destination_elev_set ? c.ctl.air.destination_elev_ft
                                                      : c.st.fms.destination_elev_ft;
    s.controller_on = powered && avionics && !c.ctl.air.pressure_standby &&
                      !c.flt[Fault::PressController] && c.st.av.adc[0].valid;
    s.control_fail = powered && (!s.controller_on || !s.destination_valid);
    s.dump_active = c.ctl.air.cabin_dump && c.cb.use(dump_);

    const double alt = c.env.pressure_alt_ft;
    if (c.st.gear.on_ground) {
        takeoff_ft_ = alt;
        peak_alt_ft_ = alt;
        descending_ = false;
    }
    peak_alt_ft_ = std::max(peak_alt_ft_, alt);
    if (alt < peak_alt_ft_ - 1500.0) descending_ = true;
    if (alt > peak_alt_ft_ - 200.0) descending_ = false;

    const bool high_departure =
        c.st.gear.on_ground && alt > kHighFieldFt && s.cabin_alt_ft > kHighFieldFt;
    const bool high_arrival = s.destination_valid && s.destination_ft > kHighFieldFt &&
                              descending_ && alt < kHighDescentFt;
    if (high_departure || high_arrival) s.high_elevation = s.controller_on;
    const bool finished = !c.st.gear.on_ground && !high_arrival && s.cabin_alt_ft < kHighFieldFt;
    if (finished || (c.st.gear.on_ground && alt < kHighFieldFt)) s.high_elevation = false;
    static_cast<void>(dt);
}

double Pressurization::targetFt(const Context& c, PressurizationState& s,
                                double& rate_limit) const {
    const double alt = c.env.pressure_alt_ft;
    rate_limit = 0.0;
    if (c.st.gear.on_ground) {
        const bool both_high =
            c.st.eng[kLeft].n2 > kGroundModeN2 && c.st.eng[kRight].n2 > kGroundModeN2;
        rate_limit = 1000.0;
        // PTM 12-6: high N2 "or pitot/static on" starts prepressurization. With pitot heat alone
        // the cabin could not be opened after landing, so both conditions are used here.
        const bool pitot = c.ctl.ice.pitot_static[0] && c.ctl.ice.pitot_static[1];
        return both_high && pitot ? alt - kPrepressFt : alt;
    }
    const double field = s.destination_valid ? s.destination_ft : takeoff_ft_;
    const double schedule = scheduleFt(alt);
    if (!descending_) {
        rate_limit = kClimbRateFpm;
        const double floor = s.high_elevation ? std::min(field, kCeilingCabinFt) : takeoff_ft_;
        return std::max(schedule, std::min(floor, alt));
    }
    rate_limit = s.high_elevation ? 1.5 * kDescentRateFpm : kDescentRateFpm;
    // Come down in proportion so the cabin meets the field 1,000 ft above it.
    const double span = std::max(1000.0, peak_alt_ft_ - (field + 1000.0));
    const double t = clamp01((alt - field - 1000.0) / span);
    const double glide = lerp(field, std::max(scheduleFt(peak_alt_ft_), field), t);
    return std::max(schedule, glide);
}

void Pressurization::updateCabin(double dt, const Context& c, PressurizationState& s) {
    const double alt = c.env.pressure_alt_ft;
    const double previous = s.cabin_alt_ft;
    const double inflow =
        c.st.ecs.airflow_ppm[0] + c.st.ecs.airflow_ppm[1] + c.st.ecs.supplemental_ppm;
    const bool door = c.st.cabin.cabin_door_open || c.st.cabin.emergency_exit_open;

    double target = previous;
    double limit = 0.0;
    if (s.controller_on) {
        target = targetFt(c, s, limit);
    } else {
        // Pneumatic standby holds the trapped reference pressure and only follows the limiters.
        target = c.st.gear.on_ground ? alt : std::max(previous, scheduleFt(alt));
        limit = c.st.gear.on_ground ? 1000.0 : kClimbRateFpm;
    }
    if (s.dump_active) {
        target = std::min(alt, kDumpAltFt);
        limit = 8000.0;
    }

    // Without enough inflow the cabin leaks toward ambient whatever the valves do.
    const double leak_ppm = 2.0 + (c.flt[Fault::CabinLeak] ? 14.0 : 0.0);
    double next = approach(previous, target, limit / 60.0, dt);
    if (inflow < leak_ppm && alt > previous) {
        const double deficit = (leak_ppm - inflow) / 14.0;
        next = previous + (alt - previous) * (1.0 - std::exp(-dt * deficit / 150.0));
    }
    if (door || c.flt[Fault::RapidDecompression]) next = lag(previous, alt, 4.0, dt);
    // Neither the controller nor the dump valve can beat the maximum altitude limiter, as long as
    // the packs supply air (PTM 12-3).
    if (!door && !c.flt[Fault::RapidDecompression] && inflow >= leak_ppm) {
        next = std::min(next, std::max(previous - 2500.0 / 60.0 * dt, kMaxAltLimiterFt));
    }
    // Relief valves: differential and negative pressure.
    const double ambient = pressurePsiAtAltitude(alt);
    next = std::max(next, altitudeAtPressurePsi(ambient + kReliefPsi));
    next = std::min(next, std::max(alt, altitudeAtPressurePsi(std::max(0.5, ambient - 0.1))));

    s.cabin_alt_ft = next;
    const double rate = (next - previous) / std::max(dt, 1e-6) * 60.0;
    s.cabin_rate_fpm = lag(s.cabin_rate_fpm, rate, 1.0, dt);
    s.diff_psi = pressurePsiAtAltitude(next) - ambient;
    const double open = c.st.gear.on_ground || s.dump_active
                            ? 1.0
                            : clamp01(0.1 + 0.05 * inflow + 0.0003 * s.cabin_rate_fpm);
    s.outflow = lag(s.outflow, open, 1.0, dt);
}

void Pressurization::updateWarnings(double dt, const Context& c, PressurizationState& s) {
    const bool powered = c.cb.use(monitor_);
    const bool test = c.ctl.alerts.system_test == kTestCabinPress;
    const double on = s.high_elevation ? kHighWarningFt : kWarningFt;
    const double off = s.high_elevation ? kHighWarningClearFt : kWarningClearFt;
    if (s.cabin_alt_ft > on || test) s.cabin_altitude_warning = true;
    if (s.cabin_alt_ft < off && !test) s.cabin_altitude_warning = false;
    if (!powered) s.cabin_altitude_warning = false;

    const bool band = s.cabin_alt_ft > kWarningFt && s.cabin_alt_ft < kHighWarningFt;
    above_high_seconds_ = band ? above_high_seconds_ + dt : 0.0;
    s.high_elevation_amber = powered && above_high_seconds_ > 1800.0;

    if (s.cabin_alt_ft > kSupplementalOnFt || test) s.supplemental_open = true;
    if (s.cabin_alt_ft < kSupplementalOffFt && !test) s.supplemental_open = false;
}

}  // namespace cj4
