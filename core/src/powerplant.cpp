#include "cj4/powerplant.h"

#include <algorithm>
#include <cmath>

namespace cj4 {
namespace {

// From PTM chapter 7
constexpr double kStarterCutoutN2 = 45.0;
constexpr double kFuelOnN2 = 11.0;
constexpr double kN1Red = 104.8;
constexpr double kIttAmber = 836.0;
constexpr double kIttRed = 856.0;
constexpr double kStartIttRed = 1001.0;
constexpr double kAccelBleedN2 = 78.0;
constexpr double kOilScheduleN2 = 80.0;
constexpr double kOilCapacityQt = 5.65;

// Estimates, listed in docs/ASSUMPTIONS.md
constexpr double kGroundIdleN2 = 52.0;
constexpr double kFlightIdleN2 = 60.0;
constexpr double kGroundIdleN1 = 25.0;
constexpr double kFlightIdleN1 = 32.0;
constexpr double kN2Red = 101.0;
constexpr double kN2Amber = 100.3;
constexpr double kMotoringN2 = 28.0;
constexpr double kSelfSustainN2 = 32.0;
constexpr double kLightOffSeconds = 3.0;
constexpr double kWindmillRelightN2 = 9.0;
constexpr double kTakeoffFuelPph = 1950.0;
constexpr double kPmaMinN2 = 40.0;
constexpr double kOilMinLowRpm = 23.0;
constexpr double kOilMinHighRpm = 45.0;
constexpr double kOilNormalLowRpm = 35.0;
constexpr double kOilPressMax = 95.0;
constexpr double kOilTempAmberLow = 10.0;
constexpr double kOilTempAmberHigh = 121.0;
constexpr double kOilTempRed = 135.0;
constexpr double kOilLeakQtPerSec = 0.02;

bool hasPower(const EngineState& e) {
    return e.fadec_ok[0] || e.fadec_ok[1];
}

double densityRatio(const Env& env) {
    return pressurePsiAtAltitude(env.pressure_alt_ft) / pressurePsiAtAltitude(0.0);
}

/// Amber on entry, red after five minutes in the caution range (PTM 7-5).
int cautionColor(bool caution, bool exceeded, double& seconds, double dt) {
    seconds = caution ? seconds + dt : 0.0;
    if (exceeded || seconds > 300.0) return 2;
    return caution ? 1 : 0;
}

}  // namespace

Powerplant::Powerplant(Breakers& cb)
    : fadec_a_{cb.claim("FADEC_L_A"), cb.claim("FADEC_R_A")},
      fadec_b_{cb.claim("FADEC_L_B"), cb.claim("FADEC_R_B")},
      ign_1_{cb.claim("IGN_L_1"), cb.claim("IGN_R_1")},
      ign_2_{cb.claim("IGN_L_2"), cb.claim("IGN_R_2")},
      oil_ind_{cb.claim("OIL_IND_L"), cb.claim("OIL_IND_R")} {}

void Powerplant::primeRunning() {
    fadec_dead_ = {false, false};
    light_off_seconds_ = {0.0, 0.0};
}

double Powerplant::takeoffN1(double oat_c, double pressure_alt_ft) {
    // Flat rated to about ISA+11, then falling with temperature. Shaped to look plausible only.
    static const Table<5> cold({-40.0, 0.0, 26.0, 40.0, 50.0}, {88.0, 95.5, 100.0, 96.0, 92.5});
    const double altitude_gain = 4.0 * clamp01(pressure_alt_ft / 25000.0);
    return std::min(kN1Red - 0.8, cold(oat_c + pressure_alt_ft * 0.00198) + altitude_gain);
}

double Powerplant::throttleToN1(double tla_deg, double takeoff_n1) {
    const Table<5> schedule({kTlaIdle, 20.0, kTlaCruise, kTlaClimb, kTlaTakeoff},
                            {kGroundIdleN1, 66.0, takeoff_n1 - 6.0, takeoff_n1 - 2.0, takeoff_n1});
    return schedule(tla_deg);
}

void Powerplant::update(double dt, const Context& c, Pair<EngineState>& s) {
    for (const int i : kSides) {
        EngineState& e = s[i];
        e.secured = !c.ctl.eng.run[i];
        updateFadec(dt, c, e, i);
        updateIgnition(c, e, i);
        updateMode(dt, c, e, i);
        updateSpools(dt, c, e, i);
        updateTemperatures(dt, c, e, i);
        updateOil(dt, c, e, i);
        updateLimits(dt, e, i);
        if (e.running) e.hours += dt / 3600.0;
    }
}

void Powerplant::updateFadec(double dt, const Context& c, EngineState& e, int side) {
    // The engine-driven alternator feeds both channels once running; the buses are the backup.
    const bool pma = e.n2 > kPmaMinN2 && !c.flt.side(Fault::PmaL, side);
    const bool bus_a = c.cb.use(fadec_a_[side], pma ? 0.1 : 1.0);
    const bool bus_b = c.cb.use(fadec_b_[side], pma ? 0.1 : 1.0);
    const Fault first = side == kLeft ? Fault::FadecLA : Fault::FadecRA;
    const bool fail_a = c.flt.side(first, 0);
    const bool fail_b = c.flt.side(first, 1);
    e.fadec_ok = {(pma || bus_a) && !fail_a, (pma || bus_b) && !fail_b};
    if (!e.fadec_ok[static_cast<std::size_t>(e.fadec_channel)] && hasPower(e)) {
        e.fadec_channel = e.fadec_ok[0] ? 0 : 1;
    }
    // Losing both channels in flight shuts the engine down until maintenance (PTM 7-7).
    if (e.running && !hasPower(e)) fadec_dead_[side] = true;
    if (!fail_a && !fail_b && e.n2 < 1.0) fadec_dead_[side] = false;

    if ((fail_a || fail_b) && hasPower(e)) fadec_latched_fault_[side] = true;
    if (c.ctl.eng.fadec_reset[side] && !fail_a && !fail_b) fadec_latched_fault_[side] = false;
    e.fadec_fault = fadec_latched_fault_[side] || fadec_dead_[side];

    const double tla = c.ctl.eng.tla_deg[side];
    e.detent = std::abs(tla - kTlaCruise) < kTlaDetentTolerance    ? 1
               : std::abs(tla - kTlaClimb) < kTlaDetentTolerance   ? 2
               : std::abs(tla - kTlaTakeoff) < kTlaDetentTolerance ? 3
                                                                   : 0;
    e.n1_bug = takeoffN1(c.env.oat_c, c.env.pressure_alt_ft);
    e.accel_bleed_open = e.n2 < kAccelBleedN2 || std::abs(e.n1_target - e.n1) > 3.0;
    static_cast<void>(dt);
}

void Powerplant::updateIgnition(const Context& c, EngineState& e, int side) {
    const bool airborne = !c.st.gear.on_ground;
    const bool gear_down = c.ctl.gear.handle_down && airborne;
    const bool starting =
        e.mode == EngineMode::kLightOff || (e.mode == EngineMode::kCranking && e.n2 >= kFuelOnN2);
    const bool relight =
        e.mode == EngineMode::kFlameout || (airborne && e.mode == EngineMode::kWindmilling);
    const bool commanded = !e.secured && hasPower(e) &&
                           (starting || relight || gear_down || c.ctl.eng.ignition_manual[side]);
    // Ground starts use one ignitor, alternating with the FADEC channel; everything else uses both.
    const bool both = commanded && !(starting && !airborne && !c.ctl.eng.ignition_manual[side]);
    const bool first = commanded && (both || e.fadec_channel == 0);
    const bool second = commanded && (both || e.fadec_channel == 1);
    const bool spark_1 = c.cb.use(ign_1_[side], first ? 1.0 : 0.0) && first;
    const bool spark_2 = c.cb.use(ign_2_[side], second ? 1.0 : 0.0) && second;
    e.ignition = (spark_1 || spark_2) && !c.flt.side(Fault::IgnitionL, side);
}

void Powerplant::updateMode(double dt, const Context& c, EngineState& e, int side) {
    const bool cranked = c.st.elec.start_relay[side];
    const bool fuel =
        !e.secured && hasPower(e) && !fadec_dead_[side] && c.st.fuel.pressure_psi[side] > 1.5;
    const double light_n2 = c.st.gear.on_ground ? kFuelOnN2 : kWindmillRelightN2;
    const bool flameout = c.flt.side(Fault::FlameoutL, side);
    const bool combustible = fuel && !flameout;

    if (e.mode == EngineMode::kRunning && !combustible) {
        e.mode = e.secured ? EngineMode::kWindmilling : EngineMode::kFlameout;
        light_off_seconds_[side] = 0.0;
    }
    if (e.mode != EngineMode::kRunning) {
        const bool lighting = combustible && e.ignition && e.n2 >= light_n2;
        light_off_seconds_[side] = lighting ? light_off_seconds_[side] + dt : 0.0;
        if (light_off_seconds_[side] > kLightOffSeconds) {
            e.mode = EngineMode::kRunning;
            // Channels alternate after each successful ground start (PTM 7-7).
            if (cranked && c.st.gear.on_ground) {
                e.fadec_channel = e.fadec_ok[static_cast<std::size_t>(1 - e.fadec_channel)]
                                      ? 1 - e.fadec_channel
                                      : e.fadec_channel;
                ++e.cycles;
            }
        } else if (lighting) {
            e.mode = EngineMode::kLightOff;
        } else if (cranked) {
            e.mode = EngineMode::kCranking;
        } else if (e.mode != EngineMode::kFlameout || e.secured) {
            e.mode = e.n2 > 1.0 ? EngineMode::kWindmilling : EngineMode::kOff;
        }
    }
    e.running = e.mode == EngineMode::kRunning;
    const double idle = c.st.gear.on_ground ? kGroundIdleN2 : kFlightIdleN2;
    const bool start_in_progress =
        cranked || (e.running && e.itt_c > 0.0 && e.n2 < idle - 2.0 && e.n1_target < 1.0);
    e.failed = !e.secured && !start_in_progress && e.n2 < kGroundIdleN2 - 6.0;
}

void Powerplant::updateSpools(double dt, const Context& c, EngineState& e, int side) {
    const bool ground = c.st.gear.on_ground;
    const double idle_n1 = ground ? kGroundIdleN1 : kFlightIdleN1;
    const double idle_n2 = ground ? kGroundIdleN2 : kFlightIdleN2;
    const double windmill = clamp01((c.env.ias_kt - 60.0) / 240.0) * 24.0;

    if (!e.running) {
        const double cranking = c.st.elec.start_relay[side]
                                    ? kMotoringN2 * std::sqrt(c.st.elec.starter_torque[side])
                                    : 0.0;
        const double target = std::max(windmill * 0.8, cranking);
        e.n1_target = 0.0;
        e.n2 = lag(e.n2, target, target > e.n2 ? 5.0 : 9.0, dt);
        e.n1 = lag(e.n1, std::max(windmill, target * 0.15), e.n1 > 30.0 ? 3.0 : 8.0, dt);
    } else if (e.n2 < idle_n2 - 1.0 && e.n1_target < 1.0) {
        // Light-off to idle. Without starter help below self-sustaining speed the start hangs.
        const bool helped = c.st.elec.start_relay[side] || e.n2 > kSelfSustainN2 || windmill > 10.0;
        const double rate = helped ? 1.3 + 1.6 * clamp01((e.n2 - 20.0) / 30.0) : -0.4;
        e.n2 = std::max(15.0, e.n2 + rate * dt);
        e.n1 = lag(e.n1, idle_n1 * clamp01((e.n2 - 12.0) / (idle_n2 - 12.0)), 1.5, dt);
    } else {
        const double command = throttleToN1(c.ctl.eng.tla_deg[side], e.n1_bug);
        const double bleed_loss = 1.2 * e.bleed_demand;
        e.n1_target = std::max(idle_n1, command) - (command > 80.0 ? bleed_loss : 0.0);
        const double ice_loss = 0.08 * c.st.ice.inlet_ice[side];
        const double target = e.n1_target * (1.0 - ice_loss);
        const double accel = 2.0 + 16.0 * clamp01((e.n1 - 20.0) / 50.0);
        e.n1 = lag(e.n1, std::clamp(target, e.n1 - accel, e.n1 + accel), 0.7, dt);
        const double n2 = idle_n2 + (e.n1 - idle_n1) * (99.0 - idle_n2) / (100.0 - idle_n1);
        e.n2 = lag(e.n2, n2, 0.6, dt);
    }
    e.acc_n2 = e.n2;
    const double corrected = clamp01((e.n1 - 18.0) / 82.0);
    e.thrust_fraction = e.running ? std::pow(corrected, 2.3) : 0.0;
}

void Powerplant::updateTemperatures(double dt, const Context& c, EngineState& e, int side) {
    const double delta = densityRatio(c.env);
    double itt = c.env.oat_c;
    double tau = 25.0;
    e.fuel_flow_pph = 0.0;
    if (e.running && e.n1_target < 1.0) {
        // Start transient: hotter with weak cranking, on a hot-start failure, or while hung.
        const bool hot = c.flt.side(Fault::HotStartL, side);
        const double weak = std::max(0.0, 26.0 - e.n2) * 12.0;
        itt = 640.0 + weak + (hot ? 480.0 : 0.0);
        tau = 3.0;
        e.fuel_flow_pph = 160.0 + 2.0 * e.n2;
    } else if (e.running) {
        const double power = e.thrust_fraction;
        const double hot_day = c.env.oat_c - isaTempC(c.env.pressure_alt_ft);
        itt = 455.0 + 350.0 * std::pow(power, 0.7) + 0.6 * hot_day + 14.0 * e.bleed_demand;
        tau = 1.5;
        e.fuel_flow_pph = 215.0 * (0.4 + 0.6 * delta) +
                          kTakeoffFuelPph * power * delta * (1.0 + 0.28 * c.env.mach);
    } else if (e.mode == EngineMode::kLightOff) {
        e.fuel_flow_pph = 160.0;
    } else if (e.n2 > 8.0) {
        tau = 8.0;
    }
    e.itt_c = lag(e.itt_c, itt, tau, dt);
    e.start_abort_advised = e.running && e.n1_target < 1.0 && e.itt_c > 900.0;

    // High-pressure bleed offtake, gauge pressure. EST.
    const double hp = e.running ? 24.0 + 2.1 * std::max(0.0, e.n2 - 52.0) : 0.0;
    e.bleed_psi = hp * (0.35 + 0.65 * delta);
    const auto& bleed = c.st.bleed;
    const auto& ice = c.st.ice;
    const double demand =
        0.45 * bleed.ecs_valve[side] + 0.35 * ice.wing_valve[side] + 0.20 * ice.engine_valve[side];
    e.bleed_demand = clamp01(demand);
}

void Powerplant::updateOil(double dt, const Context& c, EngineState& e, int side) {
    if (c.flt.side(Fault::OilLeakL, side) && e.n2 > 20.0) {
        e.oil_quarts = std::max(0.0, e.oil_quarts - kOilLeakQtPerSec * dt);
    }
    const double supply = clamp01(e.oil_quarts / (0.25 * kOilCapacityQt));
    const double cold = std::max(0.0, 40.0 - e.oil_temp_c) * 0.25;
    const double psi = e.n2 < 8.0 ? 0.0 : (0.75 * e.n2 - 1.0 + cold) * supply;
    e.oil_press_psi = lag(e.oil_press_psi, std::min(psi, 110.0), 1.2, dt);
    const double heat = e.running ? 62.0 + 40.0 * e.thrust_fraction : 0.0;
    const double starved = e.running ? (1.0 - supply) * 90.0 : 0.0;
    const double target = e.running ? heat + starved + 0.25 * c.env.oat_c : c.env.oat_c;
    e.oil_temp_c = lag(e.oil_temp_c, target, e.running ? 90.0 : 1500.0, dt);

    const double minimum = e.n2 < kOilScheduleN2 ? kOilMinLowRpm : kOilMinHighRpm;
    const bool indicated = c.cb.use(oil_ind_[side]);
    e.oil_press_low = indicated && e.oil_press_psi < minimum;
    e.oil_filter_bypass = c.flt.side(Fault::OilFilterL, side);
    if (!indicated) {
        e.oil_press_color = -1;  // dashed
        e.oil_temp_color = -1;
        return;
    }
    const bool low = e.oil_press_psi < (e.n2 < kOilScheduleN2 ? kOilNormalLowRpm : minimum + 5.0);
    e.oil_press_color = cautionColor(low || e.oil_press_psi > kOilPressMax,
                                     e.oil_press_psi < minimum, amber_oil_press_seconds_[side], dt);
    const bool temp_caution = e.oil_temp_c < kOilTempAmberLow || e.oil_temp_c > kOilTempAmberHigh;
    e.oil_temp_color =
        cautionColor(temp_caution, e.oil_temp_c > kOilTempRed, amber_oil_temp_seconds_[side], dt);
}

void Powerplant::updateLimits(double dt, EngineState& e, int side) {
    e.n1_color = e.n1 >= kN1Red ? 2 : 0;
    const bool n2_caution = e.n2 >= kN2Amber;
    amber_n2_seconds_[side] = n2_caution ? amber_n2_seconds_[side] + dt : 0.0;
    e.n2_color = e.n2 >= kN2Red || amber_n2_seconds_[side] > 120.0 ? 2 : n2_caution ? 1 : 0;
    const bool starting = e.running && e.n1_target < 1.0;
    if (starting) {
        e.itt_color = e.itt_c >= kStartIttRed ? 2 : 0;
        amber_itt_seconds_[side] = 0.0;
        return;
    }
    // White for three minutes in the caution range, amber until five, then red (PTM 7-11).
    amber_itt_seconds_[side] = e.itt_c >= kIttAmber ? amber_itt_seconds_[side] + dt : 0.0;
    e.itt_color = e.itt_c >= kIttRed || amber_itt_seconds_[side] > 300.0 ? 2
                  : amber_itt_seconds_[side] > 180.0                     ? 1
                                                                         : 0;
}

}  // namespace cj4
