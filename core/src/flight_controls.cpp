#include "cj4/flight_controls.h"

#include <algorithm>
#include <cmath>

#include "cj4/alerts.h"

namespace cj4 {
namespace {

// PTM chapter 15 and appendix B
constexpr std::array<double, 3> kFlapDetents{0.0, 15.0, 35.0};
constexpr double kFlapSplitLimit = 6.0;
constexpr double kFlapTakeoffMax = 16.1;
constexpr double kTrimGreenLow = 1.0;
constexpr double kTrimGreenHigh = 4.5;
constexpr double kSpeedbrakeFlightDeg = 40.0;
constexpr double kSpeedbrakeGroundDeg = 54.0;
constexpr double kGroundSpoilerDeg = 55.0;

// Estimates
constexpr double kTrimMin = -6.0;
constexpr double kTrimMax = 8.0;
constexpr double kTrimRateTakeoff = 0.45;
constexpr double kTrimRateFast = 0.18;
constexpr double kTrimRateSecondary = 0.25;
constexpr double kRollYawTrimRate = 0.08;
constexpr double kFlapRate = 3.0;
constexpr double kFlapDroopRate = 0.02;
constexpr double kPanelRate = 25.0;
constexpr double kSpoilerRate = 80.0;
constexpr double kMinHydPsi = 1200.0;
constexpr double kMaxRudderBias = 0.45;

}  // namespace

FlightControlSystem::FlightControlSystem(Breakers& cb)
    : trim_primary_(cb.claim("TRIM_PITCH_PRI")),
      trim_secondary_(cb.claim("TRIM_PITCH_SEC")),
      trim_aileron_(cb.claim("TRIM_AILERON")),
      trim_rudder_(cb.claim("TRIM_RUDDER")),
      flaps_(cb.claim("FLAP_CTL")),
      speedbrake_(cb.claim("SPEEDBRAKE")),
      ground_spoiler_(cb.claim("GND_SPOILER")),
      rudder_bias_(cb.claim("RUDDER_BIAS")) {}

void FlightControlSystem::update(double dt, const Context& c, FlightControlState& s) {
    updateRudderBias(dt, c, s);
    updatePrimary(c, s);
    updateElevatorTrim(dt, c, s);
    updateOtherTrims(dt, c, s);
    updateFlaps(dt, c, s);
    updateSpeedbrakes(dt, c, s);
    updateTakeoffWarning(c, s);
}

void FlightControlSystem::updatePrimary(const Context& c, FlightControlState& s) {
    s.controls_locked = c.ctl.flt.control_lock;
    if (s.controls_locked) {
        s.aileron = s.elevator = s.rudder = 0.0;
        return;
    }
    // Autopilot servos act in parallel; the pilot can always overpower them.
    s.elevator = std::clamp(c.ctl.flt.yoke_pitch + c.st.af.servo_pitch, -1.0, 1.0);
    s.aileron = std::clamp(c.ctl.flt.yoke_roll + c.st.af.servo_roll, -1.0, 1.0);
    s.rudder = std::clamp(c.ctl.flt.pedals + c.st.af.servo_yaw + s.rudder_bias, -1.0, 1.0);
}

void FlightControlSystem::updateElevatorTrim(double dt, const Context& c, FlightControlState& s) {
    const FlightControls& f = c.ctl.flt;
    s.secondary_trim = f.secondary_trim_enable;
    int command = 0;
    double rate = 0.0;
    if (s.secondary_trim) {
        const int wanted = f.elevator_trim_secondary;
        const bool powered = c.cb.use(trim_secondary_, wanted != 0 ? 1.0 : 0.1);
        command = powered ? wanted : 0;
        rate = kTrimRateSecondary;
    } else {
        // The pilot's switch has priority over the copilot's, and both over the autopilot.
        const int manual =
            f.elevator_trim_pilot != 0 ? f.elevator_trim_pilot : f.elevator_trim_copilot;
        int wanted = manual != 0 ? manual : c.st.af.trim_command;
        if (c.flt[Fault::PitchTrimRunaway]) wanted = -1;
        const bool powered = c.cb.use(trim_primary_, wanted != 0 ? 1.0 : 0.1);
        const bool test = c.ctl.alerts.system_test == kTestElevTrim;
        const bool failed = c.flt[Fault::PitchTrimPrimary] || test;
        command = powered && !failed ? wanted : 0;
        rate = s.elevator_trim_deg >= kTrimGreenLow ? kTrimRateTakeoff : kTrimRateFast;
        const bool no_response = wanted != 0 && !powered;
        const bool latched = s.elevator_trim_fail && !powered;
        s.elevator_trim_fail = c.flt[Fault::PitchTrimPrimary] || no_response || latched ||
                               c.flt[Fault::PitchTrimRunaway] || (test && manual != 0) ||
                               (test && s.elevator_trim_fail);
    }
    s.elevator_trim_deg = std::clamp(s.elevator_trim_deg + command * rate * dt, kTrimMin, kTrimMax);
    s.trim_in_takeoff_range =
        s.elevator_trim_deg >= kTrimGreenLow && s.elevator_trim_deg <= kTrimGreenHigh;
}

void FlightControlSystem::updateOtherTrims(double dt, const Context& c, FlightControlState& s) {
    const int roll = c.ctl.flt.aileron_trim;
    const int yaw = c.ctl.flt.rudder_trim;
    if (c.cb.use(trim_aileron_, roll != 0 ? 1.0 : 0.05)) {
        s.aileron_trim = std::clamp(s.aileron_trim + roll * kRollYawTrimRate * dt, -1.0, 1.0);
    }
    if (c.cb.use(trim_rudder_, yaw != 0 ? 1.0 : 0.05)) {
        s.rudder_trim = std::clamp(s.rudder_trim + yaw * kRollYawTrimRate * dt, -1.0, 1.0);
    }
}

void FlightControlSystem::updateFlaps(double dt, const Context& c, FlightControlState& s) {
    const auto handle = static_cast<std::size_t>(std::clamp(c.ctl.flt.flap_handle, 0, 2));
    s.flap_target_deg = kFlapDetents[handle];
    const bool powered = c.cb.use(flaps_);
    const bool pressure = c.st.hyd.system_psi > kMinHydPsi;
    const bool jammed = c.flt[Fault::FlapJam] || flap_latched_fail_;

    if (powered && pressure && !jammed) {
        const bool split = c.flt[Fault::FlapAsymmetry];
        s.flap_side_deg[kLeft] = approach(s.flap_side_deg[kLeft], s.flap_target_deg, kFlapRate, dt);
        const double right_target = split ? s.flap_side_deg[kRight] : s.flap_target_deg;
        s.flap_side_deg[kRight] = approach(s.flap_side_deg[kRight], right_target, kFlapRate, dt);
    } else if (!pressure && c.st.gear.on_ground) {
        for (const int i : kSides) {  // droop on the ground; the up-lock holds retracted flaps
            if (s.flap_side_deg[i] > 0.1 && s.flap_side_deg[i] < kFlapDetents[2]) {
                s.flap_side_deg[i] += kFlapDroopRate * dt;
            }
        }
    }
    s.flap_deg = 0.5 * (s.flap_side_deg[kLeft] + s.flap_side_deg[kRight]);

    const bool any_engine = c.st.eng[0].running || c.st.eng[1].running;
    const bool away = std::abs(s.flap_deg - s.flap_target_deg) > 1.0;
    const bool should_move = away && (any_engine || !c.st.gear.on_ground);
    const double allowed = std::abs(s.flap_deg - s.flap_target_deg) / kFlapRate + 4.0;
    const bool disagree = flap_disagree_.update(should_move, std::max(allowed, 9.0), dt);
    const bool split_fail = std::abs(s.flap_side_deg[0] - s.flap_side_deg[1]) > kFlapSplitLimit;
    flap_latched_fail_ = split_fail || (flap_latched_fail_ && away);
    s.flaps_fail = disagree || split_fail;
    if (!s.flaps_fail) s.flap_indicated_deg = s.flap_deg;
}

void FlightControlSystem::updateSpeedbrakes(double dt, const Context& c, FlightControlState& s) {
    const FlightControls& f = c.ctl.flt;
    const bool ground = c.st.gear.on_ground;
    const bool pressure = c.st.hyd.system_psi > kMinHydPsi;
    const bool brake_power = c.cb.use(speedbrake_);
    const bool spoiler_power = c.cb.use(ground_spoiler_);
    const bool detent = f.ground_spoiler_detent;

    const double handle = detent ? 1.0 : clamp01(f.speedbrake_handle);
    const double full = detent && ground ? kSpeedbrakeGroundDeg : kSpeedbrakeFlightDeg;
    const double wanted = brake_power && pressure ? handle * full : 0.0;
    const double spoiler =
        detent && ground && spoiler_power && pressure && !c.flt[Fault::GroundSpoiler]
            ? kGroundSpoilerDeg
            : 0.0;
    for (const int i : kSides) {
        if (!c.flt[Fault::SpeedbrakeJam]) {
            s.speedbrake_deg[i] = approach(s.speedbrake_deg[i], wanted, kPanelRate, dt);
        }
        s.ground_spoiler_deg[i] = approach(s.ground_spoiler_deg[i], spoiler, kSpoilerRate, dt);
    }
    s.speedbrakes_extended = s.speedbrake_deg[0] > 1.0 || s.speedbrake_deg[1] > 1.0;
    s.ground_spoilers_extended = s.ground_spoiler_deg[0] > 1.0 || s.ground_spoiler_deg[1] > 1.0;

    const bool brake_off = std::abs(s.speedbrake_deg[0] - handle * full) > 3.0;
    s.speedbrakes_fail = speedbrake_disagree_.update(brake_off, 3.0, dt);
    const bool spoiler_expected = detent && ground;
    const bool spoiler_off = spoiler_expected != (s.ground_spoiler_deg[0] > 30.0);
    s.ground_spoilers_fail = spoiler_disagree_.update(spoiler_off, 1.5, dt) || (detent && !ground);
}

void FlightControlSystem::updateRudderBias(double dt, const Context& c, FlightControlState& s) {
    const bool test = c.ctl.alerts.system_test == kTestRudderBias;
    const bool powered = c.cb.use(rudder_bias_);
    const bool open = powered && !test && !c.flt[Fault::RudderBiasValve];
    s.rudder_bias_fail = !open;
    const double left = c.st.eng[kLeft].bleed_psi;
    const double right = c.st.eng[kRight].bleed_psi;
    const double most = std::max(left, right);
    // The actuator pushes the rudder toward the engine with more bleed pressure.
    const double imbalance = most > 20.0 ? (right - left) / most : 0.0;
    const double dead_banded = std::abs(imbalance) < 0.1 ? 0.0 : imbalance;
    const double strength = clamp01(most / 90.0) * clamp01(c.env.ias_kt / 80.0);
    s.rudder_bias =
        lag(s.rudder_bias, open ? dead_banded * strength * kMaxRudderBias : 0.0, 0.4, dt);
}

void FlightControlSystem::updateTakeoffWarning(const Context& c, FlightControlState& s) {
    const bool ground = c.st.gear.on_ground;
    const bool unsafe = s.flap_deg > kFlapTakeoffMax || !s.trim_in_takeoff_range ||
                        s.speedbrakes_extended || s.ground_spoilers_extended;
    // The manual gives two thresholds for the red message; table 15-1 (CRU detent) is used.
    const double most = std::max(c.ctl.eng.tla_deg[kLeft], c.ctl.eng.tla_deg[kRight]);
    const bool advanced = most >= kTlaCruise - kTlaDetentTolerance;
    s.no_takeoff_red = ground && unsafe && advanced;
    s.no_takeoff_cyan = ground && unsafe && !advanced;
    s.no_takeoff_annunciator = (ground && !s.trim_in_takeoff_range) || c.st.alerts.annunciator_test;
}

}  // namespace cj4
