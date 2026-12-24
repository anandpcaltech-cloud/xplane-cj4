#include "cj4/landing_gear.h"

#include <algorithm>

#include "cj4/alerts.h"

namespace cj4 {
namespace {

// PTM chapter 14
constexpr double kExtendHoldSeconds = 60.0;
constexpr double kPumpOnPsi = 1175.0;
constexpr double kPumpOffPsi = 1500.0;
constexpr double kMaxBrakePsi = 1000.0;
constexpr double kEmergencyBrakePsi = 450.0;
constexpr double kBrakeLowPsi = 900.0;
constexpr double kParkMinTrappedPsi = 600.0;
constexpr double kLockedWheelRatio = 0.30;
constexpr double kLockedWheelMinKt = 25.0;
constexpr double kAntiskidMinKt = 12.0;
constexpr double kTouchdownSeconds = 3.0;
constexpr double kMaxSteerDeg = 20.0;
constexpr double kNitrogenFullPsi = 2200.0;

// Estimates
constexpr double kGearMinHydPsi = 1200.0;
constexpr double kRetractSeconds = 6.0;
constexpr double kExtendSeconds = 6.0;
constexpr double kFreeFallSeconds = 11.0;
constexpr double kFreeFallLockIasKt = 150.0;
constexpr double kBlowdownPsi = 1300.0;
constexpr double kBlowdownMinPsi = 900.0;
constexpr double kPumpPsiPerSec = 55.0;
constexpr double kAccumulatorPrechargePsi = 650.0;
constexpr double kAccumulatorPerApplication = 0.05;  // psi lost per psi applied to one brake
constexpr double kFusePlugC = 650.0;

}  // namespace

LandingGear::LandingGear(Breakers& cb)
    : control_(cb.claim("GEAR_CTL")),
      indication_(cb.claim("GEAR_IND")),
      squat_(cb.claim("SQUAT_SW")) {}

void LandingGear::update(double dt, const Context& c, GearState& s) {
    updateSquat(c, s);
    updateGear(dt, c, s);
    updateLights(c, s);
    updateHorn(c, s);
}

void LandingGear::updateSquat(const Context& c, GearState& s) {
    const bool powered = c.cb.use(squat_);
    for (std::size_t i = 0; i < s.squat.size(); ++i) {
        // An unpowered switch holds its last reading.
        if (powered) s.squat[i] = c.env.wheel_on_ground[i];
    }
    if (c.flt[Fault::SquatSwitch]) s.squat[1] = !c.env.wheel_on_ground[1];
    const int count = static_cast<int>(std::count(s.squat.begin(), s.squat.end(), true));
    s.on_ground = count >= 2;
    s.squat_miscompare = count == 1 || count == 2;
}

void LandingGear::updateGear(double dt, const Context& c, GearState& s) {
    const bool powered = c.cb.use(control_);
    // The handle cannot be moved to UP with weight on wheels.
    const bool down = c.ctl.gear.handle_down || s.on_ground;
    const bool all_down =
        std::all_of(s.down_locked.begin(), s.down_locked.end(), [](bool locked) { return locked; });
    const bool all_up =
        std::all_of(s.up_locked.begin(), s.up_locked.end(), [](bool locked) { return locked; });

    extend_hold_seconds_ = down && all_down ? extend_hold_seconds_ + dt : 0.0;
    int valve = 0;
    if (down) {
        valve = extend_hold_seconds_ < kExtendHoldSeconds ? 1 : 0;
    } else {
        valve = all_up ? 0 : -1;
    }
    s.valve = powered ? valve : 0;

    if (c.ctl.gear.aux_blowdown && !s.blown_down && s.nitrogen_psi > kBlowdownMinPsi) {
        s.blown_down = true;
        s.nitrogen_psi -= kBlowdownPsi;
    }
    // Nitrogen in the lines blocks a normal retraction until maintenance bleeds them (PTM 14-7).
    if (s.blown_down && s.valve < 0) s.valve = 0;
    if (s.on_ground && !c.st.eng[0].running && !c.st.eng[1].running && !c.ctl.gear.aux_blowdown) {
        s.blown_down = false;
    }

    const double pressure = clamp01((c.st.hyd.system_psi - 400.0) / 2200.0);
    const bool hydraulic = c.st.hyd.system_psi > kGearMinHydPsi;
    const std::array<Fault, 3> stuck{Fault::GearActuatorNose, Fault::GearActuatorL,
                                     Fault::GearActuatorR};
    for (std::size_t i = 0; i < s.position.size(); ++i) {
        double& pos = s.position[i];
        const bool jammed = c.flt[stuck[i]];
        const bool extend = (s.valve > 0 && hydraulic && !jammed) || s.blown_down;
        const bool retract = s.valve < 0 && hydraulic && !jammed;
        if (extend || c.ctl.gear.aux_release) released_[i] = true;
        if (extend) {
            pos += dt / kExtendSeconds * (s.blown_down ? 1.0 : pressure);
        } else if (retract) {
            released_[i] = false;
            pos -= dt / kRetractSeconds * pressure;
        } else if (released_[i] && !s.down_locked[i]) {
            // Free fall: slipstream has to push the leg over the last part into the lock.
            const double reach = c.env.ias_kt > kFreeFallLockIasKt && !jammed ? 1.0 : 0.94;
            if (pos < reach) pos = std::min(reach, pos + dt / kFreeFallSeconds);
        }
        pos = clamp01(pos);
        s.down_locked[i] = pos >= 1.0;
        s.up_locked[i] = pos <= 0.0;
        s.doors_open[i] = pos > 0.02;
    }
    if (c.flt[Fault::GearBottleLeak]) s.nitrogen_psi = std::max(0.0, s.nitrogen_psi - 2.0 * dt);
    const bool steer = s.squat[0] && s.down_locked[0] && !c.ctl.flt.control_lock;
    s.nose_steer_deg = steer ? c.st.flt.rudder * kMaxSteerDeg : 0.0;
}

void LandingGear::updateLights(const Context& c, GearState& s) {
    const bool powered = c.cb.use(indication_);
    const bool test = c.ctl.alerts.system_test == kTestLandingGear;
    const bool down = c.ctl.gear.handle_down || s.on_ground;
    for (std::size_t i = 0; i < s.green.size(); ++i) {
        const bool sensed = s.down_locked[i] && !(i == 1 && c.flt[Fault::GearDownSensor]);
        const bool matches = down ? sensed : s.up_locked[i];
        s.green[i] = powered && ((down && sensed) || test);
        s.red[i] = powered && (!matches || test);
    }
    s.down_monitor_fail = powered && ((c.flt[Fault::GearDownSensor] && s.down_locked[1]) || test);
}

void LandingGear::updateHorn(const Context& c, GearState& s) const {
    const double left = c.ctl.eng.tla_deg[kLeft];
    const double right = c.ctl.eng.tla_deg[kRight];
    const double cruise = kTlaCruise - kTlaDetentTolerance;
    const bool both_low = left < cruise && right < cruise;
    if (c.ctl.alerts.system_test == kTestLandingGear) {
        s.horn = both_low;
        return;
    }
    const bool unlocked = !s.down_locked[0] || !s.down_locked[1] || !s.down_locked[2];
    // One engine out but not secured: only the other throttle counts (PTM 14-4).
    const auto engine_out = [&](int i) { return !c.st.eng[i].running && !c.st.eng[i].secured; };
    const bool single_low =
        (engine_out(kLeft) && right < cruise) || (engine_out(kRight) && left < cruise);
    const auto& av = c.st.av;
    const bool flaps_landing = c.st.flt.flap_deg > 15.5;
    const bool low = av.radalt_valid && av.radalt_ft < 500.0;
    const bool slow = !av.radalt_valid && av.aoa_norm > 0.4;
    const bool throttles = both_low || single_low;
    s.horn = unlocked && !s.on_ground && throttles && (flaps_landing || low || slow);
}

// ---------------------------------------------------------------------------------------------

BrakeSystem::BrakeSystem(Breakers& cb)
    : pump_(cb.claim("BRAKE_PUMP")), antiskid_(cb.claim("ANTISKID")) {}

void BrakeSystem::update(double dt, const Context& c, GearState& s) {
    ground_seconds_ = c.env.allMainOnGround() ? ground_seconds_ + dt : 0.0;
    updatePump(dt, c, s);
    updateAntiskid(dt, c, s);
    updatePressure(dt, c, s);
    updateHeat(dt, c, s);
}

void BrakeSystem::updatePump(double dt, const Context& c, GearState& s) {
    if (s.accumulator_psi < kPumpOnPsi) s.pump_on = true;
    if (s.accumulator_psi >= kPumpOffPsi || !c.ctl.gear.handle_down) s.pump_on = false;
    const bool running = s.pump_on && c.cb.use(pump_) && !c.flt[Fault::BrakePump];
    if (running && s.brake_fluid_cuin > 10.0) {
        s.accumulator_psi = std::min(kPumpOffPsi, s.accumulator_psi + kPumpPsiPerSec * dt);
    }
    const bool low = s.accumulator_psi < kBrakeLowPsi && c.ctl.gear.handle_down;
    const bool delayed = low_pressure_.update(low, 8.0, dt);
    s.brake_pressure_low = low && (delayed || s.on_ground);
}

void BrakeSystem::updateAntiskid(double dt, const Context& c, GearState& s) {
    const bool powered = c.cb.use(antiskid_);
    const bool test = c.ctl.alerts.system_test == kTestAntiskid;
    self_test_seconds_ = test ? self_test_seconds_ + dt : 0.0;
    const bool pressure_fault = antiskid_pressure_.update(s.brake_pressure_low, 8.0, dt);
    s.antiskid_ok = powered && !c.flt[Fault::Antiskid];
    s.antiskid_fail = !s.antiskid_ok || pressure_fault || (s.brake_pressure_low && s.on_ground) ||
                      (test && self_test_seconds_ < 6.0);
    if (!s.antiskid_ok) {
        s.antiskid_release = {0.0, 0.0};
        return;
    }

    const Pair<double>& wheel = c.env.wheel_speed_kt;
    const double fastest = std::max(wheel[kLeft], wheel[kRight]);
    const double reference = std::max(fastest, c.env.groundspeed_kt * 0.98);
    const bool airborne = !s.squat[1] && !s.squat[2];
    const bool spun_up = fastest > 0.7 * c.env.groundspeed_kt;
    const bool touchdown = airborne || (ground_seconds_ < kTouchdownSeconds && !spun_up);
    for (const int i : kSides) {
        double release = 0.0;
        const double slip = reference > 1.0 ? 1.0 - wheel[i] / reference : 0.0;
        if (reference > kAntiskidMinKt && slip > 0.12) release = clamp01((slip - 0.12) / 0.15);
        const bool locked = wheel[i] < kLockedWheelRatio * wheel[1 - i];
        if (locked && wheel[1 - i] > kLockedWheelMinKt) release = 1.0;
        if (touchdown) release = 1.0;
        s.antiskid_release[i] = release;
    }
}

void BrakeSystem::updatePressure(double dt, const Context& c, GearState& s) {
    const double available = s.accumulator_psi > kAccumulatorPrechargePsi
                                 ? std::min(s.accumulator_psi, kMaxBrakePsi)
                                 : 0.0;
    const Pair<double> pedals{c.ctl.gear.pedal_brake_l, c.ctl.gear.pedal_brake_r};

    // Nitrogen is vented each time the lever eases, so every new pull costs pressure.
    const double lever = clamp01(c.ctl.gear.emergency_brake);
    if (lever > emergency_applied_) {
        s.nitrogen_psi = std::max(0.0, s.nitrogen_psi - 260.0 * (lever - emergency_applied_));
    }
    emergency_applied_ = lever;
    const double emergency = std::min(s.nitrogen_psi, kEmergencyBrakePsi) * lever;

    if (c.ctl.gear.park_brake && !parked_) s.park_trapped_psi = {0.0, 0.0};
    parked_ = c.ctl.gear.park_brake;
    for (const int i : kSides) {
        const double before = s.brake_psi[i];
        const double pedal = clamp01(pedals[i]) * available * (1.0 - s.antiskid_release[i]);
        if (parked_) {
            s.park_trapped_psi[i] = std::max(s.park_trapped_psi[i], pedal);
            if (s.park_trapped_psi[i] > kParkMinTrappedPsi) {
                s.park_trapped_psi[i] = lag(s.park_trapped_psi[i], kParkMinTrappedPsi, 7200.0, dt);
            }
        } else {
            s.park_trapped_psi[i] = 0.0;
        }
        const double wanted = std::max({pedal, s.park_trapped_psi[i], emergency});
        s.brake_psi[i] = lag(before, wanted, 0.06, dt);
        const double applied = s.brake_psi[i] - before;
        if (applied > 0.0 && pedal > emergency) {
            s.accumulator_psi =
                std::max(0.0, s.accumulator_psi - applied * kAccumulatorPerApplication);
        }
    }
}

void BrakeSystem::updateHeat(double dt, const Context& c, GearState& s) {
    for (const int i : kSides) {
        const double power = s.brake_psi[i] * c.env.wheel_speed_kt[i];  // proportional to watts
        s.brake_temp_c[i] += power * 3.0e-4 * dt;
        const double tau = c.env.groundspeed_kt > 60.0 ? 500.0 : 1100.0;
        s.brake_temp_c[i] = lag(s.brake_temp_c[i], c.env.oat_c, tau, dt);
        if (s.brake_temp_c[i] > kFusePlugC) s.fuse_plug_melted[i] = true;
    }
}

}  // namespace cj4
