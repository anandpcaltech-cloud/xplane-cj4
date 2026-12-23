#include "cj4/aircraft.h"

#include <utility>

#include "cj4/alerts.h"
#include "cj4/autoflight.h"
#include "cj4/avionics.h"
#include "cj4/cabin_systems.h"
#include "cj4/electrical.h"
#include "cj4/environmental.h"
#include "cj4/fire.h"
#include "cj4/flight_controls.h"
#include "cj4/fuel.h"
#include "cj4/hydraulics.h"
#include "cj4/ice_rain.h"
#include "cj4/landing_gear.h"
#include "cj4/pneumatics.h"
#include "cj4/powerplant.h"
#include "cj4/surveillance.h"
#include "cj4/weight_balance.h"

namespace cj4 {

struct Aircraft::Systems {
    Systems(Breakers& cb, const NavDatabase& database, SystemState& state)
        : electrical(cb),
          fuel(cb),
          powerplant(cb),
          fire(cb),
          pneumatics(cb),
          ice(cb),
          air(cb),
          pressurization(cb),
          hydraulics(cb),
          gear(cb),
          brakes(cb),
          flight_controls(cb),
          oxygen(cb),
          lighting(cb),
          cabin(cb),
          avionics(cb),
          surveillance(cb),
          fms(database),
          autoflight(cb),
          alerts(cb),
          cdus{Cdu(fms, state, kLeft), Cdu(fms, state, kRight)} {}

    ElectricalSystem electrical;
    FuelSystem fuel;
    Powerplant powerplant;
    FireSystem fire;
    PneumaticSystem pneumatics;
    IceRainSystem ice;
    AirConditioning air;
    Pressurization pressurization;
    HydraulicSystem hydraulics;
    LandingGear gear;
    BrakeSystem brakes;
    FlightControlSystem flight_controls;
    OxygenSystem oxygen;
    LightingSystem lighting;
    CabinSystem cabin;
    Avionics avionics;
    SurveillanceSystem surveillance;
    Fms fms;
    Autoflight autoflight;
    AlertSystem alerts;
    Pair<Cdu> cdus;
};

Aircraft::Aircraft(Breakers breakers, const NavDatabase& database)
    : breakers_(std::move(breakers)), database_(database) {
    rebuild();
}

Aircraft::~Aircraft() = default;

Fms& Aircraft::fms() {
    return systems_->fms;
}
Cdu& Aircraft::cdu(int side) {
    return systems_->cdus[static_cast<std::size_t>(side)];
}

void Aircraft::rebuild() {
    state_ = SystemState{};
    accumulator_ = 0.0;
    breakers_.setBusVolts({});
    breakers_.step(kStepSeconds);  // drops demand left over from the previous flight
    systems_ = std::make_unique<Systems>(breakers_, database_, state_);
}

void Aircraft::update(double seconds, const Env& env) {
    accumulator_ = std::min(accumulator_ + std::max(0.0, seconds), kMaxCatchUpSeconds);
    while (accumulator_ >= kStepSeconds) {
        step(env);
        accumulator_ -= kStepSeconds;
    }
}

void Aircraft::applyInterlocks() {
    effective_ = controls_;
    if (controls_.flt.control_lock) {
        // PTM 14-2: the lock pins the surfaces neutral and holds the throttles at idle.
        effective_.eng.tla_deg = {kTlaIdle, kTlaIdle};
        effective_.flt.yoke_pitch = 0.0;
        effective_.flt.yoke_roll = 0.0;
        effective_.flt.pedals = 0.0;
    }
}

void Aircraft::step(const Env& env) {
    constexpr double dt = kStepSeconds;
    applyInterlocks();
    const Context c{env, effective_, faults_, state_, breakers_};
    SystemState& s = state_;
    Systems& y = *systems_;
    s.time_s += dt;

    // The network is solved with the load that the systems asked for in the previous step. The
    // breakers then turn that load into currents and start collecting the next one.
    y.electrical.update(dt, c, s.elec);
    breakers_.step(dt);

    y.fuel.update(dt, c, s.fuel);
    y.powerplant.update(dt, c, s.eng);
    y.fire.update(dt, c, s.fire);
    y.pneumatics.update(dt, c, s.bleed);
    y.ice.update(dt, c, s.ice);
    y.air.update(dt, c, s.ecs);
    y.pressurization.update(dt, c, s.press);
    y.hydraulics.update(dt, c, s.hyd);
    y.gear.update(dt, c, s.gear);
    y.brakes.update(dt, c, s.gear);
    y.flight_controls.update(dt, c, s.flt);
    y.oxygen.update(dt, c, s.oxy);
    y.lighting.update(dt, c, s.lights);
    y.cabin.update(dt, c, s.cabin);
    y.avionics.update(dt, c, s.av);
    y.surveillance.update(dt, c, s.surv);
    y.fms.update(dt, c, s.fms);
    y.autoflight.update(dt, c, s.af);
    updateWeightBalance(c, s.weight);
    y.alerts.update(dt, c, s.alerts);
}

void Aircraft::coldAndDark() {
    const Pair<double> tanks = state_.fuel.tank_lb;
    const LoadingControls load = controls_.load;
    controls_ = Controls{};
    controls_.load = load;
    controls_.gear.park_brake = true;
    faults_.clearAll();
    breakers_.resetAll();
    rebuild();
    state_.fuel.tank_lb = tanks;
}

void Aircraft::setNormalSwitches() {
    Controls& k = controls_;
    k.elec.gen = {kGenOn, kGenOn};
    k.elec.battery = kBattOn;
    k.elec.avionics = kAvionicsOn;
    k.elec.standby_display = kStandbyOn;
    k.eng.run = {true, true};
    k.lights.emergency = kEmerLightsArm;
    k.lights.nav = true;
    k.lights.beacon = true;
    k.lights.passenger = kPassLightsSafety;
    k.ice.pitot_static = {true, true};
    k.alerts = AlertControls{};
}

void Aircraft::setRunningEngines(double tla_deg) {
    controls_.eng.tla_deg = {tla_deg, tla_deg};
    for (EngineState& e : state_.eng) {
        e.mode = EngineMode::kRunning;
        e.running = true;
        e.n1 = e.n1_target = 25.0;
        e.n2 = e.acc_n2 = 60.0;
        e.itt_c = 500.0;
        e.oil_temp_c = 60.0;
        e.oil_press_psi = 50.0;
    }
    state_.fuel.pressure_psi = {14.0, 14.0};
    state_.elec.gen_field = {true, true};
    systems_->powerplant.primeRunning();
}

void Aircraft::settle(const Env& env, double seconds) {
    const int steps = static_cast<int>(seconds / kStepSeconds);
    for (int i = 0; i < steps; ++i) step(env);
}

void Aircraft::readyToTaxi(const Env& env) {
    coldAndDark();
    setNormalSwitches();
    setRunningEngines(kTlaIdle);
    controls_.gear.park_brake = true;
    settle(env, 60.0);
    systems_->fms.setPosition(env.lat_deg, env.lon_deg);
    settle(env, 1.0);
}

void Aircraft::inFlight(const Env& env) {
    coldAndDark();
    setNormalSwitches();
    controls_.gear.park_brake = false;
    controls_.gear.handle_down = false;
    controls_.lights.strobe = true;
    state_.gear.position = {0.0, 0.0, 0.0};
    state_.gear.down_locked = {false, false, false};
    state_.gear.up_locked = {true, true, true};
    state_.gear.on_ground = false;
    state_.gear.squat = {false, false, false};
    state_.press.cabin_alt_ft = std::min(8000.0, std::max(0.0, env.pressure_alt_ft * 0.17));
    setRunningEngines(kTlaCruise);
    settle(env, 60.0);
    systems_->fms.setPosition(env.lat_deg, env.lon_deg);
    settle(env, 1.0);
}

}  // namespace cj4
