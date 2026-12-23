// The complete aircraft: owns every system and advances them together at a fixed rate.
#pragma once

#include <memory>
#include <string>

#include "cj4/breakers.h"
#include "cj4/cdu.h"
#include "cj4/controls.h"
#include "cj4/env.h"
#include "cj4/faults.h"
#include "cj4/fms.h"
#include "cj4/state.h"

namespace cj4 {

class Aircraft {
  public:
    static constexpr double kStepSeconds = 0.02;
    /// Longest time that one call to update() catches up on, so a pause cannot stall the caller.
    static constexpr double kMaxCatchUpSeconds = 0.5;

    /// `database` must outlive the aircraft.
    Aircraft(Breakers breakers, const NavDatabase& database);
    ~Aircraft();
    Aircraft(const Aircraft&) = delete;
    Aircraft& operator=(const Aircraft&) = delete;

    /// Advances by `seconds` of simulated time in fixed steps.
    void update(double seconds, const Env& env);
    void step(const Env& env);

    // Starting conditions
    void coldAndDark();
    void readyToTaxi(const Env& env);
    void inFlight(const Env& env);

    Controls& controls() { return controls_; }
    const Controls& controls() const { return controls_; }
    /// The controls after mechanical interlocks, as the systems see them.
    const Controls& effectiveControls() const { return effective_; }
    SystemState& state() { return state_; }
    const SystemState& state() const { return state_; }
    Faults& faults() { return faults_; }
    Breakers& breakers() { return breakers_; }
    const Breakers& breakers() const { return breakers_; }
    Fms& fms();
    Cdu& cdu(int side);

  private:
    struct Systems;

    void rebuild();
    void applyInterlocks();
    void setRunningEngines(double tla_deg);
    void setNormalSwitches();
    void settle(const Env& env, double seconds);

    Breakers breakers_;
    const NavDatabase& database_;
    Controls controls_;
    Controls effective_;
    SystemState state_;
    Faults faults_;
    std::unique_ptr<Systems> systems_;
    double accumulator_ = 0.0;
};

}  // namespace cj4
