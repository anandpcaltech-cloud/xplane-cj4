// DC and AC power: battery, two starter-generators, two alternators with the AC-DC converter,
// external power, relays, current limiters and all distribution buses (PTM chapter 2).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class ElectricalSystem {
  public:
    explicit ElectricalSystem(Breakers& cb);
    void update(double dt, const Context& c, ElectricalState& s);

  private:
    void updateGenerators(const Context& c, ElectricalState& s);
    void updateStarters(double dt, const Context& c, ElectricalState& s);
    void updateAlternators(const Context& c, ElectricalState& s);
    void updateRelays(const Context& c, ElectricalState& s);
    void solveNetwork(const Context& c, ElectricalState& s);
    void updateLimiters(double dt, const Context& c, ElectricalState& s);
    void updateBattery(double dt, const Context& c, ElectricalState& s);
    void updateOvercurrent(double dt, ElectricalState& s);
    void updateEmergencyPacks(double dt, const Context& c, ElectricalState& s);

    Pair<BreakerId> gen_ctl_;
    Pair<BreakerId> start_ctl_;
    Pair<BreakerId> ws_heat_;
    BreakerId batt_mon_;
    BreakerId tru_ctl_;
    BreakerId emer_lights_;

    Pair<bool> start_latched_{false, false};
    Pair<double> start_seconds_{0.0, 0.0};
    Pair<double> gen_closed_seconds_{0.0, 0.0};
    Pair<double> limiter_amps_{0.0, 0.0};
    Pair<double> limiter_heat_{0.0, 0.0};
    Pair<OnDelay> overcurrent_;
    double starters_open_seconds_ = 1000.0;
    bool emer_from_hot_ = false;
    bool non_converted_closed_ = true;
};

}  // namespace cj4
