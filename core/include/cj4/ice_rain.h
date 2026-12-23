// Wing, engine inlet, windshield, sensor and tail ice protection, plus ice accretion
// (PTM chapter 10).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class IceRainSystem {
  public:
    explicit IceRainSystem(Breakers& cb);
    void update(double dt, const Context& c, IceState& s);

  private:
    void updateWing(double dt, const Context& c, IceState& s, int side);
    void updateInlet(double dt, const Context& c, IceState& s, int side);
    void updateWindshield(double dt, const Context& c, IceState& s, int side);
    void updateSensors(double dt, const Context& c, IceState& s);
    void updateTail(double dt, const Context& c, IceState& s);
    void updateAccretion(double dt, const Context& c, IceState& s);

    Pair<BreakerId> wing_ctl_;
    Pair<BreakerId> engine_ctl_;
    BreakerId crossflow_;
    std::array<BreakerId, 3> pitot_;
    Pair<BreakerId> static_;
    BreakerId aoa_;
    Pair<BreakerId> t2_;
    Pair<BreakerId> tail_;
    BreakerId drain_;
    BreakerId ice_light_;

    Pair<double> wing_on_seconds_{0.0, 0.0};
    Pair<double> wing_start_temp_{0.0, 0.0};
    Pair<double> wing_cold_seconds_{0.0, 0.0};
    Pair<double> engine_on_seconds_{0.0, 0.0};
    Pair<double> engine_start_temp_{0.0, 0.0};
    Pair<bool> wing_supply_trip_{false, false};
    Pair<OnDelay> wing_supply_overtemp_;
    double tail_cycle_seconds_ = 0.0;
    Pair<double> tail_fault_seconds_{0.0, 0.0};
};

}  // namespace cj4
