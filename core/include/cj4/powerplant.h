// FJ44-4A engines with dual-channel FADEC, ignition and oil systems (PTM chapter 7).
// Pressures, temperatures and spool times that the training manual does not give are estimates.
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class Powerplant {
  public:
    explicit Powerplant(Breakers& cb);
    void update(double dt, const Context& c, Pair<EngineState>& s);
    /// Restores the internal timers that match an engine state set directly, for quick starts.
    void primeRunning();

    /// Takeoff N1 that the FADEC would schedule for these conditions.
    static double takeoffN1(double oat_c, double pressure_alt_ft);
    static double throttleToN1(double tla_deg, double takeoff_n1);

  private:
    void updateFadec(double dt, const Context& c, EngineState& e, int side);
    void updateIgnition(const Context& c, EngineState& e, int side);
    void updateMode(double dt, const Context& c, EngineState& e, int side);
    void updateSpools(double dt, const Context& c, EngineState& e, int side);
    void updateTemperatures(double dt, const Context& c, EngineState& e, int side);
    void updateOil(double dt, const Context& c, EngineState& e, int side);
    void updateLimits(double dt, EngineState& e, int side);

    Pair<BreakerId> fadec_a_;
    Pair<BreakerId> fadec_b_;
    Pair<BreakerId> ign_1_;
    Pair<BreakerId> ign_2_;
    Pair<BreakerId> oil_ind_;
    Pair<bool> fadec_latched_fault_{false, false};
    Pair<bool> fadec_dead_{false, false};
    Pair<double> light_off_seconds_{0.0, 0.0};
    Pair<double> amber_itt_seconds_{0.0, 0.0};
    Pair<double> amber_oil_press_seconds_{0.0, 0.0};
    Pair<double> amber_oil_temp_seconds_{0.0, 0.0};
    Pair<double> amber_n2_seconds_{0.0, 0.0};
};

}  // namespace cj4
