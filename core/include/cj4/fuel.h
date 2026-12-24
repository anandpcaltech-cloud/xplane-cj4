// Wing tanks, feed hoppers, ejector and boost pumps, transfer, gauging and single-point refuelling
// (PTM chapter 5).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

inline constexpr double kTankCapacityLb = 2905.0;  // PTM 5-1

class FuelSystem {
  public:
    explicit FuelSystem(Breakers& cb);
    void update(double dt, const Context& c, FuelState& s);

  private:
    void updatePumps(double dt, const Context& c, FuelState& s, int side);
    void updateTank(double dt, const Context& c, FuelState& s, int side);
    void updateTransfer(double dt, const Context& c, FuelState& s);
    void updateRefuelling(double dt, const Context& c, FuelState& s, int side);
    void updateIndications(double dt, const Context& c, FuelState& s, int side);

    Pair<BreakerId> boost_;
    Pair<BreakerId> firewall_;
    Pair<BreakerId> quantity_;
    BreakerId transfer_;
    BreakerId low_fuel_;
    Pair<bool> low_pressure_latch_{false, false};
    Pair<OnDelay> low_annunciator_;
};

}  // namespace cj4
