// Single hydraulic system with two engine-driven pumps (PTM chapter 13).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class HydraulicSystem {
  public:
    explicit HydraulicSystem(Breakers& cb);
    void update(double dt, const Context& c, HydraulicState& s);

  private:
    Pair<BreakerId> firewall_;
    BreakerId indication_;
};

}  // namespace cj4
