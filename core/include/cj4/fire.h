// Engine fire detection and extinguishing, baggage smoke detection (PTM chapter 8).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class FireSystem {
  public:
    explicit FireSystem(Breakers& cb);
    void update(double dt, const Context& c, FireState& s);

  private:
    void updateEngine(double dt, const Context& c, FireState& s, int side);

    Pair<BreakerId> detect_;
    Pair<BreakerId> squib_;
    BreakerId smoke_;
    Pair<RisingEdge> fire_button_;
    Pair<RisingEdge> bottle_button_;
    Pair<bool> extinguished_{false, false};
    Pair<double> nacelle_agent_{0.0, 0.0};
};

}  // namespace cj4
