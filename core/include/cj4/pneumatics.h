// Bleed air supply to the cabin, the service air regulator and leak detection (PTM chapter 9).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class PneumaticSystem {
  public:
    explicit PneumaticSystem(Breakers& cb);
    void update(double dt, const Context& c, BleedState& s);

  private:
    void updateLeaks(const Context& c, BleedState& s);
    void updateCabinValves(double dt, const Context& c, BleedState& s);

    Pair<BreakerId> valve_;
    BreakerId leak_;
    BreakerId blower_;
};

}  // namespace cj4
