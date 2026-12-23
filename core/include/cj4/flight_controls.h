// Primary controls, trims, flaps, speedbrakes, ground spoilers and rudder bias (PTM chapter 15).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class FlightControlSystem {
  public:
    explicit FlightControlSystem(Breakers& cb);
    void update(double dt, const Context& c, FlightControlState& s);

  private:
    void updatePrimary(const Context& c, FlightControlState& s);
    void updateElevatorTrim(double dt, const Context& c, FlightControlState& s);
    void updateOtherTrims(double dt, const Context& c, FlightControlState& s);
    void updateFlaps(double dt, const Context& c, FlightControlState& s);
    void updateSpeedbrakes(double dt, const Context& c, FlightControlState& s);
    void updateRudderBias(double dt, const Context& c, FlightControlState& s);
    void updateTakeoffWarning(const Context& c, FlightControlState& s);

    BreakerId trim_primary_;
    BreakerId trim_secondary_;
    BreakerId trim_aileron_;
    BreakerId trim_rudder_;
    BreakerId flaps_;
    BreakerId speedbrake_;
    BreakerId ground_spoiler_;
    BreakerId rudder_bias_;
    OnDelay flap_disagree_;
    OnDelay speedbrake_disagree_;
    OnDelay spoiler_disagree_;
    bool flap_latched_fail_ = false;
};

}  // namespace cj4
