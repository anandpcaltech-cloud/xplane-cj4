// Landing gear, nosewheel steering, power brakes and antiskid (PTM chapter 14).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class LandingGear {
  public:
    explicit LandingGear(Breakers& cb);
    void update(double dt, const Context& c, GearState& s);

  private:
    void updateSquat(const Context& c, GearState& s);
    void updateGear(double dt, const Context& c, GearState& s);
    void updateLights(const Context& c, GearState& s);
    void updateHorn(const Context& c, GearState& s) const;

    BreakerId control_;
    BreakerId indication_;
    BreakerId squat_;
    double extend_hold_seconds_ = 0.0;
    std::array<bool, 3> released_{false, false, false};
};

class BrakeSystem {
  public:
    explicit BrakeSystem(Breakers& cb);
    void update(double dt, const Context& c, GearState& s);

  private:
    void updatePump(double dt, const Context& c, GearState& s);
    void updateAntiskid(double dt, const Context& c, GearState& s);
    void updatePressure(double dt, const Context& c, GearState& s);
    void updateHeat(double dt, const Context& c, GearState& s);

    BreakerId pump_;
    BreakerId antiskid_;
    double ground_seconds_ = 0.0;
    OnDelay low_pressure_;
    OnDelay antiskid_pressure_;
    double emergency_applied_ = 0.0;
    bool parked_ = false;
    double self_test_seconds_ = 0.0;
};

}  // namespace cj4
