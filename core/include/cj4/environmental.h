// Cabin temperature control, vapor-cycle cooling (PTM chapter 11) and pressurization (chapter 12).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class AirConditioning {
  public:
    explicit AirConditioning(Breakers& cb);
    void update(double dt, const Context& c, EcsState& s);

  private:
    void updateFlow(double dt, const Context& c, EcsState& s);
    void updateCompressor(double dt, const Context& c, EcsState& s);
    void updateDucts(double dt, const Context& c, EcsState& s);
    void updateZones(double dt, const Context& c, EcsState& s);

    BreakerId cockpit_ctl_;
    BreakerId cabin_ctl_;
    BreakerId vortex_;
    BreakerId compressor_;
    BreakerId climate_ctl_;
    std::array<BreakerId, 3> fans_;
};

class Pressurization {
  public:
    explicit Pressurization(Breakers& cb);
    void update(double dt, const Context& c, PressurizationState& s);
    /// Cabin altitude the automatic schedule allows at an aircraft altitude.
    static double scheduleFt(double aircraft_alt_ft);

  private:
    double targetFt(const Context& c, PressurizationState& s, double& rate_limit) const;
    void updateController(double dt, const Context& c, PressurizationState& s);
    void updateCabin(double dt, const Context& c, PressurizationState& s);
    void updateWarnings(double dt, const Context& c, PressurizationState& s);

    BreakerId controller_;
    BreakerId dump_;
    BreakerId monitor_;
    double takeoff_ft_ = 0.0;
    double above_high_seconds_ = 0.0;
    bool descending_ = false;
    double peak_alt_ft_ = 0.0;
};

}  // namespace cj4
