// Terrain awareness, traffic avoidance, weather radar, datalink weather and lightning detection
// (PTM 16-41 to 16-48).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class SurveillanceSystem {
  public:
    explicit SurveillanceSystem(Breakers& cb);
    void update(double dt, const Context& c, SurveillanceState& s);

    /// Radio-altitude and descent-rate limits of the "sink rate" and "pull up" envelopes.
    static double sinkRateLimitFpm(double radalt_ft);
    static double pullUpLimitFpm(double radalt_ft);

  private:
    struct TawsAlert {
        int mode = 0;
        int level = 0;
        std::string_view aural;
    };
    void updateTaws(double dt, const Context& c, SurveillanceState& s);
    TawsAlert warningAlert(const Context& c, const SurveillanceState& s) const;
    TawsAlert cautionAlert(const Context& c, const SurveillanceState& s) const;
    TawsAlert selectAlert(const Context& c, const SurveillanceState& s) const;
    void updateCallout(double dt, const Context& c, SurveillanceState& s);
    void updateTcas(double dt, const Context& c, SurveillanceState& s);
    void updateWeather(const Context& c, SurveillanceState& s);

    BreakerId taws_;
    BreakerId tcas_;
    BreakerId radar_;
    BreakerId datalink_;
    BreakerId lightning_;
    RisingEdge gs_cancel_;
    double closure_fpm_ = 0.0;
    double previous_radalt_ft_ = 0.0;
    double peak_climb_ft_ = 0.0;
    double lost_ft_ = 0.0;
    bool after_takeoff_ = false;
    bool called_500_ = false;
    double callout_seconds_ = 0.0;
    double clear_seconds_ = 0.0;
    double traffic_seconds_ = 0.0;
    bool ra_active_ = false;
};

}  // namespace cj4
