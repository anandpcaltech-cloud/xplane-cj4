// Air data, attitude and heading, displays and reversion, data concentrators, radios, comparators
// and stall warning (PTM chapter 16).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

/// Maximum operating speed at an altitude, as calibrated airspeed.
double maxOperatingSpeedKt(double pressure_alt_ft);

class Avionics {
  public:
    explicit Avionics(Breakers& cb);
    void update(double dt, const Context& c, AvionicsState& s);

  private:
    /// Remembers the total pressure trapped in a pitot tube when ice blocks it.
    struct PitotTube {
        bool blocked = false;
        double trapped_psi = 0.0;
    };

    void updatePower(const Context& c);
    void updateAirData(double dt, const Context& c, AvionicsState& s);
    void updateAttitude(double dt, const Context& c, AvionicsState& s);
    void updateStandby(double dt, const Context& c, AvionicsState& s);
    void updateDisplays(double dt, const Context& c, AvionicsState& s);
    void updateProcessors(const Context& c, AvionicsState& s);
    void updateRadios(const Context& c, AvionicsState& s);
    void updateComparators(const Context& c, AvionicsState& s) const;
    void updateStallWarning(const Context& c, AvionicsState& s);
    double pitotAirspeed(const Context& c, std::size_t tube);
    /// Requests a circuit that the AVIONICS switch controls; `dispatch` marks loads that the
    /// DISPATCH position also feeds.
    bool avionicsUse(Breakers& cb, BreakerId id, bool dispatch = false) const;

    Pair<BreakerId> adc_;
    Pair<BreakerId> ahrs_;
    Pair<BreakerId> pfd_;
    Pair<BreakerId> mfd_;
    Pair<BreakerId> dcp_;
    Pair<BreakerId> ccp_;
    Pair<BreakerId> dcu_;
    Pair<BreakerId> iaps_;
    Pair<BreakerId> cdu_;
    Pair<BreakerId> gps_;
    Pair<BreakerId> audio_;
    std::array<BreakerId, 3> com_;
    Pair<BreakerId> nav_;
    Pair<BreakerId> dme_;
    Pair<BreakerId> xpdr_;
    BreakerId adf_;
    BreakerId hf_;
    BreakerId satphone_;
    BreakerId radalt_;
    BreakerId standby_;
    BreakerId fgp_;
    BreakerId fsu_;
    BreakerId dbu_;
    BreakerId dispatch_;
    BreakerId stall_;
    Pair<BreakerId> shaker_;
    BreakerId cvr_;
    BreakerId fdr_;

    bool on_ = false;
    bool dispatch_power_ = false;    ///< DISPATCH with the battery switch off, hot-bus feed
    bool dispatch_battery_ = false;  ///< DISPATCH with the battery switch on
    std::array<PitotTube, 3> pitot_{};
    Pair<double> heading_offset_{0.0, 0.0};
    double standby_seconds_left_ = 180.0;
    Pair<double> previous_ias_{0.0, 0.0};
};

}  // namespace cj4
