// Flight guidance computers, autopilot and yaw damper (PTM 16-13 to 16-19).
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class Autoflight {
  public:
    explicit Autoflight(Breakers& cb);
    void update(double dt, const Context& c, AutoflightState& s);

  private:
    struct Buttons {
        bool fd_l, fd_r, ap, yd, disc, sync, sync_released, xfr, hdg, nav, appr, bc, alt, vs, vnav,
            flc, half_bank, toga, trim_moved;
        int heading, altitude, speed, wheel;
        bool heading_push, altitude_push, speed_push;
    };
    enum Edge : std::size_t {
        kFdL,
        kFdR,
        kAp,
        kYd,
        kDisc,
        kXfr,
        kHdg,
        kNav,
        kAppr,
        kBc,
        kAlt,
        kVs,
        kVnav,
        kFlc,
        kHalf,
        kToga,
        kHdgPush,
        kAltPush,
        kSpeedPush,
        kEdgeCount
    };

    Buttons readButtons(const Context& c, const AutoflightState& s);
    void updateHealth(const Context& c, AutoflightState& s);
    void updateEngagement(const Context& c, const Buttons& b, AutoflightState& s);
    void updateSelections(const Context& c, const Buttons& b, AutoflightState& s);
    void selectLateral(const Context& c, const Buttons& b, AutoflightState& s);
    void selectVertical(const Context& c, const Buttons& b, AutoflightState& s);
    void updateLateralCapture(const Context& c, AutoflightState& s);
    void updateVerticalCapture(const Context& c, AutoflightState& s);
    void updateAutomaticModes(const Context& c, AutoflightState& s);
    void updateAltitudeAlert(const Context& c, AutoflightState& s);
    double lateralCommand(const Context& c, AutoflightState& s);
    double verticalCommand(double dt, const Context& c, AutoflightState& s);
    void updateServos(double dt, const Context& c, AutoflightState& s);
    void updateTrim(double dt, const Context& c, AutoflightState& s);

    void disengage(AutoflightState& s, bool abnormal, bool keep_yaw_damper);
    void basicModes(const Context& c, AutoflightState& s);
    void setVertical(const Context& c, AutoflightState& s, VerticalMode mode);
    const DisplaySide& side(const Context& c, const AutoflightState& s) const;

    BreakerId servo_;
    std::array<RisingEdge, kEdgeCount> edges_{};
    int last_heading_knob_ = 0;
    int last_altitude_knob_ = 0;
    int last_speed_knob_ = 0;
    int last_pitch_wheel_ = 0;
    bool last_sync_ = false;
    double roll_hold_deg_ = 0.0;
    double heading_hold_deg_ = 0.0;
    bool hold_heading_ = true;
    double flc_gamma_ = 0.0;
    double previous_ias_ = 0.0;
    double ias_rate_ = 0.0;
    double alpha_ = 2.0;
    double pitch_integral_ = 0.0;
    Pair<double> previous_att_{0.0, 0.0};  ///< pitch, roll
    double pitch_rate_ = 0.0;
    double roll_rate_ = 0.0;
    double last_preselect_ft_ = 10000.0;
    double last_alert_error_ft_ = 0.0;
    bool tracked_altitude_ = false;
    int last_nav_source_ = 0;
    double trim_clock_ = 0.0;
    OnDelay retrim_pitch_;
    OnDelay retrim_roll_;
    double previous_half_bank_alt_ = 0.0;
    bool was_on_ground_ = true;
};

}  // namespace cj4
