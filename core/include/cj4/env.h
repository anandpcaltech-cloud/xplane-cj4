// What the simulator tells the systems each step. The plugin fills this from X-Plane; tests fill
// it by hand. Nothing in the core library reads the simulator any other way.
#pragma once

#include <array>

#include "cj4/sides.h"

namespace cj4 {

struct Env {
    // Flight condition
    double ias_kt = 0.0;
    double tas_kt = 0.0;
    double mach = 0.0;
    double groundspeed_kt = 0.0;
    double vs_fpm = 0.0;
    double pressure_alt_ft = 0.0;
    double msl_alt_ft = 0.0;
    double agl_ft = 0.0;
    double oat_c = 15.0;
    double altimeter_inhg = 29.92;  ///< true sea-level pressure
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double heading_mag_deg = 0.0;
    double track_mag_deg = 0.0;
    double mag_variation_deg = 0.0;  ///< east positive
    double yaw_rate_dps = 0.0;
    double sideslip_deg = 0.0;
    double load_factor = 1.0;
    double long_accel_g = 0.0;  ///< forward positive
    double aoa_deg = 0.0;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double gross_weight_lb = 14000.0;

    // Ground contact: nose, left main, right main
    std::array<bool, 3> wheel_on_ground{true, true, true};
    Pair<double> wheel_speed_kt{0.0, 0.0};

    // Weather
    double icing_severity = 0.0;  ///< 0 none .. 1 severe
    double precip = 0.0;          ///< 0 none .. 1 heavy
    double solar = 0.5;           ///< 0 night .. 1 full sun on the cockpit

    // Navigation receivers, one entry per NAV radio
    struct NavSignal {
        bool valid = false;
        bool is_localizer = false;
        bool gs_valid = false;
        double course_deg = 0.0;   ///< localizer front course, magnetic
        double radial_deg = 0.0;   ///< magnetic radial the aircraft is on
        double loc_dev_deg = 0.0;  ///< positive: course line is to the right
        double gs_dev_deg = 0.0;   ///< positive: glideslope is above
        double dme_nm = -1.0;      ///< negative when not received
    };
    Pair<NavSignal> nav{};
    int gps_satellites = 9;

    // Terrain and traffic
    double terrain_ahead_clearance_ft = 9999.0;  ///< lowest clearance 60 s ahead
    double obstacle_ahead_clearance_ft = 9999.0;
    struct Traffic {
        bool present = false;
        double range_nm = 99.0;
        double rel_alt_ft = 0.0;
        double closure_kt = 0.0;
        double rel_vs_fpm = 0.0;
    };
    std::array<Traffic, 8> traffic{};

    double utc_hours = 12.0;

    bool allMainOnGround() const { return wheel_on_ground[1] && wheel_on_ground[2]; }
};

}  // namespace cj4
