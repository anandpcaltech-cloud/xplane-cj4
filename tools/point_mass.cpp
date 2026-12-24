#include "point_mass.h"

#include <algorithm>
#include <cmath>

#include "cj4/fms.h"
#include "cj4/math.h"

namespace cj4::sim {
namespace {

constexpr double kG = 32.174;  // ft/s^2
constexpr double kWingAreaFt2 = 330.0;
constexpr double kStaticThrustLb = 3621.0;  // per engine, published takeoff rating
constexpr double kFpsPerKt = 1.68781;
constexpr double kSeaLevelDensity = 0.0023769;
constexpr double kLiftSlope = 0.095;  // per degree
constexpr double kZeroLiftDrag = 0.021;
constexpr double kInducedDrag = 0.045;
constexpr double kStallAlpha = 16.0;

double density(const Env& e) {
    const double psi = pressurePsiAtAltitude(e.pressure_alt_ft);
    return kSeaLevelDensity * (psi / 14.696) * (288.15 / (e.oat_c + 273.15));
}

double zeroLiftAlpha(const Aircraft& a) {
    return -1.5 - 0.12 * a.state().flt.flap_deg;
}

}  // namespace

PointMass::PointMass() {
    env_.oat_c = 15.0;
}

void PointMass::placeOnGround(double lat_deg, double lon_deg, double elevation_ft,
                              double heading_true) {
    ground_elevation_ft = elevation_ft;
    env_.lat_deg = lat_deg;
    env_.lon_deg = lon_deg;
    env_.msl_alt_ft = env_.pressure_alt_ft = elevation_ft;
    env_.pitch_deg = env_.roll_deg = 0.0;
    heading_true_ = heading_true;
    speed_fps_ = gamma_deg_ = 0.0;
    on_ground_ = true;
    env_.heading_mag_deg = env_.track_mag_deg = wrap360(heading_true - env_.mag_variation_deg);
    env_.oat_c = isaTempC(elevation_ft) + isa_deviation_c;
    env_.agl_ft = 0.0;
    env_.wheel_on_ground = {true, true, true};
    env_.ias_kt = env_.tas_kt = env_.groundspeed_kt = env_.mach = 0.0;
}

void PointMass::placeInFlight(double lat_deg, double lon_deg, double altitude_ft,
                              double heading_true, double tas_kt) {
    placeOnGround(lat_deg, lon_deg, ground_elevation_ft, heading_true);
    env_.msl_alt_ft = env_.pressure_alt_ft = altitude_ft;
    env_.oat_c = isaTempC(altitude_ft) + isa_deviation_c;
    env_.agl_ft = altitude_ft - ground_elevation_ft;
    env_.wheel_on_ground = {false, false, false};
    on_ground_ = false;
    speed_fps_ = tas_kt * kFpsPerKt;
    env_.tas_kt = env_.groundspeed_kt = tas_kt;
    env_.ias_kt = tas_kt * std::sqrt(density(env_) / kSeaLevelDensity);
    env_.mach = tas_kt / (38.968 * std::sqrt(env_.oat_c + 273.15));
    env_.pitch_deg = 3.0;
}

void PointMass::updateRotation(double dt, const Aircraft& aircraft) {
    const FlightControlState& f = aircraft.state().flt;
    const double q = 0.5 * density(env_) * speed_fps_ * speed_fps_;
    const double authority = std::min(q / 100.0, 2.5);
    const double trim_alpha = 2.0 + 1.2 * (f.elevator_trim_deg - 0.5) - 0.08 * f.flap_deg;
    const double pitch_accel =
        authority * (22.0 * f.elevator + 1.6 * (trim_alpha - alpha_deg_)) - 2.4 * pitch_rate_;
    pitch_rate_ += pitch_accel * dt;
    roll_rate_ = lag(roll_rate_, f.aileron * 55.0 * std::sqrt(authority), 0.35, dt);
    env_.pitch_deg = std::clamp(env_.pitch_deg + pitch_rate_ * dt, -60.0, 60.0);
    env_.roll_deg = wrap180(env_.roll_deg + roll_rate_ * dt);
}

void PointMass::updateMotion(double dt, const Aircraft& aircraft) {
    const SystemState& s = aircraft.state();
    const double weight = s.weight.ramp_lb;
    const double rho = density(env_);
    const double q = 0.5 * rho * speed_fps_ * speed_fps_;
    const double sigma = rho / kSeaLevelDensity;
    updateRotation(dt, aircraft);

    alpha_deg_ = std::clamp(env_.pitch_deg - gamma_deg_, -10.0, 25.0);
    const double linear =
        kLiftSlope * (std::min(alpha_deg_, kStallAlpha) - zeroLiftAlpha(aircraft));
    const double cl = linear * (1.0 - 0.3 * s.ice.wing_ice[0]);
    const double brakes = s.flt.speedbrake_deg[0] / 40.0;
    const double gear = (s.gear.position[0] + s.gear.position[1] + s.gear.position[2]) / 3.0;
    const double cd = kZeroLiftDrag + kInducedDrag * cl * cl + 0.018 * gear +
                      0.0012 * s.flt.flap_deg + 0.035 * brakes + 0.02 * s.ice.wing_ice[0];
    const double fraction = s.eng[0].thrust_fraction + s.eng[1].thrust_fraction;
    const double thrust = kStaticThrustLb * fraction * std::pow(sigma, 0.75) *
                          (1.0 - 0.25 * std::min(env_.mach, 0.9));
    const double lift_g = q * kWingAreaFt2 * cl / weight;
    const double drag_g = q * kWingAreaFt2 * cd / weight;
    const double thrust_g = thrust / weight;

    if (on_ground_) {
        updateGround(dt, aircraft, thrust_g - drag_g);
        if (lift_g > 1.0 && env_.pitch_deg > 2.0) on_ground_ = false;
        return;
    }
    const double bank = env_.roll_deg * kDegToRad;
    const double gamma = gamma_deg_ * kDegToRad;
    const double v = std::max(speed_fps_, 50.0);
    accel_g_ = thrust_g - drag_g - std::sin(gamma);
    load_ = lift_g;
    speed_fps_ = std::max(0.0, speed_fps_ + accel_g_ * kG * dt);
    gamma_deg_ += kG / v * (lift_g * std::cos(bank) - std::cos(gamma)) * kRadToDeg * dt;
    const double turn = kG * lift_g * std::sin(bank) / v * kRadToDeg;
    heading_true_ = wrap360(heading_true_ + turn * dt);
    env_.yaw_rate_dps = turn;
    env_.vs_fpm = speed_fps_ * std::sin(gamma) * 60.0;
    env_.msl_alt_ft += env_.vs_fpm / 60.0 * dt;
    if (env_.msl_alt_ft <= ground_elevation_ft && env_.vs_fpm < 0.0) {
        on_ground_ = true;
        env_.msl_alt_ft = ground_elevation_ft;
        gamma_deg_ = env_.vs_fpm = 0.0;
        pitch_rate_ = roll_rate_ = 0.0;
        env_.roll_deg = 0.0;
    }
}

void PointMass::updateGround(double dt, const Aircraft& aircraft, double net_g) {
    const GearState& g = aircraft.state().gear;
    const double pressure = (g.brake_psi[0] + g.brake_psi[1]) / 2000.0;
    const double held = 0.012 + 0.42 * clamp01(pressure);
    accel_g_ = speed_fps_ > 0.5 ? net_g - held : std::max(0.0, net_g - held);
    speed_fps_ = std::max(0.0, speed_fps_ + accel_g_ * kG * dt);
    load_ = 1.0;
    gamma_deg_ = 0.0;
    env_.vs_fpm = 0.0;
    env_.roll_deg = 0.0;
    roll_rate_ = 0.0;
    env_.pitch_deg = std::clamp(env_.pitch_deg, 0.0, 14.0);
    if (env_.pitch_deg <= 0.0 || env_.pitch_deg >= 14.0) pitch_rate_ = 0.0;
    alpha_deg_ = env_.pitch_deg;
    const double turn = g.nose_steer_deg * std::min(speed_fps_ / 15.0, 1.5);
    env_.yaw_rate_dps = turn;
    heading_true_ = wrap360(heading_true_ + turn * dt);
}

void PointMass::updateEnvironment(const Aircraft& aircraft) {
    env_.pressure_alt_ft = env_.msl_alt_ft - (env_.altimeter_inhg - 29.92) * 1000.0;
    env_.agl_ft = std::max(0.0, env_.msl_alt_ft - ground_elevation_ft);
    env_.oat_c = isaTempC(env_.msl_alt_ft) + isa_deviation_c;
    env_.tas_kt = speed_fps_ / kFpsPerKt;
    env_.groundspeed_kt = env_.tas_kt * std::cos(gamma_deg_ * kDegToRad);
    env_.ias_kt = env_.tas_kt * std::sqrt(density(env_) / kSeaLevelDensity);
    env_.mach = env_.tas_kt / (38.968 * std::sqrt(env_.oat_c + 273.15));
    env_.aoa_deg = alpha_deg_;
    env_.load_factor = load_;
    env_.long_accel_g = accel_g_;
    env_.heading_mag_deg = wrap360(heading_true_ - env_.mag_variation_deg);
    env_.track_mag_deg = env_.heading_mag_deg;
    env_.gross_weight_lb = aircraft.state().weight.ramp_lb;
    env_.wheel_on_ground = {on_ground_ && env_.pitch_deg < 2.0, on_ground_, on_ground_};
    for (double& wheel : env_.wheel_speed_kt) wheel = on_ground_ ? env_.groundspeed_kt : 0.0;
}

void PointMass::updateReceivers(const Aircraft& aircraft) {
    static_cast<void>(aircraft);
    if (!ils.present) return;
    const double range = distanceNm(env_.lat_deg, env_.lon_deg, ils.lat_deg, ils.lon_deg);
    const double to = bearingDeg(env_.lat_deg, env_.lon_deg, ils.lat_deg, ils.lon_deg);
    const double off = wrap180(to - ils.true_course_deg);
    for (Env::NavSignal& nav : env_.nav) {
        nav.valid = range < 25.0 && std::abs(off) < 35.0;
        nav.is_localizer = true;
        nav.course_deg = wrap360(ils.true_course_deg - env_.mag_variation_deg);
        nav.loc_dev_deg = std::clamp(off, -5.0, 5.0);
        const double height = env_.msl_alt_ft - ils.elevation_ft;
        const double elevation = std::atan2(height, std::max(range, 0.05) * 6076.1) * kRadToDeg;
        nav.gs_valid = nav.valid;
        nav.gs_dev_deg = std::clamp(ils.angle_deg - elevation, -1.5, 1.5);
        nav.dme_nm = range;
    }
}

void PointMass::step(double dt, const Aircraft& aircraft) {
    updateMotion(dt, aircraft);
    Fix here;
    here.lat_deg = env_.lat_deg;
    here.lon_deg = env_.lon_deg;
    const double nm = speed_fps_ * std::cos(gamma_deg_ * kDegToRad) * dt / 6076.1;
    const Fix next = projectFix(here, heading_true_, nm);
    env_.lat_deg = next.lat_deg;
    env_.lon_deg = next.lon_deg;
    updateEnvironment(aircraft);
    updateReceivers(aircraft);
}

void fly(Aircraft& aircraft, PointMass& model, double seconds) {
    const int steps = static_cast<int>(std::lround(seconds / Aircraft::kStepSeconds));
    for (int i = 0; i < steps; ++i) {
        aircraft.step(model.env());
        model.step(Aircraft::kStepSeconds, aircraft);
    }
}

}  // namespace cj4::sim
