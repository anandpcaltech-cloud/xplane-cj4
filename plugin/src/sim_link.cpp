#include "sim_link.h"

#include <algorithm>
#include <cmath>

#include "XPLMGraphics.h"
#include "cj4/fms.h"
#include "cj4/fuel.h"
#include "cj4/math.h"
#include "log.h"

namespace cj4::plugin {
namespace {

constexpr double kKtPerMps = 1.943844;
constexpr double kFeetPerMetre = 3.28084;
constexpr double kLbPerKg = 2.204623;
constexpr double kTireRadiusM = 0.28;     // EST, for wheel speed from rotation
constexpr double kLocDegPerDot = 1.0;     // EST
constexpr double kVorDegPerDot = 4.0;     // 10 deg at 2.5 dots
constexpr double kGlideDegPerDot = 0.28;  // 0.7 deg at 2.5 dots
constexpr double kProbeSeconds = 0.5;
constexpr double kLookAheadSeconds = 60.0;
constexpr int kProbePoints = 6;
constexpr double kNoClearance = 9999.0;
constexpr double kFuelChangeLb = 2.0;

}  // namespace

// --- One dataref -------------------------------------------------------------------------------

SimRef::SimRef(const char* name, bool written)
    : name_(name),
      ref_(XPLMFindDataRef(name)),
      type_(ref_ == nullptr ? xplmType_Unknown : XPLMGetDataRefTypes(ref_)),
      written_(written) {}

bool SimRef::usable() const {
    return found() && (!written_ || XPLMCanWriteDataRef(ref_) != 0);
}

double SimRef::get(int index) const {
    double value = 0.0;
    if ((type_ & xplmType_FloatArray) != 0) {
        float element = 0.0F;
        XPLMGetDatavf(ref_, &element, index, 1);
        value = element;
    } else if ((type_ & xplmType_IntArray) != 0) {
        int element = 0;
        XPLMGetDatavi(ref_, &element, index, 1);
        value = element;
    } else if ((type_ & xplmType_Double) != 0) {
        value = XPLMGetDatad(ref_);
    } else if ((type_ & xplmType_Float) != 0) {
        value = XPLMGetDataf(ref_);
    } else if ((type_ & xplmType_Int) != 0) {
        value = XPLMGetDatai(ref_);
    }
    return std::isfinite(value) ? value : 0.0;
}

void SimRef::set(double value, int index) const {
    if (!std::isfinite(value)) return;
    if ((type_ & xplmType_FloatArray) != 0) {
        auto element = static_cast<float>(value);
        XPLMSetDatavf(ref_, &element, index, 1);
    } else if ((type_ & xplmType_IntArray) != 0) {
        auto element = static_cast<int>(std::lround(value));
        XPLMSetDatavi(ref_, &element, index, 1);
    } else if ((type_ & xplmType_Double) != 0) {
        XPLMSetDatad(ref_, value);
    } else if ((type_ & xplmType_Float) != 0) {
        XPLMSetDataf(ref_, static_cast<float>(value));
    } else if ((type_ & xplmType_Int) != 0) {
        XPLMSetDatai(ref_, static_cast<int>(std::lround(value)));
    }
}

// --- All datarefs ------------------------------------------------------------------------------

// Names are from memory of X-Plane's dataref list and have not been checked against a running
// simulator. logMissing() reports any that this version does not have.
struct SimLink::Refs {
    // Flight condition
    SimRef ias{"sim/flightmodel/position/indicated_airspeed"};
    SimRef tas{"sim/flightmodel/position/true_airspeed"};
    SimRef mach{"sim/flightmodel/misc/machno"};
    SimRef groundspeed{"sim/flightmodel/position/groundspeed"};
    SimRef vs{"sim/flightmodel/position/vh_ind_fpm"};
    SimRef elevation{"sim/flightmodel/position/elevation"};
    SimRef agl{"sim/flightmodel/position/y_agl"};
    SimRef theta{"sim/flightmodel/position/theta"};
    SimRef phi{"sim/flightmodel/position/phi"};
    SimRef mag_heading{"sim/flightmodel/position/mag_psi"};
    SimRef track{"sim/flightmodel/position/hpath"};
    SimRef variation{"sim/flightmodel/position/magnetic_variation"};
    SimRef yaw_rate{"sim/flightmodel/position/R"};
    SimRef beta{"sim/flightmodel/position/beta"};
    SimRef alpha{"sim/flightmodel/position/alpha"};
    SimRef latitude{"sim/flightmodel/position/latitude"};
    SimRef longitude{"sim/flightmodel/position/longitude"};
    SimRef g_normal{"sim/flightmodel/forces/g_nrml"};
    SimRef g_axial{"sim/flightmodel/forces/g_axil"};
    SimRef gross_kg{"sim/flightmodel/weight/m_total"};
    SimRef on_ground{"sim/flightmodel2/gear/on_ground"};
    SimRef tire_rate{"sim/flightmodel2/gear/tire_rotation_speed_rad_sec"};
    // Weather and time
    SimRef oat{"sim/weather/temperature_ambient_c"};
    SimRef altimeter{"sim/weather/barometer_sealevel_inhg"};
    SimRef rain{"sim/weather/rain_percent"};
    SimRef sun{"sim/graphics/scenery/sun_pitch_degrees"};
    SimRef zulu{"sim/time/zulu_time_sec"};
    // Radio navigation, one pair for each receiver
    Pair<SimRef> nav_shown{SimRef{"sim/cockpit2/radios/indicators/nav1_display_horizontal"},
                           SimRef{"sim/cockpit2/radios/indicators/nav2_display_horizontal"}};
    Pair<SimRef> nav_gs{SimRef{"sim/cockpit2/radios/indicators/nav1_display_vertical"},
                        SimRef{"sim/cockpit2/radios/indicators/nav2_display_vertical"}};
    Pair<SimRef> nav_h{SimRef{"sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot"},
                       SimRef{"sim/cockpit2/radios/indicators/nav2_hdef_dots_pilot"}};
    Pair<SimRef> nav_v{SimRef{"sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot"},
                       SimRef{"sim/cockpit2/radios/indicators/nav2_vdef_dots_pilot"}};
    Pair<SimRef> nav_bearing{SimRef{"sim/cockpit2/radios/indicators/nav1_bearing_deg_mag"},
                             SimRef{"sim/cockpit2/radios/indicators/nav2_bearing_deg_mag"}};
    Pair<SimRef> nav_dme{SimRef{"sim/cockpit2/radios/indicators/nav1_dme_distance_nm"},
                         SimRef{"sim/cockpit2/radios/indicators/nav2_dme_distance_nm"}};
    Pair<SimRef> nav_course{SimRef{"sim/cockpit/radios/nav1_course_degm"},
                            SimRef{"sim/cockpit/radios/nav2_course_degm"}};
    Pair<SimRef> obs{SimRef{"sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot", true},
                     SimRef{"sim/cockpit2/radios/actuators/nav2_obs_deg_mag_pilot", true}};
    // Traffic
    SimRef target_lat{"sim/cockpit2/tcas/targets/position/lat"};
    SimRef target_lon{"sim/cockpit2/tcas/targets/position/lon"};
    SimRef target_ele{"sim/cockpit2/tcas/targets/position/ele"};
    SimRef target_vs{"sim/cockpit2/tcas/targets/position/vertical_speed"};
    // Pilot's hardware
    SimRef throttle{"sim/cockpit2/engine/actuators/throttle_ratio"};
    SimRef yoke_pitch{"sim/cockpit2/controls/yoke_pitch_ratio"};
    SimRef yoke_roll{"sim/cockpit2/controls/yoke_roll_ratio"};
    SimRef pedals{"sim/cockpit2/controls/yoke_heading_ratio"};
    SimRef gear_handle{"sim/cockpit2/controls/gear_handle_down"};
    SimRef flap_handle{"sim/cockpit2/controls/flap_ratio"};
    SimRef speedbrake{"sim/cockpit2/controls/speedbrake_ratio"};
    SimRef park_brake{"sim/cockpit2/controls/parking_brake_ratio"};
    SimRef brake_l{"sim/cockpit2/controls/left_brake_ratio"};
    SimRef brake_r{"sim/cockpit2/controls/right_brake_ratio"};
    // Radios
    Pair<SimRef> com{SimRef{"sim/cockpit2/radios/actuators/com1_frequency_hz_833", true},
                     SimRef{"sim/cockpit2/radios/actuators/com2_frequency_hz_833", true}};
    Pair<SimRef> nav{SimRef{"sim/cockpit2/radios/actuators/nav1_frequency_hz", true},
                     SimRef{"sim/cockpit2/radios/actuators/nav2_frequency_hz", true}};
    SimRef squawk{"sim/cockpit2/radios/actuators/transponder_code", true};
    SimRef squawk_mode{"sim/cockpit2/radios/actuators/transponder_mode", true};
    // What the systems take over
    SimRef override_autopilot{"sim/operation/override/override_autopilot", true};
    SimRef override_throttles{"sim/operation/override/override_throttles", true};
    SimRef override_gear_brake{"sim/operation/override/override_gearbrake", true};
    SimRef override_flaps{"sim/operation/override/override_flaps", true};
    // Effects
    SimRef engine_n1{"sim/flightmodel/engine/ENGN_N1_"};
    SimRef engine_running{"sim/flightmodel/engine/ENGN_running", true};
    SimRef engine_throttle{"sim/flightmodel/engine/ENGN_thro_use", true};
    SimRef servo_pitch{"sim/joystick/servo_pitch_ratio", true};
    SimRef servo_roll{"sim/joystick/servo_roll_ratio", true};
    SimRef servo_yaw{"sim/joystick/servo_heading_ratio", true};
    SimRef trim_pitch{"sim/cockpit2/controls/elevator_trim", true};
    SimRef trim_roll{"sim/cockpit2/controls/aileron_trim", true};
    SimRef trim_yaw{"sim/cockpit2/controls/rudder_trim", true};
    SimRef flap_deploy{"sim/flightmodel2/controls/flap1_deploy_ratio", true};
    SimRef brake_deploy{"sim/flightmodel2/controls/speedbrake_ratio", true};
    SimRef gear_deploy{"sim/flightmodel2/gear/deploy_ratio", true};
    SimRef wheel_brake_l{"sim/flightmodel/controls/l_brake_add", true};
    SimRef wheel_brake_r{"sim/flightmodel/controls/r_brake_add", true};
    SimRef fuel_kg{"sim/flightmodel/weight/m_fuel", true};
    SimRef payload_kg{"sim/flightmodel/weight/m_fixed", true};
    SimRef airframe_ice{"sim/flightmodel/failures/frm_ice", true};
    SimRef inlet_ice{"sim/flightmodel/failures/inlet_ice", true};
    SimRef window_ice{"sim/flightmodel/failures/window_ice", true};
    SimRef nav_light{"sim/cockpit2/switches/navigation_lights_on", true};
    SimRef beacon{"sim/cockpit2/switches/beacon_on", true};
    SimRef strobe{"sim/cockpit2/switches/strobe_lights_on", true};
    SimRef landing_light{"sim/cockpit2/switches/landing_lights_on", true};
    SimRef avionics{"sim/cockpit2/switches/avionics_power_on", true};

    template <typename F>
    void each(F&& visit) const {
        for (const SimRef* r : {&ias,
                                &tas,
                                &mach,
                                &groundspeed,
                                &vs,
                                &elevation,
                                &agl,
                                &theta,
                                &phi,
                                &mag_heading,
                                &track,
                                &variation,
                                &yaw_rate,
                                &beta,
                                &alpha,
                                &latitude,
                                &longitude,
                                &g_normal,
                                &g_axial,
                                &gross_kg,
                                &on_ground,
                                &tire_rate,
                                &oat,
                                &altimeter,
                                &rain,
                                &sun,
                                &zulu,
                                &target_lat,
                                &target_lon,
                                &target_ele,
                                &target_vs,
                                &throttle,
                                &yoke_pitch,
                                &yoke_roll,
                                &pedals,
                                &gear_handle,
                                &flap_handle,
                                &speedbrake,
                                &park_brake,
                                &brake_l,
                                &brake_r,
                                &squawk,
                                &squawk_mode,
                                &override_autopilot,
                                &override_throttles,
                                &override_gear_brake,
                                &override_flaps,
                                &engine_n1,
                                &engine_running,
                                &engine_throttle,
                                &servo_pitch,
                                &servo_roll,
                                &servo_yaw,
                                &trim_pitch,
                                &trim_roll,
                                &trim_yaw,
                                &flap_deploy,
                                &brake_deploy,
                                &gear_deploy,
                                &wheel_brake_l,
                                &wheel_brake_r,
                                &fuel_kg,
                                &payload_kg,
                                &airframe_ice,
                                &inlet_ice,
                                &window_ice,
                                &nav_light,
                                &beacon,
                                &strobe,
                                &landing_light,
                                &avionics}) {
            visit(*r);
        }
        for (const Pair<SimRef>* p : {&nav_shown, &nav_gs, &nav_h, &nav_v, &nav_bearing, &nav_dme,
                                      &nav_course, &obs, &com, &nav}) {
            visit((*p)[0]);
            visit((*p)[1]);
        }
    }
};

struct SimLink::Followers {
    Pair<Follower> throttle;
    Follower yoke_pitch, yoke_roll, pedals, gear, flaps, speedbrake, park, brake_l, brake_r;
    Pair<Follower> com, nav, obs;
    Follower squawk, squawk_mode;
};

SimLink::SimLink()
    : refs_(std::make_unique<Refs>()),
      follow_(std::make_unique<Followers>()),
      probe_(XPLMCreateProbe(xplm_ProbeY)) {}

SimLink::~SimLink() {
    if (probe_ != nullptr) XPLMDestroyProbe(probe_);
}

int SimLink::logMissing() const {
    int missing = 0;
    refs_->each([&](const SimRef& r) {
        if (r.usable()) return;
        ++missing;
        log(std::string(r.found() ? "not writable: " : "not found: ") + r.name());
    });
    return missing;
}

void SimLink::takeControl(bool on) {
    for (const SimRef* r : {&refs_->override_autopilot, &refs_->override_throttles,
                            &refs_->override_gear_brake, &refs_->override_flaps}) {
        r->set(on ? 1.0 : 0.0);
    }
}

// --- Simulator to aircraft ---------------------------------------------------------------------

void SimLink::readEnvironment(double dt, Env& env) {
    readFlight(env);
    readGround(env);
    readWeather(dt, env);
    readNavigation(env);
    readTraffic(dt, env);
    probeTerrain(dt, env);
}

void SimLink::readFlight(Env& env) const {
    const Refs& r = *refs_;
    env.ias_kt = std::max(0.0, r.ias.get());
    env.tas_kt = std::max(0.0, r.tas.get() * kKtPerMps);
    env.mach = std::max(0.0, r.mach.get());
    env.groundspeed_kt = std::max(0.0, r.groundspeed.get() * kKtPerMps);
    env.vs_fpm = r.vs.get();
    env.msl_alt_ft = r.elevation.get() * kFeetPerMetre;
    env.agl_ft = std::max(0.0, r.agl.get() * kFeetPerMetre);
    env.pitch_deg = r.theta.get();
    env.roll_deg = r.phi.get();
    env.heading_mag_deg = wrap360(r.mag_heading.get());
    // X-Plane counts west variation as positive; the systems use east positive.
    env.mag_variation_deg = -r.variation.get();
    env.track_mag_deg = wrap360(r.track.get() - env.mag_variation_deg);
    env.yaw_rate_dps = r.yaw_rate.get();
    env.sideslip_deg = r.beta.get();
    env.aoa_deg = r.alpha.get();
    env.lat_deg = r.latitude.get();
    env.lon_deg = r.longitude.get();
    env.load_factor = r.g_normal.get();
    env.long_accel_g = -r.g_axial.get();
    env.gross_weight_lb = std::max(1000.0, r.gross_kg.get() * kLbPerKg);
    env.utc_hours = r.zulu.get() / 3600.0;
}

void SimLink::readGround(Env& env) const {
    for (int i = 0; i < 3; ++i) {
        env.wheel_on_ground[static_cast<std::size_t>(i)] = refs_->on_ground.get(i) != 0.0;
    }
    for (const int side : kSides) {
        const double rate = std::abs(refs_->tire_rate.get(side + 1));
        env.wheel_speed_kt[static_cast<std::size_t>(side)] = rate * kTireRadiusM * kKtPerMps;
    }
}

void SimLink::readWeather(double dt, Env& env) {
    env.oat_c = std::clamp(refs_->oat.get(), -100.0, 60.0);
    const double inhg = refs_->altimeter.get();
    env.altimeter_inhg = inhg > 25.0 && inhg < 33.0 ? inhg : 29.92;
    env.pressure_alt_ft = env.msl_alt_ft - (env.altimeter_inhg - 29.92) * 1000.0;
    env.precip = clamp01(refs_->rain.get());
    env.solar = clamp01(refs_->sun.get() / 45.0);
    // The systems own the ice on the airframe. What X-Plane has added since the last write shows
    // how fast it would build up without protection.
    const double grown = refs_->airframe_ice.get() - written_ice_;
    const double severity = dt > 0.0 ? clamp01(grown / dt * 300.0) : 0.0;  // EST scale
    env.icing_severity = lag(env.icing_severity, severity, 5.0, dt);
}

void SimLink::readNavigation(Env& env) const {
    const Refs& r = *refs_;
    for (std::size_t i = 0; i < env.nav.size(); ++i) {
        Env::NavSignal& n = env.nav[i];
        const double mhz = r.nav[i].get() / 100.0;
        const auto tenths = std::lround(std::floor(mhz * 10.0 + 1e-6)) % 2;
        n.is_localizer = mhz >= 108.0 && mhz < 112.0 && tenths == 1;
        n.valid = r.nav_shown[i].get() != 0.0;
        n.gs_valid = r.nav_gs[i].get() != 0.0;
        n.course_deg = wrap360(r.nav_course[i].get());
        n.radial_deg = wrap360(r.nav_bearing[i].get() + 180.0);
        n.loc_dev_deg = r.nav_h[i].get() * (n.is_localizer ? kLocDegPerDot : kVorDegPerDot);
        n.gs_dev_deg = -r.nav_v[i].get() * kGlideDegPerDot;
        const double dme = r.nav_dme[i].get();
        n.dme_nm = dme > 0.0 ? dme : -1.0;
    }
}

void SimLink::readTraffic(double dt, Env& env) {
    const Refs& r = *refs_;
    if (!r.target_lat.found()) return;
    for (std::size_t i = 0; i < env.traffic.size(); ++i) {
        const int index = static_cast<int>(i) + 1;  // entry 0 is this aircraft
        const double lat = r.target_lat.get(index);
        const double lon = r.target_lon.get(index);
        Env::Traffic& t = env.traffic[i];
        t.present = lat != 0.0 || lon != 0.0;
        if (!t.present) {
            previous_range_[i] = 0.0;
            continue;
        }
        t.range_nm = distanceNm(env.lat_deg, env.lon_deg, lat, lon);
        t.rel_alt_ft = r.target_ele.get(index) * kFeetPerMetre - env.msl_alt_ft;
        t.rel_vs_fpm = r.target_vs.get(index) - env.vs_fpm;
        if (previous_range_[i] > 0.0 && dt > 0.0) {
            const double closure = (previous_range_[i] - t.range_nm) / dt * 3600.0;
            t.closure_kt = lag(t.closure_kt, std::clamp(closure, -1500.0, 1500.0), 2.0, dt);
        }
        previous_range_[i] = t.range_nm;
    }
}

void SimLink::probeTerrain(double dt, Env& env) {
    probe_clock_ += dt;
    if (probe_ == nullptr || probe_clock_ < kProbeSeconds) return;
    probe_clock_ = 0.0;
    env.terrain_ahead_clearance_ft = kNoClearance;
    if (env.groundspeed_kt < 60.0) return;
    Fix here;
    here.lat_deg = env.lat_deg;
    here.lon_deg = env.lon_deg;
    const double track = env.track_mag_deg + env.mag_variation_deg;
    for (int i = 1; i <= kProbePoints; ++i) {
        const double seconds = kLookAheadSeconds * i / kProbePoints;
        const Fix ahead = projectFix(here, track, env.groundspeed_kt * seconds / 3600.0);
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        XPLMWorldToLocal(ahead.lat_deg, ahead.lon_deg, 0.0, &x, &y, &z);
        XPLMProbeInfo_t info{};
        info.structSize = sizeof(info);
        const auto hit = XPLMProbeTerrainXYZ(probe_, static_cast<float>(x), static_cast<float>(y),
                                             static_cast<float>(z), &info);
        if (hit != xplm_ProbeHitTerrain) continue;
        double lat = 0.0;
        double lon = 0.0;
        double metres = 0.0;
        XPLMLocalToWorld(info.locationX, info.locationY, info.locationZ, &lat, &lon, &metres);
        const double altitude = env.msl_alt_ft + env.vs_fpm * seconds / 60.0;
        env.terrain_ahead_clearance_ft =
            std::min(env.terrain_ahead_clearance_ft, altitude - metres * kFeetPerMetre);
    }
}

void SimLink::readControls(Controls& k) {
    const Refs& r = *refs_;
    Followers& f = *follow_;
    for (const int side : kSides) {
        const auto i = static_cast<std::size_t>(side);
        f.throttle[i](r.throttle.get(side), k.eng.tla_deg[i],
                      [](double ratio) { return clamp01(ratio) * kTlaTakeoff; });
    }
    f.yoke_pitch(r.yoke_pitch.get(), k.flt.yoke_pitch);
    f.yoke_roll(r.yoke_roll.get(), k.flt.yoke_roll);
    f.pedals(r.pedals.get(), k.flt.pedals);
    f.gear(r.gear_handle.get(), k.gear.handle_down);
    f.flaps(r.flap_handle.get(), k.flt.flap_handle,
            [](double ratio) { return std::lround(clamp01(ratio) * 2.0); });
    f.speedbrake(r.speedbrake.get(), k.flt.speedbrake_handle, clamp01);
    f.park(r.park_brake.get(), k.gear.park_brake, [](double ratio) { return ratio > 0.5; });
    f.brake_l(r.brake_l.get(), k.gear.pedal_brake_l, clamp01);
    f.brake_r(r.brake_r.get(), k.gear.pedal_brake_r, clamp01);
}

void SimLink::readRadios(AvionicsState& av) {
    const Refs& r = *refs_;
    Followers& f = *follow_;
    for (std::size_t i = 0; i < 2; ++i) {
        f.com[i](r.com[i].get(), av.com[i].active_mhz, [](double khz) { return khz / 1000.0; });
        f.nav[i](r.nav[i].get(), av.nav[i].active_mhz, [](double v) { return v / 100.0; });
        f.obs[i](r.obs[i].get(), av.side[i].selected_course_deg);
    }
    f.squawk(r.squawk.get(), av.xpdr.code);
    f.squawk_mode(r.squawk_mode.get(), av.xpdr.mode,
                  [](double m) { return std::clamp(m, 0.0, 2.0); });
}

void SimLink::readFuel(FuelState& fuel) {
    if (!refs_->fuel_kg.found()) return;
    for (const int side : kSides) {
        const auto i = static_cast<std::size_t>(side);
        const double pounds = refs_->fuel_kg.get(side) * kLbPerKg;
        if (std::abs(pounds - written_fuel_lb_[i]) < kFuelChangeLb) continue;
        fuel.tank_lb[i] = std::clamp(pounds, 0.0, kTankCapacityLb);
        written_fuel_lb_[i] = pounds;
    }
}

bool SimLink::enginesRunning() const {
    return refs_->engine_running.get(0) != 0.0 && refs_->engine_running.get(1) != 0.0;
}

// --- Aircraft to simulator ---------------------------------------------------------------------

void SimLink::write(double dt, const Aircraft& aircraft) {
    const SystemState& s = aircraft.state();
    writeEngines(dt, s);
    writeSurfaces(s);
    writeGear(s);
    writeSwitches(s);
    const Refs& r = *refs_;
    for (const int side : kSides) {
        const auto i = static_cast<std::size_t>(side);
        r.fuel_kg.set(s.fuel.tank_lb[i] / kLbPerKg, side);
        written_fuel_lb_[i] = s.fuel.tank_lb[i];
    }
    r.payload_kg.set(s.weight.payload_lb / kLbPerKg);
    written_ice_ = 0.5 * (s.ice.wing_ice[0] + s.ice.wing_ice[1]);
    r.airframe_ice.set(written_ice_);
    r.inlet_ice.set(std::max(s.ice.inlet_ice[0], s.ice.inlet_ice[1]));
    r.window_ice.set(std::max(s.ice.windshield_ice[0], s.ice.windshield_ice[1]));
}

void SimLink::writeEngines(double dt, const SystemState& s) {
    const Refs& r = *refs_;
    for (const int side : kSides) {
        const auto i = static_cast<std::size_t>(side);
        const EngineState& e = s.eng[i];
        r.engine_running.set(e.running ? 1.0 : 0.0, side);
        // Steer X-Plane's engine until its fan speed matches the one that the FADEC produced.
        const double error = e.n1 - r.engine_n1.get(side);
        throttle_[i] = e.running ? clamp01(throttle_[i] + 0.012 * error * dt) : 0.0;
        r.engine_throttle.set(clamp01(throttle_[i] + 0.008 * error), side);
    }
}

void SimLink::writeSurfaces(const SystemState& s) const {
    const Refs& r = *refs_;
    r.servo_pitch.set(s.af.servo_pitch);
    r.servo_roll.set(s.af.servo_roll);
    r.servo_yaw.set(std::clamp(s.af.servo_yaw + s.flt.rudder_bias, -1.0, 1.0));
    r.trim_pitch.set(std::clamp(s.flt.elevator_trim_deg / 8.0, -1.0, 1.0));
    r.trim_roll.set(s.flt.aileron_trim);
    r.trim_yaw.set(s.flt.rudder_trim);
    r.flap_deploy.set(clamp01(s.flt.flap_deg / 35.0));
    const double panels = std::max(s.flt.speedbrake_deg[0], s.flt.ground_spoiler_deg[0]);
    r.brake_deploy.set(clamp01(panels / 55.0));
}

void SimLink::writeGear(const SystemState& s) const {
    const Refs& r = *refs_;
    for (int i = 0; i < 3; ++i) {
        r.gear_deploy.set(s.gear.position[static_cast<std::size_t>(i)], i);
    }
    r.wheel_brake_l.set(clamp01(s.gear.brake_psi[0] / 1000.0));
    r.wheel_brake_r.set(clamp01(s.gear.brake_psi[1] / 1000.0));
}

void SimLink::writeSwitches(const SystemState& s) const {
    const Refs& r = *refs_;
    r.nav_light.set(s.lights.nav ? 1.0 : 0.0);
    r.beacon.set(s.lights.beacon ? 1.0 : 0.0);
    r.strobe.set(s.lights.strobe ? 1.0 : 0.0);
    r.landing_light.set(s.lights.landing[0] > 0.0 || s.lights.landing[1] > 0.0 ? 1.0 : 0.0);
    r.avionics.set(s.av.side[0].pfd_on || s.av.side[1].pfd_on ? 1.0 : 0.0);
    // Selections made on the CDU go to the simulator's receivers.
    for (std::size_t i = 0; i < 2; ++i) {
        r.com[i].set(s.av.com[i].active_mhz * 1000.0);
        r.nav[i].set(s.av.nav[i].active_mhz * 100.0);
        r.obs[i].set(s.av.side[i].selected_course_deg);
    }
    r.squawk.set(s.av.xpdr.code);
    r.squawk_mode.set(s.av.xpdr.transmitting ? s.av.xpdr.mode : 0.0);
}

}  // namespace cj4::plugin
