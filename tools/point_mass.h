// A deliberately simple flight model so that the systems, autopilot and FMS can fly without
// X-Plane. The coefficients are rough guesses that make the aircraft controllable; they say
// nothing about real CJ4 performance.
#pragma once

#include "cj4/aircraft.h"
#include "cj4/env.h"

namespace cj4::sim {

struct Ils {
    bool present = false;
    double lat_deg = 0.0;  ///< touchdown point
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double true_course_deg = 0.0;
    double angle_deg = 3.0;
};

class PointMass {
  public:
    PointMass();
    void placeOnGround(double lat_deg, double lon_deg, double elevation_ft, double heading_true);
    void placeInFlight(double lat_deg, double lon_deg, double altitude_ft, double heading_true,
                       double tas_kt);
    /// Moves the aircraft one step using the surfaces, thrust and brakes the systems produced.
    void step(double dt, const Aircraft& aircraft);
    Env& env() { return env_; }
    const Env& env() const { return env_; }

    double ground_elevation_ft = 0.0;
    double isa_deviation_c = 0.0;
    Ils ils;

  private:
    void updateRotation(double dt, const Aircraft& aircraft);
    void updateMotion(double dt, const Aircraft& aircraft);
    void updateGround(double dt, const Aircraft& aircraft, double net_g);
    void updateEnvironment(const Aircraft& aircraft);
    void updateReceivers(const Aircraft& aircraft);

    Env env_;
    bool on_ground_ = true;
    double speed_fps_ = 0.0;
    double gamma_deg_ = 0.0;
    double heading_true_ = 0.0;
    double pitch_rate_ = 0.0;
    double roll_rate_ = 0.0;
    double load_ = 1.0;
    double alpha_deg_ = 0.0;
    double accel_g_ = 0.0;
};

/// Steps the aircraft and the flight model together.
void fly(Aircraft& aircraft, PointMass& model, double seconds);

}  // namespace cj4::sim
