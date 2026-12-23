// An aircraft with its flight model, ready for tests to operate.
#pragma once

#include <string>

#include "cj4/aircraft.h"
#include "point_mass.h"

namespace cj4::test {

inline constexpr double kFieldLat = 37.65;
inline constexpr double kFieldLon = -97.43;
inline constexpr double kFieldElevation = 1333.0;

inline StaticNavDatabase makeDatabase() {
    StaticNavDatabase db;
    db.add({"KAAA", kFieldLat, kFieldLon, true, kFieldElevation});
    db.add({"KBBB", 39.85, -104.65, true, 5430.0});
    db.add({"KCCC", 37.65, -99.00, true, 2500.0});
    db.add({"ALPHA", 37.90, -98.00, false, 0.0});
    db.add({"BRAVO", 38.30, -99.50, false, 0.0});
    db.add({"CHARL", 38.90, -101.50, false, 0.0});
    db.add({"ICT", 37.75, -97.58, false, 0.0});
    db.add({"DUP", 10.0, 10.0, false, 0.0});
    db.add({"DUP", 38.0, -98.0, false, 0.0});
    db.addRunway("KCCC", {{"RW28", 37.65, -98.99, false, 2500.0}, 280.0, 7000.0});
    db.addRunway("KAAA", {{"RW01", 37.64, -97.43, false, kFieldElevation}, 10.0, 7300.0});
    return db;
}

class Rig {
  public:
    Rig() : ac(Breakers::fromFile(CJ4_DATA_DIR "/breakers.csv"), db) {
        model.placeOnGround(kFieldLat, kFieldLon, kFieldElevation, 10.0);
        ac.state().fuel.tank_lb = {2000.0, 2000.0};
    }

    void run(double seconds) { sim::fly(ac, model, seconds); }
    /// Holds the environment still, for tests that set their own flight condition.
    void runFrozen(double seconds) {
        const int steps = static_cast<int>(seconds / Aircraft::kStepSeconds);
        for (int i = 0; i < steps; ++i) ac.step(env());
    }
    void taxi() { ac.readyToTaxi(env()); }
    void flight(double altitude_ft, double tas_kt, double heading_true = 10.0) {
        model.placeInFlight(kFieldLat, kFieldLon, altitude_ft, heading_true, tas_kt);
        ac.inFlight(env());
    }
    /// Presses a momentary control for a few steps.
    void push(bool& button) {
        button = true;
        run(0.1);
        button = false;
        run(0.1);
    }
    bool hasCas(const std::string& text) const {
        for (const CasLine& line : ac.state().alerts.lines) {
            if (line.text == text) return true;
        }
        return false;
    }
    bool hasCas(const std::string& text, AlertColor color) const {
        for (const CasLine& line : ac.state().alerts.lines) {
            if (line.text == text && line.color == color) return true;
        }
        return false;
    }
    Env& env() { return model.env(); }
    Controls& ctl() { return ac.controls(); }
    SystemState& st() { return ac.state(); }

    StaticNavDatabase db = makeDatabase();
    Aircraft ac;
    sim::PointMass model;
};

}  // namespace cj4::test
