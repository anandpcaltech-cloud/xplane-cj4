// Moves data between X-Plane's datarefs and the aircraft: flight condition in, effects out.
#pragma once

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "XPLMDataAccess.h"
#include "XPLMScenery.h"
#include "cj4/aircraft.h"

namespace cj4::plugin {

/// One X-Plane dataref of any numeric type. Missing ones read as zero and ignore writes.
class SimRef {
  public:
    explicit SimRef(const char* name, bool written = false);
    bool found() const { return ref_ != nullptr; }
    const char* name() const { return name_; }
    bool usable() const;
    double get(int index = 0) const;
    void set(double value, int index = 0) const;

  private:
    const char* name_;
    XPLMDataRef ref_;
    XPLMDataTypeID type_;
    bool written_;
};

/// Reports a value only when the simulator's side of it has moved, so that hardware bound to
/// X-Plane and a cockpit bound to the cj4 datarefs can both drive the same control.
class Follower {
  public:
    template <typename T, typename F>
    void operator()(double sim, T& control, F&& convert) {
        if (seen_ && std::abs(sim - last_) < 1e-3) return;
        seen_ = true;
        last_ = sim;
        control = static_cast<T>(convert(sim));
    }
    template <typename T>
    void operator()(double sim, T& control) {
        (*this)(sim, control, [](double v) { return v; });
    }

  private:
    double last_ = 0.0;
    bool seen_ = false;
};

class SimLink {
  public:
    SimLink();
    ~SimLink();
    SimLink(const SimLink&) = delete;
    SimLink& operator=(const SimLink&) = delete;

    /// Logs the datarefs that this X-Plane version does not offer. Returns how many are missing.
    int logMissing() const;
    void takeControl(bool on);
    void readEnvironment(double dt, Env& env);
    void readControls(Controls& controls);
    void readRadios(AvionicsState& av);
    void write(double dt, const Aircraft& aircraft);
    /// Takes over the simulator's tanks at the start, and later when its fuel menu changes them.
    void readFuel(FuelState& fuel);
    bool enginesRunning() const;

  private:
    struct Refs;
    struct Followers;

    void readFlight(Env& env) const;
    void readGround(Env& env) const;
    void readWeather(double dt, Env& env);
    void readNavigation(Env& env) const;
    void readTraffic(double dt, Env& env);
    void probeTerrain(double dt, Env& env);
    void writeEngines(double dt, const SystemState& s);
    void writeSurfaces(const SystemState& s) const;
    void writeGear(const SystemState& s) const;
    void writeSwitches(const SystemState& s) const;

    std::unique_ptr<Refs> refs_;
    std::unique_ptr<Followers> follow_;
    XPLMProbeRef probe_ = nullptr;
    double probe_clock_ = 0.0;
    double written_ice_ = 0.0;
    Pair<double> throttle_{0.0, 0.0};
    Pair<double> written_fuel_lb_{-1.0, -1.0};
    std::array<double, 8> previous_range_{};
};

}  // namespace cj4::plugin
