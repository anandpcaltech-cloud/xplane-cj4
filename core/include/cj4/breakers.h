// Circuit breaker panel. Definitions come from data/breakers.csv, so ratings, labels and buses can
// be corrected without recompiling.
#pragma once

#include <array>
#include <istream>
#include <string>
#include <string_view>
#include <vector>

namespace cj4 {

enum class Bus : int {
    kHot = 0,
    kCrossfeed,
    kFeedL,
    kFeedR,
    kConvL,
    kConvR,
    kNonConvL,
    kNonConvR,
    kEmerL,
    kEmerR,
    kCount
};
inline constexpr int kBusCount = static_cast<int>(Bus::kCount);
std::string_view busName(Bus bus);

/// Lowest voltage at which connected equipment is treated as working.
inline constexpr double kMinEquipmentVolts = 18.0;
/// Voltage at which the load figures in breakers.csv apply.
inline constexpr double kNominalVolts = 28.0;

struct Breaker {
    std::string id;
    std::string label;
    std::string panel;
    std::string rating_source;
    std::string basis;
    Bus bus = Bus::kHot;
    double rating_amps = 5.0;
    double load_amps = 0.0;
    bool monitored = false;

    int closed = 1;        ///< writable: 0 pulled or tripped
    int shorted = 0;       ///< writable failure: wiring short downstream of the breaker
    int tripped = 0;       ///< set when the breaker opened by itself
    double amps = 0.0;     ///< current through the breaker in the last step
    double heat = 0.0;     ///< thermal element state, trips at 1
    double demand = 0.0;   ///< fraction of load_amps requested during this step
    bool claimed = false;  ///< true once a system has looked the breaker up
};

/// Index of a breaker, resolved once when a system is constructed.
struct BreakerId {
    int index = -1;
};

class Breakers {
  public:
    /// Parses breakers.csv. Throws std::runtime_error with a line number on bad data.
    explicit Breakers(std::istream& csv);
    static Breakers fromFile(const std::string& path);

    /// Resolves an id for a system that uses the circuit. Throws std::out_of_range if it is absent.
    BreakerId claim(std::string_view id);

    /// Requests `fraction` of the circuit's normal load for this step and reports whether the
    /// equipment behind it has power. Several calls in one step add together.
    bool use(BreakerId id, double fraction = 1.0);
    /// Reports whether power is available without adding any load.
    bool powered(BreakerId id) const;

    void setBusVolts(const std::array<double, kBusCount>& volts) { bus_volts_ = volts; }
    /// Conductance in siemens that the closed breakers place on each bus, from last step's demand.
    std::array<double, kBusCount> busLoad() const;
    /// Computes currents, heats and trips the thermal elements, then clears the step's demand.
    void step(double dt);

    void set(std::string_view id, bool closed);
    bool anyMonitoredOpen() const;
    void resetAll();

    std::vector<Breaker>& all() { return breakers_; }
    const std::vector<Breaker>& all() const { return breakers_; }
    Breaker& at(std::string_view id);

  private:
    std::vector<Breaker> breakers_;
    std::array<double, kBusCount> bus_volts_{};
};

}  // namespace cj4
