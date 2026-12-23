// Flight management system: flight plan, lateral and vertical navigation and performance
// (PTM 16-20 to 16-39). Navigation data comes through NavDatabase so that the plugin can use the
// simulator's own database.
#pragma once

#include <istream>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

struct Fix {
    std::string ident;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    bool airport = false;
    double elevation_ft = 0.0;
};

struct Runway {
    Fix threshold;  ///< ident such as RW19L
    double true_course_deg = 0.0;
    double length_ft = 0.0;
};

class NavDatabase {
  public:
    virtual ~NavDatabase() = default;
    /// All fixes with this identifier, in any order.
    virtual std::vector<Fix> find(std::string_view ident) const = 0;
    /// Runways of an airport, one entry per landing direction. Empty when unknown.
    virtual std::vector<Runway> runways(std::string_view airport) const = 0;
};

class StaticNavDatabase : public NavDatabase {
  public:
    void add(Fix fix) {
        std::string ident = fix.ident;
        fixes_.emplace(std::move(ident), std::move(fix));
    }
    void addRunway(std::string airport, Runway runway) {
        runways_.emplace(std::move(airport), std::move(runway));
    }
    std::vector<Fix> find(std::string_view ident) const override;
    std::vector<Runway> runways(std::string_view airport) const override;

  private:
    std::unordered_multimap<std::string, Fix> fixes_;
    std::unordered_multimap<std::string, Runway> runways_;
};

double distanceNm(double lat1, double lon1, double lat2, double lon2);
double bearingDeg(double lat1, double lon1, double lat2, double lon2);
Fix projectFix(const Fix& from, double true_bearing_deg, double distance_nm);

struct AltitudeConstraint {
    enum class Kind { kAt, kAbove, kBelow };
    Kind kind = Kind::kAt;
    double feet = 0.0;
};

struct Hold {
    double inbound_true_deg = 0.0;
    bool right_turns = true;
    double leg_minutes = 1.0;
};

struct Leg {
    Fix fix;
    bool flyover = false;
    bool discontinuity = false;  ///< no path from the previous waypoint
    std::optional<AltitudeConstraint> altitude;
    std::optional<double> path_angle_deg;
    std::optional<Hold> hold;
    bool final_approach_fix = false;
    bool runway = false;
    bool missed_approach = false;
};

struct PerformanceData {
    double bow_lb = 10500.0;
    double passengers_lb = 0.0;
    double cargo_lb = 0.0;
    double reserve_lb = 800.0;
    double cruise_alt_ft = 0.0;
};

class Fms {
  public:
    explicit Fms(const NavDatabase& database);
    void update(double dt, const Context& c, FmsState& s);

    // Position initialization
    void setPosition(double lat_deg, double lon_deg);

    // Flight plan editing. Changes build up in a modified plan until execute() or cancel().
    // Each returns an empty string on success or the message shown in the scratch pad.
    std::string setOrigin(std::string_view ident);
    std::string setDestination(std::string_view ident);
    std::string insert(std::size_t index, std::string_view text);
    std::string remove(std::size_t index);
    std::string directTo(std::string_view ident);
    std::string setConstraint(std::size_t index, std::string_view text);
    std::string toggleFlyover(std::size_t index);
    std::string setHold(std::size_t index, const Hold& hold);
    std::string addVisualApproach(const Fix& threshold, double true_course_deg,
                                  double final_nm = 5.0, double angle_deg = 3.0);
    std::string setDepartureRunway(std::string_view runway);
    std::string setOffset(double nm_right);
    /// Loads an X-Plane version 11 .fms flight plan into the modified plan.
    std::string importRoute(std::istream& file);
    void exitHold();
    void goAround();
    bool execute();
    void cancel();

    bool modified() const { return modified_; }
    const std::vector<Leg>& legs() const { return modified_ ? pending_ : active_; }
    const std::vector<Leg>& activeLegs() const { return active_; }
    /// Index of the TO waypoint in the plan returned by legs().
    std::size_t toIndex() const { return modified_ ? pending_to_ : to_; }
    const std::optional<Fix>& origin() const { return origin_; }
    const std::optional<Fix>& destination() const { return destination_; }
    PerformanceData performance;
    double default_path_angle_deg = 3.0;

    /// Parses pilot entries: ident, PLACEbbb/ddd (bearing and distance), PLACEbbb/PLACEbbb
    /// (crossing bearings), or latitude and longitude in long or short form.
    std::optional<Fix> parseFix(std::string_view text, std::string& error) const;
    const NavDatabase& database() const { return database_; }
    double offsetNm() const { return offset_nm_; }
    double latitude() const { return lat_; }
    double longitude() const { return lon_; }
    bool initialized() const { return initialized_; }

  private:
    enum class HoldPhase { kNone, kOutboundTurn, kOutbound, kInboundTurn, kInbound };

    void beginEdit();
    void updatePosition(double dt, const Context& c, FmsState& s);
    void updateLateral(double dt, const Context& c, FmsState& s);
    void updateHold(double dt, const Context& c, FmsState& s, const Leg& leg);
    void updateVertical(const Context& c, FmsState& s);
    void updateProgress(const Context& c, FmsState& s);
    void sequence(const Context& c, FmsState& s);
    double steerTo(const Context& c, double true_track_deg) const;
    std::optional<Fix> alongTrack(std::string_view text, std::string& error,
                                  std::size_t& index) const;
    std::string temporaryName(const Fix& place) const;
    std::optional<Fix> nearest(std::string_view ident) const;

    const NavDatabase& database_;
    std::vector<Leg> active_;
    std::vector<Leg> pending_;
    std::size_t to_ = 0;
    std::size_t pending_to_ = 0;
    bool modified_ = false;
    std::optional<Fix> origin_;
    std::optional<Fix> destination_;
    std::optional<Fix> direct_from_;
    std::optional<Fix> pending_direct_;
    double lat_ = 0.0;
    double mag_variation_deg_ = 0.0;
    double lon_ = 0.0;
    bool initialized_ = false;
    double unpowered_seconds_ = 0.0;
    double offset_nm_ = 0.0;
    HoldPhase hold_phase_ = HoldPhase::kNone;
    double hold_seconds_ = 0.0;
    bool hold_exit_ = false;
    bool sequencing_inhibited_ = false;
};

}  // namespace cj4
