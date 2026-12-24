#include "cj4/fms.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <sstream>

namespace cj4 {
namespace {

constexpr double kEarthNm = 3440.065;
constexpr double kTerminalNm = 31.0;  // PTM 16-28
constexpr double kEnrouteRnp = 2.0;   // PTM 16-28
constexpr double kTerminalRnp = 1.0;
constexpr double kApproachRnp = 0.3;
constexpr double kMaxPathAngleDeg = 6.0;    // PTM 16-35
constexpr double kRunwayCrossingFt = 50.0;  // PTM 16-38
constexpr double kMemorySeconds = 120.0;    // PTM 16-23
constexpr double kFpmPerKtRad = 101.27;

// Estimates
constexpr double kMaxBankDeg = 25.0;
constexpr double kCoastNm = 0.02;  // position drift per second without any sensor, scaled below
constexpr std::size_t kMaxLegs = 100;

std::optional<double> number(std::string_view text) {
    double value = 0.0;
    if (!text.empty() && text.front() == '+') text.remove_prefix(1);
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size()) return std::nullopt;
    return value;
}

/// Reads degrees and optional minutes such as 32, 3220 or 3220.1.
std::optional<double> angle(std::string_view digits, std::size_t degree_digits) {
    if (digits.size() < degree_digits) return std::nullopt;
    const auto degrees = number(digits.substr(0, degree_digits));
    if (!degrees) return std::nullopt;
    if (digits.size() == degree_digits) return degrees;
    const auto minutes = number(digits.substr(degree_digits));
    if (!minutes || *minutes >= 60.0) return std::nullopt;
    return *degrees + *minutes / 60.0;
}

/// Four digits and a quadrant letter, last or in third place: 5030N is N50W030, 50N30 is N50W130.
std::optional<Fix> parseShortLatLon(std::string_view text) {
    if (text.size() != 5) return std::nullopt;
    const auto letter = text.find_first_of("NESW");
    if (letter != 2 && letter != 4) return std::nullopt;
    const std::string digits =
        std::string(text.substr(0, letter)) + std::string(text.substr(letter + 1));
    if (digits.find_first_not_of("0123456789") != std::string::npos) return std::nullopt;
    const double lat = std::stod(digits.substr(0, 2));
    const double lon = std::stod(digits.substr(2)) + (letter == 2 ? 100.0 : 0.0);
    if (lat > 90.0 || lon > 180.0) return std::nullopt;
    const char quadrant = text[letter];
    Fix fix;
    fix.ident = std::string(text);
    fix.lat_deg = quadrant == 'N' || quadrant == 'E' ? lat : -lat;
    fix.lon_deg = quadrant == 'E' || quadrant == 'S' ? lon : -lon;
    return fix;
}

/// Splits ICT040 into the place and its bearing.
struct PlaceBearing {
    std::string_view place;
    double bearing_deg = 0.0;
};
std::optional<PlaceBearing> splitBearing(std::string_view text) {
    if (text.size() < 4) return std::nullopt;
    const auto digits = text.substr(text.size() - 3);
    if (digits.find_first_not_of("0123456789") != std::string_view::npos) return std::nullopt;
    const auto bearing = number(digits);
    if (!bearing || *bearing > 360.0) return std::nullopt;
    return PlaceBearing{text.substr(0, text.size() - 3), *bearing};
}

/// Point where two true bearings cross, or nothing when they do not.
std::optional<Fix> crossing(const Fix& a, double bearing_a, const Fix& b, double bearing_b) {
    const double range = distanceNm(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg);
    const double at_a = wrap180(bearing_a - bearingDeg(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg));
    const double at_b = wrap180(bearingDeg(b.lat_deg, b.lon_deg, a.lat_deg, a.lon_deg) - bearing_b);
    const double apex = 180.0 - std::abs(at_a) - std::abs(at_b);
    if (at_a * at_b <= 0.0 || apex < 1.0) return std::nullopt;
    const double leg = range * std::sin(std::abs(at_b) * kDegToRad) / std::sin(apex * kDegToRad);
    return leg > 700.0 ? std::nullopt : std::optional<Fix>(projectFix(a, bearing_a, leg));
}

std::optional<Fix> parseLatLon(std::string_view text) {
    if (text.size() < 6 || (text.front() != 'N' && text.front() != 'S')) return std::nullopt;
    const auto split = text.find_first_of("EW");
    if (split == std::string_view::npos) return std::nullopt;
    const auto lat = angle(text.substr(1, split - 1), 2);
    const auto lon = angle(text.substr(split + 1), 3);
    if (!lat || !lon || *lat > 90.0 || *lon > 180.0) return std::nullopt;
    Fix fix;
    fix.ident = std::string(text.substr(0, 3)) + std::string(text.substr(split, 4));
    fix.lat_deg = text.front() == 'S' ? -*lat : *lat;
    fix.lon_deg = text[split] == 'W' ? -*lon : *lon;
    return fix;
}

}  // namespace

std::vector<Fix> StaticNavDatabase::find(std::string_view ident) const {
    std::vector<Fix> found;
    const auto [begin, end] = fixes_.equal_range(std::string(ident));
    for (auto it = begin; it != end; ++it) found.push_back(it->second);
    return found;
}

std::vector<Runway> StaticNavDatabase::runways(std::string_view airport) const {
    std::vector<Runway> found;
    const auto [begin, end] = runways_.equal_range(std::string(airport));
    for (auto it = begin; it != end; ++it) found.push_back(it->second);
    std::sort(found.begin(), found.end(), [](const Runway& a, const Runway& b) {
        return a.threshold.ident < b.threshold.ident;
    });
    return found;
}

double distanceNm(double lat1, double lon1, double lat2, double lon2) {
    const double dlat = (lat2 - lat1) * kDegToRad;
    const double dlon = (lon2 - lon1) * kDegToRad;
    const double a = std::pow(std::sin(dlat / 2), 2) + std::cos(lat1 * kDegToRad) *
                                                           std::cos(lat2 * kDegToRad) *
                                                           std::pow(std::sin(dlon / 2), 2);
    return 2.0 * kEarthNm * std::asin(std::min(1.0, std::sqrt(a)));
}

double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    const double a = lat1 * kDegToRad;
    const double b = lat2 * kDegToRad;
    const double d = (lon2 - lon1) * kDegToRad;
    return wrap360(std::atan2(std::sin(d) * std::cos(b),
                              std::cos(a) * std::sin(b) - std::sin(a) * std::cos(b) * std::cos(d)) *
                   kRadToDeg);
}

Fix projectFix(const Fix& from, double true_bearing_deg, double distance_nm) {
    const double d = distance_nm / kEarthNm;
    const double a = from.lat_deg * kDegToRad;
    const double t = true_bearing_deg * kDegToRad;
    const double lat =
        std::asin(std::sin(a) * std::cos(d) + std::cos(a) * std::sin(d) * std::cos(t));
    const double lon =
        from.lon_deg * kDegToRad + std::atan2(std::sin(t) * std::sin(d) * std::cos(a),
                                              std::cos(d) - std::sin(a) * std::sin(lat));
    Fix fix;
    fix.ident = from.ident;
    fix.lat_deg = lat * kRadToDeg;
    fix.lon_deg = wrap180(lon * kRadToDeg);
    return fix;
}

Fms::Fms(const NavDatabase& database) : database_(database) {}

// --- Editing -----------------------------------------------------------------------------------

void Fms::beginEdit() {
    if (modified_) return;
    pending_ = active_;
    pending_to_ = to_;
    modified_ = true;
}

std::optional<Fix> Fms::nearest(std::string_view ident) const {
    auto found = database_.find(ident);
    if (found.empty()) return std::nullopt;
    return *std::min_element(found.begin(), found.end(), [&](const Fix& a, const Fix& b) {
        return distanceNm(lat_, lon_, a.lat_deg, a.lon_deg) <
               distanceNm(lat_, lon_, b.lat_deg, b.lon_deg);
    });
}

std::optional<Fix> Fms::parseFix(std::string_view text, std::string& error) const {
    error.clear();
    if (const auto position = parseLatLon(text)) return position;
    if (const auto position = parseShortLatLon(text)) return position;
    const auto slash = text.find('/');
    if (slash == std::string_view::npos) {
        auto fix = nearest(text);
        if (!fix) error = "NOT IN DATABASE";
        return fix;
    }
    const auto first = splitBearing(text.substr(0, slash));
    std::string_view tail = text.substr(slash + 1);
    std::string_view name;
    if (const auto second_slash = tail.find('/'); second_slash != std::string_view::npos) {
        name = tail.substr(second_slash + 1);
        tail = tail.substr(0, second_slash);
    }
    const auto place = first ? nearest(first->place) : std::nullopt;
    const auto distance = number(tail);
    const auto second = splitBearing(tail);
    if (!first || (!distance && !second)) {
        error = "INVALID ENTRY";
        return std::nullopt;
    }
    if (!place) {
        error = "NOT IN DATABASE";
        return std::nullopt;
    }
    // Pilot bearings are magnetic radials.
    const double bearing = first->bearing_deg + mag_variation_deg_;
    std::optional<Fix> fix;
    if (distance) {
        fix = projectFix(*place, bearing, *distance);
    } else if (const auto other = nearest(second->place)) {
        fix = crossing(*place, bearing, *other, second->bearing_deg + mag_variation_deg_);
    }
    if (!fix) {
        error = "INVALID ENTRY";
        return std::nullopt;
    }
    fix->airport = false;
    fix->ident = name.empty() ? temporaryName(*place) : std::string(name);
    return fix;
}

std::string Fms::temporaryName(const Fix& place) const {
    std::string stem = place.ident.substr(0, 3);
    for (int n = 1; n < 100; ++n) {
        const std::string name = stem + (n < 10 ? "0" : "") + std::to_string(n);
        const auto same = [&](const Leg& leg) { return leg.fix.ident == name; };
        if (std::none_of(legs().begin(), legs().end(), same)) return name;
    }
    return stem;
}

std::optional<Fix> Fms::alongTrack(std::string_view text, std::string& error,
                                   std::size_t& index) const {
    const auto slash = text.find('/');
    const auto& route = legs();
    const auto it = std::find_if(route.begin(), route.end(), [&](const Leg& leg) {
        return leg.fix.ident == text.substr(0, slash);
    });
    const auto distance = number(text.substr(slash + 1));
    if (it == route.end() || !distance) {
        error = "INVALID ENTRY";
        return std::nullopt;
    }
    const auto at = static_cast<std::size_t>(it - route.begin());
    const bool beyond = *distance > 0.0;
    if (beyond ? at + 1 >= route.size() : at == 0) {
        error = "INVALID ENTRY";
        return std::nullopt;
    }
    const Fix& other = route[beyond ? at + 1 : at - 1].fix;
    const Fix& here = it->fix;
    const double length = distanceNm(here.lat_deg, here.lon_deg, other.lat_deg, other.lon_deg);
    if (std::abs(*distance) >= length) {
        error = "DISTANCE TOO LARGE";
        return std::nullopt;
    }
    Fix fix = projectFix(here, bearingDeg(here.lat_deg, here.lon_deg, other.lat_deg, other.lon_deg),
                         std::abs(*distance));
    fix.ident = temporaryName(here);
    fix.airport = false;
    index = beyond ? at + 1 : at;
    return fix;
}

std::string Fms::setOrigin(std::string_view ident) {
    const auto fix = nearest(ident);
    if (!fix || !fix->airport) return "NOT IN DATABASE";
    origin_ = fix;
    destination_.reset();
    pending_.clear();  // a new origin deletes the existing waypoints
    Leg leg;
    leg.fix = *fix;
    pending_.push_back(leg);
    pending_to_ = 0;
    modified_ = true;
    return {};
}

std::string Fms::setDestination(std::string_view ident) {
    const auto fix = nearest(ident);
    if (!fix || !fix->airport) return "NOT IN DATABASE";
    beginEdit();
    if (destination_ && !pending_.empty() && pending_.back().fix.ident == destination_->ident) {
        pending_.pop_back();
    }
    destination_ = fix;
    return {};
}

std::string Fms::insert(std::size_t index, std::string_view text) {
    std::string error;
    const auto slash = text.find('/');
    const bool along = slash != std::string_view::npos && !splitBearing(text.substr(0, slash));
    const auto fix = along ? alongTrack(text, error, index) : parseFix(text, error);
    if (!fix) return error;
    beginEdit();
    if (pending_.size() >= kMaxLegs) return "FLIGHT PLAN FULL";
    index = std::min(index, pending_.size());
    // Entering a waypoint that is already further down the route deletes everything in between.
    const auto begin = pending_.begin() + static_cast<std::ptrdiff_t>(index);
    const auto repeat = std::find_if(begin, pending_.end(),
                                     [&](const Leg& leg) { return leg.fix.ident == fix->ident; });
    if (repeat != pending_.end()) {
        pending_.erase(begin, repeat);
        pending_[index].discontinuity = false;
        return {};
    }
    Leg leg;
    leg.fix = *fix;
    pending_.insert(begin, leg);
    return {};
}

std::string Fms::remove(std::size_t index) {
    beginEdit();
    if (index >= pending_.size()) return "INVALID DELETE";
    if (pending_[index].discontinuity) {
        pending_[index].discontinuity = false;
        return {};
    }
    pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(index));
    if (index < pending_.size()) pending_[index].discontinuity = true;
    if (pending_to_ > index) --pending_to_;
    return {};
}

std::string Fms::directTo(std::string_view ident) {
    beginEdit();
    const auto begin =
        pending_.begin() + static_cast<std::ptrdiff_t>(std::min(to_, pending_.size()));
    auto it =
        std::find_if(begin, pending_.end(), [&](const Leg& leg) { return leg.fix.ident == ident; });
    if (it == pending_.end()) {
        std::string error;
        const auto fix = parseFix(ident, error);
        if (!fix) return error;
        Leg leg;
        leg.fix = *fix;
        it = pending_.insert(begin, leg);
        if (it + 1 != pending_.end()) (it + 1)->discontinuity = true;
    }
    pending_to_ = static_cast<std::size_t>(it - pending_.begin());
    it->discontinuity = false;
    Fix here;
    here.ident = "PPOS";
    here.lat_deg = lat_;
    here.lon_deg = lon_;
    pending_direct_ = here;
    return {};
}

std::string Fms::setConstraint(std::size_t index, std::string_view text) {
    beginEdit();
    if (index >= pending_.size()) return "INVALID ENTRY";
    if (text.empty()) {
        pending_[index].altitude.reset();
        return {};
    }
    // An entry between 1 and 6 with a decimal point is a path angle.
    if (text.find('.') != std::string_view::npos) {
        const auto path = number(text);
        if (!path || *path < 1.0 || *path > kMaxPathAngleDeg) return "INVALID ENTRY";
        pending_[index].path_angle_deg = path;
        return {};
    }
    AltitudeConstraint constraint;
    if (text.front() == '/') text.remove_prefix(1);
    if (!text.empty() && text.back() == 'A') constraint.kind = AltitudeConstraint::Kind::kAbove;
    if (!text.empty() && text.back() == 'B') constraint.kind = AltitudeConstraint::Kind::kBelow;
    if (constraint.kind != AltitudeConstraint::Kind::kAt) text.remove_suffix(1);
    double scale = 1.0;
    if (text.substr(0, 2) == "FL") {
        text.remove_prefix(2);
        scale = 100.0;
    } else if (text.substr(0, 1) == "F") {
        text.remove_prefix(1);
        scale = 100.0;
    }
    const auto feet = number(text);
    if (!feet || *feet < -1000.0 || *feet * scale > 45000.0) return "INVALID ENTRY";
    constraint.feet = *feet * scale;
    pending_[index].altitude = constraint;
    return {};
}

std::string Fms::toggleFlyover(std::size_t index) {
    beginEdit();
    if (index >= pending_.size()) return "INVALID ENTRY";
    pending_[index].flyover = !pending_[index].flyover;
    return {};
}

std::string Fms::setHold(std::size_t index, const Hold& hold) {
    beginEdit();
    if (index >= pending_.size()) return "INVALID ENTRY";
    pending_[index].hold = hold;
    return {};
}

std::string Fms::addVisualApproach(const Fix& threshold, double true_course_deg, double final_nm,
                                   double angle_deg) {
    if (final_nm < 1.0 || final_nm > 25.0) return "INVALID ENTRY";
    beginEdit();
    pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                  [](const Leg& l) { return l.runway || l.final_approach_fix; }),
                   pending_.end());
    Leg final_fix;
    final_fix.fix = projectFix(threshold, true_course_deg + 180.0, final_nm);
    const auto digit = threshold.ident.find_first_of("0123456789");
    final_fix.fix.ident = "RX" + threshold.ident.substr(digit == std::string::npos ? 0 : digit);
    final_fix.final_approach_fix = true;
    final_fix.discontinuity = true;  // a visual approach always starts with a discontinuity
    const double height = std::tan(angle_deg * kDegToRad) * final_nm * 6076.1;
    final_fix.altitude = AltitudeConstraint{AltitudeConstraint::Kind::kAt,
                                            threshold.elevation_ft + kRunwayCrossingFt + height};
    Leg runway;
    runway.fix = threshold;
    runway.runway = true;
    runway.path_angle_deg = angle_deg;
    runway.altitude = AltitudeConstraint{AltitudeConstraint::Kind::kAt,
                                         threshold.elevation_ft + kRunwayCrossingFt};
    pending_.push_back(final_fix);
    pending_.push_back(runway);
    return {};
}

std::string Fms::setDepartureRunway(std::string_view runway) {
    if (!origin_) return "NO ORIGIN";
    for (const Runway& r : database_.runways(origin_->ident)) {
        if (r.threshold.ident != runway) continue;
        beginEdit();
        Leg leg;
        leg.fix = r.threshold;
        const bool replace = !pending_.empty() && (pending_.front().fix.airport ||
                                                   pending_.front().fix.ident.substr(0, 2) == "RW");
        if (replace) {
            pending_.front() = leg;
        } else {
            pending_.insert(pending_.begin(), leg);
        }
        return {};
    }
    return "NOT IN DATABASE";
}

std::string Fms::importRoute(std::istream& file) {
    std::vector<Leg> route;
    std::string line;
    bool version_ok = false;
    while (std::getline(file, line) && route.size() < kMaxLegs) {
        if (line.rfind("1100", 0) == 0) version_ok = true;
        std::istringstream row(line);
        int type = 0;
        std::string ident;
        std::string via;
        double altitude = 0.0;
        Leg leg;
        if (!(row >> type >> ident >> via >> altitude >> leg.fix.lat_deg >> leg.fix.lon_deg)) {
            continue;
        }
        if (std::abs(leg.fix.lat_deg) > 90.0 || std::abs(leg.fix.lon_deg) > 180.0) continue;
        leg.fix.ident = ident;
        leg.fix.airport = type == 1;
        route.push_back(leg);
    }
    if (!version_ok || route.size() < 2) return "INVALID ROUTE";
    const auto elevation = [&](Fix& fix) {
        for (const Fix& f : database_.find(fix.ident)) {
            if (f.airport) fix.elevation_ft = f.elevation_ft;
        }
    };
    elevation(route.front().fix);
    elevation(route.back().fix);
    origin_ = route.front().fix;
    destination_ = route.back().fix;
    pending_ = std::move(route);
    pending_to_ = 1;
    modified_ = true;
    return {};
}

std::string Fms::setOffset(double nm_right) {
    if (std::abs(nm_right) > 99.0) return "INVALID ENTRY";
    offset_nm_ = nm_right;
    return {};
}

void Fms::exitHold() {
    hold_exit_ = true;
}

void Fms::goAround() {
    sequencing_inhibited_ = false;
}

bool Fms::execute() {
    if (!modified_) return false;
    const bool direct = pending_direct_.has_value();
    active_ = pending_;
    to_ = std::min(pending_to_, active_.empty() ? 0 : active_.size() - 1);
    if (to_ == 0 && active_.size() > 1 && !direct) to_ = 1;
    if (direct) {
        direct_from_ = pending_direct_;
        offset_nm_ = 0.0;
        hold_phase_ = HoldPhase::kNone;
    }
    pending_direct_.reset();
    modified_ = false;
    return true;
}

void Fms::cancel() {
    modified_ = false;
    pending_direct_.reset();
}

void Fms::setPosition(double lat_deg, double lon_deg) {
    lat_ = lat_deg;
    lon_ = lon_deg;
    initialized_ = true;
}

// --- Navigation --------------------------------------------------------------------------------

void Fms::update(double dt, const Context& c, FmsState& s) {
    const bool powered = c.ctl.elec.avionics == kAvionicsOn && c.st.av.iaps_ok[kRight];
    unpowered_seconds_ = powered ? 0.0 : unpowered_seconds_ + dt;
    if (unpowered_seconds_ > kMemorySeconds) initialized_ = false;
    s.powered = powered;
    mag_variation_deg_ = c.env.mag_variation_deg;
    if (!powered) {
        s.position_valid = s.steering_valid = s.vnav_valid = s.gp_valid = false;
        return;
    }
    updatePosition(dt, c, s);
    updateLateral(dt, c, s);
    updateVertical(c, s);
    updateProgress(c, s);
}

void Fms::updatePosition(double dt, const Context& c, FmsState& s) {
    const bool gps = c.st.av.gps_ok[0] || c.st.av.gps_ok[1];
    const bool dme = (c.st.av.dme_ok[0] && c.env.nav[0].dme_nm >= 0.0) ||
                     (c.st.av.dme_ok[1] && c.env.nav[1].dme_nm >= 0.0);
    s.message.clear();
    s.utc_hours = c.env.utc_hours;
    if (gps) {
        s.gps_lat_deg = c.env.lat_deg;
        s.gps_lon_deg = c.env.lon_deg;
    }
    if (!initialized_) {
        s.position_valid = false;
        s.message = "INITIALIZE POSITION";
        return;
    }
    if (gps || dme) {
        lat_ = c.env.lat_deg;
        lon_ = c.env.lon_deg;
        s.epu_nm = lag(s.epu_nm, gps ? 0.05 : 0.6, 5.0, dt);
        s.position_valid = true;
        s.sbas = gps && c.env.gps_satellites >= 7;
    } else {
        // Dead reckoning on heading and airspeed, with growing uncertainty.
        Fix here;
        here.lat_deg = lat_;
        here.lon_deg = lon_;
        const double track = c.env.track_mag_deg + c.env.mag_variation_deg;
        const Fix next = projectFix(here, track, c.env.groundspeed_kt / 3600.0 * dt);
        lat_ = next.lat_deg;
        lon_ = next.lon_deg;
        s.epu_nm += kCoastNm * dt / 10.0;
        s.sbas = false;
        s.position_valid = s.epu_nm < 4.0;
        s.message = "CHECK POS";
    }
    s.lat_deg = lat_;
    s.lon_deg = lon_;
}

double Fms::steerTo(const Context& c, double true_track_deg) const {
    const double track = c.env.track_mag_deg + c.env.mag_variation_deg;
    return std::clamp(wrap180(true_track_deg - track) * 1.4, -kMaxBankDeg, kMaxBankDeg);
}

void Fms::sequence(const Context& c, FmsState& s) {
    direct_from_.reset();
    hold_phase_ = HoldPhase::kNone;
    hold_exit_ = false;
    const Leg& passed = active_[to_];
    if (passed.runway) sequencing_inhibited_ = true;  // stays on the final course until go-around
    if (to_ + 1 < active_.size() && !sequencing_inhibited_) {
        ++to_;
        if (active_[to_].discontinuity) s.message = "DISCONTINUITY";
    }
    static_cast<void>(c);
}

void Fms::updateLateral(double dt, const Context& c, FmsState& s) {
    s.leg_count = static_cast<int>(active_.size());
    s.active_leg = static_cast<int>(to_);
    s.steering_valid = false;
    if (active_.empty() || !s.position_valid || to_ >= active_.size()) return;
    const Leg& leg = active_[to_];
    s.to_ident = leg.fix.ident;
    if (leg.discontinuity && !direct_from_) {
        s.message = "DISCONTINUITY";
        return;
    }
    Fix from;
    if (direct_from_) {
        from = *direct_from_;
    } else if (to_ > 0) {
        from = active_[to_ - 1].fix;
    } else {
        return;
    }
    const Fix& to = leg.fix;
    s.distance_nm = distanceNm(lat_, lon_, to.lat_deg, to.lon_deg);
    if (hold_phase_ != HoldPhase::kNone) {
        updateHold(dt, c, s, leg);
        return;
    }

    const double from_here = distanceNm(from.lat_deg, from.lon_deg, lat_, lon_);
    const double course = bearingDeg(from.lat_deg, from.lon_deg, to.lat_deg, to.lon_deg);
    const double here = bearingDeg(from.lat_deg, from.lon_deg, lat_, lon_);
    const double xtk =
        std::asin(std::sin(from_here / kEarthNm) * std::sin(wrap180(here - course) * kDegToRad)) *
        kEarthNm;
    s.xtk_nm = xtk - offset_nm_;
    const double length = distanceNm(from.lat_deg, from.lon_deg, to.lat_deg, to.lon_deg);
    // Course of the leg's great circle abeam the present position.
    const double back = bearingDeg(to.lat_deg, to.lon_deg, from.lat_deg, from.lon_deg);
    const double progress = length > 0.1 ? clamp01(from_here / length) : 1.0;
    const double local = wrap360(course + wrap180(back + 180.0 - course) * progress);
    s.dtk_deg = wrap360(local - c.env.mag_variation_deg);
    const double intercept = std::clamp(-s.xtk_nm * 28.0, -45.0, 45.0);
    s.bank_command_deg = steerTo(c, local + intercept);
    s.steering_valid = true;

    // Turn anticipation for fly-by waypoints; fly-over waypoints sequence at passage.
    double lead = 0.05;
    const bool has_next = to_ + 1 < active_.size() && !active_[to_ + 1].discontinuity;
    if (has_next && !leg.flyover && !leg.hold && !leg.runway) {
        const Fix& next = active_[to_ + 1].fix;
        const double turn = std::abs(
            wrap180(bearingDeg(to.lat_deg, to.lon_deg, next.lat_deg, next.lon_deg) - local));
        const double radius = c.env.groundspeed_kt * c.env.groundspeed_kt /
                              (68625.0 * std::tan(kMaxBankDeg * 0.9 * kDegToRad));
        lead = std::max(lead, radius * std::tan(std::min(turn, 120.0) * 0.5 * kDegToRad));
    }
    const double along_left =
        s.distance_nm *
        std::cos(wrap180(bearingDeg(lat_, lon_, to.lat_deg, to.lon_deg) - local) * kDegToRad);
    if (along_left < lead) {
        if (leg.hold && !hold_exit_) {
            hold_phase_ = HoldPhase::kOutboundTurn;
            hold_seconds_ = 0.0;
        } else {
            sequence(c, s);
        }
    }
}

void Fms::updateHold(double dt, const Context& c, FmsState& s, const Leg& leg) {
    const Hold& hold = *leg.hold;
    const double inbound = hold.inbound_true_deg;
    const double outbound = wrap360(inbound + 180.0);
    const double track = c.env.track_mag_deg + c.env.mag_variation_deg;
    const double turn_bank = hold.right_turns ? kMaxBankDeg : -kMaxBankDeg;
    hold_seconds_ += dt;
    s.steering_valid = true;
    switch (hold_phase_) {
        case HoldPhase::kOutboundTurn:
            s.bank_command_deg = turn_bank;
            s.dtk_deg = wrap360(outbound - c.env.mag_variation_deg);
            if (std::abs(wrap180(outbound - track)) < 12.0) {
                hold_phase_ = HoldPhase::kOutbound;
                hold_seconds_ = 0.0;
            }
            break;
        case HoldPhase::kOutbound:
            s.bank_command_deg = steerTo(c, outbound);
            if (hold_seconds_ > hold.leg_minutes * 60.0) hold_phase_ = HoldPhase::kInboundTurn;
            break;
        case HoldPhase::kInboundTurn:
            s.bank_command_deg = turn_bank;
            if (std::abs(wrap180(inbound - track)) < 30.0) hold_phase_ = HoldPhase::kInbound;
            break;
        case HoldPhase::kInbound: {
            const double radial = bearingDeg(leg.fix.lat_deg, leg.fix.lon_deg, lat_, lon_);
            const double off = wrap180(radial - outbound) * kDegToRad;
            s.xtk_nm = -s.distance_nm * std::sin(off);
            s.bank_command_deg = steerTo(c, inbound + std::clamp(-s.xtk_nm * 40.0, -45.0, 45.0));
            s.dtk_deg = wrap360(inbound - c.env.mag_variation_deg);
            const bool passed = s.distance_nm < 0.15 || s.distance_nm * std::cos(off) < 0.0;
            if (!passed) break;
            if (hold_exit_) {
                sequence(c, s);
            } else {
                hold_phase_ = HoldPhase::kOutboundTurn;
            }
            break;
        }
        case HoldPhase::kNone:
            break;
    }
}

void Fms::updateVertical(const Context& c, FmsState& s) {
    s.vnav_valid = false;
    s.gp_valid = false;
    s.top_of_descent_nm = -1.0;
    if (!s.steering_valid) return;
    const double alt = c.st.av.side[0].air.baro_alt_ft;

    // Find the next constraint that asks for a descent, measuring along the route.
    double along = s.distance_nm;
    for (std::size_t i = to_; i < active_.size(); ++i) {
        const Leg& leg = active_[i];
        if (i > to_) {
            const Fix& a = active_[i - 1].fix;
            along += distanceNm(a.lat_deg, a.lon_deg, leg.fix.lat_deg, leg.fix.lon_deg);
        }
        if (!leg.altitude) continue;
        const double feet = leg.altitude->feet;
        const bool climb_half = 2 * i < active_.size() && !leg.runway && !leg.final_approach_fix;
        if (climb_half) {
            if (alt < feet - 100.0 && leg.altitude->kind != AltitudeConstraint::Kind::kAbove) {
                s.vnav_valid = true;
                s.vnav_target_alt_ft = feet;
                const double minutes = along / std::max(60.0, c.env.groundspeed_kt) * 60.0;
                s.vnav_vs_required_fpm = (feet - alt) / std::max(0.05, minutes);
                return;
            }
            continue;
        }
        const double angle = leg.path_angle_deg.value_or(default_path_angle_deg);
        const double path_alt = feet + std::tan(angle * kDegToRad) * along * 6076.1;
        if (leg.runway) {
            s.gp_valid = i == to_;
            s.gp_error_ft = alt - path_alt;
        }
        const bool satisfied =
            leg.altitude->kind == AltitudeConstraint::Kind::kBelow && alt <= feet;
        if (satisfied || (alt < feet - 50.0 && !leg.runway)) continue;
        s.vnav_valid = true;
        s.vnav_target_alt_ft = feet;
        s.vnav_path_error_ft = alt - path_alt;
        s.vnav_vs_required_fpm =
            -std::tan(angle * kDegToRad) * std::max(60.0, c.env.groundspeed_kt) * kFpmPerKtRad;
        s.top_of_descent_nm =
            along - std::max(0.0, alt - feet) / (std::tan(angle * kDegToRad) * 6076.1);
        // Steeper than the limit from here: no path can be offered.
        const double direct = std::atan2(alt - feet, std::max(0.1, along) * 6076.1) * kRadToDeg;
        if (direct > kMaxPathAngleDeg) {
            s.vnav_valid = false;
            s.message = "NO VPATH";
        }
        return;
    }
}

void Fms::updateProgress(const Context& c, FmsState& s) {
    s.destination_elev_valid = destination_.has_value();
    if (destination_) s.destination_elev_ft = destination_->elevation_ft;

    double remaining = s.distance_nm;
    for (std::size_t i = to_ + 1; i < active_.size(); ++i) {
        const Fix& a = active_[i - 1].fix;
        const Fix& b = active_[i].fix;
        remaining += distanceNm(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg);
    }
    const Fix* last = active_.empty() ? nullptr : &active_.back().fix;
    if (destination_ && last != nullptr && !active_.back().runway) {
        remaining +=
            distanceNm(last->lat_deg, last->lon_deg, destination_->lat_deg, destination_->lon_deg);
    }
    s.distance_to_dest_nm = remaining;
    const double gs = std::max(c.env.groundspeed_kt, 1.0);
    s.ete_min = c.env.groundspeed_kt > 30.0 ? s.distance_nm / gs * 60.0 : 0.0;
    const double hours = c.env.groundspeed_kt > 30.0 ? remaining / gs : 0.0;
    s.eta_utc = std::fmod(c.env.utc_hours + hours, 24.0);
    const double flow = c.st.eng[0].fuel_flow_pph + c.st.eng[1].fuel_flow_pph;
    const double fuel = c.st.fuel.indicated_lb[0] + c.st.fuel.indicated_lb[1];
    s.fuel_at_dest_lb = fuel - flow * hours;

    double from_origin = 999.0;
    if (origin_) from_origin = distanceNm(lat_, lon_, origin_->lat_deg, origin_->lon_deg);
    const bool terminal = remaining < kTerminalNm || from_origin < kTerminalNm;
    const bool on_final = to_ < active_.size() && active_[to_].runway;
    const bool near_final =
        to_ < active_.size() && active_[to_].final_approach_fix && s.distance_nm < 2.0;
    s.approach_mode = on_final || near_final;
    s.rnp_nm = s.approach_mode ? kApproachRnp : terminal ? kTerminalRnp : kEnrouteRnp;
    if (s.position_valid && s.epu_nm > s.rnp_nm && s.message.empty()) s.message = "CHECK POS";
}

}  // namespace cj4
