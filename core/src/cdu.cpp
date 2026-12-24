#include "cj4/cdu.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace cj4 {
namespace {

constexpr std::size_t kLegsPerPage = 5;
constexpr std::size_t kMaxScratch = 22;

std::string format(const char* pattern, double value) {
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), pattern, value);
    return text.data();
}

/// Writes text at the left and right edges of a row, keeping it to the screen width.
void put(Cdu::Screen& s, std::size_t row, const std::string& left, const std::string& right = {}) {
    std::string line(Cdu::kColumns, ' ');
    const std::size_t left_size = std::min(left.size(), Cdu::kColumns);
    const std::size_t right_size = std::min(right.size(), Cdu::kColumns);
    line.replace(0, left_size, left, 0, left_size);
    line.replace(Cdu::kColumns - right_size, right_size, right, 0, right_size);
    s[row] = line;
}
/// Rows of the small label above and the data beside line select key `key`.
constexpr std::size_t label(std::size_t key) {
    return 1 + 2 * key;
}
constexpr std::size_t data(std::size_t key) {
    return 2 + 2 * key;
}

std::string latLon(double lat, double lon) {
    const double a = std::abs(lat);
    const double b = std::abs(lon);
    std::array<char, 40> text{};
    std::snprintf(text.data(), text.size(), "%c%02d%04.1f %c%03d%04.1f", lat < 0 ? 'S' : 'N',
                  static_cast<int>(a), std::min(59.9, (a - std::floor(a)) * 60.0),
                  lon < 0 ? 'W' : 'E', static_cast<int>(b),
                  std::min(59.9, (b - std::floor(b)) * 60.0));
    return text.data();
}

std::string altitudeText(const AltitudeConstraint& a) {
    std::string text =
        a.feet >= 18000.0 ? "FL" + format("%03.0f", a.feet / 100.0) : format("%.0f", a.feet);
    if (a.kind == AltitudeConstraint::Kind::kAbove) text += "A";
    if (a.kind == AltitudeConstraint::Kind::kBelow) text += "B";
    return text;
}

bool parseNumber(const std::string& text, double& value) {
    if (text.empty()) return false;
    char* end = nullptr;
    const double parsed = std::strtod(text.c_str(), &end);
    if (end != text.c_str() + text.size() || !std::isfinite(parsed)) return false;
    value = parsed;
    return true;
}

bool parseAltitude(std::string text, double& feet) {
    double scale = 1.0;
    if (text.rfind("FL", 0) == 0) {
        text.erase(0, 2);
        scale = 100.0;
    } else if (text.rfind('F', 0) == 0) {
        text.erase(0, 1);
        scale = 100.0;
    }
    double value = 0.0;
    if (!parseNumber(text, value) || value < 0.0 || value * scale > 45000.0) return false;
    feet = value * scale;
    return true;
}

bool tune(RadioState& radio, const std::string& text, double low, double high) {
    double mhz = 0.0;
    if (!parseNumber(text, mhz) || mhz < low || mhz > high) return false;
    radio.standby_mhz = radio.active_mhz;
    radio.active_mhz = mhz;
    return true;
}

}  // namespace

Cdu::Cdu(Fms& fms, SystemState& state, int side)
    : fms_(fms), state_(state), side_(static_cast<std::size_t>(side)) {}

bool Cdu::powered() const {
    return state_.av.cdu_ok[side_];
}

double Cdu::fuelLb() const {
    return state_.fuel.indicated_lb[0] + state_.fuel.indicated_lb[1];
}

void Cdu::show(Page page) {
    if (page_ != page) subpage_ = 0;
    page_ = page;
}

void Cdu::finish(const std::string& error) {
    scratch_ = error;
    error_shown_ = !error.empty();
}

std::string Cdu::take() {
    return error_shown_ ? std::string() : scratch_;
}

std::string Cdu::planTitle(std::string_view name) const {
    return (fms_.modified() ? "MOD " : "ACT ") + std::string(name);
}

/// The FROM waypoint heads the list, as on the aircraft.
std::size_t Cdu::firstLeg() const {
    return fms_.toIndex() > 0 ? fms_.toIndex() - 1 : 0;
}

// --- Keys --------------------------------------------------------------------------------------

void Cdu::press(CduKey key) {
    if (!powered()) return;
    switch (key) {
        case CduKey::kMsg:
            show(page_ == Page::kMessage ? Page::kLegs : Page::kMessage);
            break;
        case CduKey::kDir:
            show(Page::kDirect);
            break;
        case CduKey::kFpln:
            show(Page::kFpln);
            break;
        case CduKey::kLegs:
            show(Page::kLegs);
            break;
        case CduKey::kDepArr:
            show(Page::kDepArr);
            break;
        case CduKey::kPerf:
            show(Page::kPerfInit);
            break;
        case CduKey::kIdx:
            show(Page::kIndex);
            break;
        case CduKey::kTun:
            show(Page::kTune);
            break;
        case CduKey::kExec:
            fms_.execute();
            break;
        case CduKey::kPrev:
            if (subpage_ > 0) --subpage_;
            break;
        case CduKey::kNext:
            if (subpage_ < 20) ++subpage_;
            break;
        case CduKey::kClrDel:
            if (error_shown_ || delete_armed_) {
                scratch_.clear();
                delete_armed_ = error_shown_ = false;
            } else if (scratch_.empty()) {
                scratch_ = "DELETE";
                delete_armed_ = true;
            } else {
                scratch_.pop_back();
            }
            break;
    }
}

void Cdu::type(char character) {
    if (!powered()) return;
    const bool letter = character >= 'A' && character <= 'Z';
    const bool digit = character >= '0' && character <= '9';
    if (!letter && !digit && character != '.' && character != '/' && character != '-') return;
    if (error_shown_ || delete_armed_) {
        scratch_.clear();
        error_shown_ = delete_armed_ = false;
    }
    if (scratch_.size() < kMaxScratch) scratch_ += character;
}

void Cdu::type(std::string_view text) {
    for (const char c : text) type(c);
}

void Cdu::lineSelect(bool right, std::size_t row) {
    if (!powered() || row >= kLineKeys) return;
    switch (page_) {
        case Page::kStatus:
            selectStatus(right, row);
            break;
        case Page::kPosInit:
            selectPosInit(right, row);
            break;
        case Page::kFpln:
            selectFpln(right, row);
            break;
        case Page::kLegs:
            selectLegs(right, row);
            break;
        case Page::kDirect:
            selectDirect(right, row);
            break;
        case Page::kDepArr:
            selectDepArr(right, row);
            break;
        case Page::kPerfInit:
            selectPerf(right, row);
            break;
        case Page::kIndex:
            selectIndex(right, row);
            break;
        case Page::kTune:
            selectTune(right, row);
            break;
        case Page::kHold:
            selectHold(right, row);
            break;
        case Page::kProgress:
        case Page::kMessage:
            break;
    }
    delete_armed_ = false;
}

void Cdu::selectStatus(bool right, std::size_t row) {
    if (row != 5) return;
    show(right ? Page::kPosInit : Page::kIndex);
}

void Cdu::selectPosInit(bool right, std::size_t row) {
    if (row == 5) {
        show(right ? Page::kFpln : Page::kIndex);
        return;
    }
    const bool gps = state_.av.gps_ok[0] || state_.av.gps_ok[1];
    if (right && row == 3 && gps) {
        fms_.setPosition(state_.fms.gps_lat_deg, state_.fms.gps_lon_deg);
        return;
    }
    if (!right && row == 0) {
        finish({});
        type(latLon(fms_.latitude(), fms_.longitude()));  // the space is not a key, so it drops out
        return;
    }
    if (row != 4 && row != 1) return;
    std::string error;
    const auto fix = fms_.parseFix(take(), error);
    if (fix) fms_.setPosition(fix->lat_deg, fix->lon_deg);
    finish(error);
}

void Cdu::selectFpln(bool right, std::size_t row) {
    const std::string text = take();
    if (row == 5) {
        if (fms_.modified() && !right) {
            fms_.cancel();
        } else if (!right) {
            show(Page::kIndex);
        } else if (text.empty()) {
            show(Page::kPerfInit);
        } else {  // offset entry: distance with L or R at either end
            std::string digits = text;
            double nm = 0.0;
            const bool left = digits.find('L') != std::string::npos;
            digits.erase(std::remove_if(digits.begin(), digits.end(),
                                        [](char c) { return c == 'L' || c == 'R'; }),
                         digits.end());
            if (delete_armed_) digits = "0";
            finish(parseNumber(digits, nm) ? fms_.setOffset(left ? -nm : nm) : "INVALID ENTRY");
        }
        return;
    }
    if (subpage_ == 0 && row == 0) {
        if (text.empty()) return;
        const bool ground = state_.gear.on_ground;
        finish(right ? fms_.setDestination(text) : ground ? fms_.setOrigin(text) : "INVALID ENTRY");
        return;
    }
    if (!right || (subpage_ == 0 && row < 2)) return;
    // The origin is not repeated in the TO column.
    const std::size_t line = subpage_ == 0 ? row - 2 : 3 + (subpage_ - 1) * kLegsPerPage + row;
    const std::size_t index = line + 1;
    if (delete_armed_) {
        finish(fms_.remove(index));
    } else if (!text.empty()) {
        finish(fms_.insert(index, text));
    }
}

void Cdu::selectLegs(bool right, std::size_t row) {
    const std::string text = take();
    if (row == 5) {
        if (fms_.modified() && !right) {
            fms_.cancel();
        } else {
            show(right ? Page::kProgress : Page::kIndex);
        }
        return;
    }
    const std::size_t index = firstLeg() + subpage_ * kLegsPerPage + row;
    if (right) {
        if (delete_armed_) {
            finish(fms_.setConstraint(index, {}));
        } else if (!text.empty()) {
            finish(fms_.setConstraint(index, text));
        }
        return;
    }
    if (delete_armed_) {
        finish(fms_.remove(index));
    } else if (text.empty()) {
        if (index < fms_.legs().size()) scratch_ = fms_.legs()[index].fix.ident;
    } else if (text.size() > 2 && text.compare(text.size() - 2, 2, "/0") == 0) {
        finish(fms_.toggleFlyover(index));
    } else if (index == fms_.toIndex() && !state_.gear.on_ground) {
        finish(fms_.directTo(text));  // a waypoint put on the TO line is a direct-to
    } else {
        finish(fms_.insert(index, text));
    }
}

void Cdu::selectDirect(bool right, std::size_t row) {
    if (row == 5) {
        if (fms_.modified()) fms_.cancel();
        return;
    }
    if (right) return;
    const std::string text = take();
    if (!text.empty() && row == 0) {
        finish(fms_.directTo(text));
        return;
    }
    const std::size_t index = fms_.toIndex() + subpage_ * kLegsPerPage + row;
    if (index < fms_.legs().size()) {
        const std::string ident = fms_.legs()[index].fix.ident;
        finish(fms_.directTo(ident));
    }
}

void Cdu::selectDepArr(bool right, std::size_t row) {
    if (row == 5) {
        if (fms_.modified() && !right) fms_.cancel();
        return;
    }
    const auto& airport = right ? fms_.destination() : fms_.origin();
    if (!airport) return;
    const auto runways = fms_.database().runways(airport->ident);
    const std::size_t index = subpage_ * kLegsPerPage + row;
    if (index >= runways.size()) return;
    const Runway& runway = runways[index];
    finish(right ? fms_.addVisualApproach(runway.threshold, runway.true_course_deg)
                 : fms_.setDepartureRunway(runway.threshold.ident));
}

void Cdu::selectPerf(bool right, std::size_t row) {
    if (row == 5) {
        show(right ? Page::kLegs : Page::kIndex);
        return;
    }
    PerformanceData& p = fms_.performance;
    const std::string text = take();
    double value = 0.0;
    bool ok = parseNumber(text, value) && value >= 0.0 && value < 20000.0;
    if (right) {
        if (row != 0) return;
        ok = parseAltitude(text, value);
        if (ok) p.cruise_alt_ft = value;
    } else if (row == 0 && ok) {
        p.bow_lb = value;
    } else if (row == 1 && ok) {
        p.passengers_lb = value;
    } else if (row == 2 && ok) {
        p.cargo_lb = value;
    } else if (row == 3 && ok) {
        p.reserve_lb = value;
    }
    finish(ok ? "" : "INVALID ENTRY");
}

void Cdu::selectIndex(bool right, std::size_t row) {
    if (right) {
        if (row == 0) show(Page::kHold);
        if (row == 1) show(Page::kProgress);
        return;
    }
    if (row == 0) show(Page::kStatus);
    if (row == 1) show(Page::kPosInit);
    if (row == 2) show(Page::kTune);
    if (row == 3) show(Page::kPerfInit);
}

void Cdu::selectTune(bool right, std::size_t row) {
    AvionicsState& av = state_.av;
    const std::string text = take();
    const std::size_t i = right ? 1 : 0;
    const auto swap = [](RadioState& r) { std::swap(r.active_mhz, r.standby_mhz); };
    bool ok = true;
    if (row == 0) {
        text.empty() ? swap(av.com[i])
                     : static_cast<void>(ok = tune(av.com[i], text, 118.0, 136.992));
    } else if (row == 1) {
        text.empty() ? swap(av.nav[i])
                     : static_cast<void>(ok = tune(av.nav[i], text, 108.0, 117.95));
    } else if (row == 2 && !right) {
        ok = text.size() == 4 && text.find_first_not_of("01234567") == std::string::npos;
        if (ok) av.xpdr.code = std::atoi(text.c_str());
    } else if (row == 2) {
        ok = tune(av.adf, text, 190.0, 1799.5);
    } else if (row == 3 && !right) {
        av.xpdr.mode = (av.xpdr.mode + 1) % 3;
    } else if (row == 3) {
        ok = tune(av.com[2], text, 118.0, 136.992);
    } else if (row == 4 && !right) {
        av.xpdr.selected = 1 - av.xpdr.selected;
    }
    finish(ok ? "" : "INVALID ENTRY");
}

void Cdu::selectHold(bool right, std::size_t row) {
    if (row == 5) {
        if (right) {
            fms_.exitHold();
        } else if (fms_.modified()) {
            fms_.cancel();
        }
        return;
    }
    const std::size_t index = fms_.toIndex() + subpage_ * kLegsPerPage + row;
    if (right || index >= fms_.legs().size() || index == 0) return;
    // Default pattern: inbound on the course to the fix, right turns, one minute legs.
    const Fix& from = fms_.legs()[index - 1].fix;
    const Fix& to = fms_.legs()[index].fix;
    Hold hold;
    hold.inbound_true_deg =
        wrap360(bearingDeg(to.lat_deg, to.lon_deg, from.lat_deg, from.lon_deg) + 180.0);
    const std::string text = take();
    if (text == "L") hold.right_turns = false;
    finish(fms_.setHold(index, hold));
}

// --- Pages -------------------------------------------------------------------------------------

Cdu::Screen Cdu::render() const {
    Screen s;
    s.fill(std::string(kColumns, ' '));
    if (!powered()) return s;
    switch (page_) {
        case Page::kStatus:
            drawStatus(s);
            break;
        case Page::kPosInit:
            drawPosInit(s);
            break;
        case Page::kFpln:
            drawFpln(s);
            break;
        case Page::kLegs:
            drawLegs(s);
            break;
        case Page::kDirect:
            drawDirect(s);
            break;
        case Page::kDepArr:
            drawDepArr(s);
            break;
        case Page::kPerfInit:
            drawPerf(s);
            break;
        case Page::kIndex:
            drawIndex(s);
            break;
        case Page::kTune:
            drawTune(s);
            break;
        case Page::kProgress:
            drawProgress(s);
            break;
        case Page::kHold:
            drawHold(s);
            break;
        case Page::kMessage:
            drawMessage(s);
            break;
    }
    put(s, kRows - 1, "[" + scratch_, "]");
    return s;
}

void Cdu::drawStatus(Screen& s) const {
    put(s, 0, "         STATUS");
    put(s, label(0), "NAV DATA");
    put(s, data(0), "WORLD");
    put(s, label(1), "ACTIVE DATA BASE");
    put(s, data(1), "SIMULATOR");
    put(s, label(2), "UTC");
    put(s, data(2), format("%05.2f", state_.fms.utc_hours));
    put(s, data(5), "<INDEX", "POS INIT>");
}

void Cdu::drawPosInit(Screen& s) const {
    const bool gps = state_.av.gps_ok[0] || state_.av.gps_ok[1];
    put(s, 0, "        POS INIT");
    put(s, label(0), "FMS POS");
    put(s, data(0), latLon(fms_.latitude(), fms_.longitude()));
    put(s, label(1), "AIRPORT");
    put(s, data(1), fms_.origin() ? fms_.origin()->ident : "----");
    put(s, label(3), {}, "SET POS TO GNSS");
    put(s, data(3), {}, gps ? latLon(state_.fms.gps_lat_deg, state_.fms.gps_lon_deg) + ">" : "");
    put(s, label(4), {}, "SET POS");
    put(s, data(4), {},
        fms_.initialized() ? latLon(fms_.latitude(), fms_.longitude()) : "[][][][] [][][][]");
    put(s, data(5), "<INDEX", "FPLN>");
}

void Cdu::drawFpln(Screen& s) const {
    const auto& legs = fms_.legs();
    put(s, 0, planTitle("FPLN"), std::to_string(subpage_ + 1));
    std::size_t key = 0;
    std::size_t line = subpage_ == 0 ? 0 : 3 + (subpage_ - 1) * kLegsPerPage;
    if (subpage_ == 0) {
        put(s, label(0), "ORIGIN", "DEST");
        put(s, data(0), fms_.origin() ? fms_.origin()->ident : "[][][][]",
            fms_.destination() ? fms_.destination()->ident : "[][][][]");
        put(s, label(1), "ROUTE", "ALTN");
        put(s, data(1), "----------", "----");
        put(s, label(2), "VIA", "TO");
        key = 2;
    }
    for (; key < kLegsPerPage; ++key, ++line) {
        if (line + 1 > legs.size()) break;
        const bool empty = line + 1 == legs.size();
        const std::string to = empty ? "-----" : legs[line + 1].fix.ident;
        put(s, data(key),
            empty                          ? ""
            : legs[line + 1].discontinuity ? "DISCONTINUITY"
                                           : "DIRECT",
            to);
    }
    const bool airborne = !state_.gear.on_ground;
    std::string right = "PERF INIT>";
    if (airborne && subpage_ == 0) {
        const double nm = fms_.offsetNm();
        right = nm == 0.0
                    ? "OFFSET --.-"
                    : "OFFSET " + std::string(nm < 0 ? "L" : "R") + format("%.1f", std::abs(nm));
    }
    put(s, data(5), fms_.modified() ? "<CANCEL MOD" : "<INDEX", right);
}

void Cdu::drawLegs(Screen& s) const {
    const auto& legs = fms_.legs();
    put(s, 0, planTitle("LEGS"), std::to_string(subpage_ + 1));
    for (std::size_t key = 0; key < kLegsPerPage; ++key) {
        const std::size_t i = firstLeg() + subpage_ * kLegsPerPage + key;
        if (i >= legs.size()) break;
        const Leg& leg = legs[i];
        if (i > 0 && key > 0) {
            const Fix& a = legs[i - 1].fix;
            const Fix& b = leg.fix;
            put(s, label(key),
                leg.discontinuity
                    ? "- DISCONTINUITY -"
                    : format("%03.0f T", bearingDeg(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg)) +
                          format(" %.1fNM",
                                 distanceNm(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg)));
        }
        std::string right = leg.altitude ? altitudeText(*leg.altitude) : "-----";
        if (leg.path_angle_deg) right = format("%.2f/", *leg.path_angle_deg) + right;
        put(s, data(key), leg.fix.ident + (leg.flyover ? "@" : "") + (leg.hold ? " HOLD" : ""),
            right);
    }
    put(s, data(5), fms_.modified() ? "<CANCEL MOD" : "<INDEX", "PROGRESS>");
}

void Cdu::drawDirect(Screen& s) const {
    const auto& legs = fms_.legs();
    put(s, 0, planTitle("DIRECT-TO"), std::to_string(subpage_ + 1));
    for (std::size_t key = 0; key < kLegsPerPage; ++key) {
        const std::size_t i = fms_.toIndex() + subpage_ * kLegsPerPage + key;
        if (i >= legs.size()) break;
        put(s, data(key), "<" + legs[i].fix.ident);
    }
    if (fms_.modified()) put(s, data(5), "<CANCEL MOD");
}

void Cdu::drawDepArr(Screen& s) const {
    const auto name = [](const std::optional<Fix>& f) {
        return f ? f->ident : std::string("----");
    };
    put(s, 0, name(fms_.origin()) + " DEP", name(fms_.destination()) + " ARR");
    put(s, label(0), "RUNWAYS", "VISUAL APPR");
    const auto list = [&](const std::optional<Fix>& airport) {
        return airport ? fms_.database().runways(airport->ident) : std::vector<Runway>();
    };
    const auto departures = list(fms_.origin());
    const auto arrivals = list(fms_.destination());
    for (std::size_t key = 0; key < kLegsPerPage; ++key) {
        const std::size_t i = subpage_ * kLegsPerPage + key;
        put(s, data(key), i < departures.size() ? departures[i].threshold.ident : "",
            i < arrivals.size() ? arrivals[i].threshold.ident : "");
    }
    if (fms_.modified()) put(s, data(5), "<CANCEL MOD");
}

void Cdu::drawPerf(Screen& s) const {
    const PerformanceData& p = fms_.performance;
    const double zero_fuel = p.bow_lb + p.passengers_lb + p.cargo_lb;
    put(s, 0, planTitle("PERF INIT"));
    put(s, label(0), "BOW", "CRZ ALT");
    put(s, data(0), format("%.0f LB", p.bow_lb),
        p.cruise_alt_ft > 0.0 ? altitudeText({AltitudeConstraint::Kind::kAt, p.cruise_alt_ft})
                              : "[][][][][]");
    put(s, label(1), "PASS/WT");
    put(s, data(1), format("%.0f LB", p.passengers_lb));
    put(s, label(2), "CARGO", "= ZFW");
    put(s, data(2), format("%.0f LB", p.cargo_lb), format("%.0f LB", zero_fuel));
    put(s, label(3), "RESERVES", "SENSED FUEL");
    put(s, data(3), format("%.0f LB", p.reserve_lb), format("%.0f LB", fuelLb()));
    put(s, label(4), {}, "= GWT");
    put(s, data(4), {}, format("%.0f LB", zero_fuel + fuelLb()));
    put(s, data(5), "<INDEX", "LEGS>");
}

void Cdu::drawIndex(Screen& s) const {
    put(s, 0, "         INDEX");
    put(s, data(0), "<STATUS", "HOLD>");
    put(s, data(1), "<POS INIT", "PROG>");
    put(s, data(2), "<TUNE");
    put(s, data(3), "<PERF INIT");
}

void Cdu::drawTune(Screen& s) const {
    const AvionicsState& av = state_.av;
    const std::array<std::string, 3> modes{"STBY", "ON", "ALT"};
    put(s, 0, "          TUNE");
    put(s, label(0), "COM 1", "COM 2");
    put(s, data(0), format("%.3f", av.com[0].active_mhz), format("%.3f", av.com[1].active_mhz));
    put(s, label(1), "NAV 1", "NAV 2");
    put(s, data(1), format("%.2f", av.nav[0].active_mhz), format("%.2f", av.nav[1].active_mhz));
    put(s, label(2), "ATC " + std::to_string(av.xpdr.selected + 1), "ADF");
    put(s, data(2), format("%04.0f", av.xpdr.code), format("%.1f", av.adf.active_mhz));
    put(s, label(3), "ATC MODE", "COM 3");
    put(s, data(3), modes[static_cast<std::size_t>(std::clamp(av.xpdr.mode, 0, 2))],
        format("%.3f", av.com[2].active_mhz));
    put(s, label(4), "ATC SELECT");
    put(s, data(4), "XPDR " + std::to_string(av.xpdr.selected + 1));
}

void Cdu::drawProgress(Screen& s) const {
    const FmsState& f = state_.fms;
    const auto row = [&](std::size_t key, const std::string& name, const std::string& value) {
        put(s, label(key), name);
        put(s, data(key), value);
    };
    put(s, 0, "        PROGRESS");
    row(0, "TO      DIST   ETE",
        f.to_ident + format("  %.1f", f.distance_nm) + format("  %.0f MIN", f.ete_min));
    row(1, "DEST    DIST   FUEL",
        (fms_.destination() ? fms_.destination()->ident : "----") +
            format("  %.0f", f.distance_to_dest_nm) + format("  %.0f LB", f.fuel_at_dest_lb));
    row(2, "XTK", format("%.2f NM ", std::abs(f.xtk_nm)) + (f.xtk_nm < 0.0 ? "L" : "R"));
    row(3, "RNP / EPU", format("%.2f / ", f.rnp_nm) + format("%.2f NM", f.epu_nm));
    row(4, "TOP OF DESCENT",
        f.top_of_descent_nm > 0.0 ? format("%.1f NM", f.top_of_descent_nm) : "---");
    row(5, "NAVIGATION", state_.av.gps_ok[0] || state_.av.gps_ok[1] ? "GNSS" : "DME/DME");
}

void Cdu::drawHold(Screen& s) const {
    const auto& legs = fms_.legs();
    put(s, 0, planTitle("HOLD AT"), std::to_string(subpage_ + 1));
    for (std::size_t key = 0; key < kLegsPerPage; ++key) {
        const std::size_t i = fms_.toIndex() + subpage_ * kLegsPerPage + key;
        if (i >= legs.size()) break;
        const auto& hold = legs[i].hold;
        put(s, data(key), "<" + legs[i].fix.ident,
            hold ? format("INBD %03.0fT ", hold->inbound_true_deg) + (hold->right_turns ? "R" : "L")
                 : "");
    }
    put(s, data(5), fms_.modified() ? "<CANCEL MOD" : "", "EXIT HOLD>");
}

void Cdu::drawMessage(Screen& s) const {
    put(s, 0, "        MESSAGES");
    put(s, data(0), state_.fms.message.empty() ? "NO MESSAGES" : state_.fms.message);
}

}  // namespace cj4
