#include "cj4/breakers.h"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace cj4 {
namespace {

constexpr std::array<std::string_view, kBusCount> kBusNames{
    "HOT", "XFEED", "LFEED", "RFEED", "LCONV", "RCONV", "LNC", "RNC", "LEMER", "REMER"};

/// A dead short is limited by wiring resistance. EST.
constexpr double kShortSiemens = 20.0;
/// Seconds to trip at twice the rated current. EST, typical of a thermal aircraft breaker.
constexpr double kTripSecondsAtDoubleRating = 20.0;
constexpr double kCoolingSeconds = 30.0;
constexpr std::size_t kColumns = 9;

Bus parseBus(std::string_view text) {
    const auto it = std::find(kBusNames.begin(), kBusNames.end(), text);
    if (it == kBusNames.end()) throw std::invalid_argument("unknown bus " + std::string(text));
    return static_cast<Bus>(it - kBusNames.begin());
}

std::vector<std::string> splitRow(const std::string& line) {
    std::vector<std::string> cells;
    std::stringstream stream(line);
    for (std::string cell; std::getline(stream, cell, ',');) cells.push_back(cell);
    return cells;
}

Breaker parseRow(const std::vector<std::string>& cells) {
    if (cells.size() != kColumns) {
        throw std::invalid_argument("expected " + std::to_string(kColumns) + " columns");
    }
    Breaker b;
    b.id = cells[0];
    b.label = cells[1];
    b.panel = cells[2];
    b.bus = parseBus(cells[3]);
    b.rating_amps = std::stod(cells[4]);
    b.rating_source = cells[5];
    b.load_amps = std::stod(cells[6]);
    b.monitored = cells[7] == "1";
    b.basis = cells[8];
    if (b.id.empty() || b.rating_amps <= 0.0 || b.load_amps < 0.0) {
        throw std::invalid_argument("id, rating or load is not valid");
    }
    return b;
}

}  // namespace

std::string_view busName(Bus bus) {
    return kBusNames.at(static_cast<std::size_t>(bus));
}

Breakers::Breakers(std::istream& csv) {
    bool header_seen = false;
    int line_number = 0;
    for (std::string line; std::getline(csv, line);) {
        ++line_number;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.front() == '#') continue;
        if (!header_seen) {
            header_seen = true;
            continue;
        }
        try {
            Breaker b = parseRow(splitRow(line));
            const auto same = [&](const Breaker& other) { return other.id == b.id; };
            if (std::any_of(breakers_.begin(), breakers_.end(), same)) {
                throw std::invalid_argument("duplicate id " + b.id);
            }
            breakers_.push_back(std::move(b));
        } catch (const std::exception& error) {
            throw std::runtime_error("breakers.csv line " + std::to_string(line_number) + ": " +
                                     error.what());
        }
    }
    if (breakers_.empty()) throw std::runtime_error("breakers.csv has no breakers");
}

Breakers Breakers::fromFile(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open " + path);
    return Breakers(file);
}

Breaker& Breakers::at(std::string_view id) {
    const auto it = std::find_if(breakers_.begin(), breakers_.end(),
                                 [&](const Breaker& b) { return b.id == id; });
    if (it == breakers_.end()) throw std::out_of_range("no breaker named " + std::string(id));
    return *it;
}

BreakerId Breakers::claim(std::string_view id) {
    Breaker& breaker = at(id);
    breaker.claimed = true;
    return BreakerId{static_cast<int>(&breaker - breakers_.data())};
}

bool Breakers::use(BreakerId id, double fraction) {
    breakers_[static_cast<std::size_t>(id.index)].demand += fraction;
    return powered(id);
}

bool Breakers::powered(BreakerId id) const {
    const Breaker& b = breakers_[static_cast<std::size_t>(id.index)];
    return b.closed != 0 && b.shorted == 0 &&
           bus_volts_[static_cast<std::size_t>(b.bus)] >= kMinEquipmentVolts;
}

std::array<double, kBusCount> Breakers::busLoad() const {
    std::array<double, kBusCount> siemens{};
    for (const Breaker& b : breakers_) {
        if (b.closed == 0) continue;
        siemens[static_cast<std::size_t>(b.bus)] +=
            b.demand * b.load_amps / kNominalVolts + (b.shorted != 0 ? kShortSiemens : 0.0);
    }
    return siemens;
}

void Breakers::step(double dt) {
    for (Breaker& b : breakers_) {
        const double volts = bus_volts_[static_cast<std::size_t>(b.bus)];
        const double siemens =
            b.demand * b.load_amps / kNominalVolts + (b.shorted != 0 ? kShortSiemens : 0.0);
        b.amps = b.closed != 0 ? volts * siemens : 0.0;
        b.demand = 0.0;

        const double overload = b.amps / b.rating_amps;
        // Heating follows I squared above the rating; 3 is (2 squared - 1), the 2x trip point.
        const double heating = std::max(0.0, overload * overload - 1.0) / 3.0;
        b.heat += heating > 0.0 ? heating * dt / kTripSecondsAtDoubleRating
                                : -b.heat * std::min(1.0, dt / kCoolingSeconds);
        if (b.heat >= 1.0) {
            b.closed = 0;
            b.tripped = 1;
            b.heat = 0.0;
        }
        if (b.closed != 0) b.tripped = 0;
    }
}

void Breakers::set(std::string_view id, bool closed) {
    at(id).closed = closed ? 1 : 0;
}

bool Breakers::anyMonitoredOpen() const {
    return std::any_of(breakers_.begin(), breakers_.end(),
                       [](const Breaker& b) { return b.monitored && b.closed == 0; });
}

void Breakers::resetAll() {
    for (Breaker& b : breakers_) {
        b.closed = 1;
        b.tripped = 0;
        b.shorted = 0;
        b.heat = 0.0;
    }
}

}  // namespace cj4
