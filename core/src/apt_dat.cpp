#include "cj4/apt_dat.h"

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace cj4 {
namespace {

constexpr double kFeetPerNm = 6076.12;
// Fields of a land runway row (code 100): eight describing the surface, then nine for each end.
constexpr std::size_t kFirstEnd = 8;
constexpr std::size_t kFieldsPerEnd = 9;

struct Airport {
    std::string ident;
    double elevation_ft = 0.0;
};

struct RunwayEnd {
    std::string name;
    double lat = 0.0;
    double lon = 0.0;
};

std::vector<std::string> fields(const std::string& line) {
    std::istringstream row(line);
    std::vector<std::string> cells;
    for (std::string cell; row >> cell;) cells.push_back(cell);
    return cells;
}

RunwayEnd parseEnd(const std::vector<std::string>& cells, std::size_t first) {
    RunwayEnd end{cells.at(first), std::stod(cells.at(first + 1)), std::stod(cells.at(first + 2))};
    if (!(std::abs(end.lat) <= 90.0 && std::abs(end.lon) <= 180.0)) {
        throw std::invalid_argument("position out of range");
    }
    return end;
}

Runway makeRunway(const Airport& airport, const RunwayEnd& here, const RunwayEnd& far) {
    Runway r;
    r.threshold.ident = "RW" + here.name;
    r.threshold.lat_deg = here.lat;
    r.threshold.lon_deg = here.lon;
    r.threshold.elevation_ft = airport.elevation_ft;
    r.true_course_deg = bearingDeg(here.lat, here.lon, far.lat, far.lon);
    r.length_ft = distanceNm(here.lat, here.lon, far.lat, far.lon) * kFeetPerNm;
    return r;
}

}  // namespace

std::size_t readRunways(std::istream& file, StaticNavDatabase& out,
                        const std::atomic<bool>& cancel) {
    std::size_t count = 0;
    Airport airport;
    for (std::string line; !cancel && std::getline(file, line);) {
        // Only two kinds of row matter in a file of several million lines.
        const bool header = line.rfind("1 ", 0) == 0;
        const bool runway = line.rfind("100 ", 0) == 0;
        if (line.rfind("16 ", 0) == 0 || line.rfind("17 ", 0) == 0) airport.ident.clear();
        if (!header && !runway) continue;
        const auto cells = fields(line);
        try {
            if (header) {
                airport.ident.clear();
                airport.elevation_ft = std::stod(cells.at(1));
                airport.ident = cells.at(4);
            } else if (!airport.ident.empty()) {
                const RunwayEnd a = parseEnd(cells, kFirstEnd);
                const RunwayEnd b = parseEnd(cells, kFirstEnd + kFieldsPerEnd);
                out.addRunway(airport.ident, makeRunway(airport, a, b));
                out.addRunway(airport.ident, makeRunway(airport, b, a));
                count += 2;
            }
        } catch (const std::logic_error&) {
            // std::invalid_argument and std::out_of_range: skip a malformed row.
        }
    }
    return count;
}

}  // namespace cj4
