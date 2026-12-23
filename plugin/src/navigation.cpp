#include "navigation.h"

#include <array>
#include <exception>
#include <fstream>
#include <utility>

#include "XPLMNavigation.h"
#include "cj4/apt_dat.h"
#include "log.h"

namespace cj4::plugin {
namespace {

constexpr int kUsefulTypes = xplm_Nav_Airport | xplm_Nav_NDB | xplm_Nav_VOR | xplm_Nav_Fix;
constexpr double kFeetPerMetre = 3.28084;

}  // namespace

SimNavDatabase::~SimNavDatabase() {
    cancel_ = true;
    if (loader_.joinable()) loader_.join();
}

void SimNavDatabase::loadFixes() {
    std::size_t count = 0;
    for (XPLMNavRef ref = XPLMGetFirstNavAid(); ref != XPLM_NAV_NOT_FOUND;
         ref = XPLMGetNextNavAid(ref)) {
        XPLMNavType type = xplm_Nav_Unknown;
        float lat = 0.0F;
        float lon = 0.0F;
        float height = 0.0F;
        std::array<char, 256> ident{};  // the interface gives no length, so leave ample room
        XPLMGetNavAidInfo(ref, &type, &lat, &lon, &height, nullptr, nullptr, ident.data(), nullptr,
                          nullptr);
        if ((type & kUsefulTypes) == 0 || ident[0] == '\0') continue;
        ident.back() = '\0';
        const bool airport = type == xplm_Nav_Airport;
        fixes_.add({ident.data(), lat, lon, airport, height * kFeetPerMetre});
        ++count;
    }
    log(std::to_string(count) + " fixes loaded");
}

void SimNavDatabase::loadRunways(std::vector<std::string> paths) {
    loader_ = std::thread([this, paths = std::move(paths)] {
        try {
            for (const std::string& path : paths) {
                std::ifstream file(path);
                if (!file) continue;
                readRunways(file, runways_, cancel_);
                runways_ready_ = true;
                return;
            }
        } catch (const std::exception&) {
            // Out of memory or a read error: carry on without runways. The simulator's log may
            // only be written from its own thread, and an empty DEP/ARR page tells the pilot.
        }
    });
}

std::vector<Runway> SimNavDatabase::runways(std::string_view airport) const {
    return runways_ready_ ? runways_.runways(airport) : std::vector<Runway>();
}

}  // namespace cj4::plugin
