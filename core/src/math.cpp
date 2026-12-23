#include "cj4/math.h"

namespace cj4 {
namespace {
constexpr double kSeaLevelPsi = 14.6959;
constexpr double kTropopauseFt = 36089.24;
constexpr double kTropopauseRatio = 0.2233609;
constexpr double kStratosphereScaleFt = 20805.8;
constexpr double kLapsePerFt = 6.8755856e-6;
constexpr double kPressureExponent = 5.2558797;
}  // namespace

double pressurePsiAtAltitude(double feet) {
    if (feet <= kTropopauseFt) {
        return kSeaLevelPsi * std::pow(1.0 - kLapsePerFt * feet, kPressureExponent);
    }
    return kSeaLevelPsi * kTropopauseRatio *
           std::exp(-(feet - kTropopauseFt) / kStratosphereScaleFt);
}

double altitudeAtPressurePsi(double psi) {
    const double ratio = std::max(psi, 0.01) / kSeaLevelPsi;
    if (ratio >= kTropopauseRatio) {
        return (1.0 - std::pow(ratio, 1.0 / kPressureExponent)) / kLapsePerFt;
    }
    return kTropopauseFt - kStratosphereScaleFt * std::log(ratio / kTropopauseRatio);
}

double isaTempC(double feet) {
    constexpr double kCelsiusPerFt = 0.0019812;
    return feet >= kTropopauseFt ? -56.5 : 15.0 - kCelsiusPerFt * feet;
}

}  // namespace cj4
