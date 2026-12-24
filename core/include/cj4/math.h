// Small numeric helpers shared by every system model.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace cj4 {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;

inline double clamp01(double v) {
    return std::clamp(v, 0.0, 1.0);
}

/// First-order lag toward `target` with time constant `tau` seconds. Stable for any dt.
inline double lag(double value, double target, double tau, double dt) {
    return tau <= 0.0 ? target : target + (value - target) * std::exp(-dt / tau);
}

/// Move toward `target` at no more than `rate` units per second.
inline double approach(double value, double target, double rate, double dt) {
    const double step = rate * dt;
    return value < target ? std::min(value + step, target) : std::max(value - step, target);
}

inline double lerp(double a, double b, double t) {
    return a + (b - a) * t;
}

/// Wrap an angle in degrees to [0, 360).
inline double wrap360(double deg) {
    const double w = std::fmod(deg, 360.0);
    return w < 0.0 ? w + 360.0 : w;
}

/// Wrap an angle difference in degrees to (-180, 180].
inline double wrap180(double deg) {
    const double w = wrap360(deg);
    return w > 180.0 ? w - 360.0 : w;
}

/// Piecewise-linear table, clamped at both ends. Breakpoints must be ascending.
template <std::size_t N>
class Table {
  public:
    constexpr Table(std::array<double, N> x, std::array<double, N> y) : x_(x), y_(y) {}

    double operator()(double x) const {
        if (x <= x_.front()) return y_.front();
        for (std::size_t i = 1; i < N; ++i) {
            if (x <= x_[i]) return lerp(y_[i - 1], y_[i], (x - x_[i - 1]) / (x_[i] - x_[i - 1]));
        }
        return y_.back();
    }

  private:
    std::array<double, N> x_;
    std::array<double, N> y_;
};

/// True once its input has been continuously true for `delay` seconds.
class OnDelay {
  public:
    bool update(bool input, double delay, double dt) {
        elapsed_ = input ? elapsed_ + dt : 0.0;
        return input && elapsed_ >= delay;
    }
    void reset() { elapsed_ = 0.0; }
    double elapsed() const { return elapsed_; }

  private:
    double elapsed_ = 0.0;
};

/// True for the single step on which its input goes from false to true.
class RisingEdge {
  public:
    bool update(bool input) {
        const bool edge = input && !previous_;
        previous_ = input;
        return edge;
    }

  private:
    bool previous_ = false;
};

/// Full ram temperature rise in Celsius at a true airspeed in knots.
inline double ramRiseC(double tas_kt) {
    return 1.317e-4 * tas_kt * tas_kt;
}

/// ISA static pressure (psi) at a pressure altitude in feet; valid to 65,000 ft.
double pressurePsiAtAltitude(double feet);
/// Inverse of pressurePsiAtAltitude.
double altitudeAtPressurePsi(double psi);
/// ISA temperature in Celsius at a pressure altitude in feet.
double isaTempC(double feet);

}  // namespace cj4
