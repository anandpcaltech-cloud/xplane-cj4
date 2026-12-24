// Weight and center of gravity (PTM chapter 19).
#pragma once

#include "cj4/context.h"

namespace cj4 {

inline constexpr double kMaxRampLb = 17230.0;
inline constexpr double kMaxTakeoffLb = 17110.0;
inline constexpr double kMaxLandingLb = 15660.0;
inline constexpr double kMaxZeroFuelLb = 12500.0;

void updateWeightBalance(const Context& c, WeightState& s);
/// Center of gravity limits in inches of fuselage station for a weight.
double forwardCgLimitIn(double weight_lb);
double aftCgLimitIn(double weight_lb);
/// Arm of the fuel load for a total quantity.
double fuelArmIn(double fuel_lb);
double cgPercentMac(double cg_in);

}  // namespace cj4
