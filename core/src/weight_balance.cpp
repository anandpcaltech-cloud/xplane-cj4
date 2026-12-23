#include "cj4/weight_balance.h"

#include "cj4/math.h"

namespace cj4 {
namespace {

constexpr double kEmptyCgIn = 322.98;  // PTM 19 worked example
constexpr double kCrewArmIn = 131.0;
constexpr double kNoseBaggageArmIn = 76.1;
constexpr double kTailBaggageArmIn = 431.7;
constexpr double kCabinetArmIn = 168.6;

// Seats in control order: 3 to 8, side-facing seat, belted lavatory seat, and an optional ninth
// position treated as a second side-facing seat.
constexpr std::array<double, kPassengerSeats> kSeatArmIn{227.0, 227.0, 267.6, 267.6, 313.2,
                                                         313.2, 189.3, 345.3, 189.3};

// Two points of the MAC scale: 14.5 percent and 28 percent
constexpr double kMacLowIn = 306.65;
constexpr double kMacLowPercent = 14.5;
constexpr double kMacHighIn = 317.89;
constexpr double kMacHighPercent = 28.0;

}  // namespace

double fuelArmIn(double fuel_lb) {
    static const Table<14> kArm{{250.0, 500.0, 750.0, 1000.0, 1500.0, 2000.0, 2500.0, 3000.0,
                                 3500.0, 4000.0, 4500.0, 5000.0, 5500.0, 5810.0},
                                {307.76, 304.80, 303.93, 304.06, 304.98, 306.25, 307.59, 308.98,
                                 310.44, 312.09, 313.86, 315.81, 317.97, 319.37}};
    return kArm(fuel_lb);
}

double forwardCgLimitIn(double weight_lb) {
    static const Table<7> kLimit{{9500.0, 10500.0, 13250.0, 14500.0, 15250.0, 16250.0, 17230.0},
                                 {312.06, 306.65, 306.65, 307.31, 307.98, 309.23, 311.02}};
    return kLimit(weight_lb);
}

double aftCgLimitIn(double weight_lb) {
    static const Table<6> kLimit{{9500.0, 12150.0, 13000.0, 14500.0, 15750.0, 17230.0},
                                 {317.06, 317.06, 316.23, 316.23, 317.89, 317.89}};
    return kLimit(weight_lb);
}

double cgPercentMac(double cg_in) {
    return kMacLowPercent +
           (cg_in - kMacLowIn) / (kMacHighIn - kMacLowIn) * (kMacHighPercent - kMacLowPercent);
}

void updateWeightBalance(const Context& c, WeightState& s) {
    const LoadingControls& load = c.ctl.load;
    double payload = 0.0;
    double moment = s.empty_lb * kEmptyCgIn;
    const auto add = [&](double pounds, double arm) {
        payload += pounds;
        moment += pounds * arm;
    };
    add(load.pilot_lb + load.copilot_lb, kCrewArmIn);
    for (std::size_t i = 0; i < kSeatArmIn.size(); ++i) add(load.passengers_lb[i], kSeatArmIn[i]);
    add(load.nose_baggage_lb, kNoseBaggageArmIn);
    add(load.cabin_cabinets_lb, kCabinetArmIn);
    add(load.tail_baggage_lb, kTailBaggageArmIn);

    s.payload_lb = payload;
    s.fuel_lb = c.st.fuel.tank_lb[0] + c.st.fuel.tank_lb[1];
    const double zero_fuel = s.empty_lb + payload;
    s.ramp_lb = zero_fuel + s.fuel_lb;
    s.cg_in = (moment + s.fuel_lb * fuelArmIn(s.fuel_lb)) / s.ramp_lb;
    s.cg_mac = cgPercentMac(s.cg_in);
    s.forward_limit_in = forwardCgLimitIn(s.ramp_lb);
    s.aft_limit_in = aftCgLimitIn(s.ramp_lb);
    s.over_ramp = s.ramp_lb > kMaxRampLb;
    s.over_takeoff = s.ramp_lb > kMaxTakeoffLb;
    s.over_landing = s.ramp_lb > kMaxLandingLb;
    s.over_zero_fuel = zero_fuel > kMaxZeroFuelLb;
    s.cg_out = s.cg_in < s.forward_limit_in || s.cg_in > s.aft_limit_in;
}

}  // namespace cj4
