#include "cj4/fuel.h"

#include <algorithm>

namespace cj4 {
namespace {

constexpr double kLowLevelLb = 200.0;     // PTM table 5-1; the text of 5-8 says 240
constexpr double kLowPressurePsi = 4.65;  // PTM table 5-1
constexpr double kStarterCutoutN2 = 45.0;
constexpr double kAnnunciatorDelay = 30.0;  // PTM 5-8

constexpr double kHopperLb = 60.0;             // EST
constexpr double kEjectorPsi = 14.0;           // EST
constexpr double kBoostPsi = 25.0;             // EST
constexpr double kSuctionPsi = 3.0;            // EST, engine pump drawing by itself
constexpr double kSuctionCeilingFt = 20000.0;  // EST
constexpr double kScavengeLbPerSec = 1.2;      // EST
constexpr double kGravityMinLb = 350.0;        // EST, level at which gravity still fills the hopper
constexpr double kTransferLbPerMin = 30.0;     // EST
constexpr double kValveSeconds = 1.0;          // EST
constexpr double kLeakLbPerSec = 0.6;          // EST
constexpr double kRefuelLbPerMin = 402.0;      // PTM 1-9: 120 gpm for both wings at 55 psi
constexpr double kFuelTempTauSeconds = 2700.0;  // EST

}  // namespace

FuelSystem::FuelSystem(Breakers& cb)
    : boost_{cb.claim("BOOST_L"), cb.claim("BOOST_R")},
      firewall_{cb.claim("FUEL_FW_L"), cb.claim("FUEL_FW_R")},
      quantity_{cb.claim("FUEL_QTY_L"), cb.claim("FUEL_QTY_R")},
      transfer_(cb.claim("FUEL_XFER")),
      low_fuel_(cb.claim("LOW_FUEL")) {}

void FuelSystem::update(double dt, const Context& c, FuelState& s) {
    for (const int i : kSides) updatePumps(dt, c, s, i);
    updateTransfer(dt, c, s);
    for (const int i : kSides) {
        updateRefuelling(dt, c, s, i);
        updateTank(dt, c, s, i);
        updateIndications(dt, c, s, i);
    }
}

void FuelSystem::updatePumps(double dt, const Context& c, FuelState& s, int side) {
    const EngineState& eng = c.st.eng[side];
    const bool has_fuel = s.hopper_lb[side] > 0.5;
    const bool ejector =
        eng.running && eng.n2 > kStarterCutoutN2 && has_fuel && !c.flt.side(Fault::EjectorL, side);
    const double ejector_psi = ejector ? kEjectorPsi : 0.0;

    // The pressure switch latches the pump on until the ejector can hold pressure by itself.
    if (eng.running && s.pressure_low[side] && !c.st.elec.start_relay[side]) {
        low_pressure_latch_[side] = true;
    }
    if (ejector_psi > kLowPressurePsi || eng.secured) low_pressure_latch_[side] = false;

    const int transfer_from = c.ctl.fuel.transfer == kTransferFromLeft    ? kLeft
                              : c.ctl.fuel.transfer == kTransferFromRight ? kRight
                                                                          : -1;
    const bool starting = c.st.elec.start_relay[side] && c.ctl.eng.run[side];
    const bool wanted = c.ctl.fuel.boost_manual[side] || starting || transfer_from == side ||
                        low_pressure_latch_[side];
    s.boost_on[side] = wanted && c.cb.use(boost_[side]) && !c.flt.side(Fault::BoostPumpL, side);
    s.boost_auto_low_pressure[side] = low_pressure_latch_[side] && s.boost_on[side];

    const double suction =
        eng.n2 > 10.0 && c.env.pressure_alt_ft < kSuctionCeilingFt ? kSuctionPsi : 0.0;
    const double boost_psi = s.boost_on[side] ? kBoostPsi : 0.0;
    const double source = has_fuel ? std::max({ejector_psi, boost_psi, suction}) : 0.0;
    s.pressure_psi[side] = lag(s.pressure_psi[side], source * s.firewall_valve[side], 0.3, dt);
    s.pressure_low[side] = s.pressure_psi[side] < kLowPressurePsi;

    const bool shut = c.st.fire.shutoff_commanded[side];
    const double target = shut ? 0.0 : 1.0;
    if (s.firewall_valve[side] != target && c.cb.use(firewall_[side])) {
        s.firewall_valve[side] = approach(s.firewall_valve[side], target, 1.0 / kValveSeconds, dt);
    }
}

void FuelSystem::updateTank(double dt, const Context& c, FuelState& s, int side) {
    const double burn = c.st.eng[side].fuel_flow_pph / 3600.0 * dt;
    const double leak = c.flt.side(Fault::FuelLeakL, side) ? kLeakLbPerSec * dt : 0.0;
    s.hopper_lb[side] = std::max(0.0, s.hopper_lb[side] - burn);
    s.tank_lb[side] = std::max(0.0, s.tank_lb[side] - burn - leak);

    // Scavenge ejectors need motive flow; otherwise only gravity fills the hopper.
    const double available = std::max(0.0, s.tank_lb[side] - s.hopper_lb[side]);
    const bool motive = s.pressure_psi[side] > kLowPressurePsi;
    const bool gravity = s.tank_lb[side] > kGravityMinLb && c.env.load_factor > 0.1;
    if (motive || gravity) {
        const double fill =
            std::min({available, kHopperLb - s.hopper_lb[side], kScavengeLbPerSec * dt});
        s.hopper_lb[side] += std::max(0.0, fill);
    }
    s.hopper_lb[side] = std::min(s.hopper_lb[side], s.tank_lb[side]);

    const double total_air_c = c.env.oat_c + ramRiseC(c.env.tas_kt);
    s.temp_c[side] = lag(s.temp_c[side], total_air_c, kFuelTempTauSeconds, dt);
}

void FuelSystem::updateTransfer(double dt, const Context& c, FuelState& s) {
    const bool selected = c.ctl.fuel.transfer != kTransferOff;
    const bool powered = selected && c.cb.use(transfer_);
    const bool open = powered || c.flt[Fault::FuelTransferStuckOpen];
    s.transfer_valve = approach(s.transfer_valve, open ? 1.0 : 0.0, 2.0, dt);

    // Flow goes from the side whose boost pump runs to the other one, through an orifice.
    const double drive = (s.boost_on[kLeft] ? 1.0 : 0.0) - (s.boost_on[kRight] ? 1.0 : 0.0);
    s.transfer_lb_min = drive * s.transfer_valve * kTransferLbPerMin;
    const int from = s.transfer_lb_min >= 0.0 ? kLeft : kRight;
    const int to = 1 - from;
    const double moved = std::min({std::abs(s.transfer_lb_min) / 60.0 * dt, s.hopper_lb[from],
                                   kTankCapacityLb - s.tank_lb[to]});
    s.tank_lb[from] -= moved;
    s.hopper_lb[from] -= moved;
    s.tank_lb[to] += moved;
}

void FuelSystem::updateRefuelling(double dt, const Context& c, FuelState& s, int side) {
    const FuelControls& ctl = c.ctl.fuel;
    const double psi = ctl.refuel_pressure_psi;
    s.refuel_lb_min[side] = 0.0;
    // The high-level pilot valve closes the refuel valve at full, or while precheck is raised.
    const bool refuel = ctl.refuel_connected && psi >= 10.0 && psi <= 55.0;
    s.refuel_valve_open[side] = refuel && !ctl.precheck[side] && s.tank_lb[side] < kTankCapacityLb;
    if (s.refuel_valve_open[side]) s.refuel_lb_min[side] = kRefuelLbPerMin * psi / 55.0;
    if (ctl.defuel_connected && ctl.precheck[side] && s.tank_lb[side] > 0.0) {
        s.refuel_lb_min[side] = -0.5 * kRefuelLbPerMin;
    }
    s.tank_lb[side] =
        std::clamp(s.tank_lb[side] + s.refuel_lb_min[side] / 60.0 * dt, 0.0, kTankCapacityLb);
}

void FuelSystem::updateIndications(double dt, const Context& c, FuelState& s, int side) {
    s.quantity_valid[side] = c.cb.use(quantity_[side]) && !c.flt.side(Fault::FuelProbesL, side);
    if (s.quantity_valid[side]) {
        s.indicated_lb[side] = lag(s.indicated_lb[side], s.tank_lb[side], 3.0, dt);
    }
    s.low_float[side] = s.tank_lb[side] < kLowLevelLb;
    const bool powered = c.cb.use(low_fuel_, 0.5);
    const bool delayed = low_annunciator_[side].update(s.low_float[side], kAnnunciatorDelay, dt);
    s.low_annunciator[side] = powered && (delayed || c.st.alerts.annunciator_test);
    s.filter_bypass[side] = c.flt.side(Fault::FuelFilterL, side);
}

}  // namespace cj4
