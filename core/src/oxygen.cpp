#include <algorithm>

#include "cj4/cabin_systems.h"

namespace cj4 {
namespace {
constexpr double kBottleLitres = 1416.0;  // PTM 17-1: 50 cubic feet
constexpr double kLowPsi = 330.0;         // PTM 17-5
constexpr double kMaskDropFt = 14800.0;   // PTM 17-5
constexpr double kFullPsi = 1800.0;       // EST
constexpr double kPassengerLpm = 3.0;     // EST, continuous flow
constexpr double kCrewDemandLpm = 12.0;   // EST, breathing rate at 100%
constexpr double kLeakLpm = 200.0;        // EST
}  // namespace

OxygenSystem::OxygenSystem(Breakers& cb)
    : control_(cb.claim("OXY_CTL")), indication_(cb.claim("OXY_IND")) {}

double OxygenSystem::usefulConsciousnessSeconds(double cabin_alt_ft) {
    // Commonly published figures for a person at rest.
    static const Table<8> kSeconds(
        {12000.0, 18000.0, 22000.0, 25000.0, 30000.0, 35000.0, 40000.0, 45000.0},
        {36000.0, 1500.0, 420.0, 240.0, 75.0, 45.0, 18.0, 12.0});
    return kSeconds(cabin_alt_ft);
}

void OxygenSystem::update(double dt, const Context& c, OxygenState& s) {
    const double cabin_ft = c.st.press.cabin_alt_ft;
    const bool supply = !c.ctl.oxy.supply_cutoff && s.litres > 1.0;
    const bool powered = c.cb.use(control_);

    const bool automatic = c.ctl.oxy.knob == kOxyNorm && powered && cabin_ft > kMaskDropFt;
    const bool manual = c.ctl.oxy.knob == kOxyDropMask;
    if (supply && (automatic || manual)) s.masks_dropped = true;
    s.passengers_supplied = s.masks_dropped && supply && c.ctl.oxy.knob != kOxyCrewOnly;

    int passengers = 0;
    for (const SeatControls& seat : c.ctl.cabin.seats) passengers += seat.occupied ? 1 : 0;
    double flow = s.passengers_supplied ? kPassengerLpm * passengers : 0.0;
    for (const int i : kSides) {
        const int mask = c.ctl.oxy.crew_mask[i];
        s.crew_supplied[i] = mask != kMaskStowed && supply;
        if (!s.crew_supplied[i]) continue;
        // Diluter demand meters more oxygen as the cabin climbs, reaching 100% near 30,000 ft.
        const double dilution =
            mask == kMaskNormal ? 0.15 + 0.85 * clamp01(cabin_ft / 30000.0) : 1.0;
        flow += kCrewDemandLpm * dilution * (mask == kMaskEmergency ? 1.6 : 1.0);
    }
    if (c.flt[Fault::OxygenLeak]) flow += kLeakLpm;
    s.flow_lpm = flow;
    s.litres = std::max(0.0, s.litres - flow * dt / 60.0);
    s.bottle_psi = s.litres / kBottleLitres * kFullPsi;
    s.pressure_low = c.cb.use(indication_) && s.bottle_psi < kLowPsi;

    const double time_left = usefulConsciousnessSeconds(cabin_ft);
    const bool protected_crew = s.crew_supplied[kLeft];
    const double change = protected_crew || cabin_ft < 12000.0 ? -dt / 40.0 : dt / time_left;
    s.crew_impairment = clamp01(s.crew_impairment + change);
}

}  // namespace cj4
