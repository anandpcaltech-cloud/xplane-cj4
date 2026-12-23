#include "cj4/electrical.h"

#include <algorithm>
#include <cmath>

#include "cj4/network.h"

namespace cj4 {
namespace {

// Sources. Voltages and amp limits are from PTM 2-1 to 2-4; internal resistances are EST.
constexpr double kGenVolts = 29.0;
constexpr double kGenOhms = 0.002;
constexpr double kGenPeakAmps = 500.0;
constexpr double kGenGroundAmps = 240.0;
constexpr double kGenFlightAmps = 300.0;
constexpr double kGenCeilingAmps = 170.0;
constexpr double kStarterCutoutN2 = 45.0;
constexpr double kExtVolts = 28.5;
constexpr double kExtOhms = 0.004;
constexpr double kExtPeakAmps = 1100.0;
constexpr double kTruVolts = 28.0;
constexpr double kTruOhms = 0.004;
constexpr double kTruPeakAmps = 105.0;  // one 3 kVA alternator at 28 V

// Battery
constexpr double kBatteryAmpHours = 44.0;
constexpr double kBatteryOhms = 0.006;             // EST
constexpr double kBatteryChargeSiemens = 33.0;     // EST
constexpr double kBatteryHeatPerAmpSq = 5.0e-8;    // EST, C per second per A^2
constexpr double kBatteryCoolingSeconds = 2400.0;  // EST
const Table<6> kOpenCircuitVolts({0.0, 0.05, 0.1, 0.5, 0.9, 1.0},
                                 {17.0, 22.0, 24.5, 26.0, 26.4, 26.6});

// Starter: resistance plus back EMF, sized for about 1000 A at the first turn and 350 A at cut-out.
constexpr double kStarterOhms = 0.020;
constexpr double kStarterEmfPerN2 = 0.33;
constexpr double kStarterNominalAmps = 1000.0;

constexpr double kRelaySiemens = 1000.0;
constexpr double kLimiterSiemens = 500.0;
constexpr double kLimiterAmps = 225.0;
constexpr double kLimiterSecondsAtDouble = 15.0;  // EST
constexpr double kAlternatorMinN2 = 40.0;         // EST

constexpr std::size_t kGenNode = static_cast<std::size_t>(kBusCount);  // left; right follows

std::size_t node(Bus bus) {
    return static_cast<std::size_t>(bus);
}
std::size_t genNode(int side) {
    return kGenNode + static_cast<std::size_t>(side);
}
Bus feedBus(int side) {
    return side == kLeft ? Bus::kFeedL : Bus::kFeedR;
}

double generatorLimit(bool on_ground, double altitude_ft) {
    if (on_ground) return kGenGroundAmps;
    const double t = clamp01((altitude_ft - 25000.0) / 20000.0);
    return lerp(kGenFlightAmps, kGenCeilingAmps, t);
}

}  // namespace

ElectricalSystem::ElectricalSystem(Breakers& cb)
    : gen_ctl_{cb.claim("GEN_CTL_L"), cb.claim("GEN_CTL_R")},
      start_ctl_{cb.claim("START_CTL_L"), cb.claim("START_CTL_R")},
      ws_heat_{cb.claim("WS_HEAT_L"), cb.claim("WS_HEAT_R")},
      batt_mon_(cb.claim("BATT_MON")),
      tru_ctl_(cb.claim("TRU_CTL")),
      emer_lights_(cb.claim("EMER_LT_CHG")) {}

void ElectricalSystem::update(double dt, const Context& c, ElectricalState& s) {
    updateStarters(dt, c, s);
    updateGenerators(c, s);
    updateAlternators(c, s);
    updateRelays(c, s);
    solveNetwork(c, s);
    updateLimiters(dt, c, s);
    updateBattery(dt, c, s);
    updateOvercurrent(dt, s);
    updateEmergencyPacks(dt, c, s);
}

void ElectricalSystem::updateStarters(double dt, const Context& c, ElectricalState& s) {
    bool any = false;
    for (const int i : kSides) {
        const double n2 = c.st.eng[i].n2;
        const bool control = c.cb.use(start_ctl_[i], start_latched_[i] ? 1.0 : 0.05);
        const bool pressed = c.ctl.eng.start[i] && n2 < kStarterCutoutN2;
        if (pressed && control && !c.st.eng[i].running) {
            if (!start_latched_[i] && !s.ext_power_online) {
                // PTM 2-4: an assisted start counts as a third of a battery start on the ground.
                s.batt_starts += s.gen_online[1 - i] && c.st.gear.on_ground ? 1.0 / 3.0 : 1.0;
            }
            start_latched_[i] = true;
        }
        const bool stuck = c.flt.side(Fault::StarterStuckL, i);
        const bool cut_out = n2 >= kStarterCutoutN2 && !stuck;
        if (cut_out || c.ctl.eng.starter_disengage || !control) start_latched_[i] = false;
        s.start_relay[i] = start_latched_[i];
        start_seconds_[i] = start_latched_[i] ? start_seconds_[i] + dt : 0.0;
        any = any || start_latched_[i];
    }
    starters_open_seconds_ = any ? 0.0 : starters_open_seconds_ + dt;
    // One start is forgiven every 20 minutes, which gives three per hour.
    s.batt_starts = std::max(0.0, s.batt_starts - dt / 1200.0);
}

void ElectricalSystem::updateGenerators(const Context& c, ElectricalState& s) {
    for (const int i : kSides) {
        const int knob = c.ctl.elec.gen[i];
        const bool control = c.cb.use(gen_ctl_[i]);
        const bool fault = c.flt.side(Fault::GenL, i);
        const double n2 = c.st.eng[i].acc_n2;
        if (fault || c.st.fire.shutoff_commanded[i]) {
            s.gen_field[i] = false;
        } else if (knob == kGenReset || (n2 < 5.0 && !s.gen_field[i])) {
            s.gen_field[i] = true;  // shutdown re-arms the field for the next start
        }
        const bool turning = n2 >= kStarterCutoutN2 - 1.0 && !s.start_relay[i];
        const bool excited = turning && s.gen_field[i] && control;
        s.gen_volts[i] = excited ? kGenVolts : 0.0;
        s.gen_online[i] = excited && knob == kGenOn;
        s.gen_limit_amps[i] = generatorLimit(c.st.gear.on_ground, c.env.pressure_alt_ft);
    }
}

void ElectricalSystem::updateAlternators(const Context& c, ElectricalState& s) {
    for (const int i : kSides) {
        s.alt_online[i] = c.st.eng[i].acc_n2 > kAlternatorMinN2 && !c.flt.side(Fault::AltL, i);
        const bool controller = c.cb.use(ws_heat_[i]);
        s.windshield_ac[i] = s.alt_online[i] && controller;
    }
    const bool dual_gen_failure = !s.gen_online[kLeft] && !s.gen_online[kRight];
    const bool engine_ran = s.alt_online[kLeft] || s.alt_online[kRight];
    const bool control = c.cb.use(tru_ctl_, dual_gen_failure && engine_ran ? 1.0 : 0.1);
    const bool starting = s.start_relay[kLeft] || s.start_relay[kRight];
    s.tru_online = dual_gen_failure && engine_ran && control && !starting && !c.flt[Fault::Tru];
    if (s.tru_online) {
        // The right alternator is used first; the left one takes over if the right is lost.
        s.windshield_ac[s.alt_online[kRight] ? kRight : kLeft] = false;
    }
}

void ElectricalSystem::updateRelays(const Context& c, ElectricalState& s) {
    const bool any_gen = s.gen_online[kLeft] || s.gen_online[kRight];
    const bool starting = s.start_relay[kLeft] || s.start_relay[kRight];
    const bool hot_alive = s.volts[node(Bus::kHot)] > 10.0 || s.batt_volts > 10.0;
    s.ext_power_online = c.ctl.elec.external_power && c.st.gear.on_ground;
    // PTM 7-9: the battery relay opens in a generator-assisted start to protect the limiters.
    const bool assisted = starting && any_gen && c.st.gear.on_ground;
    s.battery_relay = c.ctl.elec.battery == kBattOn && hot_alive && !assisted;
    emer_from_hot_ = c.ctl.elec.battery == kBattEmer;
    s.converted_power = !any_gen && s.tru_online;
    s.battery_only = !any_gen && !s.tru_online && !s.ext_power_online;
    // ASSUMPTION: PTM only describes shedding after a dual generator failure. The contactors are
    // kept closed on the ground so that the cabin works on battery or external power.
    non_converted_closed_ = any_gen || s.ext_power_online || c.st.gear.on_ground;
}

void ElectricalSystem::solveNetwork(const Context& c, ElectricalState& s) {
    Network<kBusCount + 2> net;
    const std::size_t hot = node(Bus::kHot);
    const std::size_t xfeed = node(Bus::kCrossfeed);

    const auto loads = c.cb.busLoad();
    for (std::size_t i = 0; i < loads.size(); ++i) net.load(i, loads[i]);
    if (s.battery_relay) net.connect(hot, xfeed, kRelaySiemens);

    for (const int i : kSides) {
        const std::size_t feed = node(feedBus(i));
        const std::size_t conv = node(i == kLeft ? Bus::kConvL : Bus::kConvR);
        const std::size_t shed = node(i == kLeft ? Bus::kNonConvL : Bus::kNonConvR);
        const std::size_t emer = node(i == kLeft ? Bus::kEmerL : Bus::kEmerR);
        if (!s.limiter_open[i]) net.connect(xfeed, feed, kLimiterSiemens);
        if (s.gen_online[i]) net.connect(genNode(i), feed, kRelaySiemens);
        if (s.gen_online[i] && s.start_relay[1 - i] && c.st.gear.on_ground) {
            net.connect(genNode(i), hot, kRelaySiemens);
        }
        net.connect(feed, conv, kRelaySiemens);
        if (non_converted_closed_) net.connect(feed, shed, kRelaySiemens);
        net.connect(emer_from_hot_ ? hot : xfeed, emer, kRelaySiemens);
    }

    const bool connected =
        c.ctl.elec.battery_connector && !c.ctl.elec.battery_disconnect && s.batt_charge > 0.0;
    const double cold = c.ctl.elec.battery_type == kLithiumIon ? -10.0 : -18.0;
    const double cold_factor = 1.0 + 0.1 * std::max(0.0, cold - s.batt_temp_c);
    const double accept = std::min(1.0, (1.0 - s.batt_charge) * 20.0 + 0.02);
    Source battery{hot, kOpenCircuitVolts(s.batt_charge), 1.0 / (kBatteryOhms * cold_factor)};
    battery.charge_siemens = kBatteryChargeSiemens * accept;
    battery.enabled = connected;
    const std::size_t batt = net.add(battery);

    Source external{hot, kExtVolts, 1.0 / kExtOhms, kExtPeakAmps};
    external.enabled = s.ext_power_online;
    net.add(external);
    Source converter{hot, kTruVolts, 1.0 / kTruOhms, kTruPeakAmps};
    converter.enabled = s.tru_online;
    const std::size_t tru = net.add(converter);

    Pair<std::size_t> gen{};
    Pair<std::size_t> starter{};
    for (const int i : kSides) {
        Source g{genNode(i), kGenVolts, 1.0 / kGenOhms, kGenPeakAmps};
        g.enabled = s.gen_online[i];
        gen[i] = net.add(g);
        // A starter behaves as a source of back EMF that can only absorb current.
        Source m{hot, kStarterEmfPerN2 * c.st.eng[i].n2, 0.0};
        m.charge_siemens = 1.0 / kStarterOhms;
        m.enabled = s.start_relay[i];
        starter[i] = net.add(m);
    }

    net.solve();
    for (std::size_t i = 0; i < s.volts.size(); ++i) s.volts[i] = net.volts(i);
    s.batt_amps = -net.sourceAmps(batt);
    s.batt_volts = connected ? s.volts[hot] : 0.0;
    s.tru_amps = net.sourceAmps(tru);
    for (const int i : kSides) {
        s.gen_amps[i] = net.sourceAmps(gen[i]);
        s.starter_amps[i] = -net.sourceAmps(starter[i]);
        s.starter_torque[i] = clamp01(s.starter_amps[i] / kStarterNominalAmps);
        limiter_amps_[i] =
            s.limiter_open[i]
                ? 0.0
                : std::abs(s.volts[xfeed] - s.volts[node(feedBus(i))]) * kLimiterSiemens;
    }
    c.cb.setBusVolts(s.volts);
}

void ElectricalSystem::updateLimiters(double dt, const Context& c, ElectricalState& s) {
    for (const int i : kSides) {
        const double ratio = limiter_amps_[i] / kLimiterAmps;
        const double heating = std::max(0.0, ratio * ratio - 1.0) / 3.0;
        limiter_heat_[i] = heating > 0.0 ? limiter_heat_[i] + heating * dt / kLimiterSecondsAtDouble
                                         : lag(limiter_heat_[i], 0.0, 60.0, dt);
        const bool failed = c.flt.side(Fault::LimiterL, i);
        // A blown limiter stays open until maintenance replaces it with the aircraft shut down.
        const bool replaced = s.battery_only && !s.battery_relay && !failed;
        if (failed || limiter_heat_[i] >= 1.0) {
            s.limiter_open[i] = true;
            limiter_heat_[i] = 0.0;
        } else if (replaced) {
            s.limiter_open[i] = false;
        }
    }
}

void ElectricalSystem::updateBattery(double dt, const Context& c, ElectricalState& s) {
    const double usable = kBatteryAmpHours * 3600.0;
    s.batt_charge = clamp01(s.batt_charge + s.batt_amps * dt / usable);
    s.batt_temp_c += s.batt_amps * s.batt_amps * kBatteryHeatPerAmpSq * dt;
    s.batt_temp_c = lag(s.batt_temp_c, c.env.oat_c + (c.st.gear.on_ground ? 0.0 : 15.0),
                        kBatteryCoolingSeconds, dt);
    if (c.flt[Fault::BatteryOvertemp]) s.batt_temp_c += 0.5 * dt;
    s.batt_failed_modules = c.flt[Fault::BatteryModules4]   ? 4
                            : c.flt[Fault::BatteryModules3] ? 3
                                                            : 0;
    s.batt_monitored = c.cb.use(batt_mon_);
}

void ElectricalSystem::updateOvercurrent(double dt, ElectricalState& s) {
    // Timing from the message table in PTM appendix B.
    for (const int i : kSides) {
        gen_closed_seconds_[i] = s.gen_online[i] ? gen_closed_seconds_[i] + dt : 0.0;
        const double settled = std::min(gen_closed_seconds_[i], starters_open_seconds_);
        const bool high =
            (settled > 100.0 && s.gen_amps[i] > 300.0) || (settled > 10.0 && s.gen_amps[i] > 450.0);
        s.gen_overcurrent[i] = overcurrent_[i].update(high, 20.0, dt);
    }
}

void ElectricalSystem::updateEmergencyPacks(double dt, const Context& c, ElectricalState& s) {
    if (c.cb.use(emer_lights_, s.emer_light_pack < 1.0 ? 1.0 : 0.2)) {
        s.emer_light_pack = std::min(1.0, s.emer_light_pack + dt / 7200.0);
    }
}

}  // namespace cj4
