// The CAS message table: when each message shows, how long it must persist and what holds it back
// (PTM appendix B). Colors, inhibits and debounce times come from the manual.
#include "cj4/alerts.h"
#include "cj4/math.h"

namespace cj4 {
namespace {

using C = const Context&;
constexpr auto kRed = AlertColor::kRed;
constexpr auto kAmber = AlertColor::kAmber;
constexpr auto kCyan = AlertColor::kCyan;
constexpr auto kOne = CasSides::kNone;
constexpr auto kLR = CasSides::kLeftRight;

constexpr unsigned kPhase = kTopi | kLopi;
constexpr unsigned kPower = kPhase | kEsdi | kEngineStart | kEfi;

constexpr double kImbalanceLb = 60.0;
constexpr double kBatteryOvertempC = 63.0;
constexpr double kBatteryHotC = 71.0;
constexpr double kLowChargeFraction = 32.0 / 44.0;
constexpr double kBatteryOvercurrentA = 200.0;

bool ground(C c) {
    return c.st.gear.on_ground;
}
bool avionicsOn(C c) {
    return c.ctl.elec.avionics == kAvionicsOn;
}
bool anyGenerator(C c) {
    return c.st.elec.gen_online[0] || c.st.elec.gen_online[1] || c.st.elec.ext_power_online;
}
double highestTla(C c) {
    return std::max(c.ctl.eng.tla_deg[0], c.ctl.eng.tla_deg[1]);
}
bool powerUp(C c) {
    return highestTla(c) >= kTlaMessageThreshold;
}
bool lithium(C c) {
    return c.ctl.elec.battery_type == kLithiumIon;
}

bool alternatorOff(C c, std::size_t i) {
    return !c.st.elec.alt_online[i];
}
bool bothAlternatorsOff(C c) {
    return alternatorOff(c, 0) && alternatorOff(c, 1);
}

bool batteryFaultAmber(C c) {
    const ElectricalState& e = c.st.elec;
    const bool out_of_range = e.batt_temp_c < -10.0 || e.batt_temp_c > kBatteryOvertempC ||
                              e.batt_volts > 30.0 || e.batt_volts < 22.0;
    const bool starting = e.start_relay[0] || e.start_relay[1];
    return e.batt_monitored && lithium(c) &&
           (e.batt_failed_modules >= 4 || c.flt[Fault::BatteryCms] || (out_of_range && !starting) ||
            e.batt_charge < kLowChargeFraction);
}

/// The receiving side is named when the tanks are out of balance or fuel is being moved.
bool transferNeeded(C c, std::size_t i) {
    const auto& f = c.st.fuel.indicated_lb;
    return f[1 - i] - f[i] >= kImbalanceLb;
}
bool transferOn(C c, std::size_t i) {
    return c.ctl.fuel.transfer == (i == 0 ? kTransferFromRight : kTransferFromLeft);
}

bool pitotSelected(C c, std::size_t i) {
    const auto& p = c.ctl.ice.pitot_static;
    return i < 2 ? p[i] : p[0] || p[1];
}
bool pitotAmber(C c, std::size_t i) {
    return c.st.ice.pitot_cold[i] && (pitotSelected(c, i) || !ground(c) || powerUp(c));
}
bool brakesSlow(C c) {
    return c.st.flt.speedbrakes_extended && !ground(c) && c.st.av.radalt_valid &&
           c.st.av.radalt_ft < 500.0 && !c.st.surv.steep_approach;
}
bool bothAntiIce(C c, std::size_t i) {
    return c.st.ice.wing_on[i] && c.st.ice.engine_on[i];
}

std::vector<CasDefinition> redMessages() {
    return {
        {"AC ALTERNATOR FAIL", kRed, kLR, kPower, 0,
         [](C c, std::size_t i) {
             return alternatorOff(c, i) && bothAlternatorsOff(c) && !anyGenerator(c);
         },
         "AC ALTERNATOR"},
        {"AC-DC CONVERTER FAIL", kRed, kOne, kPower | kEmer, 3,
         [](C c, std::size_t) {
             return !anyGenerator(c) && !bothAlternatorsOff(c) && !c.st.elec.tru_online;
         },
         "AC DC CONVERTER"},
        {"BAGGAGE SMOKE", kRed, CasSides::kForwardAft, kPhase, 0,
         [](C c, std::size_t i) { return c.st.fire.smoke[i]; }, "BAGGAGE SMOKE"},
        {"BATTERY FAIL", kRed, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) {
             return c.st.elec.batt_monitored && lithium(c) && c.st.elec.batt_charge < 0.02;
         },
         "BATTERY FAIL"},
        {"BATTERY OVERTEMP", kRed, kOne, kPhase, 0,
         [](C c, std::size_t) {
             return c.st.elec.batt_monitored && !lithium(c) &&
                    (c.flt[Fault::BatteryOvertemp] || c.st.elec.batt_temp_c > kBatteryOvertempC) &&
                    c.st.elec.batt_temp_c <= kBatteryHotC;
         },
         "BATTERY OVERTEMP"},
        {"BATTERY OVERTEMP >71C", kRed, kOne, kPhase, 0,
         [](C c, std::size_t) {
             return c.st.elec.batt_monitored && !lithium(c) && c.st.elec.batt_temp_c > kBatteryHotC;
         },
         "BATTERY OVERTEMP"},
        {"CABIN ALTITUDE", kRed, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.press.cabin_altitude_warning; }, "CABIN ALTITUDE"},
        {"DC GENERATOR OFF", kRed, kLR, kPower, 0,
         [](C c, std::size_t i) { return !c.st.elec.gen_online[i] && !anyGenerator(c); },
         "DC GENERATOR OFF"},
        {"ENGINE FAILED", kRed, kLR, kEsdi, 1,
         [](C c, std::size_t i) { return c.st.eng[i].failed; }, "ENGINE FAILED"},
        {"ENGINE FIRE", kRed, kLR, kInhibitNone, 0,
         [](C c, std::size_t i) { return c.st.fire.warning[i]; }, "ENGINE FIRE"},
        {"NO TAKEOFF", kRed, kOne, kLopi, 1,
         [](C c, std::size_t) { return c.st.flt.no_takeoff_red; }, "NO TAKEOFF"},
        {"OIL PRESSURE LOW", kRed, kLR, kPhase | kEfi | kEsdi, 0,
         [](C c, std::size_t i) { return c.st.eng[i].oil_press_low; }, "OIL PRESSURE"},
    };
}

std::vector<CasDefinition> amberPowerMessages() {
    return {
        {"AC ALTERNATOR FAIL", kAmber, kLR, kPower, 0,
         [](C c, std::size_t i) {
             return alternatorOff(c, i) && !(bothAlternatorsOff(c) && !anyGenerator(c));
         }},
        {"BATTERY FAULT", kAmber, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) { return batteryFaultAmber(c); }, "BATTERY FAULT"},
        {"BATTERY OVERCURRENT", kAmber, kOne, kPhase | kEngineStart | kEmer, 120,
         [](C c, std::size_t) {
             return c.st.elec.batt_monitored &&
                    std::abs(c.st.elec.batt_amps) > kBatteryOvercurrentA;
         }},
        {"DC GEN OVERCURRENT", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.elec.gen_overcurrent[i]; }},
        {"DC GENERATOR OFF", kAmber, kLR, kPower, 0,
         [](C c, std::size_t i) { return !c.st.elec.gen_online[i] && anyGenerator(c); }},
        {"DCU CHANNEL FAIL", kAmber, CasSides::kChannelAB, kPhase | kEmer, 5,
         [](C c, std::size_t i) { return avionicsOn(c) && !c.st.av.dcu_ok[i]; }},
        {"J-BOX LIMITER OPEN", kAmber, kLR, kPhase | kEmer, 0,
         [](C c, std::size_t i) { return c.st.elec.limiter_open[i]; }},
        {"J-BOX REMOTE CB TRIP", kAmber, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) { return c.cb.anyMonitoredOpen(); }},
        {"ENGINE CTRL SYS FAULT", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) {
             const bool takeoff = ground(c) && c.st.eng[i].detent == 3;
             const bool landing = !ground(c) && c.ctl.gear.handle_down;
             return c.st.eng[i].fadec_fault && !takeoff && !landing;
         }},
        {"FUEL BOOST PUMP ON", kAmber, kLR, kPhase | kEsdi, 0,
         [](C c, std::size_t i) {
             return c.st.fuel.boost_on[i] && c.st.fuel.boost_auto_low_pressure[i];
         }},
        {"FUEL FILTER BYPASS", kAmber, kLR, kPhase | kEsdi, 2,
         [](C c, std::size_t i) { return c.st.fuel.filter_bypass[i]; }},
        {"FUEL LEVEL LOW", kAmber, kLR, kPhase, 90,
         [](C c, std::size_t i) { return c.st.fuel.low_float[i]; }},
        {"FUEL PRESSURE LOW", kAmber, kLR, kPhase | kEsdi | kEfi, 0,
         [](C c, std::size_t i) { return c.st.fuel.pressure_low[i]; }},
        {"FUEL TRANSFER", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) { return transferNeeded(c, i) && !transferOn(c, i); }},
        {"ENG FIRE BOTTLE LOW", kAmber, kOne, kPhase, 5,
         [](C c, std::size_t) { return c.st.fire.bottle_low && !c.st.fire.bottle_used_by_pilot; }},
    };
}

std::vector<CasDefinition> amberAirframeMessages() {
    return {
        {"AFT BAGGAGE DOOR", kAmber, kOne, kPhase | kEmer, 2,
         [](C c, std::size_t) { return c.st.cabin.tail_door_open; }},
        {"CABIN DOOR", kAmber, kOne, kPhase | kEmer, 2,
         [](C c, std::size_t) { return c.st.cabin.cabin_door_open; }},
        {"EMERGENCY EXIT", kAmber, kOne, kPhase | kEmer, 2,
         [](C c, std::size_t) { return c.st.cabin.emergency_exit_open; }},
        {"NOSE DOOR", kAmber, kLR, kPhase | kEmer, 2,
         [](C c, std::size_t i) { return c.st.cabin.nose_door_open[i]; }},
        {"ANTISKID FAIL", kAmber, kOne, kTopi | kEmer, 0,
         [](C c, std::size_t) { return c.st.gear.antiskid_fail; }},
        {"AP PITCH TRIM FAIL", kAmber, kOne, kInhibitNone, 1,
         [](C c, std::size_t) { return c.st.af.pitch_trim_fail; }},
        {"BRAKE PRESSURE LOW", kAmber, kOne, kLopi | kEmer, 0,
         [](C c, std::size_t) { return c.st.gear.brake_pressure_low; }},
        {"EMER LIGHTS NOT ARMED", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return !c.st.lights.emergency_armed; }},
        {"FLAPS FAIL", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.flt.flaps_fail; }},
        {"GEAR DOWN MONITOR FAIL", kAmber, kOne, kTopi, 0,
         [](C c, std::size_t) { return c.st.gear.down_monitor_fail; }},
        {"GROUND SPOILERS FAIL", kAmber, kOne, kTopi, 1.5,
         [](C c, std::size_t) { return c.st.flt.ground_spoilers_fail; }},
        {"HYD PRESSURE HIGH", kAmber, kOne, kPhase, 10,
         [](C c, std::size_t) { return c.st.hyd.high_pressure[0] || c.st.hyd.high_pressure[1]; }},
        {"HYD PRESSURE LOW", kAmber, kLR, kLopi | kEsdi, 10,
         [](C c, std::size_t i) {
             return c.st.hyd.low_pressure[i] && c.st.hyd.firewall_valve[i] > 0.5;
         }},
        {"HYD VOLUME LOW", kAmber, kOne, kTopi, 1,
         [](C c, std::size_t) { return c.st.hyd.volume_low; }},
        {"PARKING BRAKE", kAmber, kOne, kTopi, 0,
         [](C c, std::size_t) { return ground(c) && c.ctl.gear.park_brake && powerUp(c); }},
        {"PRIMARY ELEVATOR TRIM FAIL", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.flt.elevator_trim_fail; }},
        {"RETRIM L WING DOWN", kAmber, kOne, kInhibitNone, 5,
         [](C c, std::size_t) { return c.st.af.retrim_roll < 0; }},
        {"RETRIM R WING DOWN", kAmber, kOne, kInhibitNone, 5,
         [](C c, std::size_t) { return c.st.af.retrim_roll > 0; }},
        {"RETRIM NOSE UP", kAmber, kOne, kInhibitNone, 5,
         [](C c, std::size_t) { return c.st.af.retrim_pitch > 0; }},
        {"RETRIM NOSE DOWN", kAmber, kOne, kInhibitNone, 5,
         [](C c, std::size_t) { return c.st.af.retrim_pitch < 0; }},
        {"RUDDER BIAS FAIL", kAmber, kOne, kPhase | kEmer, 1,
         [](C c, std::size_t) { return c.st.flt.rudder_bias_fail; }},
        {"SPEED BRAKES EXTENDED", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return brakesSlow(c); }},
        {"SPEED BRAKES FAIL", kAmber, kOne, kTopi, 0,
         [](C c, std::size_t) { return c.st.flt.speedbrakes_fail; }},
        {"WT ON WHEELS MISCOMPARE", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.gear.squat_miscompare; }},
    };
}

std::vector<CasDefinition> amberAirAndIceMessages() {
    return {
        {"AOA HEATER FAIL", kAmber, kOne, kPhase | kEmer, 2,
         [](C c, std::size_t) { return c.st.ice.aoa_heat_fail; }},
        {"BLEED AIR MONITOR FAIL", kAmber, kLR, kPhase | kEmer, 5,
         [](C c, std::size_t i) { return c.st.bleed.monitor_fail[i]; }},
        {"CABIN DUCT OVERTEMP", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.ecs.cabin_duct_overtemp; }},
        {"COCKPIT DUCT OVERTEMP", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.ecs.cockpit_duct_overtemp; }},
        {"ENGINE ANTI-ICE COLD", kAmber, kLR, kPhase | kEsdi | kEmer | kEfi, 0,
         [](C c, std::size_t i) { return c.st.ice.engine_cold_amber[i]; }},
        {"HIGH ELEVATION", kAmber, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.press.high_elevation_amber; }},
        {"OXYGEN PRESSURE", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.oxy.pressure_low; }},
        {"PITOT/STATIC COLD", kAmber, CasSides::kLeftRightStandby, kPhase | kEmer, 0,
         [](C c, std::size_t i) { return pitotAmber(c, i); }},
        {"PRESS SOURCE NOT NORM", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.bleed.source_not_norm && ground(c); }},
        {"PRESSURIZATION CONTROL", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.press.control_fail; }},
        {"PYLON BLEED LEAK", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.bleed.pylon_leak[i]; }},
        {"SUPPLEMENTAL PRESS", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.press.supplemental_open; }},
        {"T2 HEATER FAIL", kAmber, kLR, kPhase | kEmer, 0,
         [](C c, std::size_t i) { return c.st.ice.t2_heat_fail[i]; }},
        {"TAIL DE-ICE FAIL", kAmber, kLR, kPhase | kEmer, 0,
         [](C c, std::size_t i) { return c.st.ice.tail_deice_fail[i]; }},
        {"TAILCONE BLEED LEAK", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.bleed.tailcone_leak; }},
        {"WINDSHIELD HEAT FAIL", kAmber, kLR, kPower, 5,
         [](C c, std::size_t i) { return c.st.ice.windshield_heat_fail[i]; }},
        {"WINDSHIELD OVERTEMP", kAmber, kLR, kPhase, 5,
         [](C c, std::size_t i) { return c.st.ice.windshield_overtemp[i]; }},
        {"WING ANTI-ICE COLD", kAmber, kLR, kPhase, 5,
         [](C c, std::size_t i) { return c.st.ice.wing_cold_amber[i]; }},
        {"WING ANTI-ICE OVERTEMP", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.ice.wing_overtemp[i]; }},
        {"WING BLEED LEAK", kAmber, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.bleed.wing_leak[i]; }},
    };
}

std::vector<CasDefinition> amberAvionicsMessages() {
    return {
        {"EFIS COMPARE FAIL", kAmber, kOne, kPhase | kEmer, 5,
         [](C c, std::size_t) { return avionicsOn(c) && !c.st.av.cmp_available; }},
        {"EFIS MISCOMPARE", kAmber, kOne, kPhase | kEmer, 5,
         [](C c, std::size_t) { return c.st.av.efis_miscompare; }},
        {"TAWS SYSTEM FAIL", kAmber, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) { return avionicsOn(c) && !c.st.surv.taws_ok; }},
        {"TAWS GPWS FAIL", kAmber, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) {
             return avionicsOn(c) && c.st.surv.taws_ok && c.flt[Fault::RadAlt];
         }},
        {"TAWS TERRAIN FAIL", kAmber, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) {
             return avionicsOn(c) && c.st.surv.taws_ok && !c.st.surv.taws_terrain_ok;
         }},
        {"TERRAIN NOT AVAILABLE", kAmber, kOne, kPhase, 0,
         [](C c, std::size_t) {
             return avionicsOn(c) && c.st.surv.taws_terrain_ok && !c.st.surv.taws_position_ok;
         }},
    };
}

std::vector<CasDefinition> cyanMessages() {
    return {
        {"AC ALTERNATOR BEARING", kCyan, kLR, kPhase, 2,
         [](C c, std::size_t i) { return c.flt.side(Fault::AltBearingL, static_cast<int>(i)); }},
        {"BATTERY FAULT", kCyan, kOne, kPhase | kEmer, 0,
         [](C c, std::size_t) {
             return c.st.elec.batt_monitored && lithium(c) && c.st.elec.batt_failed_modules == 3 &&
                    !batteryFaultAmber(c);
         }},
        {"ENG FIRE BOTTLE LOW", kCyan, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.fire.bottle_low && c.st.fire.bottle_used_by_pilot; }},
        {"ENGINE ANTI-ICE COLD", kCyan, kLR, kPhase | kEsdi | kEmer | kEfi, 0,
         [](C c, std::size_t i) { return c.st.ice.engine_cold_cyan[i]; }},
        {"ENGINE ANTI-ICE ON", kCyan, kLR, kEmer, 0,
         [](C c, std::size_t i) { return c.st.ice.engine_on[i] && !bothAntiIce(c, i); }},
        {"FDR FAIL", kCyan, kOne, kPhase, 10,
         [](C c, std::size_t) { return ground(c) && avionicsOn(c) && !c.st.av.fdr_ok; }},
        {"FUEL BOOST PUMP ON", kCyan, kLR, kPhase | kEsdi, 0,
         [](C c, std::size_t i) {
             return c.st.fuel.boost_on[i] && !c.st.fuel.boost_auto_low_pressure[i];
         }},
        {"FUEL TRANSFER", kCyan, kLR, kPhase, 0,
         [](C c, std::size_t i) { return transferOn(c, i); }},
        {"FUEL F/W SHUTOFF", kCyan, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.fuel.firewall_valve[i] < 0.05; }},
        {"HYD F/W SHUTOFF", kCyan, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.hyd.firewall_valve[i] < 0.05; }},
        {"HIGH ELEVATION", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) {
             return c.st.press.high_elevation && !c.st.press.high_elevation_amber;
         }},
        {"HYD PRESSURE LOW", kCyan, kLR, kLopi | kEsdi, 10,
         [](C c, std::size_t i) {
             return c.st.hyd.low_pressure[i] && c.st.hyd.firewall_valve[i] <= 0.5;
         }},
        {"PARKING BRAKE", kCyan, kOne, kTopi, 0,
         [](C c, std::size_t) { return ground(c) && c.ctl.gear.park_brake && !powerUp(c); }},
        {"NO TAKEOFF", kCyan, kOne, kLopi | kEngineStart, 1,
         [](C c, std::size_t) { return c.st.flt.no_takeoff_cyan; }},
        {"OIL FILTER BYPASS", kCyan, kLR, kPhase, 0,
         [](C c, std::size_t i) { return c.st.eng[i].oil_filter_bypass; }},
        {"PITOT/STATIC COLD", kCyan, CasSides::kLeftRightStandby, kPhase | kEmer, 0,
         [](C c, std::size_t i) { return c.st.ice.pitot_cold[i] && !pitotAmber(c, i); }},
        {"PRESS SOURCE NOT NORM", kCyan, kOne, kPhase, 0,
         [](C c, std::size_t) { return c.st.bleed.source_not_norm && !ground(c); }},
        {"TAWS FLAP OVERRIDE", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.surv.flap_override; }},
        {"TAWS GLIDESLOPE CANCELLED", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.surv.glideslope_cancel; }},
        {"TERRAIN INHIBITED", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.surv.terrain_inhibit; }},
        {"STEEP APPROACH MODE", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.surv.steep_approach; }},
        {"SPEED BRAKES EXTENDED", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.flt.speedbrakes_extended && !brakesSlow(c); }},
        {"TAIL DE-ICE ON", kCyan, kOne, kEmer, 0,
         [](C c, std::size_t) { return c.st.ice.tail_deice_on; }},
        {"WING ANTI-ICE COLD", kCyan, kLR, kPhase, 5,
         [](C c, std::size_t i) { return c.st.ice.wing_cold_cyan[i]; }},
        {"WING/ENG ANTI-ICE ON", kCyan, kLR, kEmer, 0,
         [](C c, std::size_t i) { return bothAntiIce(c, i); }},
        {"GROUND SPOILERS EXTENDED", kCyan, kOne, kInhibitNone, 0,
         [](C c, std::size_t) { return c.st.flt.ground_spoilers_extended; }},
    };
}

}  // namespace

std::size_t casSideCount(CasSides sides) {
    switch (sides) {
        case CasSides::kNone:
            return 1;
        case CasSides::kLeftRightStandby:
            return 3;
        default:
            return 2;
    }
}

const std::vector<CasDefinition>& casDefinitions() {
    static const std::vector<CasDefinition> all = [] {
        std::vector<CasDefinition> list;
        for (const auto& part :
             {redMessages(), amberPowerMessages(), amberAirframeMessages(),
              amberAirAndIceMessages(), amberAvionicsMessages(), cyanMessages()}) {
            list.insert(list.end(), part.begin(), part.end());
        }
        return list;
    }();
    return all;
}

}  // namespace cj4
