// Electrical, fuel, engine and fire systems.
#include <gtest/gtest.h>

#include "cj4/weight_balance.h"
#include "rig.h"

namespace cj4::test {
namespace {

std::size_t bus(Bus b) {
    return static_cast<std::size_t>(b);
}

TEST(Electrical, ColdAircraftHasOnlyTheHotBus) {
    Rig r;
    r.run(2.0);
    const auto& v = r.st().elec.volts;
    EXPECT_GT(v[bus(Bus::kHot)], 24.0);
    EXPECT_LT(v[bus(Bus::kConvL)], 1.0);
    EXPECT_LT(v[bus(Bus::kEmerL)], 1.0);
}

TEST(Electrical, EmergencyPositionPowersOnlyEmergencyBuses) {
    Rig r;
    r.ctl().elec.battery = kBattEmer;
    r.run(2.0);
    const auto& v = r.st().elec.volts;
    EXPECT_GT(v[bus(Bus::kEmerL)], 23.0);
    EXPECT_GT(v[bus(Bus::kEmerR)], 23.0);
    EXPECT_LT(v[bus(Bus::kConvL)], 1.0);
}

TEST(Electrical, GeneratorsShareTheLoad) {
    Rig r;
    r.taxi();
    const auto& e = r.st().elec;
    EXPECT_TRUE(e.gen_online[0] && e.gen_online[1]);
    EXPECT_NEAR(e.gen_amps[0], e.gen_amps[1], 30.0);  // a tenth of the rating
    EXPECT_NEAR(e.volts[bus(Bus::kConvL)], 28.5, 0.7);
    EXPECT_GE(e.batt_amps, 0.0);
}

TEST(Electrical, DualGeneratorFailureLeavesConvertedPower) {
    Rig r;
    r.flight(30000.0, 380.0);
    r.ac.faults().set(Fault::GenL);
    r.ac.faults().set(Fault::GenR);
    r.run(10.0);
    const auto& e = r.st().elec;
    EXPECT_TRUE(e.converted_power);
    EXPECT_GT(e.volts[bus(Bus::kConvL)], 24.0);
    EXPECT_LT(e.volts[bus(Bus::kNonConvL)], 1.0);
    EXPECT_TRUE(r.hasCas("DC GENERATOR OFF L-R", AlertColor::kRed));
    EXPECT_TRUE(r.st().alerts.master_warning);
}

TEST(Electrical, LosingEverythingRunsTheBatteryDown) {
    Rig r;
    r.flight(20000.0, 330.0);
    for (const Fault f : {Fault::GenL, Fault::GenR, Fault::AltL, Fault::AltR}) r.ac.faults().set(f);
    r.run(5.0);
    EXPECT_TRUE(r.st().elec.battery_only);
    const double before = r.st().elec.batt_charge;
    r.run(60.0);
    EXPECT_LT(r.st().elec.batt_charge, before);
    EXPECT_LT(r.st().elec.batt_amps, -10.0);
    EXPECT_TRUE(r.hasCas("AC ALTERNATOR FAIL L-R", AlertColor::kRed));
}

TEST(Electrical, ExternalPowerCarriesTheAircraft) {
    Rig r;
    r.ctl().elec.external_power = true;
    r.ctl().elec.battery = kBattOn;
    r.run(3.0);
    EXPECT_TRUE(r.st().elec.ext_power_online);
    EXPECT_GT(r.st().elec.volts[bus(Bus::kConvL)], 27.0);
}

/// Starts one engine by hand and returns the hottest temperature seen.
double startEngine(Rig& r, std::size_t side) {
    r.ctl().eng.run[side] = true;
    r.push(r.ctl().eng.start[side]);
    double peak = 0.0;
    for (int i = 0; i < 60; ++i) {
        r.run(1.0);
        peak = std::max(peak, r.st().eng[side].itt_c);
    }
    return peak;
}

TEST(Engines, BatteryStartReachesIdleAndTheStarterCutsOut) {
    Rig r;
    r.ctl().elec.battery = kBattOn;
    r.ctl().elec.gen = {kGenOn, kGenOn};
    r.run(3.0);
    const double peak = startEngine(r, 1);
    EXPECT_TRUE(r.st().eng[1].running);
    EXPECT_NEAR(r.st().eng[1].n2, 52.0, 1.5);
    EXPECT_FALSE(r.st().elec.start_relay[1]);
    EXPECT_TRUE(r.st().elec.gen_online[1]);
    EXPECT_GT(peak, 550.0);
    EXPECT_LT(peak, 900.0);
    startEngine(r, 0);
    EXPECT_TRUE(r.st().eng[0].running);
}

TEST(Engines, NoStartWithoutStartBreakerOrRun) {
    Rig r;
    r.ctl().elec.battery = kBattOn;
    r.ac.breakers().set("START_CTL_L", false);
    r.run(1.0);
    startEngine(r, 0);
    EXPECT_FALSE(r.st().eng[0].running);
    EXPECT_LT(r.st().eng[0].n2, 2.0);

    Rig stop;
    stop.ctl().elec.battery = kBattOn;
    stop.run(1.0);
    stop.push(stop.ctl().eng.start[0]);
    stop.run(20.0);
    EXPECT_FALSE(stop.st().eng[0].running);
}

TEST(Engines, TakeoffPowerStaysInsideLimits) {
    Rig r;
    r.taxi();
    r.ctl().gear.park_brake = true;
    r.ctl().eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    r.run(20.0);
    for (const auto& e : r.st().eng) {
        EXPECT_GT(e.thrust_fraction, 0.85);
        EXPECT_EQ(e.n1_color, 0);
        EXPECT_EQ(e.itt_color, 0);
        EXPECT_EQ(e.detent, 3);
        EXPECT_GT(e.fuel_flow_pph, 1000.0);
    }
}

TEST(Engines, FuelFirewallValveStopsTheEngine) {
    Rig r;
    r.taxi();
    r.push(r.ctl().fire.engine_fire[0]);
    r.run(30.0);
    EXPECT_FALSE(r.st().eng[0].running);
    EXPECT_LT(r.st().fuel.firewall_valve[0], 0.05);
    EXPECT_TRUE(r.hasCas("FUEL F/W SHUTOFF L"));
    EXPECT_TRUE(r.hasCas("HYD F/W SHUTOFF L"));
    EXPECT_TRUE(r.st().eng[1].running);
}

TEST(Engines, OneFadecChannelIsEnoughBothLostShutsDown) {
    Rig r;
    r.flight(15000.0, 300.0);
    r.ac.faults().set(Fault::FadecLA);
    r.run(3.0);
    EXPECT_TRUE(r.st().eng[0].running);
    EXPECT_TRUE(r.hasCas("ENGINE CTRL SYS FAULT L"));
    r.ac.faults().set(Fault::FadecLB);
    r.run(20.0);
    EXPECT_FALSE(r.st().eng[0].running);
    EXPECT_TRUE(r.hasCas("ENGINE FAILED L", AlertColor::kRed));
}

TEST(Fuel, BurnsWhatTheEnginesReport) {
    Rig r;
    r.flight(20000.0, 330.0);
    const double before = r.st().fuel.tank_lb[0];
    double pounds = 0.0;
    for (int i = 0; i < 60; ++i) {
        r.run(1.0);
        pounds += r.st().eng[0].fuel_flow_pph / 3600.0;
    }
    EXPECT_NEAR(before - r.st().fuel.tank_lb[0], pounds, 0.05 * pounds);
}

TEST(Fuel, EmptyTankFlamesOutThatEngineOnly) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.st().fuel.tank_lb[1] = 3.0;
    r.run(60.0);
    EXPECT_FALSE(r.st().eng[1].running);
    EXPECT_TRUE(r.st().eng[0].running);
}

TEST(Fuel, TransferMovesFuelTowardTheSelectedSide) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.st().fuel.tank_lb = {2000.0, 1500.0};
    r.run(3.0);
    EXPECT_TRUE(r.hasCas("FUEL TRANSFER R", AlertColor::kAmber));
    r.ctl().fuel.transfer = kTransferFromLeft;
    r.run(120.0);
    const auto& t = r.st().fuel.tank_lb;
    EXPECT_LT(t[0] - t[1], 480.0);
    EXPECT_TRUE(r.hasCas("FUEL TRANSFER R", AlertColor::kCyan));
}

TEST(Fuel, BoostPumpBacksUpAFailedEjector) {
    Rig r;
    r.taxi();
    r.ac.faults().set(Fault::EjectorL);
    r.run(5.0);
    EXPECT_TRUE(r.st().fuel.boost_on[0]);
    EXPECT_TRUE(r.st().eng[0].running);
    EXPECT_TRUE(r.hasCas("FUEL BOOST PUMP ON L", AlertColor::kAmber));
}

TEST(Fuel, RefuellingStopsAtCapacity) {
    Rig r;
    r.st().fuel.tank_lb = {2700.0, 2700.0};
    r.ctl().fuel.refuel_connected = true;
    r.ctl().fuel.refuel_pressure_psi = 55.0;
    r.run(120.0);
    EXPECT_NEAR(r.st().fuel.tank_lb[0], 2905.0, 15.0);
    EXPECT_FALSE(r.st().fuel.refuel_valve_open[0]);
}

TEST(Fire, WarningShutoffAndBottleSequence) {
    Rig r;
    r.flight(15000.0, 300.0);
    r.ac.faults().set(Fault::FireL);
    r.run(5.0);
    EXPECT_TRUE(r.hasCas("ENGINE FIRE L", AlertColor::kRed));
    EXPECT_EQ(r.st().alerts.aural, "ENGINE FIRE LEFT");
    r.push(r.ctl().fire.engine_fire[0]);
    EXPECT_TRUE(r.st().fire.bottle_armed[0]);
    r.push(r.ctl().fire.bottle[0]);
    r.run(30.0);
    EXPECT_FALSE(r.st().fire.fire_active[0]);
    EXPECT_FALSE(r.hasCas("ENGINE FIRE L"));
    EXPECT_LT(r.st().fire.bottle_charge, 0.1);
    EXPECT_TRUE(r.st().eng[1].running);
}

TEST(Weight, MatchesPublishedLimitsAndTables) {
    EXPECT_NEAR(fuelArmIn(1000.0), 304.06, 1e-9);
    EXPECT_NEAR(forwardCgLimitIn(17230.0), 311.02, 1e-9);
    EXPECT_NEAR(aftCgLimitIn(9500.0), 317.06, 1e-9);
    EXPECT_NEAR(cgPercentMac(306.65), 14.5, 1e-9);
    EXPECT_NEAR(cgPercentMac(317.89), 28.0, 1e-9);
}

TEST(Weight, FlagsAnOverweightAircraft) {
    Rig r;
    r.st().fuel.tank_lb = {2900.0, 2900.0};
    r.run(0.1);
    EXPECT_FALSE(r.st().weight.over_ramp);
    r.ctl().load.passengers_lb.fill(250.0);
    r.run(0.1);
    EXPECT_TRUE(r.st().weight.over_ramp);
    EXPECT_TRUE(r.st().weight.over_zero_fuel);
}

}  // namespace
}  // namespace cj4::test
