// Bleed air, ice protection, air conditioning, pressurization, hydraulics, gear and controls.
#include <gtest/gtest.h>

#include "cj4/alerts.h"
#include "cj4/environmental.h"
#include "rig.h"

namespace cj4::test {
namespace {

TEST(Bleed, LeakIsDetectedAndIsolated) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.ac.faults().set(Fault::PylonLeakL);
    r.run(0.1);
    EXPECT_TRUE(r.hasCas("PYLON BLEED LEAK L"));
    r.run(10.0);  // the valve closes by itself and the duct cools
    EXPECT_LT(r.st().bleed.ecs_valve[0], 0.05);
    EXPECT_GT(r.st().bleed.ecs_valve[1], 0.9);
    r.ac.faults().set(Fault::TailconeLeak);
    r.run(2.0);
    EXPECT_TRUE(r.hasCas("TAILCONE BLEED LEAK"));
}

TEST(Bleed, FreshAirRunsTheBlowerWithoutBleed) {
    Rig r;
    r.taxi();
    r.ctl().air.source = kSourceFresh;
    r.run(5.0);
    EXPECT_TRUE(r.st().bleed.fresh_air_blower);
    EXPECT_LT(r.st().bleed.ecs_valve[0], 0.05);
    EXPECT_TRUE(r.st().bleed.source_not_norm);
    EXPECT_TRUE(r.hasCas("PRESS SOURCE NOT NORM", AlertColor::kAmber));
}

TEST(Ice, UnprotectedWingIcesUpAndAntiIceClearsIt) {
    Rig r;
    r.flight(12000.0, 270.0);
    r.env().oat_c = -8.0;
    r.model.isa_deviation_c = r.env().oat_c - isaTempC(12000.0);
    r.env().icing_severity = 0.8;
    r.runFrozen(300.0);
    EXPECT_GT(r.st().ice.wing_ice[0], 0.05);
    EXPECT_TRUE(r.st().ice.inlet_ice[0] > 0.05);
    r.ctl().ice.wing_engine = {true, true};
    r.ctl().ice.tail_deice = {true, true};
    r.runFrozen(300.0);
    EXPECT_GT(r.st().ice.wing_temp_c[0], 20.0);
    EXPECT_LT(r.st().ice.wing_ice[0], 0.05);
    EXPECT_LT(r.st().ice.inlet_ice[0], 0.05);
    EXPECT_TRUE(r.hasCas("WING/ENG ANTI-ICE ON L-R"));
    EXPECT_TRUE(r.hasCas("TAIL DE-ICE ON"));
}

TEST(Ice, FailedPitotHeatCorruptsOneSideOnly) {
    Rig r;
    r.flight(15000.0, 300.0);
    r.env().oat_c = -10.0;
    r.env().icing_severity = 0.8;
    r.ac.faults().set(Fault::PitotHeatL);
    r.runFrozen(300.0);
    EXPECT_TRUE(r.hasCas("PITOT/STATIC COLD L", AlertColor::kAmber));
    r.env().ias_kt = 160.0;  // the blocked tube no longer follows
    r.env().tas_kt = 200.0;
    r.runFrozen(10.0);
    const auto& av = r.st().av;
    EXPECT_NEAR(av.adc[1].ias_kt, 160.0, 5.0);
    EXPECT_GT(std::abs(av.adc[0].ias_kt - 160.0), 15.0);
    EXPECT_TRUE(r.hasCas("EFIS MISCOMPARE"));
}

TEST(AirConditioning, CabinReachesTheSelectedTemperature) {
    Rig r;
    r.flight(30000.0, 380.0);
    r.run(900.0);
    EXPECT_NEAR(r.st().ecs.cabin_temp_c, r.st().ecs.cabin_target_c, 3.0);
}

TEST(Pressurization, HoldsCabinAltitudeInCruise) {
    EXPECT_LE(Pressurization::scheduleFt(45000.0), 8100.0);
    Rig r;
    r.flight(45000.0, 440.0);
    r.ctl().air.destination_elev_set = true;
    r.runFrozen(600.0);
    EXPECT_LT(r.st().press.cabin_alt_ft, 8500.0);
    EXPECT_LT(r.st().press.diff_psi, 9.2);
    EXPECT_FALSE(r.hasCas("CABIN ALTITUDE"));
}

TEST(Pressurization, DecompressionWarnsAndDropsMasks) {
    Rig r;
    r.flight(41000.0, 430.0);
    r.ctl().oxy.crew_mask = {kMaskNormal, kMaskStowed};
    r.ac.faults().set(Fault::RapidDecompression);
    r.runFrozen(60.0);
    EXPECT_GT(r.st().press.cabin_alt_ft, 14800.0);
    EXPECT_TRUE(r.hasCas("CABIN ALTITUDE", AlertColor::kRed));
    EXPECT_TRUE(r.st().oxy.masks_dropped);
    EXPECT_TRUE(r.st().oxy.crew_supplied[0]);
    EXPECT_TRUE(r.st().cabin.seats[0].oxygen_mask);
    const double psi = r.st().oxy.bottle_psi;
    r.runFrozen(60.0);
    EXPECT_LT(r.st().oxy.bottle_psi, psi);
}

TEST(Pressurization, DumpSwitchRaisesTheCabin) {
    Rig r;
    r.flight(30000.0, 380.0);
    const double before = r.st().press.cabin_alt_ft;
    r.ctl().air.cabin_dump = true;
    r.runFrozen(60.0);
    EXPECT_GT(r.st().press.cabin_alt_ft, before + 1000.0);
}

TEST(Hydraulics, OnePumpKeepsPressureNoneLosesIt) {
    Rig r;
    r.flight(15000.0, 300.0);
    r.ac.faults().set(Fault::HydPumpL);
    r.run(15.0);
    EXPECT_GT(r.st().hyd.system_psi, 2500.0);
    EXPECT_TRUE(r.hasCas("HYD PRESSURE LOW L", AlertColor::kAmber));
    r.ac.faults().set(Fault::HydPumpR);
    r.run(15.0);
    EXPECT_LT(r.st().hyd.system_psi, 500.0);
    EXPECT_TRUE(r.hasCas("HYD PRESSURE LOW L-R", AlertColor::kAmber));
}

TEST(Gear, CyclesAndLights) {
    Rig r;
    r.flight(5000.0, 180.0);
    EXPECT_FALSE(r.st().gear.down_locked[1]);
    r.ctl().gear.handle_down = true;
    r.runFrozen(3.0);
    EXPECT_TRUE(r.st().gear.red[1]);
    r.runFrozen(12.0);
    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_TRUE(r.st().gear.green[i]);
        EXPECT_FALSE(r.st().gear.red[i]);
    }
    r.ctl().gear.handle_down = false;
    r.runFrozen(12.0);
    EXPECT_TRUE(r.st().gear.up_locked[0] && r.st().gear.up_locked[2]);
}

TEST(Gear, HandleCannotRetractOnTheGround) {
    Rig r;
    r.taxi();
    r.ctl().gear.handle_down = false;
    r.run(10.0);
    EXPECT_TRUE(r.st().gear.down_locked[1]);
}

TEST(Gear, ManualReleaseAndBlowdownWorkWithoutHydraulicsOrPower) {
    Rig r;
    r.flight(5000.0, 160.0);
    r.ac.faults().set(Fault::HydPumpL);
    r.ac.faults().set(Fault::HydPumpR);
    r.ac.breakers().set("GEAR_CTL", false);
    r.ctl().gear.handle_down = true;
    r.runFrozen(20.0);
    EXPECT_FALSE(r.st().gear.down_locked[1]);
    r.ctl().gear.aux_release = true;
    r.runFrozen(20.0);
    r.ctl().gear.aux_blowdown = true;
    r.runFrozen(15.0);
    EXPECT_TRUE(r.st().gear.down_locked[0] && r.st().gear.down_locked[1] &&
                r.st().gear.down_locked[2]);
    EXPECT_LT(r.st().gear.nitrogen_psi, 2000.0);
}

TEST(Brakes, AntiskidReleasesALockedWheel) {
    Rig r;
    r.taxi();
    r.ctl().gear.park_brake = false;
    r.env().groundspeed_kt = 80.0;
    r.env().wheel_speed_kt = {80.0, 80.0};
    r.runFrozen(12.0);
    r.ctl().gear.pedal_brake_l = r.ctl().gear.pedal_brake_r = 1.0;
    r.runFrozen(1.0);
    EXPECT_GT(r.st().gear.brake_psi[0], 300.0);
    r.env().wheel_speed_kt = {10.0, 10.0};
    r.runFrozen(1.0);
    EXPECT_LT(r.st().gear.brake_psi[0], 250.0);
}

TEST(Brakes, EmergencyLeverWorksWithoutElectricalPower) {
    Rig r;
    r.run(1.0);
    r.st().gear.accumulator_psi = 0.0;
    r.ctl().gear.emergency_brake = 1.0;
    r.run(1.0);
    EXPECT_GT(r.st().gear.brake_psi[0], 200.0);
}

TEST(FlightControls, FlapsStopAtDetentsAndNeedHydraulics) {
    Rig r;
    r.taxi();
    r.ctl().flt.flap_handle = 1;
    r.run(10.0);
    EXPECT_NEAR(r.st().flt.flap_deg, 15.0, 0.5);
    r.ctl().flt.flap_handle = 2;
    r.run(10.0);
    EXPECT_NEAR(r.st().flt.flap_deg, 35.0, 0.5);
    r.ac.breakers().set("FLAP_CTL", false);
    r.ctl().flt.flap_handle = 0;
    r.run(10.0);
    EXPECT_NEAR(r.st().flt.flap_deg, 35.0, 0.5);
}

TEST(FlightControls, NoTakeoffWarning) {
    Rig r;
    r.taxi();
    r.ctl().flt.flap_handle = 2;
    r.run(10.0);
    EXPECT_TRUE(r.hasCas("NO TAKEOFF", AlertColor::kCyan));
    r.ctl().eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    r.run(3.0);
    EXPECT_TRUE(r.hasCas("NO TAKEOFF", AlertColor::kRed));
    EXPECT_EQ(r.st().alerts.aural, "NO TAKEOFF");
}

TEST(FlightControls, ControlLockHoldsThrottlesAtIdle) {
    Rig r;
    r.taxi();
    r.ctl().flt.control_lock = true;
    r.ctl().eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    r.ctl().flt.yoke_pitch = 1.0;
    r.run(5.0);
    EXPECT_LT(r.st().eng[0].n1, 30.0);
    EXPECT_EQ(r.st().flt.elevator, 0.0);
}

TEST(FlightControls, RudderBiasPushesTowardTheLiveEngine) {
    Rig r;
    r.flight(10000.0, 250.0);
    r.ctl().eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    r.runFrozen(10.0);
    EXPECT_NEAR(r.st().flt.rudder_bias, 0.0, 0.02);
    r.ac.faults().set(Fault::FlameoutL);
    r.runFrozen(15.0);
    EXPECT_GT(r.st().flt.rudder_bias, 0.05);
}

TEST(Lighting, EmergencyLightsComeOnWhenPowerIsLost) {
    Rig r;
    r.taxi();
    EXPECT_TRUE(r.st().lights.emergency_armed);
    EXPECT_FALSE(r.st().lights.emergency_on);
    r.ctl().elec.gen = {kGenOff, kGenOff};
    r.ctl().elec.battery = kBattOff;
    r.ctl().eng.run = {false, false};
    r.run(60.0);
    EXPECT_TRUE(r.st().lights.emergency_on);
}

TEST(Cabin, AmenitiesWorkAndStopWithInteriorMaster) {
    Rig r;
    r.taxi();
    auto& seat = r.ctl().cabin.seats[2];
    seat.occupied = seat.reading_light = seat.usb_in_use = true;
    seat.media_channel = 2;
    r.ctl().cabin.coffee_maker = true;
    r.run(600.0);
    EXPECT_TRUE(r.st().cabin.powered);
    EXPECT_GT(r.st().cabin.seats[2].reading_light, 0.5);
    EXPECT_TRUE(r.st().cabin.seats[2].usb_power);
    EXPECT_TRUE(r.st().cabin.seats[2].media_playing);
    EXPECT_GT(r.st().cabin.coffee_temp_c, 60.0);
    EXPECT_EQ(r.st().cabin.unbelted_passengers, 1);
    r.ctl().elec.interior_master = false;
    r.run(5.0);
    EXPECT_FALSE(r.st().cabin.seats[2].usb_power);
    EXPECT_LT(r.st().cabin.seats[2].reading_light, 0.1);
}

TEST(Cabin, OpenDoorsRaiseMessages) {
    Rig r;
    r.taxi();
    r.ctl().doors.cabin_open = true;
    r.ctl().doors.nose_open = {true, true};
    r.run(5.0);
    EXPECT_TRUE(r.hasCas("CABIN DOOR"));
    EXPECT_TRUE(r.hasCas("NOSE DOOR L-R"));
}

}  // namespace
}  // namespace cj4::test
