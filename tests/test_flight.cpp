// Autopilot and FMS flying the simple flight model, and a whole flight from cold to shutdown.
#include <gtest/gtest.h>

#include "rig.h"

namespace cj4::test {
namespace {

/// Airborne with the autopilot flying and the flight settled.
void engage(Rig& r, double altitude, double tas) {
    r.flight(altitude, tas);
    r.ctl().eng.tla_deg = {25.0, 25.0};
    r.push(r.ctl().fgp.ap);
    r.run(15.0);
}

TEST(Autopilot, EngagesInBasicModesAndHoldsTheWingsLevel) {
    Rig r;
    engage(r, 15000.0, 300.0);
    EXPECT_TRUE(r.st().af.ap && r.st().af.yd);
    EXPECT_EQ(r.st().af.lateral, LateralMode::kRoll);
    EXPECT_EQ(r.st().af.vertical, VerticalMode::kPitch);
    EXPECT_NEAR(r.env().roll_deg, 0.0, 2.0);
}

TEST(Autopilot, HoldsAltitudeAndTurnsToAHeading) {
    Rig r;
    engage(r, 15000.0, 300.0);
    r.push(r.ctl().fgp.alt);
    const double hold = r.env().msl_alt_ft;
    r.push(r.ctl().fgp.heading_push);
    r.ctl().fgp.heading_knob += 90;
    r.push(r.ctl().fgp.hdg);
    r.run(120.0);
    EXPECT_NEAR(wrap180(r.env().heading_mag_deg - r.st().af.heading_bug_deg), 0.0, 3.0);
    EXPECT_NEAR(r.env().msl_alt_ft, hold, 100.0);
}

TEST(Autopilot, ClimbsAndCapturesThePreselectedAltitude) {
    Rig r;
    engage(r, 12000.0, 300.0);
    r.st().af.altitude_preselect_ft = 15000.0;
    r.ctl().eng.tla_deg = {kTlaClimb, kTlaClimb};
    r.push(r.ctl().fgp.flc);
    r.run(20.0);
    EXPECT_GT(r.env().vs_fpm, 500.0);
    r.run(20.0);
    r.ctl().eng.tla_deg = {25.0, 25.0};
    r.run(260.0);
    EXPECT_NEAR(r.env().msl_alt_ft, 15000.0, 100.0);
    EXPECT_EQ(r.st().af.vertical, VerticalMode::kAlt);
}

TEST(Autopilot, RedButtonDisconnectsAndStallWarningToo) {
    Rig r;
    engage(r, 15000.0, 300.0);
    r.push(r.ctl().fgp.ap_disc[0]);
    EXPECT_FALSE(r.st().af.ap);
    r.push(r.ctl().fgp.ap);
    ASSERT_TRUE(r.st().af.ap);
    r.env().aoa_deg = 15.8;
    r.runFrozen(0.5);
    EXPECT_FALSE(r.st().af.ap);
}

TEST(Autopilot, FollowsTheFlightPlan) {
    Rig r;
    engage(r, 20000.0, 330.0);
    Fms& fms = r.ac.fms();
    ASSERT_EQ(fms.setOrigin("KAAA"), "");
    fms.insert(1, "ALPHA");
    fms.insert(2, "BRAVO");
    fms.insert(3, "CHARL");
    fms.directTo("ALPHA");
    fms.execute();
    r.push(r.ctl().fgp.alt);
    r.push(r.ctl().fgp.nav);
    r.run(400.0);
    EXPECT_EQ(r.st().af.lateral, LateralMode::kNav);
    r.run(500.0);
    EXPECT_GE(r.st().fms.active_leg, 2);
    EXPECT_LT(std::abs(r.st().fms.xtk_nm), 0.3);
}

TEST(Autopilot, FliesAHoldingPattern) {
    Rig r;
    engage(r, 15000.0, 300.0);
    Fms& fms = r.ac.fms();
    fms.setOrigin("KAAA");
    fms.insert(1, "ALPHA");
    fms.insert(2, "BRAVO");
    fms.setHold(1, Hold{298.0, true, 1.0});
    fms.directTo("ALPHA");
    fms.execute();
    r.push(r.ctl().fgp.alt);
    r.push(r.ctl().fgp.nav);
    r.run(1500.0);
    EXPECT_EQ(r.st().fms.active_leg, 1);
    EXPECT_LT(r.st().fms.distance_nm, 15.0);
    fms.exitHold();
    r.run(600.0);
    EXPECT_EQ(r.st().fms.active_leg, 2);
}

TEST(Autopilot, FliesAnInstrumentApproach) {
    Rig r;
    r.model.ground_elevation_ft = 1000.0;
    r.model.ils = {true, 37.95, -97.43, 1000.0, 360.0, 3.0};
    r.model.placeInFlight(37.62, -97.46, 3500.0, 10.0, 170.0);
    r.ac.inFlight(r.env());
    r.ctl().gear.handle_down = true;
    r.ctl().flt.flap_handle = 1;
    r.ctl().eng.tla_deg = {20.0, 20.0};
    r.st().av.side[0].nav_source = static_cast<int>(NavSource::kNav1);
    r.st().av.nav[0].active_mhz = 110.3;
    r.push(r.ctl().fgp.ap);
    r.push(r.ctl().fgp.alt);
    r.push(r.ctl().fgp.appr);
    r.run(290.0);
    EXPECT_EQ(r.st().af.lateral, LateralMode::kApproach);
    EXPECT_LT(std::abs(r.env().nav[0].loc_dev_deg), 0.3);
    EXPECT_EQ(r.st().af.vertical, VerticalMode::kGlideslope);
    EXPECT_LT(std::abs(r.env().nav[0].gs_dev_deg), 0.25);
}

TEST(Autopilot, FliesAVisualApproachOnTheFmsGlidepath) {
    Rig r;
    r.model.ground_elevation_ft = 2500.0;
    r.model.placeInFlight(37.60, -98.40, 4600.0, 280.0, 180.0);
    r.ac.inFlight(r.env());
    r.ctl().eng.tla_deg = {20.0, 20.0};
    r.ctl().gear.handle_down = true;
    r.ctl().flt.flap_handle = 1;
    Fms& fms = r.ac.fms();
    fms.setOrigin("KAAA");
    ASSERT_EQ(fms.setDestination("KCCC"), "");
    const Runway runway = r.db.runways("KCCC").front();
    ASSERT_EQ(fms.addVisualApproach(runway.threshold, runway.true_course_deg), "");
    const std::string final_fix = fms.legs()[fms.legs().size() - 2].fix.ident;
    EXPECT_EQ(final_fix, "RX28");
    ASSERT_EQ(fms.directTo(final_fix), "");
    fms.execute();
    r.st().af.altitude_preselect_ft = 3000.0;
    r.push(r.ctl().fgp.ap);
    r.push(r.ctl().fgp.alt);
    r.push(r.ctl().fgp.appr);
    r.push(r.ctl().fgp.vnav);
    for (int i = 0; i < 900 && r.env().agl_ft > 500.0; ++i) r.run(1.0);
    EXPECT_EQ(r.st().af.vertical, VerticalMode::kGlideslope);
    EXPECT_LT(std::abs(r.st().fms.xtk_nm), 0.1);
    EXPECT_LT(std::abs(r.st().fms.gp_error_ft), 60.0);
    EXPECT_NEAR(r.st().fms.distance_nm, 1.5, 0.4);
}

TEST(Autopilot, DescendsOnTheVnavPathToAConstraint) {
    Rig r;
    engage(r, 20000.0, 330.0);
    Fms& fms = r.ac.fms();
    fms.setOrigin("KAAA");
    fms.insert(1, "ALPHA");
    fms.insert(2, "BRAVO");
    fms.insert(3, "CHARL");
    ASSERT_EQ(fms.setConstraint(3, "10000"), "");
    fms.directTo("BRAVO");
    fms.execute();
    r.push(r.ctl().fgp.alt);
    r.push(r.ctl().fgp.nav);
    r.push(r.ctl().fgp.vnav);
    r.st().af.altitude_preselect_ft = 9000.0;
    r.run(60.0);
    EXPECT_GT(r.st().fms.top_of_descent_nm, 0.0);
    EXPECT_NEAR(r.env().msl_alt_ft, 20000.0, 400.0);
    bool path = false;
    for (int i = 0; i < 2400; ++i) {
        r.run(1.0);
        if (r.st().af.vertical == VerticalMode::kPath) {
            path = true;
            r.ctl().eng.tla_deg = {kTlaIdle, kTlaIdle};
        }
        if (r.st().fms.active_leg == 3 && r.st().fms.distance_nm < 2.0) break;
    }
    EXPECT_TRUE(path);
    EXPECT_EQ(r.st().fms.active_leg, 3);
    // Three degrees is 318 ft per nautical mile still to go.
    EXPECT_NEAR(r.env().msl_alt_ft, 10000.0 + 318.0 * r.st().fms.distance_nm, 200.0);
}

TEST(WholeFlight, ColdStartTakeoffCruiseAndShutdown) {
    Rig r;
    Controls& k = r.ctl();
    r.ac.coldAndDark();
    r.run(5.0);
    EXPECT_FALSE(r.st().alerts.powered);

    // Before start
    k.elec.battery = kBattOn;
    k.elec.standby_display = kStandbyOn;
    k.elec.gen = {kGenOn, kGenOn};
    k.lights.emergency = kEmerLightsArm;
    k.lights.beacon = true;
    r.run(20.0);
    for (const std::size_t side : {std::size_t{1}, std::size_t{0}}) {
        k.eng.run[side] = true;
        r.push(k.eng.start[side]);
        r.run(60.0);
        ASSERT_TRUE(r.st().eng[side].running);
    }
    k.elec.avionics = kAvionicsOn;
    k.ice.pitot_static = {true, true};
    r.run(90.0);
    Fms& fms = r.ac.fms();
    fms.setPosition(r.env().lat_deg, r.env().lon_deg);
    fms.setOrigin("KAAA");
    fms.setDestination("KBBB");
    fms.insert(1, "ALPHA");
    fms.insert(2, "KBBB");
    fms.execute();
    k.flt.flap_handle = 1;
    r.st().av.xpdr.mode = 2;
    r.run(10.0);
    // A normal, configured aircraft shows no warnings or cautions.
    for (const CasLine& line : r.st().alerts.lines) {
        EXPECT_EQ(line.color, AlertColor::kCyan) << line.text;
    }

    // Takeoff
    k.gear.park_brake = false;
    k.eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    for (int i = 0; i < 90 && r.env().ias_kt < 115.0; ++i) r.run(0.5);
    ASSERT_GE(r.env().ias_kt, 115.0);
    k.flt.yoke_pitch = 0.35;
    for (int i = 0; i < 40 && r.env().agl_ft < 50.0; ++i) r.run(0.25);
    ASSERT_GE(r.env().agl_ft, 50.0);
    k.gear.handle_down = false;
    k.flt.yoke_pitch = 0.0;
    r.st().af.altitude_preselect_ft = 15000.0;
    r.push(k.fgp.ap);
    r.run(10.0);
    k.flt.flap_handle = 0;
    k.eng.tla_deg = {kTlaClimb, kTlaClimb};
    r.run(20.0);
    r.push(k.fgp.flc);
    r.push(k.fgp.nav);
    r.run(500.0);
    EXPECT_NEAR(r.env().msl_alt_ft, 15000.0, 150.0);
    EXPECT_TRUE(r.st().gear.up_locked[0]);
    EXPECT_LT(r.st().press.cabin_alt_ft, 6000.0);
    EXPECT_TRUE(r.st().af.ap);
    for (const CasLine& line : r.st().alerts.lines) {
        EXPECT_NE(line.color, AlertColor::kRed) << line.text;
    }

    // Back on the ground and shut down
    r.model.placeOnGround(kFieldLat, kFieldLon, kFieldElevation, 10.0);
    k.gear.handle_down = true;
    k.gear.park_brake = true;
    k.eng.tla_deg = {kTlaIdle, kTlaIdle};
    r.run(60.0);
    k.eng.run = {false, false};
    k.elec.avionics = kAvionicsOff;
    r.run(60.0);
    EXPECT_FALSE(r.st().eng[0].running || r.st().eng[1].running);
    k.lights.emergency = kEmerLightsOff;
    k.elec.battery = kBattOff;
    r.run(5.0);
    EXPECT_FALSE(r.st().alerts.powered);
}

}  // namespace
}  // namespace cj4::test
