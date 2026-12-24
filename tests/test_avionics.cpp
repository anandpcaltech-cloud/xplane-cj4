// Displays, alerting, surveillance, FMS, CDU and autopilot.
#include <gtest/gtest.h>

#include <sstream>

#include "cj4/alerts.h"
#include "cj4/apt_dat.h"
#include "cj4/avionics.h"
#include "cj4/registry.h"
#include "cj4/surveillance.h"
#include "rig.h"

namespace cj4::test {
namespace {

TEST(Avionics, DisplaysFollowTheirBreakers) {
    Rig r;
    r.taxi();
    EXPECT_TRUE(r.st().av.side[0].pfd_on && r.st().av.side[1].pfd_on);
    r.ac.breakers().set("PFD_1", false);
    r.run(1.0);
    EXPECT_FALSE(r.st().av.side[0].pfd_on);
    r.ctl().rev.pfd[0] = true;
    r.run(1.0);
    EXPECT_TRUE(r.st().av.side[0].pfd_on_mfd);
}

TEST(Avionics, AirDataReversionRestoresTheFailedSide) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.ac.faults().set(Fault::Adc1);
    r.run(1.0);
    EXPECT_TRUE(r.st().av.side[0].flag_ias);
    r.ctl().rev.adc[0] = true;
    r.run(1.0);
    EXPECT_FALSE(r.st().av.side[0].flag_ias);
    EXPECT_NEAR(r.st().av.side[0].air.ias_kt, r.env().ias_kt, 5.0);
}

TEST(Avionics, SpeedLimits) {
    EXPECT_NEAR(maxOperatingSpeedKt(5000.0), 260.0, 0.1);
    EXPECT_NEAR(maxOperatingSpeedKt(10000.0), 305.0, 0.1);
    EXPECT_LT(maxOperatingSpeedKt(45000.0), 230.0);
}

TEST(Avionics, StallWarningShakes) {
    Rig r;
    r.flight(10000.0, 200.0);
    r.env().aoa_deg = 15.5;
    r.runFrozen(1.0);
    EXPECT_TRUE(r.st().av.shaker[0] && r.st().av.shaker[1]);
    EXPECT_FALSE(r.st().af.ap);
}

TEST(Alerts, NewWarningFlashesUntilReset) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.ac.faults().set(Fault::FlameoutR);
    r.run(12.0);
    ASSERT_TRUE(r.hasCas("ENGINE FAILED R", AlertColor::kRed));
    EXPECT_TRUE(r.st().alerts.lines.front().flashing);
    EXPECT_TRUE(r.st().alerts.master_warning);
    r.push(r.ctl().alerts.warning_reset);
    EXPECT_TRUE(r.hasCas("ENGINE FAILED R"));
    EXPECT_FALSE(r.st().alerts.master_warning);
}

TEST(Alerts, TakeoffHoldsBackMinorMessages) {
    Rig r;
    r.taxi();
    r.ctl().gear.park_brake = false;
    r.ctl().eng.tla_deg = {kTlaTakeoff, kTlaTakeoff};
    for (int i = 0; i < 60 && r.env().ias_kt < 90.0; ++i) r.run(0.5);
    ASSERT_TRUE(r.st().alerts.topi);
    r.ac.faults().set(Fault::AoaHeat);
    r.ac.faults().set(Fault::T2HeatL);
    r.run(3.0);
    EXPECT_FALSE(r.hasCas("T2 HEATER FAIL L"));
    r.ac.faults().set(Fault::FireR);
    r.run(3.0);
    EXPECT_TRUE(r.hasCas("ENGINE FIRE R"));
}

TEST(Alerts, OrderIsByColor) {
    Rig r;
    r.taxi();
    r.ctl().doors.cabin_open = true;
    r.ac.faults().set(Fault::FireL);
    r.run(5.0);
    const auto& lines = r.st().alerts.lines;
    ASSERT_GE(lines.size(), 3U);
    for (std::size_t i = 1; i < lines.size(); ++i) EXPECT_LE(lines[i - 1].color, lines[i].color);
}

TEST(Alerts, SilentWithoutPower) {
    Rig r;
    r.taxi();
    r.ac.faults().set(Fault::FireL);
    r.ac.breakers().set("AURAL_WARN", false);
    r.ac.breakers().set("MASTER_WARN", false);
    r.run(2.0);
    EXPECT_TRUE(r.st().alerts.aural.empty());
    EXPECT_FALSE(r.st().alerts.master_warning);
    EXPECT_TRUE(r.hasCas("ENGINE FIRE L"));
}

TEST(Taws, DescentRateAlerts) {
    EXPECT_LT(SurveillanceSystem::sinkRateLimitFpm(300.0),
              SurveillanceSystem::pullUpLimitFpm(300.0));
    Rig r;
    r.flight(2500.0, 200.0);
    r.env().vs_fpm = -3500.0;
    r.runFrozen(1.0);
    EXPECT_EQ(r.st().surv.taws_aural, "SINK RATE");
    r.env().vs_fpm = -6000.0;
    r.runFrozen(1.0);
    EXPECT_EQ(r.st().surv.taws_aural, "PULL UP");
    r.ac.breakers().set("TAWS", false);
    r.runFrozen(1.0);
    EXPECT_TRUE(r.st().surv.taws_aural.empty());
    EXPECT_TRUE(r.hasCas("TAWS SYSTEM FAIL"));
}

TEST(Taws, LookAheadCanBeInhibited) {
    Rig r;
    r.flight(8000.0, 250.0);
    r.env().terrain_ahead_clearance_ft = 50.0;
    r.runFrozen(1.0);
    EXPECT_EQ(r.st().surv.taws_aural, "TERRAIN AHEAD PULL UP");
    r.ctl().surv.terrain_inhibit = true;
    r.runFrozen(1.0);
    EXPECT_TRUE(r.st().surv.taws_aural.empty());
    EXPECT_TRUE(r.hasCas("TERRAIN INHIBITED"));
}

TEST(Tcas, TrafficThenResolutionThenClear) {
    Rig r;
    r.flight(20000.0, 330.0);
    r.st().av.xpdr.mode = 2;
    auto& t = r.env().traffic[0];
    t = {true, 5.0, 300.0, 500.0, 0.0};
    r.runFrozen(0.2);
    EXPECT_EQ(r.st().surv.tcas_level, 1);
    EXPECT_EQ(r.st().surv.tcas_aural, "TRAFFIC TRAFFIC");
    t.range_nm = 2.5;
    r.runFrozen(0.2);
    EXPECT_EQ(r.st().surv.tcas_level, 2);
    EXPECT_LT(r.st().surv.tcas_vs_command_fpm, 0.0);  // the intruder is above
    t.present = false;
    r.runFrozen(0.2);
    EXPECT_EQ(r.st().surv.tcas_aural, "CLEAR OF CONFLICT");
}

TEST(Navigation, GreatCircleMath) {
    EXPECT_NEAR(distanceNm(0.0, 0.0, 0.0, 1.0), 60.04, 0.05);
    EXPECT_NEAR(bearingDeg(0.0, 0.0, 0.0, 1.0), 90.0, 1e-6);
    Fix a;
    a.lat_deg = 37.0;
    a.lon_deg = -97.0;
    const Fix b = projectFix(a, 200.0, 150.0);
    EXPECT_NEAR(distanceNm(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg), 150.0, 0.01);
}

TEST(Fms, ParsesEveryWaypointForm) {
    const StaticNavDatabase db = makeDatabase();
    Fms fms(db);
    fms.setPosition(kFieldLat, kFieldLon);
    std::string error;
    EXPECT_NEAR(fms.parseFix("DUP", error)->lat_deg, 38.0, 1e-9);  // the nearest of two
    EXPECT_NEAR(fms.parseFix("N3220.1W09718.3", error)->lat_deg, 32.335, 1e-6);
    EXPECT_NEAR(fms.parseFix("N30W101", error)->lon_deg, -101.0, 1e-9);
    EXPECT_NEAR(fms.parseFix("5030N", error)->lon_deg, -30.0, 1e-9);
    EXPECT_NEAR(fms.parseFix("50N30", error)->lon_deg, -130.0, 1e-9);
    EXPECT_NEAR(fms.parseFix("5030S", error)->lat_deg, -50.0, 1e-9);
    const auto pbd = fms.parseFix("ICT070/50", error);
    ASSERT_TRUE(pbd);
    EXPECT_EQ(pbd->ident, "ICT01");
    EXPECT_NEAR(distanceNm(37.75, -97.58, pbd->lat_deg, pbd->lon_deg), 50.0, 0.01);
    EXPECT_EQ(fms.parseFix("ICT070/50/SAM", error)->ident, "SAM");
    const auto cross = fms.parseFix("ICT270/ALPHA180", error);
    ASSERT_TRUE(cross);
    EXPECT_NEAR(bearingDeg(37.90, -98.00, cross->lat_deg, cross->lon_deg), 180.0, 0.01);
    for (const char* bad : {"NOPE", "ICT07X/50", "N99W200", "/", "ICT400/20", "X/Y/Z"}) {
        EXPECT_FALSE(fms.parseFix(bad, error)) << bad;
        EXPECT_FALSE(error.empty());
    }
}

TEST(Fms, EditsNeedExecuteAndCanBeCancelled) {
    const StaticNavDatabase db = makeDatabase();
    Fms fms(db);
    fms.setPosition(kFieldLat, kFieldLon);
    EXPECT_EQ(fms.setOrigin("KAAA"), "");
    EXPECT_EQ(fms.setOrigin("ALPHA"), "NOT IN DATABASE");
    EXPECT_EQ(fms.setDestination("KBBB"), "");
    for (const char* ident : {"ALPHA", "BRAVO", "CHARL", "KBBB"}) {
        EXPECT_EQ(fms.insert(fms.legs().size(), ident), "");
    }
    EXPECT_TRUE(fms.activeLegs().empty());
    EXPECT_TRUE(fms.execute());
    ASSERT_EQ(fms.activeLegs().size(), 5U);
    EXPECT_EQ(fms.toIndex(), 1U);

    fms.remove(2);
    EXPECT_TRUE(fms.legs()[2].discontinuity);
    fms.cancel();
    EXPECT_EQ(fms.legs().size(), 5U);
    EXPECT_FALSE(fms.legs()[2].discontinuity);

    // Pulling a later waypoint up the list removes what lies between.
    fms.insert(1, "CHARL");
    EXPECT_EQ(fms.legs()[1].fix.ident, "CHARL");
    EXPECT_EQ(fms.legs().size(), 3U);
    fms.cancel();

    EXPECT_EQ(fms.insert(0, "ALPHA/20"), "");
    EXPECT_EQ(fms.legs()[2].fix.ident, "ALP01");
    EXPECT_EQ(fms.insert(0, "ALPHA/900"), "DISTANCE TOO LARGE");
}

TEST(Fms, AltitudeConstraintEntry) {
    const StaticNavDatabase db = makeDatabase();
    Fms fms(db);
    fms.setPosition(kFieldLat, kFieldLon);
    fms.setOrigin("KAAA");
    fms.insert(1, "ALPHA");
    EXPECT_EQ(fms.setConstraint(1, "FL240A"), "");
    EXPECT_EQ(fms.legs()[1].altitude->feet, 24000.0);
    EXPECT_EQ(fms.legs()[1].altitude->kind, AltitudeConstraint::Kind::kAbove);
    EXPECT_EQ(fms.setConstraint(1, "3.5"), "");
    EXPECT_EQ(*fms.legs()[1].path_angle_deg, 3.5);
    for (const char* bad : {"9.5", "FL900", "ABC", "A", "-9999"}) {
        EXPECT_EQ(fms.setConstraint(1, bad), "INVALID ENTRY") << bad;
    }
}

TEST(Fms, ImportsSimulatorFlightPlans) {
    const StaticNavDatabase db = makeDatabase();
    Fms fms(db);
    std::istringstream good(
        "I\n1100 Version\nCYCLE 2612\nADEP KAAA\nADES KBBB\nNUMENR 3\n"
        "1 KAAA ADEP 0.0 37.65 -97.43\n11 ALPHA DRCT 0.0 37.9 -98.0\n"
        "1 KBBB ADES 0.0 39.85 -104.65\n");
    EXPECT_EQ(fms.importRoute(good), "");
    fms.execute();
    EXPECT_EQ(fms.activeLegs().size(), 3U);
    EXPECT_EQ(fms.destination()->elevation_ft, 5430.0);
    std::istringstream bad("hello\n1 KAAA ADEP 0.0 900 -97\n");
    EXPECT_EQ(fms.importRoute(bad), "INVALID ROUTE");
}

TEST(AptDat, ReadsRunwaysAndSkipsRubbish) {
    std::istringstream file(
        "I\n1200 Version\n\n1 5430 1 0 KBBB Some Airport\n"
        "100 45.72 2 0 0.25 0 2 1 16L 39.8800 -104.6900 0 0 3 0 0 1 34R 39.8470 -104.6900 0 0 3 0 "
        "0 1\n"
        "100 broken\n17 100 0 0 HELI Pad\n"
        "100 45.72 2 0 0.25 0 2 1 09 10.0 10.0 0 0 3 0 0 1 27 10.0 10.1 0 0 3 0 0 1\n");
    StaticNavDatabase db;
    const std::atomic<bool> cancel{false};
    EXPECT_EQ(readRunways(file, db, cancel), 2U);
    const auto runways = db.runways("KBBB");
    ASSERT_EQ(runways.size(), 2U);
    EXPECT_EQ(runways[0].threshold.ident, "RW16L");
    EXPECT_NEAR(runways[0].true_course_deg, 180.0, 0.01);
    EXPECT_NEAR(runways[0].length_ft, 12030.0, 30.0);
    EXPECT_TRUE(db.runways("HELI").empty());
}

TEST(Cdu, BuildsAPlanFromTheKeypad) {
    Rig r;
    r.taxi();
    Cdu& cdu = r.ac.cdu(kLeft);
    cdu.press(CduKey::kFpln);
    cdu.type("KAAA");
    cdu.lineSelect(false, 0);
    cdu.type("KBBB");
    cdu.lineSelect(true, 0);
    cdu.type("ALPHA");
    cdu.lineSelect(true, 2);
    cdu.type("KBBB");
    cdu.lineSelect(true, 3);
    EXPECT_NE(cdu.render()[0].find("MOD FPLN"), std::string::npos);
    cdu.press(CduKey::kExec);
    r.run(1.0);
    EXPECT_NE(cdu.render()[0].find("ACT FPLN"), std::string::npos);
    EXPECT_EQ(r.st().fms.to_ident, "ALPHA");
    EXPECT_TRUE(r.st().fms.destination_elev_valid);
    EXPECT_FALSE(r.hasCas("PRESSURIZATION CONTROL"));

    cdu.type("XXXXX");
    cdu.lineSelect(true, 4);
    EXPECT_EQ(cdu.scratch(), "NOT IN DATABASE");
    cdu.press(CduKey::kClrDel);
    EXPECT_TRUE(cdu.scratch().empty());

    cdu.press(CduKey::kTun);
    cdu.type("121.9");
    cdu.lineSelect(false, 0);
    EXPECT_NEAR(r.st().av.com[0].active_mhz, 121.9, 1e-9);
    cdu.type("500");
    cdu.lineSelect(false, 0);
    EXPECT_EQ(cdu.scratch(), "INVALID ENTRY");
}

TEST(Cdu, EveryKeyOnEveryPageIsSafe) {
    Rig r;
    r.taxi();
    Cdu& cdu = r.ac.cdu(kRight);
    for (int plan = 0; plan < 2; ++plan) {
        for (int key = 0; key <= static_cast<int>(CduKey::kClrDel); ++key) {
            for (std::size_t line = 0; line < 12; ++line) {
                for (const char* entry : {"", "ALPHA", "KAAA", "99999", "/", "L5"}) {
                    cdu.clear();
                    cdu.press(static_cast<CduKey>(key));
                    cdu.press(CduKey::kNext);
                    cdu.type(entry);
                    cdu.lineSelect(line >= 6, line % 6);
                    for (const auto& row : cdu.render()) EXPECT_LE(row.size(), Cdu::kColumns);
                }
            }
        }
        r.ac.fms().setOrigin("KAAA");
        r.ac.fms().setDestination("KCCC");
        r.ac.fms().insert(1, "ALPHA");
        r.ac.fms().execute();
        r.run(0.1);
    }
}

TEST(Cdu, BlankWithoutPower) {
    Rig r;
    r.run(1.0);
    r.ac.cdu(kLeft).type("ABC");
    EXPECT_TRUE(r.ac.cdu(kLeft).scratch().empty());
    EXPECT_EQ(r.ac.cdu(kLeft).render()[0].find_first_not_of(' '), std::string::npos);
}

TEST(Registry, ReadsWritesAndRejectsUnknownNames) {
    Rig r;
    const Registry registry(r.ac);
    EXPECT_GT(registry.all().size(), 1000U);
    EXPECT_EQ(registry.find("cj4/nothing"), nullptr);
    registry.find("cj4/control/elec/battery")->set(1.0);
    EXPECT_EQ(r.ctl().elec.battery, kBattOn);
    registry.find("cj4/breaker/PFD_1/closed")->set(0.0);
    EXPECT_EQ(r.ac.breakers().at("PFD_1").closed, 0);
    registry.find("cj4/fault/FireL")->set(1.0);
    EXPECT_TRUE(r.ac.faults()[Fault::FireL]);
    EXPECT_FALSE(registry.find("cj4/state/elec/batt_volts")->writable);
}

}  // namespace
}  // namespace cj4::test
