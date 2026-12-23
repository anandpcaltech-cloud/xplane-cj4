#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

#include "cj4/breakers.h"
#include "cj4/math.h"
#include "cj4/network.h"

namespace cj4 {
namespace {

TEST(Math, WrapsAngles) {
    EXPECT_DOUBLE_EQ(wrap360(-10.0), 350.0);
    EXPECT_DOUBLE_EQ(wrap180(190.0), -170.0);
    EXPECT_DOUBLE_EQ(wrap180(-190.0), 170.0);
}

TEST(Math, StandardAtmosphereRoundTrips) {
    EXPECT_NEAR(pressurePsiAtAltitude(0.0), 14.696, 0.01);
    EXPECT_NEAR(pressurePsiAtAltitude(45000.0), 2.14, 0.03);
    for (double ft = 0.0; ft <= 50000.0; ft += 5000.0) {
        EXPECT_NEAR(altitudeAtPressurePsi(pressurePsiAtAltitude(ft)), ft, 1.0);
    }
}

TEST(Math, TableClampsAtBothEnds) {
    const Table<3> t{{0.0, 1.0, 2.0}, {10.0, 20.0, 40.0}};
    EXPECT_DOUBLE_EQ(t(-5.0), 10.0);
    EXPECT_DOUBLE_EQ(t(1.5), 30.0);
    EXPECT_DOUBLE_EQ(t(9.0), 40.0);
}

Breakers makeBreakers(const std::string& rows) {
    std::istringstream in(
        "id,label,panel,bus,rating_amps,rating_source,load_amps,monitored,basis\n" + rows);
    return Breakers(in);
}

TEST(Breakers, RejectsBadData) {
    EXPECT_THROW(makeBreakers("A,A,L,NOWHERE,5,EST,1,0,x\n"), std::runtime_error);
    EXPECT_THROW(makeBreakers("A,A,L,HOT,zero,EST,1,0,x\n"), std::runtime_error);
    EXPECT_THROW(makeBreakers("A,A,L,HOT,5,EST,1,0,x\nA,A,L,HOT,5,EST,1,0,x\n"),
                 std::runtime_error);
    EXPECT_THROW(makeBreakers("A,A,L\n"), std::runtime_error);
}

TEST(Breakers, UnknownIdThrows) {
    auto cb = makeBreakers("A,A,L,HOT,5,EST,1,0,x\n");
    EXPECT_THROW(cb.claim("B"), std::out_of_range);
}

TEST(Breakers, CurrentFollowsDemandAndVoltage) {
    auto cb = makeBreakers("A,A,L,HOT,5,EST,2,0,x\n");
    const BreakerId a = cb.claim("A");
    std::array<double, kBusCount> volts{};
    volts[0] = 28.0;
    cb.setBusVolts(volts);
    EXPECT_TRUE(cb.use(a, 0.5));
    cb.step(0.02);
    EXPECT_NEAR(cb.at("A").amps, 1.0, 1e-9);
    cb.set("A", false);
    EXPECT_FALSE(cb.use(a));
    cb.step(0.02);
    EXPECT_EQ(cb.at("A").amps, 0.0);
}

TEST(Breakers, ShortTripsAndResetTripsAgain) {
    auto cb = makeBreakers("A,A,L,HOT,5,EST,2,0,x\n");
    std::array<double, kBusCount> volts{};
    volts[0] = 28.0;
    cb.setBusVolts(volts);
    cb.at("A").shorted = 1;
    for (int i = 0; i < 50 && cb.at("A").closed != 0; ++i) cb.step(0.02);
    EXPECT_EQ(cb.at("A").closed, 0);
    EXPECT_EQ(cb.at("A").tripped, 1);
    cb.set("A", true);
    for (int i = 0; i < 50 && cb.at("A").closed != 0; ++i) cb.step(0.02);
    EXPECT_EQ(cb.at("A").closed, 0);
}

TEST(Breakers, NormalLoadNeverTrips) {
    auto cb = Breakers::fromFile(CJ4_DATA_DIR "/breakers.csv");
    std::array<double, kBusCount> volts{};
    volts.fill(28.5);
    cb.setBusVolts(volts);
    std::vector<BreakerId> ids;
    for (const Breaker& b : cb.all()) ids.push_back(cb.claim(b.id));
    for (int i = 0; i < 50 * 300; ++i) {
        for (const BreakerId id : ids) cb.use(id);
        cb.step(0.02);
    }
    for (const Breaker& b : cb.all()) EXPECT_EQ(b.closed, 1) << b.id;
}

}  // namespace
}  // namespace cj4
