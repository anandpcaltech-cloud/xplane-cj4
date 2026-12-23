// Runs the compiled plugin the way X-Plane does: load the file, call its entry points, turn the
// flight loop and look at the datarefs.
#include <dlfcn.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

#include "XPLMGraphics.h"
#include "XPLMPlugin.h"
#include "fake_xplm.h"

namespace {

using fake::sim;

class PluginTest : public testing::Test {
  protected:
    void SetUp() override {
        sim().plugin_path = CJ4_PLUGIN_PATH;
        root_ = std::filesystem::temp_directory_path() /
                ("cj4_fake_xplane_" + std::to_string(::getpid()));
        const auto folder = root_ / "Global Scenery/Global Airports/Earth nav data";
        std::filesystem::create_directories(folder);
        std::ofstream(folder / "apt.dat")
            << "I\n1200 Version\n1 1333 1 0 KAAA Test Field\n"
               "100 45 2 0 0.25 0 2 1 01 37.64 -97.43 0 0 3 0 0 1 19 37.66 -97.43 0 0 3 0 0 1\n";
        sim().system_path = root_.string() + "/";
        sim().navaids = {{xplm_Nav_Airport, "KAAA", 37.65F, -97.43F, 406.0F},
                         {xplm_Nav_Fix, "ALPHA", 37.9F, -98.0F, 0.0F},
                         {xplm_Nav_ILS, "IAAA", 37.65F, -97.43F, 0.0F}};
        library_ = dlopen(CJ4_PLUGIN_PATH, RTLD_NOW | RTLD_LOCAL);
        ASSERT_NE(library_, nullptr) << dlerror();
        entry("XPluginStart", start_);
        entry("XPluginEnable", enable_);
        entry("XPluginDisable", disable_);
        entry("XPluginReceiveMessage", message_);
        char name[256];
        char signature[256];
        char description[256];
        ASSERT_EQ(start_(name, signature, description), 1);
    }
    void TearDown() override {
        if (library_ != nullptr) dlclose(library_);
        sim().reset();
        std::filesystem::remove_all(root_);
    }

    template <typename F>
    void entry(const char* name, F& function) {
        function = reinterpret_cast<F>(dlsym(library_, name));
        ASSERT_NE(function, nullptr) << name;
    }

    /// Parks the simulated aircraft with fuel on board.
    static void park() {
        sim().set("sim/flightmodel/position/latitude", 37.65);
        sim().set("sim/flightmodel/position/longitude", -97.43);
        sim().set("sim/flightmodel/position/elevation", 406.0);
        sim().set("sim/weather/temperature_ambient_c", 15.0);
        sim().set("sim/weather/barometer_sealevel_inhg", 29.92);
        sim().set("sim/flightmodel/forces/g_nrml", 1.0);
        sim().set("sim/cockpit2/controls/gear_handle_down", 1.0);
        sim().set("sim/cockpit2/controls/parking_brake_ratio", 1.0);
        for (std::size_t i = 0; i < 3; ++i) sim().set("sim/flightmodel2/gear/on_ground", 1.0, i);
        for (std::size_t i = 0; i < 2; ++i) sim().set("sim/flightmodel/weight/m_fuel", 900.0, i);
    }

    int (*start_)(char*, char*, char*) = nullptr;
    int (*enable_)() = nullptr;
    void (*disable_)() = nullptr;
    void (*message_)(XPLMPluginID, int, void*) = nullptr;
    void* library_ = nullptr;
    std::filesystem::path root_;
};

TEST_F(PluginTest, StartsAnEngineFromTheSimulator) {
    park();
    ASSERT_EQ(enable_(), 1);
    sim().fly(2.0);
    EXPECT_TRUE(sim().logged("cold and dark"));
    EXPECT_TRUE(sim().logged("2 fixes loaded"));  // the ILS is not a waypoint
    EXPECT_EQ(sim().get("sim/operation/override/override_throttles"), 1.0);
    EXPECT_NEAR(sim().get("cj4/state/fuel/tank_lb_l"), 900.0 * 2.204623, 1.0);
    EXPECT_EQ(sim().get("sim/flightmodel/engine/ENGN_running"), 0.0);

    sim().press("cj4/elec/battery_up");
    EXPECT_EQ(sim().get("cj4/control/elec/battery"), 1.0);
    sim().press("cj4/engine/run_r");
    sim().press("cj4/engine/start_r");
    sim().fly(60.0);
    EXPECT_EQ(sim().get("sim/flightmodel/engine/ENGN_running", 1), 1.0);
    EXPECT_EQ(sim().get("sim/flightmodel/engine/ENGN_running", 0), 0.0);
    EXPECT_GT(sim().get("cj4/state/eng_r/n2"), 50.0);
    EXPECT_LT(sim().get("sim/flightmodel/weight/m_fuel", 1), 900.0);
    disable_();
    EXPECT_EQ(sim().get("sim/operation/override/override_throttles"), 0.0);
    EXPECT_EQ(sim().refs.count("cj4/state/eng_r/n2"), 0U);
    EXPECT_FALSE(sim().loop_scheduled);
}

TEST_F(PluginTest, HardwareAndDatarefsBothMoveAControl) {
    park();
    ASSERT_EQ(enable_(), 1);
    sim().fly(0.5);
    sim().set("sim/cockpit2/controls/flap_ratio", 0.5);
    sim().fly(0.1);
    EXPECT_EQ(sim().get("cj4/control/flt/flap_handle"), 1.0);
    sim().set("cj4/control/flt/flap_handle", 2.0);
    sim().fly(0.1);
    EXPECT_EQ(sim().get("cj4/control/flt/flap_handle"), 2.0);  // idle hardware does not undo it
    sim().set("cj4/control/gear/pedal_brake_l", std::nan(""));
    EXPECT_EQ(sim().get("cj4/control/gear/pedal_brake_l"), 0.0);
    sim().set("sim/flightmodel/weight/m_fuel", 500.0, 0);  // the fuel menu
    sim().fly(0.1);
    EXPECT_NEAR(sim().get("cj4/state/fuel/tank_lb_l"), 500.0 * 2.204623, 1.0);
    disable_();
}

TEST_F(PluginTest, StartsWithEnginesRunningAndSpeaksWarnings) {
    park();
    sim().set("sim/flightmodel/engine/ENGN_running", 1.0, 0);
    sim().set("sim/flightmodel/engine/ENGN_running", 1.0, 1);
    ASSERT_EQ(enable_(), 1);
    sim().fly(2.0);
    EXPECT_TRUE(sim().logged("engines running"));
    EXPECT_EQ(sim().get("cj4/state/elec/gen_online_l"), 1.0);
    sim().set("cj4/fault/FireL", 1.0);
    sim().fly(2.0);
    ASSERT_FALSE(sim().spoken.empty());
    EXPECT_EQ(sim().spoken.back(), "ENGINE FIRE LEFT");
    EXPECT_NE(sim().text("cj4/state/alerts/cas").find("R ENGINE FIRE L"), std::string::npos);
    disable_();
}

TEST_F(PluginTest, CduFindsRunwaysReadInTheBackground) {
    park();
    sim().set("sim/flightmodel/engine/ENGN_running", 1.0, 0);
    sim().set("sim/flightmodel/engine/ENGN_running", 1.0, 1);
    ASSERT_EQ(enable_(), 1);
    sim().fly(1.0);
    const auto press = [](const std::string& text) {
        for (const char c : text) sim().press(std::string("cj4/cdu_l/char_") + c);
    };
    sim().press("cj4/cdu_l/fpln");
    press("KAAA");
    sim().press("cj4/cdu_l/lsk_1l");
    sim().press("cj4/cdu_l/dep_arr");
    bool found = false;
    for (int i = 0; i < 100 && !found; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        found = sim().text("cj4/state/cdu_l/screen").find("RW01") != std::string::npos;
    }
    EXPECT_TRUE(found) << sim().text("cj4/state/cdu_l/screen");
    disable_();
}

TEST_F(PluginTest, WindowDrawsAndClicksOnEveryTab) {
    park();
    ASSERT_EQ(enable_(), 1);
    sim().fly(0.5);
    sim().press("cj4/window/toggle");
    EXPECT_EQ(sim().window_visible, 1);
    const XPLMCreateWindow_t w = sim().window;
    const int width = (w.right - w.left) / 6;
    for (int tab = 0; tab < 6; ++tab) {
        w.handleMouseClickFunc(&sim().window, w.left + tab * width + 5, w.top - 10, xplm_MouseDown,
                               w.refcon);
        w.handleMouseWheelFunc(&sim().window, w.left, w.top, 0, -5, w.refcon);
        sim().drawn.clear();
        w.drawWindowFunc(&sim().window, w.refcon);
        EXPECT_GE(sim().drawn.size(), 8U) << tab;
        for (int y = w.top - 30; y > w.bottom; y -= 15) {
            for (const int x : {w.left + 20, w.right - 20}) {
                w.handleMouseClickFunc(&sim().window, x, y, xplm_MouseDown, w.refcon);
            }
        }
        sim().fly(0.2);
    }
    disable_();
}

TEST_F(PluginTest, EveryCommandIsSafe) {
    park();
    ASSERT_EQ(enable_(), 1);
    EXPECT_GT(sim().commands.size(), 150U);
    for (const auto& entry : std::map<std::string, fake::Command*>(sim().commands)) {
        sim().press(entry.first);
    }
    sim().fly(5.0);
    EXPECT_TRUE(sim().loop_scheduled);
    EXPECT_FALSE(sim().logged("stopped"));
    disable_();
}

TEST_F(PluginTest, SurvivesASimulatorWithoutItsDatarefs) {
    sim().offer_datarefs = false;
    ASSERT_EQ(enable_(), 1);
    sim().fly(5.0);
    EXPECT_TRUE(sim().loop_scheduled);
    EXPECT_TRUE(sim().logged("not found: sim/flightmodel/position/latitude"));
    disable_();
    ASSERT_EQ(enable_(), 1);  // and can be enabled again
    disable_();
}

TEST_F(PluginTest, ReportsMissingData) {
    sim().plugin_path = "/nowhere/cj4_systems/64/lin.xpl";
    EXPECT_EQ(enable_(), 0);
    EXPECT_TRUE(sim().logged("cannot open"));
}

}  // namespace
