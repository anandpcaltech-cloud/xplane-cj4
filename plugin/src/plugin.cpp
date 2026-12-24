// Entry points that X-Plane calls. Everything lives in one Session, created when the plugin is
// enabled and destroyed when it is disabled.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "XPLMDisplay.h"
#include "XPLMMenus.h"
#include "XPLMPlanes.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "cj4/registry.h"
#include "commands.h"
#include "log.h"
#include "navigation.h"
#include "panel_window.h"
#include "publisher.h"
#include "sim_link.h"

namespace cj4::plugin {
namespace {

constexpr double kMomentarySeconds = 0.3;

/// .../cj4_systems/64/win.xpl becomes .../cj4_systems/
std::string pluginRoot() {
    std::array<char, 1024> path{};
    XPLMGetPluginInfo(XPLMGetMyID(), nullptr, path.data(), nullptr, nullptr);
    std::string root(path.data());
    for (int i = 0; i < 2; ++i) root.erase(std::min(root.size(), root.find_last_of("/\\")));
    return root + "/";
}

std::vector<std::string> airportFiles() {
    std::array<char, 1024> path{};
    XPLMGetSystemPath(path.data());
    const std::string root(path.data());
    return {root + "Global Scenery/Global Airports/Earth nav data/apt.dat",
            root + "Resources/default scenery/default apt dat/Earth nav data/apt.dat"};
}

class Session {
  public:
    Session()
        : aircraft_(Breakers::fromFile(pluginRoot() + "data/breakers.csv"), database_),
          registry_(aircraft_),
          publisher_(registry_),
          window_(aircraft_, registry_),
          commands_(makeCommands(aircraft_, [this] { window_.toggle(); })) {
        database_.loadFixes();
        database_.loadRunways(airportFiles());
        const int missing = link_.logMissing();
        log(std::to_string(publisher_.count()) + " datarefs and " +
            std::to_string(commands_.count()) + " commands published, " + std::to_string(missing) +
            " X-Plane datarefs unavailable");
        link_.takeControl(true);

        const int item = XPLMAppendMenuItem(XPLMFindPluginsMenu(), "CJ4 systems", nullptr, 1);
        menu_ = XPLMCreateMenu("CJ4 systems", XPLMFindPluginsMenu(), item, onMenu, this);
        XPLMAppendMenuItem(menu_, "Show or hide window", itemRef(kMenuWindow), 1);
        XPLMAppendMenuItem(menu_, "Cold and dark", itemRef(kMenuCold), 1);
        XPLMAppendMenuItem(menu_, "Ready to taxi", itemRef(kMenuTaxi), 1);
        XPLMAppendMenuItem(menu_, "Clear all failures", itemRef(kMenuClear), 1);

        XPLMCreateFlightLoop_t loop{};
        loop.structSize = sizeof(loop);
        loop.phase = xplm_FlightLoop_Phase_BeforeFlightModel;
        loop.callbackFunc = onFlightLoop;
        loop.refcon = this;
        loop_ = XPLMCreateFlightLoop(&loop);
        XPLMScheduleFlightLoop(loop_, -1.0F, 1);
    }

    ~Session() {
        XPLMDestroyFlightLoop(loop_);
        XPLMDestroyMenu(menu_);
        link_.takeControl(false);
    }
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    /// Starts from the condition X-Plane put the aircraft in after loading it.
    void planeLoaded() { start_pending_ = true; }

  private:
    enum MenuItem : std::intptr_t { kMenuWindow = 1, kMenuCold, kMenuTaxi, kMenuClear };
    static void* itemRef(MenuItem item) { return reinterpret_cast<void*>(item); }

    static float onFlightLoop(float since_last, float /*since_loop*/, int /*counter*/,
                              void* refcon) {
        auto& self = *static_cast<Session*>(refcon);
        try {
            self.frame(since_last);
            return -1.0F;
        } catch (const std::exception& e) {
            log(std::string("stopped: ") + e.what());
            self.link_.takeControl(false);
            return 0.0F;  // hands the aircraft back to X-Plane
        }
    }

    static void onMenu(void* menu_refcon, void* item_refcon) {
        auto& self = *static_cast<Session*>(menu_refcon);
        try {
            self.menu(static_cast<MenuItem>(reinterpret_cast<std::intptr_t>(item_refcon)));
        } catch (const std::exception& e) {
            log(std::string("menu: ") + e.what());
        }
    }

    void menu(MenuItem item) {
        if (item == kMenuWindow) window_.toggle();
        if (item == kMenuCold) aircraft_.coldAndDark();
        if (item == kMenuTaxi) aircraft_.readyToTaxi(env_);
        if (item == kMenuClear) aircraft_.faults().clearAll();
    }

    void frame(double dt) {
        link_.readEnvironment(dt, env_);
        if (start_pending_) start();
        link_.readControls(aircraft_.controls());
        link_.readRadios(aircraft_.state().av);
        link_.readFuel(aircraft_.state().fuel);
        aircraft_.update(dt, env_);
        releaseButtons(dt);
        link_.write(dt, aircraft_);
        speak();
    }

    void start() {
        start_pending_ = false;
        link_.readFuel(aircraft_.state().fuel);
        const bool airborne = !env_.allMainOnGround() && env_.agl_ft > 50.0;
        const bool running = link_.enginesRunning();
        if (airborne) {
            aircraft_.inFlight(env_);
        } else if (running) {
            aircraft_.readyToTaxi(env_);
        } else {
            aircraft_.coldAndDark();
        }
        log(airborne  ? "started in flight"
            : running ? "started with engines running"
                      : "started cold and dark");
    }

    /// The window can press a momentary button but gets no release, so release it here.
    void releaseButtons(double dt) {
        AlertControls& a = aircraft_.controls().alerts;
        held_seconds_ = a.warning_reset || a.caution_reset ? held_seconds_ + dt : 0.0;
        if (held_seconds_ > kMomentarySeconds) a.warning_reset = a.caution_reset = false;
    }

    /// Uses the simulator's voice until recorded sounds exist.
    void speak() {
        const std::string& aural = aircraft_.state().alerts.aural;
        if (aural == spoken_) return;
        spoken_ = aural;
        if (!aural.empty()) XPLMSpeakString(aural.c_str());
    }

    // Order matters: everything below the aircraft holds references to it.
    SimNavDatabase database_;
    Aircraft aircraft_;
    Registry registry_;
    Publisher publisher_;
    PanelWindow window_;
    CommandSet commands_;
    SimLink link_;
    Env env_;
    XPLMFlightLoopID loop_ = nullptr;
    XPLMMenuID menu_ = nullptr;
    bool start_pending_ = true;
    double held_seconds_ = 0.0;
    std::string spoken_;
};

std::unique_ptr<Session>& session() {
    static std::unique_ptr<Session> instance;
    return instance;
}

}  // namespace
}  // namespace cj4::plugin

PLUGIN_API int XPluginStart(char* name, char* signature, char* description) {
    std::snprintf(name, 256, "CJ4 systems");
    std::snprintf(signature, 256, "xplane-cj4.systems");
    std::snprintf(description, 256, "Aircraft systems for an unofficial CJ4 simulation");
    XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
    return 1;
}

PLUGIN_API void XPluginStop() {}

PLUGIN_API int XPluginEnable() {
    try {
        cj4::plugin::session() = std::make_unique<cj4::plugin::Session>();
        return 1;
    } catch (const std::exception& e) {
        cj4::plugin::log(std::string("cannot start: ") + e.what());
        return 0;
    }
}

PLUGIN_API void XPluginDisable() {
    cj4::plugin::session().reset();
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID /*from*/, int message, void* parameter) {
    auto& session = cj4::plugin::session();
    const bool user_aircraft = reinterpret_cast<std::intptr_t>(parameter) == XPLM_USER_AIRCRAFT;
    if (session && message == XPLM_MSG_PLANE_LOADED && user_aircraft) session->planeLoaded();
    if (session && message == XPLM_MSG_AIRPORT_LOADED) session->planeLoaded();
}
