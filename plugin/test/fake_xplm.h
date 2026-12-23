// The parts of X-Plane that the plugin talks to, reduced to tables that a test can inspect.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "XPLMDataAccess.h"
#include "XPLMDisplay.h"
#include "XPLMMenus.h"
#include "XPLMNavigation.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

namespace fake {

struct DataRef {
    std::string name;
    XPLMDataTypeID types = xplmType_Unknown;
    std::vector<double> values;  ///< simulator-owned storage
    bool plugin_owned = false;
    XPLMGetDatad_f read = nullptr;
    XPLMSetDatad_f write = nullptr;
    XPLMGetDatab_f read_bytes = nullptr;
    void* refcon = nullptr;
};

struct Command {
    XPLMCommandCallback_f handler = nullptr;
    void* refcon = nullptr;
};

struct NavAid {
    XPLMNavType type;
    std::string ident;
    float lat, lon, height_m;
};

struct Simulator {
    bool offer_datarefs = true;  ///< false: every X-Plane dataref lookup fails
    std::map<std::string, DataRef*> refs;
    std::map<std::string, Command*> commands;
    std::vector<NavAid> navaids;
    std::vector<std::string> log;
    std::vector<std::string> spoken;
    std::vector<std::string> drawn;
    XPLMCreateFlightLoop_t loop{};
    bool loop_scheduled = false;
    XPLMCreateWindow_t window{};
    int window_visible = 0;
    XPLMMenuHandler_f menu_handler = nullptr;
    void* menu_refcon = nullptr;
    std::string plugin_path;
    std::string system_path;
    double terrain_m = 0.0;

    double get(const std::string& name, std::size_t index = 0) const;
    void set(const std::string& name, double value, std::size_t index = 0);
    std::string text(const std::string& name) const;
    void press(const std::string& command);
    /// Runs the plugin's flight loop for some simulated seconds at 40 frames per second.
    void fly(double seconds);
    bool logged(const std::string& part) const;
    void reset();
};

Simulator& sim();

}  // namespace fake
