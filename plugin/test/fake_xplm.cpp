#include "fake_xplm.h"

#include <cstring>
#include <stdexcept>

#include "XPLMGraphics.h"
#include "XPLMPlugin.h"
#include "XPLMScenery.h"

namespace fake {
namespace {

/// The types X-Plane gives the datarefs that are not plain floats.
XPLMDataTypeID typeOf(const std::string& name) {
    static const std::map<std::string, XPLMDataTypeID> kTypes{
        {"sim/flightmodel/position/latitude", xplmType_Double},
        {"sim/flightmodel/position/longitude", xplmType_Double},
        {"sim/flightmodel/position/elevation", xplmType_Double},
        {"sim/flightmodel2/gear/on_ground", xplmType_IntArray},
        {"sim/flightmodel2/gear/tire_rotation_speed_rad_sec", xplmType_FloatArray},
        {"sim/flightmodel2/gear/deploy_ratio", xplmType_FloatArray},
        {"sim/flightmodel/engine/ENGN_N1_", xplmType_FloatArray},
        {"sim/flightmodel/engine/ENGN_running", xplmType_IntArray},
        {"sim/flightmodel/engine/ENGN_thro_use", xplmType_FloatArray},
        {"sim/flightmodel/weight/m_fuel", xplmType_FloatArray},
        {"sim/cockpit2/engine/actuators/throttle_ratio", xplmType_FloatArray},
        {"sim/cockpit2/controls/gear_handle_down", xplmType_Int},
        {"sim/cockpit2/tcas/targets/position/lat", xplmType_FloatArray},
        {"sim/cockpit2/tcas/targets/position/lon", xplmType_FloatArray},
        {"sim/cockpit2/tcas/targets/position/ele", xplmType_FloatArray},
        {"sim/cockpit2/tcas/targets/position/vertical_speed", xplmType_FloatArray}};
    const auto it = kTypes.find(name);
    return it == kTypes.end() ? xplmType_Float : it->second;
}

DataRef& ref(XPLMDataRef handle) {
    return *static_cast<DataRef*>(handle);
}

double read(XPLMDataRef handle, std::size_t index = 0) {
    DataRef& r = ref(handle);
    return r.plugin_owned ? r.read(r.refcon) : r.values.at(index);
}
void store(XPLMDataRef handle, double value, std::size_t index = 0) {
    DataRef& r = ref(handle);
    if (!r.plugin_owned) {
        r.values.at(index) = value;
    } else if (r.write != nullptr) {
        r.write(r.refcon, value);
    }
}

}  // namespace

Simulator& sim() {
    static Simulator instance;
    return instance;
}

double Simulator::get(const std::string& name, std::size_t index) const {
    return read(refs.at(name), index);
}
void Simulator::set(const std::string& name, double value, std::size_t index) {
    store(XPLMFindDataRef(name.c_str()), value, index);
}
std::string Simulator::text(const std::string& name) const {
    const DataRef& r = *refs.at(name);
    std::string out(static_cast<std::size_t>(r.read_bytes(r.refcon, nullptr, 0, 0)), ' ');
    r.read_bytes(r.refcon, out.data(), 0, static_cast<int>(out.size()));
    return out;
}
void Simulator::press(const std::string& command) {
    const Command& c = *commands.at(command);
    c.handler(nullptr, xplm_CommandBegin, c.refcon);
    fly(0.1);
    c.handler(nullptr, xplm_CommandEnd, c.refcon);
    fly(0.1);
}
void Simulator::fly(double seconds) {
    constexpr float kFrame = 0.025F;
    for (double t = 0.0; t < seconds && loop_scheduled; t += kFrame) {
        loop_scheduled = loop.callbackFunc(kFrame, kFrame, 0, loop.refcon) != 0.0F;
    }
}
bool Simulator::logged(const std::string& part) const {
    for (const std::string& line : log) {
        if (line.find(part) != std::string::npos) return true;
    }
    return false;
}
void Simulator::reset() {
    for (auto& entry : refs) delete entry.second;
    for (auto& entry : commands) delete entry.second;
    *this = Simulator{};
}

}  // namespace fake

using fake::sim;

// NOLINTBEGIN(readability-named-parameter)
XPLM_API XPLMDataRef XPLMFindDataRef(const char* name) {
    const auto it = sim().refs.find(name);
    if (it != sim().refs.end()) return it->second;
    if (!sim().offer_datarefs) return nullptr;
    auto* r = new fake::DataRef;
    r->name = name;
    r->types = fake::typeOf(name);
    r->values.assign(64, 0.0);
    sim().refs[name] = r;
    return r;
}
XPLM_API XPLMDataTypeID XPLMGetDataRefTypes(XPLMDataRef r) {
    return fake::ref(r).types;
}
XPLM_API int XPLMCanWriteDataRef(XPLMDataRef) {
    return 1;
}
XPLM_API int XPLMGetDatai(XPLMDataRef r) {
    return static_cast<int>(fake::read(r));
}
XPLM_API float XPLMGetDataf(XPLMDataRef r) {
    return static_cast<float>(fake::read(r));
}
XPLM_API double XPLMGetDatad(XPLMDataRef r) {
    return fake::read(r);
}
XPLM_API void XPLMSetDatai(XPLMDataRef r, int v) {
    fake::store(r, v);
}
XPLM_API void XPLMSetDataf(XPLMDataRef r, float v) {
    fake::store(r, v);
}
XPLM_API void XPLMSetDatad(XPLMDataRef r, double v) {
    fake::store(r, v);
}
XPLM_API int XPLMGetDatavi(XPLMDataRef r, int* out, int offset, int max) {
    for (int i = 0; i < max; ++i) {
        out[i] = static_cast<int>(fake::read(r, static_cast<std::size_t>(offset + i)));
    }
    return max;
}
XPLM_API int XPLMGetDatavf(XPLMDataRef r, float* out, int offset, int max) {
    for (int i = 0; i < max; ++i) {
        out[i] = static_cast<float>(fake::read(r, static_cast<std::size_t>(offset + i)));
    }
    return max;
}
XPLM_API void XPLMSetDatavi(XPLMDataRef r, int* in, int offset, int count) {
    for (int i = 0; i < count; ++i) fake::store(r, in[i], static_cast<std::size_t>(offset + i));
}
XPLM_API void XPLMSetDatavf(XPLMDataRef r, float* in, int offset, int count) {
    for (int i = 0; i < count; ++i) fake::store(r, in[i], static_cast<std::size_t>(offset + i));
}
XPLM_API XPLMDataRef XPLMRegisterDataAccessor(
    const char* name, XPLMDataTypeID types, int, XPLMGetDatai_f, XPLMSetDatai_f, XPLMGetDataf_f,
    XPLMSetDataf_f, XPLMGetDatad_f read, XPLMSetDatad_f write, XPLMGetDatavi_f, XPLMSetDatavi_f,
    XPLMGetDatavf_f, XPLMSetDatavf_f, XPLMGetDatab_f bytes, XPLMSetDatab_f, void* refcon, void*) {
    if (sim().refs.count(name) != 0) throw std::logic_error(std::string("twice: ") + name);
    auto* r = new fake::DataRef{name, types, {}, true, read, write, bytes, refcon};
    sim().refs[name] = r;
    return r;
}
XPLM_API void XPLMUnregisterDataAccessor(XPLMDataRef handle) {
    auto* r = static_cast<fake::DataRef*>(handle);
    sim().refs.erase(r->name);
    delete r;
}

XPLM_API XPLMCommandRef XPLMCreateCommand(const char* name, const char*) {
    auto*& c = sim().commands[name];
    if (c == nullptr) c = new fake::Command;
    return c;
}
XPLM_API void XPLMRegisterCommandHandler(XPLMCommandRef ref, XPLMCommandCallback_f handler, int,
                                         void* refcon) {
    *static_cast<fake::Command*>(ref) = {handler, refcon};
}
XPLM_API void XPLMUnregisterCommandHandler(XPLMCommandRef ref, XPLMCommandCallback_f, int, void*) {
    static_cast<fake::Command*>(ref)->handler = nullptr;
}
XPLM_API void XPLMDebugString(const char* text) {
    sim().log.emplace_back(text);
}
XPLM_API void XPLMSpeakString(const char* text) {
    sim().spoken.emplace_back(text);
}
XPLM_API void XPLMGetSystemPath(char* out) {
    std::strcpy(out, sim().system_path.c_str());
}

XPLM_API XPLMPluginID XPLMGetMyID(void) {
    return 1;
}
XPLM_API void XPLMGetPluginInfo(XPLMPluginID, char*, char* path, char*, char*) {
    std::strcpy(path, sim().plugin_path.c_str());
}
XPLM_API void XPLMEnableFeature(const char*, int) {}

XPLM_API XPLMFlightLoopID XPLMCreateFlightLoop(XPLMCreateFlightLoop_t* p) {
    sim().loop = *p;
    return &sim().loop;
}
XPLM_API void XPLMScheduleFlightLoop(XPLMFlightLoopID, float, int) {
    sim().loop_scheduled = true;
}
XPLM_API void XPLMDestroyFlightLoop(XPLMFlightLoopID) {
    sim().loop_scheduled = false;
}

XPLM_API XPLMWindowID XPLMCreateWindowEx(XPLMCreateWindow_t* p) {
    sim().window = *p;
    return &sim().window;
}
XPLM_API void XPLMDestroyWindow(XPLMWindowID) {
    sim().window = {};
}
XPLM_API void XPLMSetWindowTitle(XPLMWindowID, const char*) {}
XPLM_API void XPLMGetScreenBoundsGlobal(int* left, int* top, int* right, int* bottom) {
    if (left != nullptr) *left = 0;
    if (top != nullptr) *top = 1080;
    if (right != nullptr) *right = 1920;
    if (bottom != nullptr) *bottom = 0;
}
XPLM_API void XPLMGetWindowGeometry(XPLMWindowID, int* left, int* top, int* right, int* bottom) {
    *left = sim().window.left;
    *top = sim().window.top;
    *right = sim().window.right;
    *bottom = sim().window.bottom;
}
XPLM_API int XPLMGetWindowIsVisible(XPLMWindowID) {
    return sim().window_visible;
}
XPLM_API void XPLMSetWindowIsVisible(XPLMWindowID, int visible) {
    sim().window_visible = visible;
}
XPLM_API void XPLMTakeKeyboardFocus(XPLMWindowID) {}
XPLM_API void XPLMSetGraphicsState(int, int, int, int, int, int, int) {}
XPLM_API void XPLMDrawString(float*, int, int, const char* text, int*, XPLMFontID) {
    sim().drawn.emplace_back(text);
}

XPLM_API XPLMMenuID XPLMFindPluginsMenu(void) {
    return nullptr;
}
XPLM_API XPLMMenuID XPLMCreateMenu(const char*, XPLMMenuID, int, XPLMMenuHandler_f handler,
                                   void* refcon) {
    sim().menu_handler = handler;
    sim().menu_refcon = refcon;
    return &sim();
}
XPLM_API void XPLMDestroyMenu(XPLMMenuID) {
    sim().menu_handler = nullptr;
}
XPLM_API int XPLMAppendMenuItem(XPLMMenuID, const char*, void*, int) {
    return 0;
}

XPLM_API XPLMNavRef XPLMGetFirstNavAid(void) {
    return sim().navaids.empty() ? XPLM_NAV_NOT_FOUND : 0;
}
XPLM_API XPLMNavRef XPLMGetNextNavAid(XPLMNavRef ref) {
    return ref + 1 < static_cast<int>(sim().navaids.size()) ? ref + 1 : XPLM_NAV_NOT_FOUND;
}
XPLM_API void XPLMGetNavAidInfo(XPLMNavRef ref, XPLMNavType* type, float* lat, float* lon,
                                float* height, int*, float*, char* ident, char*, char*) {
    const fake::NavAid& n = sim().navaids.at(static_cast<std::size_t>(ref));
    *type = n.type;
    *lat = n.lat;
    *lon = n.lon;
    *height = n.height_m;
    std::strcpy(ident, n.ident.c_str());
}

XPLM_API XPLMProbeRef XPLMCreateProbe(XPLMProbeType) {
    return &sim();
}
XPLM_API void XPLMDestroyProbe(XPLMProbeRef) {}
XPLM_API XPLMProbeResult XPLMProbeTerrainXYZ(XPLMProbeRef, float x, float, float z,
                                             XPLMProbeInfo_t* info) {
    info->locationX = x;
    info->locationY = static_cast<float>(sim().terrain_m);
    info->locationZ = z;
    return xplm_ProbeHitTerrain;
}
XPLM_API void XPLMWorldToLocal(double lat, double lon, double alt, double* x, double* y,
                               double* z) {
    *x = lon;
    *y = alt;
    *z = lat;
}
XPLM_API void XPLMLocalToWorld(double x, double y, double z, double* lat, double* lon,
                               double* alt) {
    *lat = z;
    *lon = x;
    *alt = y;
}
// NOLINTEND(readability-named-parameter)
