#include "commands.h"

#include <algorithm>
#include <array>
#include <exception>
#include <utility>

#include "log.h"

namespace cj4::plugin {
namespace {

class Builder {
  public:
    explicit Builder(Aircraft& aircraft) : aircraft_(aircraft) {}

    /// A button that is true while held.
    void hold(const char* name, const char* text, bool& control) {
        add(name, text, [&control](bool down) { control = down; });
    }
    void toggle(const char* name, const char* text, bool& control) {
        add(name, text, [&control](bool down) {
            if (down) control = !control;
        });
    }
    /// Moves a selector by one position between limits.
    void step(const char* name, const char* text, int& control, int by, int low, int high) {
        add(name, text, [&control, by, low, high](bool down) {
            if (down) control = std::clamp(control + by, low, high);
        });
    }
    /// A running knob counter without limits.
    void click(const char* name, const char* text, int& counter, int by) {
        add(name, text, [&counter, by](bool down) {
            if (down) counter += by;
        });
    }
    /// A spring-loaded switch: `value` while held, 0 when released.
    void spring(const char* name, const char* text, int& control, int value) {
        add(name, text, [&control, value](bool down) { control = down ? value : 0; });
    }
    void add(std::string name, std::string text, std::function<void(bool)> action) {
        list_.push_back({"cj4/" + std::move(name), std::move(text), std::move(action)});
    }
    std::vector<Command> take() { return std::move(list_); }

    void guidance();
    void engines();
    void airframe();
    void cdu(int side, const std::string& prefix);

  private:
    Aircraft& aircraft_;
    std::vector<Command> list_;
};

void Builder::guidance() {
    GuidanceControls& g = aircraft_.controls().fgp;
    hold("fgp/ap", "Autopilot", g.ap);
    hold("fgp/yd", "Yaw damper", g.yd);
    hold("fgp/fd_l", "Flight director, pilot", g.fd[0]);
    hold("fgp/fd_r", "Flight director, copilot", g.fd[1]);
    hold("fgp/xfr", "Transfer flight guidance side", g.xfr);
    hold("fgp/hdg", "Heading mode", g.hdg);
    hold("fgp/nav", "Navigation mode", g.nav);
    hold("fgp/appr", "Approach mode", g.appr);
    hold("fgp/bc", "Back course mode", g.bc);
    hold("fgp/alt", "Altitude hold", g.alt);
    hold("fgp/vs", "Vertical speed mode", g.vs);
    hold("fgp/vnav", "Vertical navigation", g.vnav);
    hold("fgp/flc", "Flight level change", g.flc);
    hold("fgp/half_bank", "Half bank", g.half_bank);
    hold("fgp/heading_push", "Heading knob push to sync", g.heading_push);
    hold("fgp/altitude_push", "Altitude knob push", g.altitude_push);
    hold("fgp/speed_push", "Speed knob push, IAS or Mach", g.speed_push);
    click("fgp/heading_up", "Heading knob clockwise", g.heading_knob, 1);
    click("fgp/heading_down", "Heading knob counterclockwise", g.heading_knob, -1);
    click("fgp/altitude_up", "Altitude knob clockwise", g.altitude_knob, 1);
    click("fgp/altitude_down", "Altitude knob counterclockwise", g.altitude_knob, -1);
    click("fgp/speed_up", "Speed knob clockwise", g.speed_knob, 1);
    click("fgp/speed_down", "Speed knob counterclockwise", g.speed_knob, -1);
    click("fgp/wheel_up", "Pitch wheel nose up", g.pitch_wheel, 1);
    click("fgp/wheel_down", "Pitch wheel nose down", g.pitch_wheel, -1);
    hold("yoke/ap_disconnect", "Yoke autopilot disconnect", g.ap_disc[0]);
    hold("yoke/sync", "Yoke synchronize", g.sync[0]);
}

void Builder::engines() {
    Controls& k = aircraft_.controls();
    hold("engine/start_l", "Start left engine", k.eng.start[0]);
    hold("engine/start_r", "Start right engine", k.eng.start[1]);
    toggle("engine/run_l", "Left engine RUN/STOP", k.eng.run[0]);
    toggle("engine/run_r", "Right engine RUN/STOP", k.eng.run[1]);
    hold("engine/starter_disengage", "Starter disengage", k.eng.starter_disengage);
    hold("engine/toga", "Takeoff and go-around", k.eng.toga[0]);
    hold("fire/engine_l", "Left engine fire button", k.fire.engine_fire[0]);
    hold("fire/engine_r", "Right engine fire button", k.fire.engine_fire[1]);
    hold("fire/bottle_1", "Fire bottle to left engine", k.fire.bottle[0]);
    hold("fire/bottle_2", "Fire bottle to right engine", k.fire.bottle[1]);
    step("elec/battery_up", "Battery switch up", k.elec.battery, 1, kBattEmer, kBattOn);
    step("elec/battery_down", "Battery switch down", k.elec.battery, -1, kBattEmer, kBattOn);
    step("elec/gen_l_up", "Left generator switch up", k.elec.gen[0], 1, kGenReset, kGenOn);
    step("elec/gen_l_down", "Left generator switch down", k.elec.gen[0], -1, kGenReset, kGenOn);
    step("elec/gen_r_up", "Right generator switch up", k.elec.gen[1], 1, kGenReset, kGenOn);
    step("elec/gen_r_down", "Right generator switch down", k.elec.gen[1], -1, kGenReset, kGenOn);
    step("elec/avionics_up", "Avionics switch up", k.elec.avionics, 1, kAvionicsDispatch,
         kAvionicsOn);
    step("elec/avionics_down", "Avionics switch down", k.elec.avionics, -1, kAvionicsDispatch,
         kAvionicsOn);
    toggle("elec/external_power", "Ground power cart", k.elec.external_power);
    toggle("elec/interior_master", "Interior master", k.elec.interior_master);
}

void Builder::airframe() {
    Controls& k = aircraft_.controls();
    hold("alerts/warning_reset", "Master warning reset", k.alerts.warning_reset);
    hold("alerts/caution_reset", "Master caution reset", k.alerts.caution_reset);
    toggle("ice/wing_engine_l", "Left wing and engine anti-ice", k.ice.wing_engine[0]);
    toggle("ice/wing_engine_r", "Right wing and engine anti-ice", k.ice.wing_engine[1]);
    toggle("ice/engine_l", "Left engine anti-ice", k.ice.engine_only[0]);
    toggle("ice/engine_r", "Right engine anti-ice", k.ice.engine_only[1]);
    toggle("ice/tail_l", "Left tail de-ice", k.ice.tail_deice[0]);
    toggle("ice/tail_r", "Right tail de-ice", k.ice.tail_deice[1]);
    toggle("ice/pitot_l", "Left pitot and static heat", k.ice.pitot_static[0]);
    toggle("ice/pitot_r", "Right pitot and static heat", k.ice.pitot_static[1]);
    toggle("gear/emergency_release", "Emergency gear release", k.gear.aux_release);
    toggle("gear/emergency_blowdown", "Emergency gear blowdown", k.gear.aux_blowdown);
    toggle("controls/lock", "Control lock", k.flt.control_lock);
    spring("trim/pitch_up", "Pitch trim nose up", k.flt.elevator_trim_pilot, 1);
    spring("trim/pitch_down", "Pitch trim nose down", k.flt.elevator_trim_pilot, -1);
    spring("trim/roll_left", "Aileron trim left", k.flt.aileron_trim, -1);
    spring("trim/roll_right", "Aileron trim right", k.flt.aileron_trim, 1);
    spring("trim/yaw_left", "Rudder trim left", k.flt.rudder_trim, -1);
    spring("trim/yaw_right", "Rudder trim right", k.flt.rudder_trim, 1);
    toggle("doors/cabin", "Cabin door", k.doors.cabin_open);
    toggle("cabin/coffee", "Coffee maker", k.cabin.coffee_maker);
    hold("cabin/lights", "Cabin lights switch", k.cabin.cabin_lights_switch);
    spring("cabin/briefing", "Play the takeoff briefing", k.cabin.briefing, 1);
}

void Builder::cdu(int side, const std::string& prefix) {
    constexpr std::array<std::pair<const char*, CduKey>, 12> kKeys{{{"msg", CduKey::kMsg},
                                                                    {"dir", CduKey::kDir},
                                                                    {"fpln", CduKey::kFpln},
                                                                    {"legs", CduKey::kLegs},
                                                                    {"dep_arr", CduKey::kDepArr},
                                                                    {"perf", CduKey::kPerf},
                                                                    {"idx", CduKey::kIdx},
                                                                    {"tun", CduKey::kTun},
                                                                    {"exec", CduKey::kExec},
                                                                    {"prev", CduKey::kPrev},
                                                                    {"next", CduKey::kNext},
                                                                    {"clr_del", CduKey::kClrDel}}};
    Aircraft& a = aircraft_;
    for (const auto& entry : kKeys) {
        const CduKey key = entry.second;
        add(prefix + entry.first, "CDU key", [&a, side, key](bool down) {
            if (down) a.cdu(side).press(key);
        });
    }
    constexpr std::string_view kCharacters = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789./-";
    for (const char c : kCharacters) {
        const std::string name = c == '.'   ? "dot"
                                 : c == '/' ? "slash"
                                 : c == '-' ? "minus"
                                            : std::string(1, c);
        add(prefix + "char_" + name, "CDU character", [&a, side, c](bool down) {
            if (down) a.cdu(side).type(c);
        });
    }
    for (std::size_t row = 0; row < Cdu::kLineKeys; ++row) {
        for (const bool right : {false, true}) {
            add(prefix + "lsk_" + std::to_string(row + 1) + (right ? "r" : "l"),
                "CDU line select key", [&a, side, right, row](bool down) {
                    if (down) a.cdu(side).lineSelect(right, row);
                });
        }
    }
}

}  // namespace

std::vector<Command> makeCommands(Aircraft& aircraft, std::function<void()> toggle_window) {
    Builder b(aircraft);
    b.guidance();
    b.engines();
    b.airframe();
    b.cdu(kLeft, "cdu_l/");
    b.cdu(kRight, "cdu_r/");
    b.add("window/toggle", "Show or hide the systems window",
          [toggle = std::move(toggle_window)](bool down) {
              if (down) toggle();
          });
    return b.take();
}

CommandSet::CommandSet(std::vector<Command> commands) : commands_(std::move(commands)) {
    refs_.reserve(commands_.size());
    for (Command& c : commands_) {
        refs_.push_back(XPLMCreateCommand(c.name.c_str(), c.description.c_str()));
        XPLMRegisterCommandHandler(refs_.back(), handle, 1, &c);
    }
}

CommandSet::~CommandSet() {
    for (std::size_t i = 0; i < refs_.size(); ++i) {
        XPLMUnregisterCommandHandler(refs_[i], handle, 1, &commands_[i]);
    }
}

int CommandSet::handle(XPLMCommandRef /*ref*/, XPLMCommandPhase phase, void* refcon) {
    if (phase == xplm_CommandContinue) return 0;
    const auto& command = *static_cast<const Command*>(refcon);
    try {
        command.action(phase == xplm_CommandBegin);
    } catch (const std::exception& e) {
        log(command.name + ": " + e.what());
    }
    return 0;  // the command is ours, and nobody else needs to see it
}

}  // namespace cj4::plugin
