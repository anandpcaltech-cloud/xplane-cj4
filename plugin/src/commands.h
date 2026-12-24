// X-Plane commands for buttons, keys and joystick switches.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "XPLMUtilities.h"
#include "cj4/aircraft.h"

namespace cj4::plugin {

struct Command {
    std::string name;
    std::string description;
    /// Called with true when the button goes down and false when it is released.
    std::function<void(bool down)> action;
};

std::vector<Command> makeCommands(Aircraft& aircraft, std::function<void()> toggle_window);

class CommandSet {
  public:
    explicit CommandSet(std::vector<Command> commands);
    ~CommandSet();
    CommandSet(const CommandSet&) = delete;
    CommandSet& operator=(const CommandSet&) = delete;
    std::size_t count() const { return commands_.size(); }

  private:
    static int handle(XPLMCommandRef ref, XPLMCommandPhase phase, void* refcon);

    std::vector<Command> commands_;  // never resized after construction: handlers hold pointers
    std::vector<XPLMCommandRef> refs_;
};

}  // namespace cj4::plugin
