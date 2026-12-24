#pragma once

#include <string>

#include "XPLMUtilities.h"

namespace cj4::plugin {

inline void log(const std::string& text) {
    XPLMDebugString(("cj4_systems: " + text + "\n").c_str());
}

}  // namespace cj4::plugin
