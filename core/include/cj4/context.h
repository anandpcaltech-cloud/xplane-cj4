// The view of the aircraft handed to every system on every step.
#pragma once

#include "cj4/breakers.h"
#include "cj4/controls.h"
#include "cj4/env.h"
#include "cj4/faults.h"
#include "cj4/state.h"

namespace cj4 {

struct Context {
    const Env& env;
    const Controls& ctl;
    const Faults& flt;
    const SystemState& st;
    Breakers& cb;
};

}  // namespace cj4
