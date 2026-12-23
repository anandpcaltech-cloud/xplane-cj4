// Oxygen (PTM chapter 17), lighting (chapter 3), and the passenger cabin.
#pragma once

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

class OxygenSystem {
  public:
    explicit OxygenSystem(Breakers& cb);
    void update(double dt, const Context& c, OxygenState& s);
    /// Seconds of useful consciousness for an unprotected person at a cabin altitude.
    static double usefulConsciousnessSeconds(double cabin_alt_ft);

  private:
    BreakerId control_;
    BreakerId indication_;
};

class LightingSystem {
  public:
    explicit LightingSystem(Breakers& cb);
    void update(double dt, const Context& c, LightState& s);

  private:
    void updateExterior(double dt, const Context& c, LightState& s);
    void updateCockpit(const Context& c, LightState& s);
    void updateEntryAndBaggage(double dt, const Context& c, LightState& s);
    void updateEmergency(double dt, const Context& c, LightState& s);

    BreakerId nav_;
    BreakerId strobe_;
    BreakerId beacon_;
    BreakerId logo_;
    Pair<BreakerId> landing_;
    BreakerId wing_;
    std::array<BreakerId, 3> panel_;
    BreakerId flood_;
    BreakerId map_;
    BreakerId pass_;
    BreakerId entry_;
    BreakerId baggage_;
    RisingEdge entry_button_;
    double entry_seconds_ = 0.0;
    double flash_seconds_ = 0.0;
    double pack_seconds_ = 0.0;
    bool g_switch_ = false;
};

class CabinSystem {
  public:
    explicit CabinSystem(Breakers& cb);
    void update(double dt, const Context& c, CabinState& s);

  private:
    void updatePower(const Context& c, CabinState& s);
    void updateLights(double dt, const Context& c, CabinState& s);
    void updateSeats(const Context& c, CabinState& s);
    void updateGalley(double dt, const Context& c, CabinState& s);
    void updateLavatory(double dt, const Context& c, CabinState& s);
    void updateBriefing(double dt, const Context& c, CabinState& s);
    void updateDoors(const Context& c, CabinState& s);
    void updateComfort(double dt, const Context& c, CabinState& s);

    BreakerId master_;
    BreakerId overhead_;
    BreakerId aisle_;
    BreakerId accent_;
    BreakerId reading_;
    BreakerId lav_light_;
    BreakerId management_;
    BreakerId media_;
    BreakerId wifi_;
    BreakerId usb_;
    BreakerId inverter_;
    BreakerId shades_;
    BreakerId galley_;
    BreakerId water_;
    BreakerId flush_;
    RisingEdge lights_button_;
    RisingEdge flush_button_;
    RisingEdge battery_on_;
    int light_state_ = 0;  ///< 0 off, 1 overhead only, 2 overhead and aisle
    double flush_seconds_ = 0.0;
    int last_briefing_ = 0;
};

}  // namespace cj4
