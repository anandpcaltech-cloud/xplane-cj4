#include <algorithm>
#include <cmath>

#include "cj4/cabin_systems.h"

namespace cj4 {
namespace {
// The breakers and the media equipment are assumptions: the training manual only describes the
// lights and switch panels. Every value below is an estimate.
constexpr double kFadeSeconds = 0.8;
constexpr double kShadeSeconds = 6.0;
constexpr double kBrewC = 92.0;
constexpr double kBrewTau = 180.0;
constexpr double kFaucetGpm = 0.35;
constexpr double kFlushSeconds = 8.0;
constexpr double kFlushGallons = 0.15;
constexpr double kBriefingSeconds = 75.0;
constexpr int kLightsOverhead = 1;
constexpr int kLightsAll = 2;

double fade(double level, double target, double dt) {
    return approach(level, target, 1.0 / kFadeSeconds, dt);
}
}  // namespace

CabinSystem::CabinSystem(Breakers& cb)
    : master_(cb.claim("INT_MASTER")),
      overhead_(cb.claim("CABIN_OVHD_LT")),
      aisle_(cb.claim("CABIN_AISLE_LT")),
      accent_(cb.claim("CABIN_ACCENT_LT")),
      reading_(cb.claim("READING_LT")),
      lav_light_(cb.claim("LAV_LT")),
      management_(cb.claim("CABIN_MGMT")),
      media_(cb.claim("CABIN_MEDIA")),
      wifi_(cb.claim("CABIN_WIFI")),
      usb_(cb.claim("CABIN_USB")),
      inverter_(cb.claim("CABIN_AC")),
      shades_(cb.claim("SHADES")),
      galley_(cb.claim("GALLEY")),
      water_(cb.claim("LAV_WATER")),
      flush_(cb.claim("LAV_FLUSH")) {}

void CabinSystem::update(double dt, const Context& c, CabinState& s) {
    updatePower(c, s);
    updateLights(dt, c, s);
    updateSeats(c, s);
    updateGalley(dt, c, s);
    updateLavatory(dt, c, s);
    updateBriefing(dt, c, s);
    updateDoors(c, s);
    updateComfort(dt, c, s);
}

void CabinSystem::updatePower(const Context& c, CabinState& s) {
    s.powered = c.ctl.elec.interior_master && c.cb.use(master_);
    const bool panels = s.powered && c.cb.use(management_);
    s.media_online = panels && c.ctl.cabin.media_server && c.cb.use(media_);
    s.wifi_online = panels && c.ctl.cabin.wifi && c.cb.use(wifi_);
    s.map_online = s.media_online && c.ctl.cabin.moving_map && c.st.fms.position_valid;
}

void CabinSystem::updateLights(double dt, const Context& c, CabinState& s) {
    // Battery ON brings the overhead lights up by themselves; the first push of the client switch
    // turns everything off and the next one brings back the overhead lights only (PTM 3-2).
    if (battery_on_.update(s.powered && c.ctl.elec.battery == kBattOn)) light_state_ = kLightsAll;
    if (lights_button_.update(c.ctl.cabin.cabin_lights_switch)) {
        light_state_ = light_state_ != 0 ? 0 : kLightsOverhead;
    }
    const CabinControls& cabin = c.ctl.cabin;
    const double overhead = light_state_ >= kLightsOverhead ? cabin.overhead : 0.0;
    const double aisle = light_state_ == kLightsAll ? cabin.aisle : 0.0;
    const bool overhead_on = s.powered && c.cb.use(overhead_, overhead);
    const bool aisle_on = s.powered && c.cb.use(aisle_, aisle);
    const bool accent_on = s.powered && c.cb.use(accent_, cabin.accent);
    s.overhead = fade(s.overhead, overhead_on ? overhead : 0.0, dt);
    s.aisle = fade(s.aisle, aisle_on ? aisle : 0.0, dt);
    if (c.st.lights.emergency_on) s.aisle = std::max(s.aisle, 0.5);
    s.accent = fade(s.accent, accent_on ? cabin.accent : 0.0, dt);

    const bool moving = std::abs(s.shades - cabin.shades) > 0.005;
    if (s.powered && moving && c.cb.use(shades_)) {
        s.shades = approach(s.shades, clamp01(cabin.shades), 1.0 / kShadeSeconds, dt);
    }
}

void CabinSystem::updateSeats(const Context& c, CabinState& s) {
    s.unbelted_passengers = 0;
    const double per_seat = 1.0 / kPassengerSeats;
    for (std::size_t i = 0; i < s.seats.size(); ++i) {
        const SeatControls& ctl = c.ctl.cabin.seats[i];
        SeatState& seat = s.seats[i];
        const double lights = (ctl.reading_light ? 0.5 : 0.0) + (ctl.table_light ? 0.5 : 0.0);
        const bool lit = s.powered && lights > 0.0 && c.cb.use(reading_, lights * per_seat);
        const bool emergency = c.st.lights.emergency_on;  // battery packs feed two table lights
        const bool entry = c.st.lights.entry && i == 5;   // seat 6 lights with the entry switch
        seat.reading_light =
            (lit && ctl.reading_light) || (emergency && i == 6) || entry ? 1.0 : 0.0;
        seat.table_light = (lit && ctl.table_light) || (emergency && i == 5) ? 1.0 : 0.0;
        seat.usb_power = s.powered && c.cb.use(usb_, ctl.usb_in_use ? per_seat : 0.1 * per_seat);
        seat.media_playing = s.media_online && ctl.media_channel > 0 && s.briefing == 0;
        seat.oxygen_mask = c.st.oxy.masks_dropped;
        if (ctl.occupied && !ctl.belt_fastened) ++s.unbelted_passengers;
    }
    const int outlets = (c.ctl.cabin.ac_outlets[0] ? 1 : 0) + (c.ctl.cabin.ac_outlets[1] ? 1 : 0);
    s.ac_power = s.powered && c.cb.use(inverter_, 0.05 + 0.475 * outlets);
}

void CabinSystem::updateGalley(double dt, const Context& c, CabinState& s) {
    const bool brewing = c.ctl.cabin.coffee_maker;
    const double demand = 0.05 + (brewing && s.coffee_temp_c < kBrewC - 1.0 ? 0.6 : 0.0) +
                          (c.ctl.cabin.galley_outlet_in_use ? 0.3 : 0.0);
    s.galley_powered = s.powered && c.cb.use(galley_, demand);
    const bool heating = brewing && s.galley_powered;
    s.coffee_temp_c = lag(s.coffee_temp_c, heating ? kBrewC + 4.0 : c.st.ecs.cabin_temp_c,
                          heating ? kBrewTau : 1800.0, dt);
    s.coffee_temp_c = std::min(s.coffee_temp_c, kBrewC);
    s.coffee_ready = s.coffee_temp_c > 80.0;
}

void CabinSystem::updateLavatory(double dt, const Context& c, CabinState& s) {
    const CabinControls& cabin = c.ctl.cabin;
    const bool light = cabin.lavatory_light || c.st.lights.overwing_exit;
    const bool light_on = light && s.powered && c.cb.use(lav_light_);
    const bool from_entry = c.st.lights.entry || c.st.lights.emergency_on;
    s.lavatory_light = light_on || from_entry ? 1.0 : 0.0;

    s.faucet_running = cabin.lavatory_faucet && s.water_gal > 0.0 && s.powered && c.cb.use(water_);
    if (s.faucet_running) s.water_gal = std::max(0.0, s.water_gal - kFaucetGpm * dt / 60.0);

    if (flush_button_.update(cabin.lavatory_flush) && s.powered && c.cb.powered(flush_)) {
        flush_seconds_ = kFlushSeconds;
    }
    s.flushing = flush_seconds_ > 0.0 && s.powered && c.cb.use(flush_);
    if (s.flushing) {
        flush_seconds_ -= dt;
        s.waste_gal += kFlushGallons * dt / kFlushSeconds;
    }
}

void CabinSystem::updateBriefing(double dt, const Context& c, CabinState& s) {
    const int request = c.ctl.cabin.briefing;
    if (request != last_briefing_ && request > 0 && s.media_online) {
        s.briefing = request;
        s.briefing_seconds_left = kBriefingSeconds;
    }
    last_briefing_ = request;
    if (s.briefing == 0) return;
    s.briefing_seconds_left -= dt;
    if (s.briefing_seconds_left <= 0.0 || !s.media_online) {
        s.briefing = 0;
        s.briefing_seconds_left = 0.0;
    }
}

void CabinSystem::updateDoors(const Context& c, CabinState& s) {
    // Differential pressure holds the plug-type doors shut.
    const bool pressurized = c.st.press.diff_psi > 0.25;
    if (!pressurized || !c.ctl.doors.cabin_open) s.cabin_door_open = c.ctl.doors.cabin_open;
    if (!pressurized || !c.ctl.doors.emergency_exit_open) {
        s.emergency_exit_open = c.ctl.doors.emergency_exit_open;
    }
    s.nose_door_open = c.ctl.doors.nose_open;
    s.tail_door_open = c.ctl.doors.tail_baggage_open;
}

void CabinSystem::updateComfort(double dt, const Context& c, CabinState& s) {
    double score = 1.0;
    score -= clamp01((std::abs(c.st.ecs.cabin_temp_c - 22.0) - 2.0) / 10.0) * 0.4;
    score -= clamp01((std::abs(c.st.press.cabin_rate_fpm) - 500.0) / 2000.0) * 0.3;
    score -= clamp01((std::abs(c.env.load_factor - 1.0) - 0.15) / 0.8) * 0.5;
    score -= clamp01((std::abs(c.env.roll_deg) - 30.0) / 30.0) * 0.3;
    score -= clamp01((c.st.press.cabin_alt_ft - 8000.0) / 6000.0) * 0.4;
    s.comfort = lag(s.comfort, clamp01(score), 20.0, dt);
}

}  // namespace cj4
