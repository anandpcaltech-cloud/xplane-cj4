// Every switch, knob, lever and handle the crew, passengers or ground staff can move.
// Values are plain ints/doubles so each one can be exported directly as a writable dataref.
#pragma once

#include <array>

#include "cj4/sides.h"

namespace cj4 {

enum GenSwitch : int { kGenReset = -1, kGenOff = 0, kGenOn = 1 };
enum BatterySwitch : int { kBattEmer = -1, kBattOff = 0, kBattOn = 1 };
enum AvionicsSwitch : int { kAvionicsDispatch = -1, kAvionicsOff = 0, kAvionicsOn = 1 };
enum StandbySwitch : int { kStandbyTest = -1, kStandbyOff = 0, kStandbyOn = 1 };
enum EmerLightSwitch : int { kEmerLightsOff = 0, kEmerLightsArm = 1, kEmerLightsOn = 2 };
enum AirSource : int {
    kSourceOff = 0,
    kSourceL = 1,
    kSourceNorm = 2,
    kSourceR = 3,
    kSourceFresh = 4
};
enum FuelTransfer : int { kTransferFromLeft = -1, kTransferOff = 0, kTransferFromRight = 1 };
enum OxygenKnob : int { kOxyCrewOnly = 0, kOxyNorm = 1, kOxyDropMask = 2 };
enum PassLights : int { kPassLightsOff = 0, kPassLightsBelt = 1, kPassLightsSafety = 2 };
enum LandingLights : int {
    kLdgOff = 0,
    kLdgTaxi = 1,
    kLdgLanding = 2,
    kLdgPulse = 3,
    kLdgTcas = 4
};
enum CrewMask : int { kMaskStowed = 0, kMaskNormal = 1, kMask100 = 2, kMaskEmergency = 3 };

/// Throttle lever angles in degrees. The training manual gives 11.5 deg as the angle that several
/// messages use; the detent angles themselves are estimates (EST) until an AFM or rigging figure
/// is available.
inline constexpr double kTlaIdle = 0.0;
inline constexpr double kTlaMessageThreshold = 11.5;
inline constexpr double kTlaCruise = 40.0;
inline constexpr double kTlaClimb = 50.0;
inline constexpr double kTlaTakeoff = 60.0;
inline constexpr double kTlaDetentTolerance = 1.0;

enum BatteryType : int { kLithiumIon = 0, kNickelCadmium = 1, kLeadAcid = 2 };

struct ElectricalControls {
    Pair<int> gen{kGenOff, kGenOff};
    int battery = kBattOff;
    int avionics = kAvionicsOff;
    int standby_display = kStandbyOff;
    bool battery_disconnect = false;
    bool interior_master = true;
    bool battery_connector = true;   ///< manual plug in the battery bay
    bool external_power = false;     ///< ground cart plugged in and running
    int battery_type = kLithiumIon;  ///< installed battery option
};

struct EngineControls {
    Pair<double> tla_deg{kTlaIdle, kTlaIdle};
    Pair<bool> run{false, false};    ///< RUN/STOP switchlight latched to RUN
    Pair<bool> start{false, false};  ///< momentary
    bool starter_disengage = false;  ///< momentary
    Pair<bool> ignition_manual{false, false};
    Pair<bool> fadec_reset{false, false};  ///< momentary
    Pair<bool> toga{false, false};         ///< momentary, one per throttle
};

struct FuelControls {
    Pair<bool> boost_manual{false, false};
    int transfer = kTransferOff;
    // Single-point refuelling panel
    bool refuel_connected = false;
    bool defuel_connected = false;
    double refuel_pressure_psi = 35.0;
    Pair<bool> precheck{false, false};
};

struct FireControls {
    Pair<bool> engine_fire{false, false};  ///< momentary push, toggles the shutoff state
    Pair<bool> bottle{false, false};       ///< momentary
};

struct AirControls {
    int source = kSourceNorm;
    double cockpit_temp = 0.5;  ///< 0 cold .. 1 hot
    double cabin_temp = 0.5;
    bool cabin_temp_remote = false;
    double pilot_fan = 0.5;
    double copilot_fan = 0.5;
    double cabin_fan = 0.5;
    bool compressor_on = false;  ///< CLIMATE CONTROL knob at COMP ON
    bool pressure_standby = false;
    bool cabin_dump = false;
    double destination_elev_ft = 0.0;
    bool destination_elev_set = false;
};

struct IceControls {
    Pair<bool> wing_engine{false, false};
    Pair<bool> engine_only{false, false};
    bool wing_crossflow = false;
    Pair<bool> tail_deice{false, false};
    Pair<bool> pitot_static{false, false};
    bool wing_light = false;
};

struct HydraulicControls {
    Pair<bool> shutoff{false, false};
    double service_fluid = 0.0;  ///< ground service: cubic inches per second added
};

struct GearControls {
    bool handle_down = true;
    bool aux_release = false;    ///< manual uplock release handle pulled
    bool aux_blowdown = false;   ///< red knob pulled
    double pedal_brake_l = 0.0;  ///< 0..1, greater of the two pilots
    double pedal_brake_r = 0.0;
    bool park_brake = false;
    double emergency_brake = 0.0;  ///< 0..1 lever travel
};

struct FlightControls {
    double yoke_pitch = 0.0;         ///< -1..1, nose up positive
    double yoke_roll = 0.0;          ///< -1..1, right positive
    double pedals = 0.0;             ///< -1..1, right positive
    int flap_handle = 0;             ///< 0: 0 deg, 1: 15 deg, 2: 35 deg
    double speedbrake_handle = 0.0;  ///< 0..1
    bool ground_spoiler_detent = false;
    int elevator_trim_pilot = 0;  ///< -1 nose down, +1 nose up
    int elevator_trim_copilot = 0;
    bool secondary_trim_enable = false;
    int elevator_trim_secondary = 0;
    int aileron_trim = 0;  ///< -1 left wing down, +1 right wing down
    int rudder_trim = 0;   ///< -1 nose left, +1 nose right
    bool control_lock = false;
};

struct LightControls {
    double panel = 0.0;  ///< 0 DAY/off .. 1
    double flood = 0.0;
    Pair<double> map{0.0, 0.0};
    Pair<double> pfd_dim{0.8, 0.8};
    Pair<double> mfd_dim{0.8, 0.8};
    bool nav = false;
    bool strobe = false;
    bool beacon = false;
    bool logo = false;
    int landing = kLdgOff;
    int passenger = kPassLightsOff;
    int emergency = kEmerLightsOff;
    bool nose_baggage = false;
    bool tail_baggage = false;
};

struct OxygenControls {
    int knob = kOxyNorm;
    bool supply_cutoff = false;
    Pair<int> crew_mask{kMaskStowed, kMaskStowed};
    Pair<bool> mask_mic{false, false};
};

struct DoorControls {
    bool cabin_open = false;
    bool emergency_exit_open = false;
    Pair<bool> nose_open{false, false};
    bool tail_baggage_open = false;
    bool water_barrier = false;
};

inline constexpr int kPassengerSeats = 9;  ///< 7 cabin seats, optional 8th, belted lavatory seat

struct SeatControls {
    bool occupied = false;
    bool belt_fastened = false;
    bool reading_light = false;
    bool table_light = false;
    bool usb_in_use = false;
    double recline = 0.0;
    bool table_deployed = false;
    int media_channel = 0;  ///< 0 off
    double media_volume = 0.4;
};

struct CabinControls {
    bool entry_switch = false;         ///< momentary, door-frame entry lights
    bool cabin_lights_switch = false;  ///< momentary, client switch panel
    double overhead = 1.0;             ///< requested level 0..1
    double aisle = 1.0;
    double accent = 0.5;       ///< Gen2 sidewall, floor and cup-holder lighting
    double shades = 0.0;       ///< 0 open .. 1 closed
    double temperature = 0.5;  ///< VIP panel, used when the cockpit selects REMOTE
    bool lavatory_light = false;
    bool lavatory_faucet = false;
    bool lavatory_flush = false;
    bool lavatory_door_closed = false;
    bool coffee_maker = false;
    bool galley_outlet_in_use = false;
    bool media_server = true;
    bool wifi = true;
    bool moving_map = true;
    std::array<bool, 2> ac_outlets{false, false};
    int briefing = 0;  ///< momentary, starts passenger briefing N
    std::array<SeatControls, kPassengerSeats> seats{};
};

struct AlertControls {
    bool warning_reset = false;  ///< momentary, either MASTER WARNING RESET
    bool caution_reset = false;  ///< momentary
    int system_test = 0;         ///< see SystemTest in alerts.h
};

struct ReversionControls {
    Pair<bool> pfd{false, false};
    Pair<bool> mfd{false, false};
    Pair<bool> adc{false, false};
    Pair<bool> ahrs{false, false};
    Pair<bool> ahrs_manual{false, false};
    Pair<int> ahrs_slew{0, 0};
};

/// Flight guidance panel, yoke and throttle buttons. Buttons are momentary. Rotary knobs are
/// running counters: add one per click clockwise (or wheel up) and the system reacts to the change.
struct GuidanceControls {
    Pair<bool> fd{false, false};
    bool ap = false;
    bool yd = false;
    bool disc_bar = false;             ///< YD/AP DISC bar, stays down until raised
    Pair<bool> ap_disc{false, false};  ///< red yoke button
    Pair<bool> sync{false, false};
    bool xfr = false;
    bool hdg = false;
    bool nav = false;
    bool appr = false;
    bool bc = false;
    bool alt = false;
    bool vs = false;
    bool vnav = false;
    bool flc = false;
    bool half_bank = false;
    bool heading_push = false;
    bool altitude_push = false;
    bool speed_push = false;
    int heading_knob = 0;
    int altitude_knob = 0;
    int speed_knob = 0;
    int pitch_wheel = 0;
};

struct SurveillanceControls {
    bool flap_override = false;
    bool glideslope_cancel = false;  ///< momentary
    bool terrain_inhibit = false;
    bool steep_approach = false;
    int tcas_mode = 2;  ///< 0 standby, 1 TA only, 2 TA/RA
    int wxr_mode = 0;   ///< 0 standby, 1 on, 2 turbulence, 3 map, 4 test
    double wxr_tilt_deg = 0.0;
};

struct LoadingControls {
    double pilot_lb = 170.0;
    double copilot_lb = 170.0;
    std::array<double, kPassengerSeats> passengers_lb{};
    double nose_baggage_lb = 0.0;
    double cabin_cabinets_lb = 60.0;
    double tail_baggage_lb = 0.0;
};

struct Controls {
    ElectricalControls elec;
    EngineControls eng;
    FuelControls fuel;
    FireControls fire;
    AirControls air;
    IceControls ice;
    HydraulicControls hyd;
    GearControls gear;
    FlightControls flt;
    LightControls lights;
    OxygenControls oxy;
    DoorControls doors;
    CabinControls cabin;
    AlertControls alerts;
    ReversionControls rev;
    GuidanceControls fgp;
    SurveillanceControls surv;
    LoadingControls load;
};

}  // namespace cj4
