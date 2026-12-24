// Shared state of every aircraft system. Each struct is written by one system only and may be read
// by all of them; values from systems that run later in a step are one step (20 ms) old.
#pragma once

#include <array>
#include <string>
#include <string_view>
#include <vector>

#include "cj4/breakers.h"
#include "cj4/controls.h"
#include "cj4/sides.h"

namespace cj4 {

struct ElectricalState {
    std::array<double, kBusCount> volts{};
    Pair<bool> gen_online{false, false};  ///< power relay closed
    Pair<bool> gen_field{false, false};   ///< field relay closed, needs RESET once open
    Pair<double> gen_volts{0.0, 0.0};
    Pair<double> gen_amps{0.0, 0.0};
    Pair<double> gen_limit_amps{0.0, 0.0};
    Pair<bool> gen_overcurrent{false, false};
    Pair<bool> start_relay{false, false};
    Pair<double> starter_torque{0.0, 0.0};  ///< 0..1 of nominal cranking torque
    Pair<double> starter_amps{0.0, 0.0};
    Pair<bool> alt_online{false, false};
    Pair<bool> windshield_ac{false, false};  ///< alternator output reaching the controller
    bool tru_online = false;
    double tru_amps = 0.0;
    bool converted_power = false;  ///< running on the converter after a dual gen failure
    bool battery_only = false;
    bool battery_relay = false;
    bool ext_power_online = false;
    Pair<bool> limiter_open{false, false};
    double batt_volts = 0.0;
    double batt_amps = 0.0;  ///< positive is charging
    double batt_temp_c = 15.0;
    double batt_charge = 1.0;  ///< 0..1
    int batt_failed_modules = 0;
    bool batt_monitored = false;   ///< battery sensors powered, needed by its messages
    double batt_starts = 0.0;      ///< battery-start equivalents in the last hour
    double emer_light_pack = 1.0;  ///< charge of the three emergency light packs
};

struct FuelState {
    Pair<double> tank_lb{1000.0, 1000.0};
    Pair<double> hopper_lb{60.0, 60.0};  ///< part of tank_lb
    Pair<double> indicated_lb{1000.0, 1000.0};
    Pair<bool> quantity_valid{false, false};
    Pair<double> temp_c{15.0, 15.0};
    Pair<double> pressure_psi{0.0, 0.0};
    Pair<bool> boost_on{false, false};
    Pair<bool> boost_auto_low_pressure{false, false};
    Pair<bool> pressure_low{false, false};
    Pair<bool> low_float{false, false};  ///< raw float switch
    Pair<bool> low_annunciator{false, false};
    Pair<bool> filter_bypass{false, false};
    Pair<double> firewall_valve{1.0, 1.0};  ///< 1 open
    double transfer_valve = 0.0;
    double transfer_lb_min = 0.0;
    Pair<double> refuel_lb_min{0.0, 0.0};
    Pair<bool> refuel_valve_open{false, false};
};

enum class EngineMode : int { kOff, kCranking, kLightOff, kRunning, kWindmilling, kFlameout };

struct EngineState {
    EngineMode mode = EngineMode::kOff;
    double n1 = 0.0;
    double n2 = 0.0;
    double itt_c = 15.0;
    double fuel_flow_pph = 0.0;
    double oil_press_psi = 0.0;
    double oil_temp_c = 15.0;
    double oil_quarts = 5.65;
    double n1_target = 0.0;
    double n1_bug = 0.0;
    double thrust_fraction = 0.0;  ///< 0..1 of takeoff thrust
    double bleed_psi = 0.0;        ///< HP bleed available to the pneumatic systems
    double bleed_demand = 0.0;     ///< 0..1, sum of what the pneumatic systems draw
    double acc_n2 = 0.0;           ///< accessory gearbox speed
    bool running = false;
    bool failed = false;   ///< ENGINE FAILED logic
    bool secured = false;  ///< RUN/STOP at STOP
    bool ignition = false;
    int fadec_channel = 0;  ///< 0 A, 1 B
    Pair<bool> fadec_ok{false, false};
    bool fadec_fault = false;
    int detent = 0;  ///< 0 none, 1 CRU, 2 CLB, 3 TO
    bool accel_bleed_open = true;
    bool oil_press_low = false;
    bool oil_filter_bypass = false;
    int itt_color = 0;  ///< 0 normal, 1 amber, 2 red
    int n1_color = 0;
    int n2_color = 0;
    int oil_press_color = 0;
    int oil_temp_color = 0;
    bool start_abort_advised = false;
    double hours = 0.0;
    int cycles = 0;
};

struct FireState {
    Pair<bool> warning{false, false};
    Pair<bool> shutoff_commanded{false, false};
    Pair<bool> bottle_armed{false, false};
    Pair<bool> fire_active{false, false};  ///< the fire itself, not the indication
    double bottle_charge = 1.0;            ///< fraction of service pressure
    bool bottle_low = false;
    bool bottle_used_by_pilot = false;
    Pair<bool> smoke{false, false};  ///< forward, aft
    Pair<bool> detector_ok{false, false};
};

struct BleedState {
    Pair<double> ecs_valve{0.0, 0.0};  ///< 0 closed .. 1 regulating
    Pair<double> ecs_psi{0.0, 0.0};
    double service_air_psi = 0.0;
    Pair<bool> pylon_leak{false, false};
    Pair<bool> wing_leak{false, false};
    bool tailcone_leak = false;
    bool fresh_air_blower = false;
    bool source_not_norm = false;
    Pair<bool> leak_shutoff{false, false};  ///< automatic closure of that side's valves
    bool wing_leak_shutoff = false;
    Pair<bool> monitor_fail{false, false};
};

struct IceState {
    Pair<double> wing_valve{0.0, 0.0};
    Pair<double> engine_valve{0.0, 0.0};
    double crossflow_valve = 0.0;
    Pair<double> wing_temp_c{15.0, 15.0};
    Pair<double> wing_supply_temp_c{15.0, 15.0};
    Pair<double> inlet_temp_c{15.0, 15.0};
    Pair<double> windshield_temp_c{15.0, 15.0};
    Pair<bool> wing_cold_cyan{false, false};
    Pair<bool> wing_cold_amber{false, false};
    Pair<bool> wing_overtemp{false, false};
    Pair<bool> engine_cold_cyan{false, false};
    Pair<bool> engine_cold_amber{false, false};
    Pair<bool> wing_on{false, false};
    Pair<bool> engine_on{false, false};
    Pair<bool> windshield_heat_fail{false, false};
    Pair<bool> windshield_overtemp{false, false};
    std::array<bool, 3> pitot_cold{false, false, false};  ///< L, R, STBY: heat not drawing
    std::array<double, 3> pitot_ice{0.0, 0.0, 0.0};       ///< 0 clear .. 1 blocked
    bool aoa_heat_fail = false;
    Pair<bool> t2_heat_fail{false, false};
    Pair<double> boot_psi{0.0, 0.0};
    Pair<bool> tail_deice_fail{false, false};
    bool tail_deice_on = false;
    bool ice_light = false;
    double drain_ice = 0.0;  ///< water drains, 0 clear .. 1 frozen shut
    // Accretion, 0 clean .. 1 heavy
    Pair<double> wing_ice{0.0, 0.0};
    Pair<double> inlet_ice{0.0, 0.0};
    Pair<double> tail_ice{0.0, 0.0};
    Pair<double> windshield_ice{0.0, 0.0};
};

struct EcsState {
    double cockpit_temp_c = 15.0;
    double cabin_temp_c = 15.0;
    double cockpit_target_c = 22.0;
    double cabin_target_c = 22.0;
    double cockpit_duct_c = 15.0;
    double cabin_duct_c = 15.0;
    bool cockpit_duct_overtemp = false;
    bool cabin_duct_overtemp = false;
    Pair<double> airflow_ppm{0.0, 0.0};  ///< pounds per minute
    double supplemental_ppm = 0.0;
    bool compressor_on = false;
    double compressor_output = 0.0;                 ///< 0..1
    std::array<double, 3> evap_fan{0.0, 0.0, 0.0};  ///< pilot, copilot, cabin
    double humidity = 0.4;
};

struct PressurizationState {
    double cabin_alt_ft = 0.0;
    double cabin_rate_fpm = 0.0;
    double diff_psi = 0.0;
    double outflow = 1.0;  ///< 0 closed .. 1 open
    double destination_ft = 0.0;
    bool destination_valid = false;
    bool controller_on = false;
    bool high_elevation = false;
    bool cabin_altitude_warning = false;
    bool high_elevation_amber = false;
    bool control_fail = false;
    bool supplemental_open = false;
    bool dump_active = false;
};

struct HydraulicState {
    Pair<double> pump_psi{0.0, 0.0};
    double system_psi = 0.0;
    double fluid_cuin = 200.0;
    double reservoir_psi = 4.0;
    Pair<double> firewall_valve{1.0, 1.0};
    Pair<bool> low_pressure{false, false};
    Pair<bool> high_pressure{false, false};
    bool volume_low = false;
    double flow_demand = 0.0;  ///< 0..1, summed by the consumers
};

struct GearState {
    std::array<double, 3> position{1.0, 1.0, 1.0};  ///< nose, left, right; 1 extended
    std::array<bool, 3> down_locked{true, true, true};
    std::array<bool, 3> up_locked{false, false, false};
    std::array<bool, 3> green{false, false, false};
    std::array<bool, 3> red{false, false, false};
    std::array<bool, 3> doors_open{true, true, true};
    std::array<bool, 3> squat{true, true, true};
    bool on_ground = true;  ///< majority vote of the squat switches
    bool squat_miscompare = false;
    bool down_monitor_fail = false;
    bool horn = false;
    int valve = 0;  ///< -1 retract, 0 neutral, 1 extend
    double nitrogen_psi = 2200.0;
    bool blown_down = false;
    // Brakes
    double accumulator_psi = 1400.0;
    double brake_fluid_cuin = 100.0;
    bool pump_on = false;
    Pair<double> brake_psi{0.0, 0.0};
    Pair<double> park_trapped_psi{0.0, 0.0};
    Pair<double> brake_temp_c{15.0, 15.0};
    Pair<bool> fuse_plug_melted{false, false};
    bool brake_pressure_low = false;
    bool antiskid_ok = false;
    bool antiskid_fail = false;
    Pair<double> antiskid_release{0.0, 0.0};
    double nose_steer_deg = 0.0;
};

struct FlightControlState {
    // Surface deflections as fractions of full travel
    double aileron = 0.0;
    double elevator = 0.0;
    double rudder = 0.0;
    double flap_deg = 0.0;
    double flap_target_deg = 0.0;
    double flap_indicated_deg = 0.0;
    Pair<double> flap_side_deg{0.0, 0.0};
    bool flaps_fail = false;
    Pair<double> speedbrake_deg{0.0, 0.0};
    bool speedbrakes_extended = false;
    bool speedbrakes_fail = false;
    Pair<double> ground_spoiler_deg{0.0, 0.0};
    bool ground_spoilers_extended = false;
    bool ground_spoilers_fail = false;
    double elevator_trim_deg = 2.5;  ///< tab degrees, trailing edge down (nose up) positive
    double aileron_trim = 0.0;       ///< -1..1, right wing down positive
    double rudder_trim = 0.0;        ///< -1..1, nose right positive
    bool elevator_trim_fail = false;
    bool trim_in_takeoff_range = true;
    bool secondary_trim = false;
    bool no_takeoff_cyan = false;
    bool no_takeoff_red = false;
    bool no_takeoff_annunciator = false;
    double rudder_bias = 0.0;  ///< rudder fraction added by the pneumatic actuator
    bool rudder_bias_fail = false;
    bool controls_locked = false;
};

struct OxygenState {
    double bottle_psi = 1800.0;
    double litres = 1416.0;
    bool pressure_low = false;
    bool masks_dropped = false;
    bool passengers_supplied = false;
    Pair<bool> crew_supplied{false, false};
    double flow_lpm = 0.0;
    double crew_impairment = 0.0;  ///< 0 clear .. 1 unconscious
};

struct LightState {
    bool nav = false;
    bool strobe = false;
    bool beacon = false;
    bool logo = false;
    Pair<double> landing{0.0, 0.0};
    bool wing_inspection = false;
    bool windshield_ice = false;
    double panel = 0.0;
    double flood = 0.0;
    Pair<double> map{0.0, 0.0};
    bool nose_baggage = false;
    bool tail_baggage = false;
    bool entry = false;
    bool exit_signs = false;
    bool belt_sign = false;
    bool no_smoking_sign = false;
    bool emergency_on = false;
    bool emergency_armed = false;
    bool overwing_exit = false;
};

struct SeatState {
    double reading_light = 0.0;
    double table_light = 0.0;
    bool usb_power = false;
    bool media_playing = false;
    bool oxygen_mask = false;
};

struct CabinState {
    bool powered = false;  ///< interior master relay closed and fed
    double overhead = 0.0;
    double aisle = 0.0;
    double accent = 0.0;
    double lavatory_light = 0.0;
    double shades = 0.0;
    double coffee_temp_c = 20.0;
    bool coffee_ready = false;
    bool galley_powered = false;
    double water_gal = 1.5;
    double waste_gal = 0.0;
    bool faucet_running = false;
    bool flushing = false;
    bool ac_power = false;
    bool media_online = false;
    bool wifi_online = false;
    bool map_online = false;
    int briefing = 0;  ///< number of the briefing being played, 0 none
    double briefing_seconds_left = 0.0;
    double comfort = 1.0;  ///< 0..1 passenger comfort score
    int unbelted_passengers = 0;
    std::array<SeatState, kPassengerSeats> seats{};
    // Doors
    bool cabin_door_open = false;
    bool emergency_exit_open = false;
    Pair<bool> nose_door_open{false, false};
    bool tail_door_open = false;
};

struct AirData {
    bool valid = false;
    double ias_kt = 0.0;
    double mach = 0.0;
    double tas_kt = 0.0;
    double baro_alt_ft = 0.0;
    double pressure_alt_ft = 0.0;
    double vs_fpm = 0.0;
    double sat_c = 0.0;
    double tat_c = 0.0;
};

struct Attitude {
    bool attitude_valid = false;
    bool heading_valid = false;
    double align_seconds_left = 40.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double heading_deg = 0.0;
};

enum class NavSource : int { kFms = 0, kNav1 = 1, kNav2 = 2 };

/// What one pilot's primary display shows after source selection.
struct DisplaySide {
    bool pfd_on = false;
    bool mfd_on = false;
    bool pfd_on_mfd = false;  ///< reverted composite format
    bool control_ok = false;  ///< display control panel
    bool cursor_ok = false;   ///< cursor control panel
    int adc_source = 0;
    int ahrs_source = 0;
    AirData air;
    Attitude att;
    double baro_setting_inhg = 29.92;
    double selected_course_deg = 0.0;
    int nav_source = 0;  ///< NavSource
    double overspeed_limit_kt = 260.0;
    double low_speed_cue_kt = 0.0;
    double speed_trend_kt = 0.0;
    bool flag_ias = true;
    bool flag_alt = true;
    bool flag_att = true;
    bool flag_hdg = true;
};

struct RadioState {
    double active_mhz = 0.0;
    double standby_mhz = 0.0;
    bool powered = false;
};

struct TransponderState {
    int code = 1200;
    int mode = 0;      ///< 0 standby, 1 on, 2 altitude reporting
    int selected = 0;  ///< 0 XPDR 1, 1 XPDR 2
    bool ident = false;
    bool transmitting = false;
    int altitude_source = 0;
};

struct AvionicsState {
    Pair<AirData> adc{};
    Pair<Attitude> ahrs{};
    Pair<DisplaySide> side{};
    bool standby_on = false;
    bool standby_valid = false;
    double standby_battery = 1.0;
    int standby_light = 0;  ///< 0 off, 1 cyan test good, 2 amber on battery
    AirData standby_air;
    Attitude standby_att;
    Pair<bool> dcu_ok{false, false};
    Pair<bool> iaps_ok{false, false};
    bool fgp_ok = false;
    Pair<bool> cdu_ok{false, false};
    Pair<bool> gps_ok{false, false};
    bool radalt_valid = false;
    double radalt_ft = 0.0;
    std::array<RadioState, 3> com{
        {{121.5, 118.0, false}, {121.5, 118.0, false}, {121.5, 118.0, false}}};
    Pair<RadioState> nav{{{108.0, 110.3, false}, {108.0, 110.3, false}}};
    RadioState adf{200.0, 350.0, false};
    Pair<bool> audio_ok{false, false};
    Pair<bool> dme_ok{false, false};
    TransponderState xpdr;
    bool overspeed = false;
    // Comparators
    bool cmp_ias = false;
    bool cmp_alt = false;
    bool cmp_att = false;
    bool cmp_hdg = false;
    bool cmp_available = false;
    bool efis_miscompare = false;
    bool fdr_ok = false;
    bool file_server_ok = false;
    bool database_unit_ok = false;
    bool hf_ok = false;
    bool satphone_ok = false;
    bool cvr_ok = false;
    // Angle of attack
    double aoa_norm = 0.0;  ///< 0..1, 1 at stall
    bool aoa_valid = false;
    Pair<bool> shaker{false, false};
};

enum class LateralMode : int {
    kNone,
    kRoll,
    kHeading,
    kNav,
    kApproach,
    kBackCourse,
    kTakeoff,
    kGoAround
};
enum class VerticalMode : int {
    kNone,
    kPitch,
    kAlt,
    kAltCapture,
    kVs,
    kFlc,
    kPath,
    kGlideslope,
    kTakeoff,
    kGoAround,
    kEmergencyDescent,
    kOverspeed
};

struct AutoflightState {
    int fgc = 0;  ///< 0 left in command, 1 right
    bool fd_on = false;
    bool ap = false;
    bool yd = false;
    bool ap_abnormal = false;  ///< amber AP
    bool ap_aural = false;
    LateralMode lateral = LateralMode::kNone;
    LateralMode lateral_armed = LateralMode::kNone;
    VerticalMode vertical = VerticalMode::kNone;
    bool alt_armed = false;
    bool gs_armed = false;
    bool vnav = false;
    bool half_bank = false;
    bool flc_mach = false;
    bool sync = false;
    bool dual_fgc_approach = false;
    double heading_bug_deg = 360.0;
    double altitude_preselect_ft = 10000.0;
    bool altitude_alert_flash = false;
    bool altitude_alert = false;  ///< single tone, true for one step
    double pitch_target_deg = 0.0;
    double vs_target_fpm = 0.0;
    double flc_ias_kt = 200.0;
    double flc_mach_target = 0.60;
    double alt_target_ft = 0.0;
    double cmd_pitch_deg = 0.0;  ///< flight director command
    double cmd_roll_deg = 0.0;
    double servo_pitch = 0.0;  ///< -1..1
    double servo_roll = 0.0;
    double servo_yaw = 0.0;
    int trim_command = 0;
    int retrim_pitch = 0;  ///< -1 nose down, +1 nose up
    int retrim_roll = 0;
    bool pitch_trim_fail = false;
    bool fgc_ok_left = false;
    bool fgc_ok_right = false;
};

struct FmsState {
    bool powered = false;
    bool position_valid = false;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double gps_lat_deg = 0.0;
    double gps_lon_deg = 0.0;
    double utc_hours = 0.0;
    double epu_nm = 0.0;  ///< estimated position uncertainty
    double rnp_nm = 2.0;
    bool sbas = false;
    int active_leg = 0;  ///< index of the TO waypoint
    int leg_count = 0;
    double xtk_nm = 0.0;  ///< positive: aircraft right of course
    double dtk_deg = 0.0;
    double distance_nm = 0.0;
    double ete_min = 0.0;
    double distance_to_dest_nm = 0.0;
    double eta_utc = 0.0;
    double fuel_at_dest_lb = 0.0;
    bool steering_valid = false;
    double bank_command_deg = 0.0;
    bool vnav_valid = false;
    double vnav_path_error_ft = 0.0;  ///< positive: aircraft above path
    double vnav_vs_required_fpm = 0.0;
    double vnav_target_alt_ft = 0.0;
    bool approach_mode = false;
    bool gp_valid = false;
    double gp_error_ft = 0.0;
    double top_of_descent_nm = -1.0;
    std::string to_ident;
    std::string message;
    double destination_elev_ft = 0.0;
    bool destination_elev_valid = false;
};

struct SurveillanceState {
    bool taws_ok = false;
    bool taws_terrain_ok = false;
    bool taws_position_ok = false;
    int taws_mode = 0;   ///< 0 none, 1..6 basic modes, 7 look-ahead
    int taws_level = 0;  ///< 0 none, 1 caution, 2 warning
    std::string taws_aural;
    bool flap_override = false;
    bool glideslope_cancel = false;
    bool terrain_inhibit = false;
    bool steep_approach = false;
    bool tcas_ok = false;
    int tcas_mode = 0;   ///< 0 standby, 1 TA only, 2 TA/RA
    int tcas_level = 0;  ///< 0 none, 1 TA, 2 RA
    double tcas_vs_command_fpm = 0.0;
    std::string tcas_aural;
    int wxr_mode = 0;  ///< 0 standby, 1 on, 2 turbulence, 3 map, 4 test
    bool wxr_transmitting = false;
    double wxr_tilt_deg = 0.0;
    bool datalink_wx_ok = false;
    bool lightning_ok = false;
};

struct WeightState {
    double empty_lb = 10280.0;
    double payload_lb = 0.0;
    double fuel_lb = 0.0;
    double ramp_lb = 0.0;
    double cg_in = 0.0;
    double cg_mac = 0.0;
    double forward_limit_in = 0.0;
    double aft_limit_in = 0.0;
    bool over_ramp = false;
    bool over_takeoff = false;
    bool over_landing = false;
    bool over_zero_fuel = false;
    bool cg_out = false;
};

enum class AlertColor : int { kRed = 0, kAmber = 1, kCyan = 2 };

struct CasLine {
    std::string text;
    AlertColor color = AlertColor::kCyan;
    bool flashing = false;
};

struct AlertState {
    std::vector<CasLine> lines;  ///< display order, top first
    bool master_warning = false;
    bool master_caution = false;
    std::string aural;  ///< name of the sound now playing, empty if none
    bool aural_inhibited = false;
    bool powered = false;
    bool topi = false;
    bool lopi = false;
    Pair<bool> esdi{false, false};
    bool efi = false;
    bool engine_start = false;
    bool emer = false;
    bool annunciator_test = false;
};

struct SystemState {
    double time_s = 0.0;
    ElectricalState elec;
    FuelState fuel;
    Pair<EngineState> eng{};
    FireState fire;
    BleedState bleed;
    IceState ice;
    EcsState ecs;
    PressurizationState press;
    HydraulicState hyd;
    GearState gear;
    FlightControlState flt;
    OxygenState oxy;
    LightState lights;
    CabinState cabin;
    AvionicsState av;
    AutoflightState af;
    FmsState fms;
    SurveillanceState surv;
    WeightState weight;
    AlertState alerts;
};

}  // namespace cj4
