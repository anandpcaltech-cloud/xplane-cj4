// Failures that an instructor panel, the plugin or a test can inject.
#pragma once

#include <array>
#include <cstddef>
#include <string_view>

namespace cj4 {

// One list drives the enum, the names and the exported datarefs.
// clang-format off
#define CJ4_FAULTS(X) \
    X(GenL) X(GenR) X(AltL) X(AltR) X(Tru) X(LimiterL) X(LimiterR) X(BatteryOvertemp) \
    X(BatteryModules3) X(BatteryModules4) X(BatteryCms) X(FlameoutL) X(FlameoutR) X(FadecLA) \
    X(FadecLB) X(FadecRA) X(FadecRB) X(PmaL) X(PmaR) X(StarterStuckL) X(StarterStuckR) \
    X(IgnitionL) X(IgnitionR) X(HotStartL) X(HotStartR) X(OilLeakL) X(OilLeakR) X(OilFilterL) \
    X(OilFilterR) X(FireL) X(FireR) X(FireBottleLeak) X(SmokeFwd) X(SmokeAft) X(BoostPumpL) \
    X(BoostPumpR) X(EjectorL) X(EjectorR) X(FuelFilterL) X(FuelFilterR) X(FuelLeakL) \
    X(FuelLeakR) X(FuelProbesL) X(FuelProbesR) X(FuelTransferStuckOpen) X(HydPumpL) X(HydPumpR) \
    X(HydLeak) X(HydOverpressure) X(GearActuatorNose) X(GearActuatorL) X(GearActuatorR) \
    X(GearDownSensor) X(SquatSwitch) X(BrakePump) X(Antiskid) X(GearBottleLeak) X(FlapJam) \
    X(FlapAsymmetry) X(SpeedbrakeJam) X(GroundSpoiler) X(PitchTrimPrimary) X(PitchTrimRunaway) \
    X(RudderBiasValve) X(PylonLeakL) X(PylonLeakR) X(WingLeakL) X(WingLeakR) X(TailconeLeak) \
    X(EcsPrsovL) X(EcsPrsovR) X(WingAiPrsovL) X(WingAiPrsovR) X(EngAiPrsovL) X(EngAiPrsovR) \
    X(WindshieldOverheatL) X(WindshieldOverheatR) X(WindshieldZoneL) X(WindshieldZoneR) \
    X(PitotHeatL) X(PitotHeatR) X(PitotHeatStby) X(AoaHeat) X(T2HeatL) X(T2HeatR) X(TailBootL) \
    X(TailBootR) X(DuctOverheatCockpit) X(DuctOverheatCabin) X(Compressor) X(PressController) \
    X(CabinLeak) X(RapidDecompression) X(OxygenLeak) X(Adc1) X(Adc2) X(Ahrs1) X(Ahrs2) X(Pfd1) \
    X(Pfd2) X(Mfd1) X(Mfd2) X(Fgc1) X(Fgc2) X(DcuA) X(DcuB) X(Gps1) X(Gps2) X(RadAlt) X(Taws) \
    X(Tcas) X(StandbyDisplay) X(AltBearingL) X(AltBearingR)
// clang-format on

enum class Fault : std::size_t {
#define CJ4_X(name) name,
    CJ4_FAULTS(CJ4_X)
#undef CJ4_X
        kCount
};

inline constexpr std::size_t kFaultCount = static_cast<std::size_t>(Fault::kCount);

inline constexpr std::array<std::string_view, kFaultCount> kFaultNames{
#define CJ4_X(name) #name,
    CJ4_FAULTS(CJ4_X)
#undef CJ4_X
};

class Faults {
  public:
    bool operator[](Fault f) const { return active_[index(f)] != 0; }
    void set(Fault f, bool on = true) { active_[index(f)] = on ? 1 : 0; }
    void clearAll() { active_.fill(0); }
    /// Picks the left or right member of a pair declared side by side in CJ4_FAULTS.
    bool side(Fault left, int side) const { return active_[index(left) + side] != 0; }
    void setSide(Fault left, int side, bool on = true) { active_[index(left) + side] = on; }
    std::array<int, kFaultCount>& raw() { return active_; }

  private:
    static constexpr std::size_t index(Fault f) { return static_cast<std::size_t>(f); }
    std::array<int, kFaultCount> active_{};
};

}  // namespace cj4
