// Crew alerting: CAS messages, master warning and caution, inhibits and aural alerts
// (PTM chapter 4 and appendix B).
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "cj4/context.h"
#include "cj4/math.h"

namespace cj4 {

/// Positions of the SYSTEM TEST knob.
enum SystemTest : int {
    kTestOff = 0,
    kTestAnnunciator,
    kTestFireWarn,
    kTestLandingGear,
    kTestBleedLeak,
    kTestTailDeice,
    kTestAoa,
    kTestRudderBias,
    kTestWindshield,
    kTestOverspeed,
    kTestAntiskid,
    kTestCabinPress,
    kTestElevTrim,
    kTestTaws,
};

/// Flight phases and conditions during which a message is held back.
enum Inhibit : unsigned {
    kInhibitNone = 0,
    kTopi = 1U << 0U,  ///< takeoff; holds back new messages only
    kLopi = 1U << 1U,  ///< landing; holds back new messages only
    kEsdi = 1U << 2U,  ///< engine shut down by the crew
    kEfi = 1U << 3U,   ///< engine fire warning showing
    kEngineStart = 1U << 4U,
    kEmer = 1U << 5U,  ///< battery switch in EMER
};

enum class CasSides : int {
    kNone = 1,
    kLeftRight = 2,
    kLeftRightStandby = 3,
    kForwardAft = 4,
    kChannelAB = 5
};

struct CasDefinition {
    std::string_view title;
    AlertColor color;
    CasSides sides;
    unsigned inhibits;
    double debounce_s;
    bool (*condition)(const Context&, std::size_t side);
    std::string_view aural = {};  ///< spoken while the message is unacknowledged
};

/// Every CAS message this aircraft can show.
const std::vector<CasDefinition>& casDefinitions();
std::size_t casSideCount(CasSides sides);

class AlertSystem {
  public:
    explicit AlertSystem(Breakers& cb);
    void update(double dt, const Context& c, AlertState& s);

  private:
    struct SideTrack {
        OnDelay delay;
        bool shown = false;
        bool acknowledged = false;
    };
    struct Track {
        std::array<SideTrack, 3> sides{};
        unsigned long order = 0;
    };

    void updateInhibits(double dt, const Context& c, AlertState& s);
    void updateMessages(double dt, const Context& c, const AlertState& s);
    void acknowledge(const Context& c);
    void buildLines(AlertState& s) const;
    void updateMasters(const Context& c, AlertState& s) const;
    void updateAural(double dt, const Context& c, AlertState& s);
    std::string messageAural() const;
    bool hiddenBy(const CasDefinition& d, std::size_t side, const AlertState& s) const;

    BreakerId aural_;
    BreakerId master_;
    std::vector<Track> tracks_;
    unsigned long sequence_ = 0;
    RisingEdge warning_reset_;
    RisingEdge caution_reset_;
    double airborne_seconds_ = 0.0;
    double previous_ias_ = 0.0;
    double previous_radalt_ft_ = 0.0;
    double chime_seconds_ = 0.0;
    double altitude_seconds_ = 0.0;
    bool chime_pending_ = false;
};

}  // namespace cj4
