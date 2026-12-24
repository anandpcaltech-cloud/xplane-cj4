// Navigation data from the simulator: navaids and fixes through XPLMNavigation, runways from the
// airport file.
#pragma once

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "cj4/fms.h"

namespace cj4::plugin {

class SimNavDatabase : public NavDatabase {
  public:
    SimNavDatabase() = default;
    ~SimNavDatabase() override;
    SimNavDatabase(const SimNavDatabase&) = delete;
    SimNavDatabase& operator=(const SimNavDatabase&) = delete;

    /// Copies every navaid, fix and airport. Must run on the simulator's thread.
    void loadFixes();
    /// Reads runways in the background from the first of these files that opens.
    void loadRunways(std::vector<std::string> paths);

    std::vector<Fix> find(std::string_view ident) const override { return fixes_.find(ident); }
    /// Empty until the background load has finished.
    std::vector<Runway> runways(std::string_view airport) const override;

  private:
    StaticNavDatabase fixes_;
    StaticNavDatabase runways_;
    std::atomic<bool> runways_ready_{false};
    std::atomic<bool> cancel_{false};
    std::thread loader_;
};

}  // namespace cj4::plugin
