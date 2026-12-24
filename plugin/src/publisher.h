// Publishes every variable of the registry as an X-Plane dataref.
#pragma once

#include <vector>

#include "XPLMDataAccess.h"
#include "cj4/registry.h"

namespace cj4::plugin {

class Publisher {
  public:
    /// `registry` must outlive the publisher.
    explicit Publisher(const Registry& registry);
    ~Publisher();
    Publisher(const Publisher&) = delete;
    Publisher& operator=(const Publisher&) = delete;

    std::size_t count() const { return accessors_.size(); }

  private:
    std::vector<XPLMDataRef> accessors_;
};

}  // namespace cj4::plugin
