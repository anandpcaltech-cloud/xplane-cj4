#include "cj4/registry.h"

#include <stdexcept>
#include <utility>

namespace cj4 {

Registry::Registry(Aircraft& aircraft) {
    addFields(aircraft);
    addBreakers(aircraft);
    addFaults(aircraft);
    addText("cj4/state/alerts/cas", [&aircraft] {
        // One message per line, each led by its color: R, A or C, lower case once acknowledged.
        std::string text;
        for (const CasLine& line : aircraft.state().alerts.lines) {
            constexpr std::string_view kSteady = "rac";
            constexpr std::string_view kFlashing = "RAC";
            const auto color = static_cast<std::size_t>(line.color);
            text += line.flashing ? kFlashing[color] : kSteady[color];
            text += ' ' + line.text + '\n';
        }
        return text;
    });
    for (const int side : kSides) {
        addText(side == kLeft ? "cj4/state/cdu_l/screen" : "cj4/state/cdu_r/screen",
                [&aircraft, side] {
                    std::string text;
                    for (const std::string& row : aircraft.cdu(side).render()) text += row + '\n';
                    return text;
                });
    }
}

void Registry::insert(Variable v) {
    if (!index_.emplace(v.name, variables_.size()).second) {
        throw std::logic_error("duplicate variable " + v.name);
    }
    variables_.push_back(std::move(v));
}

void Registry::addText(std::string name, std::function<std::string()> text) {
    Variable v;
    v.name = std::move(name);
    v.kind = Variable::Kind::kText;
    v.text = std::move(text);
    insert(std::move(v));
}

void Registry::addFields(Aircraft& aircraft) {
    Controls& ctl = aircraft.controls();
    SystemState& st = aircraft.state();
#include "registry_fields.inc"
}

void Registry::addBreakers(Aircraft& aircraft) {
    for (Breaker& b : aircraft.breakers().all()) {
        const std::string base = "cj4/breaker/" + b.id;
        add(base + "/closed", b.closed, true);
        add(base + "/shorted", b.shorted, true);
        add(base + "/amps", b.amps, false);
    }
}

void Registry::addFaults(Aircraft& aircraft) {
    auto& raw = aircraft.faults().raw();
    for (std::size_t i = 0; i < kFaultCount; ++i) {
        add("cj4/fault/" + std::string(kFaultNames[i]), raw[i], true);
    }
}

const Variable* Registry::find(std::string_view name) const {
    const auto it = index_.find(std::string(name));
    return it == index_.end() ? nullptr : &variables_[it->second];
}

}  // namespace cj4
