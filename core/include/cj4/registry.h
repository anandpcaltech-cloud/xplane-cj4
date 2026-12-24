// Every control and state value by name. The plugin publishes this list as datarefs and the
// headless tool uses it to read and set values from scripts.
#pragma once

#include <functional>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "cj4/aircraft.h"

namespace cj4 {

struct Variable {
    enum class Kind { kNumber, kInteger, kText };
    std::string name;
    Kind kind = Kind::kNumber;
    bool writable = false;
    std::function<double()> get;
    std::function<void(double)> set;
    std::function<std::string()> text;
};

class Registry {
  public:
    /// `aircraft` must outlive the registry.
    explicit Registry(Aircraft& aircraft);

    const std::vector<Variable>& all() const { return variables_; }
    /// Returns nullptr when there is no variable with this name.
    const Variable* find(std::string_view name) const;

  private:
    void addFields(Aircraft& aircraft);
    void addBreakers(Aircraft& aircraft);
    void addFaults(Aircraft& aircraft);
    void addText(std::string name, std::function<std::string()> text);

    template <typename T>
    void add(std::string name, T& value, bool writable) {
        Variable v;
        v.name = std::move(name);
        if constexpr (std::is_same_v<T, std::string>) {
            v.kind = Variable::Kind::kText;
            v.text = [&value] { return value; };
        } else {
            v.kind = std::is_same_v<T, double> ? Variable::Kind::kNumber : Variable::Kind::kInteger;
            v.writable = writable;
            v.get = [&value] { return static_cast<double>(value); };
            v.set = [&value](double x) {
                if constexpr (std::is_same_v<T, bool>) {
                    value = x != 0.0;
                } else {
                    value = static_cast<T>(x);
                }
            };
        }
        insert(std::move(v));
    }
    void insert(Variable v);

    std::vector<Variable> variables_;
    std::unordered_map<std::string, std::size_t> index_;
};

}  // namespace cj4
