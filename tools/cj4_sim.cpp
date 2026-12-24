// Runs the aircraft systems from a text script, without X-Plane.
//
//   cj4_sim data/breakers.csv < script
//
// Commands: cold | taxi | flight FEET KNOTS | run SECONDS | set NAME VALUE | get NAME ...
//           cas | cdu [TEXT] | key NAME | lsk L|R ROW | list [PREFIX]
#include <algorithm>
#include <exception>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>

#include "cj4/registry.h"
#include "point_mass.h"

namespace {

using cj4::CduKey;

const std::map<std::string, CduKey> kKeys{
    {"MSG", CduKey::kMsg},   {"DIR", CduKey::kDir},    {"FPLN", CduKey::kFpln},
    {"LEGS", CduKey::kLegs}, {"DEP", CduKey::kDepArr}, {"PERF", CduKey::kPerf},
    {"IDX", CduKey::kIdx},   {"TUN", CduKey::kTun},    {"EXEC", CduKey::kExec},
    {"PREV", CduKey::kPrev}, {"NEXT", CduKey::kNext},  {"CLR", CduKey::kClrDel}};

class Session {
  public:
    explicit Session(const std::string& breakers)
        : aircraft_(cj4::Breakers::fromFile(breakers), database_), registry_(aircraft_) {
        model_.placeOnGround(37.65, -97.43, 1333.0, 10.0);
    }

    /// Returns false when the command is not understood.
    bool execute(const std::string& line) {
        std::istringstream in(line);
        std::string verb;
        if (!(in >> verb) || verb[0] == '#') return true;
        if (verb == "cold") return aircraft_.coldAndDark(), true;
        if (verb == "taxi") return aircraft_.readyToTaxi(model_.env()), true;
        if (verb == "flight") return startFlight(in);
        if (verb == "run") return run(in);
        if (verb == "set") return set(in);
        if (verb == "get") return get(in);
        if (verb == "list") return list(in);
        if (verb == "cas") return print("cj4/state/alerts/cas");
        return keypad(verb, in);
    }

  private:
    bool startFlight(std::istringstream& in) {
        double feet = 0.0;
        double knots = 0.0;
        if (!(in >> feet >> knots)) return false;
        model_.placeInFlight(37.65, -97.43, feet, 10.0, knots);
        aircraft_.inFlight(model_.env());
        return true;
    }
    bool run(std::istringstream& in) {
        double seconds = 0.0;
        if (!(in >> seconds) || seconds < 0.0 || seconds > 86400.0) return false;
        cj4::sim::fly(aircraft_, model_, seconds);
        return true;
    }
    bool set(std::istringstream& in) {
        std::string name;
        double value = 0.0;
        if (!(in >> name >> value)) return false;
        const cj4::Variable* v = registry_.find(name);
        if (v == nullptr || !v->writable) return false;
        v->set(value);
        return true;
    }
    bool print(const std::string& name) {
        const cj4::Variable* v = registry_.find(name);
        if (v == nullptr) return false;
        if (v->kind == cj4::Variable::Kind::kText) {
            std::cout << v->text() << '\n';
        } else {
            std::cout << name << " = " << v->get() << '\n';
        }
        return true;
    }
    bool get(std::istringstream& in) {
        std::string name;
        bool ok = true;
        while (in >> name) ok = print(name) && ok;
        return ok;
    }
    bool list(std::istringstream& in) {
        std::string prefix;
        in >> prefix;
        for (const cj4::Variable& v : registry_.all()) {
            if (v.name.rfind(prefix, 0) == 0) std::cout << v.name << '\n';
        }
        return true;
    }
    bool keypad(const std::string& verb, std::istringstream& in) {
        cj4::Cdu& cdu = aircraft_.cdu(cj4::kLeft);
        std::string word;
        in >> word;
        if (verb == "cdu") {
            cdu.type(word);
            if (word.empty()) print("cj4/state/cdu_l/screen");
            return true;
        }
        if (verb == "key") {
            const auto it = kKeys.find(word);
            if (it != kKeys.end()) cdu.press(it->second);
            return it != kKeys.end();
        }
        std::size_t row = 0;
        if (verb != "lsk" || !(in >> row) || row < 1 || row > 6) return false;
        cdu.lineSelect(word == "R", row - 1);
        return true;
    }

    cj4::StaticNavDatabase database_;
    cj4::Aircraft aircraft_;
    cj4::Registry registry_;
    cj4::sim::PointMass model_;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: cj4_sim data/breakers.csv < script\n";
        return 2;
    }
    try {
        Session session(argv[1]);
        std::string line;
        int failures = 0;
        while (std::getline(std::cin, line)) {
            if (session.execute(line)) continue;
            std::cerr << "error: " << line << '\n';
            ++failures;
        }
        return failures == 0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
}
