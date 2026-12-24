// Small DC network solver: nodal analysis with current-limited, non-reversing sources.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace cj4 {

struct Source {
    std::size_t node = 0;
    double volts = 0.0;
    double siemens = 0.0;  ///< conductance while supplying current
    double max_amps = std::numeric_limits<double>::infinity();
    double charge_siemens = 0.0;  ///< conductance while absorbing current; 0 blocks reverse flow
    bool enabled = true;
};

template <std::size_t Nodes, std::size_t MaxSources = 8>
class Network {
  public:
    Network() {
        // A tiny leak to ground keeps isolated nodes at zero volts instead of singular.
        for (std::size_t i = 0; i < Nodes; ++i) matrix_[i][i] = kLeak;
    }

    void load(std::size_t node, double siemens) { matrix_[node][node] += siemens; }

    void connect(std::size_t a, std::size_t b, double siemens) {
        matrix_[a][a] += siemens;
        matrix_[b][b] += siemens;
        matrix_[a][b] -= siemens;
        matrix_[b][a] -= siemens;
    }

    std::size_t add(const Source& source) {
        sources_.at(source_count_) = source;
        return source_count_++;
    }

    void solve() {
        modes_.fill(Mode::kSupply);
        for (int iteration = 0; iteration < kMaxIterations; ++iteration) {
            solveLinear();
            if (!updateModes()) break;
        }
    }

    double volts(std::size_t node) const { return solution_[node]; }

    /// Current flowing out of the source into its node.
    double sourceAmps(std::size_t index) const {
        const Source& s = sources_[index];
        if (!s.enabled) return 0.0;
        if (modes_[index] == Mode::kLimited) return s.max_amps;
        const double g = modes_[index] == Mode::kSupply ? s.siemens : s.charge_siemens;
        return (s.volts - solution_[s.node]) * g;
    }

  private:
    enum class Mode { kSupply, kAbsorb, kLimited };
    static constexpr double kLeak = 1e-6;
    static constexpr int kMaxIterations = 12;

    void solveLinear() {
        auto m = matrix_;
        std::array<double, Nodes> rhs{};
        for (std::size_t i = 0; i < source_count_; ++i) {
            const Source& s = sources_[i];
            if (!s.enabled) continue;
            if (modes_[i] == Mode::kLimited) {
                rhs[s.node] += s.max_amps;
                continue;
            }
            const double g = modes_[i] == Mode::kSupply ? s.siemens : s.charge_siemens;
            m[s.node][s.node] += g;
            rhs[s.node] += g * s.volts;
        }
        eliminate(m, rhs);
    }

    void eliminate(std::array<std::array<double, Nodes>, Nodes>& m,
                   std::array<double, Nodes>& rhs) {
        // The matrix is symmetric and diagonally dominant, so no pivoting is needed.
        for (std::size_t k = 0; k < Nodes; ++k) {
            for (std::size_t r = k + 1; r < Nodes; ++r) {
                const double f = m[r][k] / m[k][k];
                if (f == 0.0) continue;
                for (std::size_t col = k; col < Nodes; ++col) m[r][col] -= f * m[k][col];
                rhs[r] -= f * rhs[k];
            }
        }
        for (std::size_t k = Nodes; k-- > 0;) {
            double sum = rhs[k];
            for (std::size_t col = k + 1; col < Nodes; ++col) sum -= m[k][col] * solution_[col];
            solution_[k] = sum / m[k][k];
        }
    }

    bool updateModes() {
        bool changed = false;
        for (std::size_t i = 0; i < source_count_; ++i) {
            const Source& s = sources_[i];
            if (!s.enabled) continue;
            const double v = solution_[s.node];
            Mode next = Mode::kSupply;
            if (v > s.volts + kEpsilon) {
                next = Mode::kAbsorb;
            } else if ((s.volts - v) * s.siemens > s.max_amps) {
                next = Mode::kLimited;
            }
            changed = changed || next != modes_[i];
            modes_[i] = next;
        }
        return changed;
    }

    static constexpr double kEpsilon = 1e-9;
    std::array<std::array<double, Nodes>, Nodes> matrix_{};
    std::array<double, Nodes> solution_{};
    std::array<Source, MaxSources> sources_{};
    std::array<Mode, MaxSources> modes_{};
    std::size_t source_count_ = 0;
};

}  // namespace cj4
