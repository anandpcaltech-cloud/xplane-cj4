// Left/right indexing used for every paired component.
#pragma once

#include <array>

namespace cj4 {

inline constexpr int kLeft = 0;
inline constexpr int kRight = 1;
inline constexpr std::array<int, 2> kSides{kLeft, kRight};

template <typename T>
using Pair = std::array<T, 2>;

}  // namespace cj4
