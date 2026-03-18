#pragma once

#include <string_view>

namespace i2rt_rt {

constexpr std::string_view kVersion = "0.1.0";

inline std::string_view version() noexcept { return kVersion; }

}  // namespace i2rt_rt
