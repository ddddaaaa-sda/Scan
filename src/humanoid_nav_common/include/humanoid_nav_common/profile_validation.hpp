#pragma once

#include <string>
#include <vector>

#include "humanoid_nav_common/types.hpp"

namespace humanoid_nav_guard {

// Returns a list of human-readable errors; empty means the profile is usable.
std::vector<std::string> validateProfile(const HumanoidProfile& p);

}  // namespace humanoid_nav_guard
