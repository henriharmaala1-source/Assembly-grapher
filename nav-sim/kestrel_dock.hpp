#pragma once
// `kestrel dock` -- drone in a box on ArduPilot SITL, one downward camera,
// precision landing onto the pad. See kestrel_dock.cpp, nav-sim/docs/dock.md.
#include <string>
#include <vector>

namespace kdock {
int run(const std::vector<std::string>& args);
}
