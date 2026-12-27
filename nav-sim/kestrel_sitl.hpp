#pragma once
// `kestrel sitl` -- the aircraft's own autonomy flying ArduPilot SITL, with
// the cameras rendered from SITL's true pose. See kestrel_sitl.cpp.
#include <string>
#include <vector>

namespace ksitl {
// args: everything after `sitl`.
// exeDir: where kestrel is, for the ArduPilot SITL it may carry (--ardupilot auto).
int run(const std::vector<std::string>& args, const std::string& exeDir = ".");
// The usage text, for `kestrel --help` and the window's panel.
const char* usageText();
}  // namespace ksitl
