#pragma once
// `kestrel gcs` -- a MAVLink ground station for ArduPilot on onboard's own
// codec and links. Design: onboard/docs/GCS_PLAN.md. See kestrel_gcs.cpp.
#include <string>
#include <vector>

namespace kgcs {
// args: everything after `gcs`.
int run(const std::vector<std::string>& args);
// The usage text, for `kestrel --help` and the window's panel.
const char* usageText();
}  // namespace kgcs
