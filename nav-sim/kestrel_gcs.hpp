#pragma once
// `kestrel gcs` -- a MAVLink ground station for ArduPilot on onboard's own
// codec and links. Design: onboard/docs/GCS_PLAN.md. See kestrel_gcs.cpp.
#include <functional>
#include <string>
#include <vector>

namespace kgcs {
// What the station needs from the program around it: a way to run one of
// the python tools (fetch_map.py) on an interpreter that has its modules --
// kestrel.cpp owns the choosing of interpreters, and does it for every tool.
struct Host {
    std::function<int(const std::string& script, const std::vector<std::string>& args)> python;
};
// args: everything after `gcs`.
int run(const std::vector<std::string>& args, const Host& host = Host{});
// The usage text, for `kestrel --help` and the window's panel.
const char* usageText();
}  // namespace kgcs
