#pragma once
// `kestrel geoloc` -- GNSS-denied flight home on what the ground looks like.
// See kestrel_geoloc.cpp and nav-sim/docs/geoloc.md.
#include <string>
#include <vector>

namespace kgeoloc {
int run(const std::vector<std::string>& args);
}
