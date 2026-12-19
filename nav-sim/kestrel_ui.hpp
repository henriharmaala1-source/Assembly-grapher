#pragma once
// ---------------------------------------------------------------------------
// Text for kestrel's instrument windows, in B612 -- the typeface Airbus drew
// for cockpit displays (nav-sim/fonts/, OFL 1.1).
//
// OpenCV's putText is Hershey vector strokes: legible, but the reason every
// OpenCV window looks like the same OpenCV window. This draws pre-rendered
// glyph coverage masks instead (fonts/b612_atlas.png, compiled into the
// binary by cmake/embed_file.cmake), alpha-blended in the colour asked for.
// No FreeType, no font files at run time, identical on every platform.
//
// Sizes are the atlas's own (11-36 px); a request between two uses the
// nearest one at or below it, so text never scales into blur. UTF-8 in; the
// atlas holds ASCII and ° ± · – — × → ← ↑ ↓ ▼ ▶ µ …, anything else is
// drawn as '?'. If the atlas is missing (a build without it), it falls back
// to Hershey rather than drawing nothing.
// ---------------------------------------------------------------------------

#include <string>

#include <opencv2/core.hpp>

namespace kui {

enum Face { SANS, SANS_BOLD, MONO, MONO_BOLD };
enum Align { LEFT, CENTER, RIGHT };

// Draws `s` with its BASELINE at y. Returns the width drawn, in pixels.
int text(cv::Mat& im, const std::string& s, int x, int y, int px, const cv::Scalar& colour,
         Face f = SANS, Align a = LEFT);
int width(const std::string& s, int px, Face f = SANS);
// Cap height for a size: how far above the baseline capitals reach, for
// centring text in a box.
int capHeight(int px, Face f = SANS);
// `s` cut to fit `maxW` pixels, ending in an ellipsis when cut.
std::string fit(const std::string& s, int maxW, int px, Face f = SANS);
// False when this build has no atlas and text is the Hershey fallback.
bool haveAtlas();

}  // namespace kui
