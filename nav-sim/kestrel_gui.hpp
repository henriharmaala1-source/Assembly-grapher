#pragma once
// The point-and-click front end for kestrel.
//
// It is a SEPARATE translation unit that knows nothing about what the four
// commands do -- it collects settings, shows the command line it built, and
// calls back. That is deliberate: the GUI cannot drift away from the CLI,
// because it drives exactly the same entry points with exactly the arguments
// it puts on screen. Anything you can click, you can also type.
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace kgui {

// A COMMAND THAT LIVES IN THE WINDOW AS A TAB rather than being launched: the
// ground station. It is the same object `kestrel gcs` runs in its own window
// (kgcs::Station), so the tab cannot drift from the command; the window draws
// its frame and hands it the mouse and keys in its own pixels.
struct Tab {
    virtual ~Tab() = default;
    virtual const cv::Mat& frame() = 0;              // one frame, input applied
    virtual void mouse(int event, int x, int y, int flags) = 0;
    virtual bool key(int code) = 0;                  // false: q / Esc, close
    virtual std::string status() const = 0;
    // The station's START SITL FLIGHT: what it runs (the window's Sitl panel).
    virtual void setStartSitl(std::function<std::string()>) {}
};

// Bound by kestrel.cpp to its own cmdTrack / cmdBench / voxelLiveMain / cmdDemo /
// cmdTrain.
struct Actions {
    std::function<int(std::vector<std::string>)> track;
    std::function<int(std::vector<std::string>)> bench;
    std::function<int(std::vector<std::string>)> sim;
    // The showcase: four panes at once. Like every other entry here it is the
    // same function the CLI calls, so the window cannot show something the
    // command line cannot.
    std::function<int(std::vector<std::string>)> demo;
    std::function<int(std::vector<std::string>)> train;
    std::function<int(std::vector<std::string>)> watch;
    std::function<int(std::vector<std::string>)> eval;
    // The failure report: flies episodes, writes report.csv, draws the panels.
    std::function<int(std::vector<std::string>)> report;
    // Behaviour scripts: check / compile / sim / editor (kestrel_mission.cpp).
    std::function<int(std::vector<std::string>)> mission;
    // ArduPilot SITL as the airframe (kestrel_sitl.cpp).
    std::function<int(std::vector<std::string>)> sitl;
    std::function<int(std::vector<std::string>)> geoloc;
    std::function<int(std::vector<std::string>)> dock;
    // EuRoC datasets for the other VIO systems, and their scores (vio_dataset.cpp).
    std::function<int(std::vector<std::string>)> vio;
    // A MAVLink ground station (kestrel_gcs.cpp): the one-shot runs (fetch a
    // map, detect, a synthetic map, a headless watch) ...
    std::function<int(std::vector<std::string>)> gcs;
    // ... and the station itself, as the GCS TAB: `kestrel gcs ARGS`, running
    // inside this window. No args: one that is drawn and connects to nothing.
    std::function<std::unique_ptr<Tab>(const std::vector<std::string>&, std::string& why)> gcsTab;
    // The interpreter listing. No arguments -- it reports, it does not act.
    std::function<int()> pythons;
    // START `kestrel ARGS` AS A PROCESS OF ITS OWN, in its own console, and
    // return at once: true if it started, `line` the command. For the runs the
    // window must stay open beside -- a SITL flight the GCS tab watches. Still
    // the CLI's own code: it is this exe, with the line the panel shows.
    std::function<bool(const std::vector<std::string>&, std::string& line)> launch;
};

// Runs the window until the user quits. Returns a process exit code, or -1 if
// this build has no highgui -- the caller then falls back to the text menu
// rather than exiting, because a headless build is a supported build here.
int run(const Actions& act, const std::string& exeDir);

// Renders every panel to <prefix>_<mode>.png with NO display attached, and
// returns how many were written (0 if this build has no highgui). The window
// is the one artefact here that cannot be inspected over ssh or in CI; this is
// how it gets looked at anyway. `kestrel gui --shot out` calls it.
// With `act`, the GCS tab is drawn too (an idle station: nothing connected).
int shot(const std::string& exeDir, const std::string& prefix, const Actions* act = nullptr);

// Lays out every panel and asserts the things that go wrong in a hand-placed
// layout: buttons that overlap each other, buttons off the canvas, two buttons
// sharing an id, and a label squeezed until it says nothing. Prints each
// violation and returns how many it found. `kestrel gui --check` calls it, and
// it needs no display, so it runs in ctest.
int check();

}  // namespace kgui
