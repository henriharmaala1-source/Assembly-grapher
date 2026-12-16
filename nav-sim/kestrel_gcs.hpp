#pragma once
// `kestrel gcs` -- a MAVLink ground station for ArduPilot on onboard's own
// codec and links. Design: onboard/docs/GCS_PLAN.md. See kestrel_gcs.cpp.
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace kgcs {
// What the station needs from the program around it: a way to run one of
// the python tools (fetch_map.py) on an interpreter that has its modules --
// kestrel.cpp owns the choosing of interpreters, and does it for every tool.
struct Host {
    std::function<int(const std::string& script, const std::vector<std::string>& args)> python;
    // Starts `kestrel ARGS` as a process of its own (its own console): the
    // station's START SITL FLIGHT. Empty: the button is not drawn.
    std::function<bool(const std::vector<std::string>& args, std::string& line)> launch;
};
// args: everything after `gcs`.
int run(const std::vector<std::string>& args, const Host& host = Host{});
// The usage text, for `kestrel --help` and the window's panel.
const char* usageText();

// THE STATION AS AN OBJECT: what `kestrel gcs`'s own window runs, and what
// the kestrel window shows as its GCS TAB -- one implementation, so the tab
// cannot drift from the command. A host draws frame() wherever it likes and
// hands it the mouse and keys in the station's own pixels.
class Station {
public:
    Station();
    ~Station();
    Station(const Station&) = delete;
    Station& operator=(const Station&) = delete;
    // The station's arguments -- link or replay, --tiles, --map, commands,
    // --do, the parameter jobs, the map's objects -- as `kestrel gcs` takes
    // them. Not the one-shot tools (--fetch-map, --detect-map, --synth-map)
    // and not --headless. False, and why, on a bad line or a link that
    // cannot open.
    bool start(const std::vector<std::string>& args, std::string& why);
    // ON THE AUTOPILOT'S CLOCK (GcsLink::setVehicleClock), for a SITL slowed
    // by a renderer's lockstep. Before start().
    void setVehicleClock(bool on);
    // Closes the link (and the .tlog); writes --shot if one was asked for.
    void stop();
    bool started() const;
    // One frame: the clicks and drags since the last one, the script and the
    // parameter jobs stepped, the whole station drawn. Not started, it draws
    // the station with nothing heard.
    const cv::Mat& frame();
    // Mouse in station pixels: OpenCV's event codes and flags.
    void mouse(int event, int x, int y, int flags);
    // A waitKeyEx code. False when it asks to close (q or Esc, outside the
    // PARAMS tab, where they are letters).
    bool key(int code);
    // One line for a caption: the link and what was heard.
    std::string status() const;
    // START SITL FLIGHT, on the station's top bar while no autopilot is
    // heard: `start` runs when it is clicked and returns what to say (shown as
    // an advisory). Empty: no button.
    void setStartSitl(std::function<std::string()> start);
    // --operator: the step it is on ("" when there is no operator), whether it
    // has finished, and why it stopped if a step could not be done.
    std::string operatorStep() const;
    bool operatorDone() const;
    std::string operatorFailure() const;
    static cv::Size size();          // what frame() draws: 1280 x 760
    struct Impl;
private:
    std::unique_ptr<Impl> d_;
    friend int run(const std::vector<std::string>&, const Host&);
};
}  // namespace kgcs
