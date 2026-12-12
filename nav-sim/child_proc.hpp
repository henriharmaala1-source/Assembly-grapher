#pragma once
// ---------------------------------------------------------------------------
// A PROGRAM STARTED AND OWNED BY THIS ONE: ArduPilot's SITL, which `kestrel
// sitl --ardupilot` starts itself instead of asking for it to be running
// already. Its output goes to a log file, its working directory is chosen,
// and it is stopped when the owner is done (or destroyed).
//
// The only platform code in it is the three primitives -- start, alive, stop
// -- each a handful of system calls. Everything that decides what to start
// and when is the caller's, and compiles everywhere.
// ---------------------------------------------------------------------------

#include <string>
#include <vector>

class ChildProc {
public:
    ChildProc() = default;
    ChildProc(const ChildProc&) = delete;
    ChildProc& operator=(const ChildProc&) = delete;
    ~ChildProc() { stop(); }

    // Starts `exe ARGS` in `cwd`, stdout and stderr to `logPath`. False and
    // `why` if it could not be started (it may still exit at once: alive()).
    bool start(const std::string& exe, const std::vector<std::string>& args, const std::string& cwd,
               const std::string& logPath, std::string& why);
    bool running() const { return started_; }
    bool alive();
    // Terminates it (if it is still there) and reaps it.
    void stop();

private:
    bool started_ = false;
    long long pid_ = 0;          // a process id, or a HANDLE on Windows
    // Windows: a job object the child is in, closed with this process -- so
    // closing kestrel's console cannot leave a SITL behind holding its port.
    long long job_ = 0;
};
