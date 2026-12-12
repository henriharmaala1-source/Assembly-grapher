// A program started and owned by this one: see child_proc.hpp.
#include "child_proc.hpp"

#include <cstring>

#if defined(_WIN32)
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#else
#  include <csignal>
#  include <fcntl.h>
#  if defined(__linux__)
#    include <sys/prctl.h>
#  endif
#  include <sys/wait.h>
#  include <unistd.h>
#endif

namespace {

// Windows takes one command line; each argument quoted when it needs it.
[[maybe_unused]] std::string commandLine(const std::string& exe, const std::vector<std::string>& args) {
    auto q = [](const std::string& a) {
        return a.empty() || a.find_first_of(" \t\"") != std::string::npos ? "\"" + a + "\"" : a;
    };
    std::string s = q(exe);
    for (const std::string& a : args) s += " " + q(a);
    return s;
}

}  // namespace

#if defined(_WIN32)

bool ChildProc::start(const std::string& exe, const std::vector<std::string>& args, const std::string& cwd,
                      const std::string& logPath, std::string& why) {
    stop();
    SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
    HANDLE log = CreateFileA(logPath.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &sa, CREATE_ALWAYS,
                             FILE_ATTRIBUTE_NORMAL, nullptr);
    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = si.hStdError = log;
    si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
    PROCESS_INFORMATION pi{};
    std::string line = commandLine(exe, args);
    const BOOL ok = CreateProcessA(nullptr, &line[0], nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr,
                                   cwd.empty() ? nullptr : cwd.c_str(), &si, &pi);
    if (log != INVALID_HANDLE_VALUE) CloseHandle(log);
    if (!ok) { why = "could not start " + exe + " (error " + std::to_string(GetLastError()) + ")"; return false; }
    // IT DIES WITH US: in a job that kills what is in it when the last handle
    // to it closes -- ours, when kestrel exits however it exits.
    HANDLE job = CreateJobObjectA(nullptr, nullptr);
    if (job) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION li{};
        li.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject(job, JobObjectExtendedLimitInformation, &li, sizeof(li));
        AssignProcessToJobObject(job, pi.hProcess);
        job_ = (long long)(intptr_t)job;
    }
    CloseHandle(pi.hThread);
    pid_ = (long long)(intptr_t)pi.hProcess;
    started_ = true;
    return true;
}

bool ChildProc::alive() {
    if (!started_) return false;
    return WaitForSingleObject((HANDLE)(intptr_t)pid_, 0) == WAIT_TIMEOUT;
}

void ChildProc::stop() {
    if (!started_) return;
    HANDLE h = (HANDLE)(intptr_t)pid_;
    if (WaitForSingleObject(h, 0) == WAIT_TIMEOUT) TerminateProcess(h, 0);
    WaitForSingleObject(h, 3000);
    CloseHandle(h);
    if (job_) CloseHandle((HANDLE)(intptr_t)job_);
    job_ = 0;
    started_ = false;
}

#else

bool ChildProc::start(const std::string& exe, const std::vector<std::string>& args, const std::string& cwd,
                      const std::string& logPath, std::string& why) {
    stop();
    std::vector<std::string> all{exe};
    all.insert(all.end(), args.begin(), args.end());
    const pid_t p = fork();
    if (p < 0) { why = "fork failed"; return false; }
    if (p == 0) {
#if defined(__linux__)
        prctl(PR_SET_PDEATHSIG, SIGTERM);      // it dies with us
#endif
        if (!cwd.empty() && chdir(cwd.c_str()) != 0) _exit(126);
        const int fd = open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd >= 0) { dup2(fd, 1); dup2(fd, 2); close(fd); }
        std::vector<char*> argv;
        for (std::string& a : all) argv.push_back(&a[0]);
        argv.push_back(nullptr);
        execv(exe.c_str(), argv.data());
        _exit(127);
    }
    pid_ = p;
    started_ = true;
    return true;
}

bool ChildProc::alive() {
    if (!started_) return false;
    int st = 0;
    return waitpid(pid_t(pid_), &st, WNOHANG) == 0;
}

void ChildProc::stop() {
    if (!started_) return;
    int st = 0;
    if (waitpid(pid_t(pid_), &st, WNOHANG) == 0) {
        kill(pid_t(pid_), SIGTERM);
        for (int i = 0; i < 30 && waitpid(pid_t(pid_), &st, WNOHANG) == 0; ++i) usleep(100000);
        if (waitpid(pid_t(pid_), &st, WNOHANG) == 0) { kill(pid_t(pid_), SIGKILL); waitpid(pid_t(pid_), &st, 0); }
    }
    started_ = false;
}

#endif
