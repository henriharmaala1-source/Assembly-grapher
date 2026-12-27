// SerialPort on Windows (COM3, a SiK radio's USB port), the twin of the
// termios one in serial_port.cpp: raw 8N1, reads that never wait, whole frames
// or none, and a port that is unplugged closes itself so its owner can open it
// again. CMake picks this file on Windows only.
#include "serial_port.hpp"

#include <cstdio>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace {
// Handles have 32 significant bits on 64-bit Windows too (its documentation:
// "safe to truncate ... and to sign-extend"), so one fits the int the class
// keeps for a file descriptor.
HANDLE handleOf(int fd) { return LongToHandle(long(fd)); }
}  // namespace

bool SerialPort::open(const std::string& dev, int baud) {
    close();
    // "COM12" and up exist only under this prefix; "COM3" works with it too.
    const std::string path = dev.rfind("\\\\.\\", 0) == 0 ? dev : "\\\\.\\" + dev;
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        const DWORD e = GetLastError();
        std::fprintf(stderr, "[serial] cannot open %s%s\n", dev.c_str(),
                     e == ERROR_ACCESS_DENIED ? ": another program has it open"
                     : e == ERROR_FILE_NOT_FOUND ? ": there is no such port" : "");
        return false;
    }
    DCB d{};
    d.DCBlength = sizeof d;
    bool ok = GetCommState(h, &d) != 0;
    d.BaudRate = DWORD(baud);
    d.ByteSize = 8;
    d.Parity = NOPARITY;
    d.StopBits = ONESTOPBIT;
    d.fBinary = TRUE;
    d.fParity = FALSE;
    d.fOutxCtsFlow = d.fOutxDsrFlow = d.fDsrSensitivity = FALSE;     // no hardware flow control
    d.fOutX = d.fInX = d.fNull = d.fErrorChar = d.fAbortOnError = FALSE;
    d.fDtrControl = DTR_CONTROL_ENABLE;
    d.fRtsControl = RTS_CONTROL_ENABLE;
    ok = ok && SetCommState(h, &d);
    COMMTIMEOUTS t{};
    t.ReadIntervalTimeout = MAXDWORD;        // with the two zeros: return at once
    t.WriteTotalTimeoutConstant = 50;        // a full driver buffer is not waited for
    ok = ok && SetCommTimeouts(h, &t);
    if (!ok) {
        std::fprintf(stderr, "[serial] %s will not take %d baud, 8N1\n", dev.c_str(), baud);
        CloseHandle(h);
        return false;
    }
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    fd_ = int(HandleToLong(h));
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) { CloseHandle(handleOf(fd_)); fd_ = -1; }
}

int SerialPort::read(uint8_t* buf, int max) {
    if (fd_ < 0) return 0;
    // WHAT IS WAITING, and only that much read: a read on a port that has just
    // been pulled can hang, and this question fails on one instead.
    DWORD errors = 0, n = 0;
    COMSTAT st{};
    const bool there = ClearCommError(handleOf(fd_), &errors, &st) != 0;
    if (there && st.cbInQue == 0) return 0;
    if (!there || !ReadFile(handleOf(fd_), buf, st.cbInQue < DWORD(max) ? st.cbInQue : DWORD(max), &n, nullptr)) {
        std::fprintf(stderr, "[serial] the port is gone\n");
        close();
        return 0;
    }
    return int(n);
}

bool SerialPort::write(const uint8_t* buf, int len) {
    if (fd_ < 0) return false;
    // Once begun, a frame is finished: half of one spoils the next.
    int done = 0;
    for (int tries = 0; done < len && tries < 4; ++tries) {
        DWORD n = 0;
        if (!WriteFile(handleOf(fd_), buf + done, DWORD(len - done), &n, nullptr)) return false;
        done += int(n);
        if (done == 0) return false;
    }
    return done == len;
}
