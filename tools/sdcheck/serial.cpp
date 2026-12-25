// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check: the serial port, Windows and Linux.
#include "check.h"

#include <algorithm>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <initguid.h>
#include <devguid.h>
#include <setupapi.h>

std::vector<PortInfo> list_ports()
{
    std::vector<PortInfo> out;
    HDEVINFO set = SetupDiGetClassDevsA(&GUID_DEVCLASS_PORTS, nullptr, nullptr, DIGCF_PRESENT);
    if (set == INVALID_HANDLE_VALUE)
        return out;
    SP_DEVINFO_DATA d{};
    d.cbSize = sizeof d;
    for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &d); i++) {
        char name[64] = "", label[256] = "", id[512] = "";
        HKEY k = SetupDiOpenDevRegKey(set, &d, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
        if (k == INVALID_HANDLE_VALUE)
            continue;
        DWORD n = sizeof name - 1;
        RegQueryValueExA(k, "PortName", nullptr, nullptr, reinterpret_cast<BYTE *>(name), &n);
        RegCloseKey(k);
        if (std::string(name).rfind("COM", 0) != 0)
            continue;
        SetupDiGetDeviceRegistryPropertyA(set, &d, SPDRP_FRIENDLYNAME, nullptr, reinterpret_cast<BYTE *>(label), sizeof label - 1, nullptr);
        SetupDiGetDeviceRegistryPropertyA(set, &d, SPDRP_HARDWAREID, nullptr, reinterpret_cast<BYTE *>(id), sizeof id - 2, nullptr);
        PortInfo p;
        p.path = name;
        p.label = label[0] ? label : name;
        p.likely = std::string(id).find("VID_0483&PID_5740") != std::string::npos;
        out.push_back(p);
    }
    SetupDiDestroyDeviceInfoList(set);
    std::stable_sort(out.begin(), out.end(), [](const PortInfo &a, const PortInfo &b) { return a.likely > b.likely; });
    return out;
}

namespace {
class WinLink : public Link {
public:
    explicit WinLink(const std::string &path)
    {
        h = CreateFileA(("\\\\.\\" + path).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (h == INVALID_HANDLE_VALUE)
            throw LinkError(GetLastError() == ERROR_ACCESS_DENIED ? "Another program is using " + path + ". Close it first."
                                                                  : "Can't open " + path + ".");
        DCB c{};
        c.DCBlength = sizeof c;
        GetCommState(h, &c);
        c.BaudRate = 115200;
        c.ByteSize = 8;
        c.Parity = NOPARITY;
        c.StopBits = ONESTOPBIT;
        c.fBinary = TRUE;
        c.fOutxCtsFlow = c.fOutxDsrFlow = c.fDsrSensitivity = c.fOutX = c.fInX = c.fNull = c.fAbortOnError = FALSE;
        c.fDtrControl = DTR_CONTROL_ENABLE;
        c.fRtsControl = RTS_CONTROL_ENABLE;
        SetCommState(h, &c);
    }
    ~WinLink() override { CloseHandle(h); }

    int read(char *buf, int max, int wait_ms) override
    {
        if (wait_ms != waits) {             // what is there now, or the first bytes to come within wait_ms
            COMMTIMEOUTS t{ MAXDWORD, MAXDWORD, DWORD(std::max(1, wait_ms)), 0, 3000 };
            SetCommTimeouts(h, &t);
            waits = wait_ms;
        }
        DWORD n = 0;
        if (!ReadFile(h, buf, DWORD(max), &n, nullptr))
            throw LinkError("The board was disconnected.");
        return int(n);
    }
    void write(const std::string &s) override
    {
        DWORD n = 0;
        if (!WriteFile(h, s.data(), DWORD(s.size()), &n, nullptr) || n != s.size())
            throw LinkError("The board was disconnected.");
    }

private:
    HANDLE h;
    int waits = -1;
};
} // namespace

std::unique_ptr<Link> open_port(const std::string &path) { return std::make_unique<WinLink>(path); }

#else
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <glob.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

static std::string first_line(const std::string &file)
{
    std::ifstream f(file);
    std::string s;
    std::getline(f, s);
    return s;
}

std::vector<PortInfo> list_ports()
{
    std::vector<PortInfo> out;
    if (const char *extra = std::getenv("SDCHECK_PORT"))    // one that isn't a USB port (a test's)
        out.push_back({ extra, extra, true });
    for (const char *pattern : { "/dev/ttyACM*", "/dev/ttyUSB*" }) {
        glob_t g{};
        if (glob(pattern, 0, nullptr, &g) == 0)
            for (size_t i = 0; i < g.gl_pathc; i++) {
                std::string path = g.gl_pathv[i], dev = "/sys/class/tty/" + path.substr(5) + "/device/../";
                std::string product = first_line(dev + "product");
                PortInfo p;
                p.path = path;
                p.label = product.empty() ? path : path + " (" + product + ")";
                p.likely = first_line(dev + "idVendor") == "0483" && first_line(dev + "idProduct") == "5740";
                out.push_back(p);
            }
        globfree(&g);
    }
    std::stable_sort(out.begin(), out.end(), [](const PortInfo &a, const PortInfo &b) { return a.likely > b.likely; });
    return out;
}

namespace {
class PosixLink : public Link {
public:
    explicit PosixLink(const std::string &path)
    {
        fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            throw LinkError(errno == EACCES ? "No permission to use " + path + ". Add yourself to the port's group (dialout, or uucp on Arch), then log out and in."
                            : errno == EBUSY ? "Another program is using " + path + ". Close it first."
                                             : "Can't open " + path + ".");
        ioctl(fd, TIOCEXCL);
        termios t{};
        if (tcgetattr(fd, &t) == 0) {
            cfmakeraw(&t);
            t.c_cflag |= CLOCAL | CREAD;
            t.c_cflag &= ~tcflag_t(CRTSCTS | CSTOPB);
            t.c_cc[VMIN] = 1;
            t.c_cc[VTIME] = 0;
            cfsetspeed(&t, B115200);
            tcsetattr(fd, TCSANOW, &t);
        }
    }
    ~PosixLink() override
    {
        ioctl(fd, TIOCNXCL);
        close(fd);
    }

    int read(char *buf, int max, int wait_ms) override
    {
        if (!ready(POLLIN, wait_ms))
            return 0;
        ssize_t n = ::read(fd, buf, size_t(max));
        if (n > 0)
            return int(n);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return 0;
        throw LinkError("The board was disconnected.");
    }
    void write(const std::string &s) override
    {
        for (size_t at = 0; at < s.size();) {
            if (!ready(POLLOUT, 3000))
                throw LinkError("The board stopped answering.");
            ssize_t n = ::write(fd, s.data() + at, s.size() - at);
            if (n > 0)
                at += size_t(n);
            else if (n < 0 && errno != EAGAIN && errno != EINTR)
                throw LinkError("The board was disconnected.");
        }
    }

private:
    bool ready(short what, int ms)
    {
        pollfd p{ fd, what, 0 };
        int n = poll(&p, 1, ms);
        if (n > 0 && !(p.revents & what))
            throw LinkError("The board was disconnected.");
        return n > 0;
    }
    int fd;
};
} // namespace

std::unique_ptr<Link> open_port(const std::string &path) { return std::make_unique<PosixLink>(path); }
#endif
