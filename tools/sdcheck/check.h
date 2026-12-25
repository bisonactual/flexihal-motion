// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check: is this card good enough for jobs run from the board's SD card? The test itself, no window.
#pragma once
#include <atomic>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

struct PortInfo {
    std::string path;       // COM5, /dev/ttyACM0
    std::string label;      // what the list shows
    bool likely = false;    // the board's own USB chip
};

// Bytes to and from the board. read waits up to wait_ms and returns what came (0: nothing). Both throw LinkError.
struct Link {
    virtual ~Link() = default;
    virtual int read(char *buf, int max, int wait_ms) = 0;
    virtual void write(const std::string &s) = 0;
};
struct LinkError : std::runtime_error { using std::runtime_error::runtime_error; };

extern double silent_after_s;           // no answer for this long while writing: the card or the board has hung (15)

std::vector<PortInfo> list_ports();                         // serial.cpp
std::unique_ptr<Link> open_port(const std::string &path);   // serial.cpp

enum class Verdict { None, Good, Borderline, Bad };         // None: the test could not be done, see headline

struct Result {
    Verdict verdict = Verdict::None;
    std::string headline, advice;
    std::string card;               // maker, name and date, as the board reads them
    double size_gb = 0;
    unsigned quick_max_us = 0;      // the board's own short check
    unsigned long max_us = 0, stalls = 0, errors = 0;   // the longest stall, how many reached 16 ms, failed operations
    double seconds = 0, kb = 0;
    std::string report() const;     // all of it as text
};

struct Progress { double fraction; std::string text; };

Result run_check(Link &link, int seconds, const std::function<void(const Progress &)> &on_progress, const std::atomic<bool> &cancel);
