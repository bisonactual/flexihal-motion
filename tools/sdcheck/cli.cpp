// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check without a window: sdcheck-cli [port] [seconds]. No port: the first board found. Exit code 0 good,
// 1 borderline, 2 bad, 3 not tested.
#include "check.h"

#include <csignal>
#include <cstdio>
#include <cstdlib>

static std::atomic<bool> cancel{ false };

int main(int argc, char **argv)
{
    std::string port = argc > 1 ? argv[1] : "";
    int seconds = argc > 2 ? std::atoi(argv[2]) : 120;
    std::signal(SIGINT, [](int) { cancel = true; });
    if (port.empty()) {
        auto ports = list_ports();
        for (const auto &p : ports)
            std::printf("%s%s\n", p.label.c_str(), p.likely ? "  <- a board" : "");
        if (ports.empty() || !ports[0].likely) {
            std::puts("No board found on USB.");
            return 3;
        }
        port = ports[0].path;
    }
    try {
        auto link = open_port(port);
        int shown = -1;
        Result r = run_check(*link, seconds, [&](const Progress &p) {
            if (int(p.fraction * 10) != shown) {
                shown = int(p.fraction * 10);
                std::printf("%3.0f%%  %s\n", p.fraction * 100, p.text.c_str());
                std::fflush(stdout);
            }
        }, cancel);
        std::printf("\n%s", r.report().c_str());
        return r.verdict == Verdict::Good ? 0 : r.verdict == Verdict::Borderline ? 1 : r.verdict == Verdict::Bad ? 2 : 3;
    } catch (const LinkError &e) {
        std::puts(e.what());
        return 3;
    }
}
