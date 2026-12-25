// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// The test against a pretend board: the cards we don't have (slow, failing, refusing), and boards that aren't ready.
#include "check.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

struct Pretend : Link {
    std::string status = "Idle", job = "IDLE", card = "up", after_test = "up";
    bool grbl = true, motion = true, sd = true, hangs_later = false, dead_later = false, unplugged_later = false, refuse_data = false, always_slow = false;
    unsigned long busy = 7000, stall = 0, errors = 0, file_mb = 128;
    int fail_after = -1, slow_ms = 0;       // lines of data until the card fails; ms per line

    std::string out, in;
    unsigned long stored = 0, lines = 0, clears = 0, max_stored = 0;
    bool testing = false, bad_line = false;

    int read(char *buf, int max, int ms) override
    {
        if (out.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ms ? 1 : 0));
            return 0;
        }
        int n = std::min(max, int(out.size()));
        std::memcpy(buf, out.data(), size_t(n));
        out.erase(0, size_t(n));
        return n;
    }
    void write(const std::string &s) override
    {
        if (unplugged_later && lines > 50)
            throw LinkError("The board was disconnected.");
        if (!grbl || (dead_later && lines > 50))
            return;
        if (s == "?") {
            out += "<" + status + "|MPos:0.000,0.000,0.000|Bf:40,1024>\r\n";
            return;
        }
        in += s;
        for (size_t e; (e = in.find('\n')) != std::string::npos; in.erase(0, e + 1))
            line(in.substr(0, e));
    }
    void line(const std::string &l)
    {
        if (hangs_later && lines > 50)
            return;
        std::string a = "ok";
        if (l == "$MCS") {
            if (!motion)
                a = "error:3";
            else {
                out += "[MCS:" + job + "|stored=" + std::to_string(stored) + "|read=0]\r\n";
                if (sd)
                    out += "[MCSD:card=" + (testing ? "checking the card" : card) + "|sectors=247044096|file_lba=1|file_mb=" + std::to_string(file_mb) +
                           "|errors=" + std::to_string(errors) + "|busy_max_us=" + std::to_string(lines > 20 && stall ? stall : busy) +
                           "|busy_ge_16ms=" + std::to_string(always_slow ? lines / 4 : lines > 20 && stall ? 3 : 0) + "|bus_waits=0/0]\r\n"
                           "[MCSDCARD:id=maker 0xAD LS LX128 rev 1.0 made 2021-07|test_busy_max_us=" + std::to_string(busy) + "|guard=ok]\r\n";
                if (testing) {
                    testing = false;
                    card = after_test;
                }
            }
        } else if (l == "$MCS=CLEAR") {
            stored = 0;
            clears++;
        } else if (l == "$MCS=CARDTEST")
            testing = true;
        else if (l.rfind("$MCS=W", 0) == 0) {
            if (slow_ms)
                std::this_thread::sleep_for(std::chrono::milliseconds(slow_ms));
            if (std::strtoul(l.c_str() + 6, nullptr, 10) != stored + 1 || l.size() > 255)
                bad_line = true;
            stored += 2;
            max_stored = std::max(max_stored, stored);
            lines++;
            if (fail_after >= 0 && lines > unsigned(fail_after)) {
                card = "failed:the card stopped answering";
                a = "error:3";
            }
            if (refuse_data)
                a = "error:3";
        }
        out += a + "\r\n";
    }
};

static int failed = 0, count = 0;
static void expect(const char *name, bool ok, const Result &r)
{
    count++;
    failed += !ok;
    std::printf("%-34s %s  %s\n", name, ok ? "pass" : "FAIL", r.headline.c_str());
}

static std::atomic<bool> no{ false };
template <class F> static Result with(Pretend &b, F set, int seconds = 1)
{
    set(b);
    return run_check(b, seconds, [](const Progress &) {}, no);
}

int main()
{
    silent_after_s = 1;
    auto is = [](const Result &r, Verdict v, const char *part) { return r.verdict == v && (r.headline + r.advice).find(part) != std::string::npos; };
    auto one = [&](const char *name, auto set, Verdict v, const char *part) {
        Pretend b;
        Result r = with(b, set);
        expect(name, is(r, v, part) && !b.bad_line && (!b.lines || b.hangs_later || b.dead_later || b.unplugged_later || b.stored == 0), r);
    };
    one("a good card", [](Pretend &b) { b.stall = 72000; }, Verdict::Good, "good");
    one("exactly 100 ms", [](Pretend &b) { b.stall = 100000; }, Verdict::Good, "good");
    one("a stall of 150 ms", [](Pretend &b) { b.stall = 150000; }, Verdict::Borderline, "most jobs");
    one("a stall of 400 ms", [](Pretend &b) { b.stall = 400000; }, Verdict::Bad, "too slow");
    one("slow all the time", [](Pretend &b) { b.always_slow = true; b.stall = 20000; }, Verdict::Borderline, "most jobs");
    one("a slow USB link", [](Pretend &b) { b.slow_ms = 10; b.stall = 50000; }, Verdict::Good, "link was slow");
    one("errors", [](Pretend &b) { b.errors = 2; }, Verdict::Bad, "errors");
    one("fails the short check", [](Pretend &b) { b.after_test = "failed:did not read back"; }, Verdict::Bad, "give back");
    one("fails in the long check", [](Pretend &b) { b.fail_after = 100; }, Verdict::Bad, "stopped answering");
    one("not grblHAL", [](Pretend &b) { b.grbl = false; }, Verdict::None, "No answer");
    one("other firmware", [](Pretend &b) { b.motion = false; }, Verdict::None, "motion firmware");
    one("no card store", [](Pretend &b) { b.sd = false; }, Verdict::None, "doesn't run jobs");
    one("machine running", [](Pretend &b) { b.status = "Run"; }, Verdict::None, "busy (Run)");
    one("a job paused", [](Pretend &b) { b.job = "RUN"; }, Verdict::None, "running or paused");
    one("in alarm", [](Pretend &b) { b.status = "Alarm"; }, Verdict::Good, "good");
    one("unplugged halfway", [](Pretend &b) { b.unplugged_later = true; }, Verdict::None, "disconnected");
    one("the card hangs", [](Pretend &b) { b.hangs_later = true; }, Verdict::Bad, "hung");
    one("the board dies", [](Pretend &b) { b.dead_later = true; }, Verdict::None, "stopped answering");
    one("data refused", [](Pretend &b) { b.refuse_data = true; }, Verdict::None, "refused");
    {
        Pretend b;                          // 1 MB: 8,192 records, over many times
        Result r = with(b, [](Pretend &p) { p.file_mb = 1; });
        expect("a small job file", is(r, Verdict::Good, "good") && !b.bad_line && b.max_stored <= 8192 && b.clears > 3, r);
    }
    {
        Pretend b;                          // a job left alone: nothing cleared, nothing sent
        Result r = with(b, [](Pretend &p) { p.job = "RUN"; });
        expect("a paused job isn't touched", r.verdict == Verdict::None && !b.clears && !b.lines, r);
    }
    {
        Pretend b;
        std::atomic<bool> stop{ false };
        Result r = run_check(b, 30, [&](const Progress &p) { stop = stop || p.fraction > 0.03; }, stop);
        expect("Stop clears the board", r.verdict == Verdict::None && r.headline == "Stopped." && b.stored == 0 && b.lines, r);
    }
    std::printf("%d of %d passed\n", count - failed, count);
    return failed != 0;
}
