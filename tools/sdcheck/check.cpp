// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check: the test.
//
// The board writes a job to its card while it runs it, 512 bytes at a time. A card now and then stops for a while to
// tidy itself up; the board's memory rides out a short stop, not a long one. The board times every stop itself, so:
// 1. $MCS=CARDTEST, the board's own short check: 256 writes, read back. It also puts the board's timer back to 0.
// 2. Job data sent for a minute or more, as a sender does, without ever running it. Nothing can move: a job has to start
//    with a header record and this has none, so the board refuses to run it.
// 3. $MCS=CLEAR, and the longest stop the board saw decides.
#include "check.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>

double silent_after_s = 15;

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

// The board holds 128 records in memory. 100 ms is the firmware's own line for a slow card (MCS_SD_WARN_US); 128 records
// last 256 ms at 500 records a second, more than all but the densest jobs use.
constexpr unsigned long kGoodUs = 100000, kBadUs = 250000;
// How fast the data went says nothing about the card: a slow USB link does that too. A card that is slow all the time shows
// in the board's own count: 16 ms for each 512 bytes (8 records) is 500 records a second.
constexpr double kSlowLink = 45;            // KB/s; a good link carries about 90

constexpr int kRecord = 64;
constexpr size_t kInFlight = 800;           // grblHAL's input buffer is 1024 bytes

struct Silent : LinkError { using LinkError::LinkError; };     // no answer in time (the port itself is there)
struct Stop {};                             // the user pressed Stop
struct Fail { Verdict v; std::string headline, advice; };

uint32_t crc32(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

void put32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = uint8_t(v >> (8 * i));
}

std::string base64(const uint8_t *p, size_t n)
{
    static const char *abc = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string s;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = uint32_t(p[i]) << 16 | (i + 1 < n ? uint32_t(p[i + 1]) << 8 : 0) | (i + 2 < n ? p[i + 2] : 0);
        s += abc[v >> 18];
        s += abc[v >> 12 & 63];
        s += i + 1 < n ? abc[v >> 6 & 63] : '=';
        s += i + 2 < n ? abc[v & 63] : '=';
    }
    return s;
}

// $MCS=W<seq> and two records: a continuation (kind 15) of nothing, filled with noise so that the card can't pack it
std::string data_line(uint32_t seq, uint32_t &noise)
{
    uint8_t b[2 * kRecord] = {};
    for (int r = 0; r < 2; r++) {
        uint8_t *p = b + r * kRecord;
        put32(p, seq + uint32_t(r));
        p[4] = 15;
        for (int i = 16; i < kRecord; i += 4) {
            noise ^= noise << 13;
            noise ^= noise >> 17;
            noise ^= noise << 5;
            put32(p + i, noise);
        }
        put32(p + 8, crc32(p, kRecord));
    }
    return "$MCS=W" + std::to_string(seq) + " " + base64(b, sizeof b);
}

class Board {
public:
    explicit Board(Link &l) : link(l) {}

    // one line, not waited for
    void send(const std::string &line, double timeout)
    {
        auto t = Clock::now();
        while (in_flight + line.size() + 1 > kInFlight)
            pump(t, timeout);
        link.write(line + "\n");
        pending.push_back(line.size() + 1);
        in_flight += line.size() + 1;
    }

    void sync(double timeout)
    {
        auto t = Clock::now();
        while (!pending.empty())
            pump(t, timeout);
    }

    // one line and its answer ("ok", "error:3"); what came before the answer is in replies
    std::string command(const std::string &line, double timeout = 5)
    {
        sync(timeout);
        replies.clear();
        send(line, timeout);
        sync(timeout);
        return last;
    }

    std::string status(double timeout = 2)
    {
        st.clear();
        link.write("?");
        auto t = Clock::now();
        while (st.empty())
            pump(t, timeout);
        return st.substr(1, st.find_first_of("|:>") - 1);
    }

    void drain(int ms)
    {
        auto t = Clock::now();
        while (since(t) * 1000 < ms)
            take(20);
    }

    std::vector<std::string> replies;
    int refused = 0;                        // lines answered with an error since it was last zeroed

private:
    void pump(Clock::time_point t, double timeout)
    {
        take(20);
        if (since(t) > timeout)
            throw Silent("The board stopped answering.");
    }

    void take(int ms)
    {
        char b[4096];
        int n = link.read(b, sizeof b, ms);
        buf.append(b, size_t(n));
        size_t e;
        while ((e = buf.find('\n')) != std::string::npos) {
            std::string l = buf.substr(0, e);
            buf.erase(0, e + 1);
            while (!l.empty() && l.back() == '\r')
                l.pop_back();
            if (l == "ok" || l.rfind("error", 0) == 0) {
                if (!pending.empty()) {
                    in_flight -= pending.front();
                    pending.pop_front();
                }
                last = l;
                refused += l != "ok";
            } else if (!l.empty() && l[0] == '<')
                st = l;
            else if (!l.empty() && replies.size() < 1000)
                replies.push_back(l);
        }
        if (buf.size() > 100000)            // no line ends: not grblHAL
            buf.clear();
    }

    Link &link;
    std::string buf, last, st;
    std::deque<size_t> pending;
    size_t in_flight = 0;
};

// what $MCS says: [MCS:IDLE|stored=0|...], [MCSD:card=up|...], [MCSDCARD:id=...|...]
struct Report {
    std::string job, disk, card;

    static std::string word(const std::string &l, const std::string &key)
    {
        for (const char *before : { "|", ":" }) {
            size_t p = l.find(before + key + "=");
            if (p != std::string::npos) {
                p += key.size() + 2;
                return l.substr(p, l.find_first_of("|]", p) - p);
            }
        }
        return "";
    }
    static unsigned long num(const std::string &l, const std::string &key) { return std::strtoul(word(l, key).c_str(), nullptr, 10); }

    std::string state() const { return word(disk, "card"); }
    bool up() const { return state() == "up"; }
    bool failed() const { return state().rfind("failed", 0) == 0; }
    std::string why() const { return state().size() > 7 ? state().substr(7) : ""; }
};

Report ask(Board &b)
{
    std::string r = b.command("$MCS");
    Report q;
    for (const std::string &l : b.replies) {
        if (l.rfind("[MCS:", 0) == 0)
            q.job = l.substr(5, l.find_first_of("|]") - 5);
        else if (l.rfind("[MCSD:", 0) == 0)
            q.disk = l;
        else if (l.rfind("[MCSDCARD:", 0) == 0)
            q.card = l;
    }
    if (r != "ok" || q.job.empty())
        throw Fail{ Verdict::None, "This board doesn't have the motion firmware.",
                    "The test needs flexihal-motion on the board, because the board itself times the card." };
    if (q.disk.empty())
        throw Fail{ Verdict::None, "This board doesn't run jobs from an SD card.", "There is nothing to test." };
    return q;
}

std::string text(const char *f, double a, double b = 0)
{
    char s[200];
    std::snprintf(s, sizeof s, f, a, b);
    return s;
}

const char *kOther = "Use an A1 or A2 card from a known brand, bought from a seller you trust, and test that one.";

} // namespace

std::string Result::report() const
{
    static const char *const name[] = { "NOT TESTED", "GOOD", "BORDERLINE", "BAD" };
    std::string s = std::string("SD Card Check: ") + name[int(verdict)] + "\n" + headline + "\n";
    if (!advice.empty())
        s += advice + "\n";
    if (!card.empty())
        s += "\nCard: " + card + text(", %.0f GB", size_gb) + "\n";
    if (quick_max_us)
        s += text("Short check: longest stall %.1f ms\n", quick_max_us / 1000.0);
    if (seconds > 0) {
        s += text("Long check: %.0f s, %.1f MB written", seconds, kb / 1024) + text(" (%.0f KB/s)\n", kb / seconds);
        s += text("Longest stall: %.1f ms (up to %.0f is good)\n", double(max_us) / 1000, kGoodUs / 1000.0);
        s += "Stalls of 16 ms or more: " + std::to_string(stalls) + "\nErrors: " + std::to_string(errors) + "\n";
    }
    return s;
}

Result run_check(Link &link, int seconds, const std::function<void(const Progress &)> &on_progress, const std::atomic<bool> &cancel)
{
    Result r;
    Board b(link);
    bool ours = false;                      // what the board holds is our test data: cleared at the end
    bool writing = false;
    auto say = [&](double f, const std::string &t) {
        if (cancel)
            throw Stop{};
        on_progress({ f, t });
    };

    try {
        say(0, "Looking for the board...");
        b.drain(200);
        try {
            b.command("", 3);
        } catch (const LinkError &) {
            throw Fail{ Verdict::None, "No answer on this port.", "Check that it is the board's port and that the board has power." };
        }
        std::string st = b.status();
        if (st != "Idle" && st != "Alarm")
            throw Fail{ Verdict::None, "The machine is busy (" + st + ").", "Wait until it is idle, then try again." };
        Report q = ask(b);
        if (q.job == "RUN")
            throw Fail{ Verdict::None, "A job is running or paused.", "Finish or stop it first, then try again." };
        for (auto t = Clock::now(); !q.up(); q = ask(b)) {
            if (since(t) > 12)
                throw Fail{ q.failed() ? Verdict::Bad : Verdict::None,
                            q.failed() ? "The board can't use this card." : "The board hasn't found a card.",
                            (q.why().empty() ? "" : "The board says: " + q.why() + ". ") +
                                std::string("Check that the card is in properly and formatted as FAT32 or exFAT.") };
            say(0, "Waiting for the card...");
            b.drain(300);
        }
        r.card = Report::word(q.card, "id");
        r.size_gb = double(Report::num(q.disk, "sectors")) * 512 / 1e9;
        // half of the board's job file, then from the start again: the end of it can be kept for other things
        const uint32_t most = uint32_t(std::max(1ul, Report::num(q.disk, "file_mb"))) * 1024u * 1024u / kRecord / 2;

        say(0.01, "Short check...");
        if (b.command("$MCS=CLEAR") != "ok" || b.command("$MCS=CARDTEST") != "ok")
            throw Fail{ Verdict::None, "The board refused the test.", "Restart the board and try again." };
        ours = true;
        auto t = Clock::now();
        for (q = ask(b); !q.up(); q = ask(b)) {
            if (q.failed())
                throw Fail{ Verdict::Bad, "This card doesn't give back what was written to it.", kOther };
            if (since(t) > 60)
                throw Fail{ Verdict::Bad, "This card is far too slow.", kOther };
            say(0.01, "Short check...");
            b.drain(100);
        }
        r.quick_max_us = unsigned(Report::num(q.card, "test_busy_max_us"));

        uint32_t seq = 1, noise = 0x5D0C4EC7u;
        unsigned long lines = 0, errors_before = 0;
        double shown = 0;
        auto look = [&] {
            q = ask(b);
            r.max_us = std::max(r.max_us, Report::num(q.disk, "busy_max_us"));
            r.stalls = std::max(r.stalls, Report::num(q.disk, "busy_ge_16ms"));
            r.errors = errors_before + Report::num(q.disk, "errors");
            if (q.failed())
                throw Fail{ Verdict::Bad, "The card failed during the test.",
                            (q.why().empty() ? "" : "The board says: " + q.why() + ". ") + std::string(kOther) };
        };
        b.command("$MCS=CLEAR");
        b.refused = 0;
        writing = true;
        t = Clock::now();
        while ((r.seconds = since(t)) < seconds) {
            if (cancel)
                throw Stop{};
            if (seq + 2 > most) {
                b.sync(silent_after_s);
                look();
                errors_before = r.errors;
                if (b.command("$MCS=CLEAR") != "ok")
                    throw Fail{ Verdict::None, "The board refused the test.", "Restart the board and try again." };
                seq = 1;
            }
            b.send(data_line(seq, noise), silent_after_s);
            seq += 2;
            r.kb = double(++lines) * 2 * kRecord / 1024;
            if (r.seconds - shown >= 0.5) {
                shown = r.seconds;
                b.sync(silent_after_s);
                look();
                if (b.refused)
                    throw Fail{ Verdict::None, "The board refused the test data.", "Restart the board and try again." };
                say(0.02 + 0.98 * r.seconds / seconds, text("Writing... %.0f s left. Longest stall so far: %.0f ms", seconds - r.seconds,
                                                             double(r.max_us) / 1000));
            }
        }
        b.sync(silent_after_s);
        look();
        if (b.refused)
            throw Fail{ Verdict::None, "The board refused the test data.", "Restart the board and try again." };

        const bool always_slow = double(r.stalls) > r.kb * 2 / 2;       // more than half of its 512-byte writes
        if (r.errors) {
            r.verdict = Verdict::Bad;
            r.headline = "The card made errors.";
            r.advice = std::string("Clean its contacts and test it once more. If it still makes errors: ") + kOther;
        } else if (r.max_us > kBadUs) {
            r.verdict = Verdict::Bad;
            r.headline = "This card is too slow for jobs.";
            r.advice = kOther;
        } else if (r.max_us > kGoodUs || always_slow) {
            r.verdict = Verdict::Borderline;
            r.headline = "This card will do for most jobs.";
            r.advice = "Very detailed jobs may slow down at times. An A1 or A2 card from a known brand would be better.";
        } else {
            r.verdict = Verdict::Good;
            r.headline = "This card is good for jobs.";
            if (r.kb / r.seconds < kSlowLink)
                r.advice = "The USB link was slow, so the card had less to do than usual. To be sure, test again for longer.";
        }
    } catch (const Stop &) {
        r.verdict = Verdict::None;
        r.headline = "Stopped.";
    } catch (const Fail &f) {
        r.verdict = f.v;
        r.headline = f.headline;
        r.advice = f.advice;
    } catch (const LinkError &e) {
        r.verdict = Verdict::None;
        r.headline = e.what();
        r.advice = "Check the USB cable and the board's power, then try again.";
        ours = false;                       // nobody there to tell
        if (writing && dynamic_cast<const Silent *>(&e)) {
            try {                           // the board still says how it is, but its card takes no more: the card
                b.status();
                r.verdict = Verdict::Bad;
                r.headline = "The card hung during the test.";
                r.advice = kOther;
                ours = true;
            } catch (const LinkError &) {
            }
        }
    }
    if (ours) {
        try {
            b.command("$MCS=CLEAR", silent_after_s);
        } catch (const LinkError &) {
        }
    }
    return r;
}
