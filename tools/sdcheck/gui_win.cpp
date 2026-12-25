// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check: the window on Windows.
#define UNICODE
#define _UNICODE
#define NOMINMAX
#include <windows.h>
#include <commctrl.h>

#include "check.h"

#include <thread>

namespace {

enum { IdPort = 100, IdRefresh, IdTime, IdStart, IdCopy };
constexpr UINT kProgress = WM_APP + 1, kDone = WM_APP + 2;

HWND wnd, port_l, port_c, refresh, time_l, time_c, start, bar, line, verdict, details, copy, note;
HFONT font, big;
std::vector<PortInfo> ports;
std::thread worker;
std::atomic<bool> cancel{ false };
bool running = false, closing = false;
Verdict shown = Verdict::None;
std::string report;
const int kMinutes[] = { 1, 2, 5, 15 };

std::wstring wide(const std::string &s)
{
    std::wstring w(size_t(MultiByteToWideChar(CP_UTF8, 0, s.c_str(), int(s.size()), nullptr, 0)), 0);
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), int(s.size()), w.data(), int(w.size()));
    return w;
}

std::string crlf(const std::string &s)
{
    std::string o;
    for (char ch : s)
        o += ch == '\n' ? std::string("\r\n") : std::string(1, ch);
    return o;
}

int px(int v) { return MulDiv(v, int(GetDpiForWindow(wnd)), 96); }

void fonts()
{
    NONCLIENTMETRICSW m{};
    m.cbSize = sizeof m;
    SystemParametersInfoForDpi(SPI_GETNONCLIENTMETRICS, sizeof m, &m, 0, GetDpiForWindow(wnd));
    if (font)
        DeleteObject(font);
    if (big)
        DeleteObject(big);
    font = CreateFontIndirectW(&m.lfMessageFont);
    m.lfMessageFont.lfHeight = m.lfMessageFont.lfHeight * 2;
    m.lfMessageFont.lfWeight = FW_SEMIBOLD;
    big = CreateFontIndirectW(&m.lfMessageFont);
    for (HWND h : { port_l, port_c, refresh, time_l, time_c, start, line, details, copy, note })
        SendMessageW(h, WM_SETFONT, WPARAM(font), TRUE);
    SendMessageW(verdict, WM_SETFONT, WPARAM(big), TRUE);
}

void layout()
{
    RECT r;
    GetClientRect(wnd, &r);
    int m = px(14), w = r.right - 2 * m, h = px(26), y = m, label = px(48);
    auto put = [](HWND c, int x, int top, int cw, int ch) { MoveWindow(c, x, top, cw, ch, TRUE); };
    put(port_l, m, y + px(4), label, h);
    put(port_c, m + label, y, w - label - px(88), px(200));
    put(refresh, r.right - m - px(80), y - px(1), px(80), h);
    y += h + px(10);
    put(time_l, m, y + px(4), label, h);
    put(time_c, m + label, y, px(130), px(200));
    put(start, r.right - m - px(130), y - px(1), px(130), px(30));
    y += px(42);
    put(bar, m, y, w, px(14));
    y += px(20);
    put(line, m, y, w, px(20));
    y += px(26);
    put(verdict, m, y, w, px(36));
    y += px(42);
    int foot = px(64);
    put(details, m, y, w, std::max(px(40), int(r.bottom) - y - foot));
    put(note, m, r.bottom - foot + px(12), w - px(120), px(42));
    put(copy, r.right - m - px(100), r.bottom - foot + px(16), px(100), h);
}

void find_ports()
{
    ports = list_ports();
    SendMessageW(port_c, CB_RESETCONTENT, 0, 0);
    for (const auto &p : ports)
        SendMessageW(port_c, CB_ADDSTRING, 0, LPARAM(wide(p.label).c_str()));
    if (ports.empty())
        SendMessageW(port_c, CB_ADDSTRING, 0, LPARAM(L"No board found: plug it in by USB, then Refresh"));
    SendMessageW(port_c, CB_SETCURSEL, 0, 0);
    EnableWindow(start, !ports.empty());
}

void set_running(bool on)
{
    running = on;
    for (HWND h : { port_c, refresh, time_c })
        EnableWindow(h, !on);
    SetWindowTextW(start, on ? L"Stop" : L"Test the card");
    EnableWindow(start, TRUE);
    EnableWindow(copy, !on && !report.empty());
}

void begin()
{
    size_t p = size_t(SendMessageW(port_c, CB_GETCURSEL, 0, 0));
    size_t t = size_t(SendMessageW(time_c, CB_GETCURSEL, 0, 0));
    if (p >= ports.size() || t >= std::size(kMinutes))
        return;
    if (worker.joinable())
        worker.join();
    cancel = false;
    report.clear();
    shown = Verdict::None;
    SetWindowTextW(verdict, L"");
    SetWindowTextW(details, L"");
    set_running(true);
    worker = std::thread([path = ports[p].path, seconds = kMinutes[t] * 60] {
        auto *r = new Result;
        try {
            auto link = open_port(path);
            *r = run_check(*link, seconds, [](const Progress &g) { PostMessageW(wnd, kProgress, 0, LPARAM(new Progress(g))); }, cancel);
        } catch (const LinkError &e) {
            r->headline = e.what();
        }
        PostMessageW(wnd, kDone, 0, LPARAM(r));
    });
}

void done(const Result &r)
{
    static const wchar_t *const word[] = { L"", L"Good", L"Borderline", L"Bad" };
    worker.join();
    shown = r.verdict;
    report = r.report();
    SetWindowTextW(verdict, word[int(r.verdict)]);
    InvalidateRect(verdict, nullptr, TRUE);
    SetWindowTextW(line, wide(r.headline).c_str());
    std::string body = r.report();
    body = body.substr(body.find('\n') + 1);        // the verdict is above it already
    SetWindowTextW(details, wide(crlf(body)).c_str());
    SendMessageW(bar, PBM_SETPOS, r.verdict == Verdict::None ? 0 : 1000, 0);
    set_running(false);
}

void copy_report()
{
    std::wstring w = wide(crlf(report));
    HGLOBAL g = GlobalAlloc(GMEM_MOVEABLE, (w.size() + 1) * sizeof(wchar_t));
    if (!g)
        return;
    memcpy(GlobalLock(g), w.c_str(), (w.size() + 1) * sizeof(wchar_t));
    GlobalUnlock(g);
    if (OpenClipboard(wnd)) {
        EmptyClipboard();
        if (!SetClipboardData(CF_UNICODETEXT, g))
            GlobalFree(g);
        CloseClipboard();
    } else
        GlobalFree(g);
}

HWND child(const wchar_t *cls, const wchar_t *txt, DWORD style, int id = 0, DWORD ex = 0)
{
    return CreateWindowExW(ex, cls, txt, WS_CHILD | WS_VISIBLE | style, 0, 0, 0, 0, wnd, HMENU(INT_PTR(id)), nullptr, nullptr);
}

LRESULT CALLBACK proc(HWND h, UINT msg, WPARAM wp, LPARAM lp)
{
    switch (msg) {
    case WM_CREATE:
        wnd = h;
        port_l = child(L"STATIC", L"Board", 0);
        port_c = child(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP | WS_VSCROLL, IdPort);
        refresh = child(L"BUTTON", L"Refresh", WS_TABSTOP, IdRefresh);
        time_l = child(L"STATIC", L"Time", 0);
        time_c = child(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP, IdTime);
        start = child(L"BUTTON", L"Test the card", BS_DEFPUSHBUTTON | WS_TABSTOP, IdStart);
        bar = child(PROGRESS_CLASSW, L"", 0);
        line = child(L"STATIC", L"Put the card in the board, connect the board by USB and close your sender.", SS_ENDELLIPSIS | SS_NOPREFIX);
        verdict = child(L"STATIC", L"", SS_NOPREFIX);
        details = child(L"EDIT", L"", ES_MULTILINE | ES_READONLY | WS_VSCROLL | WS_TABSTOP, 0, WS_EX_CLIENTEDGE);
        note = child(L"STATIC", L"Nothing moves. The last job sent to the board is wiped; your own files on the card aren't touched.", SS_NOPREFIX);
        copy = child(L"BUTTON", L"Copy result", WS_TABSTOP | WS_DISABLED, IdCopy);
        SendMessageW(bar, PBM_SETRANGE32, 0, 1000);
        for (int m : kMinutes)
            SendMessageW(time_c, CB_ADDSTRING, 0, LPARAM((std::to_wstring(m) + (m == 1 ? L" minute" : L" minutes")).c_str()));
        SendMessageW(time_c, CB_SETCURSEL, 1, 0);
        fonts();
        find_ports();
        return 0;
    case WM_SIZE:
        layout();
        return 0;
    case WM_GETMINMAXINFO:
        if (wnd)
            reinterpret_cast<MINMAXINFO *>(lp)->ptMinTrackSize = { px(480), px(460) };
        return 0;
    case WM_DPICHANGED: {
        auto *r = reinterpret_cast<RECT *>(lp);
        fonts();
        SetWindowPos(h, nullptr, r->left, r->top, r->right - r->left, r->bottom - r->top, SWP_NOZORDER | SWP_NOACTIVATE);
        return 0;
    }
    case WM_CTLCOLORSTATIC:
        SetBkMode(HDC(wp), TRANSPARENT);
        if (HWND(lp) == verdict)
            SetTextColor(HDC(wp), shown == Verdict::Good ? RGB(16, 124, 16) : shown == Verdict::Bad ? RGB(196, 43, 28) : RGB(157, 93, 0));
        return LRESULT(GetSysColorBrush(COLOR_WINDOW));
    case WM_COMMAND:
        switch (LOWORD(wp)) {
        case IdRefresh:
            find_ports();
            break;
        case IdStart:
            if (running) {
                cancel = true;
                EnableWindow(start, FALSE);
            } else
                begin();
            break;
        case IdCopy:
            copy_report();
            break;
        }
        return 0;
    case kProgress: {
        std::unique_ptr<Progress> g(reinterpret_cast<Progress *>(lp));
        SendMessageW(bar, PBM_SETPOS, WPARAM(g->fraction * 1000), 0);
        SetWindowTextW(line, wide(g->text).c_str());
        return 0;
    }
    case kDone: {
        std::unique_ptr<Result> r(reinterpret_cast<Result *>(lp));
        done(*r);
        if (closing)
            DestroyWindow(h);
        return 0;
    }
    case WM_CLOSE:
        if (running) {                      // the test data is cleared off the board first
            closing = cancel = true;
            EnableWindow(start, FALSE);
        } else
            DestroyWindow(h);
        return 0;
    case WM_DESTROY:
        if (worker.joinable())
            worker.join();
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(h, msg, wp, lp);
}

} // namespace

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, PWSTR, int show)
{
    INITCOMMONCONTROLSEX ic{ sizeof ic, ICC_STANDARD_CLASSES | ICC_PROGRESS_CLASS };
    InitCommonControlsEx(&ic);
    WNDCLASSEXW c{};
    c.cbSize = sizeof c;
    c.lpfnWndProc = proc;
    c.hInstance = inst;
    c.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    c.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
    c.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
    c.lpszClassName = L"SDCardCheck";
    RegisterClassExW(&c);
    UINT dpi = GetDpiForSystem();
    HWND h = CreateWindowExW(0, c.lpszClassName, L"SD Card Check", WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT,
                             MulDiv(560, int(dpi), 96), MulDiv(520, int(dpi), 96), nullptr, nullptr, inst, nullptr);
    ShowWindow(h, show);
    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0)
        if (!IsDialogMessageW(h, &m)) {
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
    return 0;
}
