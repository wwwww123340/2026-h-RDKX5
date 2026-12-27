#define _WIN32_WINNT 0x0601
#define UNICODE
#define _UNICODE
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <commctrl.h>
#include <gdiplus.h>
#include <string>
#include <vector>
#include <deque>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <algorithm>

#define APP_TITLE L"杆球平衡监控台"
#define WM_APP_SAMPLE (WM_APP + 1)
#define WM_APP_CONNECTED (WM_APP + 2)
#define WM_APP_CONNECT_FAIL (WM_APP + 3)
#define WM_APP_DISCONNECTED (WM_APP + 4)
#define WM_APP_BALANCE (WM_APP + 5)

#define IDC_PORT_EDIT 101
#define IDC_CONNECT 102
#define IDC_DISCONNECT 103
#define IDC_DEMO 104
#define IDC_CLEAR 105
#define IDC_TARGET_EDIT 106
#define IDC_PREVIEW 107
#define IDC_IP_EDIT 108
#define IDC_BALANCE 109
#define IDC_IP_LABEL 111
#define IDC_TARGET_LABEL 110
#define IDC_SEQ_BALANCE 112
#define IDC_FAST_RETURN 113
#define IDT_TIMER 1
#define PREVIEW_PORT 8765

struct Sample {
    double t;
    double x;
    double v;
    bool valid;
    int seq;
    char status[40];
    bool balance;
    char phase[16];
    double goalDeg;
    double targetAt;
    bool hasTarget;
    double targetMm;
    int stage;
    int stages;
    double aimMm;
    double bias;
};

struct Ui {
    HWND hwnd;
    HFONT fontUI;
    HFONT fontSmall;
    HFONT fontBig;
    HFONT fontTiny;
    HFONT fontTitle;
    HFONT fontSubtitle;
    int width;
    int height;
    RECT headerRect;
    RECT toolbarRect;
    RECT chartRect;
    RECT statRect;
    RECT statusRect;
    RECT previewBox;
    RECT previewTitleRect;
    RECT previewImgRect;
    RECT portField;
    RECT ipField;
    RECT targetField;

    std::deque<Sample> history;
    std::string lastStatus;
    double lastValidT;
    bool haveValid;
    double lastX;
    double lastV;
    double target;
    bool connected;
    bool demo;
    bool previewEnabled;
    double startTick;
    double lastDemoTick;
    double lastRateCheck;
    int rateCount;
    double rateHz;
    double lastPing;
    volatile LONG serialStop;
    HANDLE serialThread;
    bool connecting;
    bool balanceRunning;
    bool balanceStarting;
    bool balanceStopping;
    bool balanceSequence;
    bool fastReturn;
    int balanceStages;
    int balanceStage;
    double balanceStart;
    double balanceSeconds;
    double balanceReqT;
    double balanceDataT;
    char balancePhase[16];
    double balanceGoal;
    std::wstring balanceNotice;
    double balanceNoticeUntil;
    bool balanceNoticeError;

    Ui() : hwnd(0), fontUI(0), fontSmall(0), fontBig(0), fontTiny(0),
           fontTitle(0), fontSubtitle(0),
           width(0), height(0), lastValidT(-1e9), haveValid(false),
           lastX(0), lastV(0), target(0), connected(false), demo(false), previewEnabled(true),
           startTick(0), lastDemoTick(0), lastRateCheck(0), rateCount(0),
           rateHz(0), lastPing(0), serialStop(0), serialThread(NULL), connecting(false),
           balanceRunning(false), balanceStarting(false), balanceStopping(false),
           balanceSequence(false), fastReturn(false), balanceStages(1), balanceStage(1),
           balanceStart(0), balanceSeconds(10.0), balanceReqT(0), balanceDataT(-1e9),
           balanceGoal(0), balanceNoticeUntil(0), balanceNoticeError(false) {
        balancePhase[0] = 0;
    }
};

static Ui g;
static std::wstring g_screenshotPath;
static CRITICAL_SECTION g_comLock;
static HANDLE g_comHandle = INVALID_HANDLE_VALUE;

static CRITICAL_SECTION g_previewLock;
static volatile LONG g_previewStop = 0;
static HANDLE g_previewThread = NULL;
static SOCKET g_previewSock = INVALID_SOCKET;
static std::vector<unsigned char> g_previewJpeg;
static unsigned long long g_previewSeq = 0;
static bool g_previewOnline = false;
static ULONG_PTR g_gdiToken = 0;
static HBRUSH g_bgBrush = NULL;
static HBRUSH g_fieldBrush = NULL;

static const COLORREF C_BG = RGB(243, 246, 251);
static const COLORREF C_CARD = RGB(255, 255, 255);
static const COLORREF C_TEXT = RGB(24, 35, 52);
static const COLORREF C_MUTED = RGB(103, 119, 141);
static const COLORREF C_BORDER = RGB(225, 232, 240);
static const COLORREF C_FIELD = RGB(247, 249, 252);
static const COLORREF C_PRIMARY = RGB(37, 99, 235);
static const COLORREF C_GREEN = RGB(16, 164, 127);
static const COLORREF C_ORANGE = RGB(235, 145, 35);
static const COLORREF C_RED = RGB(220, 78, 78);
static const COLORREF C_DARK = RGB(12, 20, 33);

static void sendSerialCommand(const char* cmd) {
    EnterCriticalSection(&g_comLock);
    if (g_comHandle != INVALID_HANDLE_VALUE && g_comHandle != NULL) {
        std::string line = std::string(cmd) + "\r\n";
        DWORD written = 0;
        WriteFile(g_comHandle, line.data(), (DWORD)line.size(), &written, NULL);
    }
    LeaveCriticalSection(&g_comLock);
}

static void closeCommHandle(HANDLE h) {
    EnterCriticalSection(&g_comLock);
    if (g_comHandle == h) g_comHandle = INVALID_HANDLE_VALUE;
    CloseHandle(h);
    LeaveCriticalSection(&g_comLock);
}

static bool saveWindowBmp(HWND hwnd, const std::wstring& path) {
    RECT wr;
    if (!GetWindowRect(hwnd, &wr)) return false;
    int w = wr.right - wr.left, h = wr.bottom - wr.top;
    if (w <= 0 || h <= 0) return false;
    HDC screen = GetDC(NULL);
    HDC mem = CreateCompatibleDC(screen);
    HBITMAP bmp = CreateCompatibleBitmap(screen, w, h);
    HBITMAP old = (HBITMAP)SelectObject(mem, bmp);
    BOOL ok = BitBlt(mem, 0, 0, w, h, screen, wr.left, wr.top, SRCCOPY);
    SelectObject(mem, old);
    if (!ok) { ok = PrintWindow(hwnd, mem, 0); }
    BITMAPINFO bi;
    memset(&bi, 0, sizeof(bi));
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = w;
    bi.bmiHeader.biHeight = h;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 24;
    bi.bmiHeader.biCompression = BI_RGB;
    int stride = ((w * 3 + 3) & ~3);
    std::vector<unsigned char> pixels((size_t)stride * h);
    GetDIBits(mem, bmp, 0, h, &pixels[0], &bi, DIB_RGB_COLORS);
    BITMAPFILEHEADER bf;
    memset(&bf, 0, sizeof(bf));
    bf.bfType = 0x4D42;
    bf.bfOffBits = sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER);
    bf.bfSize = bf.bfOffBits + (DWORD)pixels.size();
    BITMAPINFOHEADER ih = bi.bmiHeader;
    ih.biSizeImage = (DWORD)pixels.size();
    HANDLE f = CreateFileW(path.c_str(), GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    bool saved = false;
    if (f != INVALID_HANDLE_VALUE) {
        DWORD n = 0;
        WriteFile(f, &bf, sizeof(bf), &n, NULL);
        WriteFile(f, &ih, sizeof(ih), &n, NULL);
        WriteFile(f, &pixels[0], (DWORD)pixels.size(), &n, NULL);
        CloseHandle(f);
        saved = true;
    }
    DeleteObject(bmp);
    DeleteDC(mem);
    ReleaseDC(NULL, screen);
    return saved;
}

static double nowSec() {
    return (GetTickCount64() - (ULONGLONG)(g.startTick * 1000.0)) / 1000.0;
}

static double steadyNow() {
    return GetTickCount64() / 1000.0;
}

static std::wstring widen(const std::string& s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), 0, 0);
    std::wstring w(n, L'\0');
    if (n) MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

static std::string narrow(const wchar_t* w) {
    int n = WideCharToMultiByte(CP_ACP, 0, w, -1, 0, 0, 0, 0);
    if (n <= 0) return std::string();
    std::string s(n - 1, '\0');
    WideCharToMultiByte(CP_ACP, 0, w, -1, &s[0], n - 1, 0, 0);
    return s;
}

static std::wstring formatDouble(double v, int decimals = 2) {
    wchar_t buf[64];
    swprintf(buf, 64, L"%+.*f", decimals, v);
    return buf;
}

static std::wstring formatPlain(double v, int decimals = 2) {
    wchar_t buf[64];
    swprintf(buf, 64, L"%.*f", decimals, v);
    return buf;
}

/* ---------------- serial worker ---------------- */

static bool jsonNumber(const std::string& js, const char* key, double& out) {
    std::string pat = std::string("\"") + key + "\":";
    size_t p = js.find(pat);
    if (p == std::string::npos) return false;
    p += pat.size();
    while (p < js.size() && (js[p] == ' ' || js[p] == '\t')) ++p;
    if (js.compare(p, 4, "null") == 0) return false;
    char* end = 0;
    out = strtod(js.c_str() + p, &end);
    return end != js.c_str() + p;
}

static bool jsonInt(const std::string& js, const char* key, int& out) {
    double d;
    if (!jsonNumber(js, key, d)) return false;
    out = (int)d;
    return true;
}

static std::string jsonString(const std::string& js, const char* key) {
    std::string pat = std::string("\"") + key + "\":\"";
    size_t p = js.find(pat);
    if (p == std::string::npos) return std::string();
    p += pat.size();
    size_t e = js.find('"', p);
    if (e == std::string::npos) return std::string();
    return js.substr(p, e - p);
}

static bool parseBallLine(const std::string& line, Sample& s) {
    if (line.compare(0, 5, "BALL ") != 0) return false;
    size_t p = line.find('{');
    if (p == std::string::npos) return false;
    std::string js = line.substr(p);
    memset(s.status, 0, sizeof(s.status));
    memset(s.phase, 0, sizeof(s.phase));
    s.balance = false;
    s.goalDeg = 0;
    s.targetAt = 0;
    s.hasTarget = false;
    s.targetMm = 0;
    s.stage = 0;
    s.stages = 0;
    s.aimMm = 0;
    s.bias = 0;
    std::string st = jsonString(js, "status");
    strncpy(s.status, st.c_str(), sizeof(s.status) - 1);
    std::string mode = jsonString(js, "mode");
    s.balance = (mode == "balance");
    std::string ph = jsonString(js, "phase");
    strncpy(s.phase, ph.c_str(), sizeof(s.phase) - 1);
    double gd = 0;
    s.goalDeg = jsonNumber(js, "goal_deg", gd) ? gd : 0;
    double tm = 0;
    s.hasTarget = jsonNumber(js, "target_mm", tm);
    s.targetMm = s.hasTarget ? tm : 0;
    int stage = 0, stages = 0;
    if (jsonInt(js, "stage", stage)) s.stage = stage;
    if (jsonInt(js, "stages", stages)) s.stages = stages;
    double aim = 0, bias = 0;
    if (jsonNumber(js, "aim_mm", aim)) s.aimMm = aim;
    if (jsonNumber(js, "bias", bias)) s.bias = bias;
    double x = 0, v = 0;
    bool hx = jsonNumber(js, "x", x);
    bool hv = jsonNumber(js, "v", v);
    int seq = 0;
    jsonInt(js, "seq", seq);
    s.seq = seq;
    s.x = hx ? x : 0;
    s.v = hv ? v : 0;
    s.valid = (st == "ok" && hx);
    s.t = nowSec();
    return true;
}

static void postSerialEvent(UINT msg, WPARAM w, LPARAM l) {
    if (g.hwnd) PostMessage(g.hwnd, msg, w, l);
}

static DWORD WINAPI serialWorker(LPVOID param) {
    std::string port = *(std::string*)param;
    delete (std::string*)param;
    std::wstring wport = widen(port);
    std::wstring path = L"\\\\.\\" + wport;
    HANDLE h = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL,
                           OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        postSerialEvent(WM_APP_CONNECT_FAIL, 0, (LPARAM)GetLastError());
        return 0;
    }
    DCB dcb;
    memset(&dcb, 0, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        DWORD e = GetLastError();
        CloseHandle(h);
        postSerialEvent(WM_APP_CONNECT_FAIL, 0, (LPARAM)e);
        return 0;
    }
    dcb.BaudRate = CBR_115200;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    if (!SetCommState(h, &dcb)) {
        DWORD e = GetLastError();
        CloseHandle(h);
        postSerialEvent(WM_APP_CONNECT_FAIL, 0, (LPARAM)e);
        return 0;
    }
    SetupComm(h, 4096, 4096);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    COMMTIMEOUTS to;
    memset(&to, 0, sizeof(to));
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 50;
    SetCommTimeouts(h, &to);
    EnterCriticalSection(&g_comLock);
    g_comHandle = h;
    LeaveCriticalSection(&g_comLock);
    postSerialEvent(WM_APP_CONNECTED, 0, 0);

    std::string buf;
    char tmp[512];
    while (!g.serialStop) {
        DWORD got = 0;
        BOOL ok = ReadFile(h, tmp, sizeof(tmp), &got, NULL);
        if (!ok) {
            DWORD e = GetLastError();
            closeCommHandle(h);
            postSerialEvent(WM_APP_DISCONNECTED, 0, (LPARAM)e);
            return 0;
        }
        if (got) {
            buf.append(tmp, got);
            if (buf.size() > 8192) buf.erase(0, buf.size() - 4096);
            size_t pos;
            while ((pos = buf.find('\n')) != std::string::npos) {
                std::string line = buf.substr(0, pos);
                buf.erase(0, pos + 1);
                while (!line.empty() && (line[line.size() - 1] == '\r' || line[line.size() - 1] == '\n'))
                    line.erase(line.size() - 1);
                Sample s;
                if (parseBallLine(line, s)) {
                    Sample* sp = new Sample(s);
                    if (!g.hwnd || !PostMessage(g.hwnd, WM_APP_SAMPLE, 0, (LPARAM)sp)) delete sp;
                } else if (line.compare(0, 12, "BALANCE_EVT ") == 0) {
                    std::string* ev = new std::string(line.substr(12));
                    if (!g.hwnd || !PostMessage(g.hwnd, WM_APP_BALANCE, 0, (LPARAM)ev)) delete ev;
                }
            }
        }
    }
    closeCommHandle(h);
    return 0;
}

static void stopSerial() {
    if (g.connected) {
        sendSerialCommand("BALL_CTL STOP");
        Sleep(80);
    }
    g.serialStop = 1;
    if (g.serialThread) {
        WaitForSingleObject(g.serialThread, 2000);
        CloseHandle(g.serialThread);
        g.serialThread = NULL;
    }
    g.connected = false;
    g.connecting = false;
}

static void startSerial(HWND hwnd) {
    if (g.serialThread) stopSerial();
    wchar_t portW[64] = {0};
    GetDlgItemTextW(hwnd, IDC_PORT_EDIT, portW, 63);
    std::string port = narrow(portW);
    for (size_t i = 0; i < port.size(); ++i) port[i] = (char)toupper((unsigned char)port[i]);
    if (port.size() < 4 || port.compare(0, 3, "COM") != 0) {
        MessageBoxW(hwnd, L"串口号格式应类似 COM3", L"提示", MB_ICONWARNING | MB_OK);
        return;
    }
    g.serialStop = 0;
    g.connecting = true;
    g.connected = false;
    g.demo = false;
    CheckDlgButton(hwnd, IDC_DEMO, BST_UNCHECKED);
    std::string* p = new std::string(port);
    g.serialThread = CreateThread(NULL, 0, serialWorker, p, 0, NULL);
    if (!g.serialThread) {
        delete p;
        g.connecting = false;
        MessageBoxW(hwnd, L"无法创建串口读取线程", L"错误", MB_ICONERROR | MB_OK);
    }
    InvalidateRect(hwnd, NULL, FALSE);
}

/* ---------------- WiFi MJPEG preview ---------------- */

static DWORD WINAPI previewWorker(LPVOID param) {
    std::string host = *(std::string*)param;
    delete (std::string*)param;
    while (!g_previewStop) {
        SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == INVALID_SOCKET) { Sleep(500); continue; }
        sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(PREVIEW_PORT);
        if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
            closesocket(s);
            Sleep(800);
            continue;
        }
        u_long nb = 1;
        ioctlsocket(s, FIONBIO, &nb);
        bool ok = false;
        int rc = connect(s, (sockaddr*)&addr, sizeof(addr));
        if (rc == 0) {
            ok = true;
        } else if (WSAGetLastError() == WSAEWOULDBLOCK) {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(s, &wfds);
            timeval tv;
            tv.tv_sec = 0;
            tv.tv_usec = 600000;
            int sel = select(0, NULL, &wfds, NULL, &tv);
            if (sel > 0) {
                int soerr = 0;
                int slen = sizeof(soerr);
                getsockopt(s, SOL_SOCKET, SO_ERROR, (char*)&soerr, &slen);
                ok = (soerr == 0);
            }
        }
        if (!ok) {
            closesocket(s);
            Sleep(400);
            continue;
        }
        EnterCriticalSection(&g_previewLock);
        g_previewSock = s;
        g_previewOnline = true;
        LeaveCriticalSection(&g_previewLock);
        char req[512];
        _snprintf(req, sizeof(req) - 1,
                  "GET /stream.mjpg HTTP/1.1\r\nHost: %s:%d\r\nConnection: close\r\n\r\n",
                  host.c_str(), PREVIEW_PORT);
        send(s, req, (int)strlen(req), 0);
        std::vector<unsigned char> buf;
        buf.reserve(65536);
        while (!g_previewStop) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(s, &rfds);
            timeval tv;
            tv.tv_sec = 0;
            tv.tv_usec = 300000;
            int sel = select(0, &rfds, NULL, NULL, &tv);
            if (sel < 0) break;
            if (sel == 0) continue;
            char tmp[8192];
            int n = recv(s, tmp, sizeof(tmp), 0);
            if (n <= 0) break;
            buf.insert(buf.end(), (unsigned char*)tmp, (unsigned char*)tmp + n);
            size_t start = 0;
            while (start + 1 < buf.size()) {
                size_t soi = start;
                while (soi + 1 < buf.size() && !(buf[soi] == 0xFF && buf[soi + 1] == 0xD8)) ++soi;
                if (soi + 1 >= buf.size()) { start = buf.size(); break; }
                size_t eoi = soi + 2;
                while (eoi + 1 < buf.size() && !(buf[eoi] == 0xFF && buf[eoi + 1] == 0xD9)) ++eoi;
                if (eoi + 1 >= buf.size()) { start = soi; break; }
                EnterCriticalSection(&g_previewLock);
                g_previewJpeg.assign(buf.begin() + soi, buf.begin() + eoi + 2);
                g_previewSeq++;
                LeaveCriticalSection(&g_previewLock);
                start = eoi + 2;
            }
            if (start > 0) buf.erase(buf.begin(), buf.begin() + start);
            if (buf.size() > 4 * 1024 * 1024) buf.clear();
        }
        EnterCriticalSection(&g_previewLock);
        if (g_previewSock == s) g_previewSock = INVALID_SOCKET;
        g_previewOnline = false;
        LeaveCriticalSection(&g_previewLock);
        closesocket(s);
        if (g_previewStop) break;
        Sleep(300);
    }
    return 0;
}

static void stopPreview() {
    g_previewStop = 1;
    EnterCriticalSection(&g_previewLock);
    if (g_previewSock != INVALID_SOCKET) {
        shutdown(g_previewSock, SD_BOTH);
    }
    LeaveCriticalSection(&g_previewLock);
    if (g_previewThread) {
        WaitForSingleObject(g_previewThread, 2000);
        CloseHandle(g_previewThread);
        g_previewThread = NULL;
    }
    EnterCriticalSection(&g_previewLock);
    g_previewSock = INVALID_SOCKET;
    g_previewOnline = false;
    LeaveCriticalSection(&g_previewLock);
}

static void startPreview(HWND hwnd) {
    stopPreview();
    if (!g.previewEnabled) return;
    wchar_t ipW[64] = {0};
    GetDlgItemTextW(hwnd, IDC_IP_EDIT, ipW, 63);
    std::string ip = narrow(ipW);
    if (ip.empty()) return;
    EnterCriticalSection(&g_previewLock);
    g_previewJpeg.clear();
    g_previewSeq++;
    g_previewOnline = false;
    LeaveCriticalSection(&g_previewLock);
    g_previewStop = 0;
    std::string* p = new std::string(ip);
    g_previewThread = CreateThread(NULL, 0, previewWorker, p, 0, NULL);
    if (!g_previewThread) delete p;
}

/* ---------------- demo data ---------------- */

static Sample makeDemo(double t) {
    Sample s;
    memset(&s, 0, sizeof(s));
    double w1 = 0.42 * t;
    double x = 9.0 * sin(w1) + 2.5 * sin(1.57 * t + 0.7) + 0.5 * sin(7.3 * t);
    double v = 9.0 * 0.42 * cos(w1) + 2.5 * 1.57 * cos(1.57 * t + 0.7) + 0.5 * 7.3 * cos(7.3 * t);
    s.t = t;
    s.x = x;
    s.v = v;
    s.valid = true;
    s.seq = (int)(t * 20);
    strcpy(s.status, "ok");
    return s;
}

static void startDemo(bool fillHistory) {
    double t = nowSec();
    g.demo = true;
    g.lastDemoTick = t - 0.05;
    g.history.clear();
    if (fillHistory) {
        double begin = t - 20.0;
        for (double tt = begin; tt < t; tt += 0.05) {
            Sample d = makeDemo(tt);
            d.targetAt = g.target;
            g.history.push_back(d);
        }
        if (!g.history.empty()) {
            const Sample& s = g.history.back();
            g.lastX = s.x;
            g.lastV = s.v;
            g.haveValid = true;
            g.lastValidT = s.t;
        }
        g.lastStatus = "ok";
    }
}

static void clearHistory(HWND hwnd) {
    g.history.clear();
    g.haveValid = false;
    g.lastStatus.clear();
    g.rateCount = 0;
    g.rateHz = 0;
    InvalidateRect(hwnd, NULL, FALSE);
}

/* ---------------- layout ---------------- */

static void layoutControls(HWND hwnd) {
    RECT rc;
    GetClientRect(hwnd, &rc);
    g.width = rc.right;
    g.height = rc.bottom;

    const int margin = 24;
    g.headerRect = RECT{margin, 12, g.width - margin, 72};
    g.toolbarRect = RECT{margin, 78, g.width - margin, 164};

    int x = g.toolbarRect.left + 16;
    int fieldTop = g.toolbarRect.top + 34;
    int fieldH = 36;
    g.portField = RECT{x, fieldTop, x + 100, fieldTop + fieldH};
    x = g.portField.right + 12;
    g.ipField = RECT{x, fieldTop, x + 150, fieldTop + fieldH};
    x = g.ipField.right + 12;
    g.targetField = RECT{x, fieldTop, x + 168, fieldTop + fieldH};

    MoveWindow(GetDlgItem(hwnd, IDC_PORT_EDIT), g.portField.left + 10, g.portField.top + 6,
               g.portField.right - g.portField.left - 20, 24, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_IP_EDIT), g.ipField.left + 10, g.ipField.top + 6,
               g.ipField.right - g.ipField.left - 20, 24, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_TARGET_EDIT), g.targetField.left + 10, g.targetField.top + 6,
               g.targetField.right - g.targetField.left - 20, 24, TRUE);

    int right = g.toolbarRect.right - 16;
    int controlY = g.toolbarRect.top + 33;
    int previewToggleW = 112, demoW = 112, clearW = 96, disconnectW = 92, connectW = 92;
    int balanceW = 104;
    int seqW = 122;
    int previewX = right - previewToggleW;
    int demoX = previewX - 12 - demoW;
    int clearX = demoX - 12 - clearW;
    int disconnectX = clearX - 10 - disconnectW;
    int connectX = disconnectX - 10 - connectW;
    int balanceX = connectX - 12 - balanceW;
    int seqX = balanceX - 8 - seqW;
    MoveWindow(GetDlgItem(hwnd, IDC_FAST_RETURN), seqX, controlY - 26, seqW, 24, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_SEQ_BALANCE), seqX, controlY, seqW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_BALANCE), balanceX, controlY, balanceW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_CONNECT), connectX, controlY, connectW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_DISCONNECT), disconnectX, controlY, disconnectW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_CLEAR), clearX, controlY, clearW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_DEMO), demoX, controlY, demoW, 38, TRUE);
    MoveWindow(GetDlgItem(hwnd, IDC_PREVIEW), previewX, controlY, previewToggleW, 38, TRUE);

    g.statRect = RECT{margin, g.toolbarRect.bottom + 16, g.width - margin, g.toolbarRect.bottom + 122};

    int chartTop = g.statRect.bottom + 16;
    int chartBottom = g.height - 44;
    if (chartBottom < chartTop + 180) chartBottom = chartTop + 180;
    int availW = g.statRect.right - g.statRect.left;
    int previewW = (int)(availW * 0.36);
    if (previewW < 370) previewW = 370;
    if (previewW > 540) previewW = 540;
    if (previewW > availW - 480) previewW = availW - 480;
    if (previewW < 320) previewW = 320;
    int previewRight = g.statRect.right;
    int previewLeft = previewRight - previewW;
    g.previewBox = RECT{previewLeft, chartTop, previewRight, chartBottom};
    g.previewTitleRect = RECT{previewLeft + 16, chartTop + 8, previewRight - 16, chartTop + 40};
    int imageW = previewW - 24;
    g.previewImgRect = RECT{previewLeft + 12, chartTop + 48,
                            previewRight - 12, chartTop + 48 + (imageW * 9) / 16};

    g.chartRect = RECT{margin, chartTop, previewLeft - 16, chartBottom};
    g.statusRect = RECT{margin, g.height - 32, g.width - margin, g.height - 8};
}

/* ---------------- drawing helpers ---------------- */

static void fillRectColor(HDC dc, const RECT& r, COLORREF c) {
    HBRUSH b = CreateSolidBrush(c);
    FillRect(dc, &r, b);
    DeleteObject(b);
}

static Gdiplus::Color gpColor(COLORREF c, BYTE alpha = 255) {
    return Gdiplus::Color(alpha, GetRValue(c), GetGValue(c), GetBValue(c));
}

static void addRoundRect(Gdiplus::GraphicsPath& path, const RECT& r, int radius) {
    int w = r.right - r.left;
    int h = r.bottom - r.top;
    int d = std::min(radius * 2, std::min(w, h));
    if (d < 2) {
        path.AddRectangle(Gdiplus::Rect(r.left, r.top, w, h));
        return;
    }
    path.AddArc(r.left, r.top, d, d, 180, 90);
    path.AddArc(r.right - d, r.top, d, d, 270, 90);
    path.AddArc(r.right - d, r.bottom - d, d, d, 0, 90);
    path.AddArc(r.left, r.bottom - d, d, d, 90, 90);
    path.CloseFigure();
}

static void roundRect(HDC dc, const RECT& r, COLORREF fill, COLORREF stroke,
                      int radius = 10, int strokeWidth = 1) {
    Gdiplus::Graphics gfx(dc);
    gfx.SetSmoothingMode(Gdiplus::SmoothingModeAntiAlias);
    Gdiplus::GraphicsPath path;
    addRoundRect(path, r, radius);
    Gdiplus::SolidBrush brush(gpColor(fill));
    gfx.FillPath(&brush, &path);
    if (strokeWidth > 0) {
        Gdiplus::Pen pen(gpColor(stroke), (Gdiplus::REAL)strokeWidth);
        gfx.DrawPath(&pen, &path);
    }
}

static void drawDot(HDC dc, int x, int y, int radius, COLORREF color) {
    HBRUSH b = CreateSolidBrush(color);
    HPEN p = CreatePen(PS_SOLID, 1, color);
    HBRUSH ob = (HBRUSH)SelectObject(dc, b);
    HPEN op = (HPEN)SelectObject(dc, p);
    Ellipse(dc, x - radius, y - radius, x + radius + 1, y + radius + 1);
    SelectObject(dc, ob);
    SelectObject(dc, op);
    DeleteObject(b);
    DeleteObject(p);
}

static void drawTextRect(HDC dc, const RECT& r, const std::wstring& text, COLORREF color,
                         UINT format, HFONT font) {
    HFONT old = (HFONT)SelectObject(dc, font ? font : g.fontUI);
    SetTextColor(dc, color);
    SetBkMode(dc, TRANSPARENT);
    RECT rr = r;
    DrawTextW(dc, text.c_str(), (int)text.size(), &rr, format | DT_NOPREFIX);
    SelectObject(dc, old);
}

static void drawOwnerControl(const DRAWITEMSTRUCT* dis) {
    int id = dis->CtlID;
    bool enabled = !(dis->itemState & ODS_DISABLED);
    bool pressed = (dis->itemState & ODS_SELECTED) != 0;
    bool checked = id == IDC_FAST_RETURN ? g.fastReturn : (id == IDC_DEMO) ? g.demo : g.previewEnabled;
    wchar_t text[96] = {0};
    GetWindowTextW(dis->hwndItem, text, 95);
    RECT r = dis->rcItem;
    HDC dc = dis->hDC;

    if (id == IDC_DEMO || id == IDC_PREVIEW || id == IDC_FAST_RETURN) {
        fillRectColor(dc, r, C_CARD);
        int sw = 34, sh = 20;
        int sx = r.left + 2;
        int sy = r.top + (r.bottom - r.top - sh) / 2;
        COLORREF track = !enabled ? RGB(218, 224, 232) :
                         (checked ? (id == IDC_PREVIEW ? C_PRIMARY : C_ORANGE) : RGB(196, 205, 216));
        RECT tr = {sx, sy, sx + sw, sy + sh};
        roundRect(dc, tr, track, track, 10, 0);
        int kx = checked ? sx + sw - 10 : sx + 10;
        drawDot(dc, kx, sy + sh / 2, 7, RGB(255, 255, 255));
        RECT lr = {sx + sw + 10, r.top, r.right, r.bottom};
        drawTextRect(dc, lr, text, enabled ? C_TEXT : RGB(155, 165, 178),
                     DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontUI);
        return;
    }

    COLORREF fill = C_CARD, border = C_BORDER, foreground = C_TEXT;
    if (id == IDC_CONNECT) {
        fill = enabled ? (pressed ? RGB(29, 78, 216) : C_PRIMARY) : RGB(224, 230, 238);
        border = fill;
        foreground = enabled ? RGB(255, 255, 255) : RGB(145, 156, 170);
    } else if (id == IDC_DISCONNECT) {
        fill = pressed ? RGB(254, 242, 242) : C_CARD;
        border = enabled ? RGB(238, 172, 172) : C_BORDER;
        foreground = enabled ? C_RED : RGB(155, 165, 178);
    } else if (id == IDC_BALANCE || id == IDC_SEQ_BALANCE) {
        bool seqIdle = (id == IDC_SEQ_BALANCE) && !g.balanceSequence && enabled;
        if (g.balanceStopping) {
            fill = RGB(254, 242, 242);
            border = enabled ? RGB(238, 172, 172) : C_BORDER;
            foreground = enabled ? C_RED : RGB(155, 165, 178);
        } else if (g.balanceRunning) {
            fill = pressed ? RGB(254, 228, 228) : RGB(254, 242, 242);
            border = enabled ? RGB(238, 150, 150) : C_BORDER;
            foreground = enabled ? C_RED : RGB(155, 165, 178);
        } else {
            fill = enabled ? (pressed ? RGB(13, 148, 112) : (seqIdle ? C_PRIMARY : C_GREEN)) : RGB(224, 230, 238);
            border = fill;
            foreground = enabled ? RGB(255, 255, 255) : RGB(145, 156, 170);
        }
    } else {
        fill = pressed ? RGB(237, 242, 249) : C_FIELD;
        border = C_BORDER;
        foreground = enabled ? C_TEXT : RGB(155, 165, 178);
    }
    RECT rr = {r.left + 1, r.top + 1, r.right - 1, r.bottom - 1};
    roundRect(dc, rr, fill, border, 8, 1);
    drawTextRect(dc, rr, text, foreground, DT_CENTER | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    if ((dis->itemState & ODS_FOCUS) && enabled) {
        RECT fr = {r.left + 5, r.top + 5, r.right - 5, r.bottom - 5};
        HPEN p = CreatePen(PS_DOT, 1, enabled && id == IDC_CONNECT ? RGB(190, 210, 255) : C_MUTED);
        HPEN op = (HPEN)SelectObject(dc, p);
        HBRUSH ob = (HBRUSH)SelectObject(dc, GetStockObject(NULL_BRUSH));
        RoundRect(dc, fr.left, fr.top, fr.right, fr.bottom, 6, 6);
        SelectObject(dc, op);
        SelectObject(dc, ob);
        DeleteObject(p);
    }
}

static void dashedLine(HDC dc, int x1, int y1, int x2, int y2, COLORREF c) {
    HPEN pen = CreatePen(PS_DASH, 1, c);
    HPEN old = (HPEN)SelectObject(dc, pen);
    MoveToEx(dc, x1, y1, NULL);
    LineTo(dc, x2, y2);
    SelectObject(dc, old);
    DeleteObject(pen);
}

static void solidLine(HDC dc, int x1, int y1, int x2, int y2, COLORREF c, int width = 1) {
    HPEN pen = CreatePen(PS_SOLID, width, c);
    HPEN old = (HPEN)SelectObject(dc, pen);
    MoveToEx(dc, x1, y1, NULL);
    LineTo(dc, x2, y2);
    SelectObject(dc, old);
    DeleteObject(pen);
}

struct PanelBox {
    RECT r;
    std::wstring title;
    std::wstring value;
    COLORREF accent;
    bool big;
};

static void drawPreviewPanel(HDC dc) {
    roundRect(dc, g.previewBox, C_CARD, C_BORDER, 12, 1);
    RECT titleLeft = g.previewTitleRect;
    titleLeft.right -= 104;
    drawTextRect(dc, titleLeft, L"视觉识别画面", C_TEXT,
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    std::vector<unsigned char> jpg;
    bool online = false;
    EnterCriticalSection(&g_previewLock);
    jpg = g_previewJpeg;
    online = g_previewOnline;
    LeaveCriticalSection(&g_previewLock);

    RECT badge = {g.previewTitleRect.right - 92, g.previewTitleRect.top + 3,
                  g.previewTitleRect.right, g.previewTitleRect.bottom - 3};
    COLORREF badgeColor = online ? C_GREEN : C_MUTED;
    roundRect(dc, badge, online ? RGB(232, 248, 242) : RGB(241, 244, 248),
              online ? RGB(190, 231, 217) : C_BORDER, 10, 1);
    drawDot(dc, badge.left + 12, (badge.top + badge.bottom) / 2, 3, badgeColor);
    RECT badgeText = {badge.left + 21, badge.top, badge.right - 6, badge.bottom};
    drawTextRect(dc, badgeText, online ? L"预览在线" : L"等待连接", badgeColor,
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    solidLine(dc, g.previewBox.left + 12, g.previewBox.top + 44,
              g.previewBox.right - 12, g.previewBox.top + 44, C_BORDER);

    fillRectColor(dc, g.previewImgRect, C_DARK);
    bool drawn = false;
    if (!jpg.empty() && g_gdiToken) {
        HGLOBAL hMem = GlobalAlloc(GMEM_MOVEABLE, jpg.size());
        if (hMem) {
            void* p = GlobalLock(hMem);
            if (p) memcpy(p, &jpg[0], jpg.size());
            GlobalUnlock(hMem);
            IStream* stream = NULL;
            if (SUCCEEDED(CreateStreamOnHGlobal(hMem, TRUE, &stream)) && stream) {
                {
                    Gdiplus::Bitmap bmp(stream, FALSE);
                    if (bmp.GetLastStatus() == Gdiplus::Ok) {
                        Gdiplus::Graphics gfx(dc);
                        gfx.SetInterpolationMode(Gdiplus::InterpolationModeHighQualityBicubic);
                        gfx.SetPixelOffsetMode(Gdiplus::PixelOffsetModeHighQuality);
                        int iw = g.previewImgRect.right - g.previewImgRect.left;
                        int ih = g.previewImgRect.bottom - g.previewImgRect.top;
                        gfx.DrawImage(&bmp, g.previewImgRect.left, g.previewImgRect.top, iw, ih);
                        drawn = true;
                    }
                }
                stream->Release();
            } else {
                GlobalFree(hMem);
            }
        }
    }
    if (!drawn) {
        const wchar_t* msg = L"等待摄像头画面";
        if (g.demo) msg = L"演示模式 · 无视频输入";
        else if (!online) msg = L"连接后自动获取板端视频流";
        RECT textR = g.previewImgRect;
        drawTextRect(dc, textR, msg, RGB(127, 145, 168),
                     DT_CENTER | DT_VCENTER | DT_SINGLELINE, g.fontUI);
    }

    int infoTop = g.previewImgRect.bottom + 16;
    RECT infoTitle = {g.previewBox.left + 16, infoTop, g.previewBox.right - 16, infoTop + 24};
    drawTextRect(dc, infoTitle, L"链路信息", C_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    const wchar_t* labels[] = {L"识别主链路", L"预览编码", L"传输方式"};
    const wchar_t* values[] = {L"30 FPS", L"MJPEG · 8 FPS", L"WiFi · 端口 8765"};
    for (int i = 0; i < 3; ++i) {
        int y = infoTop + 30 + i * 28;
        RECT lr = {g.previewBox.left + 16, y, g.previewBox.left + 120, y + 24};
        RECT vr = {g.previewBox.left + 120, y, g.previewBox.right - 16, y + 24};
        drawTextRect(dc, lr, labels[i], C_MUTED, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
        drawTextRect(dc, vr, values[i], C_TEXT, DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    }
    RECT note = {g.previewBox.left + 16, g.previewBox.bottom - 38,
                 g.previewBox.right - 16, g.previewBox.bottom - 12};
    drawTextRect(dc, note, L"独立编码线程，不占用 30 FPS 识别主循环", C_MUTED,
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
}

static void drawChart(HDC dc, const RECT& area, double now) {
    roundRect(dc, area, C_DARK, RGB(31, 45, 63), 12, 1);
    const int leftPad = 68;
    const int rightPad = 24;
    const int topPad = 74;
    const int bottomPad = 32;
    int w = area.right - area.left;
    int h = area.bottom - area.top;
    if (w < 200 || h < 150) return;
    int innerL = area.left + leftPad;
    int innerR = area.right - rightPad;
    int innerT = area.top + topPad;
    int innerB = area.bottom - bottomPad;
    int gap = 30;
    int usableH = innerB - innerT - gap;
    int topT = innerT;
    int topB = innerT + (int)(usableH * 0.56);
    int botT = topB + gap;
    int botB = innerB;

    drawTextRect(dc, RECT{area.left + 18, area.top + 10, area.left + 190, area.top + 36},
                 L"实时趋势", RGB(230, 238, 248), DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    drawTextRect(dc, RECT{area.right - 180, area.top + 10, area.right - 18, area.top + 36},
                 L"20 秒滑动窗口", RGB(112, 135, 161), DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    solidLine(dc, area.left + 16, area.top + 42, area.right - 16, area.top + 42, RGB(31, 45, 63));

    double win = 20.0;
    double t0 = now - win;
    double t1 = now;
    if (t1 - t0 < 1.0) t1 = t0 + 1.0;

    // visible range
    double pmin = 1e30, pmax = -1e30;
    bool any = false;
    for (size_t i = 0; i < g.history.size(); ++i) {
        const Sample& s = g.history[i];
        if (!s.valid || s.t < t0 - 0.5) continue;
        pmin = std::min(pmin, s.x);
        pmax = std::max(pmax, s.x);
        any = true;
    }
    if (!any) { pmin = -10; pmax = 10; }
    pmin = std::min(pmin, g.target);
    pmax = std::max(pmax, g.target);
    double pspan = pmax - pmin;
    if (pspan < 6.0) {
        double mid = (pmin + pmax) * 0.5;
        pmin = mid - 3.0;
        pmax = mid + 3.0;
        pspan = 6.0;
    } else {
        pmin -= pspan * 0.12;
        pmax += pspan * 0.12;
        pspan = pmax - pmin;
    }

    double emin = 1e30, emax = -1e30;
    bool eany = false;
    for (size_t i = 0; i < g.history.size(); ++i) {
        const Sample& s = g.history[i];
        if (!s.valid || s.t < t0 - 0.5) continue;
        double e = s.x - s.targetAt;
        emin = std::min(emin, e);
        emax = std::max(emax, e);
        eany = true;
    }
    if (!eany) { emin = -5; emax = 5; }
    emin = std::min(emin, 0.0);
    emax = std::max(emax, 0.0);
    double espan = emax - emin;
    if (espan < 4.0) {
        double mid = (emin + emax) * 0.5;
        emin = mid - 2.0;
        emax = mid + 2.0;
        espan = 4.0;
    } else {
        emin -= espan * 0.12;
        emax += espan * 0.12;
        espan = emax - emin;
    }

    // grid vertical time every 2 s
    for (int i = 0; i <= 10; ++i) {
        int x = innerL + (innerR - innerL) * i / 10;
        solidLine(dc, x, topT, x, botB, RGB(29, 43, 59));
        if (i % 1 == 0) {
            wchar_t lab[16];
            int secs = (int)(-(10 - i) * 2);
            if (secs == 0) swprintf(lab, 16, L"now");
            else swprintf(lab, 16, L"%ds", secs);
            RECT lr = {x - 20, botB + 4, x + 24, botB + 22};
            drawTextRect(dc, lr, lab, RGB(104, 127, 153), DT_CENTER | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
        }
    }

    // top panel grid + labels
    for (int i = 0; i <= 4; ++i) {
        int y = topT + (topB - topT) * i / 4;
        solidLine(dc, innerL, y, innerR, y, RGB(29, 43, 59));
        double val = pmax - pspan * i / 4.0;
        RECT lr = {area.left + 6, y - 9, innerL - 6, y + 9};
        drawTextRect(dc, lr, formatPlain(val, 1), RGB(139, 159, 183), DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    }
    for (int i = 0; i <= 4; ++i) {
        int y = botT + (botB - botT) * i / 4;
        solidLine(dc, innerL, y, innerR, y, RGB(29, 43, 59));
        double val = emax - espan * i / 4.0;
        RECT lr = {area.left + 6, y - 9, innerL - 6, y + 9};
        drawTextRect(dc, lr, formatPlain(val, 2), RGB(139, 159, 183), DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    }

    // panel titles
    drawTextRect(dc, RECT{innerL, topT - 24, innerR, topT - 4}, L"球位置 x (mm)", RGB(199, 216, 235),
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    std::wstring leg1 = L"目标 = " + formatPlain(g.target, 2) + L" mm";
    drawTextRect(dc, RECT{innerR - 280, topT - 24, innerR, topT - 4}, leg1, RGB(247, 197, 66),
                 DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);

    drawTextRect(dc, RECT{innerL, botT - 21, innerR, botT - 3}, L"偏差 e = x - 目标 (mm)", RGB(199, 216, 235),
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);

    // target line top panel
    auto mapYTop = [&](double val) -> int {
        double f = (pmax - val) / pspan;
        return topT + (int)(f * (topB - topT));
    };
    auto mapYBot = [&](double val) -> int {
        double f = (emax - val) / espan;
        return botT + (int)(f * (botB - botT));
    };
    auto mapX = [&](double t) -> int {
        double f = (t - t0) / (t1 - t0);
        return innerL + (int)(f * (innerR - innerL));
    };

    dashedLine(dc, innerL, mapYTop(g.target), innerR, mapYTop(g.target), RGB(247, 197, 66));

    // series
    HPEN penPos = CreatePen(PS_SOLID, 2, RGB(52, 211, 235));
    HPEN penErr = CreatePen(PS_SOLID, 2, RGB(251, 146, 96));
    HPEN oldPen = (HPEN)SelectObject(dc, penPos);
    bool started = false;
    int lastPx = 0, lastPy = 0;
    double prevT = -1e9;
    for (size_t i = 0; i < g.history.size(); ++i) {
        const Sample& s = g.history[i];
        if (!s.valid) { started = false; continue; }
        if (s.t < t0) continue;
        int px = mapX(s.t);
        int py = mapYTop(s.x);
        if (started && s.t - prevT < 0.6) {
            MoveToEx(dc, lastPx, lastPy, NULL);
            LineTo(dc, px, py);
        }
        lastPx = px; lastPy = py; prevT = s.t; started = true;
    }
    // error series
    SelectObject(dc, penErr);
    started = false;
    prevT = -1e9;
    for (size_t i = 0; i < g.history.size(); ++i) {
        const Sample& s = g.history[i];
        if (!s.valid) { started = false; continue; }
        if (s.t < t0) continue;
        int px = mapX(s.t);
        int py = mapYBot(s.x - s.targetAt);
        if (started && s.t - prevT < 0.6) {
            MoveToEx(dc, lastPx, lastPy, NULL);
            LineTo(dc, px, py);
        }
        lastPx = px; lastPy = py; prevT = s.t; started = true;
    }
    SelectObject(dc, oldPen);
    DeleteObject(penPos);
    DeleteObject(penErr);
    dashedLine(dc, innerL, mapYBot(0.0), innerR, mapYBot(0.0), RGB(140, 160, 80));

    // live dot
    if (g.haveValid && g.lastValidT >= t0 - 0.5) {
        int px = mapX(std::min(std::max(g.lastValidT, t0), t1));
        int py = mapYTop(g.lastX);
        HBRUSH b = CreateSolidBrush(RGB(52, 211, 235));
        HPEN p = CreatePen(PS_SOLID, 1, RGB(52, 211, 235));
        HBRUSH ob = (HBRUSH)SelectObject(dc, b);
        HPEN op = (HPEN)SelectObject(dc, p);
        Ellipse(dc, px - 4, py - 4, px + 4, py + 4);
        SelectObject(dc, ob);
        SelectObject(dc, op);
        DeleteObject(b);
        DeleteObject(p);
    }
}

static void paintUi(HDC targetDC) {
    RECT client;
    GetClientRect(g.hwnd, &client);
    int w = client.right, h = client.bottom;
    if (w <= 0 || h <= 0) return;
    HDC mem = CreateCompatibleDC(targetDC);
    HBITMAP bmp = CreateCompatibleBitmap(targetDC, w, h);
    HBITMAP oldBmp = (HBITMAP)SelectObject(mem, bmp);

    fillRectColor(mem, client, C_BG);
    double now = nowSec();
    bool validFresh = g.haveValid && (now - g.lastValidT) < 0.8 && g.lastStatus == "ok";

    // Header
    RECT brandMark = {g.headerRect.left, g.headerRect.top + 5, g.headerRect.left + 5, g.headerRect.top + 37};
    roundRect(mem, brandMark, C_PRIMARY, C_PRIMARY, 3, 0);
    drawTextRect(mem, RECT{g.headerRect.left + 18, g.headerRect.top, g.headerRect.left + 520, g.headerRect.top + 38},
                 L"杆球平衡监控台", C_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTitle);
    drawTextRect(mem, RECT{g.headerRect.left + 18, g.headerRect.top + 38, g.headerRect.left + 760, g.headerRect.bottom},
                 L"RDK X5  ·  任意位置平衡（左负右正，单位 mm）  ·  双环控制与实时视觉", C_MUTED,
                 DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSubtitle);

    std::wstring linkText = L"未连接";
    COLORREF linkColor = C_MUTED;
    COLORREF linkBg = RGB(237, 241, 246);
    if (g.demo) {
        linkText = L"演示模式";
        linkColor = C_ORANGE;
        linkBg = RGB(255, 247, 232);
    } else if (g.connected) {
        wchar_t rate[32];
        swprintf(rate, 32, L"%.1f", g.rateHz);
        linkText = std::wstring(L"已连接  ·  ") + rate + L" Hz";
        linkColor = C_GREEN;
        linkBg = RGB(231, 248, 242);
    } else if (g.connecting) {
        linkText = L"正在连接";
        linkColor = C_PRIMARY;
        linkBg = RGB(235, 242, 255);
    }
    RECT linkBadge = {g.headerRect.right - 184, g.headerRect.top + 9, g.headerRect.right, g.headerRect.top + 43};
    roundRect(mem, linkBadge, linkBg, linkBg, 17, 0);
    drawDot(mem, linkBadge.left + 16, (linkBadge.top + linkBadge.bottom) / 2, 4, linkColor);
    drawTextRect(mem, RECT{linkBadge.left + 29, linkBadge.top, linkBadge.right - 10, linkBadge.bottom},
                 linkText, linkColor, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);

    // Connection toolbar
    roundRect(mem, g.toolbarRect, C_CARD, C_BORDER, 12, 1);
    drawTextRect(mem, RECT{g.portField.left, g.toolbarRect.top + 8, g.portField.right, g.portField.top - 2},
                 L"串口", C_MUTED, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    drawTextRect(mem, RECT{g.ipField.left, g.toolbarRect.top + 8, g.ipField.right, g.ipField.top - 2},
                 L"板端 IP", C_MUTED, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    drawTextRect(mem, RECT{g.targetField.left, g.toolbarRect.top + 8, g.targetField.right, g.targetField.top - 2},
                 L"目标位置 mm（左负右正）", C_MUTED, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    roundRect(mem, g.portField, C_FIELD, C_BORDER, 7, 1);
    roundRect(mem, g.ipField, C_FIELD, C_BORDER, 7, 1);
    roundRect(mem, g.targetField, C_FIELD, C_BORDER, 7, 1);

    // Metric cards
    int gap = 12;
    int bw = (g.statRect.right - g.statRect.left - 3 * gap) / 4;
    RECT cards[4];
    COLORREF accents[4] = {RGB(52, 153, 235), C_ORANGE, RGB(117, 96, 235), C_GREEN};
    for (int i = 0; i < 4; ++i) {
        cards[i].left = g.statRect.left + i * (bw + gap);
        cards[i].right = (i == 3) ? g.statRect.right : cards[i].left + bw;
        cards[i].top = g.statRect.top;
        cards[i].bottom = g.statRect.bottom;
        roundRect(mem, cards[i], C_CARD, C_BORDER, 12, 1);
        RECT accent = {cards[i].left + 16, cards[i].top + 17, cards[i].left + 20, cards[i].bottom - 17};
        roundRect(mem, accent, accents[i], accents[i], 2, 0);
    }

    const wchar_t* labels[] = {L"当前球位置", L"离目标偏差", L"钢球速度", L"视觉 / 串口状态"};
    for (int i = 0; i < 4; ++i) {
        drawTextRect(mem, RECT{cards[i].left + 32, cards[i].top + 9, cards[i].right - 12, cards[i].top + 31},
                     labels[i], C_MUTED, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontSmall);
    }
    std::wstring xtext = validFresh ? (formatDouble(g.lastX) + L" mm") : L"-- mm";
    drawTextRect(mem, RECT{cards[0].left + 32, cards[0].top + 34, cards[0].right - 12, cards[0].bottom - 7},
                 xtext, C_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontBig);

    double err = g.lastX - g.target;
    COLORREF ecol = validFresh && fabs(err) <= 1.0 ? C_GREEN : (validFresh ? C_RED : C_TEXT);
    std::wstring etext = validFresh ? (formatDouble(err) + L" mm") : L"-- mm";
    drawTextRect(mem, RECT{cards[1].left + 32, cards[1].top + 34, cards[1].right - 12, cards[1].bottom - 7},
                 etext, ecol, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontBig);

    std::wstring vtext = validFresh ? (formatDouble(g.lastV, 1) + L" mm/s") : L"-- mm/s";
    drawTextRect(mem, RECT{cards[2].left + 32, cards[2].top + 34, cards[2].right - 12, cards[2].bottom - 7},
                 vtext, C_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontBig);

    std::wstring stText = L"未连接";
    COLORREF stCol = C_MUTED;
    if (g.demo) {
        stText = L"演示数据";
        stCol = C_ORANGE;
    } else if (g.connected) {
        if (validFresh) { stText = L"识别正常"; stCol = C_GREEN; }
        else if (!g.lastStatus.empty()) { stText = widen(g.lastStatus); stCol = C_RED; }
        else { stText = L"等待数据"; stCol = C_MUTED; }
    } else if (g.connecting) {
        stText = L"正在连接";
        stCol = C_PRIMARY;
    }
    drawTextRect(mem, RECT{cards[3].left + 32, cards[3].top + 34, cards[3].right - 12, cards[3].bottom - 7},
                 stText, stCol, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontBig);

    drawChart(mem, g.chartRect, now);
    drawPreviewPanel(mem);

    std::wstring leftStatus;
    COLORREF leftColor = C_MUTED;
    if (g.balanceRunning) {
        double remain = g.balanceSeconds - (now - g.balanceStart);
        if (remain < 0) remain = 0;
        if (g.balanceStopping) {
            leftStatus = L"正在停止平衡…";
            leftColor = C_RED;
        } else {
            bool fresh = (now - g.balanceDataT) < 0.8;
            wchar_t tail[64];
            swprintf(tail, 64, L" · 剩余 %.1f s", remain);
            std::wstring phase = widen(std::string(g.balancePhase[0] ? g.balancePhase : "init"));
            if (g.balanceSequence && g.balanceStages > 1) {
                wchar_t seqbuf[32];
                swprintf(seqbuf, 32, L"%d/%d", g.balanceStage > 0 ? g.balanceStage : 1,
                         g.balanceStages);
                leftStatus = (g.fastReturn ? L"极速序列 · " : L"稳定序列 · ") + std::wstring(seqbuf) +
                             L" · 目标 " + formatDouble(g.target, 2) +
                             L" mm · 控制 " + phase + L" · 目标角 " +
                             formatDouble(g.balanceGoal, 2) + L"°" +
                             (fresh ? L"" : L" · 等待识别") + tail;
            } else {
                leftStatus = L"平衡运行中 · 目标 " + formatDouble(g.target, 2) + L" mm · 阶段 " +
                             phase + L" · 目标角 " +
                             formatDouble(g.balanceGoal, 2) + L"°" +
                             (fresh ? L"" : L" · 等待识别") + tail;
            }
            leftColor = C_PRIMARY;
        }
    } else if (g.balanceStarting) {
        leftStatus = L"正在启动平衡…";
        leftColor = C_PRIMARY;
    } else if (now < g.balanceNoticeUntil) {
        leftStatus = g.balanceNotice;
        leftColor = g.balanceNoticeError ? C_RED : C_GREEN;
    } else if (g.demo) {
        leftStatus = L"演示模式 · 曲线为模拟数据";
    } else if (g.connected) {
        leftStatus = L"在线监视 · 输入目标位置（±50 mm，左负右正）后可启动平衡或序列";
    } else if (g.connecting) {
        leftStatus = L"正在连接板端…";
    } else {
        leftStatus = L"尚未连接 · 连接后可监视并启动平衡";
    }
    drawTextRect(mem, RECT{g.statusRect.left, g.statusRect.top, g.statusRect.right - 500, g.statusRect.bottom},
                 leftStatus, leftColor, DT_LEFT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    if (g.connected) {
        wchar_t port[64] = {0};
        GetDlgItemTextW(g.hwnd, IDC_PORT_EDIT, port, 63);
        std::wstring details = std::wstring(port) + L"  ·  115200 8N1  ·  WiFi 视频预览";
        drawTextRect(mem, RECT{g.statusRect.right - 520, g.statusRect.top, g.statusRect.right, g.statusRect.bottom},
                     details, C_MUTED, DT_RIGHT | DT_VCENTER | DT_SINGLELINE, g.fontTiny);
    }

    BitBlt(targetDC, 0, 0, w, h, mem, 0, 0, SRCCOPY);
    SelectObject(mem, oldBmp);
    DeleteObject(bmp);
    DeleteDC(mem);
}

/* ---------------- window proc ---------------- */

static void updateControlsEnabled() {
    bool busySerial = g.connected || g.connecting;
    bool online = g.connected && !g.demo;
    EnableWindow(GetDlgItem(g.hwnd, IDC_CONNECT), !busySerial && !g.demo);
    EnableWindow(GetDlgItem(g.hwnd, IDC_DISCONNECT), busySerial);
    EnableWindow(GetDlgItem(g.hwnd, IDC_PORT_EDIT), !busySerial && !g.demo);
    EnableWindow(GetDlgItem(g.hwnd, IDC_TARGET_EDIT),
                 !g.balanceRunning && !g.balanceStarting && !g.balanceStopping);
    HWND bal = GetDlgItem(g.hwnd, IDC_BALANCE);
    EnableWindow(bal, online && !g.balanceStarting && !g.balanceStopping);
    SetWindowTextW(bal, g.balanceStopping ? L"停止中" :
                        (g.balanceStarting ? L"启动中" :
                         (g.balanceRunning ? L"停止平衡" : L"启动平衡")));
    EnableWindow(GetDlgItem(g.hwnd, IDC_FAST_RETURN),
                 !g.balanceRunning && !g.balanceStarting && !g.balanceStopping);
    HWND seq = GetDlgItem(g.hwnd, IDC_SEQ_BALANCE);
    EnableWindow(seq, online && !g.balanceRunning && !g.balanceStarting && !g.balanceStopping);
    SetWindowTextW(seq, g.balanceSequence && g.balanceStopping ? L"停止中" :
                        (g.balanceSequence && g.balanceStarting ? L"启动中" :
                         (g.balanceSequence && g.balanceRunning ? L"序列运行中" : (g.fastReturn ? L"极速 50→-50" : L"序列 50→-50"))));
    InvalidateRect(g.hwnd, NULL, FALSE);
}

static void setBalanceNotice(const std::wstring& text, bool error) {
    g.balanceNotice = text;
    g.balanceNoticeError = error;
    g.balanceNoticeUntil = nowSec() + 8.0;
}

static void resetBalanceState() {
    g.balanceRunning = false;
    g.balanceStarting = false;
    g.balanceStopping = false;
    g.balanceSequence = false;
    g.balanceStages = 1;
    g.balanceStage = 1;
    g.balanceDataT = -1e9;
    g.balancePhase[0] = 0;
    g.balanceGoal = 0;
    g.balanceNotice.clear();
    g.balanceNoticeUntil = 0;
    g.balanceNoticeError = false;
}

static void handleSample(HWND hwnd, Sample* sp) {
    if (!sp) return;
    g.lastStatus = sp->status;
    double sampleTarget = g.target;
    if (sp->balance) {
        if (sp->hasTarget) {
            sampleTarget = sp->targetMm;
            if (fabs(sampleTarget - g.target) > 1e-9) {
                g.target = sampleTarget;
                wchar_t tbuf[32];
                swprintf(tbuf, 32, L"%.2f", g.target);
                SetDlgItemTextW(hwnd, IDC_TARGET_EDIT, tbuf);
            }
        }
        if (sp->stages > 0) g.balanceStages = sp->stages;
        if (sp->stage > 0) g.balanceStage = sp->stage;
    }
    sp->targetAt = sampleTarget;
    if (sp->valid) {
        g.lastX = sp->x;
        g.lastV = sp->v;
        g.haveValid = true;
        g.lastValidT = sp->t;
        g.history.push_back(*sp);
        g.rateCount++;
    }
    if (sp->balance) {
        g.balanceDataT = sp->t;
        strncpy(g.balancePhase, sp->phase, sizeof(g.balancePhase) - 1);
        g.balancePhase[sizeof(g.balancePhase) - 1] = 0;
        g.balanceGoal = sp->goalDeg;
        if (!g.balanceRunning) {
            g.balanceRunning = true;
            g.balanceStarting = false;
            g.balanceStopping = false;
            g.balanceStart = sp->t;
            updateControlsEnabled();
        }
    }
    delete sp;
    // purge old history
    double t = nowSec();
    while (!g.history.empty() && g.history.front().t < t - 42.0) g.history.pop_front();
    InvalidateRect(hwnd, NULL, FALSE);
}

static void updateTargetFromEdit(HWND hwnd) {
    wchar_t buf[64] = {0};
    GetDlgItemTextW(hwnd, IDC_TARGET_EDIT, buf, 63);
    wchar_t* end = 0;
    double v = wcstod(buf, &end);
    while (end && *end == L' ') ++end;
    if (end != buf && end && *end == L'\0' && v == v && v > -1000 && v < 1000) {
        g.target = v;
    }
}

static bool readTargetFromEdit(HWND hwnd, double& out) {
    wchar_t buf[64] = {0};
    GetDlgItemTextW(hwnd, IDC_TARGET_EDIT, buf, 63);
    wchar_t* end = 0;
    double v = wcstod(buf, &end);
    while (end && *end == L' ') ++end;
    if (end == buf || !end || *end != L'\0') return false;
    if (v != v || v < -50.0 || v > 50.0) return false;
    out = v;
    return true;
}

static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
    case WM_CREATE: {
        g.hwnd = hwnd;
        g.startTick = steadyNow();
        HFONT f = CreateFontW(-14, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                              OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                              DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei UI");
        g.fontUI = f;
        g.fontSmall = CreateFontW(-14, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                  OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                  DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei UI");
        g.fontBig = CreateFontW(-32, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                DEFAULT_PITCH | FF_DONTCARE, L"Consolas");
        g.fontTiny = CreateFontW(-12, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                 OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                 DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei UI");
        g.fontTitle = CreateFontW(-27, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                  OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                  DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei UI");
        g.fontSubtitle = CreateFontW(-13, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                     OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                     DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei UI");
        g_bgBrush = CreateSolidBrush(C_BG);
        g_fieldBrush = CreateSolidBrush(C_FIELD);

        HWND child;
        child = CreateWindowExW(0, L"EDIT", L"COM3", WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL | ES_CENTER,
                                0, 0, 100, 24, hwnd, (HMENU)IDC_PORT_EDIT, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"连接设备", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 92, 38, hwnd, (HMENU)IDC_CONNECT, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"断开", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 92, 38, hwnd, (HMENU)IDC_DISCONNECT, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"演示数据", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX | BS_OWNERDRAW,
                              0, 0, 112, 38, hwnd, (HMENU)IDC_DEMO, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"清空曲线", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 96, 38, hwnd, (HMENU)IDC_CLEAR, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowExW(0, L"EDIT", L"0.00", WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL | ES_CENTER,
                                0, 0, 100, 24, hwnd, (HMENU)IDC_TARGET_EDIT, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowExW(0, L"EDIT", L"192.168.137.238", WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL,
                                0, 0, 150, 24, hwnd, (HMENU)IDC_IP_EDIT, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"视频预览", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX | BS_OWNERDRAW,
                              0, 0, 112, 38, hwnd, (HMENU)IDC_PREVIEW, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        CheckDlgButton(hwnd, IDC_PREVIEW, BST_CHECKED);
        child = CreateWindowW(L"BUTTON", L"启动平衡", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 104, 38, hwnd, (HMENU)IDC_BALANCE, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"极速模式", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 122, 24, hwnd, (HMENU)IDC_FAST_RETURN, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);
        child = CreateWindowW(L"BUTTON", L"序列 50→-50", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW,
                              0, 0, 122, 38, hwnd, (HMENU)IDC_SEQ_BALANCE, NULL, NULL);
        SendMessageW(child, WM_SETFONT, (WPARAM)g.fontUI, TRUE);

        layoutControls(hwnd);
        updateControlsEnabled();
        SetTimer(hwnd, IDT_TIMER, 50, NULL);
        return 0;
    }
    case WM_SIZE:
        if (wParam != SIZE_MINIMIZED) {
            layoutControls(hwnd);
            InvalidateRect(hwnd, NULL, FALSE);
        }
        return 0;
    case WM_GETMINMAXINFO: {
        MINMAXINFO* mmi = (MINMAXINFO*)lParam;
        mmi->ptMinTrackSize.x = 1340;
        mmi->ptMinTrackSize.y = 760;
        return 0;
    }
    case WM_DRAWITEM:
        drawOwnerControl((const DRAWITEMSTRUCT*)lParam);
        return TRUE;
    case WM_CTLCOLOREDIT: {
        HDC dc = (HDC)wParam;
        SetTextColor(dc, C_TEXT);
        SetBkColor(dc, C_FIELD);
        return (LRESULT)g_fieldBrush;
    }
    case WM_CTLCOLORSTATIC: {
        HDC dc = (HDC)wParam;
        SetTextColor(dc, C_TEXT);
        SetBkMode(dc, TRANSPARENT);
        return (LRESULT)g_bgBrush;
    }
    case WM_COMMAND: {
        int id = LOWORD(wParam);
        if (id == IDC_CONNECT && HIWORD(wParam) == BN_CLICKED) {
            resetBalanceState();
            startSerial(hwnd);
            startPreview(hwnd);
            updateControlsEnabled();
        } else if (id == IDC_DISCONNECT && HIWORD(wParam) == BN_CLICKED) {
            stopSerial();
            stopPreview();
            resetBalanceState();
            updateControlsEnabled();
        } else if (id == IDC_DEMO && HIWORD(wParam) == BN_CLICKED) {
            bool checked = !g.demo;
            if (checked) {
                stopSerial();
                stopPreview();
                resetBalanceState();
                startDemo(true);
                g.connected = false;
                g.connecting = false;
            } else {
                g.demo = false;
                g.history.clear();
                g.haveValid = false;
                g.lastStatus.clear();
            }
            updateControlsEnabled();
        } else if (id == IDC_PREVIEW && HIWORD(wParam) == BN_CLICKED) {
            g.previewEnabled = !g.previewEnabled;
            if (g.previewEnabled) {
                if (g.connected) startPreview(hwnd);
            } else {
                stopPreview();
            }
            InvalidateRect(hwnd, NULL, FALSE);
        } else if (id == IDC_CLEAR && HIWORD(wParam) == BN_CLICKED) {
            clearHistory(hwnd);
            if (g.demo) startDemo(false);
        } else if (id == IDC_BALANCE && HIWORD(wParam) == BN_CLICKED) {
            if (!g.connected || g.balanceStarting || g.balanceStopping) return 0;
            if (g.balanceRunning) {
                sendSerialCommand("BALL_CTL BALANCE STOP");
                g.balanceStopping = true;
                g.balanceNotice.clear();
                g.balanceNoticeUntil = 0;
            } else {
                double targetValue = 0.0;
                if (!readTargetFromEdit(hwnd, targetValue)) {
                    setBalanceNotice(L"目标位置无效：请输入 -50 ~ +50 mm（左负右正）", true);
                    InvalidateRect(hwnd, NULL, FALSE);
                    return 0;
                }
                g.target = targetValue;
                int secs = (g.haveValid && fabs(g.lastX - targetValue) > 3.0) ? 12 : 10;
                char cmd[96];
                snprintf(cmd, sizeof(cmd), "BALL_CTL BALANCE START %d %.2f", secs, targetValue);
                sendSerialCommand(cmd);
                g.balanceStarting = true;
                g.balanceReqT = nowSec();
                g.balanceDataT = -1e9;
                g.balancePhase[0] = 0;
                g.balanceGoal = 0;
                g.balanceNotice.clear();
                g.balanceNoticeUntil = 0;
            }
            updateControlsEnabled();
            InvalidateRect(hwnd, NULL, FALSE);
        } else if (id == IDC_FAST_RETURN && HIWORD(wParam) == BN_CLICKED) {
            if (g.balanceRunning || g.balanceStarting || g.balanceStopping) return 0;
            g.fastReturn = !g.fastReturn;
            InvalidateRect(GetDlgItem(hwnd, IDC_FAST_RETURN), NULL, FALSE);
            updateControlsEnabled();
        } else if (id == IDC_SEQ_BALANCE && HIWORD(wParam) == BN_CLICKED) {
            if (!g.connected || g.balanceRunning || g.balanceStarting || g.balanceStopping) return 0;
            sendSerialCommand(g.fastReturn ? "BALL_CTL BALANCE FAST 25 50 -50" :
                                             "BALL_CTL BALANCE START 25 50 -50");
            g.balanceSequence = true;
            g.balanceStages = 2;
            g.balanceStage = 1;
            g.target = 50.0;
            g.balanceStarting = true;
            g.balanceReqT = nowSec();
            g.balanceDataT = -1e9;
            g.balancePhase[0] = 0;
            g.balanceGoal = 0;
            g.balanceNotice.clear();
            g.balanceNoticeUntil = 0;
            updateControlsEnabled();
            InvalidateRect(hwnd, NULL, FALSE);
        } else if (id == IDC_TARGET_EDIT && HIWORD(wParam) == EN_CHANGE) {
            updateTargetFromEdit(hwnd);
            InvalidateRect(hwnd, NULL, FALSE);
        }
        return 0;
    }
    case WM_TIMER:
        if (wParam == 2) {
            KillTimer(hwnd, 2);
            if (!g_screenshotPath.empty()) {
                SetForegroundWindow(hwnd);
                saveWindowBmp(hwnd, g_screenshotPath);
            }
            PostMessage(hwnd, WM_CLOSE, 0, 0);
            return 0;
        }
        if (wParam == IDT_TIMER) {
            double t = nowSec();
            if (g.connected && steadyNow() - g.lastPing >= 1.0) {
                sendSerialCommand("BALL_CTL PING");
                g.lastPing = steadyNow();
            }
            if (g.demo) {
                while (t - g.lastDemoTick >= 0.05) {
                    g.lastDemoTick += 0.05;
                    Sample s = makeDemo(g.lastDemoTick);
                    s.targetAt = g.target;
                    g.history.push_back(s);
                    g.lastX = s.x;
                    g.lastV = s.v;
                    g.haveValid = true;
                    g.lastValidT = g.lastDemoTick;
                    g.lastStatus = "ok";
                    g.rateCount++;
                }
                while (!g.history.empty() && g.history.front().t < t - 42.0) g.history.pop_front();
            }
            if (t - g.lastRateCheck >= 1.0) {
                if (g.lastRateCheck > 0) {
                    g.rateHz = g.rateCount / (t - g.lastRateCheck);
                }
                g.lastRateCheck = t;
                g.rateCount = 0;
            }
            if (g.balanceStarting && t - g.balanceReqT > 8.0) {
                g.balanceStarting = false;
                setBalanceNotice(L"启动超时：未收到板端确认", true);
                updateControlsEnabled();
            } else if (g.balanceRunning && !g.balanceStopping &&
                       t - g.balanceStart > g.balanceSeconds + 6.0) {
                g.balanceRunning = false;
                setBalanceNotice(L"平衡状态超时", true);
                updateControlsEnabled();
            }
            updateTargetFromEdit(hwnd);
            InvalidateRect(hwnd, NULL, FALSE);
        }
        return 0;
    case WM_APP_CONNECTED:
        g.connected = true;
        g.connecting = false;
        sendSerialCommand("BALL_CTL START");
        g.lastPing = steadyNow();
        updateControlsEnabled();
        return 0;
    case WM_APP_CONNECT_FAIL: {
        DWORD e = (DWORD)lParam;
        if (g.serialThread) {
            WaitForSingleObject(g.serialThread, 1000);
            CloseHandle(g.serialThread);
            g.serialThread = NULL;
        }
        g.connected = false;
        g.connecting = false;
        stopPreview();
        resetBalanceState();
        wchar_t msg[160];
        swprintf(msg, 160, L"无法打开串口（错误码 %lu）。\n请确认 COM3 未被其他程序占用、设备在线。", (unsigned long)e);
        MessageBoxW(hwnd, msg, L"串口连接失败", MB_ICONERROR | MB_OK);
        updateControlsEnabled();
        return 0;
    }
    case WM_APP_DISCONNECTED: {
        if (g.serialThread) {
            WaitForSingleObject(g.serialThread, 1000);
            CloseHandle(g.serialThread);
            g.serialThread = NULL;
        }
        g.connected = false;
        g.connecting = false;
        stopPreview();
        resetBalanceState();
        updateControlsEnabled();
        return 0;
    }
    case WM_APP_BALANCE: {
        std::string* ev = (std::string*)lParam;
        if (!ev) return 0;
        std::string state = jsonString(*ev, "state");
        if (state == "started") {
            double sec = 10.0;
            jsonNumber(*ev, "seconds", sec);
            int stages = 1;
            if (jsonInt(*ev, "stages", stages)) {
                g.balanceStages = stages > 0 ? stages : 1;
                g.balanceSequence = (g.balanceStages > 1);
                g.balanceStage = 1;
            } else {
                g.balanceStages = 1;
            }
            double tgt = g.target;
            if (jsonNumber(*ev, "target_mm", tgt)) {
                g.target = tgt;
                wchar_t tbuf[32];
                swprintf(tbuf, 32, L"%.2f", tgt);
                SetDlgItemTextW(hwnd, IDC_TARGET_EDIT, tbuf);
            }
            g.balanceStarting = false;
            g.balanceRunning = true;
            g.balanceStopping = false;
            g.balanceStart = nowSec();
            g.balanceSeconds = sec > 0 ? sec : 10.0;
            g.balanceDataT = -1e9;
            g.balancePhase[0] = 0;
            g.balanceGoal = 0;
            g.balanceNotice.clear();
            g.balanceNoticeUntil = 0;
        } else if (state == "stopped") {
            g.balanceStarting = false;
            g.balanceRunning = false;
            g.balanceStopping = false;
            g.balanceSequence = false;
            setBalanceNotice(L"平衡已停止", false);
        } else if (state == "done") {
            bool wasSeq = g.balanceSequence && g.balanceStages > 1;
            g.balanceStarting = false;
            g.balanceRunning = false;
            g.balanceStopping = false;
            if (wasSeq) {
                double settled, finalX, left, right, last;
                int passed;
                if (jsonNumber(*ev, "settled_s", settled) && jsonNumber(*ev, "final_mm", finalX)
                    && jsonNumber(*ev, "left_min", left) && jsonNumber(*ev, "right_max", right)
                    && jsonNumber(*ev, "last_step_s", last) && jsonInt(*ev, "pass5", passed)) {
                    std::wstring notice = passed ? L"5 秒达标" : L"5 秒未达标";
                    notice += settled < 0 ? L" · 未稳住" : L" · 稳定 " + formatDouble(settled, 2) + L" s";
                    notice += L" · 最后微调 " + formatDouble(last, 2) + L" s · 范围 " +
                              formatDouble(left, 2) + L" 至 " + formatDouble(right, 2) +
                              L" mm · 末值 " + formatDouble(finalX, 2) + L" mm";
                    setBalanceNotice(notice, false);
                    g.balanceNoticeUntil = nowSec() + 30.0;
                } else {
                    setBalanceNotice(L"序列完成 · 最终目标 " + formatDouble(g.target, 2) + L" mm", false);
                }
                g.balanceSequence = false;
            } else {
                setBalanceNotice(L"平衡完成 · 目标 " + formatDouble(g.target, 2) + L" mm", false);
            }
        } else if (state == "error") {
            std::string msg = jsonString(*ev, "msg");
            g.balanceStarting = false;
            g.balanceRunning = false;
            g.balanceStopping = false;
            g.balanceSequence = false;
            setBalanceNotice(msg.empty() ? L"平衡出错" : (L"平衡出错：" + widen(msg)), true);
        }
        delete ev;
        updateControlsEnabled();
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;
    }
    case WM_APP_SAMPLE:
        handleSample(hwnd, (Sample*)lParam);
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(hwnd, &ps);
        paintUi(dc);
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_DESTROY:
        KillTimer(hwnd, IDT_TIMER);
        stopPreview();
        stopSerial();
        if (g.fontUI) DeleteObject(g.fontUI);
        if (g.fontSmall) DeleteObject(g.fontSmall);
        if (g.fontBig) DeleteObject(g.fontBig);
        if (g.fontTiny) DeleteObject(g.fontTiny);
        if (g.fontTitle) DeleteObject(g.fontTitle);
        if (g.fontSubtitle) DeleteObject(g.fontSubtitle);
        if (g_bgBrush) DeleteObject(g_bgBrush);
        if (g_fieldBrush) DeleteObject(g_fieldBrush);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

static void enableDpiAware() {
    typedef BOOL(WINAPI* Fn)();
    HMODULE u = GetModuleHandleW(L"user32.dll");
    if (u) {
        Fn f = (Fn)GetProcAddress(u, "SetProcessDPIAware");
        if (f) f();
    }
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, PWSTR cmdLine, int nCmdShow) {
    enableDpiAware();
    Gdiplus::GdiplusStartupInput gdiInput;
    Gdiplus::GdiplusStartup(&g_gdiToken, &gdiInput, NULL);
    WSADATA wsaData;
    WSAStartup(MAKEWORD(2, 2), &wsaData);
    InitializeCriticalSection(&g_comLock);
    InitializeCriticalSection(&g_previewLock);
    INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_STANDARD_CLASSES};
    InitCommonControlsEx(&icc);

    WNDCLASSEXW wc;
    memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.hbrBackground = NULL;
    wc.lpszClassName = L"BallMonitorWnd";
    if (!RegisterClassExW(&wc)) return 1;

    HWND hwnd = CreateWindowExW(0, L"BallMonitorWnd", APP_TITLE,
                                WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
                                CW_USEDEFAULT, CW_USEDEFAULT, 1440, 900,
                                NULL, NULL, hInst, NULL);
    if (!hwnd) return 2;
    ShowWindow(hwnd, nCmdShow);
    UpdateWindow(hwnd);

    // optional command line: --demo / --autoconnect / --port COM4
    std::wstring args = cmdLine ? cmdLine : L"";
    bool wantDemo = args.find(L"--demo") != std::wstring::npos;
    bool wantConnect = args.find(L"--autoconnect") != std::wstring::npos;
    size_t pp = args.find(L"--port ");
    if (pp != std::wstring::npos) {
        std::wstring rest = args.substr(pp + 7);
        if (!rest.empty()) {
            size_t sp = rest.find(L' ');
            std::wstring port = sp == std::wstring::npos ? rest : rest.substr(0, sp);
            SetDlgItemTextW(hwnd, IDC_PORT_EDIT, port.c_str());
        }
    }
    if (wantDemo) {
        CheckDlgButton(hwnd, IDC_DEMO, BST_CHECKED);
        startDemo(true);
        updateControlsEnabled();
    } else if (wantConnect) {
        startSerial(hwnd);
        startPreview(hwnd);
        updateControlsEnabled();
    }

    size_t sp = args.find(L"--screenshot ");
    if (sp != std::wstring::npos) {
        std::wstring rest = args.substr(sp + 13);
        size_t end = rest.find(L' ');
        std::wstring path = (end == std::wstring::npos) ? rest : rest.substr(0, end);
        if (path.size() >= 2 && path[0] == L'"' && path[path.size() - 1] == L'"')
            path = path.substr(1, path.size() - 2);
        g_screenshotPath = path;
        int delay = 2500;
        size_t dp = args.find(L"--shot-delay ");
        if (dp != std::wstring::npos) delay = (int)wcstol(args.substr(dp + 13).c_str(), NULL, 10);
        SetTimer(hwnd, 2, delay > 100 ? delay : 100, NULL);
    }

    MSG msg;
    while (GetMessageW(&msg, NULL, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    stopPreview();
    DeleteCriticalSection(&g_previewLock);
    DeleteCriticalSection(&g_comLock);
    WSACleanup();
    if (g_gdiToken) Gdiplus::GdiplusShutdown(g_gdiToken);
    return (int)msg.wParam;
}
