// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Verifies optional silent upgrade of network PlutoSDR to piiod-fast (UDP) and silent fallback to libiio.
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
using Sock = SOCKET;
static constexpr Sock kBadSock = INVALID_SOCKET;
static void closeSock(Sock s) { if (s != kBadSock) closesocket(s); }
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using Sock = int;
static constexpr Sock kBadSock = -1;
static void closeSock(Sock s) { if (s != kBadSock) close(s); }
#endif

#include "../../core/src/source/native_common.h"
#include "dect2/net/netradio.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
namespace fs = std::filesystem;

static int failures = 0;
#define CHECK(c, msg) do { if (!(c)) { std::cerr << "FAIL: " << msg << '\n'; ++failures; } } while (0)

static double (*fakeState)(const char*) = nullptr;
static void (*fakeSet)(const char*, double) = nullptr;
static double stVal(const char* key) { return std::max(0.0, fakeState(key)); }

static bool waitFor(const std::function<bool()>& ready, int ms = 2000) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    do {
        if (ready()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (std::chrono::steady_clock::now() < until);
    return ready();
}

static void setEnv(const char* key, const std::string& val) {
#ifdef _WIN32
    _putenv_s(key, val.c_str());
#else
    setenv(key, val.c_str(), 1);
#endif
}

static void putLe32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xff); p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff); p[3] = (uint8_t)((v >> 24) & 0xff);
}
static void putLe64(uint8_t* p, uint64_t v) { putLe32(p, (uint32_t)v); putLe32(p + 4, (uint32_t)(v >> 32)); }

struct MockPiiod {
    Sock listenSock = kBadSock;
    int port = 0;
    std::atomic<bool> stopFlag{false};
    std::atomic<int> sessions{0};
    std::thread th;

    bool start() {
#ifdef _WIN32
        WSADATA w{};
        WSAStartup(MAKEWORD(2, 2), &w);
#endif
        listenSock = socket(AF_INET, SOCK_STREAM, 0);
        if (listenSock == kBadSock) return false;
        int one = 1;
        setsockopt(listenSock, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        if (bind(listenSock, (sockaddr*)&addr, sizeof addr) != 0) return false;
        socklen_t alen = sizeof addr;
        getsockname(listenSock, (sockaddr*)&addr, &alen);
        port = ntohs(addr.sin_port);
        if (listen(listenSock, 4) != 0) return false;
        th = std::thread([this] { serve(); });
        return true;
    }

    void stop() {
        stopFlag = true;
        closeSock(listenSock);
        listenSock = kBadSock;
        if (th.joinable()) th.join();
    }

    void serve() {
        while (!stopFlag) {
            sockaddr_in peer{};
            socklen_t plen = sizeof peer;
            Sock c = accept(listenSock, (sockaddr*)&peer, &plen);
            if (c == kBadSock) break;
            sessions++;
            std::string line;
            char ch = 0;
            while (recv(c, &ch, 1, 0) == 1 && ch != '\n') line.push_back(ch);
            int udpPort = 0;
            const size_t up = line.find("udp=");
            if (up != std::string::npos) udpPort = atoi(line.c_str() + up + 4);
            const char* reply = "4\n";
            send(c, reply, 2, 0);
            if (udpPort > 0) {
                Sock u = socket(AF_INET, SOCK_DGRAM, 0);
                sockaddr_in dst{};
                dst.sin_family = AF_INET;
                dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
                dst.sin_port = htons((uint16_t)udpPort);
                // 16-byte header + 1456 bytes payload (364 CS16 samples of I=1024, Q=-512 -> 0.5, -0.25)
                std::vector<uint8_t> pkt(16 + 1456, 0);
                putLe32(pkt.data(), 0x31514950u); // "PIQ1"
                putLe32(pkt.data() + 4, 0u);
                int16_t* iq = reinterpret_cast<int16_t*>(pkt.data() + 16);
                for (size_t k = 0; k < 1456 / 4; k++) { iq[2 * k] = 1024; iq[2 * k + 1] = -512; }
                uint64_t off = 0;
                for (int burst = 0; burst < 400 && !stopFlag; burst++) {
                    putLe64(pkt.data() + 8, off);
                    sendto(u, (const char*)pkt.data(), (int)pkt.size(), 0, (sockaddr*)&dst, sizeof dst);
                    off += 1456;
                    // Check if client closed control socket
                    fd_set rfds;
                    FD_ZERO(&rfds);
                    FD_SET(c, &rfds);
                    timeval tv{0, 1000};
                    if (select((int)c + 1, &rfds, nullptr, nullptr, &tv) > 0) {
                        char tmp;
                        if (recv(c, &tmp, 1, 0) <= 0) break;
                    }
                }
                closeSock(u);
            }
            closeSock(c);
        }
    }
};

int main(int argc, char** argv) {
    if (argc != 2) { fprintf(stderr, "usage: test_pluto_piiod_fast <native_fakes library>\n"); return 2; }
    const fs::path dir = fs::absolute(argv[1]).parent_path() /
        ("pluto-piiod-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir);
#ifdef _WIN32
    const auto lib = dir / "libiio.dll";
#elif defined(__APPLE__)
    const auto lib = dir / "libiio.dylib";
#else
    const auto lib = dir / "libiio.so";
#endif
    fs::copy_file(argv[1], lib);
    setEnv("DECT2_NATIVE_LIBDIR", dir.string());
    setEnv("DECT2_NO_NATIVE", "0");

    native::DynLib fake;
    if (!fake.open({lib.string()}) || !fake.get(fakeState, "fake_state") || !fake.get(fakeSet, "fake_set")) return 2;
    fakeSet("pluto.rxBufferOpens", 0);

    MockPiiod srv;
    if (!srv.start()) { std::cerr << "FAIL: could not start mock piiod\n"; return 1; }
    setEnv("DECT2_PIIOD_PORT", std::to_string(srv.port));

    const auto d = native::plutoDevice("ip:127.0.0.1");
    const auto opt = std::find_if(d.settings.begin(), d.settings.end(), [](const RadioSetting& s) { return s.key == "piiodfast"; });
    CHECK(opt != d.settings.end() && opt->def == "auto" && opt->restart, "network Pluto exposes piiodfast setting defaulting to auto");

    // 1. Silent upgrade to piiod-fast UDP
    {
        auto rx = native::makePluto(d);
        IqRing ring(1 << 18);
        TuneSettings ts;
        ts.centerHz = 435e6;
        ts.sampleRate = 4e6;
        std::string err;
        CHECK(rx->start(ts, ring, err), "start with piiod-fast: " << err);
        PlutoFastState pf;
        CHECK(plutoFastState("ip:127.0.0.1", pf) && pf.active && pf.udp && pf.port == srv.port, "plutoFastState reports active UDP");
        CHECK(stVal("pluto.rxBufferOpens") == 0, "libiio RX buffer not opened when piiod-fast is active");
        std::vector<cf32> buf(1024);
        size_t got = 0;
        CHECK(waitFor([&] { got = ring.read(buf.data(), buf.size()); return got > 0; }), "samples delivered over piiod-fast UDP");
        if (got > 0) CHECK(std::abs(buf[0] - cf32(0.5f, -0.25f)) < 0.001f, "piiod-fast CS16 sample values match");
        rx->stop();
        CHECK(!plutoFastState("ip:127.0.0.1", pf), "plutoFastState cleared after stop");
    }

    // 2. Opt-out via piiodfast=off uses standard libiio
    {
        auto rx = native::makePluto(d);
        IqRing ring(1 << 18);
        TuneSettings ts;
        ts.centerHz = 435e6;
        ts.sampleRate = 4e6;
        ts.radio["piiodfast"] = "off";
        std::string err;
        CHECK(rx->start(ts, ring, err), "start with piiodfast=off: " << err);
        PlutoFastState pf;
        CHECK(!plutoFastState("ip:127.0.0.1", pf), "piiod-fast inactive when disabled");
        CHECK(stVal("pluto.rxBufferOpens") >= 1, "libiio RX buffer opened when piiodfast=off");
        rx->stop();
    }

    // 3. Silent fallback to libiio when piiod port is closed
    srv.stop();
    {
        const double before = stVal("pluto.rxBufferOpens");
        auto rx = native::makePluto(d);
        IqRing ring(1 << 18);
        TuneSettings ts;
        ts.centerHz = 435e6;
        ts.sampleRate = 4e6;
        std::string err;
        CHECK(rx->start(ts, ring, err), "silent fallback to libiio succeeds: " << err);
        PlutoFastState pf;
        CHECK(!plutoFastState("ip:127.0.0.1", pf), "piiod-fast inactive on fallback");
        CHECK(stVal("pluto.rxBufferOpens") > before, "libiio RX buffer opened on fallback");
        rx->stop();
    }

    std::error_code ec;
    fs::remove_all(dir, ec);
    if (failures) { fprintf(stderr, "%d checks failed\n", failures); return 1; }
    printf("test_pluto_piiod_fast ok\n");
    return 0;
}
