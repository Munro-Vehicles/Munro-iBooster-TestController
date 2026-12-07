// host_test.cpp - host-side checks for ibst_controller.h (no hardware needed)
// Built as C++11, the same language level as the Arduino Due toolchain:
//   g++ -std=c++11 -O2 -Wall -Wextra -pedantic -o host_test test/host_test.cpp
//   ./host_test [test/capture_external_brake_request.csv]
#include "../ibst_test_controller/ibst_controller.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <functional>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>

using namespace ibst;
static int failures = 0;
#define CHECK(cond, msg) do { if (cond) std::printf("PASS  %s\n", msg); else { std::printf("FAIL  %s\n", msg); ++failures; } } while (0)

static CanFrame hexFrame(uint32_t id, const char* h) {
    CanFrame f{id, uint8_t(std::strlen(h) / 2), {0}};
    for (int i = 0; i < f.dlc; ++i) f.data[i] = uint8_t(std::stoul(std::string(h + 2 * i, 2), nullptr, 16));
    return f;
}
static bool same(const CanFrame& a, const CanFrame& b) { return a.id == b.id && a.dlc == b.dlc && !std::memcmp(a.data, b.data, a.dlc); }
static unsigned pVirtRaw(const CanFrame& f) { return (f.data[5] >> 3) | ((f.data[6] & 0x3F) << 5); }

// ---------- simulated iBooster: integrates the flow target into OUTPUT rod travel (input rod held at 0 for simplicity) ----------
struct SimIbooster {
    float outRodMm = 0.0f, maxRodMm = 20.0f;
    uint8_t ctr = 0, ctr8e = 0;
    IbstStatus status = IbstStatus::Ready;
    bool ext = false;
    uint16_t q = FLOW_ZERO;

    void onFrame(const CanFrame& f) {
        if (f.id == ID_ESP_PRIVATE2 && checkFrame(f)) {
            ext = f.data[1] & 0x40;
            q = uint16_t(f.data[2] | f.data[3] << 8);
        }
    }
    void step10ms() {
        if (ext && status != IbstStatus::Failure) {
            float flow = (int(q) - int(FLOW_ZERO)) / FLOW_LSB_PER_MLPS;   // ml/s
            outRodMm += flow * 0.01f * 0.5f;                               // 0.5 mm per ml, arbitrary
            outRodMm = clampT(outRodMm, 0.0f, maxRodMm);
        }
    }
    CanFrame status39D() {
        uint64_t v = 0;
        v |= uint64_t(ctr & 0x0F) << 8;
        IbstStatus s = (status == IbstStatus::Ready && ext) ? IbstStatus::Actuation : status;
        v |= uint64_t(uint8_t(s) & 0x7) << 12;
        v |= uint64_t(1) << 16;                                   // brakes not applied
        v |= uint64_t((ext ? 3 : 0) & 0x7) << 18;                 // EXTERNAL_BRAKE_REQUEST
        v |= uint64_t(uint16_t(std::lround(5.0f / 0.015625f)) & 0xFFF) << 21;   // input rod 0 mm
        CanFrame f{ID_IBST_STATUS, 5, {0}};
        for (int i = 0; i < 5; ++i) f.data[i] = uint8_t(v >> (8 * i));
        f.data[0] = teslaSum(f, 0);
        ctr = (ctr + 1) & 0x0F;
        return f;
    }
    CanFrame frame38E() {
        const uint16_t in = uint16_t(std::lround(5.0f / 0.015625f));
        const uint16_t out = uint16_t(std::lround((outRodMm + 5.0f) / 0.015625f));
        CanFrame f{ID_IBST_PRIV1, 6, {0, uint8_t(ctr8e & 0x0F), uint8_t(in & 0xFF), uint8_t(in >> 8),
                                      uint8_t(out & 0xFF), uint8_t(out >> 8)}};
        sealFrame(f);
        ctr8e = (ctr8e + 1) & 0x0F;
        return f;
    }
};

// Vehicle-CAN layout = the default (from the Series-M vehicle DBC).
static VehicleCanLayout testLayout() { return VehicleCanLayout{}; }

struct FnSink : FrameSink {                                  // adapts a lambda to the controller's FrameSink
    std::function<void(const CanFrame&)> fn;
    explicit FnSink(std::function<void(const CanFrame&)> f) : fn(f) {}
    void send(const CanFrame& f) override { fn(f); }
};

struct Rig {
    std::vector<CanFrame> sent;
    SimIbooster ib;
    FnSink sink{[this](const CanFrame& f) { sent.push_back(f); ib.onFrame(f); }};
    TestController tc{sink, 0x3F2A, testLayout()};
    uint32_t t = 0;
    uint8_t cmdCtr = 0, vehCtr = 0;
    bool laptopOn = true, vehOn = false;
    uint8_t cmd[8] = {0};
    uint8_t vehSpeedKph = 0, vehPressureBar = 0;
    bool vcanOn = false, absActive = false;
    float wheelMps = 0.0f; uint8_t pfa = 0;
    uint64_t alertIdx0 = 0, alertIdx2 = 2;                         // index in the low nibble

    void setCmd(Command c, Profile p, float applyFlow, float applyTimeS, uint8_t holdS, float relFlow, uint8_t fault = 0) {
        cmd[1] = uint8_t(c); cmd[2] = uint8_t(p);
        cmd[3] = uint8_t(std::lround(applyFlow * 10)); cmd[4] = uint8_t(std::lround(applyTimeS * 10));
        cmd[5] = holdS; cmd[6] = uint8_t(std::lround(relFlow * 10)); cmd[7] = fault;
    }
    void run(uint32_t ms) {
        for (uint32_t i = 0; i < ms; i += 10) {
            t += 10;
            tc.onCan(ib.frame38E(), t);
            if ((t % 40) == 0) tc.onCan(ib.status39D(), t);
            if (laptopOn && (t % 20) == 0) {
                CanFrame c{ID_CMD, 8, {0}};
                std::memcpy(c.data, cmd, 8);
                c.data[0] = cmdCtr; cmdCtr = (cmdCtr + 1) & 0x0F;
                tc.onCan(c, t);
            }
            if (vcanOn && (t % 10) == 0) {
                const uint16_t w = uint16_t(std::lround(wheelMps / 0.015625f));
                CanFrame wf{ID_ABS_WHEELS, 8, {uint8_t(w), uint8_t(w >> 8), uint8_t(w), uint8_t(w >> 8),
                                               uint8_t(w), uint8_t(w >> 8), uint8_t(w), uint8_t(w >> 8)}};
                tc.onVehicleCan(wf, t);
                CanFrame sf{ID_ABS_STATUS, 8, {0, pfa, 0, uint8_t(absActive ? 0x20 : 0)}};   // ABS_Active = bit 29
                tc.onVehicleCan(sf, t);
            }
            if (vcanOn && (t % 330) == 0) {
                for (uint64_t a : {alertIdx0, alertIdx2}) {
                    CanFrame af{ID_IBST_ALERT, 8, {0}};
                    for (int i = 0; i < 8; ++i) af.data[i] = uint8_t(a >> (8 * i));
                    tc.onVehicleCan(af, t);
                }
            }
            if (vehOn && (t % 20) == 0) {
                CanFrame v{ID_VEH, 8, {vehCtr, vehSpeedKph, vehPressureBar}};
                vehCtr = (vehCtr + 1) & 0x0F;
                tc.onCan(v, t);
            }
            tc.tick10ms(t);
            ib.step10ms();
        }
    }
    const CanFrame* last(uint32_t id) const {
        for (auto it = sent.rbegin(); it != sent.rend(); ++it) if (it->id == id) return &*it;
        return nullptr;
    }
    int count(uint32_t id) const { int n = 0; for (auto& f : sent) n += f.id == id; return n; }
};

static void testCapture(const char* path) {
    std::ifstream in(path);
    if (!in) { std::printf("SKIP  capture reproduction (no capture file given)\n"); return; }
    int ok = 0, n = 0;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string ts, bus, idS; ss >> ts >> bus >> idS;
        if (idS.empty()) continue;
        uint32_t id = std::stoul(idS, nullptr, 16);
        CanFrame ref{id, 0, {0}}; std::string h;
        while (ss >> h) ref.data[ref.dlc++] = uint8_t(std::stoul(h, nullptr, 16));
        const uint8_t c = ref.data[1] & 0x0F;
        bool match = false;
        if (id == 0x38B) match = same(build38B(c, 0.0f, 5.0f), ref);
        else if (id == 0x38C) match = same(build38C(c, true, 0x8300), ref);
        else if (id == 0x38D) {   // virtual pressure is the ESP's own estimate: allow +-1 raw at 5 bar
            CanFrame b = build38D(c, 5.0f);
            match = checkFrame(b) && std::abs(int(pVirtRaw(b)) - int(pVirtRaw(ref))) <= 1 &&
                    !std::memcmp(b.data + 1, ref.data + 1, 4) && (b.data[5] & 7) == (ref.data[5] & 7) &&
                    (b.data[6] & 0xC0) == (ref.data[6] & 0xC0);
        }
        ok += match; ++n;
    }
    char msg[96]; std::snprintf(msg, sizeof msg, "AMP3R capture reproduced (%d/%d frames; 0x38D pressure +-1 raw)", ok, n);
    CHECK(n > 0 && ok == n, msg);
}

int main(int argc, char** argv) {
    CHECK(crc8_j1850(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x4B, "CRC-8/SAE-J1850 check value 0x4B");
    testCapture(argc > 1 ? argv[1] : "");
    {   // real frames from commaai Model 3/Y Party CAN logs
        const char* r39d[] = {"DB13002800", "DF14032800", "E015032800", "0F29232300", "4164152800"};
        int ok = 0;
        for (auto h : r39d) ok += checkTeslaSum(hexFrame(ID_IBST_STATUS, h), 0);
        CHECK(ok == 5, "0x39D: real frames pass the Tesla additive checksum");
        CHECK(same(build38B(9, 17 * 1.44f, 0.0f), hexFrame(0x38B, "EA491100")), "0x38B: real frame rebuilt (17 x 1.44 kph, 0 bar)");
        CHECK(same(build38D(2, 0.0f), hexFrame(0x38D, "CD020000004046")), "0x38D: real frame rebuilt (0 bar)");
        CHECK(same(build221(6, 1), hexFrame(0x221, "6105555501006094")), "0x221: real index-1 frame rebuilt");
        CHECK(same(build221(7, 0), hexFrame(0x221, "6055551554517158")), "0x221: real index-0 frame rebuilt");
        CHECK(checkFrame(hexFrame(0x38E, "635A40114211")), "0x38E: real frame passes J1850");
    }
    {   // idle schedule and content
        Rig r; r.run(200);
        bool c38cIdle = true, b14 = true, zero = true; int idx[2] = {0, 0};
        for (auto& f : r.sent) {
            if (f.id == ID_ESP_PRIVATE2) c38cIdle &= !(f.data[1] & 0x40) && f.data[2] == 0x00 && f.data[3] == 0x7E;
            if (f.id == ID_ESP_PRIVATE1) { b14 &= (f.data[1] & 0x40) != 0; zero &= f.data[2] == 0 && f.data[3] == 0; }
            if (f.id == ID_ESP_PRIVATE3) zero &= pVirtRaw(f) == PVIRT_ZERO;
            if (f.id == ID_LVPOWERSTATE) ++idx[f.data[0] & 1];
        }
        CHECK(r.count(0x38B) == 10 && r.count(0x38C) == 20 && r.count(0x38D) == 20 && r.count(0x221) == 4,
              "schedule: 0x38B 20 ms, 0x38C/D 10 ms, 0x221 50 ms");
        CHECK(idx[0] == 2 && idx[1] == 2, "0x221 alternates index 0 and 1");
        CHECK(c38cIdle, "idle: 0x38C request flag off, flow 0x7E00");
        CHECK(b14, "0x38B bit 14 set in every frame");
        auto* s = r.last(ID_STS);
        CHECK(zero && s && (s->data[2] & 0x20), "no 0x602: speed and pressure sent as 0, stale bit set");
    }
    {   // live vehicle data
        Rig r; r.vehOn = true; r.vehSpeedKph = 10; r.vehPressureBar = 40; r.run(200);
        auto* b = r.last(ID_ESP_PRIVATE1); auto* d = r.last(ID_ESP_PRIVATE3); auto* s = r.last(ID_STS);
        CHECK(b && b->data[2] == 7 && b->data[3] == 40 && d && pVirtRaw(*d) == 467 && s && !(s->data[2] & 0x20),
              "0x602 live: 10 kph -> byte2 7, 40 bar -> byte3 40 and 0x38D raw 467");
        r.vehOn = false; r.run(200);
        b = r.last(ID_ESP_PRIVATE1); s = r.last(ID_STS);
        CHECK(b && b->data[3] == 0 && s && (s->data[2] & 0x20), "0x602 lost: falls back to 0, stale bit set");
    }
    {   // vehicle CAN (read only) as the data source
        Rig r; r.vcanOn = true; r.wheelMps = 4.0f; r.pfa = 40; r.run(200);
        auto* b = r.last(ID_ESP_PRIVATE1); auto* d = r.last(ID_ESP_PRIVATE3); auto* s = r.last(ID_STS);
        CHECK(b && b->data[2] == 10 && b->data[3] == 40 && d && pVirtRaw(*d) == 467 && s && !(s->data[2] & 0x20) &&
              ((s->data[5] >> 2) & 3) == 1, "vehicle CAN: 4 m/s -> byte2 10, P_FA 40 bar -> byte3 40, source = vehicle CAN");
        r.vehOn = true; r.vehSpeedKph = 0; r.vehPressureBar = 25; r.run(100);
        b = r.last(ID_ESP_PRIVATE1); s = r.last(ID_STS);
        CHECK(b && b->data[2] == 0 && b->data[3] == 25 && s && ((s->data[5] >> 2) & 3) == 2, "0x602 overrides vehicle CAN (fixed-value runs)");
        r.vehOn = false; r.run(200);
        b = r.last(ID_ESP_PRIVATE1);
        CHECK(b && b->data[3] == 40, "override gone: back to vehicle CAN");
        r.vcanOn = false; r.run(200);
        b = r.last(ID_ESP_PRIVATE1); s = r.last(ID_STS);
        CHECK(b && b->data[3] == 0 && s && (s->data[2] & 0x20), "vehicle CAN lost: falls back to 0, stale bit set");
        VehicleCanLayout L = testLayout(); L.wheelSpeedCorrection = 0.5f;
        std::vector<CanFrame> out;
        FnSink sink2([&](const CanFrame& f) { out.push_back(f); });
        TestController tc2(sink2, 1, L);
        const uint16_t w = uint16_t(8.0f / 0.015625f);
        CanFrame wf{ID_ABS_WHEELS, 8, {uint8_t(w), uint8_t(w >> 8), uint8_t(w), uint8_t(w >> 8), uint8_t(w), uint8_t(w >> 8), uint8_t(w), uint8_t(w >> 8)}};
        CanFrame sf{ID_ABS_STATUS, 8, {0, 5, 0}};
        tc2.onVehicleCan(wf, 10); tc2.onVehicleCan(sf, 10); tc2.tick10ms(10);
        const CanFrame* bb = nullptr; for (auto& f : out) if (f.id == ID_ESP_PRIVATE1) bb = &f;
        CHECK(bb && bb->data[2] == 10, "wheel-speed correction 0.5: 8 m/s wheels -> 14.4 kph");
        SigDef m; m.start = 7; m.length = 12; m.intel = false; m.valid = true;     // Motorola, MSB at bit 7
        CanFrame mf{0x100, 8, {0xAB, 0xC0}}; int64_t raw = 0;
        CHECK(sigRaw(mf, m, raw) && raw == 0xABC, "Motorola signal extraction");
        SigDef u; CHECK(!sigRaw(mf, u, raw), "unconfigured signal treated as missing");
        {   // frames encoded with Series-M_VP_Unified_Library_v1.3.dbc: wheels 10/10.5/9.5/10 m/s, P_FA 73, ABS_Active 1
            VehicleCanLayout L; float v;
            CanFrame w = hexFrame(ID_ABS_WHEELS, "8002A00260028002"), s5 = hexFrame(ID_ABS_STATUS, "0349E7210C800C80");
            bool ok = sigValue(w, L.wheelFL, v) && v == 10.0f && sigValue(w, L.wheelFR, v) && v == 10.5f &&
                      sigValue(w, L.wheelRL, v) && v == 9.5f && sigValue(s5, L.pFA, v) && v == 73.0f &&
                      sigValue(s5, L.absActive, v) && v == 1.0f;
            CHECK(ok, "vehicle DBC layout: 0x24A and 0x5C0 decode as encoded by the Series-M DBC");
        }
    }
    {   // ABS active: hold during apply
        Rig r; r.vcanOn = true; r.wheelMps = 3.0f; r.pfa = 10;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 2.0f, 1, 5.0f); r.run(300);
        r.absActive = true; r.run(100);
        auto* s = r.last(ID_STS);
        CHECK(r.tc.state() == State::Apply && r.tc.flowRawSent() == FLOW_ZERO && s && (s->data[2] & 0x40), "ABS active: apply holds at 0x7E00, status bit set");
        r.absActive = false; r.run(100);
        CHECK(r.tc.flowRawSent() == flowRaw(5.0f), "ABS inactive: apply resumes");
    }
    {   // alert matrix
        Rig r; r.vcanOn = true; r.alertIdx2 = 2 | (1ULL << 19) | (1ULL << 53);   // expected comms timeouts only
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(400);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 5, 5.0f); r.run(1500);
        CHECK(r.tc.state() == State::Hold, "alert matrix: comms timeout bits do not abort");
        r.alertIdx0 = 0 | (1ULL << 20); r.run(400);
        auto* s = r.last(ID_STS);
        CHECK(r.tc.state() == State::AbortRelease && r.tc.flowRawSent() < FLOW_ZERO && s && (s->data[2] & 0x80),
              "alert matrix: fault bit aborts with a commanded release");
    }
    {   // profile 1 runs apply -> hold -> release -> idle
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 2, 5.0f); r.run(100);
        CHECK(r.tc.state() == State::Apply && r.tc.extSent() && r.tc.flowRawSent() == flowRaw(5.0f), "profile 1: applies at +5 ml/s with request flag set");
        r.run(1000);
        CHECK(r.tc.state() == State::Hold && r.tc.flowRawSent() == FLOW_ZERO, "profile 1: holds at 0x7E00");
        r.run(3500);
        CHECK(r.tc.state() == State::Idle && !r.tc.extSent(), "profile 1: releases and returns to idle, flag cleared");
        CHECK(r.ib.outRodMm < 0.6f, "profile 1: output rod back near start");
    }
    {   // heartbeat loss mid-hold -> abort release within 100 ms
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 5, 5.0f); r.run(1500);
        r.laptopOn = false;
        uint32_t t0 = r.t; uint32_t tAbort = 0;
        for (int i = 0; i < 30 && !tAbort; ++i) { r.run(10); if (r.tc.state() == State::AbortRelease) tAbort = r.t; }
        CHECK(tAbort && (tAbort - t0) <= 120 && r.tc.flowRawSent() < FLOW_ZERO, "heartbeat lost: abort release starts within ~100 ms");
        r.run(3000);
        CHECK(!r.tc.extSent(), "heartbeat lost: flag cleared after release");
        auto* s = r.last(ID_STS);
        CHECK(s && s->data[1] == uint8_t(State::AbortRelease) && (s->data[2] & 0x01), "heartbeat lost: status shows abort + heartbeat bit");
        r.laptopOn = true; r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 1, 5.0f); r.run(200);
        CHECK(r.tc.state() == State::AbortRelease && !r.tc.extSent(), "abort latched: run ignored until laptop sends idle");
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(100);
        CHECK(r.tc.state() == State::Idle, "abort cleared by idle command");
    }
    {   // clamping
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 20.0f, 0.5f, 1, 5.0f); r.run(60);
        auto* s = r.last(ID_STS);
        CHECK(r.tc.flowRawSent() == flowRaw(10.0f) && s && (s->data[2] & 0x08), "clamp: 20 ml/s request sent as 10 ml/s, clamp bit set");
    }
    {   // run cap at 10 s
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 2.0f, 1.0f, 30, 2.0f); r.run(10200);
        auto* s = r.last(ID_STS);
        CHECK(r.tc.state() == State::AbortRelease && s && (s->data[2] & 0x04), "run cap: 30 s hold aborted at 10 s");
    }
    {   // profile 2: ramp until the OUTPUT rod stops (input rod never moves)
        Rig r; r.ib.maxRodMm = 8.0f;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::RampToRodStop, 5.0f, 0, 1, 5.0f); r.run(1500);
        CHECK(r.tc.state() == State::Apply, "profile 2: still applying while the output rod moves");
        r.run(3000);
        CHECK((r.tc.state() == State::Hold || r.tc.state() == State::Release) && r.ib.outRodMm > 7.5f,
              "profile 2: detects output-rod stop and moves to hold");
    }
    {   // release command
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 5, 5.0f); r.run(1500);
        r.setCmd(Command::Release, Profile::None, 0, 0, 0, 0); r.run(30);
        CHECK(r.tc.state() == State::AbortRelease && r.tc.flowRawSent() < FLOW_ZERO, "release command: releases immediately");
    }
    {   // iBooster not ready -> no run
        Rig r; r.ib.status = IbstStatus::Failure;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 1, 5.0f); r.run(200);
        CHECK(r.tc.state() == State::Idle && !r.tc.extSent(), "iBooster FAILURE: run refused, flag stays off");
    }
    {   // fault injection
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0, 1); r.run(100);
        bool bad = false;
        for (auto& f : r.sent) if (f.id == ID_ESP_PRIVATE1 && !checkFrame(f)) bad = true;
        CHECK(bad, "fault 1: iBooster checksum corrupted while selected");
        Rig r2;
        r2.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0, 2); r2.run(100); size_t n0 = r2.sent.size(); r2.run(200);
        int n221 = 0; for (size_t i = n0; i < r2.sent.size(); ++i) n221 += r2.sent[i].id == ID_LVPOWERSTATE;
        CHECK(n221 == 0 && r2.count(0x38C) == 30, "fault 2: 0x221 stopped, ESP frames continue");
    }
    {   // A4 re-arm rule: a laptop already sending RUN when the controller starts must not start a run
        Rig r;
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 1, 5.0f); r.run(300);
        auto* s = r.last(ID_STS);
        CHECK(r.tc.state() == State::Idle && !r.tc.extSent() && s && !(s->data[5] & 0x01),
              "re-arm: RUN at power-up ignored, Sts_Armed clear");
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(60);
        s = r.last(ID_STS);
        CHECK(r.tc.armed() && s && (s->data[5] & 0x01), "re-arm: live IDLE arms the controller");
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 1, 5.0f); r.run(60);
        CHECK(r.tc.state() == State::Apply, "re-arm: RUN after IDLE starts the run");
    }
    {   // A4 re-arm rule: heartbeat lost while idle, laptop returns still sending RUN
        Rig r;
        r.setCmd(Command::Idle, Profile::None, 0, 0, 0, 0); r.run(200);
        r.laptopOn = false; r.run(300);
        CHECK(!r.tc.armed(), "re-arm: heartbeat loss disarms");
        r.setCmd(Command::Run, Profile::ApplyHoldRelease, 5.0f, 1.0f, 1, 5.0f); r.laptopOn = true; r.run(300);
        CHECK(r.tc.state() == State::Idle && !r.tc.extSent(), "re-arm: RUN on reconnect ignored until IDLE");
    }
    {   // A4 status: iBooster status reported in bits 44-46
        Rig r; r.run(100);
        auto* s = r.last(ID_STS);
        CHECK(s && ((s->data[5] >> 4) & 7) == uint8_t(IbstStatus::Ready), "status: Sts_IbstStatus = READY (5)");
    }
    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
