// ibst_controller.h - iBooster Gen2 test controller logic (VP1 external-braking tests)
//
// Hardware-agnostic, C++11 (the Arduino Due toolchain is gcc 4.8, -std=gnu++11). No heap, no exceptions.
// The same file is built by the Due sketch and by the host tests in test/.
//
// The port (the .ino) supplies:
//   - a FrameSink that transmits on YAW CAN only (500 kbit/s)
//   - onCan() for every frame received on yaw CAN (0x39D/0x38E from the iBooster, 0x600/0x602 from the laptop)
//   - onVehicleCan() for every frame received on vehicle CAN (READ ONLY, listen-only: never transmit there)
//   - tick10ms() every 10 ms, with a millisecond timestamp
//
// Frame definitions: dbc/Munro_iBooster_Gen2_test_A5.dbc (iBooster), dbc/Munro_iBooster_TestController_A4.dbc
// (0x600 command, 0x601 status, 0x602 override) and Series-M_VP_Unified_Library_v1.3.dbc (0x24A, 0x5C0).
// Keep the DBCs and test/host_test.cpp in step with any change here.
//
// History
//   A2  0x38B 20 ms with bit 14 set, speed byte 2, pressure byte 3; 0x38D virtual MC pressure; 0x221 every 50 ms;
//       rod-stop and release detection on the OUTPUT rod (0x38E).
//   A3  speed and pressure from vehicle CAN (read only), 0x602 overrides; hold flow while ABS_Active during apply;
//       abort on any iBooster alert-matrix fault bit.
//   A4  C++11 port for the Due. Re-arm rule: after power-up or any loss of the laptop heartbeat, a run needs a live
//       IDLE command first (previously a laptop still sending RUN after a controller reset started a run at once).
//       Status adds Sts_Armed (bit 40) and Sts_IbstStatus (bits 44-46).
#ifndef IBST_CONTROLLER_H
#define IBST_CONTROLLER_H

#include <stdint.h>
#include <string.h>
#include <math.h>

namespace ibst {

struct CanFrame {          // plain aggregate (C++11): CanFrame f = {id, dlc, {bytes}}
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

class FrameSink {          // the port implements this: transmit on yaw CAN
public:
    virtual void send(const CanFrame& f) = 0;
protected:
    ~FrameSink() {}
};

const uint32_t ID_LVPOWERSTATE = 0x221;  // to iBooster (Tesla VCFRONT)
const uint32_t ID_ESP_PRIVATE1 = 0x38B;  // to iBooster: speed, pressure
const uint32_t ID_ESP_PRIVATE2 = 0x38C;  // to iBooster: request flag + flow target
const uint32_t ID_ESP_PRIVATE3 = 0x38D;  // to iBooster: virtual MC pressure
const uint32_t ID_IBST_STATUS  = 0x39D;  // from iBooster: status, input rod
const uint32_t ID_IBST_PRIV1   = 0x38E;  // from iBooster: input rod, output rod
const uint32_t ID_CMD          = 0x600;  // laptop -> controller
const uint32_t ID_STS          = 0x601;  // controller -> laptop
const uint32_t ID_VEH          = 0x602;  // laptop -> controller: optional speed / pressure override
const uint32_t ID_ABS_WHEELS   = 0x24A;  // vehicle CAN: Bosch ABS M5 BREMSE_2, four wheel speeds
const uint32_t ID_ABS_STATUS   = 0x5C0;  // vehicle CAN: Bosch ABS M5 BREMSE_53, P_FA, ABS_Active
const uint32_t ID_IBST_ALERT   = 0x35D;  // vehicle CAN: iBooster alert matrix (index 0-3)

const uint16_t FLOW_ZERO = 0x7E00;        // 32256 = hold (zero flow)
const float    FLOW_LSB_PER_MLPS = 128.0f;
const float    SPEED_KPH_PER_BIT = 1.44f; // 0x38B byte 2
const float    PVIRT_BAR_PER_BIT = 0.15f; // 0x38D, raw 200 = 0 bar (provisional)
const uint16_t PVIRT_ZERO = 200;

template <typename T> inline T clampT(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---------- checksums ----------
// CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF) over bytes 1..dlc-1, result in byte 0: 0x38B-0x38F.
inline uint8_t crc8_j1850(const uint8_t* d, int n) {
    uint8_t crc = 0xFF;
    for (int i = 0; i < n; ++i) {
        crc ^= d[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D) : static_cast<uint8_t>(crc << 1);
    }
    return static_cast<uint8_t>(crc ^ 0xFF);
}
inline void sealFrame(CanFrame& f) { f.data[0] = crc8_j1850(&f.data[1], f.dlc - 1); }
inline bool checkFrame(const CanFrame& f) { return f.dlc > 1 && f.data[0] == crc8_j1850(&f.data[1], f.dlc - 1); }

// Tesla additive checksum: sum of the other bytes + ID low byte + ID high byte (0x39D byte 0, 0x221 byte 7).
inline uint8_t teslaSum(const CanFrame& f, int csByte) {
    unsigned s = (f.id & 0xFF) + ((f.id >> 8) & 0xFF);
    for (int i = 0; i < f.dlc; ++i) if (i != csByte) s += f.data[i];
    return static_cast<uint8_t>(s & 0xFF);
}
inline bool checkTeslaSum(const CanFrame& f, int csByte = 0) { return f.dlc > csByte && f.data[csByte] == teslaSum(f, csByte); }

inline uint16_t flowRaw(float mlps) { return static_cast<uint16_t>(lroundf(FLOW_ZERO + FLOW_LSB_PER_MLPS * mlps)); }

// ---------- frame builders ----------
inline uint8_t clampU8(float v) { return uint8_t(clampT<long>(lroundf(v), 0, 255)); }

inline CanFrame build38B(uint8_t ctr, float speedKph, float pressureBar) {
    CanFrame f = {ID_ESP_PRIVATE1, 4, {0, uint8_t((ctr & 0x0F) | 0x40),        // bit 14 always set
                                       clampU8(speedKph / SPEED_KPH_PER_BIT), clampU8(pressureBar)}};
    sealFrame(f);
    return f;
}
inline CanFrame build38C(uint8_t ctr, bool ext, uint16_t qRaw) {
    CanFrame f = {ID_ESP_PRIVATE2, 4, {0, uint8_t((ctr & 0x0F) | (ext ? 0x40 : 0)),   // bit 14 = request flag
                                       uint8_t(qRaw & 0xFF), uint8_t(qRaw >> 8)}};
    sealFrame(f);
    return f;
}
inline CanFrame build38D(uint8_t ctr, float pressureBar) {
    const uint16_t raw = uint16_t(clampT<long>(PVIRT_ZERO + lroundf(pressureBar / PVIRT_BAR_PER_BIT), 0, 0x7FF));
    CanFrame f = {ID_ESP_PRIVATE3, 7, {0, uint8_t(ctr & 0x0F), 0, 0, 0,
                                       uint8_t((raw & 0x1F) << 3),                // bits 43-47 (40-42 = 0)
                                       uint8_t(((raw >> 5) & 0x3F) | 0x40)}};     // bits 48-53, bit 54 = 1
    sealFrame(f);
    return f;
}
// Tesla template, most common in the logs: index 0 / index 1 alternate, counter shared.
inline CanFrame build221(uint8_t ctr, uint8_t index) {
    CanFrame f0 = {ID_LVPOWERSTATE, 8, {0x60, 0x55, 0x55, 0x15, 0x54, 0x51, uint8_t(((ctr & 0x0F) << 4) | 0x01), 0}};
    CanFrame f1 = {ID_LVPOWERSTATE, 8, {0x61, 0x05, 0x55, 0x55, 0x01, 0x00, uint8_t((ctr & 0x0F) << 4), 0}};
    CanFrame f = (index == 0) ? f0 : f1;
    f.data[7] = teslaSum(f, 7);
    return f;
}

// ---------- vehicle CAN decoding (read only) ----------
// Generic DBC signal extraction. intel = @1 (little-endian); otherwise Motorola (@0, DBC start bit = MSB).
struct SigDef {
    uint8_t start, length;
    bool intel, isSigned;
    float factor, offset;
    bool valid;                       // false = not configured: treated as missing
    SigDef() : start(0), length(0), intel(true), isSigned(false), factor(1.0f), offset(0.0f), valid(false) {}
};
inline bool sigRaw(const CanFrame& f, const SigDef& d, int64_t& out) {
    if (!d.valid || d.length == 0 || d.length > 32) return false;
    uint64_t v = 0;
    if (d.intel) {
        if (d.start + d.length > 8 * f.dlc) return false;
        uint64_t w = 0;
        for (int i = 0; i < f.dlc; ++i) w |= uint64_t(f.data[i]) << (8 * i);
        v = (w >> d.start) & ((1ULL << d.length) - 1);
    } else {
        int bit = d.start;                                   // MSB, DBC sawtooth numbering
        for (int k = 0; k < d.length; ++k) {
            const int byte = bit / 8, b = bit % 8;
            if (byte >= f.dlc) return false;
            v = (v << 1) | ((f.data[byte] >> b) & 1);
            bit = (b == 0) ? bit + 15 : bit - 1;
        }
    }
    if (d.isSigned && ((v >> (d.length - 1)) & 1)) out = int64_t(v) - (int64_t(1) << d.length);
    else out = int64_t(v);
    return true;
}
inline bool sigValue(const CanFrame& f, const SigDef& d, float& out) {
    int64_t r; if (!sigRaw(f, d, r)) return false;
    out = float(r) * d.factor + d.offset; return true;
}
inline SigDef sig(uint8_t start, uint8_t length, float factor) {
    SigDef d; d.start = start; d.length = length; d.factor = factor; d.valid = true; return d;
}

// Series-M vehicle DBC (Series-M_VP_Unified_Library_v1.3): Bosch ABS M5 BREMSE_2 (0x24A) and BREMSE_53 (0x5C0).
// All Intel (little-endian), unsigned.
struct VehicleCanLayout {
    SigDef wheelFL, wheelFR, wheelRL, wheelRR, pFA, absActive;
    float wheelSpeedCorrection;                    // VP8 read 2.0x GPS speed: fix the ABS M5 wheel config or set 0.5
    VehicleCanLayout()
        : wheelFL(sig(0, 16, 0.015625f)),          // RG_VL_Bremse2, m/s
          wheelFR(sig(16, 16, 0.015625f)),         // RG_VR_Bremse2
          wheelRL(sig(32, 16, 0.015625f)),         // RG_HL_Bremse2
          wheelRR(sig(48, 16, 0.015625f)),         // RG_HR_Bremse2
          pFA(sig(8, 8, 1.0f)),                    // P_FA, bar (master-cylinder pressure)
          absActive(sig(29, 1, 1.0f)),             // ABS_Active
          wheelSpeedCorrection(1.0f) {}
};

// iBooster alert matrix (A5 DBC): fault bits 4-63 in indices 0-2, except the party-frame and power-state
// communication bits in index 2 (expected in fallback and provoked deliberately by fault injection).
const uint64_t ALERT_FAULT_MASK = 0xFFFFFFFFFFFFFFF0ULL;
const uint64_t ALERT_COMMS_IDX2 = 0x01E000003FFC0000ULL;

enum class IbstStatus : uint8_t { Off = 0, Init, Failure, Diagnostic, ActiveGoodCheck, Ready, Actuation };
enum class State : uint8_t { Idle = 0, Apply = 1, Hold = 2, Release = 3, AbortRelease = 4 };
enum class Command : uint8_t { Idle = 0, Run = 1, Release = 2 };
enum class Profile : uint8_t { None = 0, ApplyHoldRelease = 1, RampToRodStop = 2 };
enum class Fault : uint8_t { None = 0, CorruptChecksum = 1, Omit221 = 2 };

struct Limits {
    float    maxFlowMlps, abortReleaseMlps;
    uint32_t runCapMs, heartbeatMs, ibstTimeoutMs, vehDataTimeoutMs, vehCanTimeoutMs, alertTimeoutMs;
    float    rodStopMm;
    uint32_t rodStopWindowMs;
    float    releaseDoneMm;
    uint32_t releaseTimeoutMs;
    Limits()
        : maxFlowMlps(10.0f),       // clamp for apply and release flow
          abortReleaseMlps(5.0f),
          runCapMs(10000),          // first apply -> start of release
          heartbeatMs(100),         // 0x600 counter must change within this
          ibstTimeoutMs(100),       // valid 0x39D and 0x38E must arrive within this
          vehDataTimeoutMs(100),    // 0x602 override: counter must change within this
          vehCanTimeoutMs(100),     // 0x24A / 0x5C0 must arrive within this
          alertTimeoutMs(3000),     // alert-matrix index older than this is ignored
          rodStopMm(0.1f),          // profile 2: output rod moves less than this ...
          rodStopWindowMs(500),     // ... over this window = stopped
          releaseDoneMm(0.5f),      // release complete within this of the start position (output rod)
          releaseTimeoutMs(3000) {}
};

class TestController {
public:
    TestController(FrameSink& sink, uint16_t buildId,
                   const VehicleCanLayout& layout = VehicleCanLayout(), const Limits& lim = Limits())
        : sink_(sink), buildId_(buildId), lay_(layout), lim_(lim) {}

    // Vehicle CAN, read only. Never transmit on this channel.
    void onVehicleCan(const CanFrame& f, uint32_t nowMs) {
        if (f.id == ID_ABS_WHEELS) {
            float w[4]; int n = 0;
            const SigDef* d[4] = {&lay_.wheelFL, &lay_.wheelFR, &lay_.wheelRL, &lay_.wheelRR};
            for (int i = 0; i < 4; ++i) if (sigValue(f, *d[i], w[n])) ++n;
            if (n == 4) {
                canSpeedKph_ = (w[0] + w[1] + w[2] + w[3]) / 4.0f * lay_.wheelSpeedCorrection * 3.6f;
                lastWheelMs_ = nowMs; haveWheel_ = true;
            }
        } else if (f.id == ID_ABS_STATUS) {
            float v;
            if (sigValue(f, lay_.pFA, v)) { canPressureBar_ = v; lastPressMs_ = nowMs; havePress_ = true; }
            if (sigValue(f, lay_.absActive, v)) { absActive_ = v >= 0.5f; lastAbsMs_ = nowMs; haveAbs_ = true; }
        } else if (f.id == ID_IBST_ALERT && f.dlc == 8) {
            uint64_t w = 0;
            for (int i = 0; i < 8; ++i) w |= uint64_t(f.data[i]) << (8 * i);
            const unsigned idx = unsigned(w & 0x0F);
            if (idx <= 2) { alert_[idx] = w; alertMs_[idx] = nowMs; haveAlert_[idx] = true; }
        }
    }

    // Yaw CAN: iBooster and laptop.
    void onCan(const CanFrame& f, uint32_t nowMs) {
        if (f.id == ID_IBST_STATUS && f.dlc >= 5 && checkTeslaSum(f, 0)) {
            uint64_t v = 0;
            for (int i = 0; i < 5; ++i) v |= uint64_t(f.data[i]) << (8 * i);
            ibstStatus_ = static_cast<IbstStatus>((v >> 12) & 0x7);
            lastIbstMs_ = nowMs;
            haveIbst_ = true;
        } else if (f.id == ID_IBST_PRIV1 && f.dlc >= 6 && checkFrame(f)) {
            outRodMm_ = float(f.data[4] | ((f.data[5] & 0x0F) << 8)) * 0.015625f - 5.0f;
            lastRodMs_ = nowMs;
            haveRod_ = true;
        } else if (f.id == ID_CMD && f.dlc >= 8) {
            const uint8_t ctr = f.data[0] & 0x0F;
            if (!haveCmd_ || ctr != lastCmdCtr_) lastCmdChangeMs_ = nowMs;
            lastCmdCtr_ = ctr;
            haveCmd_ = true;
            cmd_.command     = static_cast<Command>(f.data[1]);
            cmd_.profile     = static_cast<Profile>(f.data[2]);
            cmd_.applyFlow   = f.data[3] * 0.1f;
            cmd_.applyTimeMs = uint32_t(f.data[4]) * 100;
            cmd_.holdTimeMs  = uint32_t(f.data[5]) * 1000;
            cmd_.releaseFlow = f.data[6] * 0.1f;
            cmd_.fault       = static_cast<Fault>(f.data[7]);
        } else if (f.id == ID_VEH && f.dlc >= 3) {
            const uint8_t ctr = f.data[0] & 0x0F;
            if (!haveVeh_ || ctr != lastVehCtr_) lastVehChangeMs_ = nowMs;
            lastVehCtr_ = ctr;
            haveVeh_ = true;
            vehSpeedKph_ = f.data[1];
            vehPressureBar_ = f.data[2];
        }
    }

    void tick10ms(uint32_t nowMs) {
        const bool hbLost = !haveCmd_ || (nowMs - lastCmdChangeMs_) > lim_.heartbeatMs;
        const bool ibstFresh = haveIbst_ && haveRod_ && (nowMs - lastIbstMs_) <= lim_.ibstTimeoutMs &&
                               (nowMs - lastRodMs_) <= lim_.ibstTimeoutMs;
        // vehicle data: 0x602 override if live, else vehicle CAN, else 0
        const bool ovr = haveVeh_ && (nowMs - lastVehChangeMs_) <= lim_.vehDataTimeoutMs;
        const bool canOk = haveWheel_ && havePress_ && (nowMs - lastWheelMs_) <= lim_.vehCanTimeoutMs &&
                           (nowMs - lastPressMs_) <= lim_.vehCanTimeoutMs;
        dataSource_ = ovr ? 2 : canOk ? 1 : 0;
        const bool vehStale = dataSource_ == 0;
        const bool absOn = haveAbs_ && absActive_ && (nowMs - lastAbsMs_) <= lim_.vehCanTimeoutMs;
        bool alertFault = false;
        for (int i = 0; i < 3; ++i) {
            if (!haveAlert_[i] || (nowMs - alertMs_[i]) > lim_.alertTimeoutMs) continue;
            const uint64_t mask = ALERT_FAULT_MASK & (i == 2 ? ~ALERT_COMMS_IDX2 : ~0ULL);
            if (alert_[i] & mask) alertFault = true;
        }
        const bool ibstCanAct = ibstFresh && (ibstStatus_ == IbstStatus::Ready || ibstStatus_ == IbstStatus::Actuation);
        const bool ibstOk = ibstCanAct && !alertFault;
        hbLostBit_ = hbLost;
        notReadyBit_ = !ibstOk;
        vehStaleBit_ = vehStale;
        alertBit_ = alertFault;

        const Command cmd = hbLost ? Command::Idle : cmd_.command;
        // Re-arm rule: a run needs a live IDLE first after power-up or any heartbeat loss.
        if (hbLost) armed_ = false;
        else if (cmd == Command::Idle) armed_ = true;
        const bool runEdge = (cmd == Command::Run) && (prevCmd_ != Command::Run);

        switch (state_) {
        case State::Idle:
            if (runEdge && armed_ && ibstOk && ibstStatus_ == IbstStatus::Ready) startRun(nowMs);
            break;
        case State::Apply:
        case State::Hold:
        case State::Release:
            if (hbLost || cmd == Command::Release || !ibstOk ||
                (state_ != State::Release && nowMs - runStartMs_ > lim_.runCapMs)) {
                timeCapBit_ = (state_ != State::Release && nowMs - runStartMs_ > lim_.runCapMs);
                releaseCmdBit_ = (cmd == Command::Release);
                enter(State::AbortRelease, nowMs);
                releaseFlow_ = lim_.abortReleaseMlps;
                releasing_ = ibstCanAct;       // no point commanding a release the iBooster can't act on
                break;
            }
            stepRun(nowMs);
            break;
        case State::AbortRelease:
            if (releasing_ && (releaseDone(nowMs) || !ibstCanAct)) releasing_ = false;
            // Latched: needs a live laptop sending idle before another run.
            if (!releasing_ && !hbLost && cmd == Command::Idle) enter(State::Idle, nowMs);
            break;
        }
        prevCmd_ = cmd;

        // ---- outputs ----
        bool ext = false;
        float flow = 0.0f;
        switch (state_) {
        case State::Apply:        ext = true; flow = absOn ? 0.0f : applyFlow_; break;   // ABS active: hold
        case State::Hold:         ext = true; flow = 0.0f; break;
        case State::Release:      ext = true; flow = -releaseFlow_; break;
        case State::AbortRelease: ext = releasing_; flow = releasing_ ? -releaseFlow_ : 0.0f; break;
        default: break;
        }
        qRaw_ = flowRaw(flow);
        extSent_ = ext;
        absHoldBit_ = absOn && state_ == State::Apply;

        const float speed = dataSource_ == 2 ? vehSpeedKph_ : dataSource_ == 1 ? canSpeedKph_ : 0.0f;
        const float press = dataSource_ == 2 ? vehPressureBar_ : dataSource_ == 1 ? canPressureBar_ : 0.0f;
        const bool corrupt = cmd_.fault == Fault::CorruptChecksum && !hbLost;
        const bool omit221 = cmd_.fault == Fault::Omit221 && !hbLost;

        CanFrame frames[4];
        int n = 0;
        if ((tickCount_ % 2) == 0) { frames[n++] = build38B(ctr38B_, speed, press); ctr38B_ = (ctr38B_ + 1) & 0x0F; }
        frames[n++] = build38C(ctr38C_, ext, qRaw_); ctr38C_ = (ctr38C_ + 1) & 0x0F;
        frames[n++] = build38D(ctr38D_, press);      ctr38D_ = (ctr38D_ + 1) & 0x0F;
        if ((tickCount_ % 5) == 0 && !omit221) { frames[n++] = build221(ctr221_, idx221_); ctr221_ = (ctr221_ + 1) & 0x0F; idx221_ ^= 1; }
        for (int i = 0; i < n; ++i) {
            if (corrupt && frames[i].id != ID_LVPOWERSTATE) frames[i].data[0] ^= 0xFF;
            sink_.send(frames[i]);
        }

        if ((tickCount_ % 2) == 0) sendStatus();
        ++tickCount_;
    }

    // Read-only views for the port (serial diagnostics) and the host tests.
    State state() const { return state_; }
    uint16_t flowRawSent() const { return qRaw_; }
    bool extSent() const { return extSent_; }
    bool armed() const { return armed_; }
    bool heartbeatLost() const { return hbLostBit_; }
    IbstStatus ibstStatus() const { return ibstStatus_; }
    bool ibstFresh() const { return !notReadyBit_ || (haveIbst_ && haveRod_); }
    uint8_t dataSource() const { return dataSource_; }
    float speedKph() const { return dataSource_ == 2 ? vehSpeedKph_ : dataSource_ == 1 ? canSpeedKph_ : 0.0f; }
    float pressureBar() const { return dataSource_ == 2 ? vehPressureBar_ : dataSource_ == 1 ? canPressureBar_ : 0.0f; }
    float outRodMm() const { return outRodMm_; }
    uint8_t statusFlags() const { return flags(); }

private:
    struct Cmd {
        Command command; Profile profile;
        float applyFlow, releaseFlow;
        uint32_t applyTimeMs, holdTimeMs;
        Fault fault;
        Cmd() : command(Command::Idle), profile(Profile::None), applyFlow(0), releaseFlow(0),
                applyTimeMs(0), holdTimeMs(0), fault(Fault::None) {}
    };

    void startRun(uint32_t nowMs) {
        clampedBit_ = timeCapBit_ = releaseCmdBit_ = false;
        profile_ = cmd_.profile;
        if (profile_ != Profile::ApplyHoldRelease && profile_ != Profile::RampToRodStop) return;
        applyFlow_ = clampFlow(cmd_.applyFlow);
        releaseFlow_ = cmd_.releaseFlow > 0.0f ? clampFlow(cmd_.releaseFlow) : lim_.abortReleaseMlps;
        applyTimeMs_ = cmd_.applyTimeMs;
        holdTimeMs_ = cmd_.holdTimeMs;
        rodStartMm_ = outRodMm_;
        rodRefMm_ = outRodMm_;
        rodRefMs_ = nowMs;
        runStartMs_ = nowMs;
        enter(State::Apply, nowMs);
    }

    void stepRun(uint32_t nowMs) {
        const uint32_t inState = nowMs - stateEntryMs_;
        if (state_ == State::Apply) {
            bool done = false;
            if (profile_ == Profile::ApplyHoldRelease) {
                done = inState >= applyTimeMs_;
            } else {  // ramp until the output rod stops
                if (fabsf(outRodMm_ - rodRefMm_) >= lim_.rodStopMm) { rodRefMm_ = outRodMm_; rodRefMs_ = nowMs; }
                done = (nowMs - rodRefMs_) >= lim_.rodStopWindowMs;
            }
            if (done) enter(State::Hold, nowMs);
        } else if (state_ == State::Hold) {
            if (inState >= holdTimeMs_) enter(State::Release, nowMs);
        } else if (state_ == State::Release) {
            if (releaseDone(nowMs)) enter(State::Idle, nowMs);
        }
    }

    bool releaseDone(uint32_t nowMs) const {
        return fabsf(outRodMm_ - rodStartMm_) <= lim_.releaseDoneMm ||
               (nowMs - stateEntryMs_) >= lim_.releaseTimeoutMs;
    }

    float clampFlow(float f) {
        if (f > lim_.maxFlowMlps) { clampedBit_ = true; return lim_.maxFlowMlps; }
        return f;
    }

    void enter(State s, uint32_t nowMs) { state_ = s; stateEntryMs_ = nowMs; }

    uint8_t flags() const {
        return uint8_t(uint8_t(hbLostBit_) | uint8_t(notReadyBit_) << 1 | uint8_t(timeCapBit_) << 2 |
                       uint8_t(clampedBit_) << 3 | uint8_t(releaseCmdBit_) << 4 | uint8_t(vehStaleBit_) << 5 |
                       uint8_t(absHoldBit_) << 6 | uint8_t(alertBit_) << 7);
    }

    void sendStatus() {
        CanFrame s = {ID_STS, 8, {0}};
        s.data[0] = stsCounter_;
        s.data[1] = static_cast<uint8_t>(state_);
        s.data[2] = flags();
        s.data[3] = qRaw_ & 0xFF;
        s.data[4] = qRaw_ >> 8;
        s.data[5] = uint8_t(uint8_t(armed_) | uint8_t(extSent_) << 1 | uint8_t(dataSource_ & 3) << 2 |
                            (uint8_t(ibstStatus_) & 7) << 4);
        s.data[6] = buildId_ & 0xFF;
        s.data[7] = buildId_ >> 8;
        sink_.send(s);
        stsCounter_ = (stsCounter_ + 1) & 0x0F;
    }

    FrameSink& sink_;
    uint16_t buildId_;
    VehicleCanLayout lay_;
    Limits lim_;

    // inputs
    Cmd cmd_;
    bool haveCmd_ = false, haveIbst_ = false, haveRod_ = false, haveVeh_ = false;
    uint8_t lastCmdCtr_ = 0, lastVehCtr_ = 0;
    uint32_t lastCmdChangeMs_ = 0, lastIbstMs_ = 0, lastRodMs_ = 0, lastVehChangeMs_ = 0;
    IbstStatus ibstStatus_ = IbstStatus::Off;
    float outRodMm_ = 0.0f, vehSpeedKph_ = 0.0f, vehPressureBar_ = 0.0f;
    // vehicle CAN
    bool haveWheel_ = false, havePress_ = false, haveAbs_ = false, absActive_ = false;
    uint32_t lastWheelMs_ = 0, lastPressMs_ = 0, lastAbsMs_ = 0;
    float canSpeedKph_ = 0.0f, canPressureBar_ = 0.0f;
    uint64_t alert_[3] = {0, 0, 0};
    uint32_t alertMs_[3] = {0, 0, 0};
    bool haveAlert_[3] = {false, false, false};
    uint8_t dataSource_ = 0;
    Command prevCmd_ = Command::Idle;
    bool armed_ = false;

    // run
    State state_ = State::Idle;
    Profile profile_ = Profile::None;
    float applyFlow_ = 0, releaseFlow_ = 0;
    uint32_t applyTimeMs_ = 0, holdTimeMs_ = 0, runStartMs_ = 0, stateEntryMs_ = 0, rodRefMs_ = 0;
    float rodStartMm_ = 0, rodRefMm_ = 0;
    bool releasing_ = false;

    // outputs
    uint8_t ctr38B_ = 0, ctr38C_ = 0, ctr38D_ = 0, ctr221_ = 0, idx221_ = 0, stsCounter_ = 0;
    uint32_t tickCount_ = 0;
    uint16_t qRaw_ = FLOW_ZERO;
    bool extSent_ = false;
    bool hbLostBit_ = true, notReadyBit_ = true, timeCapBit_ = false, clampedBit_ = false, releaseCmdBit_ = false,
         vehStaleBit_ = true, absHoldBit_ = false, alertBit_ = false;
};

}  // namespace ibst

#endif  // IBST_CONTROLLER_H
