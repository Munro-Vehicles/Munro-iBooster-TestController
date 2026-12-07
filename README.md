# iBooster Gen2 test controller (VP1)

Test-only firmware for a **spare Series-M VCU (V2 hardware, Arduino Due)**. It takes the Tesla ESP's place on the
iBooster's yaw CAN, so the VP1 external-braking work instruction (Rev E) can command the iBooster from a CAN tool.
It reads speed and line pressure from vehicle CAN in listen-only mode. It never transmits on vehicle CAN and drives
no vehicle outputs.

> Test use only, under the work instruction's controls. Not vehicle firmware. The production VCU stays as it is.

## Layout

| Path | What it is |
|---|---|
| `ibst_test_controller/ibst_test_controller.ino` | Hardware port: CAN set-up, 10 ms scheduling, watchdog, LED, serial status |
| `ibst_test_controller/ibst_controller.h` | All test logic (hardware-agnostic C++11, shared with the host tests) |
| `ibst_test_controller/config.h` | CAN channels, bit rates, pins, wheel-speed correction, watchdog |
| `ibst_test_controller/MunroDueCan.h` | Wrapper for the shared MunroDueCan driver (same as Munro-VCU) |
| `ibst_test_controller/src/MunroDueCan` | Git submodule, pinned to the Munro-VCU commit (added by `Setup.ps1`) |
| `dbc/` | `Munro_iBooster_TestController_A4.dbc` (0x600/0x601/0x602) and `Munro_iBooster_Gen2_test_A5.dbc` |
| `test/host_test.cpp` | 50 host checks: frames, checksums, schedule, profiles, aborts, arming, decoding |
| `Setup.ps1`, `SetBuildId.ps1`, `Build.ps1` | Setup, build identity, command-line build |

## First-time setup

1. Put this folder in `Documents\GitHub`, add it in GitHub Desktop (*File > Add local repository*), and publish it.
2. In PowerShell in this folder, run `.\Setup.ps1`. This needs Git for Windows on PATH and access to
   `Munro-Vehicles/Munro-DueCan`. It adds MunroDueCan pinned at `a10119d` (MunroDueCan 1.0.0, as in Munro-VCU).
3. Commit everything in GitHub Desktop, including `.gitmodules` and the MunroDueCan submodule entry.
4. Arduino IDE: install **Arduino SAM Boards 1.6.12** (Boards Manager). No CAN library needs installing: the
   driver comes from the submodule.

## Build and flash

Every build must carry its Git commit, so the logs identify it:

1. Commit your changes.
2. Run `.\SetBuildId.ps1`. This writes `build_id.h`. A build with uncommitted changes gets ID `0x0000` and says
   "not for vehicle use" on the serial port.
3. **Arduino IDE:** open `ibst_test_controller/ibst_test_controller.ino`, select board
   *Arduino Due (Programming Port)* and its COM port, then upload.
   **Or command line:** `.\Build.ps1 -Port COM4` (arduino-cli, SAM 1.6.12).

The status frame 0x601 then reports `Sts_BuildId` = the first four hex digits of the commit hash.

## Wiring (VCU V2 harness, connector VCU_B)

| Network | Due channel | Pins | Mode | Termination |
|---|---|---|---|---|
| Yaw CAN (iBooster, CAN tool, logger) | CAN0 "traction" | B.1 CAN-H, B.2 CAN-L | Normal, 500 kbit/s | 120 Ω at each end |
| Vehicle CAN | CAN1 "vehicle" | B.3 CAN-H, B.4 CAN-L | **Listen-only**, 500 kbit/s | Add none |

Before first connection, measure each pair with power off:

- **Vehicle CAN lead.** The V2 harness puts two 120 Ω resistors across CAN1 (VCU_B.3/B.4). Leave them out of
  the vehicle-CAN test lead. Vehicle CAN is already terminated, and should still read about 60 Ω with the
  controller connected.
- **Yaw CAN.** The CAN0 transceiver module may carry its own 120 Ω. Measure across YAW_CONNECT with everything
  connected: target about 60 Ω. If it reads about 40 Ω, remove one harness resistor.

## Operation

**From the CAN tool (yaw CAN, A4 DBC):**

- Send 0x600 every 20 ms with the counter changing. The controller arms on a live **IDLE**
  (`Sts_Armed` = 1).
- A run starts on a change to **RUN**, only when armed and the iBooster is **READY**.
- A run aborts and releases at 5 ml/s if any of these happens:
  - the 0x600 counter stops for 100 ms;
  - RELEASE is sent;
  - the iBooster leaves READY/ACTUATION, or 0x39D or 0x38E stops;
  - an alert-matrix fault bit appears;
  - the run reaches 10 s.
- After an abort, send IDLE to clear it.
- Losing the heartbeat, or a reset, **disarms**: a laptop still sending RUN cannot restart a run.
- 0x602 overrides speed and pressure while live (test 1.4). Stop sending it to return to vehicle CAN.

**Serial (programming port, 115200 baud):** after a banner showing the build and reset cause (a watchdog reset is
named), one line per second, for example:

`t=81230 HOLD armed=1 hb=ok ibst=ACTUATION src=VCAN v=0.0kph p=42bar rod=6.84mm q=0x7E00 ext=1 flags=0x00 rx=24110/40213 txdrop=0 err=0/0/0`

**LED "L":** slow blink when idle, solid during a run, fast blink when halted.

## Safety behaviour in the port

- **Vehicle CAN listen-only from the first bit.** The SAM3X controller is put in listen mode (ABM) *before* it is
  enabled, then checked. In this mode it cannot transmit at all, not even an acknowledge bit. If the check fails,
  the firmware halts and sends nothing on either bus. The TJA1051 silent pin is not wired on the V2, so this is
  the only listen-only mechanism.
- **Only one transmit path.** The yaw sink is the only code that calls `sendFrame`.
- **Transceiver enable pins disabled.** due_can's default enable pins (D50, D48) are not driven. D50 is the BMS
  relay output on VP1.
- **Outputs held off.** All relay outputs are held off (HIGH, switched low) and all indicators low, as in Munro-VCU
  `setup()`.
- **Watchdog.** A 250 ms hardware watchdog resets the controller if the loop stalls. Frames then stop, the
  iBooster drops to fallback (normal pedal boost), and the controller restarts disarmed.
- **Serial output never blocks the 10 ms control tick.**

## Host tests

GitHub runs them on every push (`.github/workflows/host-tests.yml`). To run them locally, use
`test\RunHostTests.ps1` (needs g++, e.g. MSYS2) or:

```
g++ -std=c++11 -O2 -Wall -Wextra -pedantic -o host_test test/host_test.cpp
./host_test test/capture_external_brake_request.csv
```

## Changes from the reference implementation (A3, in the integration document)

| Area | Change |
|---|---|
| Language | Ported to C++11 for the Due toolchain (gcc 4.8). No `std::function`, so the transmit path is a `FrameSink` |
| Arming | **Re-arm rule:** after power-up or heartbeat loss, a live IDLE is required before a run |
| Status frame | 0x601 adds `Sts_Armed` (bit 40) and `Sts_IbstStatus` (bits 44–46) → DBC A4 |
| Logic | Otherwise identical, and the host tests carry over unchanged |
